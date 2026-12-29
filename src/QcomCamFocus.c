/*
 * QcomCamFocus.c - AK7314 VCM actuator, Rohm BU24721/BU24618 safe OIS centering,
 * Xiaomi 13 EEPROM calibration reader/parser, and integer RAW10 CDAF autofocus.
 *
 * Pure integer C11 (-mgeneral-regs-only safe, zero floating-point operations).
 */
#include "QcomCamFocus.h"
#include "QcomCamIsp.h"
#include "QcomCamOisFuxiTables.h"

static inline void focus_uwait(const QcomCamOps *ops, uint32_t us)
{
    if (ops && ops->udelay) ops->udelay(ops->ctx, us);
}

static inline void focus_msleep(const QcomCamOps *ops, uint32_t ms)
{
    if (!ops) return;
    if (ops->msleep) ops->msleep(ops->ctx, ms);
    else if (ops->udelay) ops->udelay(ops->ctx, ms * 1000U);
}

int qcom_cam_sensor_has_vcm(QcomCamSensorId id)
{
    return (id == QCOM_CAM_REAR_MAIN || id == QCOM_CAM_REAR_TELE) ? 1 : 0;
}

int qcom_cam_sensor_has_ois(QcomCamSensorId id)
{
    return (id == QCOM_CAM_REAR_MAIN || id == QCOM_CAM_REAR_TELE) ? 1 : 0;
}

uint8_t qcom_cam_eeprom_addr7(QcomCamSensorId id)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:  return FUXI_EEPROM_WIDE_ADDR7;
    case QCOM_CAM_FRONT:      return FUXI_EEPROM_FRONT_ADDR7;
    case QCOM_CAM_REAR_ULTRA: return FUXI_EEPROM_ULTRA_ADDR7;
    case QCOM_CAM_REAR_TELE:  return FUXI_EEPROM_TELE_ADDR7;
    default:                  return 0U;
    }
}

/* =========================================================================
 * AK7314 Closed-Loop Hall VCM Actuator (0x0C 7-bit / 0x18 8-bit, 1B reg)
 * Verified from com.qti.sensormodule.fuxi_{semco_imx800_wide,semco_s5k3k1_tele}.bin:
 *   - Active mode : WR reg 0x02 (1B) = 0x00, wait 10 ms
 *   - Standby     : WR reg 0x02 (1B) = 0x40, wait 200 us
 *   - Set DAC     : WR reg 0x00 (2B BE) = (dac & 0x3FF) << 6
 *   - Read Hall   : RD reg 0x84 (2B BE) >> 6
 * ========================================================================= */

uint32_t qcom_cam_vcm_init(const QcomCamOps *ops, QcomCamSensorId id)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const uint8_t active_cmd[2] = { 0x02U, 0x00U };
    const uint32_t err = qcom_cam_cci_write(ops, d->cci_region, d->cci_master,
                                            FUXI_VCM_AK7314_ADDR7, active_cmd, 2U);
    if (err == 0U) focus_msleep(ops, 10U);
    return err;
}

uint32_t qcom_cam_vcm_standby(const QcomCamOps *ops, QcomCamSensorId id)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const uint8_t sleep_cmd[2] = { 0x02U, 0x40U };
    const uint32_t err = qcom_cam_cci_write(ops, d->cci_region, d->cci_master,
                                            FUXI_VCM_AK7314_ADDR7, sleep_cmd, 2U);
    if (err == 0U) focus_uwait(ops, 200U);
    return err;
}

uint32_t qcom_cam_vcm_set_dac_ex(const QcomCamOps *ops, QcomCamSensorId id, uint16_t dac, uint8_t data_bits)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const int is12 = (data_bits == 12U);
    const uint16_t max_dac = is12 ? FUXI_VCM_DAC_MAX_12B : FUXI_VCM_DAC_MAX;
    const uint32_t shift   = is12 ? 4U : 6U;
    if (dac > max_dac) dac = max_dac;
    const uint16_t raw = (uint16_t)((dac & max_dac) << shift);
    const uint8_t cmd[3] = {
        0x00U,
        (uint8_t)(raw >> 8),
        (uint8_t)(raw & 0xFFU),
    };
    return qcom_cam_cci_write(ops, d->cci_region, d->cci_master, FUXI_VCM_AK7314_ADDR7, cmd, 3U);
}

uint32_t qcom_cam_vcm_step_to_ex(const QcomCamOps *ops, QcomCamSensorId id, uint16_t from_dac,
                                 uint16_t to_dac, uint8_t data_bits)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const int is12 = (data_bits == 12U);
    const uint16_t max_dac = is12 ? FUXI_VCM_DAC_MAX_12B : FUXI_VCM_DAC_MAX;
    const int32_t max_step = is12 ? 256 : 64;
    if (from_dac > max_dac) from_dac = max_dac;
    if (to_dac   > max_dac) to_dac   = max_dac;

    /* Ringing-controlled ramp: max 64 (10b) / 256 (12b) DAC codes per 1 ms step */
    int32_t cur = (int32_t)from_dac;
    const int32_t dst = (int32_t)to_dac;
    if (cur == dst) {
        return qcom_cam_vcm_set_dac_ex(ops, id, to_dac, data_bits);
    }
    for (uint32_t iter = 0U; iter < 20U && cur != dst; iter++) {
        int32_t delta = dst - cur;
        if (delta > max_step)       delta = max_step;
        else if (delta < -max_step) delta = -max_step;
        cur += delta;
        const uint32_t err = qcom_cam_vcm_set_dac_ex(ops, id, (uint16_t)cur, data_bits);
        if (err != 0U) return err;
        if (cur != dst) focus_msleep(ops, 1U);
    }
    return 0U;
}

uint32_t qcom_cam_vcm_read_hall_ex(const QcomCamOps *ops, QcomCamSensorId id, uint8_t data_bits,
                                   uint16_t *out_dac)
{
    if (!ops || !out_dac || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const uint32_t shift = (data_bits == 12U) ? 4U : 6U;
    uint8_t buf[2] = { 0U, 0U };
    const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                               FUXI_VCM_AK7314_ADDR7, 0x0084U, 1U, buf, 2U);
    if (err != 0U) return err;
    const uint16_t raw = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *out_dac = (uint16_t)(raw >> shift);
    return 0U;
}

/*
 * Official Xiaomi Park-Lens Soft-Landing Curve (com.qti.actuator.fuxi_*_ak7314_*.so @ 0x3EE0).
 * Eliminates audible lens click & mechanical impact before AK7314 standby (0x02 = 0x40).
 */
uint32_t qcom_cam_vcm_park_lens(const QcomCamOps *ops, QcomCamSensorId id, uint16_t cur_dac,
                                uint8_t data_bits, int park_high,
                                uint16_t *out_final_dac, uint32_t *out_steps)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const int is12 = (data_bits == 12U);
    const int32_t scale   = is12 ? 4 : 1;
    const int32_t max_dac = is12 ? (int32_t)FUXI_VCM_DAC_MAX_12B : (int32_t)FUXI_VCM_DAC_MAX;
    int32_t cur = (int32_t)cur_dac;
    if (cur > max_dac) cur = max_dac;
    uint32_t steps = 0U;

    if (!park_high) {
        const int32_t enter_lo = ((id == QCOM_CAM_REAR_TELE) ? 311 : 111) * scale;
        const int32_t stop_lo  = ((id == QCOM_CAM_REAR_TELE) ? 310 : 110) * scale;
        const int32_t knee_hi  = ((id == QCOM_CAM_REAR_TELE) ? 401 : 301) * scale;
        const int32_t knee_val = ((id == QCOM_CAM_REAR_TELE) ? 400 : 300) * scale;
        const int32_t asymp    = ((id == QCOM_CAM_REAR_TELE) ? 300 : 100) * scale;
        const int32_t min_step = 10 * scale;

        while (steps < 50U && cur >= enter_lo) {
            int32_t next;
            if (cur >= knee_hi) {
                next = knee_val;
            } else {
                next = asymp + ((cur - asymp) * 4) / 10;
                if (cur - next < min_step) next = cur - min_step;
                if (next < asymp) next = asymp;
            }
            const uint32_t err = qcom_cam_vcm_set_dac_ex(ops, id, (uint16_t)next, data_bits);
            if (err != 0U) {
                if (out_final_dac) *out_final_dac = (uint16_t)cur;
                if (out_steps) *out_steps = steps;
                return err;
            }
            cur = next;
            steps++;
            focus_msleep(ops, 10U);
            if (cur < stop_lo) break;
        }
    } else {
        const int32_t stop_hi  = 840 * scale;
        const int32_t knee_lo  = ((id == QCOM_CAM_REAR_TELE) ? 699 : 649) * scale;
        const int32_t knee_val = ((id == QCOM_CAM_REAR_TELE) ? 700 : 650) * scale;
        const int32_t asymp    = 850 * scale;
        const int32_t min_step = 10 * scale;

        while (steps < 50U && cur <= stop_hi) {
            int32_t next;
            if (cur <= knee_lo) {
                next = knee_val;
            } else {
                next = asymp - ((asymp - cur) * 4) / 10;
                if (next - cur < min_step) next = cur + min_step;
                if (next > asymp) next = asymp;
            }
            const uint32_t err = qcom_cam_vcm_set_dac_ex(ops, id, (uint16_t)next, data_bits);
            if (err != 0U) {
                if (out_final_dac) *out_final_dac = (uint16_t)cur;
                if (out_steps) *out_steps = steps;
                return err;
            }
            cur = next;
            steps++;
            focus_msleep(ops, 10U);
            if (cur > stop_hi) break;
        }
    }

    if (out_final_dac) *out_final_dac = (uint16_t)cur;
    if (out_steps) *out_steps = steps;
    return 0U;
}

uint32_t qcom_cam_vcm_set_dac(const QcomCamOps *ops, QcomCamSensorId id, uint16_t dac)
{
    return qcom_cam_vcm_set_dac_ex(ops, id, dac, 10U);
}

uint32_t qcom_cam_vcm_step_to(const QcomCamOps *ops, QcomCamSensorId id, uint16_t from_dac, uint16_t to_dac)
{
    return qcom_cam_vcm_step_to_ex(ops, id, from_dac, to_dac, 10U);
}

uint32_t qcom_cam_vcm_read_hall(const QcomCamOps *ops, QcomCamSensorId id, uint16_t *out_dac)
{
    return qcom_cam_vcm_read_hall_ex(ops, id, 10U, out_dac);
}

/* =========================================================================
 * Rohm BU24721 / BU24618 Complete Official OIS & EIS Driver (4 Variants)
 * Grounded 1:1 in Xiaomi OS3.0.310.0.WMCCNXM sensormodules, camera.ko,
 * com.qti.ois.fuxi_*.so, and com.qti.tuned.fuxi_*.bin (eis15_sw).
 * IMPORTANT: NEVER runs BU24721 NVM flash erase initSettings (0xA0)!
 * ========================================================================= */

#define OIS_ARR_LEN(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))

static inline uint16_t rd_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline uint32_t rd_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static void ois_wait_us(const QcomCamOps *ops, uint32_t us)
{
    if (!ops || us == 0U) return;
    if (us >= 1000U) {
        focus_msleep(ops, us / 1000U);
        const uint32_t rem = us % 1000U;
        if (rem > 0U) focus_uwait(ops, rem);
    } else {
        focus_uwait(ops, us);
    }
}

static uint32_t ois_poll_u8(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                            uint16_t status_reg, uint8_t expected, uint32_t max_ms)
{
    for (uint32_t ms = 0U; ms <= max_ms; ms++) {
        uint8_t st = 0U;
        const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                                   FUXI_OIS_ROHM_ADDR7, status_reg, 2U, &st, 1U);
        if (err != 0U) return err;
        if (st == expected) return 0U;
        if (ms < max_ms) focus_msleep(ops, 1U);
    }
    return CCI2_ERR_TIMEOUT;
}

static uint32_t ois_poll_be32(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                              uint16_t reg, uint32_t expected, uint32_t max_ms)
{
    for (uint32_t ms = 0U; ms <= max_ms; ms++) {
        uint8_t b[4] = { 0U, 0U, 0U, 0U };
        const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                                   FUXI_OIS_ROHM_ADDR7, reg, 2U, b, 4U);
        if (err != 0U) return err;
        if (rd_be32(b) == expected) return 0U;
        if (ms < max_ms) focus_msleep(ops, 1U);
    }
    return CCI2_ERR_TIMEOUT;
}

static uint32_t ois_exec_seq(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                             const QcomCamOisRegOp *seq, uint32_t count)
{
    if (!ops || !d || (!seq && count > 0U)) return CCI2_ERR_BAD_ARG;
    for (uint32_t i = 0U; i < count; i++) {
        const QcomCamOisRegOp *op = &seq[i];
        uint32_t err = 0U;
        if (op->op == QCOM_CAM_OIS_OP_WRITE) {
            if (op->data_bytes == 1U || op->data_bytes == 2U) {
                err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                             FUXI_OIS_ROHM_ADDR7, op->addr,
                                             (uint16_t)op->data, op->data_bytes);
            } else {
                err = CCI2_ERR_BAD_ARG;
            }
            if (err != 0U) return err;
            if (op->delay_us > 0U) ois_wait_us(ops, op->delay_us);
        } else if (op->op == QCOM_CAM_OIS_OP_POLL) {
            uint32_t timeout_ms = (op->delay_us + 999U) / 1000U;
            if (timeout_ms == 0U) timeout_ms = 1U;
            if (op->data_bytes == 1U) {
                err = ois_poll_u8(ops, d, op->addr, (uint8_t)op->data, timeout_ms);
            } else if (op->data_bytes == 4U) {
                err = ois_poll_be32(ops, d, op->addr, op->data, timeout_ms);
            } else {
                err = CCI2_ERR_BAD_ARG;
            }
            if (err != 0U) return err;
        }
    }
    return 0U;
}

static uint32_t ois_write_imx800_sync(const QcomCamOps *ops, const QcomCamSensorDesc *d, int enable)
{
    if (!ops || !d || d->id != QCOM_CAM_REAR_MAIN) return 0U;
    const QcomCamSensorReg *tbl = enable ? kFuxiImx800OisSyncOn : kFuxiImx800OisSyncOff;
    const uint32_t cnt = enable ? OIS_ARR_LEN(kFuxiImx800OisSyncOn) : OIS_ARR_LEN(kFuxiImx800OisSyncOff);
    return qcom_cam_sensor_write_table(ops, d, tbl, cnt, NULL);
}

static uint32_t ois_bu24618_write_sram_block(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                             uint16_t base_addr, const uint8_t *data, uint32_t len)
{
    /* Write in <= 256 B chunks (8 B payload + 2 B BE SRAM addr = 10 B <= CCI 11 B write max) */
    uint8_t pkt[10];
    for (uint32_t off = 0U; off < len; ) {
        const uint32_t rem = len - off;
        const uint32_t chunk = (rem >= 8U) ? 8U : rem;
        const uint16_t addr = (uint16_t)(base_addr + off);
        pkt[0] = (uint8_t)(addr >> 8);
        pkt[1] = (uint8_t)(addr & 0xFFU);
        for (uint32_t k = 0U; k < chunk; k++) pkt[2U + k] = data[off + k];
        const uint32_t err = qcom_cam_cci_write(ops, d->cci_region, d->cci_master,
                                                FUXI_OIS_ROHM_ADDR7, pkt, 2U + chunk);
        if (err != 0U) return err;
        off += chunk;
    }
    return 0U;
}

uint32_t qcom_cam_ois_fw_version_known(uint32_t fw_version)
{
    for (uint32_t i = 0U; i < OIS_ARR_LEN(kFuxiBu24721FwLut); i++) {
        if (kFuxiBu24721FwLut[i].expected_fw_version == fw_version) {
            return kFuxiBu24721FwLut[i].customized_ois_flag;
        }
    }
    return 0U;
}

static QcomCamOisVariant ois_default_variant(QcomCamSensorId id, QcomCamOisChip chip)
{
    if (id == QCOM_CAM_REAR_MAIN && chip == QCOM_CAM_OIS_BU24721) return QCOM_CAM_OIS_VARIANT_WIDE_SEMCO;
    if (id == QCOM_CAM_REAR_TELE && chip == QCOM_CAM_OIS_BU24721) return QCOM_CAM_OIS_VARIANT_TELE_SEMCO;
    if (id == QCOM_CAM_REAR_TELE && chip == QCOM_CAM_OIS_BU24618) return QCOM_CAM_OIS_VARIANT_TELE_BU24618_II;
    return QCOM_CAM_OIS_VARIANT_NONE;
}

static uint32_t ois_bu24721_init(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                 const QcomCamEepromCal *cal, QcomCamOisInfo *info)
{
    /* Step 1 (bu24721.c): release standby from internal NVM flash & verify FW version */
    uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                          FUXI_OIS_ROHM_ADDR7, 0xF050U, 0x00U, 1U);
    if (err != 0U) return err;
    focus_msleep(ops, 1U);

    err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
    if (err != 0U) return err;

    uint8_t vb[4] = { 0U, 0U, 0U, 0U };
    err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                FUXI_OIS_ROHM_ADDR7, 0xF01CU, 2U, vb, 4U);
    if (err != 0U) return err;
    const uint32_t fw = rd_be32(vb);
    err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
    if (err != 0U) return err;

    if (fw == 0U || fw == 0xFFFFFFFFU) return 0xDEAD2001U;

    /* Check 4-entry OS3.0.310.0 camera.ko FW LUT; NEVER execute NVM flash erase initSettings (0xA0)! */
    const uint32_t fw_flag = qcom_cam_ois_fw_version_known(fw);
    QcomCamOisVariant var = QCOM_CAM_OIS_VARIANT_WIDE_SEMCO;
    if (d->id == QCOM_CAM_REAR_MAIN) {
        if (fw == FUXI_OIS_FW_WIDE_SUNNY_II ||
            (cal && cal->module_valid &&
             (cal->module_id == FUXI_MOD_ID_WIDE_SUNNY_II ||
              (cal->vendor_id == FUXI_VENDOR_ID_SUNNY && cal->sensor_id_tag == FUXI_MOD_ID_WIDE_SUNNY_II)))) {
            var = QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II;
        } else {
            var = QCOM_CAM_OIS_VARIANT_WIDE_SEMCO;
        }
    } else {
        var = QCOM_CAM_OIS_VARIANT_TELE_SEMCO;
    }

    /* Step 2 (bu24721_ois_apply_calib_settings): apply EEPROM gyro offset X/Y via 0xF09C / 0xF09D */
    uint8_t cal_applied = 0U;
    if (cal && cal->ois_cal.valid) {
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                     FUXI_OIS_ROHM_ADDR7, 0xF09CU, 0x00U, 1U);
        if (err != 0U) return err;
        err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
        if (err != 0U) return err;

        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                     FUXI_OIS_ROHM_ADDR7, 0xF09DU,
                                     (uint16_t)cal->ois_cal.gyro_offset_x, 2U);
        if (err != 0U) return err;
        err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
        if (err != 0U) return err;

        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                     FUXI_OIS_ROHM_ADDR7, 0xF09CU, 0x01U, 1U);
        if (err != 0U) return err;
        err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
        if (err != 0U) return err;

        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                     FUXI_OIS_ROHM_ADDR7, 0xF09DU,
                                     (uint16_t)cal->ois_cal.gyro_offset_y, 2U);
        if (err != 0U) return err;
        err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 100U);
        if (err != 0U) return err;
        cal_applied = 1U;
    }

    /* Step 3 (bu24721.c lines 287-292): read default gyro gain registers 0xF07A / 0xF07C */
    uint8_t gb[2] = { 0U, 0U };
    uint16_t def_gx = 0U, def_gy = 0U;
    if (qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                              FUXI_OIS_ROHM_ADDR7, 0xF07AU, 2U, gb, 2U) == 0U) {
        def_gx = rd_be16(gb);
    }
    if (qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                              FUXI_OIS_ROHM_ADDR7, 0xF07CU, 2U, gb, 2U) == 0U) {
        def_gy = rd_be16(gb);
    }

    /* Step 4: execute variant's official oisfwinitSettings (initializes servo/gyro/filter/centering) */
    if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
        err = ois_exec_seq(ops, d, kFuxiOisWideSunny2_oisfwinitSettings,
                           OIS_ARR_LEN(kFuxiOisWideSunny2_oisfwinitSettings));
    } else if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
        err = ois_exec_seq(ops, d, kFuxiOisTeleSemco_oisfwinitSettings,
                           OIS_ARR_LEN(kFuxiOisTeleSemco_oisfwinitSettings));
    } else {
        err = ois_exec_seq(ops, d, kFuxiOisWideSemco_oisfwinitSettings,
                           OIS_ARR_LEN(kFuxiOisWideSemco_oisfwinitSettings));
    }
    if (err != 0U) return err;

    /* Step 5: IMX800 sensor-side OIS frame-sync ON (0x4110=0x2C, 0x4112=0, 0x4113=0, 0x3228=2) */
    if (d->id == QCOM_CAM_REAR_MAIN) {
        (void)ois_write_imx800_sync(ops, d, 1);
    }

    info->chip           = QCOM_CAM_OIS_BU24721;
    info->variant        = var;
    info->mode           = QCOM_CAM_OIS_MODE_CENTER;
    info->cal_applied    = cal_applied;
    info->fw_known       = (fw_flag != 0U) ? 1U : 0U;
    info->fw_version     = fw;
    info->default_gain_x = def_gx;
    info->default_gain_y = def_gy;
    info->init_err       = 0U;
    return 0U;
}

static uint32_t ois_bu24618_init(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                 const QcomCamEepromCal *cal, QcomCamOisInfo *info)
{
    /* Step 1 (oisfwinitSettings): 0xF010 = 0x00, delay 200 us (enter SRAM download mode) */
    uint32_t err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_oisfwinitSettings,
                                OIS_ARR_LEN(kFuxiOisTeleBu24618_oisfwinitSettings));
    if (err != 0U) return err;

    /* Step 2 (cam_ois_fw_download): burst-write .prog (4892B @ 0x0000), .coeff (640B @ 0x1B40), .mem (1024B @ 0x4000) */
    err = ois_bu24618_write_sram_block(ops, d, FUXI_BU24618_PROG_ADDR,
                                       kFuxiBu24618FwProg, OIS_ARR_LEN(kFuxiBu24618FwProg));
    if (err != 0U) return err;
    err = ois_bu24618_write_sram_block(ops, d, FUXI_BU24618_COEFF_ADDR,
                                       kFuxiBu24618FwCoeff, OIS_ARR_LEN(kFuxiBu24618FwCoeff));
    if (err != 0U) return err;
    err = ois_bu24618_write_sram_block(ops, d, FUXI_BU24618_MEM_ADDR,
                                       kFuxiBu24618FwMem, OIS_ARR_LEN(kFuxiBu24618FwMem));
    if (err != 0U) return err;

    /* Step 3 (initSettings): POLL BE32 0xF008 == 0x0006CEBF (timeout 10 ms) */
    err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_initSettings,
                       OIS_ARR_LEN(kFuxiOisTeleBu24618_initSettings));
    if (err != 0U) return err;

    /* Step 4 (i2c_calib_data): write 19-word EEPROM calib (0x1712..0x1737) -> SRAM 0x1DC0..0x1DE4 */
    uint8_t cal_applied = 0U;
    if (cal && cal->ois_cal.bu24618_valid) {
        for (uint32_t w = 0U; w < FUXI_OIS_BU24618_CALIB_WORDS; w++) {
            const uint16_t reg = (uint16_t)(FUXI_BU24618_CALIB_ADDR + w * 2U);
            err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                         FUXI_OIS_ROHM_ADDR7, reg,
                                         cal->ois_cal.bu24618_words[w], 2U);
            if (err != 0U) return err;
        }
        cal_applied = 1U;
    }

    /* Step 5 (oisPostInitSettings): 0xF006=0 (1ms DSP boot), poll 0x6024==1, servo/gyro setup */
    err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_oisPostInitSettings,
                       OIS_ARR_LEN(kFuxiOisTeleBu24618_oisPostInitSettings));
    if (err != 0U) return err;

    info->chip           = QCOM_CAM_OIS_BU24618;
    info->variant        = QCOM_CAM_OIS_VARIANT_TELE_BU24618_II;
    info->mode           = QCOM_CAM_OIS_MODE_CENTER;
    info->cal_applied    = cal_applied;
    info->fw_known       = 1U;
    info->fw_version     = FUXI_BU24618_FW_CHECKSUM;
    info->default_gain_x = 0U;
    info->default_gain_y = 0U;
    info->init_err       = 0U;
    return 0U;
}

uint32_t qcom_cam_ois_init(const QcomCamOps *ops, QcomCamSensorId id,
                           const QcomCamEepromCal *cal, QcomCamOisInfo *out_info)
{
    QcomCamOisInfo info;
    for (size_t i = 0U; i < sizeof(info); i++) ((uint8_t *)&info)[i] = 0U;

    if (!ops || !qcom_cam_sensor_has_ois(id)) {
        info.init_err = CCI2_ERR_BAD_ARG;
        if (out_info) *out_info = info;
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) {
        info.init_err = CCI2_ERR_BAD_ARG;
        if (out_info) *out_info = info;
        return CCI2_ERR_BAD_ARG;
    }

    /* Automatic variant dispatch: Tele II module_id/sensor_id_tag 0x72 goes straight to BU24618 */
    if (id == QCOM_CAM_REAR_TELE && cal && cal->module_valid &&
        (cal->module_id == FUXI_MOD_ID_TELE_SEMCO_II || cal->sensor_id_tag == FUXI_MOD_ID_TELE_SEMCO_II)) {
        const uint32_t err = ois_bu24618_init(ops, d, cal, &info);
        info.init_err = err;
        if (out_info) *out_info = info;
        return err;
    }

    uint32_t err = ois_bu24721_init(ops, d, cal, &info);
    if (err == 0U) {
        if (out_info) *out_info = info;
        return 0U;
    }

    /* Second-source Telephoto II automatic fallback to BU24618 */
    if (id == QCOM_CAM_REAR_TELE) {
        err = ois_bu24618_init(ops, d, cal, &info);
        if (err == 0U) {
            if (out_info) *out_info = info;
            return 0U;
        }
    }

    info.init_err = err;
    if (out_info) *out_info = info;
    return err;
}

uint32_t qcom_cam_ois_init_center(const QcomCamOps *ops, QcomCamSensorId id, QcomCamOisInfo *out_info)
{
    return qcom_cam_ois_init(ops, id, NULL, out_info);
}

static uint32_t ois_set_variant_mode(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                     QcomCamOisVariant var, QcomCamOisMode mode)
{
    uint32_t err = 0U;
    if (mode == QCOM_CAM_OIS_MODE_OFF) {
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSemco_oisOffSettings,
                               OIS_ARR_LEN(kFuxiOisWideSemco_oisOffSettings));
        } else if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSunny2_oisOffSettings,
                               OIS_ARR_LEN(kFuxiOisWideSunny2_oisOffSettings));
        } else if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleSemco_oisOffSettings,
                               OIS_ARR_LEN(kFuxiOisTeleSemco_oisOffSettings));
        } else if (var == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_oisOffSettings,
                               OIS_ARR_LEN(kFuxiOisTeleBu24618_oisOffSettings));
        } else {
            return CCI2_ERR_BAD_ARG;
        }
        if (err == 0U && d->id == QCOM_CAM_REAR_MAIN) {
            (void)ois_write_imx800_sync(ops, d, 0);
        }
        return err;
    }

    if (mode == QCOM_CAM_OIS_MODE_CENTER) {
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO) {
            return ois_exec_seq(ops, d, kFuxiOisWideSemco_centeringOnSettings,
                                OIS_ARR_LEN(kFuxiOisWideSemco_centeringOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
            return ois_exec_seq(ops, d, kFuxiOisWideSunny2_centeringOnSettings,
                                OIS_ARR_LEN(kFuxiOisWideSunny2_centeringOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
            return ois_exec_seq(ops, d, kFuxiOisTeleSemco_centeringOnSettings,
                                OIS_ARR_LEN(kFuxiOisTeleSemco_centeringOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II) {
            return ois_exec_seq(ops, d, kFuxiOisTeleBu24618_centeringOnSettings,
                                OIS_ARR_LEN(kFuxiOisTeleBu24618_centeringOnSettings));
        }
        return CCI2_ERR_BAD_ARG;
    }

    if (mode == QCOM_CAM_OIS_MODE_STABILIZE) {
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSemco_sceneFilterOffSettings,
                               OIS_ARR_LEN(kFuxiOisWideSemco_sceneFilterOffSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisWideSemco_enableOISSettings,
                                OIS_ARR_LEN(kFuxiOisWideSemco_enableOISSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSunny2_sceneFilterOffSettings,
                               OIS_ARR_LEN(kFuxiOisWideSunny2_sceneFilterOffSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisWideSunny2_enableOISSettings,
                                OIS_ARR_LEN(kFuxiOisWideSunny2_enableOISSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
            return ois_exec_seq(ops, d, kFuxiOisTeleSemco_enableOISSettings,
                                OIS_ARR_LEN(kFuxiOisTeleSemco_enableOISSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II) {
            return ois_exec_seq(ops, d, kFuxiOisTeleBu24618_enableOISSettings,
                                OIS_ARR_LEN(kFuxiOisTeleBu24618_enableOISSettings));
        }
        return CCI2_ERR_BAD_ARG;
    }

    if (mode == QCOM_CAM_OIS_MODE_MOVIE) {
        /* Apply enableOISSettings first, then sceneFilterOnSettings (0xF18E=0, 0xF09A=1) so
         * panning filter is NOT clobbered by enableOISSettings' default 0xF18E=0x79, then sceneRangeOn! */
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSemco_enableOISSettings,
                               OIS_ARR_LEN(kFuxiOisWideSemco_enableOISSettings));
            if (err != 0U) return err;
            err = ois_exec_seq(ops, d, kFuxiOisWideSemco_sceneFilterOnSettings,
                               OIS_ARR_LEN(kFuxiOisWideSemco_sceneFilterOnSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisWideSemco_sceneRangeOnSettings,
                                OIS_ARR_LEN(kFuxiOisWideSemco_sceneRangeOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
            err = ois_exec_seq(ops, d, kFuxiOisWideSunny2_enableOISSettings,
                               OIS_ARR_LEN(kFuxiOisWideSunny2_enableOISSettings));
            if (err != 0U) return err;
            err = ois_exec_seq(ops, d, kFuxiOisWideSunny2_sceneFilterOnSettings,
                               OIS_ARR_LEN(kFuxiOisWideSunny2_sceneFilterOnSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisWideSunny2_sceneRangeOnSettings,
                                OIS_ARR_LEN(kFuxiOisWideSunny2_sceneRangeOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleSemco_enableOISSettings,
                               OIS_ARR_LEN(kFuxiOisTeleSemco_enableOISSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisTeleSemco_sceneRangeOnSettings,
                                OIS_ARR_LEN(kFuxiOisTeleSemco_sceneRangeOnSettings));
        }
        if (var == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_enableOISSettings,
                               OIS_ARR_LEN(kFuxiOisTeleBu24618_enableOISSettings));
            if (err != 0U) return err;
            return ois_exec_seq(ops, d, kFuxiOisTeleBu24618_sceneRangeOnSettings,
                                OIS_ARR_LEN(kFuxiOisTeleBu24618_sceneRangeOnSettings));
        }
        return CCI2_ERR_BAD_ARG;
    }

    return CCI2_ERR_BAD_ARG;
}

uint32_t qcom_cam_ois_set_mode_info(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisInfo *info, QcomCamOisMode mode)
{
    if (!ops || !info || !qcom_cam_sensor_has_ois(id) || info->chip == QCOM_CAM_OIS_NONE) {
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    QcomCamOisVariant var = info->variant;
    if (var == QCOM_CAM_OIS_VARIANT_NONE) {
        var = ois_default_variant(id, info->chip);
    }
    const uint32_t err = ois_set_variant_mode(ops, d, var, mode);
    if (err == 0U) info->mode = mode;
    return err;
}

uint32_t qcom_cam_ois_set_mode(const QcomCamOps *ops, QcomCamSensorId id,
                               QcomCamOisChip chip, QcomCamOisMode mode)
{
    if (!ops || !qcom_cam_sensor_has_ois(id) || chip == QCOM_CAM_OIS_NONE) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;
    return ois_set_variant_mode(ops, d, ois_default_variant(id, chip), mode);
}

void qcom_cam_ois_interp_af_drift(const QcomCamOisCal *ois_cal, uint16_t af_dac,
                                  int16_t *out_x, int16_t *out_y)
{
    int16_t dx = 0, dy = 0;
    if (ois_cal && ois_cal->drift_valid) {
        if (af_dac <= kFuxiOisDriftDacBp[0]) {
            dx = ois_cal->drift_x[0];
            dy = ois_cal->drift_y[0];
        } else if (af_dac >= kFuxiOisDriftDacBp[FUXI_OIS_DRIFT_STEPS - 1U]) {
            dx = ois_cal->drift_x[FUXI_OIS_DRIFT_STEPS - 1U];
            dy = ois_cal->drift_y[FUXI_OIS_DRIFT_STEPS - 1U];
        } else {
            for (uint32_t k = 0U; k < FUXI_OIS_DRIFT_STEPS - 1U; k++) {
                const uint32_t x0 = kFuxiOisDriftDacBp[k];
                const uint32_t x1 = kFuxiOisDriftDacBp[k + 1U];
                if (af_dac >= x0 && af_dac <= x1) {
                    const int32_t span = (int32_t)(x1 - x0);
                    const int32_t t    = (int32_t)(af_dac - x0);
                    const int32_t num_x = (int32_t)(ois_cal->drift_x[k + 1U] - ois_cal->drift_x[k]) * t;
                    const int32_t num_y = (int32_t)(ois_cal->drift_y[k + 1U] - ois_cal->drift_y[k]) * t;
                    const int32_t rnd_x = (num_x >= 0) ? ((num_x + (span / 2)) / span)
                                                       : ((num_x - (span / 2)) / span);
                    const int32_t rnd_y = (num_y >= 0) ? ((num_y + (span / 2)) / span)
                                                       : ((num_y - (span / 2)) / span);
                    dx = (int16_t)((int32_t)ois_cal->drift_x[k] + rnd_x);
                    dy = (int16_t)((int32_t)ois_cal->drift_y[k] + rnd_y);
                    break;
                }
            }
        }
    }
    if (out_x) *out_x = dx;
    if (out_y) *out_y = dy;
}

uint32_t qcom_cam_ois_apply_af_drift(const QcomCamOps *ops, QcomCamSensorId id,
                                     const QcomCamOisInfo *info, const QcomCamEepromCal *cal,
                                     uint16_t af_dac)
{
    if (!ops || !info || !qcom_cam_sensor_has_ois(id)) return CCI2_ERR_BAD_ARG;
    if (info->chip != QCOM_CAM_OIS_BU24721 || !cal || !cal->ois_cal.drift_valid) {
        return 0U; /* Clean no-op on Sunny II (drift disabled) or BU24618 */
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    int16_t dx = 0, dy = 0;
    const uint16_t dac10 = (cal->vcm_data_bits == 12U) ? (uint16_t)(af_dac >> 2) : af_dac;
    qcom_cam_ois_interp_af_drift(&cal->ois_cal, dac10, &dx, &dy);

    uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                          FUXI_OIS_ROHM_ADDR7, 0xF174U, (uint16_t)dx, 2U);
    if (err != 0U) return err;
    err = ois_poll_u8(ops, d, 0xF024U, 0x01U, 10U);
    if (err != 0U) return err;

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0xF176U, (uint16_t)dy, 2U);
    if (err != 0U) return err;
    return ois_poll_u8(ops, d, 0xF024U, 0x01U, 10U);
}

uint32_t qcom_cam_ois_set_gyro_role(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisInfo *info, int is_master)
{
    if (!ops || !info || !qcom_cam_sensor_has_ois(id) || info->chip == QCOM_CAM_OIS_NONE) {
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    QcomCamOisVariant var = info->variant;
    if (var == QCOM_CAM_OIS_VARIANT_NONE) var = ois_default_variant(id, info->chip);

    uint32_t err = 0U;
    if (var == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II) {
        if (is_master) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_gyroMasterSettings,
                               OIS_ARR_LEN(kFuxiOisTeleBu24618_gyroMasterSettings));
        } else if (info->gyro_is_master) {
            err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_preMasterToSlaveSettings,
                               OIS_ARR_LEN(kFuxiOisTeleBu24618_preMasterToSlaveSettings));
            if (err == 0U) {
                err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_masterToSlaveSettings,
                                   OIS_ARR_LEN(kFuxiOisTeleBu24618_masterToSlaveSettings));
            }
        } else {
            err = ois_exec_seq(ops, d, kFuxiOisTeleBu24618_gyroSlaveSettings,
                               OIS_ARR_LEN(kFuxiOisTeleBu24618_gyroSlaveSettings));
        }
    } else if (var == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II) {
        err = is_master
            ? ois_exec_seq(ops, d, kFuxiOisWideSunny2_gyroMasterSettings,
                           OIS_ARR_LEN(kFuxiOisWideSunny2_gyroMasterSettings))
            : ois_exec_seq(ops, d, kFuxiOisWideSunny2_gyroSlaveSettings,
                           OIS_ARR_LEN(kFuxiOisWideSunny2_gyroSlaveSettings));
    } else if (var == QCOM_CAM_OIS_VARIANT_TELE_SEMCO) {
        err = is_master
            ? ois_exec_seq(ops, d, kFuxiOisTeleSemco_gyroMasterSettings,
                           OIS_ARR_LEN(kFuxiOisTeleSemco_gyroMasterSettings))
            : ois_exec_seq(ops, d, kFuxiOisTeleSemco_gyroSlaveSettings,
                           OIS_ARR_LEN(kFuxiOisTeleSemco_gyroSlaveSettings));
    } else {
        err = is_master
            ? ois_exec_seq(ops, d, kFuxiOisWideSemco_gyroMasterSettings,
                           OIS_ARR_LEN(kFuxiOisWideSemco_gyroMasterSettings))
            : ois_exec_seq(ops, d, kFuxiOisWideSemco_gyroSlaveSettings,
                           OIS_ARR_LEN(kFuxiOisWideSemco_gyroSlaveSettings));
    }
    if (err == 0U) info->gyro_is_master = is_master ? 1U : 0U;
    return err;
}

const QcomCamOisEisParams *qcom_cam_ois_eis_params(QcomCamSensorId id)
{
    if (id == QCOM_CAM_REAR_MAIN) return &kFuxiOisEisParams[0];
    if (id == QCOM_CAM_REAR_TELE) return &kFuxiOisEisParams[1];
    return NULL;
}

uint32_t qcom_cam_lens_focal_um(QcomCamSensorId id)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:  return 5430U;
    case QCOM_CAM_FRONT:      return 2830U;
    case QCOM_CAM_REAR_ULTRA: return 1906U;
    case QCOM_CAM_REAR_TELE:  return 7060U;
    default:                  return 0U;
    }
}

uint32_t qcom_cam_lens_pitch_nm(QcomCamSensorId id)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:  return 1000U;
    case QCOM_CAM_FRONT:      return 702U;
    case QCOM_CAM_REAR_ULTRA: return 1120U;
    case QCOM_CAM_REAR_TELE:  return 1000U;
    default:                  return 0U;
    }
}

int32_t qcom_cam_gyro_sof_offset_ns(QcomCamSensorId id)
{
    const QcomCamOisEisParams *ep = qcom_cam_ois_eis_params(id);
    if (ep) return ep->gyro_sof_offset_ns;
    return (id == QCOM_CAM_REAR_ULTRA) ? -678000 : 0;
}

void qcom_cam_ois_hall_to_um_q8(QcomCamSensorId id, int16_t hall_x, int16_t hall_y,
                                int32_t *out_dx_q8, int32_t *out_dy_q8)
{
    /* hall * scale is a shift in px where the focal length is ref_focal_len_px, so the ratio of the
     * two focal lengths converts it to um on the sensor. */
    const QcomCamOisEisParams *ep = qcom_cam_ois_eis_params(id);
    const int64_t f_um = (int64_t)qcom_cam_lens_focal_um(id);
    int32_t dx = 0, dy = 0;
    if (ep && ep->ref_focal_len_px != 0U) {
        dx = (int32_t)((((int64_t)hall_x * ep->hall_x_scale_q16 * f_um) / (int64_t)ep->ref_focal_len_px) >> 8);
        dy = (int32_t)((((int64_t)hall_y * ep->hall_y_scale_q16 * f_um) / (int64_t)ep->ref_focal_len_px) >> 8);
    }
    if (out_dx_q8) *out_dx_q8 = dx;
    if (out_dy_q8) *out_dy_q8 = dy;
}

int qcom_cam_ois_parse_hall_packet(const uint8_t *buf, uint32_t len, uint64_t qtime_ns,
                                   uint64_t prev_last_ts_ns, QcomCamOisHallBatch *out_samples)
{
    if (!out_samples) return -1;
    for (size_t i = 0U; i < sizeof(*out_samples); i++) ((uint8_t *)out_samples)[i] = 0U;
    out_samples->qtime_read_ns = qtime_ns;
    if (!buf || len < FUXI_OIS_HALL_BURST_BYTES) return -1;

    const uint32_t n = (uint32_t)(buf[0] & 0x0FU);
    if (n == 0U || n > FUXI_OIS_HALL_MAX_SAMPLES) return -2;

    const uint16_t age_ticks = rd_be16(buf + 1U + 4U * n);
    const uint64_t age_ns = (age_ticks <= FUXI_OIS_MAX_AGE_TICKS)
                                ? ((uint64_t)age_ticks * FUXI_OIS_TICK_NS) : 0ULL;
    uint64_t t_latest = (qtime_ns > age_ns) ? (qtime_ns - age_ns) : qtime_ns;

    out_samples->count     = n;
    out_samples->age_ticks = age_ticks;

    for (uint32_t k = 0U; k < n; k++) {
        const uint8_t *p = buf + 1U + 4U * k;
        out_samples->samples[k].hall_x = (int16_t)rd_be16(p);
        out_samples->samples[k].hall_y = (int16_t)rd_be16(p + 2U);
        const uint64_t back_ns = (uint64_t)(n - 1U - k) * FUXI_OIS_SAMPLE_PERIOD_NS;
        out_samples->samples[k].timestamp_ns = (t_latest > back_ns) ? (t_latest - back_ns) : 0ULL;
    }

    /* Pure-integer monotonicity / jitter smoothing matching com.qti.ois.fuxi_*.so */
    if (prev_last_ts_ns != 0ULL &&
        out_samples->samples[0].timestamp_ns <= prev_last_ts_ns + FUXI_OIS_MIN_GAP_NS) {
        uint64_t end_ts = t_latest;
        const uint64_t min_end = prev_last_ts_ns + (uint64_t)n * FUXI_OIS_MIN_GAP_NS;
        if (end_ts < min_end) end_ts = min_end;
        const uint64_t span = end_ts - prev_last_ts_ns;
        for (uint32_t k = 0U; k < n; k++) {
            out_samples->samples[k].timestamp_ns =
                prev_last_ts_ns + (span * (uint64_t)(k + 1U)) / (uint64_t)n;
        }
        t_latest = out_samples->samples[n - 1U].timestamp_ns;
    }

    out_samples->latest_ts_ns = t_latest;
    return 0;
}

uint32_t qcom_cam_ois_read_hall_samples(const QcomCamOps *ops, QcomCamSensorId id,
                                        QcomCamOisChip chip, uint64_t qtime_ns,
                                        uint64_t prev_last_ts_ns, QcomCamOisHallBatch *out_samples)
{
    if (!ops || !out_samples || !qcom_cam_sensor_has_ois(id) || chip == QCOM_CAM_OIS_NONE) {
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const uint16_t fifo_reg = (chip == QCOM_CAM_OIS_BU24618)
                                  ? FUXI_OIS_HALL_FIFO_REG_BU24618
                                  : FUXI_OIS_HALL_FIFO_REG_BU24721;
    uint8_t buf[FUXI_OIS_HALL_BURST_BYTES];
    const uint32_t err = qcom_cam_cci_read_reg_burst(ops, d->cci_region, d->cci_master,
                                                     FUXI_OIS_ROHM_ADDR7, fifo_reg, 2U,
                                                     buf, FUXI_OIS_HALL_BURST_BYTES);
    if (err != 0U) return err;
    return (qcom_cam_ois_parse_hall_packet(buf, FUXI_OIS_HALL_BURST_BYTES, qtime_ns, prev_last_ts_ns, out_samples) == 0)
               ? 0U : 0xDEAD2002U;
}

uint32_t qcom_cam_ois_read_raw_gyro(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisChip chip, QcomCamOisRawGyro *out_gyro)
{
    if (!ops || !out_gyro || !qcom_cam_sensor_has_ois(id) || chip != QCOM_CAM_OIS_BU24721) {
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                               FUXI_OIS_ROHM_ADDR7, FUXI_OIS_GYRO_RAW_REG_BU24721,
                                               2U, out_gyro->raw, 8U);
    if (err != 0U) return err;
    focus_uwait(ops, 1000U); /* Official readGyroSettings delay_us = 1000 */
    out_gyro->x      = (int16_t)rd_be16(out_gyro->raw + 0U);
    out_gyro->y      = (int16_t)rd_be16(out_gyro->raw + 2U);
    out_gyro->z      = (int16_t)rd_be16(out_gyro->raw + 4U);
    out_gyro->status = (int16_t)rd_be16(out_gyro->raw + 6U);
    return 0U;
}

/* =========================================================================
 * Xiaomi 13 (fuxi) Sensor EEPROM Calibration Reader & Parser
 * Verified from com.qti.eeprom.fuxi_*.so disassembly & sensormodule bins:
 *   - Block 0 (Module): [0x00]==1, csum([0x01..0x23]) == [0x24]
 *   - Block 1 (AF)    : [0x27]==1, csum([0x28..0x42]) == [0x43]
 *                       BE16 count at 0x29, then up to six BE16 pairs of distance and DAC from 0x2B
 *   - Block 2 (AWB)   : [0x47]==1, csum([0x48..0x50]) == [0x51]
 *                       R/G @ BE16 0x4B, B/G @ BE16 0x4D, Gb/Gr @ BE16 0x4F (Q10 = *1024)
 *   - Checksum rule   : (sum % 255) + 1
 * ========================================================================= */

uint32_t qcom_cam_tele_choice = QCOM_CAM_TELE_AUTO;

void qcom_cam_eeprom_defaults(QcomCamEepromCal *out_cal)
{
    if (!out_cal) return;
    for (size_t i = 0U; i < sizeof(*out_cal); i++) ((uint8_t *)out_cal)[i] = 0U;
    out_cal->vcm_data_bits     = 10U;
    out_cal->vcm_shift         = 6U;
    out_cal->vcm_dac_max       = FUXI_VCM_DAC_MAX;
    out_cal->af_inf_dac        = FUXI_VCM_DEFAULT_INF_DAC;
    out_cal->af_macro_dac      = FUXI_VCM_DEFAULT_MACRO_DAC;
    out_cal->awb_rg_q10        = 1024U;
    out_cal->awb_bg_q10        = 1024U;
    out_cal->awb_gbgr_q10      = 1024U;
}

uint8_t qcom_cam_eeprom_checksum(const uint8_t *buf, uint32_t start, uint32_t end_inclusive)
{
    if (!buf || start > end_inclusive) return 0U;
    uint32_t sum = 0U;
    for (uint32_t i = start; i <= end_inclusive; i++) {
        sum += (uint32_t)buf[i];
    }
    return (uint8_t)((sum % 255U) + 1U);
}

int qcom_cam_eeprom_parse(QcomCamSensorId id, const uint8_t *hdr, uint32_t len, QcomCamEepromCal *out_cal)
{
    if (!hdr || !out_cal || len < FUXI_EEPROM_HDR_BYTES) return -1;
    qcom_cam_eeprom_defaults(out_cal);
    out_cal->present = 1U;

    /* Block 0: Module Info [0x00..0x24] (hdr[0x01]=vendor/moduleId, hdr[0x0C]=sensorId) */
    if (hdr[0x00U] == 0x01U && qcom_cam_eeprom_checksum(hdr, 0x01U, 0x23U) == hdr[0x24U]) {
        out_cal->module_valid  = 1U;
        out_cal->module_id     = hdr[0x01U];
        out_cal->vendor_id     = hdr[0x01U];
        out_cal->sensor_id_tag = hdr[0x0CU];
        if (id == QCOM_CAM_REAR_MAIN &&
            (hdr[0x01U] == FUXI_MOD_ID_WIDE_SUNNY_II ||
             (hdr[0x01U] == FUXI_VENDOR_ID_SUNNY && hdr[0x0CU] == FUXI_MOD_ID_WIDE_SUNNY_II))) {
            out_cal->vcm_data_bits = 12U;
            out_cal->vcm_shift     = 4U;
            out_cal->vcm_dac_max   = FUXI_VCM_DAC_MAX_12B;
        }
    }

    /* Block 1: AF Calibration [0x27..0x43] (Wide IMX800 & Tele S5K3K1) */
    if (qcom_cam_sensor_has_vcm(id) &&
        hdr[0x27U] == 0x01U &&
        qcom_cam_eeprom_checksum(hdr, 0x28U, 0x42U) == hdr[0x43U]) {
        const uint16_t d0 = rd_be16(hdr + 0x2DU);
        const uint16_t d1 = rd_be16(hdr + 0x31U);
        const uint16_t lo = (d0 < d1) ? d0 : d1;
        const uint16_t hi = (d0 < d1) ? d1 : d0;
        if (id == QCOM_CAM_REAR_MAIN && hi > FUXI_VCM_DAC_MAX && hi <= FUXI_VCM_DAC_MAX_12B) {
            out_cal->vcm_data_bits = 12U;
            out_cal->vcm_shift     = 4U;
            out_cal->vcm_dac_max   = FUXI_VCM_DAC_MAX_12B;
        }
        const uint16_t min_span = (out_cal->vcm_data_bits == 12U) ? 128U : 32U;
        if (lo >= 1U && hi <= out_cal->vcm_dac_max && (hi - lo) >= min_span) {
            out_cal->af_valid          = 1U;
            out_cal->af_inf_dac        = lo;
            out_cal->af_macro_dac      = hi;
            /* setAfCalibationinfo of com.qti.chi.override.so (0x432220): BE16 count, then BE16 distance and DAC. */
            const uint32_t cnt = rd_be16(hdr + 0x29U);
            for (uint32_t i = 0U; cnt >= 2U && cnt <= FUXI_EEPROM_AF_POINTS && i < cnt; i++) {
                out_cal->af_point_dist[i] = rd_be16(hdr + 0x2BU + 4U * i);
                out_cal->af_point_dac[i]  = rd_be16(hdr + 0x2DU + 4U * i);
                out_cal->af_point_cnt     = (uint8_t)(i + 1U);
            }
        }
    }

    /* Block 2: AWB Calibration [0x47..0x51] (all 4 sensors; golden D50 comes from Chromatix refPtV1) */
    if (hdr[0x47U] == 0x01U && qcom_cam_eeprom_checksum(hdr, 0x48U, 0x50U) == hdr[0x51U]) {
        const uint16_t rg   = rd_be16(hdr + 0x4BU);
        const uint16_t bg   = rd_be16(hdr + 0x4DU);
        const uint16_t gbgr = rd_be16(hdr + 0x4FU);
        if (rg >= 200U && rg <= 2048U && bg >= 200U && bg <= 2048U) {
            out_cal->awb_valid    = 1U;
            out_cal->awb_rg_q10   = rg;
            out_cal->awb_bg_q10   = bg;
            out_cal->awb_gbgr_q10 = (gbgr >= 512U && gbgr <= 2048U) ? gbgr : 1024U;
        }
    }

    return (out_cal->module_valid || out_cal->af_valid || out_cal->awb_valid) ? 0 : -2;
}

uint32_t qcom_cam_eeprom_find_dual_cal(const QcomCamOps *ops, QcomCamSensorId id, uint32_t from, uint32_t to,
                                       uint32_t *out_off)
{
    /* "Xiaomi" and two zero bytes as stored in com.xiaomi.dcal.*: the first 8 bytes of every block, design data too */
    static const uint8_t kStart[8] QCOM_CAM_RO_DATA = { 0xB4U, 0xF6U, 0xECU, 0x71U, 0x72U, 0xFDU, 0x6CU, 0x1CU };
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!ops || !out_off || !d || addr7 == 0U || to > 0x10000U || from >= to) return CCI2_ERR_BAD_ARG;
    *out_off = 0xFFFFFFFFU;
    uint8_t last[8] = { 0U };
    uint32_t seen = 0U;
    for (uint32_t off = from; off < to; ) {
        uint8_t in[3];
        const uint32_t chunk = (to - off >= 3U) ? 3U : (to - off);
        const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master, addr7, (uint16_t)off, 2U, in, chunk);
        if (err != 0U) return err;
        for (uint32_t i = 0U; i < chunk; i++) {
            uint32_t same = 0U;
            for (uint32_t k = 0U; k < 7U; k++) last[k] = last[k + 1U];
            last[7] = in[i];
            seen++;
            for (uint32_t k = 0U; k < 8U; k++) same += (last[k] == kStart[k]) ? 1U : 0U;
            if (seen >= 8U && same == 8U) {
                *out_off = off + i - 7U;
                return 0U;
            }
        }
        off += chunk;
    }
    return 0U;
}

uint32_t qcom_cam_eeprom_read(const QcomCamOps *ops, QcomCamSensorId id, QcomCamEepromCal *out_cal)
{
    if (!out_cal) return CCI2_ERR_BAD_ARG;
    qcom_cam_eeprom_defaults(out_cal);
    if (!ops) {
        out_cal->read_err = CCI2_ERR_BAD_ARG;
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!d || addr7 == 0U) {
        out_cal->read_err = CCI2_ERR_BAD_ARG;
        return CCI2_ERR_BAD_ARG;
    }

    uint8_t hdr[FUXI_EEPROM_HDR_BYTES];
    for (uint32_t off = 0U; off < FUXI_EEPROM_HDR_BYTES; ) {
        const uint32_t rem = FUXI_EEPROM_HDR_BYTES - off;
        /* Read in 3-byte chunks (1 CCI FIFO word = 1 status byte + 3 data bytes) */
        const uint32_t chunk = (rem >= 3U) ? 3U : rem;
        const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                                   addr7, (uint16_t)off, 2U, hdr + off, chunk);
        if (err != 0U) {
            out_cal->read_err = err;
            return err;
        }
        off += chunk;
    }

    (void)qcom_cam_eeprom_parse(id, hdr, FUXI_EEPROM_HDR_BYTES, out_cal);
    out_cal->read_err = 0U;
    return 0U;
}

static uint32_t eeprom_read_block_checked(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                          uint8_t addr7, uint16_t base_addr,
                                          uint8_t *buf, uint32_t len, int *out_flag_ok)
{
    if (out_flag_ok) *out_flag_ok = 0;
    uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                         addr7, base_addr, 2U, &buf[0], 1U);
    if (err != 0U) return err;
    if (buf[0] != 0x01U) return 0U;

    for (uint32_t off = 1U; off < len; ) {
        const uint32_t rem = len - off;
        const uint32_t chunk = (rem >= 3U) ? 3U : rem;
        err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                    addr7, (uint16_t)(base_addr + off), 2U, buf + off, chunk);
        if (err != 0U) return err;
        off += chunk;
    }
    if (out_flag_ok) *out_flag_ok = 1;
    return 0U;
}

static int parse_drift_block(const uint8_t *drift_blk, uint32_t drift_len, QcomCamOisCal *out_ois)
{
    if (!drift_blk || drift_len < FUXI_EEPROM_DRIFT_BLK_BYTES) return 0;
    if (drift_blk[0] != 0x01U) return 0;
    if (qcom_cam_eeprom_checksum(drift_blk, 1U, 36U) != drift_blk[37U]) return 0;
    for (uint32_t i = 0U; i < FUXI_OIS_DRIFT_STEPS; i++) {
        out_ois->drift_x[i] = (int16_t)rd_be16(drift_blk + 1U + i * 2U);
        out_ois->drift_y[i] = (int16_t)rd_be16(drift_blk + 19U + i * 2U);
    }
    out_ois->drift_valid = 1U;
    return 1;
}

int qcom_cam_eeprom_parse_ois_cal(QcomCamSensorId id, uint8_t module_id,
                                  const uint8_t *ois_blk, uint32_t ois_len,
                                  const uint8_t *drift_blk, uint32_t drift_len,
                                  QcomCamOisCal *out_ois)
{
    if (!out_ois || !qcom_cam_sensor_has_ois(id)) return -1;
    for (size_t i = 0U; i < sizeof(*out_ois); i++) ((uint8_t *)out_ois)[i] = 0U;

    if (id == QCOM_CAM_REAR_MAIN && module_id == FUXI_MOD_ID_WIDE_SUNNY_II) {
        out_ois->variant = QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II;
        if (ois_blk && ois_len >= FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES &&
            ois_blk[0] == 0x01U &&
            qcom_cam_eeprom_checksum(ois_blk, 1U, 74U) == ois_blk[75U]) {
            const int16_t gx = (int16_t)rd_be16(ois_blk + (0x2B93U - FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG));
            const int16_t gy = (int16_t)rd_be16(ois_blk + (0x2B95U - FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG));
            const int32_t ax = (gx < 0) ? -(int32_t)gx : (int32_t)gx;
            const int32_t ay = (gy < 0) ? -(int32_t)gy : (int32_t)gy;
            if (ax <= FUXI_OIS_GYRO_OFFSET_ABS_MAX && ay <= FUXI_OIS_GYRO_OFFSET_ABS_MAX) {
                out_ois->valid         = 1U;
                out_ois->gyro_offset_x = gx;
                out_ois->gyro_offset_y = gy;
            }
        }
        return out_ois->valid ? 0 : -2;
    }

    if (id == QCOM_CAM_REAR_MAIN) {
        out_ois->variant = QCOM_CAM_OIS_VARIANT_WIDE_SEMCO;
        if (ois_blk && ois_len >= FUXI_EEPROM_OIS_WIDE_SEMCO_BYTES &&
            ois_blk[0] == 0x01U &&
            qcom_cam_eeprom_checksum(ois_blk, 1U, 67U) == ois_blk[68U]) {
            const int16_t gx = (int16_t)rd_be16(ois_blk + (0x2BDDU - FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG));
            const int16_t gy = (int16_t)rd_be16(ois_blk + (0x2BDFU - FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG));
            const int32_t ax = (gx < 0) ? -(int32_t)gx : (int32_t)gx;
            const int32_t ay = (gy < 0) ? -(int32_t)gy : (int32_t)gy;
            if (ax <= FUXI_OIS_GYRO_OFFSET_ABS_MAX && ay <= FUXI_OIS_GYRO_OFFSET_ABS_MAX) {
                out_ois->valid         = 1U;
                out_ois->gyro_offset_x = gx;
                out_ois->gyro_offset_y = gy;
            }
            out_ois->gyro_gain_x = rd_be16(ois_blk + (0x2BEBU - FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG));
            out_ois->gyro_gain_y = rd_be16(ois_blk + (0x2BEDU - FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG));
            out_ois->gain_valid  = 1U;
        }
        (void)parse_drift_block(drift_blk, drift_len, out_ois);
        return (out_ois->valid || out_ois->drift_valid) ? 0 : -2;
    }

    /* QCOM_CAM_REAR_TELE: Semco BU24721 (0x6B) & Tele II BU24618 (0x72) share identical EEPROM map */
    out_ois->variant = (module_id == FUXI_MOD_ID_TELE_SEMCO_II)
                           ? QCOM_CAM_OIS_VARIANT_TELE_BU24618_II
                           : QCOM_CAM_OIS_VARIANT_TELE_SEMCO;
    if (ois_blk && ois_len >= FUXI_EEPROM_OIS_TELE_BYTES &&
        ois_blk[0] == 0x01U &&
        qcom_cam_eeprom_checksum(ois_blk, 1U, 67U) == ois_blk[68U]) {
        const int16_t gx = (int16_t)rd_be16(ois_blk + (0x171AU - FUXI_EEPROM_OIS_TELE_FLAG));
        const int16_t gy = (int16_t)rd_be16(ois_blk + (0x171CU - FUXI_EEPROM_OIS_TELE_FLAG));
        const int32_t ax = (gx < 0) ? -(int32_t)gx : (int32_t)gx;
        const int32_t ay = (gy < 0) ? -(int32_t)gy : (int32_t)gy;
        if (ax <= FUXI_OIS_GYRO_OFFSET_ABS_MAX && ay <= FUXI_OIS_GYRO_OFFSET_ABS_MAX) {
            out_ois->valid         = 1U;
            out_ois->gyro_offset_x = gx;
            out_ois->gyro_offset_y = gy;
        }
        out_ois->gyro_gain_x = rd_be16(ois_blk + (0x1728U - FUXI_EEPROM_OIS_TELE_FLAG));
        out_ois->gyro_gain_y = rd_be16(ois_blk + (0x172AU - FUXI_EEPROM_OIS_TELE_FLAG));
        out_ois->gain_valid  = 1U;

        /* 19-word BU24618 SRAM calibration block (EEPROM 0x1712..0x1737 -> SRAM 0x1DC0..0x1DE4) */
        const uint32_t cal_off = 0x1712U - FUXI_EEPROM_OIS_TELE_FLAG; /* 4 */
        for (uint32_t w = 0U; w < FUXI_OIS_BU24618_CALIB_WORDS; w++) {
            out_ois->bu24618_words[w] = rd_be16(ois_blk + cal_off + w * 2U);
        }
        out_ois->bu24618_valid = 1U;
    }
    (void)parse_drift_block(drift_blk, drift_len, out_ois);
    return (out_ois->valid || out_ois->drift_valid) ? 0 : -2;
}

uint32_t qcom_cam_eeprom_read_ois_cal(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint8_t module_id, QcomCamOisCal *out_ois)
{
    if (!out_ois || !ops || !qcom_cam_sensor_has_ois(id)) return CCI2_ERR_BAD_ARG;
    for (size_t i = 0U; i < sizeof(*out_ois); i++) ((uint8_t *)out_ois)[i] = 0U;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!d || addr7 == 0U) return CCI2_ERR_BAD_ARG;

    uint8_t ois_blk[FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES];
    uint8_t drift_blk[FUXI_EEPROM_DRIFT_BLK_BYTES];
    int ois_ok = 0, drift_ok = 0;

    if (id == QCOM_CAM_REAR_MAIN) {
        uint8_t eff_mod = module_id;
        if (eff_mod == FUXI_MOD_ID_WIDE_SUNNY_II) {
            const uint32_t err = eeprom_read_block_checked(ops, d, addr7,
                                                           FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG,
                                                           ois_blk, FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES, &ois_ok);
            if (err != 0U) return err;
            if (ois_ok) {
                (void)qcom_cam_eeprom_parse_ois_cal(id, eff_mod, ois_blk, FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES,
                                                    NULL, 0U, out_ois);
            }
            return 0U;
        }
        uint32_t err = eeprom_read_block_checked(ops, d, addr7,
                                                 FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG,
                                                 ois_blk, FUXI_EEPROM_OIS_WIDE_SEMCO_BYTES, &ois_ok);
        if (err != 0U) return err;
        if (!ois_ok && eff_mod != FUXI_MOD_ID_WIDE_SEMCO) {
            /* Auto-probe Sunny II OIS block if module_id was unknown and Semco flag was absent */
            err = eeprom_read_block_checked(ops, d, addr7,
                                            FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG,
                                            ois_blk, FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES, &ois_ok);
            if (err != 0U) return err;
            if (ois_ok) {
                (void)qcom_cam_eeprom_parse_ois_cal(id, FUXI_MOD_ID_WIDE_SUNNY_II,
                                                    ois_blk, FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES,
                                                    NULL, 0U, out_ois);
                return 0U;
            }
        }
        err = eeprom_read_block_checked(ops, d, addr7,
                                        FUXI_EEPROM_DRIFT_WIDE_SEMCO_FLAG,
                                        drift_blk, FUXI_EEPROM_DRIFT_BLK_BYTES, &drift_ok);
        if (err != 0U) return err;
        if (ois_ok || drift_ok) {
            (void)qcom_cam_eeprom_parse_ois_cal(id, FUXI_MOD_ID_WIDE_SEMCO,
                                                ois_ok ? ois_blk : NULL,
                                                ois_ok ? FUXI_EEPROM_OIS_WIDE_SEMCO_BYTES : 0U,
                                                drift_ok ? drift_blk : NULL,
                                                drift_ok ? FUXI_EEPROM_DRIFT_BLK_BYTES : 0U,
                                                out_ois);
        }
        return 0U;
    }

    /* QCOM_CAM_REAR_TELE */
    uint32_t err = eeprom_read_block_checked(ops, d, addr7,
                                             FUXI_EEPROM_OIS_TELE_FLAG,
                                             ois_blk, FUXI_EEPROM_OIS_TELE_BYTES, &ois_ok);
    if (err != 0U) return err;
    err = eeprom_read_block_checked(ops, d, addr7,
                                    FUXI_EEPROM_DRIFT_TELE_FLAG,
                                    drift_blk, FUXI_EEPROM_DRIFT_BLK_BYTES, &drift_ok);
    if (err != 0U) return err;
    if (ois_ok || drift_ok) {
        (void)qcom_cam_eeprom_parse_ois_cal(id, module_id,
                                            ois_ok ? ois_blk : NULL,
                                            ois_ok ? FUXI_EEPROM_OIS_TELE_BYTES : 0U,
                                            drift_ok ? drift_blk : NULL,
                                            drift_ok ? FUXI_EEPROM_DRIFT_BLK_BYTES : 0U,
                                            out_ois);
    }
    return 0U;
}

/*
 * Block 3 (LSC 17x13 mesh), com.qti.eeprom.fuxi_*.so and com.qti.sensormodule.fuxi_*.bin:
 *   - [0x00] == 0x01 valid flag, [0x01..0x6EC] 4B header + 221 * 8B mesh
 *   - [0x6ED] checksum == (sum[0x01..0x6EC] % 255) + 1
 *   - node i at 5 + 8*i: (R, Gr, Gb, B) BE16 (OV13B10 high byte mask 0x03)
 * IMX800 holds a second block at 0x0750 (checksum 0x0E3D, semco_imx800 eeprom .so 0x4638..0x4690) for the
 * 16:9 and 8K sensor modes.
 *
 * Node order: EEPROMDriverData LSCInfo (sensormodule .bin) has mirror = 1 and flip = 1 for IMX800 and
 * 0/0 for the other three. EEPROMData::FormatLSCData (camera.qcom.so 0x15b4358..0x15b45fc) then stores
 * node i at row 12 - i / 17, column 16 - i % 17, which puts the mesh in the 0x0101 = 0x03 readout order.
 */
int qcom_cam_eeprom_parse_lsc_mesh(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                                   uint16_t out_mesh[4][FUXI_EEPROM_LSC_NODES])
{
    if (!lsc_blk || !out_mesh || len < FUXI_EEPROM_LSC_BLK_BYTES) return -1;
    if (lsc_blk[0] != 0x01U) return -2;
    if (qcom_cam_eeprom_checksum(lsc_blk, 1U, 0x6ECU) != lsc_blk[0x6EDU]) return -3;

    const uint16_t mask    = (id == QCOM_CAM_REAR_ULTRA) ? 0x03FFU : 0xFFFFU;
    const uint32_t rot_180 = (id == QCOM_CAM_REAR_MAIN) ? 1U : 0U;
    for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
        const uint8_t *p = lsc_blk + 5U + i * 8U;
        const uint32_t dst = rot_180 ? (FUXI_EEPROM_LSC_NODES - 1U - i) : i;
        for (uint32_t ch = 0U; ch < 4U; ch++) {
            const uint16_t v = (uint16_t)(rd_be16(p + ch * 2U) & mask);
            if (v == 0U) return -4;
            out_mesh[ch][dst] = v;
        }
    }
    return 0;
}

/* Centre-normalized corrective gains (Q10) for the iOS calibration records and the software ISP. */
static void lsc_mesh_to_gain(const uint16_t mesh[4][FUXI_EEPROM_LSC_NODES], QcomCamLscTable *out_lsc)
{
    const uint32_t cidx = (FUXI_EEPROM_LSC_H / 2U) * FUXI_EEPROM_LSC_W + (FUXI_EEPROM_LSC_W / 2U);
    for (uint32_t ch = 0U; ch < 4U; ch++) {
        const uint32_t center = mesh[ch][cidx];
        for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
            const uint32_t v = mesh[ch][i];
            uint32_t g = (center * 1024U + (v >> 1)) / v;
            if (g < 1024U) g = 1024U;
            if (g > 4096U) g = 4096U;
            out_lsc->gain_q10[ch][i] = (uint16_t)g;
        }
    }
}

int qcom_cam_eeprom_parse_lsc(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                              QcomCamLscTable *out_lsc)
{
    if (!out_lsc) return -1;
    out_lsc->valid = 0U;
    uint16_t mesh[4][FUXI_EEPROM_LSC_NODES];
    const int rc = qcom_cam_eeprom_parse_lsc_mesh(id, lsc_blk, len, mesh);
    if (rc != 0) return rc;
    lsc_mesh_to_gain(mesh, out_lsc);
    out_lsc->valid = 1U;
    return 0;
}

uint32_t qcom_cam_eeprom_read_lsc(const QcomCamOps *ops, QcomCamSensorId id, QcomCamLscTable *out_lsc,
                                  QcomCamLscCal *out_cal)
{
    if (!out_lsc || !out_cal) return CCI2_ERR_BAD_ARG;
    out_lsc->valid    = 0U;
    out_cal->valid[0] = 0U;
    out_cal->valid[1] = 0U;
    if (!ops) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!d || addr7 == 0U) return CCI2_ERR_BAD_ARG;

    uint8_t blk[FUXI_EEPROM_LSC_BLK_BYTES];
    const uint32_t blocks = (id == QCOM_CAM_REAR_MAIN) ? 2U : 1U;
    for (uint32_t b = 0U; b < blocks; b++) {
        const uint16_t base = (b == 0U) ? (uint16_t)FUXI_EEPROM_LSC_OFF : (uint16_t)FUXI_EEPROM_LSC_EXT_OFF;
        int flag_ok = 0;
        const uint32_t err = eeprom_read_block_checked(ops, d, addr7, base, blk, FUXI_EEPROM_LSC_BLK_BYTES, &flag_ok);
        if (err != 0U) return err;
        if (flag_ok != 0 &&
            qcom_cam_eeprom_parse_lsc_mesh(id, blk, FUXI_EEPROM_LSC_BLK_BYTES, out_cal->mesh[b]) == 0) {
            out_cal->valid[b] = 1U;
        }
    }
    if (out_cal->valid[0] != 0U) {
        lsc_mesh_to_gain((const uint16_t (*)[FUXI_EEPROM_LSC_NODES])out_cal->mesh[0], out_lsc);
        out_lsc->valid = 1U;
    }
    return 0U;
}

/* =========================================================================
 * Xiaomi 13 PDAF2D (17x13 GainMaps + 8x6 DCC + float OffsetMaps),
 * IMX800 LRC/SPC (432B -> 0x7E00) & QSC (3456B -> 0x1000) EEPROM Parsers
 *
 * CRITICAL GUARD: S5K3K1 has SPCSettings.isAvailable = 0 (inert template
 * offsets 0x07A7/0x07AB overlap leftGainMap 0x0768..0x0921). NEVER read or
 * upload SPC/LRC/QSC on S5K3K1!
 * ========================================================================= */

static inline uint16_t bswap16(uint16_t v)
{
    return (uint16_t)((v >> 8) | (v << 8));
}

static inline uint32_t bswap32(uint32_t v)
{
    return ((v & 0x000000FFU) << 24) | ((v & 0x0000FF00U) << 8) |
           ((v & 0x00FF0000U) >> 8)  | ((v & 0xFF000000U) >> 24);
}

/* IEEE 754 single -> Q16. Values below 2^-16 give 0, values from 32 up set *bad. */
static int32_t f32_bits_to_q16(uint32_t bits, int *bad)
{
    const uint32_t exp = (bits >> 23) & 0xFFU;
    if (exp >= 132U) {
        *bad = 1;
        return 0;
    }
    if (exp < 111U) return 0;
    const uint32_t man = (bits & 0x7FFFFFU) | 0x800000U;
    const int32_t  v   = (int32_t)((exp >= 134U) ? (man << (exp - 134U)) : (man >> (134U - exp)));
    return (bits >> 31) ? -v : v;
}

typedef struct PdafStreamParser {
    int             is_imx800;
    uint32_t        total_len;
    uint32_t        sum;
    uint8_t         flag;
    uint8_t         csum_byte;
    uint8_t         hdr_bytes[6];
    uint8_t         dcc_hdr_bytes[6];
    uint8_t         cur_bytes[4];
    QcomCamPdafMap *map;
} PdafStreamParser;

static void pdaf_parser_init(PdafStreamParser *p, int is_imx800, QcomCamPdafMap *map)
{
    for (size_t i = 0U; i < sizeof(*p); i++) ((uint8_t *)p)[i] = 0U;
    for (size_t i = 0U; i < sizeof(*map); i++) ((uint8_t *)map)[i] = 0U;
    p->is_imx800 = is_imx800;
    p->total_len = is_imx800 ? FUXI_EEPROM_IMX800_PDAF_BYTES : FUXI_EEPROM_S5K3K1_PDAF_BYTES;
    p->map       = map;
}

static inline void pdaf_feed_u16_arr(uint16_t *dst, uint32_t rel, uint8_t b, uint8_t *scratch)
{
    if ((rel & 1U) == 0U) {
        scratch[0] = b;
    } else {
        dst[rel >> 1] = (uint16_t)(((uint16_t)scratch[0] << 8) | (uint16_t)b);
    }
}

static inline void pdaf_feed_i16_arr(int16_t *dst, uint32_t rel, uint8_t b, uint8_t *scratch)
{
    if ((rel & 1U) == 0U) {
        scratch[0] = b;
    } else {
        dst[rel >> 1] = (int16_t)(((uint16_t)scratch[0] << 8) | (uint16_t)b);
    }
}

static inline void pdaf_feed_i32_arr(int32_t *dst, uint32_t rel, uint8_t b, uint8_t *scratch)
{
    const uint32_t lane = rel & 3U;
    scratch[lane] = b;
    if (lane == 3U) {
        dst[rel >> 2] = (int32_t)rd_be32(scratch);
    }
}

static void pdaf_parser_feed(PdafStreamParser *p, uint32_t off, uint8_t b)
{
    if (off == 0U) {
        p->flag = b;
        return;
    }
    if (off == p->total_len - 1U) {
        p->csum_byte = b;
        return;
    }
    if (off >= p->total_len) return;
    p->sum += (uint32_t)b;

    if (off >= 0x0002U && off <= 0x0007U) {
        p->hdr_bytes[off - 0x0002U] = b;
    } else if (off >= 0x0008U && off < 0x01C2U) {
        pdaf_feed_u16_arr(p->map->left_gm, off - 0x0008U, b, p->cur_bytes);
    } else if (off >= 0x01C2U && off < 0x037CU) {
        pdaf_feed_u16_arr(p->map->right_gm, off - 0x01C2U, b, p->cur_bytes);
    } else if (p->is_imx800) {
        if (off >= 0x037CU && off < 0x0536U) {
            pdaf_feed_u16_arr(p->map->up_gm, off - 0x037CU, b, p->cur_bytes);
        } else if (off >= 0x0536U && off < 0x06F0U) {
            pdaf_feed_u16_arr(p->map->down_gm, off - 0x0536U, b, p->cur_bytes);
        } else if (off >= 0x06F2U && off <= 0x06F5U) {
            p->dcc_hdr_bytes[off - 0x06F2U] = b;
        } else if (off >= 0x06F6U && off < 0x0756U) {
            pdaf_feed_i16_arr(p->map->dcc_h_q, off - 0x06F6U, b, p->cur_bytes);
        } else if (off >= 0x0756U && off < 0x07B6U) {
            pdaf_feed_i16_arr(p->map->dcc_v_q, off - 0x0756U, b, p->cur_bytes);
        } else if (off >= 0x0943U && off < 0x0A03U) {
            pdaf_feed_i32_arr(p->map->off_cal1_h_q16, off - 0x0943U, b, p->cur_bytes);
        } else if (off >= 0x0A03U && off < 0x0AC3U) {
            pdaf_feed_i32_arr(p->map->off_cal2_h_q16, off - 0x0A03U, b, p->cur_bytes);
        } else if (off >= 0x0AC3U && off < 0x0B83U) {
            pdaf_feed_i32_arr(p->map->off_cal2_v_q16, off - 0x0AC3U, b, p->cur_bytes);
        } else if (off >= 0x0B83U && off < 0x0C43U) {
            pdaf_feed_i32_arr(p->map->off_cal0_h_q16, off - 0x0B83U, b, p->cur_bytes);
        }
    } else {
        if (off >= 0x037CU && off <= 0x0381U) {
            p->dcc_hdr_bytes[off - 0x037CU] = b;
        } else if (off >= 0x0382U && off < 0x03E2U) {
            pdaf_feed_i16_arr(p->map->dcc_h_q, off - 0x0382U, b, p->cur_bytes);
        }
    }
}

static int pdaf_parser_finish(PdafStreamParser *p)
{
    QcomCamPdafMap *m = p->map;
    if (p->flag != 0x01U) return -2;
    const uint8_t expected_csum = (uint8_t)((p->sum % 255U) + 1U);
    if (expected_csum != p->csum_byte) return -3;

    uint16_t ver   = rd_be16(p->hdr_bytes + 0U);
    uint16_t gm_w  = rd_be16(p->hdr_bytes + 2U);
    uint16_t gm_h  = rd_be16(p->hdr_bytes + 4U);
    uint16_t qfmt  = p->is_imx800 ? 4U : rd_be16(p->dcc_hdr_bytes + 0U);
    uint16_t dcc_w = rd_be16(p->dcc_hdr_bytes + (p->is_imx800 ? 0U : 2U));
    uint16_t dcc_h = rd_be16(p->dcc_hdr_bytes + (p->is_imx800 ? 2U : 4U));

    /* Runtime endianness self-check guard (spec §2.1) */
    uint8_t le_fallback = 0U;
    if (gm_w == 0x1100U && gm_h == 0x0D00U) {
        le_fallback = 1U;
        ver   = bswap16(ver);
        gm_w  = bswap16(gm_w);
        gm_h  = bswap16(gm_h);
        if (!p->is_imx800) qfmt = bswap16(qfmt);
        dcc_w = bswap16(dcc_w);
        dcc_h = bswap16(dcc_h);
        for (uint32_t i = 0U; i < FUXI_EEPROM_PDAF_GM_NODES; i++) {
            m->left_gm[i]  = bswap16(m->left_gm[i]);
            m->right_gm[i] = bswap16(m->right_gm[i]);
            if (p->is_imx800) {
                m->up_gm[i]   = bswap16(m->up_gm[i]);
                m->down_gm[i] = bswap16(m->down_gm[i]);
            }
        }
        for (uint32_t i = 0U; i < FUXI_EEPROM_PDAF_DCC_NODES; i++) {
            m->dcc_h_q[i] = (int16_t)bswap16((uint16_t)m->dcc_h_q[i]);
            if (p->is_imx800) {
                m->dcc_v_q[i]        = (int16_t)bswap16((uint16_t)m->dcc_v_q[i]);
                m->off_cal0_h_q16[i] = (int32_t)bswap32((uint32_t)m->off_cal0_h_q16[i]);
                m->off_cal1_h_q16[i] = (int32_t)bswap32((uint32_t)m->off_cal1_h_q16[i]);
                m->off_cal2_h_q16[i] = (int32_t)bswap32((uint32_t)m->off_cal2_h_q16[i]);
                m->off_cal2_v_q16[i] = (int32_t)bswap32((uint32_t)m->off_cal2_v_q16[i]);
            }
        }
    }

    if (gm_w != FUXI_EEPROM_PDAF_GM_W || gm_h != FUXI_EEPROM_PDAF_GM_H ||
        dcc_w != FUXI_EEPROM_PDAF_DCC_W || dcc_h != FUXI_EEPROM_PDAF_DCC_H) {
        return -4;
    }

    const uint32_t cidx = (FUXI_EEPROM_PDAF_GM_H / 2U) * FUXI_EEPROM_PDAF_GM_W +
                          (FUXI_EEPROM_PDAF_GM_W / 2U);
    if (m->left_gm[cidx] == 0U || m->right_gm[cidx] == 0U) {
        return -5;
    }

    /* The offset maps hold floats: isUnitTransformNeed is 0 in PDAF2D of both IMX800 sensor modules, and
     * camera.qcom.so 0x15b7010..0x15b7028 then takes the 32 bits as a float in phase units. */
    int bad = p->is_imx800 ? 0 : 1;
    int32_t *const maps[4] = { m->off_cal0_h_q16, m->off_cal1_h_q16, m->off_cal2_h_q16, m->off_cal2_v_q16 };
    for (uint32_t k = 0U; p->is_imx800 && k < 4U; k++) {
        for (uint32_t i = 0U; i < FUXI_EEPROM_PDAF_DCC_NODES; i++) maps[k][i] = f32_bits_to_q16((uint32_t)maps[k][i], &bad);
    }

    m->version      = ver;
    m->gm_w         = gm_w;
    m->gm_h         = gm_h;
    m->dcc_w        = dcc_w;
    m->dcc_h        = dcc_h;
    m->le_fallback  = le_fallback;
    m->has_vert     = p->is_imx800 ? 1U : 0U;
    m->has_offsets  = bad ? 0U : 1U;
    m->dcc_q_format = (qfmt >= 1U && qfmt <= 12U) ? (uint8_t)qfmt : 4U;
    m->valid        = 1U;
    return 0;
}

int qcom_cam_eeprom_parse_pdaf(QcomCamSensorId id, const uint8_t *blk, uint32_t len,
                               QcomCamPdafMap *out_map)
{
    if (!out_map || !blk) return -1;
    if (id != QCOM_CAM_REAR_MAIN && id != QCOM_CAM_REAR_TELE) return -1;
    const int is_imx800 = (id == QCOM_CAM_REAR_MAIN) ? 1 : 0;
    const uint32_t need = is_imx800 ? FUXI_EEPROM_IMX800_PDAF_BYTES : FUXI_EEPROM_S5K3K1_PDAF_BYTES;
    if (len < need) {
        out_map->valid = 0U;
        return -1;
    }
    PdafStreamParser p;
    pdaf_parser_init(&p, is_imx800, out_map);
    for (uint32_t off = 0U; off < need; off++) {
        pdaf_parser_feed(&p, off, blk[off]);
    }
    const int rc = pdaf_parser_finish(&p);
    if (rc != 0) out_map->valid = 0U;
    return rc;
}

int qcom_cam_eeprom_parse_imx800_lrc(const uint8_t *lrc_blk, uint32_t len,
                                     uint8_t out_lrc[FUXI_IMX800_LRC_BYTES])
{
    if (!lrc_blk || !out_lrc || len < FUXI_EEPROM_IMX800_LRC_BLK_BYTES) return -1;
    if (lrc_blk[0] != 0x01U) return -2;
    if (qcom_cam_eeprom_checksum(lrc_blk, 1U, FUXI_EEPROM_IMX800_LRC_BLK_BYTES - 2U) !=
        lrc_blk[FUXI_EEPROM_IMX800_LRC_BLK_BYTES - 1U]) {
        return -3;
    }
    const uint32_t data_off = FUXI_EEPROM_IMX800_LRC_DATA - FUXI_EEPROM_IMX800_LRC_FLAG; /* 6 */
    for (uint32_t i = 0U; i < FUXI_IMX800_LRC_BYTES; i++) {
        out_lrc[i] = lrc_blk[data_off + i];
    }
    return 0;
}

int qcom_cam_eeprom_parse_imx800_qsc(const uint8_t *qsc_blk, uint32_t len,
                                     uint8_t out_qsc[FUXI_IMX800_QSC_BYTES])
{
    if (!qsc_blk || !out_qsc || len < FUXI_EEPROM_IMX800_QSC_BLK_BYTES) return -1;
    if (qsc_blk[0] != 0x01U) return -2;
    if (qcom_cam_eeprom_checksum(qsc_blk, 1U, FUXI_EEPROM_IMX800_QSC_BLK_BYTES - 2U) !=
        qsc_blk[FUXI_EEPROM_IMX800_QSC_BLK_BYTES - 1U]) {
        return -3;
    }
    const uint32_t data_off = FUXI_EEPROM_IMX800_QSC_DATA - FUXI_EEPROM_IMX800_QSC_FLAG; /* 2 */
    for (uint32_t i = 0U; i < FUXI_IMX800_QSC_BYTES; i++) {
        out_qsc[i] = qsc_blk[data_off + i];
    }
    return 0;
}

/* Stream-read a PDAF2D block in 60 B CCI bursts (keeps kernel stack < 256 B). */
static uint32_t eeprom_stream_read_pdaf_map(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                            uint8_t addr7, uint16_t base_addr, int is_imx800,
                                            QcomCamPdafMap *out_map)
{
    PdafStreamParser p;
    pdaf_parser_init(&p, is_imx800, out_map);

    uint8_t flag = 0U;
    uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                         addr7, base_addr, 2U, &flag, 1U);
    if (err != 0U) return err;
    if (flag != 0x01U) return 0U;
    pdaf_parser_feed(&p, 0U, flag);

    uint8_t chunk[60];
    for (uint32_t off = 1U; off < p.total_len; ) {
        const uint32_t rem = p.total_len - off;
        const uint32_t n   = (rem > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : rem;
        err = qcom_cam_cci_read_reg_burst(ops, d->cci_region, d->cci_master,
                                          addr7, (uint16_t)(base_addr + off), 2U, chunk, n);
        if (err != 0U) {
            out_map->valid = 0U;
            return err;
        }
        for (uint32_t k = 0U; k < n; k++) {
            pdaf_parser_feed(&p, off + k, chunk[k]);
        }
        off += n;
    }
    if (pdaf_parser_finish(&p) != 0) {
        out_map->valid = 0U;
    }
    return 0U;
}

/* Stream-read a contiguous EEPROM data block with flag + checksum verification into out_data. */
static uint32_t eeprom_stream_read_raw_blk(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                           uint8_t addr7, uint16_t flag_addr, uint32_t blk_bytes,
                                           uint32_t data_off, uint32_t data_len,
                                           uint8_t *out_data, uint8_t *out_valid)
{
    *out_valid = 0U;
    uint8_t flag = 0U;
    uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                         addr7, flag_addr, 2U, &flag, 1U);
    if (err != 0U) return err;
    if (flag != 0x01U) return 0U;

    uint32_t sum = 0U;
    uint8_t csum_byte = 0U;
    uint8_t chunk[60];
    for (uint32_t off = 1U; off < blk_bytes; ) {
        const uint32_t rem = blk_bytes - off;
        const uint32_t n   = (rem > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : rem;
        err = qcom_cam_cci_read_reg_burst(ops, d->cci_region, d->cci_master,
                                          addr7, (uint16_t)(flag_addr + off), 2U, chunk, n);
        if (err != 0U) return err;
        for (uint32_t k = 0U; k < n; k++) {
            const uint32_t cur = off + k;
            if (cur == blk_bytes - 1U) {
                csum_byte = chunk[k];
            } else {
                sum += (uint32_t)chunk[k];
                if (cur >= data_off && cur < data_off + data_len) {
                    out_data[cur - data_off] = chunk[k];
                }
            }
        }
        off += n;
    }
    if ((uint8_t)((sum % 255U) + 1U) == csum_byte) {
        *out_valid = 1U;
    }
    return 0U;
}

/* Quad pixel calibration of the front module, layout of com.qti.eeprom.fuxi_sunny_ov32c_gt24p64e_front_eeprom.so 0x407c */
uint32_t qcom_cam_eeprom_read_ov32c_qsc(const QcomCamOps *ops, uint8_t out[FUXI_OV32C_QSC_BYTES], uint8_t *out_valid)
{
    if (!ops || !out || !out_valid) return CCI2_ERR_BAD_ARG;
    return eeprom_stream_read_raw_blk(ops, qcom_cam_sensor_desc(QCOM_CAM_FRONT), FUXI_EEPROM_FRONT_ADDR7,
                                      FUXI_EEPROM_OV32C_QSC_FLAG, FUXI_EEPROM_OV32C_QSC_BLK_BYTES,
                                      FUXI_EEPROM_OV32C_QSC_DATA - FUXI_EEPROM_OV32C_QSC_FLAG,
                                      FUXI_OV32C_QSC_BYTES, out, out_valid);
}

uint32_t qcom_cam_eeprom_read_pdaf(const QcomCamOps *ops, QcomCamSensorId id, QcomCamPdafCal *out_cal)
{
    if (!out_cal) return CCI2_ERR_BAD_ARG;
    for (size_t i = 0U; i < sizeof(*out_cal); i++) ((uint8_t *)out_cal)[i] = 0U;
    if (!ops || (id != QCOM_CAM_REAR_MAIN && id != QCOM_CAM_REAR_TELE)) {
        return CCI2_ERR_BAD_ARG;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!d || addr7 == 0U) return CCI2_ERR_BAD_ARG;

    if (id == QCOM_CAM_REAR_TELE) {
        /* CRITICAL GUARD: S5K3K1 SPCSettings.isAvailable = 0! Never read LRC/QSC/Ext OTP! */
        out_cal->spc_available = 0U;
        out_cal->lrc_valid     = 0U;
        out_cal->qsc_valid     = 0U;
        return eeprom_stream_read_pdaf_map(ops, d, addr7, FUXI_EEPROM_S5K3K1_PDAF_BASE,
                                           0, &out_cal->primary);
    }

    /* QCOM_CAM_REAR_MAIN (IMX800): Primary PDAF2D + Ext OTP (+0x3B61) + LRC + QSC */
    out_cal->spc_available = 1U;
    uint32_t err = eeprom_stream_read_pdaf_map(ops, d, addr7, FUXI_EEPROM_IMX800_PDAF_PRI_BASE,
                                               1, &out_cal->primary);
    if (err != 0U) return err;

    err = eeprom_stream_read_pdaf_map(ops, d, addr7, FUXI_EEPROM_IMX800_PDAF_EXT_BASE,
                                      1, &out_cal->ext);
    if (err != 0U) return err;

    err = eeprom_stream_read_raw_blk(ops, d, addr7,
                                     FUXI_EEPROM_IMX800_LRC_FLAG, FUXI_EEPROM_IMX800_LRC_BLK_BYTES,
                                     FUXI_EEPROM_IMX800_LRC_DATA - FUXI_EEPROM_IMX800_LRC_FLAG,
                                     FUXI_IMX800_LRC_BYTES, out_cal->lrc, &out_cal->lrc_valid);
    if (err != 0U) return err;

    return eeprom_stream_read_raw_blk(ops, d, addr7,
                                      FUXI_EEPROM_IMX800_QSC_FLAG, FUXI_EEPROM_IMX800_QSC_BLK_BYTES,
                                      FUXI_EEPROM_IMX800_QSC_DATA - FUXI_EEPROM_IMX800_QSC_FLAG,
                                      FUXI_IMX800_QSC_BYTES, out_cal->qsc, &out_cal->qsc_valid);
}

/* =========================================================================
 * Unified Single-Master N+2 Hardware AE + Chromatix Anti-Banding Controller
 *
 * Eliminates dual-AE oscillation completely: owns shutter_lines, analog_gain,
 * sensor_dgain, and frame-synchronized residual isp_dgain via a 4-slot N+2
 * pipeline delay queue. Strictly enforces exposure_lines <= FLL - margin so
 * live viewfinder & video recording never stall or drop below 30/60 FPS.
 * ========================================================================= */

static uint32_t ae_log2_q8(uint64_t v)
{
    if (v <= 1ULL) return 0U;
    uint32_t msb = 0U;
    uint64_t t = v;
    while (t > 1ULL) {
        t >>= 1;
        msb++;
    }
    uint32_t frac_q8;
    if (msb >= 8U) {
        frac_q8 = (uint32_t)((v >> (msb - 8U)) & 0xFFULL);
    } else {
        frac_q8 = (uint32_t)((v << (8U - msb)) & 0xFFULL);
    }
    const uint32_t corr = (frac_q8 * (256U - frac_q8)) / 768U;
    return (msb << 8) + frac_q8 + corr;
}

/* Illuminance of the scene for the LuxLevel of iOS, in lux: E = C N^2 / (t S), the equation of incident light meters.
 * C = 250 is what Sekonic states for its flat receptor. For ISO 2720 a range of 240 to 400 is quoted, which would make the
 * result up to 1.6 times as large; the text of the standard has not been read. No lux constant was found in the official libraries.
 * aecxstartup of IMX800 pairs a light sensor with exposures for the start: 0..10 lux 2.147e10 ns x gain, 11..1999 lux 8e7,
 * 2000..20000 lux 5e6. This gives 0.75, 202 and 3240 lux for them; C between 154 and 1543 fits those ranges.
 * t S is the exposure that brings the frame to LuxSA_Target, the one the lux index is made of, at the ISO 50 of
 * gain 1 (aecxarbitration 0x160). The f-number is that of the sensor module. exp_q8: ns x gain in Q8. */
static uint32_t ae_lux(QcomCamSensorId id, uint64_t exp_q8, uint32_t luma8)
{
    static const uint16_t kN2x100[4] QCOM_CAM_RO_DATA = {
        [QCOM_CAM_REAR_MAIN] = 324U, [QCOM_CAM_FRONT] = 400U, [QCOM_CAM_REAR_ULTRA] = 484U, [QCOM_CAM_REAR_TELE] = 400U,
    };
    const uint64_t t50_q8 = exp_q8 * QCOM_CAM_AE_LUX_TARGET / (luma8 ? luma8 : 1U);
    /* 250 / 50 x N^2 x 1e9 ns, Q8 */
    const uint64_t lux = (uint64_t)kN2x100[(uint32_t)id & 3U] * 50000000ULL * 256ULL / (t50_q8 ? t50_q8 : 1ULL);
    return (lux < 1ULL) ? 1U : (lux > 1000000ULL) ? 1000000U : (uint32_t)lux;
}

static void ae_seed_pending(QcomCamAeState *ae)
{
    for (uint32_t i = 0U; i < 4U; i++) {
        ae->pending[i].frame_seq       = i;
        ae->pending[i].shutter_lines   = ae->cur_lines;
        ae->pending[i].shutter_ns      = ae->cur_shutter_ns;
        ae->pending[i].analog_gain_q8  = ae->cur_gain_q8;
        ae->pending[i].sensor_dgain_q8 = ae->cur_sensor_dgain_q8;
        ae->pending[i].isp_dgain_q8    = ae->cur_isp_dgain_q8;
    }
    ae->applied_lines           = ae->cur_lines;
    ae->applied_shutter_ns      = ae->cur_shutter_ns;
    ae->applied_gain_q8         = ae->cur_gain_q8;
    ae->applied_sensor_dgain_q8 = ae->cur_sensor_dgain_q8;
    ae->applied_isp_dgain_q8    = ae->cur_isp_dgain_q8;
}

void qcom_cam_ae_compute_band_steps(uint64_t pixel_clk_hz, uint32_t line_length_pclk,
                                    uint32_t *out_50hz, uint32_t *out_60hz)
{
    uint32_t b50 = 0U, b60 = 0U;
    if (pixel_clk_hz > 0ULL && line_length_pclk > 0U) {
        const uint64_t llp = (uint64_t)line_length_pclk;
        b50 = (uint32_t)((pixel_clk_hz + 50ULL * llp) / (100ULL * llp));
        b60 = (uint32_t)((pixel_clk_hz + 60ULL * llp) / (120ULL * llp));
    }
    if (out_50hz) *out_50hz = b50;
    if (out_60hz) *out_60hz = b60;
}

static const QcomCamSensorModeDesc *ae_mode_desc(const QcomCamAeState *ae)
{
    return qcom_cam_sensor_mode_desc(ae->sensor_id, ae->mode_id);
}

/* Round exposure down to the sensor's line granularity, staying at or above the mode minimum. */
static uint32_t ae_align_lines(const QcomCamAeState *ae, uint32_t lines)
{
    if (ae->line_step > 1U) lines -= lines % ae->line_step;
    return (lines < ae->min_lines) ? ae->min_lines : lines;
}

void qcom_cam_ae_init(QcomCamAeState *ae, QcomCamSensorId id, QcomCamModeId mode,
                      QcomCamAntibandingMode antiband)
{
    if (!ae) return;
    for (size_t i = 0U; i < sizeof(*ae); i++) ((uint8_t *)ae)[i] = 0U;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(id, mode);
    ae->sensor_id           = id;
    ae->mode_id             = mode;
    ae->antiband            = antiband;
    ae->metering_mode       = QCOM_CAM_AE_METER_CENTER;
    ae->auto_enabled        = 1U;
    ae->target_luma10       = 256U;
    ae->cur_sensor_dgain_q8 = 256U;
    ae->cur_isp_dgain_q8    = 256U;
    ae->lux_idx             = 240U;
    ae->target_luma8        = qcom_cam_chromatix_ae_target_luma8(id, 240U, 0);
    if (!d || !m) {
        ae->line_time_ns = 10000U;
        ae->min_lines    = 4U;
        ae->max_lines    = 1000U;
        ae->cur_lines    = 500U;
        ae->cur_gain_q8  = 4U * 256U;
        ae->max_gain_q8  = 16U * 256U;
        ae->min_gain_q8  = 256U;
        ae->line_step    = 1U;
        ae->cur_shutter_ns = (uint64_t)ae->cur_lines * (uint64_t)ae->line_time_ns;
        ae->est_lux        = ae_lux(id, ae->cur_shutter_ns * ae->cur_gain_q8, QCOM_CAM_AE_LUX_TARGET);
        ae_seed_pending(ae);
        return;
    }
    if (m->pixel_clk_hz > 0ULL && m->line_length_pclk > 0U) {
        ae->line_time_ns = (uint32_t)(((uint64_t)m->line_length_pclk * 1000000000ULL) / m->pixel_clk_hz);
    }
    if (ae->line_time_ns == 0U && m->frame_length_lines > 0U && m->max_fps > 0U) {
        ae->line_time_ns = (uint32_t)(1000000000ULL / ((uint64_t)m->frame_length_lines * (uint64_t)m->max_fps));
    }
    if (ae->line_time_ns == 0U) ae->line_time_ns = 10000U;

    QcomCamSensorAeLimits lim;
    qcom_cam_sensor_ae_limits(id, m, &lim);
    ae->min_lines   = lim.min_lines;
    ae->line_step   = lim.line_step;
    ae->min_gain_q8 = lim.min_gain_q8;
    ae->max_lines = (m->frame_length_lines > d->exposure_margin)
                        ? (m->frame_length_lines - d->exposure_margin) : ae->min_lines;
    /* Exact FLL-invariant half-mains-period line steps from sensor pixel clock (afd_eis_fd_spec.md §1.5). */
    if (m->pixel_clk_hz > 0ULL && m->line_length_pclk > 0U) {
        qcom_cam_ae_compute_band_steps(m->pixel_clk_hz, m->line_length_pclk,
                                       &ae->band_step_50hz, &ae->band_step_60hz);
    } else {
        const uint32_t lps = m->frame_length_lines * m->max_fps;
        ae->band_step_50hz = (lps + 50U) / 100U;
        ae->band_step_60hz = (lps + 60U) / 120U;
    }
    ae->max_gain_q8 = lim.max_gain_q8;
    uint32_t start_l = ae->band_step_50hz;
    if (start_l > ae->max_lines) start_l = ae->max_lines;
    ae->cur_lines      = ae_align_lines(ae, start_l);
    ae->cur_gain_q8    = 4U * 256U;
    ae->cur_shutter_ns = (uint64_t)ae->cur_lines * (uint64_t)ae->line_time_ns;
    ae->est_lux        = ae_lux(id, ae->cur_shutter_ns * ae->cur_gain_q8, QCOM_CAM_AE_LUX_TARGET);
    ae_seed_pending(ae);
}

void qcom_cam_ae_update_dynamic_fll(QcomCamAeState *ae, uint32_t new_frame_length_lines)
{
    if (!ae || new_frame_length_lines == 0U) return;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(ae->sensor_id);
    const uint32_t margin = d ? (uint32_t)d->exposure_margin : 8U;
    const uint32_t new_max = (new_frame_length_lines > margin)
                                 ? (new_frame_length_lines - margin) : ae->min_lines;
    ae->max_lines = (new_max >= ae->min_lines) ? new_max : ae->min_lines;
    /* band_step_50hz and band_step_60hz depend ONLY on pixel_clk_hz / line_length_pclk
     * and stay strictly invariant across dynamic FPS / VBLANK extension! */
}

void qcom_cam_ae_set_antibanding(QcomCamAeState *ae, QcomCamAntibandingMode antiband)
{
    if (!ae) return;
    ae->antiband = antiband;
    ae->settled  = 0U;
}

void qcom_cam_ae_apply_hw_afd(QcomCamAeState *ae, QcomCamAntibandingMode detected_mode)
{
    if (!ae) return;
    if (ae->antiband != detected_mode) {
        ae->antiband = detected_mode;
        ae->settled  = 0U;
    }
}

void qcom_cam_ae_set_auto(QcomCamAeState *ae, int auto_enable)
{
    if (!ae) return;
    ae->auto_enabled = auto_enable ? 1U : 0U;
    if (auto_enable) {
        ae->manual_mode = 0U;
        ae->settled     = 0U;
    }
}

void qcom_cam_ae_set_lock(QcomCamAeState *ae, int lock)
{
    if (!ae) return;
    ae->locked = lock ? 1U : 0U;
}

void qcom_cam_ae_set_bias(QcomCamAeState *ae, int32_t ev_bias_q8)
{
    if (!ae) return;
    if (ev_bias_q8 < -1536) ev_bias_q8 = -1536;
    if (ev_bias_q8 >  1536) ev_bias_q8 =  1536;
    ae->ev_bias_q8 = ev_bias_q8;
    ae->settled    = 0U;
}

int qcom_cam_ae_set_roi(QcomCamAeState *ae, const QcomCamAeRoi *roi)
{
    if (!ae) return -1;
    if (!roi || roi->w_q16 == 0U || roi->h_q16 == 0U) {
        ae->roi_active    = 0U;
        ae->metering_mode = QCOM_CAM_AE_METER_CENTER;
        ae->settled       = 0U;
        return 0;
    }
    QcomCamAeRoi r = *roi;
    if (r.w_q16 < 4096U) r.w_q16 = 4096U;
    if (r.h_q16 < 4096U) r.h_q16 = 4096U;
    if (r.w_q16 > 65536U) r.w_q16 = 65536U;
    if (r.h_q16 > 65536U) r.h_q16 = 65536U;
    if (r.x_q16 > 65536U - r.w_q16) r.x_q16 = 65536U - r.w_q16;
    if (r.y_q16 > 65536U - r.h_q16) r.y_q16 = 65536U - r.h_q16;
    if (r.weight == 0U) r.weight = 1000U;
    ae->roi           = r;
    ae->roi_active    = 1U;
    ae->metering_mode = QCOM_CAM_AE_METER_ROI;
    ae->settled       = 0U;
    return 0;
}

void qcom_cam_ae_set_metering(QcomCamAeState *ae, QcomCamAeMeterMode mode)
{
    if (!ae) return;
    if (mode > QCOM_CAM_AE_METER_ROI) mode = QCOM_CAM_AE_METER_CENTER;
    ae->metering_mode = mode;
    if (mode != QCOM_CAM_AE_METER_ROI) {
        ae->roi_active = 0U;
    }
    ae->settled = 0U;
}

void qcom_cam_ae_set_max_gain(QcomCamAeState *ae, uint32_t max_gain_q8)
{
    if (!ae) return;
    QcomCamSensorAeLimits lim;
    qcom_cam_sensor_ae_limits(ae->sensor_id, ae_mode_desc(ae), &lim);
    if (max_gain_q8 < lim.min_gain_q8) max_gain_q8 = lim.min_gain_q8;
    if (max_gain_q8 > lim.max_gain_q8) max_gain_q8 = lim.max_gain_q8;
    ae->max_gain_q8 = max_gain_q8;
    ae->settled     = 0U;
}

void qcom_cam_ae_set_manual(QcomCamAeState *ae, uint64_t shutter_ns, uint32_t again_q8)
{
    if (!ae) return;
    const uint32_t lt = ae->line_time_ns ? ae->line_time_ns : 10000U;
    uint32_t lines = (shutter_ns > 0ULL) ? (uint32_t)((shutter_ns + (lt >> 1)) / lt) : ae->cur_lines;
    if (lines < ae->min_lines) lines = ae->min_lines;
    if (ae->max_lines > 0U && lines > ae->max_lines) lines = ae->max_lines;
    lines = ae_align_lines(ae, lines);

    uint32_t g = again_q8;
    if (g < ae->min_gain_q8) g = ae->min_gain_q8;
    if (ae->max_gain_q8 > 0U && g > ae->max_gain_q8) g = ae->max_gain_q8;
    const uint16_t reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), g);
    uint32_t hw_g = qcom_cam_sensor_gain_reg_to_q8(ae->sensor_id, ae_mode_desc(ae), reg);
    if (hw_g < 256U) hw_g = 256U;

    ae->manual_mode         = 1U;
    ae->adrc_q8             = 256U;
    ae->auto_enabled        = 0U;
    ae->settled             = 1U;
    ae->cur_lines           = lines;
    ae->cur_gain_q8         = hw_g;
    ae->cur_shutter_ns      = (uint64_t)lines * (uint64_t)lt;
    ae->cur_sensor_dgain_q8 = 256U;
    ae->cur_isp_dgain_q8    = 256U;
    ae_seed_pending(ae);
}

uint32_t qcom_cam_ae_frame_isp_dgain_q8(const QcomCamAeState *ae, uint32_t frame_seq)
{
    if (!ae) return 256U;
    const uint32_t dg = ae->pending[frame_seq & 3U].isp_dgain_q8;
    return dg ? dg : 256U;
}

/* Split an exposure (lines x gain_q8) into shutter lines, analog gain and ISP digital gain. */
static void ae_split_exposure(const QcomCamAeState *ae, uint64_t e_next, uint32_t *out_lines,
                              uint32_t *out_gain_q8, uint32_t *out_dgain_q8)
{
    const uint32_t lt        = ae->line_time_ns ? ae->line_time_ns : 10000U;
    const uint64_t e_max_hw  = (uint64_t)ae->max_lines * (uint64_t)ae->max_gain_q8;

    /* Walk the official Chromatix DefaultExpTable knees to split shutter vs analog gain */
    const uint64_t e_hw_tgt = (e_next <= e_max_hw) ? e_next : e_max_hw;
    const uint32_t n_knees  = qcom_cam_chromatix_ae_exp_knee_count(ae->sensor_id);
    uint32_t new_lines = ae->min_lines;
    uint32_t new_gain  = ae->min_gain_q8;
    uint32_t prev_kl = ae->min_lines;
    uint32_t prev_kg = ae->min_gain_q8;
    int split_done = 0;

    for (uint32_t k = 0U; k < n_knees; k++) {
        uint32_t kg = 256U, kexp_ns = 10000000U;
        qcom_cam_chromatix_ae_exp_knee(ae->sensor_id, k, &kg, &kexp_ns);
        uint32_t kl = (kexp_ns + (lt >> 1)) / lt;
        if (kl < ae->min_lines) kl = ae->min_lines;
        if (kl > ae->max_lines) kl = ae->max_lines;
        if (kg < ae->min_gain_q8) kg = ae->min_gain_q8;
        if (kg > ae->max_gain_q8) kg = ae->max_gain_q8;

        const uint64_t k_prod = (uint64_t)kl * (uint64_t)kg;
        if (e_hw_tgt <= k_prod) {
            /* Ramp lines first up to kl at prev_kg, then ramp gain at kl */
            const uint64_t line_cap_prod = (uint64_t)kl * (uint64_t)prev_kg;
            if (e_hw_tgt <= line_cap_prod) {
                new_gain  = prev_kg;
                new_lines = (uint32_t)((e_hw_tgt + (prev_kg >> 1)) / prev_kg);
                if (new_lines < prev_kl) new_lines = prev_kl;
                if (new_lines > kl)      new_lines = kl;
            } else {
                new_lines = kl;
                new_gain  = (uint32_t)((e_hw_tgt + (kl >> 1)) / kl);
                if (new_gain < prev_kg) new_gain = prev_kg;
                if (new_gain > kg)      new_gain = kg;
            }
            split_done = 1;
            break;
        }
        prev_kl = kl;
        prev_kg = kg;
    }
    if (!split_done) {
        new_lines = ae->max_lines;
        new_gain  = ae->max_gain_q8;
    }

    /* Official 50/60 Hz anti-banding quantization: snap lines >= T_half to N * T_half */
    uint32_t step = 0U;
    if (ae->antiband == QCOM_CAM_ANTIBAND_50HZ)      step = ae->band_step_50hz;
    else if (ae->antiband == QCOM_CAM_ANTIBAND_60HZ) step = ae->band_step_60hz;

    if (step > 0U && new_lines >= step && ae->max_lines >= step) {
        uint32_t kb = new_lines / step;
        const uint32_t max_kb = ae->max_lines / step;
        if (kb < 1U) kb = 1U;
        if (kb > max_kb) kb = max_kb;
        new_lines = kb * step;
        new_gain  = (uint32_t)((e_hw_tgt + (new_lines >> 1)) / new_lines);
    }

    if (new_lines < ae->min_lines) new_lines = ae->min_lines;
    if (new_lines > ae->max_lines) new_lines = ae->max_lines;
    const uint32_t aligned_lines = ae_align_lines(ae, new_lines);
    if (aligned_lines != new_lines) {
        new_lines = aligned_lines;
        new_gain  = (uint32_t)((e_hw_tgt + (new_lines >> 1)) / new_lines);
    }
    if (new_gain < ae->min_gain_q8) new_gain  = ae->min_gain_q8;
    if (new_gain > ae->max_gain_q8) new_gain = ae->max_gain_q8;

    /* Quantize analog gain to exact sensor register and absorb fractional error into residual ISP dgain */
    const uint16_t new_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), new_gain);
    uint32_t hw_gain_q8    = qcom_cam_sensor_gain_reg_to_q8(ae->sensor_id, ae_mode_desc(ae), new_reg);
    if (hw_gain_q8 < 256U) hw_gain_q8 = 256U;

    const uint64_t hw_prod = (uint64_t)new_lines * (uint64_t)hw_gain_q8;
    uint32_t res_dgain_q8 = (hw_prod > 0ULL)
                                ? (uint32_t)((e_next * 256ULL + (hw_prod >> 1)) / hw_prod)
                                : 256U;
    if (res_dgain_q8 < 230U)  res_dgain_q8 = 230U;
    if (res_dgain_q8 > 1024U) res_dgain_q8 = 1024U;

    *out_lines    = new_lines;
    *out_gain_q8  = hw_gain_q8;
    *out_dgain_q8 = res_dgain_q8;
}

void qcom_cam_ae_still_exposure(const QcomCamAeState *ae, const QcomCamStillFrame *f, QcomCamAePending *out)
{
    if (!ae || !f || !out) return;
    const uint32_t lt = ae->line_time_ns ? ae->line_time_ns : 10000U;
    uint32_t lines = ae->cur_lines, gain = ae->cur_gain_q8, dgain = ae->cur_isp_dgain_q8;
    const uint32_t idg = dgain ? dgain : 256U;
    uint64_t e = ((uint64_t)lines * (uint64_t)gain * (uint64_t)idg) >> 8;
    if (f->manual != 0U && f->time_us != 0U) {
        const uint32_t g = f->gain_q8 ? f->gain_q8 : gain;
        const uint64_t want = ((uint64_t)f->time_us * 1000ULL + (lt >> 1)) / lt;
        e = want * (uint64_t)g;
        /* The frame length of the mode limits the shutter; the remaining exposure becomes gain. */
        lines = (want > ae->max_lines) ? ae->max_lines : (uint32_t)want;
        if (lines < ae->min_lines) lines = ae->min_lines;
        lines = ae_align_lines(ae, lines);
        uint64_t gw = (e + (lines >> 1)) / lines;
        if (gw < ae->min_gain_q8) gw = ae->min_gain_q8;
        if (gw > ae->max_gain_q8) gw = ae->max_gain_q8;
        const uint16_t reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), (uint32_t)gw);
        gain = qcom_cam_sensor_gain_reg_to_q8(ae->sensor_id, ae_mode_desc(ae), reg);
        if (gain < 256U) gain = 256U;
        const uint64_t hw_prod = (uint64_t)lines * (uint64_t)gain;
        dgain = (uint32_t)((e * 256ULL + (hw_prod >> 1)) / hw_prod);
        if (dgain < 230U)  dgain = 230U;
        if (dgain > 1024U) dgain = 1024U;
    } else if (f->bias_q8 != 0) {
        e = (e * (uint64_t)qcom_cam_chromatix_ev_bias_mult_q10(f->bias_q8)) >> 10;
        const uint64_t e_min = (uint64_t)ae->min_lines * (uint64_t)ae->min_gain_q8;
        const uint64_t e_max = (uint64_t)ae->max_lines * (uint64_t)ae->max_gain_q8 * 4ULL;
        if (e < e_min) e = e_min;
        if (e > e_max) e = e_max;
        ae_split_exposure(ae, e, &lines, &gain, &dgain);
    }
    out->shutter_lines   = lines;
    out->shutter_ns      = (uint64_t)lines * (uint64_t)lt;
    out->analog_gain_q8  = gain;
    out->sensor_dgain_q8 = 256U;
    out->isp_dgain_q8    = dgain ? dgain : 256U;
}

static uint32_t ae_cell_weight(const QcomCamAeState *ae, uint32_t r, uint32_t c)
{
    const uint32_t cy_q16 = r * 4096U + 2048U, cx_q16 = c * 4096U + 2048U;
    if (ae->roi_active && ae->metering_mode == QCOM_CAM_AE_METER_ROI) {
        const int in_roi = (cx_q16 >= ae->roi.x_q16 &&
                            cx_q16 <= ae->roi.x_q16 + ae->roi.w_q16 &&
                            cy_q16 >= ae->roi.y_q16 &&
                            cy_q16 <= ae->roi.y_q16 + ae->roi.h_q16);
        return in_roi ? 1024U : (uint32_t)(qcom_cam_chromatix_ae_center_weight_q8(r, c) >> 3);
    }
    if (ae->metering_mode == QCOM_CAM_AE_METER_SPOT) return (r >= 7U && r <= 8U && c >= 7U && c <= 8U) ? 256U : 0U;
    if (ae->metering_mode == QCOM_CAM_AE_METER_EQUAL) return 256U;
    return qcom_cam_chromatix_ae_center_weight_q8(r, c);
}

static uint32_t ae_meter_grid16(const QcomCamAeState *ae, const uint8_t grid[256])
{
    uint64_t w_sum = 0ULL;
    uint64_t w_den = 0ULL;
    for (uint32_t r = 0U; r < 16U; r++) {
        for (uint32_t c = 0U; c < 16U; c++) {
            const uint32_t wt = ae_cell_weight(ae, r, c);
            w_sum += (uint64_t)grid[r * 16U + c] * (uint64_t)wt;
            w_den += (uint64_t)wt;
        }
    }
    return (w_den > 0ULL) ? (uint32_t)((w_sum + (w_den >> 1)) / w_den) : 0U;
}

/* Exposure of the main flash from a frame without light and one with the pre-flash (com.qti.stats.aecxcore.so
 * 0x2c168..0x2c198): the pre-flash frame is brought to the exposure of the first, and what it is brighter by is multiplied
 * by the flux ratio of the two LED currents (aecxflash). The weighted mean of that goes to the frame target. */
int qcom_cam_ae_flash_exposure(const QcomCamAeState *ae, const QcomCamAeMeter *off, const QcomCamAeMeter *low,
                               uint32_t flux_q8, QcomCamStillFrame *f, uint32_t *out_lux_idx)
{
    if (!ae || !off || !low || !f || off->exposure == 0ULL || low->exposure == 0ULL || ae->max_lines == 0U) return -1;
    const uint64_t inc_q12 = (off->exposure << 12) / low->exposure;
    uint64_t sum = 0ULL, sum_off = 0ULL, den = 0ULL;
    for (uint32_t i = 0U; i < 256U; i++) {
        const uint64_t w = ae_cell_weight(ae, i / 16U, i % 16U);
        const uint64_t dark = (uint64_t)off->grid[i] << 8, lit = ((uint64_t)low->grid[i] * inc_q12) >> 4; /* Q8 */
        sum     += w * ((lit > dark) ? dark + (((lit - dark) * flux_q8) >> 8) : lit);
        sum_off += w * dark;
        den     += w;
    }
    if (den == 0ULL) return -1;
    uint64_t luma_q8 = sum / den, off_q8 = sum_off / den;
    if (luma_q8 < 256ULL) luma_q8 = 256ULL;
    if (off_q8 < 256ULL)  off_q8  = 256ULL;
    uint32_t tgt = qcom_cam_chromatix_ae_target_luma8(ae->sensor_id, ae->lux_idx, ae->mode_id == QCOM_CAM_MODE_STILL_2X_ISZ);
    tgt = (uint32_t)(((uint64_t)tgt * qcom_cam_chromatix_ev_bias_mult_q10(ae->ev_bias_q8) + 512ULL) >> 10);
    if (tgt < 6U)   tgt = 6U;
    if (tgt > 220U) tgt = 220U;
    uint64_t e = off->exposure * ((uint64_t)tgt << 8) / luma_q8;
    const uint64_t e_min = (uint64_t)ae->min_lines * ae->min_gain_q8, e_max = (uint64_t)ae->max_lines * ae->max_gain_q8;
    if (e < e_min) e = e_min;
    if (e > e_max) e = e_max;
    uint32_t lines = 0U, gain = 256U, dgain = 256U;
    ae_split_exposure(ae, e, &lines, &gain, &dgain);
    const uint64_t us = ((uint64_t)lines * (ae->line_time_ns ? ae->line_time_ns : 10000U) + 500ULL) / 1000ULL;
    f->bias_q8 = 0;
    f->manual  = 1U;
    f->gain_q8 = (uint32_t)(((uint64_t)gain * dgain + 128ULL) >> 8);
    f->time_us = us ? (uint32_t)us : 1U;
    if (out_lux_idx) {
        /* The index of the scene under the flash: 77.8985 log10 of exposure over luma, against the frame without light */
        const int32_t d = (int32_t)ae_log2_q8(e) - (int32_t)ae_log2_q8(off->exposure) +
                          (int32_t)ae_log2_q8(off_q8) - (int32_t)ae_log2_q8((uint64_t)tgt << 8);
        const int32_t lux = (int32_t)ae->lux_idx + (d * 6003) / 65536;
        *out_lux_idx = (lux < 0) ? 0U : (uint32_t)lux;
    }
    return 0;
}

static int ae_step_frame(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
                         uint32_t p05_luma8, uint32_t p98_luma8,
                         uint32_t sat_ratio_q10, uint32_t frame_seq,
                         QcomCamAeDecision *out_dec)
{
    if (!ae || !ae_grid_luma8 || ae->max_lines == 0U) return 0;

    const uint32_t lt = ae->line_time_ns ? ae->line_time_ns : 10000U;
    ae->frame_seq = frame_seq;

    /* Step 0: Realized exposure on frame N from N+2 pipeline delay ring */
    const QcomCamAePending *app = &ae->pending[frame_seq & 3U];
    const uint32_t app_lines = app->shutter_lines ? app->shutter_lines : ae->cur_lines;
    const uint32_t app_gain  = app->analog_gain_q8 ? app->analog_gain_q8 : ae->cur_gain_q8;
    const uint32_t app_sdg   = app->sensor_dgain_q8 ? app->sensor_dgain_q8 : 256U;
    const uint32_t app_idg   = app->isp_dgain_q8 ? app->isp_dgain_q8 : 256U;
    const uint64_t app_ns    = app->shutter_ns ? app->shutter_ns : ((uint64_t)app_lines * (uint64_t)lt);

    ae->applied_lines           = app_lines;
    ae->applied_shutter_ns      = app_ns;
    ae->applied_gain_q8         = app_gain;
    ae->applied_sensor_dgain_q8 = app_sdg;
    ae->applied_isp_dgain_q8    = app_idg;

    /* Step 1: 16x16 Center-Weighted / ROI metered linear luma (0..255) */
    const uint32_t y_raw = ae_meter_grid16(ae, ae_grid_luma8);
    uint32_t y_w = (uint32_t)(((uint64_t)y_raw * (uint64_t)app_idg + 128ULL) >> 8);
    if (y_w > 255U) y_w = 255U;
    ae->measured_luma8 = y_w;

    /* Step 2: Chromatix lux index (com.qti.stats.aecxcore.so, metering SA algorithm 001, 0x6c490..0x6c664):
     *   77.8985 * (log10(exposure / reference) + log10(target / luma)), i.e. 1.03 per step, 23.45 steps per EV.
     * exposure = time in ns * total gain. The reference is the shortest exposure of DefaultExpTable: IMX800 35627
     * and S5K3K1 45000 are written out in aecxmetering, the other two take the first knee of the table. The target is
     * LuxSA_Target, 50 on all four sensors: the index follows the light of the scene and not the target in force. */
    uint32_t ref_ns = 0U;
    qcom_cam_chromatix_ae_exp_knee(ae->sensor_id, 0U, NULL, &ref_ns);
    const uint64_t exp_q8  = (((app_ns ? app_ns : 1ULL) * (uint64_t)app_gain) >> 8) * (uint64_t)app_sdg;
    const int32_t  l_luma  = (int32_t)ae_log2_q8((y_raw >= 1U) ? (uint64_t)y_raw : 1ULL);
    const int32_t  l_ratio = (int32_t)ae_log2_q8(exp_q8 ? exp_q8 : 1ULL) - 8 * 256 -
                             (int32_t)ae_log2_q8(ref_ns ? ref_ns : 1U) +
                             (int32_t)ae_log2_q8(QCOM_CAM_AE_LUX_TARGET) - l_luma;
    int32_t lux_idx = (l_ratio * 6003) / 65536;
    if (lux_idx < 0)    lux_idx = 0;
    if (lux_idx > 1000) lux_idx = 1000;
    ae->lux_idx = (uint32_t)lux_idx;

    ae->est_lux = ae_lux(ae->sensor_id, exp_q8 << ae->luma_shift, y_raw);

    /* Step 3: Lock / Manual / Disabled AE holds hardware & queues current exposure unchanged */
    if (ae->locked || ae->manual_mode || !ae->auto_enabled) {
        const uint32_t next_slot = (frame_seq + 2U) & 3U;
        ae->pending[next_slot].frame_seq       = frame_seq + 2U;
        ae->pending[next_slot].shutter_lines   = ae->cur_lines;
        ae->pending[next_slot].shutter_ns      = ae->cur_shutter_ns;
        ae->pending[next_slot].analog_gain_q8  = ae->cur_gain_q8;
        ae->pending[next_slot].sensor_dgain_q8 = ae->cur_sensor_dgain_q8;
        ae->pending[next_slot].isp_dgain_q8    = ae->cur_isp_dgain_q8;
        if (out_dec) {
            out_dec->hw_update          = 0U;
            out_dec->settled            = ae->settled;
            out_dec->locked             = ae->locked;
            out_dec->manual_mode        = ae->manual_mode;
            out_dec->shutter_lines      = ae->cur_lines;
            out_dec->shutter_ns         = ae->cur_shutter_ns;
            out_dec->analog_gain_q8     = ae->cur_gain_q8;
            out_dec->sensor_dgain_q8    = ae->cur_sensor_dgain_q8;
            out_dec->next_isp_dgain_q8  = ae->cur_isp_dgain_q8;
            out_dec->frame_isp_dgain_q8 = app_idg;
            out_dec->lux_idx            = ae->lux_idx;
            out_dec->est_lux            = ae->est_lux;
            out_dec->target_luma8       = ae->target_luma8;
            out_dec->measured_luma8     = y_w;
        }
        return 0;
    }

    /* Step 4: Chromatix FrameSA target + EV bias + SatPrevSA highlight clamp + DarkPrevSA floor */
    uint32_t p05_eff = (uint32_t)(((uint64_t)p05_luma8 * (uint64_t)app_idg + 128ULL) >> 8);
    uint32_t p98_eff = (uint32_t)(((uint64_t)p98_luma8 * (uint64_t)app_idg + 128ULL) >> 8);
    if (p05_eff > 255U) p05_eff = 255U;
    if (p98_eff > 255U) p98_eff = 255U;
    const uint32_t base_tgt = qcom_cam_chromatix_ae_target_luma8(ae->sensor_id, ae->lux_idx,
                                                                 ae->mode_id == QCOM_CAM_MODE_STILL_2X_ISZ);
    const uint32_t ev_mult  = qcom_cam_chromatix_ev_bias_mult_q10(ae->ev_bias_q8);
    uint32_t y_tgt = (uint32_t)(((uint64_t)base_tgt * (uint64_t)ev_mult + 512ULL) >> 10);
    if (y_tgt < 6U)   y_tgt = 6U;
    if (y_tgt > 220U) y_tgt = 220U;

    /* What the highlight protection takes from the exposure is the ADRC gain; the tone mapping gives it back to the
     * shadows and the middle tones. ShortAggSA limits it, and the exposure falls no further. */
    const uint32_t y_safe   = y_tgt;
    const uint32_t adrc_max = qcom_cam_isp_adrc_max_q8(ae->sensor_id, ae->lux_idx);
    const uint32_t sat_upper = qcom_cam_chromatix_ae_sat_upper8(ae->sensor_id, ae->lux_idx, sat_ratio_q10);
    if (ae->ev_bias_q8 <= 0 && p98_eff > 0U) {
        /* Frame luma at which the highlights reach their bound (AdjRatioFrameSATarget: bound over measured highlights
         * times measured frame luma over target). Both measurements follow the exposure, the result does not. */
        uint32_t sat_tgt = (y_w * sat_upper + p98_eff / 2U) / p98_eff;
        const uint32_t sat_min = (y_safe * qcom_cam_chromatix_ae_sat_min_q8(ae->sensor_id, ae->lux_idx) + 128U) >> 8;
        if (sat_tgt < sat_min) sat_tgt = sat_min;
        uint16_t dark_floor_q4 = 104U;
        uint8_t  dark_ceil = 70U;
        qcom_cam_chromatix_ae_dark_floor(ae->sensor_id, ae->lux_idx, &dark_floor_q4, &dark_ceil);
        const uint32_t dark_floor = (uint32_t)dark_floor_q4 >> 4;
        if (p05_eff > 0U && y_w > 0U && dark_floor > 0U) {
            const uint32_t proj_dark = (p05_eff * sat_tgt) / y_w;
            if (proj_dark < dark_floor) {
                const uint32_t min_sat_tgt = (dark_floor * y_w + p05_eff - 1U) / p05_eff;
                if (min_sat_tgt > sat_tgt) sat_tgt = min_sat_tgt;
            }
        }
        const uint32_t y_short = (y_safe * 256U + adrc_max - 1U) / adrc_max;
        if (sat_tgt < y_short) sat_tgt = y_short;
        if (sat_tgt < 6U) sat_tgt = 6U;
        if (sat_tgt < y_tgt) y_tgt = sat_tgt;
        (void)dark_ceil;
    }
    ae->target_luma8  = y_tgt;
    ae->adrc_q8       = (y_safe * 256U + y_tgt / 2U) / y_tgt;
    ae->target_luma10 = y_tgt * 4U;

    uint16_t rate_up_q8 = 205U, rate_down_q8 = 84U, step_min_q8 = 38U, step_max_q8 = 154U, settle_tol8 = 2U;
    qcom_cam_chromatix_ae_conv_params(ae->sensor_id, &rate_up_q8, &rate_down_q8,
                                      &step_min_q8, &step_max_q8, &settle_tol8);
    (void)step_min_q8;

    /* Step 5: Settle deadband + N+2 in-flight-compensated damped total exposure update */
    const uint64_t e_applied = ((uint64_t)app_lines * (uint64_t)app_gain * (uint64_t)app_idg + 128ULL) >> 8;
    const uint64_t e_cmd     = ((uint64_t)ae->cur_lines * (uint64_t)ae->cur_gain_q8 * (uint64_t)ae->cur_isp_dgain_q8 + 128ULL) >> 8;
    const uint64_t e_app_nz  = e_applied ? e_applied : 1ULL;
    const uint64_t e_cmd_nz  = e_cmd ? e_cmd : 1ULL;
    const uint32_t luma_err  = (y_w >= y_tgt) ? (y_w - y_tgt) : (y_tgt - y_w);
    const uint64_t inflight_diff = (e_cmd_nz >= e_app_nz) ? (e_cmd_nz - e_app_nz) : (e_app_nz - e_cmd_nz);

    const uint32_t next_slot = (frame_seq + 2U) & 3U;
    if (luma_err <= settle_tol8 && inflight_diff * 50ULL <= e_app_nz) {
        ae->settled = 1U;
        ae->pending[next_slot].frame_seq       = frame_seq + 2U;
        ae->pending[next_slot].shutter_lines   = ae->cur_lines;
        ae->pending[next_slot].shutter_ns      = ae->cur_shutter_ns;
        ae->pending[next_slot].analog_gain_q8  = ae->cur_gain_q8;
        ae->pending[next_slot].sensor_dgain_q8 = ae->cur_sensor_dgain_q8;
        ae->pending[next_slot].isp_dgain_q8    = ae->cur_isp_dgain_q8;
        if (out_dec) {
            out_dec->hw_update          = 0U;
            out_dec->settled            = 1U;
            out_dec->locked             = 0U;
            out_dec->manual_mode        = 0U;
            out_dec->shutter_lines      = ae->cur_lines;
            out_dec->shutter_ns         = ae->cur_shutter_ns;
            out_dec->analog_gain_q8     = ae->cur_gain_q8;
            out_dec->sensor_dgain_q8    = ae->cur_sensor_dgain_q8;
            out_dec->next_isp_dgain_q8  = ae->cur_isp_dgain_q8;
            out_dec->frame_isp_dgain_q8 = app_idg;
            out_dec->lux_idx            = ae->lux_idx;
            out_dec->est_lux            = ae->est_lux;
            out_dec->target_luma8       = y_tgt;
            out_dec->measured_luma8     = y_w;
        }
        return 0;
    }
    ae->settled = 0U;

    const uint32_t meas = (y_w >= 2U) ? y_w : 2U;
    const uint64_t e_desired = (e_app_nz * (uint64_t)y_tgt + (uint64_t)(meas >> 1)) / (uint64_t)meas;

    /* Divide out already in-flight exposure change so N+1 / N+2 frames never double-step */
    uint64_t r_rem_q10 = (e_desired << 10) / e_cmd_nz;
    if (r_rem_q10 < 256ULL)  r_rem_q10 = 256ULL;
    if (r_rem_q10 > 4096ULL) r_rem_q10 = 4096ULL;

    if (r_rem_q10 >= 1004ULL && r_rem_q10 <= 1044ULL) {
        /* Already commanded target is in-flight; wait cleanly for N+2 frame */
        ae->pending[next_slot].frame_seq       = frame_seq + 2U;
        ae->pending[next_slot].shutter_lines   = ae->cur_lines;
        ae->pending[next_slot].shutter_ns      = ae->cur_shutter_ns;
        ae->pending[next_slot].analog_gain_q8  = ae->cur_gain_q8;
        ae->pending[next_slot].sensor_dgain_q8 = ae->cur_sensor_dgain_q8;
        ae->pending[next_slot].isp_dgain_q8    = ae->cur_isp_dgain_q8;
        if (out_dec) {
            out_dec->hw_update          = 0U;
            out_dec->settled            = 0U;
            out_dec->locked             = 0U;
            out_dec->manual_mode        = 0U;
            out_dec->shutter_lines      = ae->cur_lines;
            out_dec->shutter_ns         = ae->cur_shutter_ns;
            out_dec->analog_gain_q8     = ae->cur_gain_q8;
            out_dec->sensor_dgain_q8    = ae->cur_sensor_dgain_q8;
            out_dec->next_isp_dgain_q8  = ae->cur_isp_dgain_q8;
            out_dec->frame_isp_dgain_q8 = app_idg;
            out_dec->lux_idx            = ae->lux_idx;
            out_dec->est_lux            = ae->est_lux;
            out_dec->target_luma8       = y_tgt;
            out_dec->measured_luma8     = y_w;
        }
        return 0;
    }

    const int32_t delta_q10 = (int32_t)r_rem_q10 - 1024;
    const uint32_t alpha_q8 = (delta_q10 > 0) ? (uint32_t)rate_up_q8 : (uint32_t)rate_down_q8;
    int32_t step_delta = (delta_q10 * (int32_t)alpha_q8) >> 8;
    const int32_t max_up   = (int32_t)((uint32_t)step_max_q8 * 4U); /* 0.60 -> +616 (~1.60x) */
    const int32_t max_down = (int32_t)((uint32_t)step_max_q8 * 2U); /* 0.60 -> -308 (~0.70x) */
    if (step_delta >  max_up)   step_delta =  max_up;
    if (step_delta < -max_down) step_delta = -max_down;
    int32_t step_q10 = 1024 + step_delta;
    if (step_q10 < 384)  step_q10 = 384;
    if (step_q10 > 2048) step_q10 = 2048;

    const uint64_t e_min     = (uint64_t)ae->min_lines * (uint64_t)ae->min_gain_q8;
    const uint64_t e_max_hw  = (uint64_t)ae->max_lines * (uint64_t)ae->max_gain_q8;
    const uint64_t e_max_tot = e_max_hw * 4ULL; /* Up to 4x clean ISP residual digital gain */
    uint64_t e_next = (e_cmd_nz * (uint64_t)step_q10 + 512ULL) >> 10;
    if (e_next < e_min)     e_next = e_min;
    if (e_next > e_max_tot) e_next = e_max_tot;

    /* Step 6: official exposure table */
    uint32_t new_lines = 0U, hw_gain_q8 = 0U, res_dgain_q8 = 0U;
    ae_split_exposure(ae, e_next, &new_lines, &hw_gain_q8, &res_dgain_q8);
    const uint16_t old_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), ae->cur_gain_q8);
    const uint16_t new_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), hw_gain_q8);
    const int hw_changed = (new_lines != ae->cur_lines || new_reg != old_reg) ? 1 : 0;
    const uint64_t new_shutter_ns = (uint64_t)new_lines * (uint64_t)lt;

    ae->cur_lines           = new_lines;
    ae->cur_gain_q8         = hw_gain_q8;
    ae->cur_shutter_ns      = new_shutter_ns;
    ae->cur_sensor_dgain_q8 = 256U;
    ae->cur_isp_dgain_q8    = res_dgain_q8;

    /* Record exact N+2 target in pipeline delay queue */
    ae->pending[next_slot].frame_seq       = frame_seq + 2U;
    ae->pending[next_slot].shutter_lines   = new_lines;
    ae->pending[next_slot].shutter_ns      = new_shutter_ns;
    ae->pending[next_slot].analog_gain_q8  = hw_gain_q8;
    ae->pending[next_slot].sensor_dgain_q8 = 256U;
    ae->pending[next_slot].isp_dgain_q8    = res_dgain_q8;

    if (out_dec) {
        out_dec->hw_update          = (uint8_t)hw_changed;
        out_dec->settled            = 0U;
        out_dec->locked             = 0U;
        out_dec->manual_mode        = 0U;
        out_dec->shutter_lines      = new_lines;
        out_dec->shutter_ns         = new_shutter_ns;
        out_dec->analog_gain_q8     = hw_gain_q8;
        out_dec->sensor_dgain_q8    = 256U;
        out_dec->next_isp_dgain_q8  = res_dgain_q8;
        out_dec->frame_isp_dgain_q8 = app_idg;
        out_dec->lux_idx            = ae->lux_idx;
        out_dec->est_lux            = ae->est_lux;
        out_dec->target_luma8       = y_tgt;
        out_dec->measured_luma8     = y_w;
    }
    return hw_changed;
}

/* Settled exposure as reported to the autofocus (RunConvSettle, com.qti.stats.aecxcore.so 0x47ff4..0x48614): the
 * new exposure stays within 2 exposure indices, 1.03 each, of that of the frame for more than a number of frames. The
 * number is that of aecxdbconvsettle by lux index and frame rate, equal for both cameras. */
static void ae_update_steady(QcomCamAeState *ae)
{
    const uint64_t cmd = (uint64_t)ae->cur_lines * ae->cur_gain_q8 * ae->cur_isp_dgain_q8;
    const uint64_t app = (uint64_t)ae->applied_lines * ae->applied_gain_q8 * ae->applied_isp_dgain_q8;
    const uint64_t lo = (cmd < app) ? cmd : app, hi = (cmd < app) ? app : cmd;
    if (lo == 0ULL || hi / 10609ULL > lo / 10000ULL) {
        ae->steady     = 0U;
        ae->steady_cnt = 0U;
        return;
    }
    const uint64_t frame_ns = (uint64_t)ae->max_lines * (ae->line_time_ns ? ae->line_time_ns : 10000U);
    uint32_t limit = (frame_ns <= 50000000ULL) ? 3U : (frame_ns <= 66666667ULL) ? 4U : 5U; /* 20 and 15 fps */
    if (ae->lux_idx >= 400U)     limit = 5U;
    else if (ae->lux_idx > 350U) limit += (5U - limit) * (ae->lux_idx - 350U) / 50U;
    if (ae->steady_cnt < 255U) ae->steady_cnt++;
    ae->steady = (ae->steady_cnt > limit) ? 1U : 0U;
}

int qcom_cam_ae_step_unified(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
                             uint32_t p05_luma8, uint32_t p98_luma8,
                             uint32_t sat_ratio_q10, uint32_t frame_seq,
                             QcomCamAeDecision *out_dec)
{
    const int rc = ae_step_frame(ae, ae_grid_luma8, p05_luma8, p98_luma8, sat_ratio_q10, frame_seq, out_dec);
    if (ae && ae_grid_luma8 && ae->max_lines != 0U) ae_update_steady(ae);
    return rc;
}

int qcom_cam_ae_step_from_hw_be(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
                                uint32_t p05_luma8, uint32_t p98_luma8,
                                uint32_t sat_ratio_q10, uint32_t frame_seq,
                                QcomCamAeDecision *out_dec)
{
    return qcom_cam_ae_step_unified(ae, ae_grid_luma8, p05_luma8, p98_luma8,
                                    sat_ratio_q10, frame_seq, out_dec);
}

int qcom_cam_ae_step(QcomCamAeState *ae, uint32_t avg_luma10,
                     uint32_t *out_lines, uint32_t *out_gain_q8)
{
    if (!ae || !ae->auto_enabled || ae->locked || ae->manual_mode || ae->max_lines == 0U) return 0;

    const uint32_t tgt = ae->target_luma10 ? ae->target_luma10 : 256U;
    const uint32_t lo = (tgt * 7U) / 8U;
    const uint32_t hi = (tgt * 9U) / 8U;
    if (avg_luma10 >= lo && avg_luma10 <= hi) {
        ae->settled = 1U;
        return 0;
    }
    ae->settled = 0U;

    const uint32_t meas = (avg_luma10 >= 8U) ? avg_luma10 : 8U;
    uint32_t ratio_q8 = (tgt * 256U) / meas;
    if (ratio_q8 < 64U)   ratio_q8 = 64U;
    if (ratio_q8 > 1024U) ratio_q8 = 1024U;
    const uint32_t damped_q8 = (256U + ratio_q8) >> 1;

    const uint64_t cur_prod = (uint64_t)ae->cur_lines * (uint64_t)ae->cur_gain_q8;
    const uint64_t min_prod = (uint64_t)ae->min_lines * (uint64_t)ae->min_gain_q8;
    const uint64_t max_prod = (uint64_t)ae->max_lines * (uint64_t)ae->max_gain_q8;
    uint64_t new_prod = (cur_prod * (uint64_t)damped_q8 + 128ULL) >> 8;
    if (new_prod < min_prod) new_prod = min_prod;
    if (new_prod > max_prod) new_prod = max_prod;

    uint32_t step = 0U;
    if (ae->antiband == QCOM_CAM_ANTIBAND_50HZ)      step = ae->band_step_50hz;
    else if (ae->antiband == QCOM_CAM_ANTIBAND_60HZ) step = ae->band_step_60hz;

    uint32_t new_lines = (uint32_t)((new_prod + (ae->min_gain_q8 >> 1)) / ae->min_gain_q8);
    uint32_t new_gain  = ae->min_gain_q8;

    if (step > 0U && new_lines >= step && ae->max_lines >= step) {
        uint32_t k = new_lines / step;
        const uint32_t max_k = ae->max_lines / step;
        if (k < 1U) k = 1U;
        if (k > max_k) k = max_k;
        new_lines = k * step;
        new_gain  = (uint32_t)((new_prod + (new_lines >> 1)) / new_lines);
    } else if (new_lines > ae->max_lines) {
        new_lines = ae->max_lines;
        new_gain  = (uint32_t)((new_prod + (new_lines >> 1)) / new_lines);
    } else if (new_lines < ae->min_lines) {
        new_lines = ae->min_lines;
        new_gain  = ae->min_gain_q8;
    }

    const uint32_t aligned_lines = ae_align_lines(ae, new_lines);
    if (aligned_lines != new_lines) {
        new_lines = aligned_lines;
        new_gain  = (uint32_t)((new_prod + (new_lines >> 1)) / new_lines);
    }

    if (new_gain < ae->min_gain_q8) new_gain = ae->min_gain_q8;
    if (new_gain > ae->max_gain_q8) new_gain = ae->max_gain_q8;

    const uint16_t old_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), ae->cur_gain_q8);
    const uint16_t new_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae_mode_desc(ae), new_gain);
    if (new_lines == ae->cur_lines && new_reg == old_reg) {
        return 0;
    }

    const uint32_t lt = ae->line_time_ns ? ae->line_time_ns : 10000U;
    ae->cur_lines      = new_lines;
    ae->cur_gain_q8    = new_gain;
    ae->cur_shutter_ns = (uint64_t)new_lines * (uint64_t)lt;
    ae_seed_pending(ae);
    if (out_lines)   *out_lines   = new_lines;
    if (out_gain_q8) *out_gain_q8 = new_gain;
    return 1;
}

/* =========================================================================
 * Pure-Integer Hybrid PDAF + ROI-Aware CDAF Autofocus Engine
 * Zero floating-point (-mgeneral-regs-only safe, strict int32/int64 Q-math).
 * ========================================================================= */

static inline int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static inline uint32_t u32_abs_diff(uint32_t a, uint32_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

void qcom_cam_af_default_roi(QcomCamAfRoi *out_roi)
{
    if (!out_roi) return;
    out_roi->source  = QCOM_CAM_AF_ROI_CENTER;
    /* Official steady-state CAF region (golden_fuxi_isp_dump 0xC6E8..0xC6F4): IMX800 1352,1014 1391x1059 in
     * 4096x3072 and S5K3K1 1204,902 1239x945 in 3648x2736 */
    out_roi->x_q16   = 21627U; /* 0.3300 */
    out_roi->y_q16   = 21627U; /* 0.3300 */
    out_roi->w_q16   = 22256U; /* 0.3396 */
    out_roi->h_q16   = 22592U; /* 0.3447 */
    out_roi->weight  = 1000U;
    out_roi->face_id = 0U;
}

static void af_sanitize_roi(const QcomCamAfRoi *in, QcomCamAfRoi *out)
{
    if (!in) {
        qcom_cam_af_default_roi(out);
        return;
    }
    *out = *in;
    if (out->w_q16 < 4096U)  out->w_q16 = 4096U;
    if (out->w_q16 > 65536U) out->w_q16 = 65536U;
    if (out->h_q16 < 4096U)  out->h_q16 = 4096U;
    if (out->h_q16 > 65536U) out->h_q16 = 65536U;
    if (out->x_q16 > 65536U - out->w_q16) out->x_q16 = 65536U - out->w_q16;
    if (out->y_q16 > 65536U - out->h_q16) out->y_q16 = 65536U - out->h_q16;
    if (out->weight == 0U)    out->weight = 1U;
    if (out->weight > 1000U)  out->weight = 1000U;
}

uint64_t qcom_cam_cdaf_score_raw10_roi(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, QcomCamBayerFmt fmt,
                                       const QcomCamAfRoi *roi)
{
    if (!raw || raw_w < 16U || raw_h < 16U) return 0ULL;
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return 0ULL;

    /* Select a green-channel x-offset on even rows based on Bayer CFA */
    const uint32_t gx_off = (fmt == QCOM_CAM_BAYER_BGGR || fmt == QCOM_CAM_BAYER_RGGB) ? 1U : 0U;

    uint32_t x0, x1, y0, y1;
    if (roi) {
        QcomCamAfRoi r;
        af_sanitize_roi(roi, &r);
        x0 = (uint32_t)(((uint64_t)r.x_q16 * (uint64_t)raw_w) >> 16) & ~1U;
        x1 = (uint32_t)(((uint64_t)(r.x_q16 + r.w_q16) * (uint64_t)raw_w) >> 16) & ~1U;
        y0 = (uint32_t)(((uint64_t)r.y_q16 * (uint64_t)raw_h) >> 16) & ~1U;
        y1 = (uint32_t)(((uint64_t)(r.y_q16 + r.h_q16) * (uint64_t)raw_h) >> 16) & ~1U;
    } else {
        /* Center 25% ROI (3/8 .. 5/8 in both X and Y) */
        x0 = ((raw_w * 3U) / 8U) & ~1U;
        x1 = ((raw_w * 5U) / 8U) & ~1U;
        y0 = ((raw_h * 3U) / 8U) & ~1U;
        y1 = ((raw_h * 5U) / 8U) & ~1U;
    }
    if (x0 < 4U) x0 = 4U;
    if (y0 < 4U) y0 = 4U;
    if (x1 + 4U >= raw_w) x1 = (raw_w - 4U) & ~1U;
    if (y1 + 4U >= raw_h) y1 = (raw_h - 4U) & ~1U;
    if (x1 <= x0 + 4U || y1 <= y0 + 4U) return 0ULL;

    /* Adaptive even stride so ROI evaluates ~32x24 grid quickly on 4K+ frames */
    uint32_t step_x = ((x1 - x0) / 32U) & ~1U;
    uint32_t step_y = ((y1 - y0) / 24U) & ~1U;
    if (step_x < 2U) step_x = 2U;
    if (step_y < 2U) step_y = 2U;

    uint64_t accum = 0ULL;
    uint32_t count = 0U;
    for (uint32_t y = y0; y < y1; y += step_y) {
        const uint8_t *row_c = raw + (size_t)y * raw_stride;
        const uint8_t *row_d = raw + (size_t)(y + 2U) * raw_stride;
        for (uint32_t x = x0; x < x1; x += step_x) {
            const uint32_t xg = x + gx_off;
            const int32_t gc = (int32_t)qcom_cam_raw10_px10(row_c, xg);
            const int32_t gr = (int32_t)qcom_cam_raw10_px10(row_c, xg + 2U);
            const int32_t gd = (int32_t)qcom_cam_raw10_px10(row_d, xg);
            const int32_t dx = gr - gc;
            const int32_t dy = gd - gc;
            /* Squared gradient energy (Tenengrad proxy, strictly non-negative integer) */
            accum += (uint64_t)((int64_t)dx * (int64_t)dx + (int64_t)dy * (int64_t)dy);
            count++;
        }
    }
    return (count > 0U) ? (accum / (uint64_t)count) : 0ULL;
}

uint64_t qcom_cam_cdaf_score_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt)
{
    return qcom_cam_cdaf_score_raw10_roi(raw, raw_w, raw_h, raw_stride, fmt, NULL);
}

/* ---- Phase detection: software flow of the official com.qti.stats.pdlib.so in integer arithmetic ----
 *
 * Addresses are offsets in com.qti.stats.pdlib.so. Parameters come from the PDLib nodes of
 * com.qti.tuned.fuxi_semco_imx800_wide.bin (204 for 4:3, 3120 for 16:9) and com.qti.tuned.fuxi_semco_s5k3k1_tele.bin (24).
 * Phase values are in the unit of the EEPROM offset map and DCC: 2 per pair column on IMX800, 8 per column on S5K3K1.
 * They are positive when the right image lies further right than the left image. */

#define PDAF_IMX_LAGS     32U   /* SAD lags, 0x8a390; zero phase at 16 */
#define PDAF_IMX_CONF_WIN 12U   /* confIntegralWidth 24 / 2 */
#define PDAF_TELE_LAGS    16U   /* 0xc9450; half a column per lag, zero phase at 7 */
#define PDAF_TELE_CONF_WIN 6U   /* 0xcb480 */
#define PDAF_TELE_BLACK   64

/* Band pass y = b0 * (x[n] - x[n-2]) + a1 * y[n-1] - a2 * y[n-2], Q28. */
typedef struct PdafIir {
    int32_t b0;
    int32_t a1;
    int32_t a2;
} PdafIir;

/* 0.0582, 1.8732, 0.8837: tuning IIR filter of the dual PD flow */
static const PdafIir kPdafIirImx QCOM_CAM_RO_DATA = { 15622944, 502833312, 237216416 };
/* 0.1122, 1.7581, 0.7756: 0xc5b4c..0xc5b68 */
static const PdafIir kPdafIirTele QCOM_CAM_RO_DATA = { 30118458, 471936384, 208198544 };

/* SAD weights Q12 for biasVectorStrength 0.1, as built by the library for 32 and 16 lags. */
static const uint16_t kPdafBiasImx[PDAF_IMX_LAGS] QCOM_CAM_RO_DATA = {
    3788U, 3776U, 3764U, 3754U, 3744U, 3734U, 3726U, 3718U, 3712U, 3706U, 3700U, 3696U, 3692U, 3690U, 3688U, 3686U,
    3686U, 3686U, 3688U, 3690U, 3692U, 3696U, 3700U, 3706U, 3712U, 3718U, 3726U, 3734U, 3744U, 3754U, 3764U, 3776U,
};
static const uint16_t kPdafBiasTele[PDAF_TELE_LAGS] QCOM_CAM_RO_DATA = {
    3764U, 3744U, 3726U, 3712U, 3700U, 3692U, 3688U, 3686U, 3688U, 3692U, 3700U, 3712U, 3726U, 3744U, 3764U, 3788U,
};

typedef struct PdafWindow {
    uint32_t grid_w;
    uint32_t grid_h;
    uint32_t x0, x1;     /* columns */
    uint32_t y0, y1;     /* rows */
} PdafWindow;

/* Position pos of n samples over the active part of the calibrated field, as a fraction num / den.
 * den spans n - 1 steps of the full field with ends != 0, n steps otherwise. */
static void pdaf_field_pos(uint32_t pos, uint32_t n, uint32_t crop, uint32_t active, uint32_t full, int ends,
                           uint64_t *num, uint64_t *den)
{
    if (active == 0U || full == 0U) {
        crop   = 0U;
        active = 1U;
        full   = 1U;
    }
    *num = (uint64_t)crop * n + (uint64_t)pos * active;
    *den = (uint64_t)full * n - (ends ? active : 0U);
}

/* Gain of columns x0..x1-1 from one row of nodes, linear in x, rounded to nearest. */
static void pdaf_gain_row(const uint16_t *nodes, const QcomCamPdModeInfo *pm, const PdafWindow *w, uint16_t *out)
{
    for (uint32_t x = w->x0; x < w->x1; x++) {
        uint64_t num, den;
        pdaf_field_pos(x, w->grid_w, pm->crop_x, pm->active_width, pm->full_width, 1, &num, &den);
        num *= FUXI_EEPROM_PDAF_GM_W - 1U;
        uint32_t ix = (uint32_t)(num / den);
        if (ix > FUXI_EEPROM_PDAF_GM_W - 2U) ix = FUXI_EEPROM_PDAF_GM_W - 2U;
        const uint64_t r = num - (uint64_t)ix * den;
        out[x - w->x0] = (uint16_t)((2U * (nodes[ix] * (den - r) + nodes[ix + 1U] * r) + den) / (2U * den));
    }
}

/* Position among nodes gain nodes: lower node and Q16 fraction towards the next one. */
static uint32_t pdaf_node_pos(uint64_t num, uint64_t den, uint32_t nodes, uint32_t *frac_q16)
{
    num *= nodes - 1U;
    uint32_t i = (uint32_t)(num / den);
    if (i > nodes - 2U) {
        *frac_q16 = 65535U;
        return nodes - 2U;
    }
    *frac_q16 = (uint32_t)(((num - (uint64_t)i * den) << 16) / den);
    return i;
}

/* Box filter of len samples (a power of two, the first len - 1 samples pass unfiltered), band pass, rounding half
 * away from zero to 16 bits. The filter starts in the state of a constant input equal to the first sample. */
static void pdaf_filter_line(const PdafIir *f, const uint32_t *in, uint32_t n, uint32_t box_shift, int16_t *out)
{
    const uint32_t len = 1U << box_shift;
    const int64_t b0 = f->b0, a1 = f->a1, a2 = f->a2;
    int64_t w1 = -((b0 * (int64_t)in[0]) << 16);
    int64_t w2 = w1;
    uint32_t acc = 0U;
    for (uint32_t i = 0U; i < n; i++) {
        acc += in[i];
        if (i >= len) acc -= in[i - len];
        const uint32_t x   = (i + 1U >= len) ? (acc >> box_shift) : in[i];
        const int64_t  bx  = (b0 * (int64_t)x) << 16;           /* Q44 */
        const int64_t  y   = (bx + w1) >> 28;                   /* Q16 */
        w1 = w2 + a1 * y;
        w2 = -bx - a2 * y;
        int64_t r = (y >= 0) ? ((y + 0x8000) >> 16) : -((0x8000 - y) >> 16);
        if (r > 32767)  r = 32767;
        if (r < -32768) r = -32768;
        out[i] = (int16_t)r;
    }
}

static uint32_t pdaf_sad(const int16_t *a, const int16_t *b, uint32_t n)
{
    uint32_t acc = 0U;
    uint32_t i = 0U;
    for (; i + 4U <= n; i += 4U) {
        acc += (uint32_t)iabs32((int32_t)a[i] - b[i]);
        acc += (uint32_t)iabs32((int32_t)a[i + 1U] - b[i + 1U]);
        acc += (uint32_t)iabs32((int32_t)a[i + 2U] - b[i + 2U]);
        acc += (uint32_t)iabs32((int32_t)a[i + 3U] - b[i + 3U]);
    }
    for (; i < n; i++) acc += (uint32_t)iabs32((int32_t)a[i] - b[i]);
    return acc;
}

/* Sum of n_rows rows of RAW10 pairs per column: first samples to s0, second samples to s1. */
static void pdaf_sum_rows(const uint8_t *row, uint32_t stride, uint32_t n_rows, uint32_t x0, uint32_t x1,
                          uint32_t *s0, uint32_t *s1)
{
    for (uint32_t x = x0 & ~1U; x < x1; x += 2U) {
        const uint8_t *g = row + (size_t)(x >> 1) * 5U;
        uint32_t a = 0U, b = 0U;                     /* two 16-bit lanes: columns x and x + 1 */
        for (uint32_t r = 0U; r < n_rows; r++, g += stride) {
            const uint32_t lsb = g[4];
            a += ((uint32_t)g[0] << 2) + (lsb & 3U) + ((((uint32_t)g[2] << 2) + ((lsb >> 4) & 3U)) << 16);
            b += ((uint32_t)g[1] << 2) + ((lsb >> 2) & 3U) + ((((uint32_t)g[3] << 2) + (lsb >> 6)) << 16);
        }
        if (x >= x0) {
            s0[x - x0] = a & 0xFFFFU;
            s1[x - x0] = b & 0xFFFFU;
        }
        if (x + 1U < x1) {
            s0[x + 1U - x0] = a >> 16;
            s1[x + 1U - x0] = b >> 16;
        }
    }
}

/* IMX800: 2x1 pairs (0x84c10, 0x8be30, 0x8a390). The QPD readout has the same pairs on twice as many rows. */
static void pdaf_sad_imx800(const uint8_t *pd_buf, const QcomCamPdModeInfo *pm, const QcomCamPdafMap *map,
                            const PdafWindow *w, QcomCamPdafScratch *sc, uint64_t *sad)
{
    const uint32_t n = w->x1 - w->x0;
    const uint32_t n_sad = n - (PDAF_IMX_LAGS - 1U);
    uint32_t gain_row = 0xFFFFFFFFU;
    for (uint32_t y = w->y0; y + 4U < w->y1; y += 4U) {
        uint64_t num, den;
        pdaf_field_pos(y, w->grid_h, pm->crop_y, pm->active_height, pm->full_height, 1, &num, &den);
        uint32_t iy = (uint32_t)((2U * num * (FUXI_EEPROM_PDAF_GM_H - 1U) + den) / (2U * den));
        if (iy > FUXI_EEPROM_PDAF_GM_H - 1U) iy = FUXI_EEPROM_PDAF_GM_H - 1U;
        if (iy != gain_row) {
            /* PixelOrderType 2: the first sample of a pair takes the right map, the second one the left map. */
            gain_row = iy;
            pdaf_gain_row(map->right_gm + iy * FUXI_EEPROM_PDAF_GM_W, pm, w, sc->gain[0]);
            pdaf_gain_row(map->left_gm + iy * FUXI_EEPROM_PDAF_GM_W, pm, w, sc->gain[1]);
        }
        pdaf_sum_rows(pd_buf + (size_t)y * pm->pd_stride, pm->pd_stride, 4U, w->x0, w->x1, sc->sum[0], sc->sum[1]);
        for (uint32_t c = 0U; c < 2U; c++) {
            for (uint32_t i = 0U; i < n; i++) sc->sum[c][i] = (sc->sum[c][i] * sc->gain[c][i]) >> 8;
            pdaf_filter_line(&kPdafIirImx, sc->sum[c], n, 2U, sc->line[c]);
        }
        for (uint32_t j = 0U; j < PDAF_IMX_LAGS; j++) {
            sad[j] += pdaf_sad(sc->line[0] + j, sc->line[1] + PDAF_IMX_LAGS / 2U, n_sad);
        }
    }
    for (uint32_t j = 0U; j < PDAF_IMX_LAGS; j++) sad[j] = (sad[j] * kPdafBiasImx[j]) >> 12;
}

/* S5K3K1: one block of 8 rows holds R0 L0 L1 R1 L2 R2 R3 L3. R0 and R2 lie in the left half of the column, R1 and R3
 * in the right half, likewise L0 and L2, L1 and L3. The two halves interleave to two samples per column. */
static const uint8_t kPdafTeleRows[2][2][2] QCOM_CAM_RO_DATA = {
    { { 0U, 5U }, { 3U, 6U } },   /* R: left half, right half */
    { { 1U, 4U }, { 2U, 7U } },   /* L */
};

/* Gains are bilinear over 17x13 nodes and truncated (0x7ee40), with two gain rows per block.
 * col_node and col_frac: pdaf_node_pos of every column. */
static void pdaf_tele_line(const uint8_t *pd_buf, const QcomCamPdModeInfo *pm, const QcomCamPdafMap *map,
                           const PdafWindow *w, uint32_t block, uint32_t side,
                           const uint16_t *col_node, const uint16_t *col_frac, uint32_t *out)
{
    const uint16_t *nodes[2];
    uint32_t fy[2];
    for (uint32_t g = 0U; g < 2U; g++) {
        uint64_t num, den;
        pdaf_field_pos(2U * block + g, 2U * w->grid_h, pm->crop_y, pm->active_height, pm->full_height, 1, &num, &den);
        nodes[g] = ((side == 0U) ? map->right_gm : map->left_gm) +
                   pdaf_node_pos(num, den, FUXI_EEPROM_PDAF_GM_H, &fy[g]) * FUXI_EEPROM_PDAF_GM_W;
    }
    for (uint32_t x = w->x0; x < w->x1; x++) {
        const uint32_t fx = col_frac[x - w->x0];
        uint32_t gain[2];
        for (uint32_t g = 0U; g < 2U; g++) {
            const uint16_t *n  = nodes[g] + col_node[x - w->x0];
            const uint16_t *n1 = n + FUXI_EEPROM_PDAF_GM_W;
            const uint64_t top = (uint64_t)n[0] * (65536U - fx) + (uint64_t)n[1] * fx;
            const uint64_t bot = (uint64_t)n1[0] * (65536U - fx) + (uint64_t)n1[1] * fx;
            gain[g] = (uint32_t)((top * (65536U - fy[g]) + bot * fy[g]) >> 32);
        }
        for (uint32_t h = 0U; h < 2U; h++) {
            uint32_t v = 0U;
            for (uint32_t k = 0U; k < 2U; k++) {
                const uint32_t row = kPdafTeleRows[side][h][k];
                int32_t p = (int32_t)qcom_cam_raw10_px10(pd_buf + (size_t)(8U * block + row) * pm->pd_stride, x) -
                            PDAF_TELE_BLACK;
                if (p < 0) p = 0;
                v += ((uint32_t)p * 4U * gain[row >> 2]) >> 10;
            }
            out[2U * (x - w->x0) + h] = v;
        }
    }
}

/* S5K3K1 sparse flow (0xc1e50, 0xc9450). The side with the lower sum over the window is scaled to the other one. */
static void pdaf_sad_s5k3k1(const uint8_t *pd_buf, const QcomCamPdModeInfo *pm, const QcomCamPdafMap *map,
                            const PdafWindow *w, QcomCamPdafScratch *sc, uint64_t *sad)
{
    const uint32_t n = 2U * (w->x1 - w->x0);
    uint64_t total[2] = { 0ULL, 0ULL };
    uint32_t k_q8[2] = { 256U, 256U };
    for (uint32_t x = w->x0; x < w->x1; x++) {
        uint64_t num, den;
        uint32_t frac;
        pdaf_field_pos(x, w->grid_w, pm->crop_x, pm->active_width, pm->full_width, 1, &num, &den);
        sc->gain[0][x - w->x0] = (uint16_t)pdaf_node_pos(num, den, FUXI_EEPROM_PDAF_GM_W, &frac);
        sc->gain[1][x - w->x0] = (uint16_t)frac;
    }
    for (uint32_t pass = 0U; pass < 2U; pass++) {
        for (uint32_t by = w->y0; by < w->y1; by++) {
            for (uint32_t c = 0U; c < 2U; c++) {
                pdaf_tele_line(pd_buf, pm, map, w, by, c, sc->gain[0], sc->gain[1], sc->sum[c]);
                if (pass == 0U) {
                    for (uint32_t i = 0U; i < n; i++) total[c] += sc->sum[c][i];
                } else {
                    for (uint32_t i = 0U; i < n; i++) sc->sum[c][i] = (sc->sum[c][i] * k_q8[c]) >> 8;
                    pdaf_filter_line(&kPdafIirTele, sc->sum[c], n, 1U, sc->line[c]);
                }
            }
            if (pass == 0U) continue;
            for (uint32_t j = 0U; j < PDAF_TELE_LAGS; j++) {
                sad[j] += pdaf_sad(sc->line[0] + j, sc->line[1] + (PDAF_TELE_LAGS / 2U - 1U), n - (PDAF_TELE_LAGS - 1U));
            }
        }
        if (pass == 0U) {
            if (total[0] == 0ULL || total[1] == 0ULL) return;
            const uint32_t lo = (total[0] < total[1]) ? 0U : 1U;
            const uint64_t k  = (total[1U - lo] << 8) / total[lo];
            k_q8[lo] = (k > 4096ULL) ? 4096U : (uint32_t)k;
        }
    }
    for (uint32_t j = 0U; j < PDAF_TELE_LAGS; j++) sad[j] = ((sad[j] >> 6) * kPdafBiasTele[j]) >> 12;
}

/* Mean of the four calibration nodes around the window centre (0x827d0, 0x93020). */
static void pdaf_map_nodes(const QcomCamPdModeInfo *pm, const PdafWindow *w, uint32_t idx[4])
{
    static const uint8_t dim[2] QCOM_CAM_RO_DATA = { FUXI_EEPROM_PDAF_DCC_W, FUXI_EEPROM_PDAF_DCC_H };
    uint32_t node[2];
    for (uint32_t a = 0U; a < 2U; a++) {
        uint64_t num, den;
        if (a == 0U) {
            pdaf_field_pos(w->x0 + (w->x1 - w->x0) / 2U, w->grid_w, pm->crop_x, pm->active_width, pm->full_width, 0, &num, &den);
        } else {
            pdaf_field_pos(w->y0 + (w->y1 - w->y0) / 2U, w->grid_h, pm->crop_y, pm->active_height, pm->full_height, 0, &num, &den);
        }
        const uint64_t c = (100U * num > den) ? (100U * num - den) : 0ULL;   /* position - 0.01 */
        node[a] = (uint32_t)((c * dim[a]) / (100U * den));
        if (node[a] > (uint32_t)dim[a] - 2U) node[a] = (uint32_t)dim[a] - 2U;
    }
    idx[0] = node[1] * FUXI_EEPROM_PDAF_DCC_W + node[0];
    idx[1] = idx[0] + 1U;
    idx[2] = idx[0] + FUXI_EEPROM_PDAF_DCC_W;
    idx[3] = idx[2] + 1U;
}

/* Lowest SAD, parabola through its neighbours, and 1024 - 1024 * min / mean over 2 * half + 1 lags (0x8b740, 0xcb480). */
static void pdaf_find_peak(const uint64_t *sad, uint32_t lags, uint32_t half,
                           uint32_t *out_idx, int32_t *out_frac_q8, uint32_t *out_conf)
{
    uint32_t j = 0U;
    for (uint32_t i = 1U; i < lags; i++) {
        if (sad[i] < sad[j]) j = i;
    }
    int32_t frac_q8 = 0;
    if (j > 0U && j + 1U < lags) {
        const int64_t cm  = (int64_t)sad[j - 1U];
        const int64_t cp  = (int64_t)sad[j + 1U];
        const int64_t den = cm + cp - 2 * (int64_t)sad[j];
        if (den > 0) frac_q8 = (int32_t)(((cm - cp) * 128) / den);
    }
    uint32_t lo = (j > half) ? (j - half) : 0U;
    if (lo + 2U * half > lags - 1U) lo = lags - 1U - 2U * half;
    uint64_t sum = 0ULL;
    for (uint32_t i = lo; i <= lo + 2U * half; i++) sum += sad[i];
    *out_idx     = j;
    *out_frac_q8 = frac_q8;
    *out_conf    = (sum > 0ULL) ? (uint32_t)(1024ULL - (1024ULL * sad[j] * (2U * half + 1U)) / sum) : 0U;
}

int qcom_cam_pdaf_compute_defocus(QcomCamSensorId id, const uint8_t *pd_buf, uint32_t pd_bytes,
                                  const QcomCamPdModeInfo *pd_mode, const QcomCamPdafCal *cal,
                                  const QcomCamAfRoi *roi, uint32_t gain_q8, int8_t dcc_sign,
                                  QcomCamPdafScratch *scratch, QcomCamPdafResult *out_res)
{
    if (!out_res) return -1;
    for (size_t i = 0U; i < sizeof(*out_res); i++) ((uint8_t *)out_res)[i] = 0U;
    if (!pd_buf || !pd_mode || !cal || !scratch || !pd_mode->pd_enabled) return -1;
    if (pd_mode->pd_layout == QCOM_CAM_PD_LAYOUT_NONE) return -1;

    const uint32_t min_stride = (((uint32_t)pd_mode->pd_width + 3U) / 4U) * 5U;
    if (pd_mode->pd_stride < min_stride || pd_mode->pd_bytes == 0U || pd_bytes < pd_mode->pd_bytes) {
        return -1;
    }

    const QcomCamPdafMap *map = NULL;
    uint8_t used_ext = 0U;
    if (pd_mode->pd_use_otp_ext && cal->ext.valid) {
        map      = &cal->ext;
        used_ext = 1U;
    } else if (cal->primary.valid) {
        map      = &cal->primary;
    } else {
        return -2;
    }

    const int sparse = (pd_mode->pd_layout == QCOM_CAM_PD_LAYOUT_S5K3K1_1X8);
    PdafWindow w;
    w.grid_w = sparse ? (uint32_t)pd_mode->pd_width : (uint32_t)pd_mode->pd_width / 2U;
    w.grid_h = sparse ? (uint32_t)pd_mode->pd_height / 8U : (uint32_t)pd_mode->pd_height;
    const uint32_t min_w = sparse ? 24U : 48U;
    const uint32_t min_h = sparse ? 6U : 24U;
    if (w.grid_w < min_w || w.grid_h < min_h || (sparse ? 2U : 1U) * w.grid_w > QCOM_CAM_PDAF_LINE_MAX) return -3;

    /* One window for the whole region (0x74ed0): the dual PD flow rounds the edges, the sparse flow truncates them. */
    QcomCamAfRoi r;
    af_sanitize_roi(roi, &r);
    const uint32_t half = sparse ? 0U : 32768U;
    w.x0 = (uint32_t)(((uint64_t)r.x_q16 * w.grid_w + half) >> 16);
    w.y0 = (uint32_t)(((uint64_t)r.y_q16 * w.grid_h + half) >> 16);
    if (sparse) {
        w.x1 = (uint32_t)(((uint64_t)(r.x_q16 + r.w_q16) * w.grid_w) >> 16);
        w.y1 = (uint32_t)(((uint64_t)(r.y_q16 + r.h_q16) * w.grid_h) >> 16);
    } else {
        w.x1 = w.x0 + (uint32_t)(((uint64_t)r.w_q16 * w.grid_w + half) >> 16) - 1U;
        w.y1 = w.y0 + (uint32_t)(((uint64_t)r.h_q16 * w.grid_h + half) >> 16) - 2U;
    }
    if (w.x1 < w.x0 + min_w) {
        w.x0 = (w.x0 > w.grid_w - min_w) ? (w.grid_w - min_w) : w.x0;
        w.x1 = w.x0 + min_w;
    }
    if (w.y1 < w.y0 + min_h) {
        w.y0 = (w.y0 > w.grid_h - min_h) ? (w.grid_h - min_h) : w.y0;
        w.y1 = w.y0 + min_h;
    }
    if (w.x1 > w.grid_w) w.x1 = w.grid_w;
    if (w.y1 > w.grid_h) w.y1 = w.grid_h;

    uint64_t sad[PDAF_IMX_LAGS] = { 0ULL };
    uint32_t idx, conf, nodes[4];
    int32_t  frac_q8, pd_q8;
    if (sparse) {
        pdaf_sad_s5k3k1(pd_buf, pd_mode, map, &w, scratch, sad);
        pdaf_find_peak(sad, PDAF_TELE_LAGS, PDAF_TELE_CONF_WIN, &idx, &frac_q8, &conf);
        pd_q8 = ((int32_t)idx - (int32_t)(PDAF_TELE_LAGS / 2U - 1U)) * 1024 + frac_q8 * 4;
        conf  = (conf * 250U) / 140U;    /* minimumConfidenceLevel 250 against the default 140 */
        out_res->edge_saturated = (idx == 0U || idx == PDAF_TELE_LAGS - 1U) ? 1U : 0U;
    } else {
        pdaf_sad_imx800(pd_buf, pd_mode, map, &w, scratch, sad);
        pdaf_find_peak(sad, PDAF_IMX_LAGS, PDAF_IMX_CONF_WIN, &idx, &frac_q8, &conf);
        pd_q8 = ((int32_t)(PDAF_IMX_LAGS / 2U) - (int32_t)idx) * 512 - frac_q8 * 2;
        out_res->edge_saturated = (idx == 0U || idx == PDAF_IMX_LAGS - 1U) ? 1U : 0U;
    }
    if (conf > 1023U) conf = 1023U;

    /* The offset map replaces the scalar PDOffsetCorrection. */
    pdaf_map_nodes(pd_mode, &w, nodes);
    int32_t offset_q8 = (int32_t)pd_mode->pd_offset_q8;
    if (map->has_offsets) {
        const int32_t *tbl = map->off_cal1_h_q16;
        if (pd_mode->cal_type == 0U)      tbl = map->off_cal0_h_q16;
        else if (pd_mode->cal_type == 2U) tbl = map->off_cal2_h_q16;
        int64_t sum = 0;
        for (uint32_t i = 0U; i < 4U; i++) sum += tbl[nodes[i]];
        offset_q8 = (int32_t)(sum / (4LL << 8));
    }
    int32_t dcc = 0;
    for (uint32_t i = 0U; i < 4U; i++) dcc += iabs32((int32_t)map->dcc_h_q[nodes[i]]);
    dcc >>= 2;
    const uint32_t q = map->dcc_q_format ? map->dcc_q_format : 4U;
    /* The dual PD flow drops the fraction of the DCC, the sparse flow keeps it. */
    const int64_t defocus = sparse ? ((int64_t)(offset_q8 - pd_q8) * dcc) / (256LL << q)
                                   : ((int64_t)(offset_q8 - pd_q8) * (dcc >> q)) / 256LL;

    out_res->valid        = 1U;
    out_res->used_ext_otp = used_ext;
    out_res->pd_raw_q8    = pd_q8;
    out_res->pd_corr_q8   = offset_q8 - pd_q8;
    out_res->dcc_q        = dcc;
    out_res->dcc_q_format = q;
    out_res->delta_dac    = (int32_t)((dcc_sign < 0) ? -defocus : defocus);
    out_res->conf_q10     = conf;
    out_res->conf_min     = qcom_cam_pdaf_conf_min(id, gain_q8);
    return 0;
}

/* Lowest usable confidence for a sensor gain: confidenceEntries of the PDAF node in the AF core tuning
 * (com.qti.tuned.fuxi_semco_imx800_wide.bin 204, com.qti.tuned.fuxi_semco_s5k3k1_tele.bin 24), interpolated as in
 * af_pdaf_get_min_conf (com.qti.stats.haf.so 0x720c0). x is the gain in tenths. */
typedef struct AfNode {
    uint16_t x;
    uint16_t y;
} AfNode;

static const AfNode kAfConfWide[] QCOM_CAM_RO_DATA = {
    { 1U, 250U }, { 10U, 250U }, { 80U, 350U }, { 160U, 250U }, { 320U, 250U }, { 460U, 450U },
};
static const AfNode kAfConfTele[] QCOM_CAM_RO_DATA = {
    { 1U, 400U }, { 20U, 350U }, { 80U, 350U }, { 160U, 250U }, { 520U, 250U },
};
/* noiseEntries of the PDAF node, equal for both cameras: focus threshold multiplier in percent */
static const AfNode kAfNoise[] QCOM_CAM_RO_DATA = {
    { 21U, 100U }, { 100U, 110U }, { 150U, 120U }, { 200U, 150U }, { 260U, 180U }, { 320U, 200U },
};
/* focusEntries of the PDAF node, equal for both cameras: defocus in lens steps, part to move in per mille */
static const AfNode kAfFocusPart[] QCOM_CAM_RO_DATA = {
    { 10U, 900U }, { 40U, 800U }, { 100U, 700U }, { 200U, 600U }, { 300U, 500U },
};

static uint32_t af_interp(const AfNode *t, uint32_t n, uint32_t x)
{
    if (x <= t[0].x) return t[0].y;
    for (uint32_t i = 1U; i < n; i++) {
        if (x > t[i].x) continue;
        return (uint32_t)((int32_t)t[i - 1U].y + ((int32_t)t[i].y - (int32_t)t[i - 1U].y) *
                          (int32_t)(x - t[i - 1U].x) / (int32_t)(t[i].x - t[i - 1U].x));
    }
    return t[n - 1U].y;
}
#define AF_INTERP(t, x) af_interp((t), (uint32_t)(sizeof(t) / sizeof((t)[0])), (x))

uint32_t qcom_cam_pdaf_conf_min(QcomCamSensorId id, uint32_t gain_q8)
{
    const uint32_t gain = (gain_q8 * 10U) >> 8;
    return (id == QCOM_CAM_REAR_TELE) ? AF_INTERP(kAfConfTele, gain) : AF_INTERP(kAfConfWide, gain);
}

/* =========================================================================
 * Autofocus parameters of the official firmware.
 *
 * The official algorithm works in lens steps. Step 0 is the nearest and step lens_steps - 1 the farthest position;
 * the table between them is built by InitializeStepTable (camera.qcom.so 0x154f5c4, 0x154fae0) from the factory
 * points and the margins of the sensor module (wide -20 % / +10 %, tele -50 % / +30 %).
 *
 * Tuning nodes: com.qti.tuned.fuxi_semco_imx800_wide.bin 204, com.qti.tuned.fuxi_semco_s5k3k1_tele.bin 24. The
 * code that reads them is in com.qti.stats.haf.so; the address follows each field.
 * ========================================================================= */
typedef struct AfTuning {
    uint16_t zone[12];       /* ContrastAF index table, 0x9c0f8 */
    uint8_t  far_zone;       /* ContrastAF 0x430: the zone that counts as the far end, 0x9c0f8 */
    uint8_t  scan_steps[5];  /* ContrastAF 0x140, beyond zone 10, 7, 4, 3 and nearer, 0x99410 */
    uint8_t  fine_steps[5];
    uint8_t  rev_end;        /* SingleAFRevScanCustomization, 0x9a710 */
    uint8_t  focus_base;     /* PDAF 0x148: focused below this defocus, 0x7e680 and 0x87168 */
    uint8_t  fine_range;     /* Half width of the contrast check at the end of the phase search */
    uint8_t  turn_min;       /* RevDetectionControl: defocus change of a reversal, 0x660b8 */
    uint8_t  turn_cnt;       /* RevDetectionControl: reversals that end the phase search, 0x87234 */
    uint8_t  conf_wait;      /* PDAF 0x158: frames without confidence before the contrast search, 0x80200 */
    uint8_t  scene_cnt;      /* LowconfSceneMixerControl: changed frames that start a search, 0x4a1ec */
    uint8_t  scene_q8;       /* CAF_SADR monitor, medium sensitivity, 0xa7040 */
    uint8_t  climb;          /* Step when the check at the end of the phase search misses the peak */
    uint16_t bv_q8[5];       /* ContrastAF 0x494: scene brightness bounds as 2^BV, 0xa16f8 */
    uint8_t  dec3[8];        /* Threshold set at ContrastAF 0x2f8 in percent, by brightness: 0x30, 0x9f820 */
    uint8_t  peak3[8];       /* 0x50, 0x9f924 */
    uint8_t  dec[8];         /* 0x70, 0xa0444 */
    uint8_t  dec_noise[8];   /* 0x90, 0xa041c */
    uint8_t  peak[8];        /* 0xb0, 0xa072c */
    uint8_t  flat[8];        /* 0xf0, 0xa1730 */
} AfTuning;

static const AfTuning kAfWide QCOM_CAM_RO_DATA = {
    .zone = { 0U, 0U, 99U, 307U, 435U, 547U, 603U, 635U, 655U, 711U, 790U, 899U }, .far_zone = 10U,
    .scan_steps = { 24U, 24U, 24U, 24U, 48U }, .fine_steps = { 8U, 8U, 8U, 8U, 16U },
    .rev_end = 59U, .focus_base = 10U, .fine_range = 8U, .turn_min = 56U, .turn_cnt = 3U, .conf_wait = 2U,
    .scene_cnt = 3U, .scene_q8 = 141U, .climb = 24U,
    .bv_q8 = { 64U, 181U, 388U, 1448U, 2352U },
    .dec3 = { 97U, 97U, 97U, 95U, 94U, 94U, 94U, 80U }, .peak3 = { 95U, 95U, 97U, 97U, 96U, 96U, 96U, 96U },
    .dec = { 83U, 83U, 92U, 92U, 90U, 90U, 90U, 75U }, .dec_noise = { 86U, 86U, 86U, 86U, 85U, 84U, 84U, 75U },
    .peak = { 90U, 90U, 90U, 92U, 91U, 90U, 90U, 90U }, .flat = { 70U, 70U, 70U, 70U, 70U, 70U, 70U, 70U },
};
static const AfTuning kAfTele QCOM_CAM_RO_DATA = {
    .zone = { 0U, 5U, 10U, 20U, 30U, 40U, 50U, 58U, 99U, 275U, 510U, 599U }, .far_zone = 11U,
    .scan_steps = { 24U, 50U, 20U, 20U, 20U }, .fine_steps = { 8U, 20U, 10U, 10U, 10U },
    .rev_end = 39U, .focus_base = 2U, .fine_range = 6U, .turn_min = 36U, .turn_cnt = 2U, .conf_wait = 4U,
    .scene_cnt = 10U, .scene_q8 = 141U, /* 0.22 over the 0.4 that ZoomSadrOutputAdjust applies from 1.5x on */
    .climb = 20U,
    .bv_q8 = { 32U, 64U, 119U, 1448U, 2352U },
    .dec3 = { 97U, 97U, 97U, 95U, 94U, 94U, 94U, 94U }, .peak3 = { 95U, 87U, 97U, 97U, 96U, 96U, 96U, 96U },
    .dec = { 83U, 78U, 87U, 92U, 90U, 90U, 90U, 90U }, .dec_noise = { 86U, 78U, 86U, 86U, 85U, 84U, 84U, 85U },
    .peak = { 90U, 84U, 90U, 92U, 91U, 90U, 90U, 90U }, .flat = { 76U, 76U, 86U, 95U, 90U, 90U, 70U, 75U },
};

#define AF_BV_BRIGHT_Q8    131072U /* ContrastAF 0x4ac: 2^9 */
#define AF_CONF_WAIT_FIRST 3U  /* PDAF 0x150, added in the first search of a stream, 0x8020c */
#define AF_REFOCUS_MIN     5   /* PDAF_DEFOCUS_LOW monitor, medium sensitivity, 0xa7040 */
#define AF_REFOCUS_CNT     2U
#define AF_STABLE_RANGE    45U /* PDAF 0x160: spread of the last three measurements of a steady scene, 0x65750 */
#define AF_STABLE_CNT      3U
#define AF_ZERO_TOLERANCE  35  /* PdafHuntingPrevent: lens steps between two focus targets, 0x5ec34 */
#define AF_TRACK_CNT       8U  /* PDStableCheckControl, 0x7e0b0: frames, their range in lens steps, lowest confidence */
#define AF_TRACK_RANGE     50
#define AF_TRACK_CONF      366U
#define AF_TRACK_SCENE_Q8  1510U /* and the scene change of 5.9 it needs */
#define AF_SCENE_HIGH_CNT  2U  /* CAF_SADR monitor */
#define AF_SCENE_LOW_CNT   20U
#define AF_AE_LUMA         5U  /* WaitAECAdvanceControl, 0x9b890 */
#define AF_AE_LUMA_CNT     3U
#define AF_AE_WAIT_MAX     5U

static const AfTuning *af_tuning(const QcomCamAfState *af)
{
    return (af->sensor_id == QCOM_CAM_REAR_TELE) ? &kAfTele : &kAfWide;
}

static uint16_t af_clamp_dac(const QcomCamAfState *af, int32_t v)
{
    if (v < (int32_t)af->min_dac) return af->min_dac;
    if (v > (int32_t)af->max_dac) return af->max_dac;
    return (uint16_t)v;
}

/* Lens steps and DAC codes, 0x154fae0 of camera.qcom.so */
static uint16_t af_step_to_dac(const QcomCamAfState *af, int32_t step)
{
    const int32_t span = (int32_t)af->max_dac - af->min_dac, n = af->lens_steps;
    return af_clamp_dac(af, (int32_t)af->min_dac + (n - 1 - step) * span / n);
}

static int32_t af_dac_to_steps(const QcomCamAfState *af, int32_t dac)
{
    const int32_t span = (int32_t)af->max_dac - af->min_dac;
    return (span > 0) ? dac * (int32_t)af->lens_steps / span : dac;
}

static int32_t af_steps_to_dac(const QcomCamAfState *af, int32_t steps)
{
    return steps * ((int32_t)af->max_dac - af->min_dac) / (int32_t)af->lens_steps;
}

static uint16_t af_dac_to_step(const QcomCamAfState *af, uint16_t dac)
{
    const int32_t span = (int32_t)af->max_dac - af->min_dac, n = af->lens_steps;
    const int32_t s = (span > 0) ? n - 1 - (((int32_t)dac - af->min_dac) * n + span / 2) / span : n - 1;
    return (uint16_t)((s < 0) ? 0 : (s >= n) ? n - 1 : s);
}

/* Depth of field multiplier in percent, dofScalerEntries: 1.0 at the far end, 1.5 at the near end (0x71bc0) */
static uint32_t af_dof_pct(const QcomCamAfState *af)
{
    const uint32_t far = af->lens_steps - 1U;
    return 100U + 50U * (far - af_dac_to_step(af, af->cur_dac)) / far;
}

static uint32_t af_noise_pct(const QcomCamAfState *af)
{
    return AF_INTERP(kAfNoise, (af->gain_q8 * 10U) >> 8);
}

/* A base threshold in lens steps with both multipliers, in DAC codes (0x7e8c8) */
static int32_t af_threshold_dac(const QcomCamAfState *af, uint32_t base)
{
    const uint32_t v = (base * af_dof_pct(af) * af_noise_pct(af) + 5000U) / 10000U;
    const int32_t dac = af_steps_to_dac(af, (int32_t)((v > base) ? v : base));
    return (dac > 0) ? dac : 1;
}

/* ---- Several distances in the focus region: af_pdaf_proc_center_window (com.qti.stats.haf.so 0x72a80) ----
 * Only the main camera splits the region (PDAF 0x218, com.qti.stats.af.so 0x47540). */
#define AF_GRID            5U     /* PDAF 0x22c, 0x230 */
#define AF_GRID_TOUCH      3U     /* TouchMWControl: one window per 8 % of the image, at most 3, 0x49180 of af */
#define AF_GRID_CONF       180U   /* PDAF 0x23c: percent of the lowest confidence, 0x78788 */
#define AF_GRID_CONF_TOUCH 200U   /* MWGridConfMultipleParameter, 0x787a0 */
#define AF_GRID_CONF_SPOT  250U   /* SpotlightSenePDConfMultiple, 0x78810 */
#define AF_GRID_CONF_WEAK  300U   /* SingleInvalidMWConfMultiple: the whole region is not confident, 0x78874 */
#define AF_ONE_CONF        110U   /* 0x788b0 */
#define AF_ONE_CONF_SPOT   121U   /* SpotlightSenePDConfMultiple, 0x787f0 */
#define AF_NEAR_STEP       755    /* MWFarSceneIntruderControl: nearer than this the near object wins, 0x756a8 */
#define AF_DEEP_STEPS      200    /* MWFarSceneIntruderControl: also when it is this much nearer for 5 frames, 0x754c0 */
#define AF_DEEP_CNT        5U
#define AF_BEYOND_FAR      100    /* BoundaryErrorDefocusCheckControl: steps behind the far end, 0x7bb80 */

uint32_t qcom_cam_af_single_window;

static uint32_t af_grid_side(const QcomCamAfRoi *roi, uint32_t size_q16)
{
    if (roi->source != QCOM_CAM_AF_ROI_TOUCH) return AF_GRID;
    const uint32_t n = (size_q16 * 100U / 8U) >> 16;
    return (n < 1U) ? 1U : (n > AF_GRID_TOUCH) ? AF_GRID_TOUCH : n;
}

/* Difference between the farthest and the nearest focus that makes two objects of them, and the one that ends the
 * state: TouchMultiWindowDepthControl (0x73b54), PDMultiDepthFineTuneControl by the position of the nearest one (0x7470c),
 * both threefold with a spotlight (0x74a64). */
static int af_depths_differ(const QcomCamAfState *af, int touch, int32_t near_step, int32_t diff, int was)
{
    int32_t hi = 40, lo = 30;
    if (touch)                { hi = 30;  lo = 20; }
    else if (near_step > 720) { hi = 210; lo = 180; }
    else if (near_step > 600) { hi = 50;  lo = 40; }
    if (!touch && af->spotlight) { hi *= 3; lo *= 3; }
    return (diff >= hi || (was && diff > lo)) ? 1 : 0;
}

int qcom_cam_pdaf_measure(const QcomCamAfState *af, const uint8_t *pd_buf, uint32_t pd_bytes,
                          const QcomCamPdModeInfo *pd_mode, const QcomCamPdafCal *cal,
                          const QcomCamAfRoi *roi, uint32_t gain_q8, int8_t dcc_sign, uint16_t cur_dac,
                          QcomCamPdafScratch *scratch, QcomCamPdafResult *out_res)
{
    if (!af || !roi || !out_res) return -1;
    const int      was_multi = out_res->multi_depth;
    const uint32_t was_deep  = out_res->deep_frames;
    const int rc = qcom_cam_pdaf_compute_defocus(af->sensor_id, pd_buf, pd_bytes, pd_mode, cal, roi, gain_q8, dcc_sign,
                                                 scratch, out_res);
    if (rc != 0 || af->sensor_id != QCOM_CAM_REAR_MAIN || roi->source == QCOM_CAM_AF_ROI_FACE ||
        qcom_cam_af_single_window) {
        return rc;
    }

    QcomCamAfRoi region;
    af_sanitize_roi(roi, &region);
    const int      touch = (roi->source == QCOM_CAM_AF_ROI_TOUCH) ? 1 : 0;
    const uint32_t nx = af_grid_side(roi, region.w_q16), ny = af_grid_side(roi, region.h_q16);
    if (nx * ny < 2U) return 0;

    const int one_ok = (out_res->conf_q10 > out_res->conf_min * (af->spotlight ? AF_ONE_CONF_SPOT : AF_ONE_CONF) / 100U);
    uint32_t pct = touch ? AF_GRID_CONF_TOUCH : af->spotlight ? AF_GRID_CONF_SPOT : AF_GRID_CONF;
    if (!touch && !one_ok) pct = AF_GRID_CONF_WEAK;
    const uint32_t conf = out_res->conf_min * pct / 100U;

    const int32_t step = af_dac_to_step(af, cur_dac);
    QcomCamPdafResult near_res = *out_res, r;
    int32_t  near_d = 0, far_d = 0;
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < nx * ny; i++) {
        QcomCamAfRoi w = region;
        w.w_q16 = region.w_q16 / nx;
        w.h_q16 = region.h_q16 / ny;
        w.x_q16 = region.x_q16 + (i % nx) * w.w_q16;
        w.y_q16 = region.y_q16 + (i / nx) * w.h_q16;
        if (qcom_cam_pdaf_compute_defocus(af->sensor_id, pd_buf, pd_bytes, pd_mode, cal, &w, gain_q8, dcc_sign, scratch, &r) != 0 ||
            r.conf_q10 <= conf) {
            continue;
        }
        const int32_t d = -af_dac_to_steps(af, r.delta_dac); /* lens steps, negative towards near */
        const int32_t last = (int32_t)af->lens_steps - 1;
        if (iabs32(d) > last || step + d > last + AF_BEYOND_FAR) continue;
        if (n == 0U || d < near_d) {
            near_d   = d;
            near_res = r;
            near_res.win_x_q16 = w.x_q16;
            near_res.win_y_q16 = w.y_q16;
            near_res.win_w_q16 = w.w_q16;
            near_res.win_h_q16 = w.h_q16;
        }
        if (n == 0U || d > far_d) far_d = d;
        n++;
    }
    if (n > 0U) {
        const int32_t diff = far_d - near_d;
        const int multi = af_depths_differ(af, touch, step + near_d, diff, was_multi);
        const uint32_t deep = (n >= 4U && diff > AF_DEEP_STEPS) ? ((was_deep < 20U) ? was_deep + 1U : 20U) : 0U;
        /* The phase of the whole region mixes the distances. */
        if (!one_ok || (multi && (step < AF_NEAR_STEP || deep >= AF_DEEP_CNT))) *out_res = near_res;
        out_res->multi_depth = (uint8_t)multi;
        out_res->deep_frames = (uint8_t)deep;
        out_res->win_conf    = (uint8_t)n;
        out_res->near_steps  = (int16_t)near_d;
        out_res->far_steps   = (int16_t)far_d;
    }
    return 0;
}

/* Part of the defocus to move per frame */
static int32_t pdaf_move(const QcomCamAfState *af, int32_t defocus)
{
    const uint32_t steps = (uint32_t)iabs32(af_dac_to_steps(af, defocus));
    const int32_t m = (defocus * (int32_t)AF_INTERP(kAfFocusPart, steps) + ((defocus > 0) ? 500 : -500)) / 1000;
    if (m == 0 && defocus != 0) return (defocus > 0) ? 1 : -1;
    return m;
}

uint32_t qcom_cam_af_distance_cm_q8(const QcomCamAfState *af, uint16_t dac)
{
    if (!af || af->macro_cm == 0U || af->inf_cm <= af->macro_cm || af->macro_dac <= af->inf_dac) return 0U;
    /* The lens travel is proportional to 1 / distance. Reciprocals in Q24 per cm. */
    const int64_t far_q24  = (1 << 24) / (int64_t)af->inf_cm;
    const int64_t near_q24 = (1 << 24) / (int64_t)af->macro_cm;
    int64_t r = far_q24 + (near_q24 - far_q24) * ((int64_t)dac - af->inf_dac) / ((int64_t)af->macro_dac - af->inf_dac);
    if (r < far_q24) r = far_q24;
    return (uint32_t)(((int64_t)256 << 24) / r);
}

/* Lens position of a distance, the reverse of the above (dist_2_pos, com.qti.stats.haf.so 0x3f760) */
static uint16_t af_distance_to_dac(const QcomCamAfState *af, uint32_t cm_q8)
{
    if (cm_q8 == 0U || af->macro_dac <= af->inf_dac || af->macro_cm == 0U || af->inf_cm <= af->macro_cm) return 0U;
    const int64_t far_q24  = (1 << 24) / (int64_t)af->inf_cm;
    const int64_t near_q24 = (1 << 24) / (int64_t)af->macro_cm;
    const int64_t r        = ((int64_t)256 << 24) / (int64_t)cm_q8;
    return af_clamp_dac(af, (int32_t)((int64_t)af->inf_dac + (r - far_q24) * ((int64_t)af->macro_dac - af->inf_dac) /
                                                                 (near_q24 - far_q24)));
}

/* The first search of a stream starts at once on a dual pixel sensor with phase data, and once the exposure has settled
 * otherwise (af_process_frame, com.qti.stats.af.so 0x40794..0x407cc). That wait has no limit: the tuning files hold neither
 * NoWaitForAECSettledDown (0x309e8) nor AECInfoOverrideControl (0x31a7c). */
static int af_awaits_launch(const QcomCamAfState *af)
{
    return af->first_run && af->launch_wait && !af->ae_settled && af->phase != QCOM_CAM_AF_LOCKED;
}

/* A search that starts with the lens where the last stream parked it begins at the start position */
static void af_take_start(QcomCamAfState *af)
{
    if (af->start_dac == 0U) return;
    af->cur_dac   = af->start_dac;
    af->best_dac  = af->start_dac;
    af->start_dac = 0U;
}

/* Position without any focus information: default_pos of af_core_focus_mode (com.qti.stats.af.so 0x1e0f8), equal to
 * zone 10. The lens starts there. */
static uint16_t af_default_dac(const QcomCamAfState *af)
{
    return af_step_to_dac(af, af_tuning(af)->zone[10]);
}

/* Position after a search without a peak. TempCompensationCtrl of the telephoto camera moves the default position by
 * -7.9 steps per degree above 22 degC, not below step 289 (af_haf_update_defaultpos, com.qti.stats.af.so 0x39d20; used
 * at com.qti.stats.haf.so 0xa1b0c). Up to 4 degrees above the temperature at the start that temperature counts,
 * beyond it the current one with 38 steps added. */
static uint16_t af_fail_dac(const QcomCamAfState *af)
{
    if (af->sensor_id != QCOM_CAM_REAR_TELE || !af->temp_valid) return af_default_dac(af);
    const int32_t warm = (af->temp_c - af->temp_start_c > 4) ? 1 : 0;
    const int32_t t = warm ? af->temp_c : af->temp_start_c;
    const int32_t pos = (((int32_t)af_tuning(af)->zone[10] + (warm ? 38 : 0)) * 10 - 79 * (t - 22)) / 10;
    return af_step_to_dac(af, (pos < 289) ? 289 : (pos > af->lens_steps - 1) ? af->lens_steps - 1 : pos);
}

/* The first temperature of a stream is the one at the start. It is kept over a restart within 120 s unless the sensor
 * is colder now (af_haf_init_temp_compensation, com.qti.stats.af.so 0x398d0). */
void qcom_cam_af_set_temperature(QcomCamAfState *af, int32_t temp_c, uint64_t qtimer)
{
    if (!af) return;
    if (af->temp_restart) {
        af->temp_restart = 0U;
        if (!af->temp_valid || temp_c < af->temp_start_c || qtimer == 0ULL ||
            qtimer - af->temp_start_qtimer > 120ULL * 19200000ULL) {
            af->temp_start_c      = temp_c;
            af->temp_start_qtimer = qtimer;
        }
    }
    af->temp_c     = temp_c;
    af->temp_valid = 1U;
}

/* 1 while a focus operation works with the lens, 0 also while it waits for the exposure or for a confident phase */
int qcom_cam_af_searching(const QcomCamAfState *af)
{
    if (!af || af_awaits_launch(af)) return 0;
    switch (af->phase) {
    case QCOM_CAM_AF_COARSE_SWEEP:
    case QCOM_CAM_AF_FINE_SWEEP:
        return af->scan.wait_ae ? 0 : 1;
    case QCOM_CAM_AF_PDAF_JUMP_1:
    case QCOM_CAM_AF_PDAF_JUMP_2:
        return (af->low_conf_frames > 0U) ? 0 : 1;
    case QCOM_CAM_AF_CDAF_FINE_VERIFY:
        return af->verify_wait ? 0 : 1;
    default:
        return 0;
    }
}

void qcom_cam_af_init(QcomCamAfState *af, QcomCamSensorId id, const QcomCamEepromCal *cal)
{
    if (!af) return;
    for (size_t i = 0U; i < sizeof(*af); i++) ((uint8_t *)af)[i] = 0U;

    af->sensor_id     = id;
    af->has_vcm       = (uint8_t)qcom_cam_sensor_has_vcm(id);
    af->vcm_data_bits = (cal && cal->vcm_data_bits == 12U) ? 12U : 10U;
    af->dac_max       = (af->vcm_data_bits == 12U) ? FUXI_VCM_DAC_MAX_12B : FUXI_VCM_DAC_MAX;
    af->dcc_sign      = 1;
    /* On IMX800 the phase rises with the DAC code, measured from DAC 301 to 826. That is the sign of the official
     * defocus. */
    af->dcc_sign_verified = (id == QCOM_CAM_REAR_MAIN) ? 1U : 0U;

    if (cal && cal->af_valid && cal->af_macro_dac > cal->af_inf_dac) {
        af->inf_dac   = cal->af_inf_dac;
        af->macro_dac = cal->af_macro_dac;
        for (uint32_t i = 0U; i < cal->af_point_cnt && i < FUXI_EEPROM_AF_POINTS; i++) {
            if (cal->af_point_dac[i] == af->inf_dac)   af->inf_cm   = cal->af_point_dist[i];
            if (cal->af_point_dac[i] == af->macro_dac) af->macro_cm = cal->af_point_dist[i];
        }
    } else {
        const uint16_t scale = (af->vcm_data_bits == 12U) ? 4U : 1U;
        af->inf_dac   = (uint16_t)(FUXI_VCM_DEFAULT_INF_DAC * scale);
        af->macro_dac = (uint16_t)(FUXI_VCM_DEFAULT_MACRO_DAC * scale);
    }

    /* Steps and margins of the EEPROMDriverData and actuator nodes of com.qti.sensormodule.fuxi_semco_*.bin, applied as
     * in CalibrateActuatorDriverData (camera.qcom.so 0x154f5c4) */
    const uint32_t span    = (uint32_t)(af->macro_dac - af->inf_dac);
    const uint32_t inf_ext = (span * ((id == QCOM_CAM_REAR_TELE) ? 50U : 20U)) / 100U;
    const uint32_t mac_ext = (span * ((id == QCOM_CAM_REAR_TELE) ? 30U : 10U)) / 100U;
    af->lens_steps = (id == QCOM_CAM_REAR_TELE) ? 600U : 900U;
    af->min_dac = (af->inf_dac > inf_ext) ? (uint16_t)(af->inf_dac - inf_ext) : 0U;
    af->max_dac = ((uint32_t)af->macro_dac + mac_ext < (uint32_t)af->dac_max)
                      ? (uint16_t)((uint32_t)af->macro_dac + mac_ext) : af->dac_max;
    af->cur_dac    = af_default_dac(af);
    af->gain_q8    = 256U;
    af->ae_settled = 1U;

    qcom_cam_af_default_roi(&af->roi);
    af->best_dac     = af->cur_dac;
    af->auto_enabled = af->has_vcm;
    af->continuous   = af->has_vcm;
    af->first_run    = 1U;
    af->phase        = af->has_vcm ? QCOM_CAM_AF_IDLE : QCOM_CAM_AF_MANUAL;
}

/* Lens position at the start of a stream: the distance the other camera is focused at, or the default position
 * (af_process_frame, com.qti.stats.af.so 0x40538..0x405dc). */
void qcom_cam_af_stream_start(QcomCamAfState *af, uint32_t peer_cm_q8, int use_pdaf)
{
    if (!af || !af->has_vcm) return;
    af->first_run    = 1U;
    af->ae_settled   = 0U;
    af->temp_restart = 1U;
    /* PDAF 0x28 of the tuning files marks the dual pixel sensor: 1 for IMX800, 0 for S5K3K1 */
    af->launch_wait  = (af->sensor_id == QCOM_CAM_REAR_MAIN && use_pdaf) ? 0U : 1U;
    const uint16_t peer = af_distance_to_dac(af, peer_cm_q8);
    af->start_dac = peer ? peer : af_default_dac(af);
    if (af->auto_enabled || af->phase != QCOM_CAM_AF_MANUAL) af_take_start(af);
}

void qcom_cam_af_set_exposure(QcomCamAfState *af, const QcomCamAeState *ae, uint32_t gain_q8)
{
    if (!af || !ae) return;
    af->ae_settled = (ae->steady || ae->locked || ae->manual_mode || !ae->auto_enabled) ? 1U : 0U;
    af->ae_error   = (uint16_t)u32_abs_diff(ae->measured_luma8, ae->target_luma8);
    af->gain_q8    = gain_q8 ? gain_q8 : 256U;
    /* BV as the exposure library reports it (com.qti.stats.aec.so 0x22dc4..0x22e70): log2(N^2) + log2(1 / t) -
     * log2(0.3 ISO) - log2(E / Ef). Time and ISO are those of the new exposure E, Ef is the exposure of the frame, and the
     * last term is 0 once the exposure rests. ISO is 50 at gain 1 on every camera (ISO100Gain 2.0, aecxarbitration). The
     * f-numbers are those of the sensor modules. */
    const uint64_t n2  = (af->sensor_id == QCOM_CAM_REAR_TELE) ? 400ULL : 324ULL; /* N^2 x 100 */
    const uint64_t g   = ((uint64_t)ae->cur_gain_q8 * ae->cur_isp_dgain_q8) >> 8;
    const uint64_t cmd = (uint64_t)ae->cur_lines * ae->cur_gain_q8 * ae->cur_isp_dgain_q8;
    const uint64_t app = (uint64_t)ae->applied_lines * ae->applied_gain_q8 * ae->applied_isp_dgain_q8;
    const uint64_t tg  = (ae->cur_shutter_ns ? ae->cur_shutter_ns : 1ULL) * (g ? g : 256ULL);
    uint64_t bv = n2 * 43690666667ULL / tg; /* 1e9 x 256^2 / (100 x 0.3 x 50) */
    if (cmd >= 1024ULL && app != 0ULL) {
        const uint64_t part = app / (cmd >> 10); /* Ef / E, Q10 */
        bv = (bv * ((part > 65536ULL) ? 65536ULL : part)) >> 10;
    }
    af->bv_q8 = (bv > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)bv;
}

/* Brightness change of the 8 x 8 centre cells of the 16 x 16 luma grid against the grid at the lock. Both are scaled to
 * a mean of 60, so a uniform exposure change is no scene change (af_generate_sadr_stats, com.qti.stats.af.so
 * 0x1b2bc..0x1c948). The CAF_SADR monitor takes a median and a mean over three frames and reports a change after two
 * frames above the threshold, and its end after 20 below (com.qti.stats.haf.so 0xa7040). */
void qcom_cam_af_scene_luma(QcomCamAfState *af, const uint16_t luma[256])
{
    if (!af || !luma || af->phase != QCOM_CAM_AF_LOCKED) return;
    uint64_t sum = 0ULL;
    for (uint32_t i = 0U; i < 256U; i++) sum += luma[i];
    if (sum < 256ULL * 256ULL) return; /* mean below 1 of 255 */
    uint32_t diff = 0U;
    for (uint32_t r = 0U; r < 8U; r++) {
        for (uint32_t c = 0U; c < 8U; c++) {
            const uint32_t v = (uint32_t)((uint64_t)luma[(r + 4U) * 16U + c + 4U] * (60ULL * 256ULL * 16ULL) / sum);
            const uint16_t n = (uint16_t)((v > 0xFFFFU) ? 0xFFFFU : v); /* Q4 */
            if (af->scene_ref_valid) diff += u32_abs_diff(n, af->scene_ref[r * 8U + c]);
            else                     af->scene_ref[r * 8U + c] = n;
        }
    }
    if (!af->scene_ref_valid) {
        af->scene_ref_valid = 1U;
        return;
    }
    /* diff / 64 in Q8 */
    af->scene_raw[2] = af->scene_raw[1];
    af->scene_raw[1] = af->scene_raw[0];
    af->scene_raw[0] = diff / 4U;
    const uint32_t a = af->scene_raw[0], b = af->scene_raw[1], d = af->scene_raw[2];
    const uint32_t lo = (a < b) ? a : b, hi = (a < b) ? b : a;
    af->scene_med[2] = af->scene_med[1];
    af->scene_med[1] = af->scene_med[0];
    af->scene_med[0] = (d < lo) ? lo : (d > hi) ? hi : d;
    af->scene_diff_q8 = (af->scene_med[0] + af->scene_med[1] + af->scene_med[2]) / 3U;
    if ((af->scene_diff_q8 > af_tuning(af)->scene_q8) == (af->scene_state != 0U)) {
        af->scene_hold = 0U;
    } else if (++af->scene_hold >= (af->scene_state ? AF_SCENE_LOW_CNT : AF_SCENE_HIGH_CNT)) {
        af->scene_state ^= 1U;
        af->scene_hold   = 0U;
    }
    if (!af->scene_state)          af->scene_cnt -= (af->scene_cnt > 0U) ? 1U : 0U;
    else if (af->scene_cnt < 255U) af->scene_cnt++;
}

/* SpotLightTuning: from an exposure index on, a cell is saturated above a share of its pixels, and that many such cells in
 * the focus region are a spotlight (af_spd_detect_init 0xa42a0, af_spd_numb_BG_saturat_grid 0xa4e20). */
int qcom_cam_af_spotlight_limits(const QcomCamAfState *af, uint32_t lux_idx, uint32_t *out_pct, uint32_t *out_cells)
{
    static const uint16_t kIdx[4] QCOM_CAM_RO_DATA = { 450U, 350U, 250U, 150U };
    static const uint8_t kPct[2][5] QCOM_CAM_RO_DATA = { { 50U, 55U, 60U, 70U, 75U }, { 2U, 5U, 8U, 25U, 65U } };
    static const uint8_t kCells[2][5] QCOM_CAM_RO_DATA = { { 2U, 2U, 3U, 4U, 4U }, { 1U, 2U, 5U, 6U, 8U } };
    if (!af || !af->has_vcm) return 0;
    const uint32_t tele = (af->sensor_id == QCOM_CAM_REAR_TELE) ? 1U : 0U;
    if (!tele && lux_idx < 10U) return 0;
    uint32_t i = 0U;
    while (i < 4U && lux_idx < kIdx[i]) i++;
    *out_pct   = kPct[tele][i];
    *out_cells = kCells[tele][i];
    return 1;
}

static int af_scene_changed(const QcomCamAfState *af)
{
    return af->scene_cnt >= af_tuning(af)->scene_cnt;
}

/* =========================================================================
 * Contrast search: af_single_hj_search of com.qti.stats.haf.so (0x9bdc0). A coarse pass runs from the start position
 * towards the nearer or farther end until the sharpness falls. If the first direction falls at once, a second pass
 * covers the other side. A pass in fine steps around the best position ends the search. A curve without a peak over
 * the whole range counts as failure.
 * ========================================================================= */
static uint32_t scan_bv_index(const QcomCamAfState *af)
{
    const uint16_t *b = af_tuning(af)->bv_q8;
    if (af->bv_q8 >= AF_BV_BRIGHT_Q8) return 7U;
    for (uint32_t i = 0U; i < 5U; i++) {
        if (af->bv_q8 <= b[i]) return i + 1U;
    }
    return 6U;
}

/* Step width in lens steps: mean of the widths at a position and at the next one (0x99410, 0x998b0) */
static int32_t scan_step(const QcomCamAfState *af, int32_t pos, int far, int fine)
{
    const AfTuning *t = af_tuning(af);
    const uint8_t  *w = fine ? t->fine_steps : t->scan_steps;
    int32_t sum = 0, p = pos;
    for (uint32_t i = 0U; i < 2U; i++) {
        const uint32_t k = (p > t->zone[10]) ? 0U : (p > t->zone[7]) ? 1U : (p > t->zone[4]) ? 2U
                                                                       : (p > t->zone[3]) ? 3U : 4U;
        /* The next position follows the coarse width in both cases. */
        p += far ? (int32_t)t->scan_steps[k] : -(int32_t)t->scan_steps[k];
        if (p < t->zone[0])  p = t->zone[0];
        if (p > t->zone[11]) p = t->zone[11];
        sum += w[k];
    }
    return sum / 2;
}

static int32_t scan_clamp(const QcomCamAfState *af, int32_t pos)
{
    const AfTuning *t = af_tuning(af);
    return (pos < t->zone[0]) ? t->zone[0] : (pos > t->zone[11]) ? t->zone[11] : pos;
}

static void scan_goto(QcomCamAfState *af, int32_t pos)
{
    af->scan.pos = (uint16_t)scan_clamp(af, pos);
    af->cur_dac  = af_step_to_dac(af, af->scan.pos);
}

static void scan_clear(QcomCamAfScan *sc)
{
    for (size_t i = 0U; i < sizeof(*sc); i++) ((uint8_t *)sc)[i] = 0U;
}

/* Start position and direction (0x9c7e0..0x9cd20): zone 10 towards near in the first search of a stream, otherwise one
 * step behind the current position. */
static void scan_begin(QcomCamAfState *af)
{
    const AfTuning *t  = af_tuning(af);
    QcomCamAfScan  *sc = &af->scan;
    const int32_t ref  = af_dac_to_step(af, af->cur_dac);
    scan_clear(sc);
    if (af->first_run) {
        sc->start = t->zone[10];
    } else {
        const int upper = (ref > t->zone[7]) ? 1 : 0;
        int32_t from = ref;
        sc->far = upper ? 0U : 1U;
        if (ref > t->zone[t->far_zone]) from = t->zone[10];
        else if (ref < t->zone[2])      from = t->zone[2];
        const int32_t w = scan_step(af, from, sc->far, 0);
        sc->start = (uint16_t)scan_clamp(af, upper ? from + w : from - w);
    }
    af->phase = QCOM_CAM_AF_COARSE_SWEEP;
    scan_goto(af, sc->start);
}

/* The search waits for the exposure: a settled exposure, a luma within 5 of the target for 3 frames, or 5 frames
 * without either; then one more frame (af_single_hj_handle_state_wait_aec_stable, 0x9b890). */
static int scan_exposure_ready(QcomCamAfState *af)
{
    int ready = af->ae_settled ? 1 : 0;
    if (!ready) {
        if (af->ae_error < AF_AE_LUMA) {
            af->ae_luma_cnt++;
            af->ae_wait_cnt = 0U;
        } else {
            af->ae_wait_cnt++;
            af->ae_luma_cnt = 0U;
        }
        ready = (af->ae_luma_cnt >= AF_AE_LUMA_CNT || af->ae_wait_cnt >= AF_AE_WAIT_MAX) ? 1 : 0;
    }
    if (!ready) {
        af->ae_ready_cnt = 0U;
        return 0;
    }
    return (++af->ae_ready_cnt >= 2U) ? 1 : 0;
}

/* The mean phase offset at the focus the contrast chose is the reference of the monitoring that follows. */
static void af_lock(QcomCamAfState *af, uint16_t dac, uint64_t score)
{
    af->phase               = QCOM_CAM_AF_LOCKED;
    af->cur_dac             = dac;
    af->best_dac            = dac;
    af->locked_score        = score;
    af->lock_ok             = (score > 0ULL) ? 1U : 0U;
    af->first_run           = 0U;
    af->low_conf_frames     = 0U;
    af->pd_retrigger_frames = 0U;
    af->pd_hist_cnt         = 0U;
    af->pd_ref_dac          = 0;
    af->pd_ref_ok           = 0U;
    af->refocus             = 0U;
    af->pd_conflict         = 0U;
    af->pd_run              = 0U;
    af->pd_ref_wait         = (score > 0ULL) ? AF_STABLE_CNT : 0U;
    af->scene_ref_valid     = 0U;
    af->scene_hold          = 0U;
    af->scene_state         = 0U;
    af->scene_cnt           = 0U;
    af->scene_diff_q8       = 0U;
    for (uint32_t i = 0U; i < 3U; i++) af->scene_raw[i] = af->scene_med[i] = 0U;
}

/* Highest point of the parabola through three positions, x[1] holding the highest score. */
static int32_t af_parabola_peak(const uint16_t x[3], const uint64_t f[3])
{
    const int64_t da = (int64_t)x[1] - x[0], dc = (int64_t)x[1] - x[2];
    const int64_t fa = (int64_t)(f[1] - f[0]), fc = (int64_t)(f[1] - f[2]);
    const int64_t den = 2 * (da * fc - dc * fa);
    if (den == 0) return x[1];
    return (int32_t)((int64_t)x[1] - (da * da * fc - dc * dc * fa) / den);
}

static int scan_below(uint64_t v, uint64_t ref, uint32_t pct)
{
    return v * 100ULL < ref * pct;
}

/* Best position with the curve through its neighbours (0x9a1b0) */
static void scan_success(QcomCamAfState *af)
{
    const QcomCamAfScan *sc = &af->scan;
    const uint32_t b = sc->best;
    int32_t pos = sc->step[b];
    if (b > 0U && b + 1U < sc->n && sc->step[b - 1U] != sc->step[b + 1U]) {
        pos = scan_clamp(af, af_parabola_peak(&sc->step[b - 1U], &sc->fv[b - 1U]));
    }
    const uint64_t top = sc->fv[b];
    af->best_score = top;
    af_lock(af, af_step_to_dac(af, pos), top);
}

/* No peak (0xa1ce8, 0xa2fe4) */
static void scan_fail(QcomCamAfState *af)
{
    af->best_score = 0ULL;
    af_lock(af, af_fail_dac(af), 0ULL);
}

/* Fine pass from the side of the last sample back over the best position (0x9ad60) */
static void scan_begin_fine(QcomCamAfState *af)
{
    QcomCamAfScan *sc = &af->scan;
    const uint32_t b  = sc->best;
    const int32_t  p  = sc->step[b];
    const int      far = sc->far;
    const int32_t  w   = scan_step(af, p, far, 0);
    const int32_t  wf  = scan_step(af, p, far, 1);
    int32_t prev = (b == 0U) ? w : iabs32((int32_t)sc->step[b - 1U] - p);
    int32_t next = (b + 1U >= sc->n) ? w : iabs32((int32_t)sc->step[b + 1U] - p);
    if (b > 0U && b + 1U < sc->n) {
        const int64_t dp = (int64_t)(sc->fv[b] - sc->fv[b - 1U]), dn = (int64_t)(sc->fv[b] - sc->fv[b + 1U]);
        if (dp < dn && dp > 0 && dn < 4 * dp) {
            const int32_t q = (int32_t)(dn * 1000 / dp);
            prev = prev * (q / 6 + 633) / 1000;
            next = next * (500 - q / 5) / 1000;
        } else if (dn < dp && dn > 0 && dp < 4 * dn) {
            const int32_t q = (int32_t)(dp * 1000 / dn);
            prev = prev * (967 - q / 6) / 1000;
            next = next * (q / 6 + 133) / 1000;
        }
    }
    scan_clear(sc);
    sc->fine = 1U;
    sc->far  = far ? 0U : 1U;
    /* One step more than the range, so the lens passes the range from one side */
    const int32_t start = far ? p + next + 2 * wf : p - next - 2 * wf;
    sc->end  = (uint16_t)scan_clamp(af, far ? p - prev : p + prev);
    af->phase = QCOM_CAM_AF_FINE_SWEEP;
    scan_goto(af, start);
}

static void scan_begin_reverse(QcomCamAfState *af)
{
    QcomCamAfScan *sc = &af->scan;
    const int32_t p = sc->step[sc->best];
    const int32_t w = scan_step(af, p, sc->far, 0);
    const int32_t from = scan_clamp(af, sc->far ? p + w : p - w);
    sc->far      = sc->far ? 0U : 1U;
    sc->reversed = 1U;
    sc->pass     = sc->n;
    sc->start    = (uint16_t)from;
    scan_goto(af, from);
}

enum { SCAN_RISING = 1U, SCAN_FALLING = 2U, SCAN_LEVEL = 3U };
enum { SCAN_GO_ON = 0, SCAN_FELL, SCAN_PEAK };

/* Verdict on the last samples of a coarse pass (af_single_hj_get_pre_scan_result, 0x9eb20..0xa0860) */
static int scan_verdict(QcomCamAfState *af)
{
    const AfTuning *t  = af_tuning(af);
    QcomCamAfScan  *sc = &af->scan;
    const uint32_t bv = scan_bv_index(af), i = sc->n - 1U, cnt = sc->n - sc->pass;
    uint64_t top = 0ULL;
    for (uint32_t k = sc->reversed ? sc->pass : 0U; k <= i; k++) {
        if (sc->fv[k] > top) top = sc->fv[k];
    }
    if (cnt < 2U || i < 2U) return SCAN_GO_ON;
    const uint32_t t0 = sc->trend[i], t1 = sc->trend[i - 1U], t2 = sc->trend[i - 2U];
    if (cnt == 2U) {
        if (t1 == SCAN_FALLING && t0 == SCAN_FALLING && scan_below(sc->fv[i], top, t->dec3[bv])) return SCAN_FELL;
        if (t1 == SCAN_RISING && t0 == SCAN_FALLING && sc->best == i - 1U &&
            scan_below(sc->fv[i], top, t->peak3[bv])) return SCAN_PEAK;
        return SCAN_GO_ON;
    }
    if (t0 == 0U || t1 == 0U || t2 == 0U) return SCAN_GO_ON;
    const uint32_t up = (t0 == SCAN_RISING) + (t1 == SCAN_RISING) + (t2 == SCAN_RISING);
    const uint32_t dn = (t0 == SCAN_FALLING) + (t1 == SCAN_FALLING) + (t2 == SCAN_FALLING);
    if (dn == 0U || (dn == 1U && up == 0U)) return SCAN_GO_ON;
    if (up == 0U) {
        int fell = (sc->peak_down > 4U) ? 1 : 0;
        if (sc->noise == 0U) {
            if (scan_below(sc->fv[i], top, t->dec[bv]) || (sc->far && sc->peak_down >= 3U)) fell = 1;
        } else if (sc->noise <= 2U && scan_below(sc->fv[i], top, t->dec_noise[bv])) {
            fell = 1;
            sc->noise = 0U;
        }
        return !fell ? SCAN_GO_ON : sc->peak_seen ? SCAN_PEAK : SCAN_FELL;
    }
    /* A rise followed by a fall; every other order counts as noise */
    if ((t2 == SCAN_RISING && t0 != SCAN_RISING) || (t2 == SCAN_LEVEL && t1 == SCAN_RISING && t0 == SCAN_FALLING)) {
        uint32_t hi = i;
        for (uint32_t k = 1U; k <= 3U && k <= i; k++) {
            if (sc->fv[i - k] > sc->fv[hi]) hi = i - k;
        }
        sc->peak_seen = (hi == sc->best && hi != i && hi + 3U != i) ? 1U : 0U;
        for (uint32_t k = 0U; k < 3U && sc->peak_seen; k++) {
            const uint32_t tr = sc->trend[i - k];
            const uint64_t v = sc->fv[i - k], p = sc->fv[i - k - 1U];
            if ((tr == SCAN_FALLING && !scan_below(v, p, (af->sensor_id == QCOM_CAM_REAR_TELE) ? 90U : 96U)) ||
                (tr == SCAN_RISING && v * 1000ULL < p * 1035ULL)) sc->peak_seen = 0U;
        }
        return (sc->noise == 0U && scan_below(sc->fv[i], sc->fv[sc->best], t->peak[bv])) ? SCAN_PEAK : SCAN_GO_ON;
    }
    sc->peak_seen = 0U;
    if (sc->noise < 255U) sc->noise++;
    return SCAN_GO_ON;
}

static void scan_add(QcomCamAfState *af, uint64_t fv)
{
    QcomCamAfScan *sc = &af->scan;
    if (sc->n >= QCOM_CAM_AF_SCAN_MAX) return;
    const uint32_t i = sc->n++;
    sc->step[i] = sc->pos;
    sc->fv[i]   = fv;
    if (i > 0U) {
        /* Smallest change that counts as a trend: ContrastAF 0x1f0 and 0x1f4, with a spotlight 0x1f8 and 0x1fc
         * (0x9ddb4) */
        const uint64_t p = sc->fv[i - 1U];
        const uint32_t up = af->spotlight ? 1035U : 1020U, dn = af->spotlight ? 920U : 980U;
        sc->trend[i] = (uint8_t)((fv * 1000ULL > p * up) ? SCAN_RISING : (fv * 1000ULL < p * dn) ? SCAN_FALLING : SCAN_LEVEL);
    }
    if (sc->trend[i] == SCAN_RISING)  sc->peak_down = 0U;
    if (sc->trend[i] == SCAN_FALLING) sc->peak_down++;
    if (fv > sc->fv[sc->best]) sc->best = (uint8_t)i;
    if (fv > 0ULL && (sc->fv_min == 0ULL || fv < sc->fv_min)) sc->fv_min = fv;
}

/* One sample of the contrast search. The lens moves in every case except while the exposure is awaited. */
static int scan_run(QcomCamAfState *af, uint64_t fv)
{
    const AfTuning *t  = af_tuning(af);
    QcomCamAfScan  *sc = &af->scan;
    if (sc->wait_ae) {
        if (!scan_exposure_ready(af)) return 0;
        sc->wait_ae = 0U;
        scan_begin(af);
        return 1;
    }
    scan_add(af, fv);
    if (sc->n >= QCOM_CAM_AF_SCAN_MAX) {
        scan_success(af);
        return 1;
    }
    const int32_t pos = sc->pos, near = t->zone[0], end = t->zone[11];

    if (sc->fine) {
        const int done = sc->far ? (pos >= sc->end) : (pos <= sc->end);
        if (done || sc->peak_down > 0U) {
            scan_success(af);
        } else {
            const int32_t w = scan_step(af, pos, sc->far, 1);
            scan_goto(af, sc->far ? pos + w : pos - w);
        }
        return 1;
    }

    const int     verdict = scan_verdict(af);
    const int     at_end  = sc->far ? (pos >= end) : (pos <= near);
    const int32_t far_z   = t->zone[t->far_zone], start = sc->start;
    const uint64_t top    = sc->fv[sc->best];
    /* The range has been covered from end to end, or to the end of a pass that began between the zones, and the lowest
     * sample is close to the highest: no peak (af_single_hj_flat_curve_detection_by_fratio, 0xa1798) */
    const int covered = (sc->far && start <= t->zone[4] && pos >= far_z) || (!sc->far && start >= far_z && pos <= t->zone[2]) ||
                        (start > t->zone[2] && start < far_z && at_end);
    const int flat = (top == 0ULL && at_end) || (covered && !scan_below(sc->fv_min, top, t->flat[scan_bv_index(af)]));

    if (verdict == SCAN_FELL && flat) {
        scan_fail(af);
    } else if (verdict == SCAN_FELL && !sc->reversed) {
        scan_begin_reverse(af);
    } else if (verdict != SCAN_GO_ON) {
        scan_begin_fine(af);
    } else if (!at_end) {
        const int32_t w = scan_step(af, pos, sc->far, 0);
        scan_goto(af, sc->far ? pos + w : pos - w);
    } else {
        /* The end of the range (0xa2b50..0xa3344) */
        const uint32_t i = sc->n - 1U;
        const int ends = (sc->far && start <= t->rev_end && pos >= far_z) || (!sc->far && start >= far_z && pos <= t->rev_end);
        /* A curve that still rises at the near end has its peak there: MacroIncreaseThres and ContrastAF 0x318. A flat
         * curve under a spotlight does not count (0xa2cdc). */
        uint32_t drops = 0U;
        for (uint32_t k = 1U; k <= i; k++) {
            if (sc->step[k] <= t->zone[3] && sc->fv[k] <= sc->fv[k - 1U]) drops++;
        }
        const int macro = !sc->far && !(flat && af->spotlight) && i - sc->pass >= 3U && drops <= 1U &&
                          ((sc->best == i && sc->fv[i] * 10ULL >= sc->fv[i - 1U] * 12ULL) ||
                           (sc->best == i - 1U && sc->fv[i] * 100ULL > sc->fv[i - 1U] * 95ULL));
        if (macro) scan_success(af);
        else if (!sc->reversed && !ends && (!sc->peak_seen || flat)) scan_begin_reverse(af);
        else if (flat && !sc->peak_seen) scan_fail(af);
        else scan_begin_fine(af);
    }
    return 1;
}

void qcom_cam_af_start_now(QcomCamAfState *af, int use_pdaf)
{
    if (!af || !af->has_vcm) return;
    af->now_active = 1U;
    qcom_cam_af_trigger_hybrid(af, use_pdaf);
}

void qcom_cam_af_hint(QcomCamAfState *af, int use_pdaf)
{
    if (!af || !af->has_vcm || !af->auto_enabled) return;
    if (af->phase == QCOM_CAM_AF_IDLE) {
        qcom_cam_af_trigger_hybrid(af, use_pdaf);
    } else if (af->phase == QCOM_CAM_AF_LOCKED && use_pdaf) {
        af->check           = 1U;
        af->low_conf_frames = 0U;
    }
}

void qcom_cam_af_finish_now(QcomCamAfState *af)
{
    if (!af || !af->now_active || af->phase != QCOM_CAM_AF_LOCKED) return;
    af->now_active = 0U;
    if (!af->continuous) af->auto_enabled = 0U;
}

void qcom_cam_af_trigger(QcomCamAfState *af)
{
    if (!af || !af->has_vcm) return;
    af->auto_enabled    = 1U;
    af->check           = 0U;
    af->low_conf_frames = 0U;
    af->ae_luma_cnt     = 0U;
    af->ae_wait_cnt     = 0U;
    af->ae_ready_cnt    = 0U;
    af->verify_zero_dac = -1;
    af->phase           = QCOM_CAM_AF_COARSE_SWEEP;
    af_take_start(af);
    if (af->ae_settled) {
        scan_begin(af);
    } else {
        scan_clear(&af->scan);
        af->scan.wait_ae = 1U;
    }
}

void qcom_cam_af_trigger_hybrid(QcomCamAfState *af, int use_pdaf)
{
    if (!af || !af->has_vcm) return;
    if (!use_pdaf) {
        qcom_cam_af_trigger(af);
        return;
    }
    af_take_start(af);
    scan_clear(&af->scan);
    af->auto_enabled        = 1U;
    af->phase               = QCOM_CAM_AF_PDAF_JUMP_1;
    af->check               = 0U;
    af->pd_turns            = 0U;
    af->pd_same             = 0U;
    af->low_conf_frames     = 0U;
    af->pd_retrigger_frames = 0U;
    af->prev_moved_dac      = 0;
    af->prev_pd_corr_q8     = 0;
    af->prev_defocus        = 0;
    af->verify_zero_dac     = -1;
    af->refocus             = 0U;
}

void qcom_cam_af_set_auto(QcomCamAfState *af, int auto_enable)
{
    if (!af || !af->has_vcm) return;
    af->continuous = auto_enable ? 1U : 0U;
    if (auto_enable) {
        const int was_held = !af->auto_enabled;
        af->auto_enabled = 1U;
        if (was_held || af->phase == QCOM_CAM_AF_MANUAL || af->phase == QCOM_CAM_AF_IDLE) {
            qcom_cam_af_trigger(af);
        }
    } else if (!af->now_active) {
        af->auto_enabled = 0U;
        af->phase        = QCOM_CAM_AF_MANUAL;
    }
}

int qcom_cam_af_update_face_roi(QcomCamAfState *af, const QcomCamAfRoi *face_roi, int face_present)
{
    if (!af) return -1;
    if (!face_present || !face_roi) {
        if (af->face_hold_frames > 0U) {
            af->face_hold_frames--;
            if (af->face_hold_frames == 0U && af->roi.source == QCOM_CAM_AF_ROI_FACE) {
                qcom_cam_af_default_roi(&af->roi);
                return 1;
            }
        }
        return 0;
    }

    QcomCamAfRoi clamped;
    af_sanitize_roi(face_roi, &clamped);
    clamped.source = QCOM_CAM_AF_ROI_FACE;

    if (af->face_hold_frames == 0U || af->face_roi.face_id != clamped.face_id) {
        af->face_roi         = clamped;
        af->face_hold_frames = FUXI_AF_FACE_HOLD_FRAMES;
        if (af->roi.source != QCOM_CAM_AF_ROI_TOUCH) {
            af->roi = clamped;
            return 1;
        }
        return 0;
    }

    /* Same tracked face_id: apply Q8 EMA (alpha = 64/256 = 0.25) */
    af->face_hold_frames = FUXI_AF_FACE_HOLD_FRAMES;
    QcomCamAfRoi sm = af->face_roi;
    sm.x_q16  = (3U * af->face_roi.x_q16 + clamped.x_q16 + 2U) >> 2;
    sm.y_q16  = (3U * af->face_roi.y_q16 + clamped.y_q16 + 2U) >> 2;
    sm.w_q16  = (3U * af->face_roi.w_q16 + clamped.w_q16 + 2U) >> 2;
    sm.h_q16  = (3U * af->face_roi.h_q16 + clamped.h_q16 + 2U) >> 2;
    sm.weight = clamped.weight;
    af_sanitize_roi(&sm, &sm);
    sm.source = QCOM_CAM_AF_ROI_FACE;

    /* Deadband while locked: ignore <3% center shift and <8% size change */
    const uint32_t old_cx = af->roi.x_q16 + (af->roi.w_q16 >> 1);
    const uint32_t old_cy = af->roi.y_q16 + (af->roi.h_q16 >> 1);
    const uint32_t new_cx = sm.x_q16 + (sm.w_q16 >> 1);
    const uint32_t new_cy = sm.y_q16 + (sm.h_q16 >> 1);
    const uint32_t dx = u32_abs_diff(new_cx, old_cx);
    const uint32_t dy = u32_abs_diff(new_cy, old_cy);
    const uint32_t dw = u32_abs_diff(sm.w_q16, af->roi.w_q16);
    const uint32_t dh = u32_abs_diff(sm.h_q16, af->roi.h_q16);

    af->face_roi = sm;
    if (af->roi.source == QCOM_CAM_AF_ROI_TOUCH) {
        return 0; /* Touch ROI supersedes face tracking */
    }
    if (af->phase == QCOM_CAM_AF_LOCKED &&
        dx < FUXI_AF_FACE_DEADBAND_POS_Q16 &&
        dy < FUXI_AF_FACE_DEADBAND_POS_Q16 &&
        dw < FUXI_AF_FACE_DEADBAND_SIZE_Q16 &&
        dh < FUXI_AF_FACE_DEADBAND_SIZE_Q16) {
        return 0;
    }
    af->roi = sm;
    return 1;
}

int qcom_cam_af_set_roi(QcomCamAfState *af, const QcomCamAfRoi *roi)
{
    if (!af) return -1;
    if (!roi || roi->source == QCOM_CAM_AF_ROI_CENTER) {
        qcom_cam_af_default_roi(&af->roi);
        if (af->has_vcm && af->auto_enabled) {
            qcom_cam_af_trigger_hybrid(af, 1);
        }
        return 0;
    }
    if (roi->source == QCOM_CAM_AF_ROI_FACE) {
        const int changed = qcom_cam_af_update_face_roi(af, roi, 1);
        if (changed > 0 && af->has_vcm && af->auto_enabled && af->phase == QCOM_CAM_AF_LOCKED) {
            qcom_cam_af_trigger_hybrid(af, 1);
        }
        return 0;
    }
    if (roi->source == QCOM_CAM_AF_ROI_WINDOW) {
        QcomCamAfRoi win;
        af_sanitize_roi(roi, &win);
        const int same = (af->roi.source == QCOM_CAM_AF_ROI_WINDOW &&
                          af->roi.x_q16 == win.x_q16 && af->roi.y_q16 == win.y_q16 &&
                          af->roi.w_q16 == win.w_q16 && af->roi.h_q16 == win.h_q16);
        af->roi = win;
        if (same || !af->has_vcm || !af->auto_enabled) return 0;
        if (af->phase == QCOM_CAM_AF_LOCKED) {
            /* Scores of the two windows are not comparable. PD defocus or a later score drop restarts AF. */
            af->rebaseline = 1U;
        } else {
            qcom_cam_af_trigger_hybrid(af, 1);
        }
        return 0;
    }
    /* QCOM_CAM_AF_ROI_TOUCH: highest priority override */
    af_sanitize_roi(roi, &af->roi);
    af->roi.source         = QCOM_CAM_AF_ROI_TOUCH;
    if (af->has_vcm && af->auto_enabled) {
        qcom_cam_af_trigger_hybrid(af, 1);
    }
    return 0;
}

uint16_t qcom_cam_af_set_manual(QcomCamAfState *af, uint16_t dac)
{
    if (!af) return 0U;
    const uint16_t max_d = af->dac_max ? af->dac_max : FUXI_VCM_DAC_MAX;
    if (dac > max_d) dac = max_d;
    af->auto_enabled = 0U;
    af->continuous   = 0U;
    af->now_active   = 0U;
    af->start_dac    = 0U;
    af->phase        = QCOM_CAM_AF_MANUAL;
    af->cur_dac      = dac;
    af->best_dac     = dac;
    return dac;
}

/* Sharpness of the window the phase came from: the cells of the CAF10 grid whose centre lies in it */
static uint64_t af_window_score(const QcomCamAfState *af, uint64_t region_score)
{
    if (af->verify_w_q16 == 0U) return region_score;
    const uint32_t n  = QCOM_CAM_AF_CELL_GRID;
    const uint32_t gx = af->grid_w_q16 ? af->grid_x_q16 : af->roi.x_q16;
    const uint32_t cw = (af->grid_w_q16 ? af->grid_w_q16 : af->roi.w_q16) / n, ch = af->roi.h_q16 / n;
    uint64_t sum = 0ULL;
    for (uint32_t i = 0U; i < n * n; i++) {
        const uint32_t x = gx + (i % n) * cw + cw / 2U, y = af->roi.y_q16 + (i / n) * ch + ch / 2U;
        if (x >= af->verify_x_q16 && x < af->verify_x_q16 + af->verify_w_q16 &&
            y >= af->verify_y_q16 && y < af->verify_y_q16 + af->verify_h_q16) {
            sum += af->cell_sum[i];
        }
    }
    return (sum > 0ULL) ? sum : region_score;
}

/* The contrast check looks for the peak within the distance at which phase and contrast count as different targets.
 * Beyond it lies another object, and the phase decides (the official phase search ends without a check, 0x7ea7c). */
static uint16_t af_climb_to(QcomCamAfState *af, uint16_t from)
{
    const int32_t tol = af_steps_to_dac(af, AF_ZERO_TOLERANCE);
    int32_t to = (int32_t)from + af->verify_step;
    if (to >= af->verify_zero_dac + tol) {
        to = af->verify_zero_dac + tol;
        af->verify_edge = 1U;
    } else if (to <= af->verify_zero_dac - tol) {
        to = af->verify_zero_dac - tol;
        af->verify_edge = 1U;
    }
    return af_clamp_dac(af, to);
}

static void af_enter_fine_verify(QcomCamAfState *af, uint16_t center_dac, int32_t verify_step,
                                 uint64_t cur_cdaf_score, int already_at_center)
{
    /* A rising or falling exposure shifts the scores, so the check starts like the contrast search */
    af->verify_wait      = af->ae_settled ? 0U : 1U;
    af->verify_unsettled = 0U;
    af->ae_luma_cnt  = 0U;
    af->ae_wait_cnt  = 0U;
    af->ae_ready_cnt = 0U;
    af->verify_edge      = 0U;
    if (af->verify_wait) already_at_center = 0;
    af->verify_dacs[0] = center_dac;
    af->verify_dacs[1] = af_clamp_dac(af, (int32_t)center_dac - verify_step);
    af->verify_dacs[2] = af_clamp_dac(af, (int32_t)center_dac + verify_step);
    af->verify_scores[0] = 0ULL;
    af->verify_scores[1] = 0ULL;
    af->verify_scores[2] = 0ULL;
    af->phase = QCOM_CAM_AF_CDAF_FINE_VERIFY;
    if (already_at_center) {
        af->verify_scores[0] = cur_cdaf_score;
        af->verify_idx       = 1U;
        af->cur_dac          = af->verify_dacs[1];
    } else {
        af->verify_idx       = 0U;
        af->cur_dac          = af->verify_dacs[0];
    }
}

/* With phase and contrast at odds a defocus starts a search only in a changed scene with a steady phase
 * (af_pdaf_monitor, com.qti.stats.haf.so 0x68740..0x687c8; af_pdaf_pd_stable_check, 0x7e0b0) */
static int af_refocus_allowed(const QcomCamAfState *af)
{
    if (!af->pd_conflict) return 1;
    if (af->scene_diff_q8 < AF_TRACK_SCENE_Q8 || af->pd_run < AF_TRACK_CNT) return 0;
    int32_t lo = af->pd_track[0], hi = lo;
    for (uint32_t i = 1U; i < AF_TRACK_CNT; i++) {
        if (af->pd_track[i] < lo) lo = af->pd_track[i];
        if (af->pd_track[i] > hi) hi = af->pd_track[i];
    }
    return (af_dac_to_steps(af, hi - lo) <= AF_TRACK_RANGE) ? 1 : 0;
}

/* The main camera refocuses by phase alone, as the official library does in every search (PDAF 0x13c is 0, 0x7ea7c), with
 * the offset the contrast check of the lock has found. */
static void af_refocus(QcomCamAfState *af)
{
    const uint8_t keep = (af->sensor_id == QCOM_CAM_REAR_MAIN && af->pd_ref_ok) ? 1U : 0U;
    qcom_cam_af_trigger_hybrid(af, 1);
    af->refocus = keep;
}

int qcom_cam_af_step(QcomCamAfState *af, uint64_t score, uint16_t *out_next_dac)
{
    if (!af || !af->has_vcm) return 0;
    af->last_score = score;
    if (!af->auto_enabled || af->phase == QCOM_CAM_AF_MANUAL || af_awaits_launch(af)) return 0;

    int moved = 0;
    if (af->phase == QCOM_CAM_AF_COARSE_SWEEP || af->phase == QCOM_CAM_AF_FINE_SWEEP) {
        moved = scan_run(af, score);
    } else if (af->phase != QCOM_CAM_AF_LOCKED || af_scene_changed(af)) {
        /* Without phase data the contrast search takes over, and only a changed scene starts another one. */
        qcom_cam_af_trigger(af);
        moved = 1;
    }
    af->check = 0U;
    if (moved && out_next_dac) *out_next_dac = af->cur_dac;
    return moved;
}

int qcom_cam_af_step_hybrid(QcomCamAfState *af, const QcomCamPdafResult *pd,
                            uint64_t cdaf_score, uint32_t avg_luma10, uint16_t *out_next_dac)
{
    if (!af || !af->has_vcm) return 0;
    (void)avg_luma10;
    af->last_score = cdaf_score;
    if (pd) af->last_pdaf = *pd;
    const int pd_ok = (pd && pd->valid && pd->conf_q10 >= pd->conf_min) ? 1 : 0;
    const AfTuning *t = af_tuning(af);

    if (!af->auto_enabled || af->phase == QCOM_CAM_AF_MANUAL || af_awaits_launch(af)) return 0;

    if (af->phase == QCOM_CAM_AF_IDLE) {
        qcom_cam_af_trigger_hybrid(af, (pd && pd->valid) ? 1 : 0);
        if (af->phase == QCOM_CAM_AF_COARSE_SWEEP) {
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
    }

    if (af->phase == QCOM_CAM_AF_COARSE_SWEEP || af->phase == QCOM_CAM_AF_FINE_SWEEP) {
        return qcom_cam_af_step(af, cdaf_score, out_next_dac);
    }

    if (af->phase == QCOM_CAM_AF_PDAF_JUMP_1 || af->phase == QCOM_CAM_AF_PDAF_JUMP_2) {
        if (!pd_ok) {
            /* Not confident for this many frames: contrast search (af_pdaf_focus_converge, 0x802cc and 0x81a50) */
            const uint32_t wait = (uint32_t)t->conf_wait + (af->first_run ? AF_CONF_WAIT_FIRST : 0U);
            af->low_conf_frames++;
            if (!pd || !pd->valid || af->low_conf_frames >= wait) {
                qcom_cam_af_trigger(af);
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
            return 0;
        }
        af->low_conf_frames = 0U;
        int32_t d = pd->delta_dac - (af->refocus ? af->pd_ref_dac : 0);

        /* Sign self-verification hook (spec §4.2 step 3) */
        if (!af->dcc_sign_verified && af->prev_moved_dac != 0 && iabs32(af->prev_pd_corr_q8) >= 64) {
            const int32_t prev_abs = iabs32(af->prev_pd_corr_q8);
            const int32_t cur_abs  = iabs32(pd->pd_corr_q8);
            const int same_sign    = ((af->prev_pd_corr_q8 > 0 && pd->pd_corr_q8 > 0) ||
                                      (af->prev_pd_corr_q8 < 0 && pd->pd_corr_q8 < 0));
            if (same_sign && cur_abs > prev_abs + 64) {
                af->dcc_sign = (int8_t)(-af->dcc_sign);
                af->dcc_sign_verified = 1U;
                af->prev_defocus = 0;
                d = -d;
            } else if (cur_abs < prev_abs) {
                af->dcc_sign_verified = 1U;
            }
        }

        /* A defocus that keeps changing sign by a large amount does not converge (0x65fb0..0x660d8, 0x87234) */
        if ((d > 0 && af->prev_defocus < 0) || (d < 0 && af->prev_defocus > 0)) {
            if (iabs32(af_dac_to_steps(af, d - af->prev_defocus)) >= (int32_t)t->turn_min) af->pd_turns++;
            af->pd_same = 0U;
        } else if (++af->pd_same >= 2U) {
            af->pd_turns = 0U;
        }
        af->prev_defocus = d;
        if (af->pd_turns >= t->turn_cnt) {
            qcom_cam_af_trigger(af);
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }

        const uint16_t prev = af->cur_dac;
        if (iabs32(d) < af_threshold_dac(af, t->focus_base)) {
            const uint16_t tgt = af_clamp_dac(af, (int32_t)prev + d);
            if (af->refocus) {
                /* A search that begins in focus leaves the lens alone (0x7e680) */
                const int32_t ref = af->pd_ref_dac;
                af_lock(af, (af->prev_moved_dac != 0) ? tgt : prev, cdaf_score);
                af->lock_ok     = 1U;
                af->pd_ref_wait = 0U;
                af->pd_ref_dac  = ref;
                af->pd_ref_ok   = 1U;
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return (af->cur_dac != prev) ? 1 : 0;
            }
            af->verify_zero_dac = (int32_t)prev + d;
            af->verify_x_q16    = pd->win_x_q16;
            af->verify_y_q16    = pd->win_y_q16;
            af->verify_w_q16    = pd->win_w_q16;
            af->verify_h_q16    = pd->win_h_q16;
            af_enter_fine_verify(af, tgt, af_threshold_dac(af, t->fine_range), af_window_score(af, cdaf_score),
                                 tgt == prev);
        } else {
            af->cur_dac         = af_clamp_dac(af, (int32_t)prev + pdaf_move(af, d));
            af->phase           = QCOM_CAM_AF_PDAF_JUMP_2;
            af->prev_pd_corr_q8 = pd->pd_corr_q8;
            af->prev_moved_dac  = (int32_t)af->cur_dac - (int32_t)prev;
        }
        if (out_next_dac) *out_next_dac = af->cur_dac;
        return 1;
    }

    if (af->phase == QCOM_CAM_AF_CDAF_FINE_VERIFY) {
        if (af->verify_wait) {
            if (!scan_exposure_ready(af)) return 0;
            af->verify_wait = 0U;
        }
        if (!af->ae_settled) af->verify_unsettled = 1U;
        cdaf_score = af_window_score(af, cdaf_score);
        if (af->verify_idx < 3U) {
            af->verify_scores[af->verify_idx] = cdaf_score;
            if (af->verify_idx < 2U) {
                af->verify_idx++;
                af->cur_dac = af->verify_dacs[af->verify_idx];
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
            const uint64_t sc = af->verify_scores[0], sm = af->verify_scores[1], sp = af->verify_scores[2];
            if (sc < sm || sc < sp) {
                /* The peak lies outside of the bracket: climb from its higher end in coarse steps. The slots then
                 * hold the previous, the highest and the new position. */
                const uint32_t up = (sp > sm) ? 2U : 1U;
                const uint16_t top   = af->verify_dacs[up];
                const uint64_t top_s = af->verify_scores[up];
                const int32_t  w     = af_steps_to_dac(af, t->climb);
                af->verify_step      = (int16_t)((up == 2U) ? w : -w);
                af->verify_dacs[1]   = top;
                af->verify_scores[1] = top_s;
                af->verify_dacs[2]   = af_climb_to(af, top);
                af->verify_idx       = 3U;
                if (af->verify_dacs[2] == top) af_lock(af, top, top_s);
                else af->cur_dac = af->verify_dacs[2];
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
            const uint16_t x[3] = { af->verify_dacs[1], af->verify_dacs[0], af->verify_dacs[2] };
            const uint64_t f[3] = { sm, sc, sp };
            af_lock(af, af_clamp_dac(af, af_parabola_peak(x, f)), sc);
        } else if (cdaf_score > af->verify_scores[1]) {
            af->verify_dacs[0]   = af->verify_dacs[1];
            af->verify_scores[0] = af->verify_scores[1];
            af->verify_dacs[1]   = af->verify_dacs[2];
            af->verify_scores[1] = cdaf_score;
            if (af->verify_edge) {
                af_lock(af, af->verify_dacs[1], cdaf_score);
                af->pd_conflict = 1U;
            } else {
                af->verify_dacs[2] = af_climb_to(af, af->verify_dacs[1]);
                if (af->verify_dacs[2] == af->verify_dacs[1]) af_lock(af, af->verify_dacs[1], cdaf_score);
                else af->cur_dac = af->verify_dacs[2];
            }
        } else {
            af->verify_scores[2] = cdaf_score;
            af_lock(af, af_clamp_dac(af, af_parabola_peak(af->verify_dacs, af->verify_scores)), af->verify_scores[1]);
        }
        if (out_next_dac) *out_next_dac = af->cur_dac;
        return 1;
    }

    /* QCOM_CAM_AF_LOCKED: af_pdaf_monitor (0x61970) while the phase is confident, the scene luma otherwise
     * (af_default_mixer_process_monitor, 0x49fd0) */
    if (af->pd_ref_wait > 0U && pd && pd->valid) {
        af->pd_ref_wait--;
        if (pd_ok) {
            af->pd_hist[af->pd_hist_cnt++] = pd->delta_dac;
            af->pd_ref_dac = 0;
            for (uint32_t i = 0U; i < af->pd_hist_cnt; i++) af->pd_ref_dac += af->pd_hist[i];
            af->pd_ref_dac /= (int32_t)af->pd_hist_cnt;
        }
        if (af->pd_ref_wait == 0U) {
            /* Search once more when the scores of the check do not belong together: the position of zero phase moved
             * since its start, or the exposure was changing. */
            const int32_t zero = (int32_t)af->cur_dac + af->pd_ref_dac;
            const int moved = iabs32(zero - af->verify_zero_dac) > af_steps_to_dac(af, AF_ZERO_TOLERANCE);
            af->ref_retry = (!af->ref_retry && af->pd_hist_cnt > 0U && af->verify_zero_dac >= 0 &&
                             (moved || af->verify_unsettled)) ? 1U : 0U;
            af->pd_ref_ok = (af->pd_hist_cnt == AF_STABLE_CNT && !af->ref_retry && !af->pd_conflict &&
                             af->verify_zero_dac >= 0) ? 1U : 0U;
            af->pd_hist_cnt = 0U;
        }
        return 0;
    }
    if (af->ref_retry && af->ae_settled) {
        qcom_cam_af_trigger_hybrid(af, 1);
        return 0;
    }
    if (pd_ok) {
        const int32_t steps = af_steps_to_dac(af, (int32_t)(AF_REFOCUS_MIN * af_dof_pct(af) / 100U));
        const int32_t done  = af_threshold_dac(af, t->focus_base);
        const int32_t limit = (steps > done) ? steps : done;
        af->low_conf_frames = 0U;
        af->pd_hist[2] = af->pd_hist[1];
        af->pd_hist[1] = af->pd_hist[0];
        af->pd_hist[0] = pd->delta_dac;
        if (af->pd_hist_cnt < AF_STABLE_CNT) af->pd_hist_cnt++;
        const int32_t a = af->pd_hist[0], b = (af->pd_hist_cnt > 1U) ? af->pd_hist[1] : a;
        const int32_t c = (af->pd_hist_cnt > 2U) ? af->pd_hist[2] : b;
        if (pd->conf_q10 < AF_TRACK_CONF) {
            af->pd_run = 0U;
        } else {
            for (uint32_t i = AF_TRACK_CNT - 1U; i > 0U; i--) af->pd_track[i] = af->pd_track[i - 1U];
            af->pd_track[0] = (int16_t)a;
            if (af->pd_run < AF_TRACK_CNT) af->pd_run++;
        }
        if (af->check) {
            af->check = 0U;
            if (iabs32(a - af->pd_ref_dac) > limit && af_refocus_allowed(af)) af_refocus(af);
            return 0;
        }
        if (iabs32((a + b) / 2 - af->pd_ref_dac) <= limit) {
            af->pd_retrigger_frames = 0U;
            return 0;
        }
        if (af->pd_retrigger_frames < AF_REFOCUS_CNT) af->pd_retrigger_frames++;
        /* A moving camera is left alone until three measurements agree. */
        const int32_t lo = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
        const int32_t hi = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
        const int32_t range = af_steps_to_dac(af, (int32_t)(AF_STABLE_RANGE * af_noise_pct(af) / 100U));
        if (af->pd_retrigger_frames >= AF_REFOCUS_CNT && af->pd_hist_cnt >= AF_STABLE_CNT && hi - lo < range &&
            af_refocus_allowed(af)) {
            af_refocus(af);
        }
        return 0;
    }

    af->pd_retrigger_frames = 0U;
    af->pd_hist_cnt         = 0U;
    if (af->check && ++af->low_conf_frames >= t->conf_wait) {
        af->check           = 0U;
        af->low_conf_frames = 0U;
    }
    if (!af_scene_changed(af)) return 0;
    if (af->roi.source == QCOM_CAM_AF_ROI_TOUCH) {
        /* The tapped object is gone. */
        if (af->face_hold_frames > 0U) af->roi = af->face_roi;
        else qcom_cam_af_default_roi(&af->roi);
    }
    qcom_cam_af_trigger_hybrid(af, (pd && pd->valid) ? 1 : 0);
    if (af->phase != QCOM_CAM_AF_COARSE_SWEEP) return 0;
    if (out_next_dac) *out_next_dac = af->cur_dac;
    return 1;
}

int qcom_cam_af_step_from_hw_caf(QcomCamAfState *af, uint64_t hw_caf_score,
                                 const QcomCamPdafResult *opt_pd, uint32_t avg_luma10,
                                 uint16_t *out_next_dac)
{
    if (!af) return 0;
    /* The contrast bracket and climb need no phase data. */
    if (opt_pd || af->phase == QCOM_CAM_AF_CDAF_FINE_VERIFY) {
        return qcom_cam_af_step_hybrid(af, opt_pd, hw_caf_score, avg_luma10, out_next_dac);
    }
    return qcom_cam_af_step(af, hw_caf_score, out_next_dac);
}
