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
 *                       DAC endpoints at BE16 0x2D & 0x31
 *   - Block 2 (AWB)   : [0x47]==1, csum([0x48..0x50]) == [0x51]
 *                       R/G @ BE16 0x4B, B/G @ BE16 0x4D, Gb/Gr @ BE16 0x4F (Q10 = *1024)
 *   - Checksum rule   : (sum % 255) + 1
 * ========================================================================= */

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
 * Xiaomi 13 PDAF2D (17x13 GainMaps + 8x6 DCC + Q29 OffsetMaps),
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
            pdaf_feed_i32_arr(p->map->off_cal1_h_q29, off - 0x0943U, b, p->cur_bytes);
        } else if (off >= 0x0A03U && off < 0x0AC3U) {
            pdaf_feed_i32_arr(p->map->off_cal2_h_q29, off - 0x0A03U, b, p->cur_bytes);
        } else if (off >= 0x0AC3U && off < 0x0B83U) {
            pdaf_feed_i32_arr(p->map->off_cal2_v_q29, off - 0x0AC3U, b, p->cur_bytes);
        } else if (off >= 0x0B83U && off < 0x0C43U) {
            pdaf_feed_i32_arr(p->map->off_cal0_h_q29, off - 0x0B83U, b, p->cur_bytes);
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
                m->off_cal0_h_q29[i] = (int32_t)bswap32((uint32_t)m->off_cal0_h_q29[i]);
                m->off_cal1_h_q29[i] = (int32_t)bswap32((uint32_t)m->off_cal1_h_q29[i]);
                m->off_cal2_h_q29[i] = (int32_t)bswap32((uint32_t)m->off_cal2_h_q29[i]);
                m->off_cal2_v_q29[i] = (int32_t)bswap32((uint32_t)m->off_cal2_v_q29[i]);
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

    m->version      = ver;
    m->gm_w         = gm_w;
    m->gm_h         = gm_h;
    m->dcc_w        = dcc_w;
    m->dcc_h        = dcc_h;
    m->le_fallback  = le_fallback;
    m->has_vert     = p->is_imx800 ? 1U : 0U;
    m->has_offsets  = p->is_imx800 ? 1U : 0U;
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

static uint32_t ae_ev40_to_lux(uint32_t ev40)
{
    /* ev40 = 60 -> 10,000 lux (outdoor sun), +40 = -1 EV */
    const int32_t diff = (int32_t)ev40 - 60;
    const int32_t ev_q8 = -(diff * 256) / 40;
    const uint32_t mult_q10 = qcom_cam_chromatix_ev_bias_mult_q10(ev_q8);
    const uint32_t lux = (uint32_t)(((10000ULL * (uint64_t)mult_q10) + 512ULL) >> 10);
    return (lux > 0U) ? lux : 1U;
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
    ae->est_lux             = ae_ev40_to_lux(240U);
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

static uint32_t ae_meter_grid16(const QcomCamAeState *ae, const uint8_t grid[256])
{
    uint64_t w_sum = 0ULL;
    uint64_t w_den = 0ULL;
    for (uint32_t r = 0U; r < 16U; r++) {
        const uint32_t cy_q16 = r * 4096U + 2048U;
        for (uint32_t c = 0U; c < 16U; c++) {
            const uint32_t cx_q16 = c * 4096U + 2048U;
            uint32_t wt;
            if (ae->roi_active && ae->metering_mode == QCOM_CAM_AE_METER_ROI) {
                const int in_roi = (cx_q16 >= ae->roi.x_q16 &&
                                    cx_q16 <= ae->roi.x_q16 + ae->roi.w_q16 &&
                                    cy_q16 >= ae->roi.y_q16 &&
                                    cy_q16 <= ae->roi.y_q16 + ae->roi.h_q16);
                wt = in_roi ? 1024U : (uint32_t)(qcom_cam_chromatix_ae_center_weight_q8(r, c) >> 3);
            } else if (ae->metering_mode == QCOM_CAM_AE_METER_SPOT) {
                wt = (r >= 7U && r <= 8U && c >= 7U && c <= 8U) ? 256U : 0U;
            } else if (ae->metering_mode == QCOM_CAM_AE_METER_EQUAL) {
                wt = 256U;
            } else {
                wt = qcom_cam_chromatix_ae_center_weight_q8(r, c);
            }
            w_sum += (uint64_t)grid[r * 16U + c] * (uint64_t)wt;
            w_den += (uint64_t)wt;
        }
    }
    return (w_den > 0ULL) ? (uint32_t)((w_sum + (w_den >> 1)) / w_den) : 0U;
}

int qcom_cam_ae_step_unified(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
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
     * and S5K3K1 45000 are written out in aecxmetering, the other two take the first knee of the table. */
    uint32_t ref_ns = 0U;
    qcom_cam_chromatix_ae_exp_knee(ae->sensor_id, 0U, NULL, &ref_ns);
    const uint32_t tgt_luma = ae->target_luma8 ? ae->target_luma8
                                               : qcom_cam_chromatix_ae_target_luma8(ae->sensor_id, 240U, 0);
    const uint64_t exp_q8  = (((app_ns ? app_ns : 1ULL) * (uint64_t)app_gain) >> 8) * (uint64_t)app_sdg;
    const int32_t  l_luma  = (int32_t)ae_log2_q8((y_raw >= 1U) ? (uint64_t)y_raw : 1ULL);
    const int32_t  l_ratio = (int32_t)ae_log2_q8(exp_q8 ? exp_q8 : 1ULL) - 8 * 256 -
                             (int32_t)ae_log2_q8(ref_ns ? ref_ns : 1U) +
                             (int32_t)ae_log2_q8(tgt_luma ? tgt_luma : 1U) - l_luma;
    int32_t lux_idx = (l_ratio * 6003) / 65536;
    if (lux_idx < 0)    lux_idx = 0;
    if (lux_idx > 1000) lux_idx = 1000;
    ae->lux_idx = (uint32_t)lux_idx;

    const uint64_t exp_us_q8 = ((app_ns / 1000ULL) ? (app_ns / 1000ULL) : 1ULL) * (uint64_t)app_gain;
    int32_t ev40 = ((((int32_t)ae_log2_q8(exp_us_q8) - l_luma) * 40) >> 8) - 430;
    if (ev40 < 0)    ev40 = 0;
    if (ev40 > 1000) ev40 = 1000;
    ae->est_lux = ae_ev40_to_lux((uint32_t)ev40);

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
    const int high_contrast = (p98_eff > p05_eff + 110U) ? 1 : 0;
    const uint32_t base_tgt = qcom_cam_chromatix_ae_target_luma8(ae->sensor_id, ae->lux_idx, high_contrast);
    const uint32_t ev_mult  = qcom_cam_chromatix_ev_bias_mult_q10(ae->ev_bias_q8);
    uint32_t y_tgt = (uint32_t)(((uint64_t)base_tgt * (uint64_t)ev_mult + 512ULL) >> 10);
    if (y_tgt < 6U)   y_tgt = 6U;
    if (y_tgt > 220U) y_tgt = 220U;

    const uint32_t sat_upper = qcom_cam_chromatix_ae_sat_upper8(ae->sensor_id, ae->lux_idx, sat_ratio_q10);
    if (ae->ev_bias_q8 <= 0 && p98_eff > sat_upper && p98_eff > 0U) {
        uint32_t sat_tgt = (y_tgt * sat_upper) / p98_eff;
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
        if (sat_tgt < 6U) sat_tgt = 6U;
        if (sat_tgt < y_tgt) y_tgt = sat_tgt;
        (void)dark_ceil;
    }
    ae->target_luma8  = y_tgt;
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

/* ---- Pure-Integer Bilinear Interpolation Helpers (GainMap 17x13, DCC/Offset 8x6) ---- */

static int32_t pdaf_interp_gain_q10(const uint16_t tbl[FUXI_EEPROM_PDAF_GM_NODES],
                                    uint32_t u_q16, uint32_t v_q16)
{
    if (u_q16 > 65536U) u_q16 = 65536U;
    if (v_q16 > 65536U) v_q16 = 65536U;
    const uint32_t gx_q8 = (u_q16 * (FUXI_EEPROM_PDAF_GM_W - 1U)) >> 8;
    const uint32_t gy_q8 = (v_q16 * (FUXI_EEPROM_PDAF_GM_H - 1U)) >> 8;
    uint32_t ix = gx_q8 >> 8;
    uint32_t iy = gy_q8 >> 8;
    uint32_t fx = gx_q8 & 0xFFU;
    uint32_t fy = gy_q8 & 0xFFU;
    if (ix >= FUXI_EEPROM_PDAF_GM_W - 1U) { ix = FUXI_EEPROM_PDAF_GM_W - 2U; fx = 256U; }
    if (iy >= FUXI_EEPROM_PDAF_GM_H - 1U) { iy = FUXI_EEPROM_PDAF_GM_H - 2U; fy = 256U; }

    const uint32_t idx0 = iy * FUXI_EEPROM_PDAF_GM_W + ix;
    const uint32_t idx1 = idx0 + FUXI_EEPROM_PDAF_GM_W;
    const uint64_t top  = (uint64_t)tbl[idx0] * (256U - fx) + (uint64_t)tbl[idx0 + 1U] * fx;
    const uint64_t bot  = (uint64_t)tbl[idx1] * (256U - fx) + (uint64_t)tbl[idx1 + 1U] * fx;
    const uint64_t val  = (top * (256U - fy) + bot * fy + 32768ULL) >> 16;

    const uint32_t cidx   = (FUXI_EEPROM_PDAF_GM_H / 2U) * FUXI_EEPROM_PDAF_GM_W +
                            (FUXI_EEPROM_PDAF_GM_W / 2U);
    const uint64_t center = (tbl[cidx] != 0U) ? (uint64_t)tbl[cidx] : 1024ULL;
    uint64_t g_q10 = ((val << 10) + (center >> 1)) / center;
    if (g_q10 < 512ULL)  g_q10 = 512ULL;
    if (g_q10 > 2048ULL) g_q10 = 2048ULL;
    return (int32_t)g_q10;
}

static int32_t pdaf_interp_i16_8x6(const int16_t tbl[FUXI_EEPROM_PDAF_DCC_NODES],
                                   uint32_t u_q16, uint32_t v_q16)
{
    if (u_q16 > 65536U) u_q16 = 65536U;
    if (v_q16 > 65536U) v_q16 = 65536U;
    const uint32_t kx_q8 = (u_q16 * (FUXI_EEPROM_PDAF_DCC_W - 1U)) >> 8;
    const uint32_t ky_q8 = (v_q16 * (FUXI_EEPROM_PDAF_DCC_H - 1U)) >> 8;
    uint32_t ix = kx_q8 >> 8;
    uint32_t iy = ky_q8 >> 8;
    int64_t  fx = (int64_t)(kx_q8 & 0xFFU);
    int64_t  fy = (int64_t)(ky_q8 & 0xFFU);
    if (ix >= FUXI_EEPROM_PDAF_DCC_W - 1U) { ix = FUXI_EEPROM_PDAF_DCC_W - 2U; fx = 256; }
    if (iy >= FUXI_EEPROM_PDAF_DCC_H - 1U) { iy = FUXI_EEPROM_PDAF_DCC_H - 2U; fy = 256; }

    const uint32_t idx0 = iy * FUXI_EEPROM_PDAF_DCC_W + ix;
    const uint32_t idx1 = idx0 + FUXI_EEPROM_PDAF_DCC_W;
    const int64_t top   = (int64_t)tbl[idx0] * (256 - fx) + (int64_t)tbl[idx0 + 1U] * fx;
    const int64_t bot   = (int64_t)tbl[idx1] * (256 - fx) + (int64_t)tbl[idx1 + 1U] * fx;
    const int64_t num   = top * (256 - fy) + bot * fy;
    return (int32_t)((num >= 0) ? ((num + 32768LL) >> 16) : -((-num + 32768LL) >> 16));
}

static int32_t pdaf_interp_i32_8x6_q29_to_q8(const int32_t tbl[FUXI_EEPROM_PDAF_DCC_NODES],
                                             uint32_t u_q16, uint32_t v_q16)
{
    if (u_q16 > 65536U) u_q16 = 65536U;
    if (v_q16 > 65536U) v_q16 = 65536U;
    const uint32_t kx_q8 = (u_q16 * (FUXI_EEPROM_PDAF_DCC_W - 1U)) >> 8;
    const uint32_t ky_q8 = (v_q16 * (FUXI_EEPROM_PDAF_DCC_H - 1U)) >> 8;
    uint32_t ix = kx_q8 >> 8;
    uint32_t iy = ky_q8 >> 8;
    int64_t  fx = (int64_t)(kx_q8 & 0xFFU);
    int64_t  fy = (int64_t)(ky_q8 & 0xFFU);
    if (ix >= FUXI_EEPROM_PDAF_DCC_W - 1U) { ix = FUXI_EEPROM_PDAF_DCC_W - 2U; fx = 256; }
    if (iy >= FUXI_EEPROM_PDAF_DCC_H - 1U) { iy = FUXI_EEPROM_PDAF_DCC_H - 2U; fy = 256; }

    const uint32_t idx0 = iy * FUXI_EEPROM_PDAF_DCC_W + ix;
    const uint32_t idx1 = idx0 + FUXI_EEPROM_PDAF_DCC_W;
    const int64_t top   = ((int64_t)tbl[idx0] * (256 - fx) + (int64_t)tbl[idx0 + 1U] * fx) >> 8;
    const int64_t bot   = ((int64_t)tbl[idx1] * (256 - fx) + (int64_t)tbl[idx1 + 1U] * fx) >> 8;
    const int64_t q29   = (top * (256 - fy) + bot * fy) >> 8;
    /* Convert Q29 to Q8 (divide by 2^21 with symmetric rounding) */
    const int64_t half  = 1LL << 20;
    return (int32_t)((q29 >= 0) ? ((q29 + half) >> 21) : -((-q29 + half) >> 21));
}

static inline void pdaf_unpack_pair(const uint8_t *pd_buf, const QcomCamPdModeInfo *pm,
                                    uint32_t px, uint32_t py, uint16_t *out_l, uint16_t *out_r)
{
    const uint32_t stride = pm->pd_stride;
    if (pm->pd_layout == QCOM_CAM_PD_LAYOUT_IMX800_2X1) {
        const uint8_t *row = pd_buf + (size_t)py * (size_t)stride;
        *out_l = qcom_cam_raw10_px10(row, px * 2U + 0U);
        *out_r = qcom_cam_raw10_px10(row, px * 2U + 1U);
    } else if (pm->pd_layout == QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2) {
        const uint8_t *r0 = pd_buf + (size_t)(py * 2U + 0U) * (size_t)stride;
        const uint8_t *r1 = pd_buf + (size_t)(py * 2U + 1U) * (size_t)stride;
        const uint32_t tl = qcom_cam_raw10_px10(r0, px * 2U + 0U);
        const uint32_t tr = qcom_cam_raw10_px10(r0, px * 2U + 1U);
        const uint32_t bl = qcom_cam_raw10_px10(r1, px * 2U + 0U);
        const uint32_t br = qcom_cam_raw10_px10(r1, px * 2U + 1U);
        *out_l = (uint16_t)((tl + bl) >> 1);
        *out_r = (uint16_t)((tr + br) >> 1);
    } else {
        /* QCOM_CAM_PD_LAYOUT_S5K3K1_1X8: 8 consecutive rows per 8x32 native block:
         * k=0:R0, k=1:L0, k=2:L1, k=3:R1 (top half py=2*by+0)
         * k=4:L2, k=5:R2, k=6:R3, k=7:L3 (bottom half py=2*by+1) */
        const uint32_t by = py >> 1;
        const uint32_t base_row = by * 8U;
        if ((py & 1U) == 0U) {
            const uint32_t r0 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 0U) * (size_t)stride, px);
            const uint32_t l0 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 1U) * (size_t)stride, px);
            const uint32_t l1 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 2U) * (size_t)stride, px);
            const uint32_t r1 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 3U) * (size_t)stride, px);
            *out_l = (uint16_t)((l0 + l1) >> 1);
            *out_r = (uint16_t)((r0 + r1) >> 1);
        } else {
            const uint32_t l2 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 4U) * (size_t)stride, px);
            const uint32_t r2 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 5U) * (size_t)stride, px);
            const uint32_t r3 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 6U) * (size_t)stride, px);
            const uint32_t l3 = qcom_cam_raw10_px10(pd_buf + (size_t)(base_row + 7U) * (size_t)stride, px);
            *out_l = (uint16_t)((l2 + l3) >> 1);
            *out_r = (uint16_t)((r2 + r3) >> 1);
        }
    }
}

typedef struct PdafSubwinOut {
    int32_t  pd_raw_q8;
    int32_t  pd_corr_q8;
    int32_t  dcc_q;
    int32_t  delta_dac;
    uint32_t conf_q10;
    uint64_t energy;
    uint32_t u_q16;
    uint32_t v_q16;
    uint32_t center_weight;
    uint8_t  edge_saturated;
} PdafSubwinOut;

static void pdaf_eval_subwindow(QcomCamSensorId id, const uint8_t *pd_buf, const QcomCamPdModeInfo *pm,
                                const QcomCamPdafMap *map, uint32_t grid_w, uint32_t grid_h,
                                uint32_t wx0, uint32_t wx1, uint32_t wy0, uint32_t wy1,
                                int32_t d_max, int8_t dcc_sign, uint32_t center_weight,
                                PdafSubwinOut *out)
{
    for (size_t i = 0U; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0U;
    out->center_weight = center_weight;

    /* Clamp sub-window width to fit deterministic stack row buffer (<= 512 samples) */
    const uint32_t max_win_w = 512U - (uint32_t)(2 * d_max + 2);
    if (wx1 - wx0 > max_win_w) {
        const uint32_t mid = (wx0 + wx1) >> 1;
        wx0 = mid - (max_win_w >> 1);
        wx1 = wx0 + max_win_w;
    }
    const uint32_t win_w = wx1 - wx0;
    if (win_w < 8U || wy1 <= wy0) return;

    const uint32_t cx_q16 = (uint32_t)((((uint64_t)(wx0 + wx1) << 15)) / (uint64_t)grid_w);
    const uint32_t cy_q16 = (uint32_t)((((uint64_t)(wy0 + wy1) << 15)) / (uint64_t)grid_h);
    const uint32_t u_q16  = (pm->full_width > 0U && pm->active_width > 0U)
        ? (uint32_t)((((uint64_t)pm->crop_x << 16) + (uint64_t)cx_q16 * (uint64_t)pm->active_width) /
                     (uint64_t)pm->full_width)
        : cx_q16;
    const uint32_t v_q16  = (pm->full_height > 0U && pm->active_height > 0U)
        ? (uint32_t)((((uint64_t)pm->crop_y << 16) + (uint64_t)cy_q16 * (uint64_t)pm->active_height) /
                     (uint64_t)pm->full_height)
        : cy_q16;
    out->u_q16 = u_q16;
    out->v_q16 = v_q16;

    const int32_t gL_q10 = pdaf_interp_gain_q10(map->left_gm,  u_q16, v_q16);
    const int32_t gR_q10 = pdaf_interp_gain_q10(map->right_gm, u_q16, v_q16);

    int16_t raw_l[512];
    int16_t raw_r[512];
    int16_t flt_l[512];
    int16_t flt_r[512];
    uint64_t sad[33]; /* Supports d_max <= 16 -> 2*16+1 = 33 lags */
    const uint32_t n_lags = (uint32_t)(2 * d_max + 1);
    for (uint32_t i = 0U; i < n_lags; i++) sad[i] = 0ULL;

    const uint32_t row_step = (id == QCOM_CAM_REAR_MAIN && (wy1 - wy0) >= 32U) ? 2U : 1U;
    const uint32_t span_raw = win_w + (uint32_t)(2 * d_max + 2);
    const uint32_t span_flt = win_w + (uint32_t)(2 * d_max);
    const uint32_t base_x   = wx0 - (uint32_t)d_max - 1U;

    uint64_t energy    = 0ULL;
    uint32_t rows_used = 0U;

    for (uint32_t y = wy0; y < wy1; y += row_step) {
        for (uint32_t k = 0U; k < span_raw; k++) {
            uint16_t lp = 0U, rp = 0U;
            pdaf_unpack_pair(pd_buf, pm, base_x + k, y, &lp, &rp);
            int32_t lc = (int32_t)lp - 64;
            int32_t rc = (int32_t)rp - 64;
            if (lc < 0) lc = 0;
            if (rc < 0) rc = 0;
            raw_l[k] = (int16_t)((lc * gL_q10) >> 10);
            raw_r[k] = (int16_t)((rc * gR_q10) >> 10);
        }

        /* [1, 2, 1]/4 horizontal anti-alias pre-filter */
        for (uint32_t i = 0U; i < span_flt; i++) {
            const int32_t lf = ((int32_t)raw_l[i] + 2 * (int32_t)raw_l[i + 1U] + (int32_t)raw_l[i + 2U] + 2) >> 2;
            const int32_t rf = ((int32_t)raw_r[i] + 2 * (int32_t)raw_r[i + 1U] + (int32_t)raw_r[i + 2U] + 2) >> 2;
            flt_l[i] = (int16_t)lf;
            flt_r[i] = (int16_t)rf;
        }

        /* Per-row DC mean subtraction: exact window mean for L and prefix-sum per-lag mean for R */
        int64_t sum_l = 0;
        int32_t pref_r[513];
        const uint32_t dm_u = (uint32_t)d_max;
        for (uint32_t x = 0U; x < win_w; x++) {
            sum_l += (int64_t)flt_l[dm_u + x];
        }
        const int32_t mean_l = (int32_t)(sum_l / (int64_t)win_w);
        for (uint32_t x = 0U; x < win_w; x++) {
            flt_l[dm_u + x] = (int16_t)((int32_t)flt_l[dm_u + x] - mean_l);
        }
        pref_r[0] = 0;
        for (uint32_t i = 0U; i < span_flt; i++) {
            pref_r[i + 1U] = pref_r[i] + (int32_t)flt_r[i];
        }

        /* Horizontal contrast energy */
        for (uint32_t x = 1U; x < win_w; x++) {
            energy += (uint64_t)iabs32((int32_t)flt_l[dm_u + x] - (int32_t)flt_l[dm_u + x - 1U]);
        }

        /* Integer SAD correlation curve C(d) for d in [-d_max .. +d_max] */
        for (int32_t d = -d_max; d <= d_max; d++) {
            const uint32_t r_off = (uint32_t)(d_max + d);
            const int32_t mean_r = (pref_r[r_off + win_w] - pref_r[r_off]) / (int32_t)win_w;
            uint64_t row_sad = 0ULL;
            for (uint32_t x = 0U; x < win_w; x++) {
                const int32_t rc = (int32_t)flt_r[r_off + x] - mean_r;
                row_sad += (uint64_t)iabs32((int32_t)flt_l[dm_u + x] - rc);
            }
            sad[r_off] += row_sad;
        }
        rows_used++;
    }

    if (rows_used == 0U) return;
    out->energy = energy;

    /* Find minimum SAD lag & compute curve average */
    uint32_t best_idx = 0U;
    uint64_t c0       = sad[0];
    uint64_t sad_sum  = sad[0];
    for (uint32_t i = 1U; i < n_lags; i++) {
        sad_sum += sad[i];
        if (sad[i] < c0) {
            c0 = sad[i];
            best_idx = i;
        }
    }
    const uint64_t c_avg = sad_sum / (uint64_t)n_lags;
    const int32_t  d_min = (int32_t)best_idx - d_max;

    int32_t frac_q8 = 0;
    int64_t denom   = 0;
    if (best_idx == 0U || best_idx == n_lags - 1U) {
        out->edge_saturated = 1U;
        const uint64_t nb = (best_idx == 0U) ? sad[1] : sad[n_lags - 2U];
        denom = (nb > c0) ? (int64_t)(2ULL * (nb - c0)) : 0;
    } else {
        const uint64_t cm = sad[best_idx - 1U];
        const uint64_t cp = sad[best_idx + 1U];
        denom = (int64_t)cm + (int64_t)cp - 2LL * (int64_t)c0;
        if (denom > 0) {
            const int64_t num = ((int64_t)cm - (int64_t)cp) * 128LL;
            frac_q8 = (int32_t)(num / denom);
            if (frac_q8 >  128) frac_q8 =  128;
            if (frac_q8 < -128) frac_q8 = -128;
        }
    }
    const int32_t pd_raw_q8 = d_min * 256 + frac_q8;

    /* Confidence gate: texture energy + dip depth + parabolic curvature */
    const uint64_t min_energy = (uint64_t)win_w * (uint64_t)rows_used * 2ULL;
    uint32_t conf_q10 = 0U;
    if (energy >= min_energy && c_avg > 0ULL) {
        const int64_t dip_q10   = (c_avg > c0) ? (int64_t)(((c_avg - c0) << 10) / (c_avg + 1ULL)) : 0;
        const int64_t sharp_q10 = (denom > 0)  ? (((denom << 10)) / (int64_t)(c_avg + 1ULL)) : 0;
        int64_t c = (dip_q10 * 3LL + sharp_q10 * 5LL) >> 3;
        if (c < 0)    c = 0;
        if (c > 1024) c = 1024;
        conf_q10 = (uint32_t)c;
    }

    /* Zero-point phase offset correction (OffsetMap Q29 + mode PDOffsetCorrection) */
    int32_t off_map_q8 = 0;
    if (map->has_offsets) {
        const int32_t *off_tbl = map->off_cal1_h_q29;
        if (pm->cal_type == 0U)      off_tbl = map->off_cal0_h_q29;
        else if (pm->cal_type == 2U) off_tbl = map->off_cal2_h_q29;
        off_map_q8 = pdaf_interp_i32_8x6_q29_to_q8(off_tbl, u_q16, v_q16);
    }
    const int32_t pd_corr_q8 = pd_raw_q8 - off_map_q8 - (int32_t)pm->pd_offset_q8;

    /* 8x6 bilinear DCC -> rounded VCM DAC delta */
    const int32_t dcc_q   = pdaf_interp_i16_8x6(map->dcc_h_q, u_q16, v_q16);
    const int32_t sign    = (dcc_sign < 0) ? -1 : 1;
    const int64_t prod    = (int64_t)pd_corr_q8 * (int64_t)dcc_q * (int64_t)sign;
    const uint32_t shift  = 8U + (uint32_t)(map->dcc_q_format ? map->dcc_q_format : 4U);
    const int64_t half    = 1LL << (shift - 1U);
    const int32_t d_dac   = (int32_t)((prod >= 0) ? ((prod + half) >> shift)
                                                  : -((-prod + half) >> shift));

    out->pd_raw_q8  = pd_raw_q8;
    out->pd_corr_q8 = pd_corr_q8;
    out->dcc_q      = dcc_q;
    out->delta_dac  = d_dac;
    out->conf_q10   = conf_q10;
}

int qcom_cam_pdaf_compute_defocus(QcomCamSensorId id, const uint8_t *pd_buf, uint32_t pd_bytes,
                                  const QcomCamPdModeInfo *pd_mode, const QcomCamPdafCal *cal,
                                  const QcomCamAfRoi *roi, int8_t dcc_sign,
                                  QcomCamPdafResult *out_res)
{
    if (!out_res) return -1;
    for (size_t i = 0U; i < sizeof(*out_res); i++) ((uint8_t *)out_res)[i] = 0U;
    if (!pd_buf || !pd_mode || !cal || !pd_mode->pd_enabled) return -1;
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
        used_ext = 0U;
    } else {
        return -2;
    }

    uint32_t grid_w = 0U, grid_h = 0U;
    if (pd_mode->pd_layout == QCOM_CAM_PD_LAYOUT_IMX800_2X1) {
        grid_w = (uint32_t)pd_mode->pd_width / 2U;
        grid_h = (uint32_t)pd_mode->pd_height;
    } else if (pd_mode->pd_layout == QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2) {
        grid_w = (uint32_t)pd_mode->pd_width / 2U;
        grid_h = (uint32_t)pd_mode->pd_height / 2U;
    } else {
        grid_w = (uint32_t)pd_mode->pd_width;
        grid_h = ((uint32_t)pd_mode->pd_height / 8U) * 2U;
    }

    int32_t d_max = (id == QCOM_CAM_REAR_TELE) ? 10 : 16;
    if ((int32_t)grid_w < 2 * d_max + 10) {
        d_max = ((int32_t)grid_w - 10) / 2;
    }
    if (d_max < 2 || grid_h < 4U) return -3;

    QcomCamAfRoi r;
    af_sanitize_roi(roi, &r);

    const uint32_t margin_x = (uint32_t)d_max + 1U;
    const uint32_t avail_w  = grid_w - 2U * margin_x;
    uint32_t min_w = (id == QCOM_CAM_REAR_TELE) ? 24U : 48U;
    uint32_t min_h = (id == QCOM_CAM_REAR_TELE) ? 12U : 24U;
    if (min_w > avail_w) min_w = avail_w;
    if (min_h > grid_h)  min_h = grid_h;

    uint32_t px0 = (uint32_t)(((uint64_t)r.x_q16 * (uint64_t)grid_w) >> 16);
    uint32_t px1 = (uint32_t)(((uint64_t)(r.x_q16 + r.w_q16) * (uint64_t)grid_w) >> 16);
    uint32_t py0 = (uint32_t)(((uint64_t)r.y_q16 * (uint64_t)grid_h) >> 16);
    uint32_t py1 = (uint32_t)(((uint64_t)(r.y_q16 + r.h_q16) * (uint64_t)grid_h) >> 16);

    if (px1 < px0 + min_w) {
        const uint32_t mid = (px0 + px1) >> 1;
        px0 = (mid > min_w / 2U) ? (mid - min_w / 2U) : margin_x;
        px1 = px0 + min_w;
    }
    if (py1 < py0 + min_h) {
        const uint32_t mid = (py0 + py1) >> 1;
        py0 = (mid > min_h / 2U) ? (mid - min_h / 2U) : 0U;
        py1 = py0 + min_h;
    }
    if (px0 < margin_x)          px0 = margin_x;
    if (px1 > grid_w - margin_x) px1 = grid_w - margin_x;
    if (px1 < px0 + min_w) {
        if (px0 + min_w <= grid_w - margin_x) px1 = px0 + min_w;
        else px0 = grid_w - margin_x - min_w;
    }
    if (py1 > grid_h) py1 = grid_h;
    if (py1 < py0 + min_h) {
        if (py0 + min_h <= grid_h) py1 = py0 + min_h;
        else py0 = grid_h - min_h;
    }

    const uint32_t roi_w = px1 - px0;
    const uint32_t roi_h = py1 - py0;

    /* Choose overlapping sub-window grid: 5x5 wide auto, 3x3 normal, 1x1 tiny ROI */
    uint32_t nx = 1U, ny = 1U;
    if (r.source == QCOM_CAM_AF_ROI_CENTER && r.w_q16 >= 49152U && r.h_q16 >= 49152U &&
        roi_w >= 120U && roi_h >= 60U) {
        nx = 5U; ny = 5U;
    } else if (roi_w >= 48U && roi_h >= 24U) {
        nx = 3U; ny = 3U;
    }

    PdafSubwinOut wins[25];
    uint32_t n_wins = 0U;
    const uint32_t sub_w = (nx == 1U) ? roi_w : ((roi_w * 2U) / (nx + 1U));
    const uint32_t sub_h = (ny == 1U) ? roi_h : ((roi_h * 2U) / (ny + 1U));

    for (uint32_t gy = 0U; gy < ny; gy++) {
        const uint32_t wy0 = (ny == 1U) ? py0 : (py0 + ((roi_h - sub_h) * gy) / (ny - 1U));
        const uint32_t wy1 = wy0 + sub_h;
        for (uint32_t gx = 0U; gx < nx; gx++) {
            const uint32_t wx0 = (nx == 1U) ? px0 : (px0 + ((roi_w - sub_w) * gx) / (nx - 1U));
            const uint32_t wx1 = wx0 + sub_w;
            /* Higher weight toward ROI center */
            const uint32_t dx = u32_abs_diff(gx * 2U, nx - 1U);
            const uint32_t dy = u32_abs_diff(gy * 2U, ny - 1U);
            const uint32_t cw = 16U - (dx + dy);
            pdaf_eval_subwindow(id, pd_buf, pd_mode, map, grid_w, grid_h,
                                wx0, wx1, wy0, wy1, d_max, dcc_sign, cw, &wins[n_wins]);
            n_wins++;
        }
    }

    /* Fuse sub-windows per spec §4.1:
     *   - CENTER: nearest high-confidence subject weighted toward center
     *   - TOUCH / FACE: confidence-weighted median of valid sub-windows */
    uint32_t valid_idx[25];
    uint32_t valid_cnt = 0U;
    uint32_t best_any  = 0U;
    for (uint32_t i = 0U; i < n_wins; i++) {
        if (wins[i].conf_q10 > wins[best_any].conf_q10 ||
            (wins[i].conf_q10 == wins[best_any].conf_q10 &&
             wins[i].center_weight > wins[best_any].center_weight)) {
            best_any = i;
        }
        if (wins[i].conf_q10 >= FUXI_PDAF_CONF_MED) {
            valid_idx[valid_cnt++] = i;
        }
    }

    uint32_t chosen = best_any;
    if (valid_cnt > 0U) {
        if (r.source == QCOM_CAM_AF_ROI_CENTER) {
            /* Prefer high-confidence (>= 220) if any exist; score by center_weight * conf + near bias */
            int have_high = 0;
            for (uint32_t k = 0U; k < valid_cnt; k++) {
                if (wins[valid_idx[k]].conf_q10 >= FUXI_PDAF_CONF_HIGH) {
                    have_high = 1;
                    break;
                }
            }
            int64_t best_metric = -0x7FFFFFFFFFFFFFFFLL;
            for (uint32_t k = 0U; k < valid_cnt; k++) {
                const uint32_t idx = valid_idx[k];
                if (have_high && wins[idx].conf_q10 < FUXI_PDAF_CONF_HIGH) continue;
                const int64_t near_bonus = (wins[idx].delta_dac > 0)
                                               ? ((int64_t)wins[idx].delta_dac * 8LL) : 0LL;
                const int64_t metric = (int64_t)wins[idx].conf_q10 * (int64_t)wins[idx].center_weight +
                                       near_bonus;
                if (metric > best_metric) {
                    best_metric = metric;
                    chosen = idx;
                }
            }
        } else {
            /* TOUCH / FACE: insertion-sort valid sub-windows by pd_corr_q8, take conf-weighted median */
            for (uint32_t i = 1U; i < valid_cnt; i++) {
                const uint32_t key = valid_idx[i];
                uint32_t j = i;
                while (j > 0U && wins[valid_idx[j - 1U]].pd_corr_q8 > wins[key].pd_corr_q8) {
                    valid_idx[j] = valid_idx[j - 1U];
                    j--;
                }
                valid_idx[j] = key;
            }
            uint64_t total_w = 0ULL;
            for (uint32_t k = 0U; k < valid_cnt; k++) {
                total_w += (uint64_t)wins[valid_idx[k]].conf_q10;
            }
            const uint64_t half_w = total_w >> 1;
            uint64_t acc_w = 0ULL;
            chosen = valid_idx[valid_cnt / 2U];
            for (uint32_t k = 0U; k < valid_cnt; k++) {
                acc_w += (uint64_t)wins[valid_idx[k]].conf_q10;
                if (acc_w >= half_w) {
                    chosen = valid_idx[k];
                    break;
                }
            }
        }
    }

    const PdafSubwinOut *w = &wins[chosen];
    out_res->valid          = 1U;
    out_res->edge_saturated = w->edge_saturated;
    out_res->subwin_used    = (uint8_t)((valid_cnt > 0U) ? valid_cnt : 1U);
    out_res->used_ext_otp   = used_ext;
    out_res->pd_raw_q8      = w->pd_raw_q8;
    out_res->pd_corr_q8     = w->pd_corr_q8;
    out_res->dcc_q          = w->dcc_q;
    out_res->dcc_q_format   = map->dcc_q_format;
    out_res->delta_dac      = w->delta_dac;
    out_res->conf_q10       = w->conf_q10;
    out_res->energy         = w->energy;
    out_res->roi_u_q16      = w->u_q16;
    out_res->roi_v_q16      = w->v_q16;
    return 0;
}

static uint16_t af_clamp_dac(const QcomCamAfState *af, int32_t v)
{
    const int32_t lo = (int32_t)af->min_dac;
    const int32_t hi = (af->max_dac > 0U) ? (int32_t)af->max_dac
                                          : (int32_t)(af->dac_max ? af->dac_max : FUXI_VCM_DAC_MAX);
    if (v < lo) return (uint16_t)lo;
    if (v > hi) return (uint16_t)hi;
    return (uint16_t)v;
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

    if (cal && cal->af_valid && cal->af_macro_dac > cal->af_inf_dac) {
        af->inf_dac   = cal->af_inf_dac;
        af->macro_dac = cal->af_macro_dac;
    } else {
        const uint16_t scale = (af->vcm_data_bits == 12U) ? 4U : 1U;
        af->inf_dac   = (uint16_t)(FUXI_VCM_DEFAULT_INF_DAC * scale);
        af->macro_dac = (uint16_t)(FUXI_VCM_DEFAULT_MACRO_DAC * scale);
    }
    /* Rest position: the infinity calibration point. The module files give a hyperfocal distance of
     * 10 m for both VCM cameras; lens travel f^2/d from infinity to 10 m is 3..5 um. */
    af->cur_dac = af->inf_dac;

    /* Apply official Xiaomi AF margins (spec §4.2): IMX800 (+10% inf / -20% macro), S5K3K1 (+30% / -50%) */
    const uint32_t span     = (af->macro_dac > af->inf_dac) ? (uint32_t)(af->macro_dac - af->inf_dac) : 128U;
    const uint32_t inf_pct  = (id == QCOM_CAM_REAR_TELE) ? 30U : 10U;
    const uint32_t mac_pct  = (id == QCOM_CAM_REAR_TELE) ? 50U : 20U;
    const uint32_t inf_ext  = (span * inf_pct) / 100U;
    const uint32_t mac_ext  = (span * mac_pct) / 100U;
    af->min_dac = (af->inf_dac > inf_ext) ? (uint16_t)(af->inf_dac - inf_ext) : 0U;
    af->max_dac = ((uint32_t)af->macro_dac + mac_ext < (uint32_t)af->dac_max)
                      ? (uint16_t)((uint32_t)af->macro_dac + mac_ext) : af->dac_max;

    qcom_cam_af_default_roi(&af->roi);
    af->best_dac     = af->cur_dac;
    af->auto_enabled = af->has_vcm;
    af->continuous   = af->has_vcm;
    af->phase        = af->has_vcm ? QCOM_CAM_AF_IDLE : QCOM_CAM_AF_MANUAL;
}

void qcom_cam_af_start_now(QcomCamAfState *af, int use_pdaf)
{
    if (!af || !af->has_vcm) return;
    af->now_active = 1U;
    qcom_cam_af_trigger_hybrid(af, use_pdaf);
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
    af->auto_enabled = 1U;
    af->phase        = QCOM_CAM_AF_COARSE_SWEEP;
    af->sweep_start  = af->inf_dac;
    af->sweep_end    = af->macro_dac;
    uint32_t span    = (af->macro_dac > af->inf_dac) ? (uint32_t)(af->macro_dac - af->inf_dac) : 128U;
    uint32_t step    = span / 8U;
    const uint32_t min_step = (af->vcm_data_bits == 12U) ? 64U : 16U;
    if (step < min_step) step = min_step;
    af->sweep_step          = (uint16_t)step;
    af->cur_dac             = af->sweep_start;
    af->best_dac            = af->sweep_start;
    af->best_score          = 0ULL;
    af->stable_frames       = 0U;
    af->low_conf_frames     = 0U;
    af->pd_retrigger_frames = 0U;
}

void qcom_cam_af_trigger_hybrid(QcomCamAfState *af, int use_pdaf)
{
    if (!af || !af->has_vcm) return;
    if (!use_pdaf) {
        qcom_cam_af_trigger(af);
        return;
    }
    af->auto_enabled        = 1U;
    af->phase               = QCOM_CAM_AF_PDAF_JUMP_1;
    af->pd_iters            = 0U;
    af->low_conf_frames     = 0U;
    af->pd_retrigger_frames = 0U;
    af->touch_scene_frames  = 0U;
    af->stable_frames       = 0U;
    af->prev_moved_dac      = 0;
    af->prev_pd_corr_q8     = 0;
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
        af->touch_scene_frames = 0U;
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
    af->touch_scene_frames = 0U;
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
    af->phase        = QCOM_CAM_AF_MANUAL;
    af->cur_dac      = dac;
    af->best_dac     = dac;
    return dac;
}

static void af_enter_fine_verify(QcomCamAfState *af, uint16_t center_dac, int32_t verify_step,
                                 uint64_t cur_cdaf_score, int already_at_center)
{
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

int qcom_cam_af_step(QcomCamAfState *af, uint64_t score, uint16_t *out_next_dac)
{
    if (!af || !af->has_vcm) return 0;
    af->last_score = score;

    if (!af->auto_enabled || af->phase == QCOM_CAM_AF_MANUAL) {
        return 0;
    }

    if (af->phase == QCOM_CAM_AF_IDLE ||
        af->phase == QCOM_CAM_AF_PDAF_JUMP_1 ||
        af->phase == QCOM_CAM_AF_PDAF_JUMP_2 ||
        af->phase == QCOM_CAM_AF_CDAF_FINE_VERIFY) {
        /* Fallback cleanly to CDAF coarse sweep when PD data is unavailable or inactive */
        qcom_cam_af_trigger(af);
        if (out_next_dac) *out_next_dac = af->cur_dac;
        return 1;
    }

    if (af->phase == QCOM_CAM_AF_COARSE_SWEEP) {
        if (score >= af->best_score) {
            af->best_score = score;
            af->best_dac   = af->cur_dac;
        }
        if ((uint32_t)af->cur_dac + (uint32_t)af->sweep_step <= (uint32_t)af->sweep_end) {
            af->cur_dac = (uint16_t)(af->cur_dac + af->sweep_step);
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
        if (af->best_score == 0ULL) {
            /* No sharpness signal anywhere in the range: return to the rest position. PDAF, touch
             * or a new trigger still starts another search from here. */
            af->phase         = QCOM_CAM_AF_LOCKED;
            af->cur_dac       = af->inf_dac;
            af->best_dac      = af->inf_dac;
            af->locked_score  = 0ULL;
            af->stable_frames = 0U;
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
        /* Transition to fine sweep around coarse peak +/- sweep_step */
        const uint16_t half = af->sweep_step;
        af->sweep_start = (af->best_dac > af->inf_dac + half)
                              ? (uint16_t)(af->best_dac - half) : af->inf_dac;
        af->sweep_end   = ((uint32_t)af->best_dac + (uint32_t)half < (uint32_t)af->macro_dac)
                              ? (uint16_t)(af->best_dac + half) : af->macro_dac;
        uint32_t fstep  = (uint32_t)half / 4U;
        const uint32_t min_fstep = (af->vcm_data_bits == 12U) ? 32U : 8U;
        if (fstep < min_fstep) fstep = min_fstep;
        af->sweep_step  = (uint16_t)fstep;
        af->phase       = QCOM_CAM_AF_FINE_SWEEP;
        af->cur_dac     = af->sweep_start;
        af->best_score  = 0ULL;
        af->best_dac    = af->sweep_start;
        if (out_next_dac) *out_next_dac = af->cur_dac;
        return 1;
    }

    if (af->phase == QCOM_CAM_AF_FINE_SWEEP) {
        if (score >= af->best_score) {
            af->best_score = score;
            af->best_dac   = af->cur_dac;
        }
        if ((uint32_t)af->cur_dac + (uint32_t)af->sweep_step <= (uint32_t)af->sweep_end) {
            af->cur_dac = (uint16_t)(af->cur_dac + af->sweep_step);
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
        /* Lock at fine peak */
        af->phase         = QCOM_CAM_AF_LOCKED;
        af->cur_dac       = af->best_dac;
        af->locked_score  = af->best_score;
        af->stable_frames = 0U;
        if (out_next_dac) *out_next_dac = af->cur_dac;
        return 1;
    }

    /* QCOM_CAM_AF_LOCKED: watch for >25% contrast drop (scene motion) and re-sweep */
    if (af->locked_score > 16ULL) {
        if (score * 4ULL < af->locked_score * 3ULL) {
            af->stable_frames++;
            if (af->stable_frames >= 3U) {
                qcom_cam_af_trigger(af);
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
        } else {
            af->stable_frames = 0U;
        }
    }
    return 0;
}

int qcom_cam_af_step_hybrid(QcomCamAfState *af, const QcomCamPdafResult *pd,
                            uint64_t cdaf_score, uint32_t avg_luma10, uint16_t *out_next_dac)
{
    if (!af || !af->has_vcm) return 0;
    af->last_score = cdaf_score;
    if (pd) af->last_pdaf = *pd;

    if (!af->auto_enabled || af->phase == QCOM_CAM_AF_MANUAL) {
        return 0;
    }

    const int32_t scale       = (af->vcm_data_bits == 12U) ? 4 : 1;
    const int32_t fine_tol    = ((af->sensor_id == QCOM_CAM_REAR_TELE) ? 12 : 18) * scale;
    const int32_t retrig_tol  = ((af->sensor_id == QCOM_CAM_REAR_TELE) ? 16 : 24) * scale;
    const int32_t verify_step = ((af->sensor_id == QCOM_CAM_REAR_TELE) ? 4 : 6) * scale;

    if (af->phase == QCOM_CAM_AF_IDLE) {
        qcom_cam_af_trigger_hybrid(af, (pd && pd->valid) ? 1 : 0);
        if (af->phase == QCOM_CAM_AF_COARSE_SWEEP) {
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
    }

    if (af->phase == QCOM_CAM_AF_COARSE_SWEEP || af->phase == QCOM_CAM_AF_FINE_SWEEP) {
        const int moved = qcom_cam_af_step(af, cdaf_score, out_next_dac);
        if (af->phase == QCOM_CAM_AF_LOCKED) {
            af->locked_luma10 = avg_luma10;
        }
        return moved;
    }

    if (af->phase == QCOM_CAM_AF_PDAF_JUMP_1) {
        if (!pd || !pd->valid || pd->conf_q10 < FUXI_PDAF_CONF_MED) {
            af->low_conf_frames++;
            if (!pd || !pd->valid || af->low_conf_frames >= 2U) {
                qcom_cam_af_trigger(af);
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
            return 0;
        }
        af->low_conf_frames = 0U;
        const int32_t d = pd->delta_dac;
        if (iabs32(d) <= fine_tol) {
            const uint16_t tgt = af_clamp_dac(af, (int32_t)af->cur_dac + d);
            af_enter_fine_verify(af, tgt, verify_step, cdaf_score, tgt == af->cur_dac);
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
        int32_t move = (pd->conf_q10 >= FUXI_PDAF_CONF_HIGH)
                           ? ((d * 9) / 10)
                           : ((d * 154) / 256);
        if (move == 0) move = (d > 0) ? 1 : -1;
        const uint16_t prev = af->cur_dac;
        const uint16_t next = af_clamp_dac(af, (int32_t)prev + move);
        af->prev_pd_corr_q8 = pd->pd_corr_q8;
        af->prev_moved_dac  = (int32_t)next - (int32_t)prev;
        af->pd_iters        = 1U;
        af->phase           = QCOM_CAM_AF_PDAF_JUMP_2;
        af->cur_dac         = next;
        if (out_next_dac) *out_next_dac = next;
        return 1;
    }

    if (af->phase == QCOM_CAM_AF_PDAF_JUMP_2) {
        if (!pd || !pd->valid || pd->conf_q10 < FUXI_PDAF_CONF_MED) {
            af->low_conf_frames++;
            if (!pd || !pd->valid || af->low_conf_frames >= 2U) {
                qcom_cam_af_trigger(af);
                if (out_next_dac) *out_next_dac = af->cur_dac;
                return 1;
            }
            return 0;
        }
        af->low_conf_frames = 0U;
        int32_t d = pd->delta_dac;

        /* Sign self-verification hook (spec §4.2 step 3) */
        if (!af->dcc_sign_verified && af->prev_moved_dac != 0 && iabs32(af->prev_pd_corr_q8) >= 64) {
            const int32_t prev_abs = iabs32(af->prev_pd_corr_q8);
            const int32_t cur_abs  = iabs32(pd->pd_corr_q8);
            const int same_sign    = ((af->prev_pd_corr_q8 > 0 && pd->pd_corr_q8 > 0) ||
                                      (af->prev_pd_corr_q8 < 0 && pd->pd_corr_q8 < 0));
            if (same_sign && cur_abs > prev_abs + 64) {
                af->dcc_sign = (int8_t)(-af->dcc_sign);
                af->dcc_sign_verified = 1U;
                d = -d;
            } else if (cur_abs < prev_abs) {
                af->dcc_sign_verified = 1U;
            }
        }

        const int32_t move = (pd->conf_q10 >= FUXI_PDAF_CONF_HIGH) ? d : ((d * 154) / 256);
        const uint16_t prev = af->cur_dac;
        const uint16_t tgt  = af_clamp_dac(af, (int32_t)prev + move);
        af->pd_iters++;

        if (iabs32(d) <= fine_tol || af->pd_iters >= 3U) {
            af_enter_fine_verify(af, tgt, verify_step, cdaf_score, tgt == prev);
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }

        af->prev_pd_corr_q8 = pd->pd_corr_q8;
        af->prev_moved_dac  = (int32_t)tgt - (int32_t)prev;
        af->cur_dac         = tgt;
        if (out_next_dac) *out_next_dac = tgt;
        return 1;
    }

    if (af->phase == QCOM_CAM_AF_CDAF_FINE_VERIFY) {
        if (af->verify_idx < 3U) {
            af->verify_scores[af->verify_idx] = cdaf_score;
        }
        if (af->verify_idx < 2U) {
            af->verify_idx++;
            af->cur_dac = af->verify_dacs[af->verify_idx];
            if (out_next_dac) *out_next_dac = af->cur_dac;
            return 1;
        }
        /* All 3 micro-bracket points evaluated: pick parabolic peak & lock! */
        const uint64_t sc = af->verify_scores[0];
        const uint64_t sm = af->verify_scores[1];
        const uint64_t sp = af->verify_scores[2];
        uint16_t best_dac   = af->verify_dacs[0];
        uint64_t best_score = sc;
        if (sc >= sm && sc >= sp) {
            const int64_t den = (int64_t)sm + (int64_t)sp - 2LL * (int64_t)sc;
            if (den < 0) {
                int64_t off = (((int64_t)sm - (int64_t)sp) * (int64_t)verify_step) / (2LL * den);
                const int64_t lim = (int64_t)(verify_step / 2);
                if (off >  lim) off =  lim;
                if (off < -lim) off = -lim;
                best_dac = af_clamp_dac(af, (int32_t)af->verify_dacs[0] + (int32_t)off);
            }
        } else if (sm >= sp) {
            best_dac   = af->verify_dacs[1];
            best_score = sm;
        } else {
            best_dac   = af->verify_dacs[2];
            best_score = sp;
        }
        af->phase               = QCOM_CAM_AF_LOCKED;
        af->cur_dac             = best_dac;
        af->best_dac            = best_dac;
        af->locked_score        = best_score;
        af->locked_luma10       = avg_luma10;
        af->stable_frames       = 0U;
        af->pd_retrigger_frames = 0U;
        af->touch_scene_frames  = 0U;
        if (out_next_dac) *out_next_dac = best_dac;
        return 1;
    }

    /* QCOM_CAM_AF_LOCKED: passive monitoring with Touch-override release & hysteresis */
    if (af->roi.source == QCOM_CAM_AF_ROI_TOUCH) {
        const int luma_changed = (af->locked_luma10 > 0U &&
                                  u32_abs_diff(avg_luma10, af->locked_luma10) * 5U > af->locked_luma10);
        const int pd_big = (pd && pd->valid && pd->conf_q10 >= FUXI_PDAF_CONF_RETRIG &&
                            iabs32(pd->delta_dac) * 2 > fine_tol * 5);
        if (luma_changed || pd_big) {
            af->touch_scene_frames++;
            if (af->touch_scene_frames >= 4U) {
                if (af->face_hold_frames > 0U) {
                    af->roi = af->face_roi;
                } else {
                    qcom_cam_af_default_roi(&af->roi);
                }
                qcom_cam_af_trigger_hybrid(af, (pd && pd->valid) ? 1 : 0);
                if (af->phase == QCOM_CAM_AF_COARSE_SWEEP) {
                    if (out_next_dac) *out_next_dac = af->cur_dac;
                    return 1;
                }
                return 0;
            }
        } else {
            af->touch_scene_frames = 0U;
        }
    }

    /* Re-trigger (b): PD high-conf defocus > retrig_tol for 3 consecutive frames */
    if (pd && pd->valid && pd->conf_q10 >= FUXI_PDAF_CONF_RETRIG &&
        iabs32(pd->delta_dac) > retrig_tol) {
        af->pd_retrigger_frames++;
        af->stable_frames = 0U;
        if (af->pd_retrigger_frames >= 3U) {
            qcom_cam_af_trigger_hybrid(af, 1);
            return 0;
        }
        return 0;
    }
    af->pd_retrigger_frames = 0U;

    /* Re-trigger (c): CDAF drop > 28% with low/no PD confidence for 4 consecutive frames */
    if ((!pd || !pd->valid || pd->conf_q10 < FUXI_PDAF_CONF_MED) && af->locked_score > 16ULL) {
        if (cdaf_score * 100ULL < af->locked_score * 72ULL) {
            af->stable_frames++;
            if (af->stable_frames >= 4U) {
                qcom_cam_af_trigger_hybrid(af, (pd && pd->valid) ? 1 : 0);
                if (af->phase == QCOM_CAM_AF_COARSE_SWEEP) {
                    if (out_next_dac) *out_next_dac = af->cur_dac;
                    return 1;
                }
            }
        } else {
            af->stable_frames = 0U;
        }
    }
    return 0;
}

int qcom_cam_af_step_from_hw_caf(QcomCamAfState *af, uint64_t hw_caf_score,
                                 const QcomCamPdafResult *opt_pd, uint32_t avg_luma10,
                                 uint16_t *out_next_dac)
{
    if (!af) return 0;
    if (opt_pd) {
        return qcom_cam_af_step_hybrid(af, opt_pd, hw_caf_score, avg_luma10, out_next_dac);
    }
    return qcom_cam_af_step(af, hw_caf_score, out_next_dac);
}
