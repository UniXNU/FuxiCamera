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

uint32_t qcom_cam_vcm_set_dac(const QcomCamOps *ops, QcomCamSensorId id, uint16_t dac)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    if (dac > FUXI_VCM_DAC_MAX) dac = FUXI_VCM_DAC_MAX;
    const uint16_t raw = (uint16_t)((dac & 0x03FFU) << 6);
    const uint8_t cmd[3] = {
        0x00U,
        (uint8_t)(raw >> 8),
        (uint8_t)(raw & 0xFFU),
    };
    return qcom_cam_cci_write(ops, d->cci_region, d->cci_master, FUXI_VCM_AK7314_ADDR7, cmd, 3U);
}

uint32_t qcom_cam_vcm_step_to(const QcomCamOps *ops, QcomCamSensorId id, uint16_t from_dac, uint16_t to_dac)
{
    if (!ops || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    if (from_dac > FUXI_VCM_DAC_MAX) from_dac = FUXI_VCM_DAC_MAX;
    if (to_dac   > FUXI_VCM_DAC_MAX) to_dac   = FUXI_VCM_DAC_MAX;

    /* Ringing-controlled ramp: max 64 DAC codes per 1 ms step */
    int32_t cur = (int32_t)from_dac;
    const int32_t dst = (int32_t)to_dac;
    if (cur == dst) {
        return qcom_cam_vcm_set_dac(ops, id, to_dac);
    }
    for (uint32_t iter = 0U; iter < 20U && cur != dst; iter++) {
        int32_t delta = dst - cur;
        if (delta > 64)       delta = 64;
        else if (delta < -64) delta = -64;
        cur += delta;
        const uint32_t err = qcom_cam_vcm_set_dac(ops, id, (uint16_t)cur);
        if (err != 0U) return err;
        if (cur != dst) focus_msleep(ops, 1U);
    }
    return 0U;
}

uint32_t qcom_cam_vcm_read_hall(const QcomCamOps *ops, QcomCamSensorId id, uint16_t *out_dac)
{
    if (!ops || !out_dac || !qcom_cam_sensor_has_vcm(id)) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    uint8_t buf[2] = { 0U, 0U };
    const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                               FUXI_VCM_AK7314_ADDR7, 0x0084U, 1U, buf, 2U);
    if (err != 0U) return err;
    const uint16_t raw = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *out_dac = (uint16_t)(raw >> 6);
    return 0U;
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
            (cal && cal->module_valid && cal->module_id == FUXI_MOD_ID_WIDE_SUNNY_II)) {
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

    /* Automatic variant dispatch: Tele II module_id 0x72 goes straight to BU24618 SRAM download */
    if (id == QCOM_CAM_REAR_TELE && cal && cal->module_valid &&
        cal->module_id == FUXI_MOD_ID_TELE_SEMCO_II) {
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
    qcom_cam_ois_interp_af_drift(&cal->ois_cal, af_dac, &dx, &dy);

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

void qcom_cam_ois_hall_to_shift_q16(QcomCamSensorId id, int16_t hall_x, int16_t hall_y,
                                    int32_t *out_dx_q16, int32_t *out_dy_q16)
{
    const QcomCamOisEisParams *ep = qcom_cam_ois_eis_params(id);
    const int32_t dx = ep ? ((int32_t)hall_x * ep->hall_x_scale_q16) : 0;
    const int32_t dy = ep ? ((int32_t)hall_y * ep->hall_y_scale_q16) : 0;
    if (out_dx_q16) *out_dx_q16 = dx;
    if (out_dy_q16) *out_dy_q16 = dy;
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
                                        QcomCamOisHallBatch *out_samples)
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
    return (qcom_cam_ois_parse_hall_packet(buf, FUXI_OIS_HALL_BURST_BYTES, qtime_ns, 0ULL, out_samples) == 0)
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
    out_cal->af_inf_dac        = FUXI_VCM_DEFAULT_INF_DAC;
    out_cal->af_macro_dac      = FUXI_VCM_DEFAULT_MACRO_DAC;
    out_cal->af_hyperfocal_dac = FUXI_VCM_DEFAULT_HYPER_DAC;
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

    /* Block 0: Module Info [0x00..0x24] (hdr[0x01] carries module/vendor ID for variant auto-select) */
    if (hdr[0x00U] == 0x01U && qcom_cam_eeprom_checksum(hdr, 0x01U, 0x23U) == hdr[0x24U]) {
        out_cal->module_valid = 1U;
        out_cal->module_id    = hdr[0x01U];
    }

    /* Block 1: AF Calibration [0x27..0x43] (Wide IMX800 & Tele S5K3K1) */
    if (qcom_cam_sensor_has_vcm(id) &&
        hdr[0x27U] == 0x01U &&
        qcom_cam_eeprom_checksum(hdr, 0x28U, 0x42U) == hdr[0x43U]) {
        const uint16_t d0 = rd_be16(hdr + 0x2DU);
        const uint16_t d1 = rd_be16(hdr + 0x31U);
        const uint16_t lo = (d0 < d1) ? d0 : d1;
        const uint16_t hi = (d0 < d1) ? d1 : d0;
        if (lo >= 1U && hi <= FUXI_VCM_DAC_MAX && (hi - lo) >= 32U) {
            out_cal->af_valid          = 1U;
            out_cal->af_inf_dac        = lo;
            out_cal->af_macro_dac      = hi;
            out_cal->af_hyperfocal_dac = (uint16_t)(lo + ((hi - lo) / 5U));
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
 * Block 3 (LSC 17x13 mesh) verified from com.qti.eeprom.fuxi_*.so & sensormodules:
 *   - [0x00] (EEPROM 0x60) == 0x01 valid flag
 *   - [0x01..0x6EC] (EEPROM 0x61..0x74C, 0x6EC = 1772 B): 4B header + 221 * 8B mesh
 *   - [0x6ED] (EEPROM 0x74D): checksum == (sum[0x01..0x6EC] % 255) + 1
 *   - Node i starts at lsc_blk + 5 + 8*i: (R, Gr, Gb, B) BE16 (OV13B10 masked 0x03FF)
 */
int qcom_cam_eeprom_parse_lsc(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                              QcomCamLscTable *out_lsc)
{
    if (!out_lsc) return -1;
    out_lsc->valid = 0U;
    if (!lsc_blk || len < FUXI_EEPROM_LSC_BLK_BYTES) return -1;
    if (lsc_blk[0] != 0x01U) return -2;
    if (qcom_cam_eeprom_checksum(lsc_blk, 1U, 0x6ECU) != lsc_blk[0x6EDU]) return -3;

    const uint16_t mask = (id == QCOM_CAM_REAR_ULTRA) ? 0x03FFU : 0xFFFFU;
    uint16_t raw_mesh[4][FUXI_EEPROM_LSC_NODES];
    for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
        const uint8_t *p = lsc_blk + 5U + i * 8U;
        for (uint32_t ch = 0U; ch < 4U; ch++) {
            const uint16_t v = (uint16_t)(rd_be16(p + ch * 2U) & mask);
            if (v == 0U) return -4;
            raw_mesh[ch][i] = v;
        }
    }

    /* Normalize each channel to center-unity Q10 corrective gain (1024..4096).
     * Automatically handles raw luminance meshes (center > corner -> gain = center/node)
     * and pre-inverted gain meshes (corner > center -> gain = node/center). */
    const uint32_t cidx = (FUXI_EEPROM_LSC_H / 2U) * FUXI_EEPROM_LSC_W + (FUXI_EEPROM_LSC_W / 2U);
    const uint32_t corners[4] = {
        0U,
        FUXI_EEPROM_LSC_W - 1U,
        (FUXI_EEPROM_LSC_H - 1U) * FUXI_EEPROM_LSC_W,
        FUXI_EEPROM_LSC_NODES - 1U,
    };

    for (uint32_t ch = 0U; ch < 4U; ch++) {
        const uint32_t center = raw_mesh[ch][cidx];
        const uint32_t corner_avg = ((uint32_t)raw_mesh[ch][corners[0]] +
                                     (uint32_t)raw_mesh[ch][corners[1]] +
                                     (uint32_t)raw_mesh[ch][corners[2]] +
                                     (uint32_t)raw_mesh[ch][corners[3]]) >> 2;
        const int is_raw_luma = (corner_avg <= center) ? 1 : 0;
        for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
            const uint32_t v = raw_mesh[ch][i];
            uint32_t g = is_raw_luma ? ((center * 1024U + (v >> 1)) / v)
                                     : ((v * 1024U + (center >> 1)) / center);
            if (g < 1024U) g = 1024U;
            if (g > 4096U) g = 4096U;
            out_lsc->gain_q10[ch][i] = (uint16_t)g;
        }
    }
    out_lsc->valid = 1U;
    return 0;
}

uint32_t qcom_cam_eeprom_read_lsc(const QcomCamOps *ops, QcomCamSensorId id, QcomCamLscTable *out_lsc)
{
    if (!out_lsc) return CCI2_ERR_BAD_ARG;
    out_lsc->valid = 0U;
    if (!ops) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const uint8_t addr7 = qcom_cam_eeprom_addr7(id);
    if (!d || addr7 == 0U) return CCI2_ERR_BAD_ARG;

    uint8_t blk[FUXI_EEPROM_LSC_BLK_BYTES];
    /* Quick check of valid flag at 0x60 before reading 1774 bytes */
    uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                         addr7, FUXI_EEPROM_LSC_OFF, 2U, &blk[0], 1U);
    if (err != 0U) return err;
    if (blk[0] != 0x01U) return 0U;

    for (uint32_t off = 1U; off < FUXI_EEPROM_LSC_BLK_BYTES; ) {
        const uint32_t rem = FUXI_EEPROM_LSC_BLK_BYTES - off;
        const uint32_t chunk = (rem >= 3U) ? 3U : rem;
        err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                    addr7, (uint16_t)(FUXI_EEPROM_LSC_OFF + off), 2U,
                                    blk + off, chunk);
        if (err != 0U) return err;
        off += chunk;
    }
    (void)qcom_cam_eeprom_parse_lsc(id, blk, FUXI_EEPROM_LSC_BLK_BYTES, out_lsc);
    return 0U;
}

/* =========================================================================
 * Closed-Loop Pure-Integer Hardware AE + 50Hz/60Hz Anti-Banding Controller
 * Strictly enforces exposure_lines <= frame_length_lines - exposure_margin
 * so live viewfinder & video recording never stall or drop below 30/60 FPS.
 * ========================================================================= */

void qcom_cam_ae_init(QcomCamAeState *ae, QcomCamSensorId id, QcomCamModeId mode,
                      QcomCamAntibandingMode antiband)
{
    if (!ae) return;
    for (size_t i = 0U; i < sizeof(*ae); i++) ((uint8_t *)ae)[i] = 0U;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(id, mode);
    ae->sensor_id     = id;
    ae->mode_id       = mode;
    ae->antiband      = antiband;
    ae->auto_enabled  = 1U;
    ae->target_luma10 = 256U;
    if (!d || !m) {
        ae->min_lines = 4U;
        ae->max_lines = 1000U;
        ae->cur_lines = 500U;
        ae->cur_gain_q8 = 4U * 256U;
        ae->max_gain_q8 = 16U * 256U;
        return;
    }
    ae->min_lines = d->min_exposure_lines ? d->min_exposure_lines : 4U;
    ae->max_lines = (m->frame_length_lines > d->exposure_margin)
                        ? (m->frame_length_lines - d->exposure_margin) : ae->min_lines;
    const uint32_t lps = m->frame_length_lines * m->max_fps;
    ae->band_step_50hz = (lps + 50U) / 100U;
    ae->band_step_60hz = (lps + 60U) / 120U;
    /* Cap continuous viewfinder analog gain at 16.0x (clean low-noise preview) */
    uint32_t mg = qcom_cam_sensor_max_gain_q8(id);
    if (mg > 16U * 256U) mg = 16U * 256U;
    ae->max_gain_q8 = mg;
    /* Matches qcom_cam_sensor_start_stream_mode startup state */
    uint32_t start_l = ae->band_step_50hz;
    if (start_l > ae->max_lines) start_l = ae->max_lines;
    if (start_l < ae->min_lines) start_l = ae->min_lines;
    ae->cur_lines   = start_l;
    ae->cur_gain_q8 = 4U * 256U;
}

void qcom_cam_ae_set_antibanding(QcomCamAeState *ae, QcomCamAntibandingMode antiband)
{
    if (!ae) return;
    ae->antiband = antiband;
    ae->settled  = 0U;
}

void qcom_cam_ae_set_auto(QcomCamAeState *ae, int auto_enable)
{
    if (!ae) return;
    ae->auto_enabled = auto_enable ? 1U : 0U;
    if (auto_enable) ae->settled = 0U;
}

int qcom_cam_ae_step(QcomCamAeState *ae, uint32_t avg_luma10,
                     uint32_t *out_lines, uint32_t *out_gain_q8)
{
    if (!ae || !ae->auto_enabled || ae->max_lines == 0U) return 0;

    const uint32_t tgt = ae->target_luma10 ? ae->target_luma10 : 256U;
    /* +/-12.5% hysteresis deadband prevents I2C churn and luminance hunting */
    const uint32_t lo = (tgt * 7U) / 8U;
    const uint32_t hi = (tgt * 9U) / 8U;
    if (avg_luma10 >= lo && avg_luma10 <= hi) {
        ae->settled = 1U;
        return 0;
    }
    ae->settled = 0U;

    const uint32_t meas = (avg_luma10 >= 8U) ? avg_luma10 : 8U;
    uint32_t ratio_q8 = (tgt * 256U) / meas;
    if (ratio_q8 < 64U)   ratio_q8 = 64U;   /* Max 0.25x cut per frame */
    if (ratio_q8 > 1024U) ratio_q8 = 1024U; /* Max 4.00x boost per frame */
    /* 50% damped step converges smoothly in 3-5 frames without overshoot */
    const uint32_t damped_q8 = (256U + ratio_q8) >> 1;

    const uint64_t cur_prod = (uint64_t)ae->cur_lines * (uint64_t)ae->cur_gain_q8;
    const uint64_t min_prod = (uint64_t)ae->min_lines * 256ULL;
    const uint64_t max_prod = (uint64_t)ae->max_lines * (uint64_t)ae->max_gain_q8;
    uint64_t new_prod = (cur_prod * (uint64_t)damped_q8 + 128ULL) >> 8;
    if (new_prod < min_prod) new_prod = min_prod;
    if (new_prod > max_prod) new_prod = max_prod;

    uint32_t step = 0U;
    if (ae->antiband == QCOM_CAM_ANTIBAND_50HZ)      step = ae->band_step_50hz;
    else if (ae->antiband == QCOM_CAM_ANTIBAND_60HZ) step = ae->band_step_60hz;

    /* Prefer exposure lines at 1.0x gain first (lowest sensor noise), then ramp analog gain */
    uint32_t new_lines = (uint32_t)((new_prod + 128ULL) >> 8);
    uint32_t new_gain  = 256U;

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
        new_gain  = 256U;
    }

    if (new_gain < 256U) new_gain = 256U;
    if (new_gain > ae->max_gain_q8) new_gain = ae->max_gain_q8;

    const uint16_t old_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, ae->cur_gain_q8);
    const uint16_t new_reg = qcom_cam_sensor_gain_q8_to_reg(ae->sensor_id, new_gain);
    if (new_lines == ae->cur_lines && new_reg == old_reg) {
        return 0;
    }

    ae->cur_lines   = new_lines;
    ae->cur_gain_q8 = new_gain;
    if (out_lines)   *out_lines   = new_lines;
    if (out_gain_q8) *out_gain_q8 = new_gain;
    return 1;
}

/* =========================================================================
 * Pure-Integer RAW10 Center-ROI CDAF Sharpness & Autofocus State Machine
 * ========================================================================= */

uint64_t qcom_cam_cdaf_score_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt)
{
    if (!raw || raw_w < 16U || raw_h < 16U) return 0ULL;
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return 0ULL;

    /* Select a green-channel x-offset on even rows based on Bayer CFA */
    const uint32_t gx_off = (fmt == QCOM_CAM_BAYER_BGGR || fmt == QCOM_CAM_BAYER_RGGB) ? 1U : 0U;

    /* Center 25% ROI (3/8 .. 5/8 in both X and Y) */
    uint32_t x0 = ((raw_w * 3U) / 8U) & ~1U;
    uint32_t x1 = ((raw_w * 5U) / 8U) & ~1U;
    uint32_t y0 = ((raw_h * 3U) / 8U) & ~1U;
    uint32_t y1 = ((raw_h * 5U) / 8U) & ~1U;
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

void qcom_cam_af_init(QcomCamAfState *af, QcomCamSensorId id, const QcomCamEepromCal *cal)
{
    if (!af) return;
    for (size_t i = 0U; i < sizeof(*af); i++) ((uint8_t *)af)[i] = 0U;

    af->has_vcm = (uint8_t)qcom_cam_sensor_has_vcm(id);
    if (cal && cal->af_valid && cal->af_macro_dac > cal->af_inf_dac) {
        af->inf_dac   = cal->af_inf_dac;
        af->macro_dac = cal->af_macro_dac;
        af->cur_dac   = cal->af_hyperfocal_dac;
    } else {
        af->inf_dac   = FUXI_VCM_DEFAULT_INF_DAC;
        af->macro_dac = FUXI_VCM_DEFAULT_MACRO_DAC;
        af->cur_dac   = FUXI_VCM_DEFAULT_HYPER_DAC;
    }
    af->best_dac     = af->cur_dac;
    af->auto_enabled = af->has_vcm;
    af->phase        = af->has_vcm ? QCOM_CAM_AF_IDLE : QCOM_CAM_AF_MANUAL;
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
    if (step < 16U) step = 16U;
    af->sweep_step    = (uint16_t)step;
    af->cur_dac       = af->sweep_start;
    af->best_dac      = af->sweep_start;
    af->best_score    = 0ULL;
    af->stable_frames = 0U;
}

void qcom_cam_af_set_auto(QcomCamAfState *af, int auto_enable)
{
    if (!af || !af->has_vcm) return;
    if (auto_enable) {
        af->auto_enabled = 1U;
        if (af->phase == QCOM_CAM_AF_MANUAL || af->phase == QCOM_CAM_AF_IDLE) {
            qcom_cam_af_trigger(af);
        }
    } else {
        af->auto_enabled = 0U;
        af->phase        = QCOM_CAM_AF_MANUAL;
    }
}

uint16_t qcom_cam_af_set_manual(QcomCamAfState *af, uint16_t dac)
{
    if (!af) return 0U;
    if (dac > FUXI_VCM_DAC_MAX) dac = FUXI_VCM_DAC_MAX;
    af->auto_enabled = 0U;
    af->phase        = QCOM_CAM_AF_MANUAL;
    af->cur_dac      = dac;
    af->best_dac     = dac;
    return dac;
}

int qcom_cam_af_step(QcomCamAfState *af, uint64_t score, uint16_t *out_next_dac)
{
    if (!af || !af->has_vcm) return 0;
    af->last_score = score;

    if (!af->auto_enabled || af->phase == QCOM_CAM_AF_MANUAL) {
        return 0;
    }

    if (af->phase == QCOM_CAM_AF_IDLE) {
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
        /* Transition to fine sweep around coarse peak +/- sweep_step */
        const uint16_t half = af->sweep_step;
        af->sweep_start = (af->best_dac > af->inf_dac + half)
                              ? (uint16_t)(af->best_dac - half) : af->inf_dac;
        af->sweep_end   = ((uint32_t)af->best_dac + (uint32_t)half < (uint32_t)af->macro_dac)
                              ? (uint16_t)(af->best_dac + half) : af->macro_dac;
        uint32_t fstep  = (uint32_t)half / 4U;
        if (fstep < 8U) fstep = 8U;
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
