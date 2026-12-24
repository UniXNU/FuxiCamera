/*
 * QcomCamFocus.c - AK7314 VCM actuator, Rohm BU24721/BU24618 safe OIS centering,
 * Xiaomi 13 EEPROM calibration reader/parser, and integer RAW10 CDAF autofocus.
 *
 * Pure integer C11 (-mgeneral-regs-only safe, zero floating-point operations).
 */
#include "QcomCamFocus.h"
#include "QcomCamIsp.h"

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
 * Rohm BU24721 / BU24618 Safe OIS Centering & Mode Driver (0x3E / 0x7C)
 * Verified from MiCode fuxi-t-oss bu24721.c and OS3.0.310.0.WMCCNXM sensormodules.
 * IMPORTANT: Never issues NVM flash erase/programming commands!
 * ========================================================================= */

static uint32_t ois_poll_ready(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                               uint16_t status_reg, uint32_t max_ms)
{
    for (uint32_t ms = 0U; ms <= max_ms; ms++) {
        uint8_t st = 0U;
        const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                                   FUXI_OIS_ROHM_ADDR7, status_reg, 2U, &st, 1U);
        if (err != 0U) return err;
        if (st == 0x01U) return 0U;
        if (ms < max_ms) focus_msleep(ops, 1U);
    }
    return CCI2_ERR_TIMEOUT;
}

static uint32_t ois_bu24721_init_center(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                        uint32_t *out_fw_ver)
{
    /* Step 1 (bu24721.c lines 47-57): release standby from internal flash FW & read version */
    uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                          FUXI_OIS_ROHM_ADDR7, 0xF050U, 0x00U, 1U);
    if (err != 0U) return err;
    focus_msleep(ops, 1U);

    err = ois_poll_ready(ops, d, 0xF024U, 50U);
    if (err != 0U) return err;

    uint8_t vb[4] = { 0U, 0U, 0U, 0U };
    err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master,
                                FUXI_OIS_ROHM_ADDR7, 0xF01CU, 2U, vb, 4U);
    if (err != 0U) return err;
    const uint32_t fw = ((uint32_t)vb[0] << 24) | ((uint32_t)vb[1] << 16) |
                        ((uint32_t)vb[2] << 8)  | (uint32_t)vb[3];
    if (out_fw_ver) *out_fw_ver = fw;
    (void)ois_poll_ready(ops, d, 0xF024U, 20U);

    if (fw == 0U || fw == 0xFFFFFFFFU) return 0xDEAD2001U;

    /* Step 2 (sensormodule centeringOnSettings): center X=0, Y=0, Servo ON + Center Hold */
    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0xF174U, 0x0000U, 2U);
    if (err != 0U) return err;
    err = ois_poll_ready(ops, d, 0xF024U, 10U);
    if (err != 0U) return err;

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0xF176U, 0x0000U, 2U);
    if (err != 0U) return err;
    err = ois_poll_ready(ops, d, 0xF024U, 10U);
    if (err != 0U) return err;

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0xF020U, 0x01U, 1U);
    if (err != 0U) return err;
    return ois_poll_ready(ops, d, 0xF024U, 30U);
}

static uint32_t ois_bu24618_init_center(const QcomCamOps *ops, const QcomCamSensorDesc *d)
{
    /* Verified from com.qti.sensormodule.fuxi_semco_s5k3k1_tele_ii.bin */
    uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                          FUXI_OIS_ROHM_ADDR7, 0xF010U, 0x00U, 1U);
    if (err != 0U) return err;
    focus_uwait(ops, 200U);

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0x6020U, 0x01U, 1U);
    if (err != 0U) return err;
    err = ois_poll_ready(ops, d, 0x6024U, 50U);
    if (err != 0U) return err;

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0x6025U, 0x90U, 1U);
    if (err != 0U) return err;
    err = ois_poll_ready(ops, d, 0x6024U, 50U);
    if (err != 0U) return err;

    err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                 FUXI_OIS_ROHM_ADDR7, 0x616CU, 0x0780U, 2U);
    if (err != 0U) return err;
    return ois_poll_ready(ops, d, 0x6024U, 10U);
}

uint32_t qcom_cam_ois_init_center(const QcomCamOps *ops, QcomCamSensorId id, QcomCamOisInfo *out_info)
{
    QcomCamOisInfo info;
    info.chip = QCOM_CAM_OIS_NONE;
    info.mode = QCOM_CAM_OIS_MODE_OFF;
    info.fw_version = 0U;
    info.init_err = 0U;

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

    uint32_t fw = 0U;
    uint32_t err = ois_bu24721_init_center(ops, d, &fw);
    if (err == 0U) {
        info.chip = QCOM_CAM_OIS_BU24721;
        info.mode = QCOM_CAM_OIS_MODE_CENTER;
        info.fw_version = fw;
        info.init_err = 0U;
        if (out_info) *out_info = info;
        return 0U;
    }

    /* Second-source Telephoto II uses BU24618 (0x60xx bank) */
    if (id == QCOM_CAM_REAR_TELE) {
        err = ois_bu24618_init_center(ops, d);
        if (err == 0U) {
            info.chip = QCOM_CAM_OIS_BU24618;
            info.mode = QCOM_CAM_OIS_MODE_CENTER;
            info.fw_version = 0U;
            info.init_err = 0U;
            if (out_info) *out_info = info;
            return 0U;
        }
    }

    info.init_err = err;
    if (out_info) *out_info = info;
    return err;
}

uint32_t qcom_cam_ois_set_mode(const QcomCamOps *ops, QcomCamSensorId id,
                               QcomCamOisChip chip, QcomCamOisMode mode)
{
    if (!ops || !qcom_cam_sensor_has_ois(id) || chip == QCOM_CAM_OIS_NONE) return CCI2_ERR_BAD_ARG;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    uint16_t mode_reg = (chip == QCOM_CAM_OIS_BU24618) ? 0x6020U : 0xF020U;
    uint16_t stat_reg = (chip == QCOM_CAM_OIS_BU24618) ? 0x6024U : 0xF024U;
    uint16_t val = 0x00U;
    if (mode == QCOM_CAM_OIS_MODE_CENTER)         val = 0x01U;
    else if (mode == QCOM_CAM_OIS_MODE_STABILIZE) val = 0x02U;

    const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master,
                                                FUXI_OIS_ROHM_ADDR7, mode_reg, val, 1U);
    if (err != 0U) return err;
    return ois_poll_ready(ops, d, stat_reg, 30U);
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

static inline uint16_t rd_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

int qcom_cam_eeprom_parse(QcomCamSensorId id, const uint8_t *hdr, uint32_t len, QcomCamEepromCal *out_cal)
{
    if (!hdr || !out_cal || len < FUXI_EEPROM_HDR_BYTES) return -1;
    qcom_cam_eeprom_defaults(out_cal);
    out_cal->present = 1U;

    /* Block 0: Module Info [0x00..0x24] */
    if (hdr[0x00U] == 0x01U && qcom_cam_eeprom_checksum(hdr, 0x01U, 0x23U) == hdr[0x24U]) {
        out_cal->module_valid = 1U;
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
