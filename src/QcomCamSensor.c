/*
 * QcomCamSensor.c - Xiaomi 13 (fuxi, SM8550) 4-sensor descriptors, probe, table programming,
 * stream/exposure/gain control, and IMX800 3-trio C-PHY CSIPHY sequence.
 */
#include "QcomCamSensor.h"
#include "QcomCamFuxiTables.h"

static const QcomCamSensorDesc kFuxiSensors[QCOM_CAM_SENSOR_COUNT] = {
    {
        .id                = QCOM_CAM_REAR_MAIN,
        .name              = "Sony IMX800 (Rear Wide 50MP)",
        .facing            = 1,
        .cci_idx           = 0,
        .cci_region        = QCOM_CAM_REG_CCI0,
        .cci_master        = 1,
        .i2c_addr7         = 0x10U,
        .aon_i2c_addr7     = 0U,
        .csiphy_id         = 2,
        .csiphy_region     = QCOM_CAM_REG_CSIPHY2,
        .csid_region       = QCOM_CAM_REG_CSID_LITE0,
        .vfe_region        = QCOM_CAM_REG_VFE_LITE0,
        .is_cphy           = 1U,
        .csi_lanes         = 3,
        .lane_pos          = { 0, 1, 2, 0 },
        .lane_assign       = 0x0210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_WIDE,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 2899200000ULL,
        .raw_width         = IMX800_RAW_WIDTH,
        .raw_height        = IMX800_RAW_HEIGHT,
        .raw_stride        = IMX800_RAW_STRIDE,
        .raw_bytes         = IMX800_RAW_BYTES,
        .bayer_fmt         = QCOM_CAM_BAYER_BGGR,
        .chip_id_reg       = 0x0016U,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 2U,
        .expected_chip_id  = 0x0800U,
        .csid_spi          = SM8550_CAM_SPI_CSID_LITE0,
        .vfe_spi           = SM8550_CAM_SPI_VFE_LITE0,
        .csiphy_spi        = SM8550_CAM_SPI_CSIPHY2,
    },
    {
        .id                = QCOM_CAM_FRONT,
        .name              = "OmniVision OV32C (Front 32MP)",
        .facing            = 0,
        .cci_idx           = 1,
        .cci_region        = QCOM_CAM_REG_CCI1,
        .cci_master        = 1,
        .i2c_addr7         = 0x10U,
        .aon_i2c_addr7     = 0x18U,
        .csiphy_id         = 4,
        .csiphy_region     = QCOM_CAM_REG_CSIPHY4,
        .csid_region       = QCOM_CAM_REG_CSID_LITE1,
        .vfe_region        = QCOM_CAM_REG_VFE_LITE1,
        .is_cphy           = 0U,
        .csi_lanes         = 4,
        .lane_pos          = { 0, 1, 2, 3 },
        .lane_assign       = 0x3210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_FRONT,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 842400000ULL,
        .raw_width         = OV32C_RAW_WIDTH,
        .raw_height        = OV32C_RAW_HEIGHT,
        .raw_stride        = OV32C_RAW_STRIDE,
        .raw_bytes         = OV32C_RAW_BYTES,
        .bayer_fmt         = QCOM_CAM_BAYER_BGGR,
        .chip_id_reg       = 0x300AU,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 3U,
        .expected_chip_id  = 0x563243U,
        .csid_spi          = SM8550_CAM_SPI_CSID_LITE1,
        .vfe_spi           = SM8550_CAM_SPI_VFE_LITE1,
        .csiphy_spi        = SM8550_CAM_SPI_CSIPHY4,
    },
    {
        .id                = QCOM_CAM_REAR_ULTRA,
        .name              = "OmniVision OV13B10 (Rear Ultrawide 12MP)",
        .facing            = 1,
        .cci_idx           = 0,
        .cci_region        = QCOM_CAM_REG_CCI0,
        .cci_master        = 0,
        .i2c_addr7         = 0x36U,
        .aon_i2c_addr7     = 0U,
        .csiphy_id         = 0,
        .csiphy_region     = QCOM_CAM_REG_CSIPHY0,
        .csid_region       = QCOM_CAM_REG_CSID_LITE0,
        .vfe_region        = QCOM_CAM_REG_VFE_LITE0,
        .is_cphy           = 0U,
        .csi_lanes         = 4,
        .lane_pos          = { 0, 1, 2, 3 },
        .lane_assign       = 0x3210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_ULTRA,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 560000000ULL,
        .raw_width         = OV13B10_RAW_WIDTH,
        .raw_height        = OV13B10_RAW_HEIGHT,
        .raw_stride        = OV13B10_RAW_STRIDE,
        .raw_bytes         = OV13B10_RAW_BYTES,
        .bayer_fmt         = QCOM_CAM_BAYER_BGGR,
        .chip_id_reg       = 0x300AU,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 3U,
        .expected_chip_id  = 0x560D42U,
        .csid_spi          = SM8550_CAM_SPI_CSID_LITE0,
        .vfe_spi           = SM8550_CAM_SPI_VFE_LITE0,
        .csiphy_spi        = SM8550_CAM_SPI_CSIPHY0,
    },
    {
        .id                = QCOM_CAM_REAR_TELE,
        .name              = "Samsung S5K3K1 (Rear Telephoto 10MP)",
        .facing            = 1,
        .cci_idx           = 1,
        .cci_region        = QCOM_CAM_REG_CCI1,
        .cci_master        = 0,
        .i2c_addr7         = 0x2DU,
        .aon_i2c_addr7     = 0U,
        .csiphy_id         = 1,
        .csiphy_region     = QCOM_CAM_REG_CSIPHY1,
        .csid_region       = QCOM_CAM_REG_CSID_LITE0,
        .vfe_region        = QCOM_CAM_REG_VFE_LITE0,
        .is_cphy           = 0U,
        .csi_lanes         = 4,
        .lane_pos          = { 0, 1, 2, 3 },
        .lane_assign       = 0x3210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_TELE,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 857600000ULL,
        .raw_width         = S5K3K1_RAW_WIDTH,
        .raw_height        = S5K3K1_RAW_HEIGHT,
        .raw_stride        = S5K3K1_RAW_STRIDE,
        .raw_bytes         = S5K3K1_RAW_BYTES,
        .bayer_fmt         = QCOM_CAM_BAYER_GBRG,
        .chip_id_reg       = 0x0000U,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 2U,
        .expected_chip_id  = 0x30B1U,
        .csid_spi          = SM8550_CAM_SPI_CSID_LITE0,
        .vfe_spi           = SM8550_CAM_SPI_VFE_LITE0,
        .csiphy_spi        = SM8550_CAM_SPI_CSIPHY1,
    },
};

static inline void sensor_uwait(const QcomCamOps *ops, uint32_t us)
{
    if (ops->udelay) ops->udelay(ops->ctx, us);
}

static inline void sensor_msleep(const QcomCamOps *ops, uint32_t ms)
{
    if (ops->msleep) ops->msleep(ops->ctx, ms);
    else if (ops->udelay) ops->udelay(ops->ctx, ms * 1000U);
}

const QcomCamCsiphyReg *qcom_cam_csiphy_fuxi_cphy_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiImx800CphyRegs) / sizeof(kFuxiImx800CphyRegs[0]));
    return kFuxiImx800CphyRegs;
}

void qcom_cam_csiphy_enable_cphy(const QcomCamOps *ops, uint32_t region)
{
    if (!ops) return;
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(0U), 0x01U);
    sensor_uwait(ops, 2U);
    const uint32_t count = (uint32_t)(sizeof(kFuxiImx800CphyRegs) / sizeof(kFuxiImx800CphyRegs[0]));
    for (uint32_t i = 0U; i < count; i++) {
        ops->wr32(ops->ctx, region, kFuxiImx800CphyRegs[i].addr, (uint32_t)kFuxiImx800CphyRegs[i].val);
        if (kFuxiImx800CphyRegs[i].delay_us) {
            sensor_uwait(ops, kFuxiImx800CphyRegs[i].delay_us);
        }
    }
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(5U), 0x2AU);
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(0U), 0x0EU);
    sensor_msleep(ops, 4U);
}

const QcomCamSensorDesc *qcom_cam_sensor_desc(QcomCamSensorId id)
{
    if ((unsigned)id >= (unsigned)QCOM_CAM_SENSOR_COUNT) return NULL;
    return &kFuxiSensors[id];
}

const QcomCamSensorReg *qcom_cam_imx800_init_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiImx800InitRegs) / sizeof(kFuxiImx800InitRegs[0]));
    return kFuxiImx800InitRegs;
}

const QcomCamSensorReg *qcom_cam_imx800_mode_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiImx800ModeRegs) / sizeof(kFuxiImx800ModeRegs[0]));
    return kFuxiImx800ModeRegs;
}

const QcomCamSensorReg *qcom_cam_ov32c_init_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiOv32cInitRegs) / sizeof(kFuxiOv32cInitRegs[0]));
    return kFuxiOv32cInitRegs;
}

const QcomCamSensorReg *qcom_cam_ov32c_mode_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiOv32cModeRegs) / sizeof(kFuxiOv32cModeRegs[0]));
    return kFuxiOv32cModeRegs;
}

const QcomCamSensorReg *qcom_cam_ov13b10_init_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiOv13b10InitRegs) / sizeof(kFuxiOv13b10InitRegs[0]));
    return kFuxiOv13b10InitRegs;
}

const QcomCamSensorReg *qcom_cam_ov13b10_mode_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiOv13b10ModeRegs) / sizeof(kFuxiOv13b10ModeRegs[0]));
    return kFuxiOv13b10ModeRegs;
}

const QcomCamSensorReg *qcom_cam_s5k3k1_init_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiS5k3k1InitRegs) / sizeof(kFuxiS5k3k1InitRegs[0]));
    return kFuxiS5k3k1InitRegs;
}

const QcomCamSensorReg *qcom_cam_s5k3k1_mode_regs(uint32_t *out_count)
{
    if (out_count) *out_count = (uint32_t)(sizeof(kFuxiS5k3k1ModeRegs) / sizeof(kFuxiS5k3k1ModeRegs[0]));
    return kFuxiS5k3k1ModeRegs;
}

uint32_t qcom_cam_parse_be_id(const uint8_t *bytes, uint8_t count)
{
    if (!bytes || count == 0U || count > 4U) return 0U;
    uint32_t v = 0U;
    for (uint8_t i = 0; i < count; i++) {
        v = (v << 8) | (uint32_t)bytes[i];
    }
    return v;
}

int qcom_cam_sensor_validate_id(QcomCamSensorId id, const uint8_t *raw_id, uint8_t len)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d || !raw_id || len != d->chip_id_val_bytes) return -1;
    return (qcom_cam_parse_be_id(raw_id, len) == d->expected_chip_id) ? 0 : -2;
}

static void wake_aon_core(const QcomCamOps *ops, const QcomCamSensorDesc *d)
{
    if (!d || d->aon_i2c_addr7 == 0U) return;
    (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->aon_i2c_addr7, 0x1000U, 0x0000U, 1U);
    (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->aon_i2c_addr7, 0x1001U, 0x0004U, 1U);
    sensor_msleep(ops, 5U);
}

uint32_t qcom_cam_sensor_probe(const QcomCamOps *ops, QcomCamSensorId id, uint32_t *out_id)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return CCI2_ERR_BAD_ARG;

    uint8_t idbuf[4] = {0};
    uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                         d->chip_id_reg, d->chip_id_reg_bytes,
                                         idbuf, d->chip_id_val_bytes);
    if (err != 0U && d->aon_i2c_addr7 != 0U) {
        wake_aon_core(ops, d);
        err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                    d->chip_id_reg, d->chip_id_reg_bytes,
                                    idbuf, d->chip_id_val_bytes);
    }
    if (err != 0U) return err;

    const uint32_t got = qcom_cam_parse_be_id(idbuf, d->chip_id_val_bytes);
    if (out_id) *out_id = got;
    return (got == d->expected_chip_id) ? 0U : 0xDEAD1000U;
}

uint32_t qcom_cam_sensor_write_table(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                     const QcomCamSensorReg *tbl, uint32_t count, uint32_t *out_ok)
{
    if (!ops || !d || !tbl) return CCI2_ERR_BAD_ARG;
    uint32_t first_err = 0U;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                              tbl[i].reg, tbl[i].val, tbl[i].nbytes);
        if (err == 0U) {
            if (out_ok) (*out_ok)++;
        } else {
            if (first_err == 0U) first_err = err;
            err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                         tbl[i].reg, tbl[i].val, tbl[i].nbytes);
            if (err == 0U && out_ok) (*out_ok)++;
        }
    }
    return first_err;
}

uint32_t qcom_cam_sensor_set_exposure(const QcomCamOps *ops, QcomCamSensorId id, uint32_t lines)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return CCI2_ERR_BAD_ARG;

    if (id == QCOM_CAM_REAR_MAIN) {
        const uint16_t clamped = (lines > 0xFFFFU) ? 0xFFFFU : (uint16_t)lines;
        const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                    0x0202U, (uint16_t)((clamped >> 8) & 0xFFU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0203U, (uint16_t)(clamped & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_FRONT) {
        const uint32_t clamped = (lines > 0xFFFFFFU) ? 0xFFFFFFU : lines;
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0x00U, 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3500U, (uint16_t)((clamped >> 16) & 0xFFU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3501U, (uint16_t)((clamped >> 8) & 0xFFU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3502U, (uint16_t)(clamped & 0xFFU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0x10U, 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0xA0U, 1U);
    }
    if (id == QCOM_CAM_REAR_ULTRA) {
        const uint32_t clamped = (lines > 0xFFFFFFU) ? 0xFFFFFFU : lines;
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                              0x3500U, (uint16_t)((clamped >> 16) & 0xFFU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3501U, (uint16_t)((clamped >> 8) & 0xFFU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x3502U, (uint16_t)(clamped & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_REAR_TELE) {
        const uint16_t clamped = (lines > 0xFFFFU) ? 0xFFFFU : (uint16_t)lines;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0202U, clamped, 2U);
    }
    return CCI2_ERR_BAD_ARG;
}

uint32_t qcom_cam_sensor_set_gain(const QcomCamOps *ops, QcomCamSensorId id, uint16_t gain_reg)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return CCI2_ERR_BAD_ARG;

    if (id == QCOM_CAM_REAR_MAIN) {
        const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                    0x0204U, (uint16_t)((gain_reg >> 8) & 0xFFU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0205U, (uint16_t)(gain_reg & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_FRONT) {
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0x00U, 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3508U, (uint16_t)((gain_reg >> 8) & 0x1FU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                     0x3509U, (uint16_t)(gain_reg & 0xFFU), 1U);
        if (err) return err;
        err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0x10U, 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3208U, 0xA0U, 1U);
    }
    if (id == QCOM_CAM_REAR_ULTRA) {
        const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                    0x3508U, (uint16_t)((gain_reg >> 8) & 0x1FU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x3509U, (uint16_t)(gain_reg & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_REAR_TELE) {
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0204U, gain_reg, 2U);
    }
    return CCI2_ERR_BAD_ARG;
}

uint32_t qcom_cam_sensor_start_stream(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint32_t *out_ok, uint32_t *out_first_err)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return CCI2_ERR_BAD_ARG;
    if (out_ok) *out_ok = 0U;
    if (out_first_err) *out_first_err = 0U;

    uint32_t first_err = 0U;
    if (id == QCOM_CAM_REAR_MAIN) {
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiImx800InitRegs,
                        (uint32_t)(sizeof(kFuxiImx800InitRegs) / sizeof(kFuxiImx800InitRegs[0])), out_ok);
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiImx800ModeRegs,
                        (uint32_t)(sizeof(kFuxiImx800ModeRegs) / sizeof(kFuxiImx800ModeRegs[0])), out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, 0x0600U);
        (void)qcom_cam_sensor_set_gain(ops, id, 0x3000U);
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_FRONT) {
        wake_aon_core(ops, d);
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cInitRegs,
                        (uint32_t)(sizeof(kFuxiOv32cInitRegs) / sizeof(kFuxiOv32cInitRegs[0])), out_ok);
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cModeRegs,
                        (uint32_t)(sizeof(kFuxiOv32cModeRegs) / sizeof(kFuxiOv32cModeRegs[0])), out_ok);
        if (first_err == 0U) first_err = e2;

        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_REAR_ULTRA) {
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0103U, 0x0001U, 1U);
        sensor_msleep(ops, 5U);
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiOv13b10InitRegs + 1U,
                        (uint32_t)(sizeof(kFuxiOv13b10InitRegs) / sizeof(kFuxiOv13b10InitRegs[0])) - 1U, out_ok);
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv13b10ModeRegs,
                        (uint32_t)(sizeof(kFuxiOv13b10ModeRegs) / sizeof(kFuxiOv13b10ModeRegs[0])), out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, 0x0600U);
        (void)qcom_cam_sensor_set_gain(ops, id, 0x0400U);
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_REAR_TELE) {
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs, 4U, out_ok);
        sensor_msleep(ops, 5U);
        const uint32_t e1 = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs + 4U,
                        (uint32_t)(sizeof(kFuxiS5k3k1InitRegs) / sizeof(kFuxiS5k3k1InitRegs[0])) - 4U, out_ok);
        if (first_err == 0U) first_err = e1;
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1ModeRegs,
                        (uint32_t)(sizeof(kFuxiS5k3k1ModeRegs) / sizeof(kFuxiS5k3k1ModeRegs[0])), out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, 0x0600U);
        (void)qcom_cam_sensor_set_gain(ops, id, 0x0080U);
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0100U, 2U);
        if (first_err == 0U) first_err = es;
    } else {
        return CCI2_ERR_BAD_ARG;
    }

    if (out_first_err) *out_first_err = first_err;
    return first_err;
}

void qcom_cam_sensor_stop_stream(const QcomCamOps *ops, QcomCamSensorId id)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return;

    if (id == QCOM_CAM_REAR_TELE) {
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0100U, 0x0000U, 2U);
    } else {
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0100U, 0x0000U, 1U);
    }
}
