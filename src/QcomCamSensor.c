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
        .csid_region       = QCOM_CAM_REG_CSID0,
        .vfe_region        = QCOM_CAM_REG_VFE0,
        .csid_is_lite      = 0U,
        .csid_hw_idx       = 0U,
        .vfe_is_lite       = 0U,
        .rdi0_wm           = 23U,
        .rdi1_wm           = 24U,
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
        .chip_id_mask      = 0xFF00U,
        .min_exposure_lines = 8U,
        .exposure_margin    = 48U,
        .csid_spi          = SM8550_CAM_SPI_CSID0,
        .vfe_spi           = SM8550_CAM_SPI_VFE0,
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
        .csid_is_lite      = 1U,
        .csid_hw_idx       = 1U,
        .vfe_is_lite       = 1U,
        .rdi0_wm           = 0U,
        .rdi1_wm           = 1U,
        .is_cphy           = 0U,
        .csi_lanes         = 4,
        .lane_pos          = { 0, 1, 2, 3 },
        .lane_assign       = 0x3210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_FRONT,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 843200000ULL,
        .raw_width         = OV32C_RAW_WIDTH,
        .raw_height        = OV32C_RAW_HEIGHT,
        .raw_stride        = OV32C_RAW_STRIDE,
        .raw_bytes         = OV32C_RAW_BYTES,
        .bayer_fmt         = QCOM_CAM_BAYER_BGGR,
        .chip_id_reg       = 0x300AU,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 3U,
        .expected_chip_id  = 0x563243U,
        .chip_id_mask      = 0xFFFFFFU,
        .min_exposure_lines = 4U,
        .exposure_margin    = 12U,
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
        .csid_is_lite      = 1U,
        .csid_hw_idx       = 0U,
        .vfe_is_lite       = 1U,
        .rdi0_wm           = 0U,
        .rdi1_wm           = 1U,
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
        .chip_id_mask      = 0xFFFFFFU,
        .min_exposure_lines = 4U,
        .exposure_margin    = 8U,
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
        .csid_region       = QCOM_CAM_REG_CSID1,
        .vfe_region        = QCOM_CAM_REG_VFE1,
        .csid_is_lite      = 0U,
        .csid_hw_idx       = 1U,
        .vfe_is_lite       = 0U,
        .rdi0_wm           = 23U,
        .rdi1_wm           = 24U,
        .is_cphy           = 0U,
        .csi_lanes         = 4,
        .lane_pos          = { 0, 1, 2, 3 },
        .lane_assign       = 0x3210U,
        .reset_gpio        = FUXI_CAM_GPIO_RST_TELE,
        .mclk_hz           = 19200000U,
        .link_freq_hz      = 748800000ULL,
        .raw_width         = S5K3K1_RAW_WIDTH,
        .raw_height        = S5K3K1_RAW_HEIGHT,
        .raw_stride        = S5K3K1_RAW_STRIDE,
        .raw_bytes         = S5K3K1_RAW_BYTES,
        /* colorFilterArrangement 2 in all modes of com.qti.sensormodule.fuxi_semco_s5k3k1_tele, 0 (BGGR) for the
         * IMX800 and OV13B10; camera.qcom.so 0x815150 maps 2 to IFE pattern 1 */
        .bayer_fmt         = QCOM_CAM_BAYER_GRBG,
        .chip_id_reg       = 0x0000U,
        .chip_id_reg_bytes = 2U,
        .chip_id_val_bytes = 2U,
        .expected_chip_id  = 0x30B1U,
        .chip_id_mask      = 0xFFFFU,
        .min_exposure_lines = 4U,
        .exposure_margin    = 12U,
        .csid_spi          = SM8550_CAM_SPI_CSID1,
        .vfe_spi           = SM8550_CAM_SPI_VFE1,
        .csiphy_spi        = SM8550_CAM_SPI_CSIPHY1,
    },
};

/* Backward-compatible core mode matrix (0..3) across all 4 sensors, grounded in OS3.0.310.0 */
static const QcomCamSensorModeDesc kFuxiCoreModes[QCOM_CAM_SENSOR_COUNT][QCOM_CAM_CORE_MODE_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: Sony IMX800 (3-trio C-PHY, settle_cnt = 30, roll = 90) */
    {
        { QCOM_CAM_MODE_VIDEO_16_9_30, IMX800_RAW_WIDTH,     IMX800_RAW_HEIGHT,     IMX800_RAW_STRIDE,     IMX800_RAW_BYTES,      9776U, 7484U, 30U, 30U, 2U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U, 4384U,  616U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U }, 2899200000ULL, 2195199999ULL, 1988020000ULL },
        { QCOM_CAM_MODE_VIDEO_16_9_60, IMX800_RAW_WIDTH,     IMX800_RAW_HEIGHT,     IMX800_RAW_STRIDE,     IMX800_RAW_BYTES,      9776U, 3742U, 60U, 30U, 3U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U, 4384U,  616U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U }, 2899200000ULL, 2194907520ULL, 1988020000ULL },
        { QCOM_CAM_MODE_STILL_4_3_30,  IMX800_4X3_RAW_WIDTH, IMX800_4X3_RAW_HEIGHT, IMX800_4X3_RAW_STRIDE, IMX800_4X3_RAW_BYTES,  9776U, 7484U, 30U, 30U, 1U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U, 4096U,  768U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U }, 2899200000ULL, 2195199999ULL, 1988020000ULL },
        { QCOM_CAM_MODE_VIDEO_4K_30,   IMX800_RAW_WIDTH,     IMX800_RAW_HEIGHT,     IMX800_RAW_STRIDE,     IMX800_RAW_BYTES,      9776U, 7484U, 30U, 30U, 2U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U, 4384U,  616U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U }, 2899200000ULL, 2195199999ULL, 1988020000ULL },
    },
    /* QCOM_CAM_FRONT: OmniVision OV32C (4-lane D-PHY, 843.2 MHz DDR / opClk 674.56 MHz, roll = 270, mirror = 1) */
    {
        { QCOM_CAM_MODE_VIDEO_16_9_30, OV32C_RAW_WIDTH,      OV32C_RAW_HEIGHT,      OV32C_RAW_STRIDE,      OV32C_RAW_BYTES,       1224U, 2614U, 30U, 25U, 2U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U, 270U, 1U, 2U, 2U, 0U, { 0U, 0U },  843200000ULL,   95986080ULL,  674560000ULL },
        { QCOM_CAM_MODE_VIDEO_16_9_60, OV32C_720P_RAW_WIDTH, OV32C_720P_RAW_HEIGHT, OV32C_720P_RAW_STRIDE, OV32C_720P_RAW_BYTES,  1224U, 1304U, 60U, 25U, 3U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U, 270U, 1U, 4U, 4U, 0U, { 0U, 0U },  843200000ULL,   96084979ULL,  674560000ULL },
        { QCOM_CAM_MODE_STILL_4_3_30,  OV32C_4X3_RAW_WIDTH,  OV32C_4X3_RAW_HEIGHT,  OV32C_4X3_RAW_STRIDE,  OV32C_4X3_RAW_BYTES,   1224U, 2614U, 30U, 25U, 1U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U, 270U, 1U, 2U, 2U, 0U, { 0U, 0U },  843200000ULL,   95986080ULL,  674560000ULL },
        { QCOM_CAM_MODE_VIDEO_4K_30,   OV32C_RAW_WIDTH,      OV32C_RAW_HEIGHT,      OV32C_RAW_STRIDE,      OV32C_RAW_BYTES,       1224U, 2614U, 30U, 25U, 2U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U, 270U, 1U, 2U, 2U, 0U, { 0U, 0U },  843200000ULL,   95986080ULL,  674560000ULL },
    },
    /* QCOM_CAM_REAR_ULTRA: OmniVision OV13B10 (4-lane D-PHY, settle_cnt = 28 bin / 26 full, roll = 90) */
    {
        { QCOM_CAM_MODE_VIDEO_16_9_30, OV13B10_RAW_WIDTH,     OV13B10_RAW_HEIGHT,     OV13B10_RAW_STRIDE,     OV13B10_RAW_BYTES,     1176U, 1587U, 60U, 28U, 2U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U },  281600000ULL,  111997383ULL,  225280000ULL },
        { QCOM_CAM_MODE_VIDEO_16_9_60, OV13B10_RAW_WIDTH,     OV13B10_RAW_HEIGHT,     OV13B10_RAW_STRIDE,     OV13B10_RAW_BYTES,     1176U, 1587U, 60U, 28U, 2U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U,  90U, 0U, 2U, 2U, 0U, { 0U, 0U },  281600000ULL,  111997383ULL,  225280000ULL },
        { QCOM_CAM_MODE_STILL_4_3_30,  OV13B10_12M_RAW_WIDTH, OV13B10_12M_RAW_HEIGHT, OV13B10_12M_RAW_STRIDE, OV13B10_12M_RAW_BYTES, 1176U, 3174U, 30U, 26U, 0U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  560000000ULL,  112000000ULL,  448000000ULL },
        { QCOM_CAM_MODE_VIDEO_4K_30,   OV13B10_4K_RAW_WIDTH,  OV13B10_4K_RAW_HEIGHT,  OV13B10_4K_RAW_STRIDE,  OV13B10_4K_RAW_BYTES,  1176U, 3174U, 30U, 26U, 1U, 0U, 1U, 0x2BU, 0U, 0x00U, 4U,    0U,    0U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  560000000ULL,  112000000ULL,  448000000ULL },
    },
    /* QCOM_CAM_REAR_TELE: Samsung S5K3K1 (4-lane D-PHY, 748.8 MHz DDR / opClk 599.04 MHz, PD VC1 0x2B, roll = 90) */
    {
        { QCOM_CAM_MODE_VIDEO_16_9_30, S5K3K1_RAW_WIDTH,     S5K3K1_RAW_HEIGHT,     S5K3K1_RAW_STRIDE,     S5K3K1_RAW_BYTES,      5896U, 4500U, 30U, 26U, 1U, 0U, 1U, 0x2BU, 1U, 0x2BU, 4U,  456U,  504U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  748800000ULL,  796799977ULL,  599040000ULL },
        { QCOM_CAM_MODE_VIDEO_16_9_60, S5K3K1_RAW_WIDTH,     S5K3K1_RAW_HEIGHT,     S5K3K1_RAW_STRIDE,     S5K3K1_RAW_BYTES,      5896U, 2250U, 60U, 26U, 2U, 0U, 1U, 0x2BU, 1U, 0x2BU, 4U,  456U,  504U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  748800000ULL,  796799990ULL,  599040000ULL },
        { QCOM_CAM_MODE_STILL_4_3_30,  S5K3K1_4X3_RAW_WIDTH, S5K3K1_4X3_RAW_HEIGHT, S5K3K1_4X3_RAW_STRIDE, S5K3K1_4X3_RAW_BYTES,  5896U, 4500U, 30U, 26U, 0U, 0U, 1U, 0x2BU, 1U, 0x2BU, 4U,  456U,  680U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  748800000ULL,  796799977ULL,  599040000ULL },
        { QCOM_CAM_MODE_VIDEO_4K_30,   S5K3K1_RAW_WIDTH,     S5K3K1_RAW_HEIGHT,     S5K3K1_RAW_STRIDE,     S5K3K1_RAW_BYTES,      5896U, 4500U, 30U, 26U, 1U, 0U, 1U, 0x2BU, 1U, 0x2BU, 4U,  456U,  504U,  90U, 0U, 1U, 1U, 0U, { 0U, 0U },  748800000ULL,  796799977ULL,  599040000ULL },
    },
};

/* Official FLL-extended IMX800 modes (8K24 via M05 FLL=7605, 1080p120/240 via M04 FLL=5216/2608) */
static const QcomCamSensorModeDesc kFuxiImx800FllModes[3] QCOM_CAM_RO_DATA = {
    /* [0] 8K24: M05 (7680x4320) with FLL extended 6084 -> 7605 */
    { QCOM_CAM_MODE_VIDEO_8K_24,     IMX800_8K_RAW_WIDTH, IMX800_8K_RAW_HEIGHT, IMX800_8K_RAW_STRIDE, IMX800_8K_RAW_BYTES, 11536U, 7605U,  24U, 30U, 5U, 1U, 1U, 0x2BU, 0U, 0x30U, 3U, 3840U, 2160U, 90U, 0U, 1U, 1U, 0U, { 0U, 0U }, 2899200000ULL, 2105550720ULL, 1988020000ULL },
    /* [1] 1080p120: M04 (1920x1080) with FLL extended 1304 -> 5216 */
    { QCOM_CAM_MODE_VIDEO_1080P_120, 1920U,               1080U,                2400U,                2592000U,             3504U, 5216U, 120U, 30U, 4U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U,  480U,  264U, 90U, 0U, 4U, 4U, 0U, { 0U, 0U }, 2899200000ULL, 2193223680ULL, 1988020000ULL },
    /* [2] 1080p240: M04 (1920x1080) with FLL extended 1304 -> 2608 */
    { QCOM_CAM_MODE_VIDEO_1080P_240, 1920U,               1080U,                2400U,                2592000U,             3504U, 2608U, 240U, 30U, 4U, 0U, 1U, 0x2BU, 0U, 0x30U, 3U,  480U,  264U, 90U, 0U, 4U, 4U, 0U, { 0U, 0U }, 2899200000ULL, 2193223680ULL, 1988020000ULL },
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
    /* Exact live Xiaomi 13 CSIPHY2 C-PHY start sequence (mmio_trace_imx800_dual.txt L6428..L6550):
     *   CMN_CTRL_0 = 0x01 -> CMN_CTRL_5 = 0x2A -> 109 trio regs -> IRQ masks -> CMN_CTRL_0 = 0x0E */
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(0U), 0x01U);
    sensor_uwait(ops, 2U);
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(5U), 0x2AU);
    const uint32_t count = (uint32_t)(sizeof(kFuxiImx800CphyRegs) / sizeof(kFuxiImx800CphyRegs[0]));
    for (uint32_t i = 0U; i < count; i++) {
        ops->wr32(ops->ctx, region, kFuxiImx800CphyRegs[i].addr, (uint32_t)kFuxiImx800CphyRegs[i].val);
        if (kFuxiImx800CphyRegs[i].delay_us) {
            sensor_uwait(ops, kFuxiImx800CphyRegs[i].delay_us);
        }
    }
    ops->wr32(ops->ctx, region, CSIPHY_SM8550_CMN_CTRL(0U), 0x0EU);
    sensor_msleep(ops, 4U);
}

const QcomCamSensorDesc *qcom_cam_sensor_desc(QcomCamSensorId id)
{
    if ((unsigned)id >= (unsigned)QCOM_CAM_SENSOR_COUNT) return NULL;
    return &kFuxiSensors[id];
}

typedef struct PdModeMeta {
    uint8_t  layout;
    uint8_t  use_otp_ext;
    uint8_t  cal_type;
    int16_t  offset_q8;
    uint16_t crop_x;
    uint16_t crop_y;
    uint16_t full_w;
    uint16_t full_h;
    uint16_t active_w;
    uint16_t active_h;
} PdModeMeta;

static const PdModeMeta kImx800PdMeta[FUXI_IMX800_OFFICIAL_MODE_COUNT] QCOM_CAM_RO_DATA = {
    /* M00 50MP */        { QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2, 0U, 2U,    0,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
    /* M01 12MP 4:3 */    { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     0U, 1U,   20,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
    /* M02 16:9 30 */     { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     1U, 1U,   20,    0U,    0U, 8768U, 4928U, 8768U, 4928U },
    /* M03 16:9 60 */     { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     1U, 1U,   20,    0U,    0U, 8768U, 4928U, 8768U, 4928U },
    /* M04 480fps */      { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     0U, 0U,  -77,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
    /* M05 8K 30 */       { QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2, 1U, 2U,   84,  544U,  304U, 8768U, 4928U, 7680U, 4320U },
    /* M06 2x ISZ */      { QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2, 0U, 2U,  115, 2048U, 1536U, 8192U, 6144U, 4096U, 3072U },
    /* M07 1920x1440 */   { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     0U, 1U,   20, 1088U,  816U, 8192U, 6144U, 3840U, 2880U },
    /* M08 2exp SHDR43 */ { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     0U, 1U,   20,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
    /* M09 2exp SHDR16 */ { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     1U, 1U,   20,    0U,    0U, 8768U, 4928U, 8768U, 4928U },
    /* M10 3exp DAG43 */  { QCOM_CAM_PD_LAYOUT_NONE,           0U, 0U,    0,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
    /* M11 3exp DAG16 */  { QCOM_CAM_PD_LAYOUT_NONE,           0U, 0U,    0,    0U,    0U, 8768U, 4928U, 8768U, 4928U },
    /* M12 1exp SHDR16 */ { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     1U, 1U,   20,    0U,    0U, 8768U, 4928U, 8768U, 4928U },
    /* M13 960fps */      { QCOM_CAM_PD_LAYOUT_IMX800_2X1,     0U, 0U,  -77,    0U,    0U, 8192U, 6144U, 8192U, 6144U },
};

static const PdModeMeta kS5k3k1PdMeta[FUXI_S5K3K1_OFFICIAL_MODE_COUNT] QCOM_CAM_RO_DATA = {
    /* M00 4:3 3648x2736 */ { QCOM_CAM_PD_LAYOUT_S5K3K1_1X8, 0U, 0U, 46,   0U,   0U, 3648U, 2736U, 3648U, 2736U },
    /* M01 16:9 30fps */    { QCOM_CAM_PD_LAYOUT_S5K3K1_1X8, 0U, 0U, 46,   0U, 342U, 3648U, 2736U, 3648U, 2052U },
    /* M02 16:9 60fps */    { QCOM_CAM_PD_LAYOUT_S5K3K1_1X8, 0U, 0U, 46,   0U, 342U, 3648U, 2736U, 3648U, 2052U },
    /* M03 3264x2448 */     { QCOM_CAM_PD_LAYOUT_S5K3K1_1X8, 0U, 0U, 46, 192U, 144U, 3648U, 2736U, 3264U, 2448U },
};

int qcom_cam_sensor_mode_pd_info(QcomCamSensorId id, const QcomCamSensorModeDesc *m,
                                 QcomCamPdModeInfo *out)
{
    if (!out) return 0;
    for (size_t i = 0U; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0U;
    if (!m || m->pd_dt == 0U || m->pd_width == 0U || m->pd_height == 0U) return 0;

    const PdModeMeta *pm = NULL;
    if (id == QCOM_CAM_REAR_MAIN && m->official_mode_idx < FUXI_IMX800_OFFICIAL_MODE_COUNT) {
        pm = &kImx800PdMeta[m->official_mode_idx];
    } else if (id == QCOM_CAM_REAR_TELE && m->official_mode_idx < FUXI_S5K3K1_OFFICIAL_MODE_COUNT) {
        pm = &kS5k3k1PdMeta[m->official_mode_idx];
    } else {
        return 0;
    }
    if (pm->layout == QCOM_CAM_PD_LAYOUT_NONE) return 0;

    const uint32_t raw_row = (((uint32_t)m->pd_width + 3U) / 4U) * 5U;
    const uint32_t stride  = (raw_row + 15U) & ~15U;
    out->pd_enabled     = 1U;
    out->pd_vc          = m->pd_vc;
    out->pd_dt          = m->pd_dt;
    out->pd_layout      = (QcomCamPdLayout)pm->layout;
    out->pd_width       = m->pd_width;
    out->pd_height      = m->pd_height;
    out->pd_stride      = stride;
    out->pd_bytes       = stride * (uint32_t)m->pd_height;
    out->pd_use_otp_ext = pm->use_otp_ext;
    out->cal_type       = pm->cal_type;
    out->pd_offset_q8   = pm->offset_q8;
    out->crop_x         = pm->crop_x;
    out->crop_y         = pm->crop_y;
    out->full_width     = pm->full_w;
    out->full_height    = pm->full_h;
    out->active_width   = pm->active_w;
    out->active_height  = pm->active_h;
    return 1;
}

int qcom_cam_sensor_mode_is_still(QcomCamModeId mode)
{
    return (mode == QCOM_CAM_MODE_STILL_4_3_30 ||
            mode == QCOM_CAM_MODE_STILL_FULL_RES ||
            mode == QCOM_CAM_MODE_STILL_2X_ISZ ||
            mode == QCOM_CAM_MODE_STILL_SHDR_2EXP ||
            mode == QCOM_CAM_MODE_STILL_SHDR_3EXP) ? 1 : 0;
}

uint32_t qcom_cam_sensor_official_mode_count(QcomCamSensorId id)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:  return FUXI_IMX800_OFFICIAL_MODE_COUNT;
    case QCOM_CAM_FRONT:      return FUXI_OV32C_OFFICIAL_MODE_COUNT;
    case QCOM_CAM_REAR_ULTRA: return FUXI_OV13B10_OFFICIAL_MODE_COUNT;
    case QCOM_CAM_REAR_TELE:  return FUXI_S5K3K1_OFFICIAL_MODE_COUNT;
    default:                  return 0U;
    }
}

const QcomCamSensorModeDesc *qcom_cam_sensor_official_mode_desc(QcomCamSensorId id, uint32_t official_idx)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:
        return (official_idx < FUXI_IMX800_OFFICIAL_MODE_COUNT) ? &kFuxiImx800OfficialModes[official_idx] : NULL;
    case QCOM_CAM_FRONT:
        return (official_idx < FUXI_OV32C_OFFICIAL_MODE_COUNT) ? &kFuxiOv32cOfficialModes[official_idx] : NULL;
    case QCOM_CAM_REAR_ULTRA:
        return (official_idx < FUXI_OV13B10_OFFICIAL_MODE_COUNT) ? &kFuxiOv13b10OfficialModes[official_idx] : NULL;
    case QCOM_CAM_REAR_TELE:
        return (official_idx < FUXI_S5K3K1_OFFICIAL_MODE_COUNT) ? &kFuxiS5k3k1OfficialModes[official_idx] : NULL;
    default:
        return NULL;
    }
}

const QcomCamSensorReg *qcom_cam_sensor_official_mode_delta_regs(QcomCamSensorId id, uint32_t official_idx,
                                                                 uint32_t *out_count)
{
    if (out_count) *out_count = 0U;
    switch (id) {
    case QCOM_CAM_REAR_MAIN:
        if (official_idx >= FUXI_IMX800_OFFICIAL_MODE_COUNT) return NULL;
        if (out_count) *out_count = kFuxiImx800DeltaSpans[official_idx].count;
        return &kFuxiImx800DeltaPool[kFuxiImx800DeltaSpans[official_idx].offset];
    case QCOM_CAM_FRONT:
        if (official_idx >= FUXI_OV32C_OFFICIAL_MODE_COUNT) return NULL;
        if (out_count) *out_count = kFuxiOv32cDeltaSpans[official_idx].count;
        return &kFuxiOv32cDeltaPool[kFuxiOv32cDeltaSpans[official_idx].offset];
    case QCOM_CAM_REAR_ULTRA:
        if (official_idx >= FUXI_OV13B10_OFFICIAL_MODE_COUNT) return NULL;
        if (out_count) *out_count = kFuxiOv13b10DeltaSpans[official_idx].count;
        return &kFuxiOv13b10DeltaPool[kFuxiOv13b10DeltaSpans[official_idx].offset];
    case QCOM_CAM_REAR_TELE:
        if (official_idx >= FUXI_S5K3K1_OFFICIAL_MODE_COUNT) return NULL;
        if (out_count) *out_count = kFuxiS5k3k1DeltaSpans[official_idx].count;
        return &kFuxiS5k3k1DeltaPool[kFuxiS5k3k1DeltaSpans[official_idx].offset];
    default:
        return NULL;
    }
}

const QcomCamSensorModeDesc *qcom_cam_sensor_mode_desc(QcomCamSensorId id, QcomCamModeId mode)
{
    if ((unsigned)id >= (unsigned)QCOM_CAM_SENSOR_COUNT ||
        (unsigned)mode >= (unsigned)QCOM_CAM_MODE_COUNT) {
        return NULL;
    }
    if ((unsigned)mode < (unsigned)QCOM_CAM_CORE_MODE_COUNT) {
        return &kFuxiCoreModes[id][mode];
    }
    if (id == QCOM_CAM_REAR_MAIN) {
        switch (mode) {
        case QCOM_CAM_MODE_STILL_FULL_RES:   return &kFuxiImx800OfficialModes[0];
        case QCOM_CAM_MODE_VIDEO_8K_30:      return &kFuxiImx800OfficialModes[5];
        case QCOM_CAM_MODE_VIDEO_8K_24:      return &kFuxiImx800FllModes[0];
        case QCOM_CAM_MODE_VIDEO_1080P_120:  return &kFuxiImx800FllModes[1];
        case QCOM_CAM_MODE_VIDEO_1080P_240:  return &kFuxiImx800FllModes[2];
        case QCOM_CAM_MODE_VIDEO_1080P_480:  return &kFuxiImx800OfficialModes[4];
        case QCOM_CAM_MODE_VIDEO_720P_960:   return &kFuxiImx800OfficialModes[13];
        case QCOM_CAM_MODE_STILL_2X_ISZ:     return &kFuxiImx800OfficialModes[6];
        case QCOM_CAM_MODE_VIDEO_4_3_BIN_30: return &kFuxiImx800OfficialModes[7];
        case QCOM_CAM_MODE_STILL_SHDR_2EXP:  return &kFuxiImx800OfficialModes[8];
        case QCOM_CAM_MODE_VIDEO_SHDR_2EXP:  return &kFuxiImx800OfficialModes[9];
        case QCOM_CAM_MODE_STILL_SHDR_3EXP:  return &kFuxiImx800OfficialModes[10];
        case QCOM_CAM_MODE_VIDEO_SHDR_3EXP:  return &kFuxiImx800OfficialModes[11];
        case QCOM_CAM_MODE_VIDEO_SHDR_1EXP:  return &kFuxiImx800OfficialModes[12];
        default:                             return NULL;
        }
    }
    if (id == QCOM_CAM_FRONT) {
        switch (mode) {
        case QCOM_CAM_MODE_STILL_FULL_RES:   return &kFuxiOv32cOfficialModes[0];
        case QCOM_CAM_MODE_VIDEO_4_3_BIN_30: return &kFuxiOv32cOfficialModes[1];
        case QCOM_CAM_MODE_VIDEO_720P_120:   return &kFuxiOv32cOfficialModes[3];
        case QCOM_CAM_MODE_VIDEO_AON_15:     return &kFuxiOv32cOfficialModes[4];
        default:                             return NULL;
        }
    }
    if (id == QCOM_CAM_REAR_ULTRA) {
        switch (mode) {
        case QCOM_CAM_MODE_STILL_FULL_RES:   return &kFuxiOv13b10OfficialModes[0];
        case QCOM_CAM_MODE_VIDEO_4_3_BIN_30: return &kFuxiOv13b10OfficialModes[3];
        default:                             return NULL;
        }
    }
    if (id == QCOM_CAM_REAR_TELE) {
        switch (mode) {
        case QCOM_CAM_MODE_STILL_FULL_RES:   return &kFuxiS5k3k1OfficialModes[0];
        case QCOM_CAM_MODE_VIDEO_4_3_BIN_30: return &kFuxiS5k3k1OfficialModes[3];
        default:                             return NULL;
        }
    }
    return NULL;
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
    const uint32_t mask = d->chip_id_mask ? d->chip_id_mask : 0xFFFFFFFFU;
    return ((qcom_cam_parse_be_id(raw_id, len) & mask) == (d->expected_chip_id & mask)) ? 0 : -2;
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
    const uint32_t mask = d->chip_id_mask ? d->chip_id_mask : 0xFFFFFFFFU;
    return ((got & mask) == (d->expected_chip_id & mask)) ? 0U : 0xDEAD1000U;
}

static uint32_t sensor_write_table_patched(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                           const QcomCamSensorReg *tbl, uint32_t count,
                                           const QcomCamSensorIdxPatch *patches, uint32_t patch_cnt,
                                           uint32_t *out_ok)
{
    if (!ops || !d || !tbl) return CCI2_ERR_BAD_ARG;
    uint32_t first_err = 0U;
    uint32_t pi = 0U;
    for (uint32_t i = 0U; i < count; i++) {
        uint16_t reg = tbl[i].reg;
        uint16_t val = tbl[i].val;
        uint8_t  nb  = tbl[i].nbytes;
        if (patches && pi < patch_cnt && patches[pi].index == i) {
            reg = patches[pi].reg;
            val = patches[pi].val;
            nb  = patches[pi].nbytes;
            pi++;
        }
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                              reg, val, nb);
        if (err == 0U) {
            if (out_ok) (*out_ok)++;
        } else {
            if (first_err == 0U) first_err = err;
            err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                         reg, val, nb);
            if (err == 0U && out_ok) (*out_ok)++;
        }
    }
    return first_err;
}

uint32_t qcom_cam_sensor_set_vts(const QcomCamOps *ops, QcomCamSensorId id, uint32_t frame_length_lines)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d || frame_length_lines < 64U) return CCI2_ERR_BAD_ARG;
    const uint16_t fll = (frame_length_lines > 0xFFFFU) ? 0xFFFFU : (uint16_t)frame_length_lines;

    if (id == QCOM_CAM_REAR_MAIN) {
        const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                    0x0340U, (uint16_t)((fll >> 8) & 0xFFU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0341U, (uint16_t)(fll & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_FRONT || id == QCOM_CAM_REAR_ULTRA) {
        const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                    0x380EU, (uint16_t)((fll >> 8) & 0xFFU), 1U);
        if (err) return err;
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x380FU, (uint16_t)(fll & 0xFFU), 1U);
    }
    if (id == QCOM_CAM_REAR_TELE) {
        return qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                      0x0340U, fll, 2U);
    }
    return CCI2_ERR_BAD_ARG;
}

static uint32_t sensor_write_table_addr(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                        uint8_t addr7, const QcomCamSensorReg *tbl,
                                        uint32_t count, uint32_t *out_ok)
{
    if (!ops || !d || (!tbl && count > 0U)) return CCI2_ERR_BAD_ARG;
    uint32_t first_err = 0U;
    for (uint32_t i = 0; i < count; i++) {
        uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, addr7,
                                              tbl[i].reg, tbl[i].val, tbl[i].nbytes);
        if (err == 0U) {
            if (out_ok) (*out_ok)++;
        } else {
            if (first_err == 0U) first_err = err;
            err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, addr7,
                                         tbl[i].reg, tbl[i].val, tbl[i].nbytes);
            if (err == 0U && out_ok) (*out_ok)++;
        }
    }
    return first_err;
}

uint32_t qcom_cam_sensor_write_table(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                     const QcomCamSensorReg *tbl, uint32_t count, uint32_t *out_ok)
{
    if (!d) return CCI2_ERR_BAD_ARG;
    return sensor_write_table_addr(ops, d, d->i2c_addr7, tbl, count, out_ok);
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
        /* Every exposure update of the captured ov32c packets writes both exposures with the same lines */
        const uint32_t clamped = (lines > 0xFFFFFFU) ? 0xFFFFFFU : lines;
        for (uint16_t base = 0x3500U; base <= 0x3540U; base = (uint16_t)(base + 0x40U)) {
            for (uint16_t k = 0U; k < 3U; k++) {
                const uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, (uint16_t)(base + k),
                                                            (uint16_t)((clamped >> (16U - 8U * k)) & 0xFFU), 1U);
                if (err) return err;
            }
        }
        return 0U;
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
        for (uint16_t base = 0x3508U; base <= 0x3548U; base = (uint16_t)(base + 0x40U)) {
            uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                  base, (uint16_t)((gain_reg >> 8) & 0x1FU), 1U);
            if (err) return err;
            err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                         (uint16_t)(base + 1U), (uint16_t)(gain_reg & 0xFFU), 1U);
            if (err) return err;
        }
        return 0U;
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

/* groupHoldOn / groupHoldOff of the official com.qti.sensormodule.fuxi_*.bin, one byte each. */
typedef struct SensorGroupHold {
    uint16_t reg;
    uint8_t  on;
    uint8_t  off[2];
    uint8_t  off_count;
} SensorGroupHold;

static SensorGroupHold sensor_group_hold(QcomCamSensorId id)
{
    const SensorGroupHold smia  = { 0x0104U, 0x01U, { 0x00U, 0x00U }, 1U }; /* IMX800, S5K3K1 */
    const SensorGroupHold ov13b = { 0x3208U, 0x00U, { 0x10U, 0xA0U }, 2U };
    const SensorGroupHold ov32c = { 0x3208U, 0x03U, { 0x13U, 0xA3U }, 2U };
    if (id == QCOM_CAM_FRONT)      return ov32c;
    if (id == QCOM_CAM_REAR_ULTRA) return ov13b;
    return smia;
}

uint32_t qcom_cam_sensor_set_exposure_gain(const QcomCamOps *ops, QcomCamSensorId id,
                                           const QcomCamSensorModeDesc *m,
                                           uint32_t lines, uint32_t gain_q8)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d) return CCI2_ERR_BAD_ARG;
    const uint16_t gain_reg = qcom_cam_sensor_gain_q8_to_reg(id, m, gain_q8);
    const SensorGroupHold gh = sensor_group_hold(id);

    uint32_t err = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                          gh.reg, gh.on, 1U);
    const uint32_t ee = qcom_cam_sensor_set_exposure(ops, id, lines);
    if (err == 0U) err = ee;
    const uint32_t eg = qcom_cam_sensor_set_gain(ops, id, gain_reg);
    if (err == 0U) err = eg;
    /* A hold left set blocks every later exposure/gain update, so retry the release. */
    for (uint32_t k = 0U; k < gh.off_count; k++) {
        uint32_t er = 0U;
        for (uint32_t i = 0U; i < 3U; i++) {
            er = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                        gh.reg, gh.off[k], 1U);
            if (er == 0U) break;
        }
        if (err == 0U) err = er;
    }
    return err;
}

uint32_t qcom_cam_sensor_read_temperature(const QcomCamOps *ops, QcomCamSensorId id, int32_t *out_c)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!ops || !d || !out_c) return CCI2_ERR_BAD_ARG;
    if (id == QCOM_CAM_REAR_TELE) {
        /* temperatureReadInfo of com.qti.sensormodule.fuxi_semco_s5k3k1_tele.bin: 2 bytes from 0x0020. Decoding of
         * com.qti.sensor.fuxi_semco_s5k3k1_tele.so (0x4850): signed 8.8 degrees, rounded, 0x8000 is no value. */
        uint8_t raw[2] = { 0U, 0U };
        const uint32_t rc = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0020U, 2U, raw, 2U);
        if (rc) return rc;
        const int32_t t = (int16_t)(uint16_t)(((uint32_t)raw[0] << 8) | raw[1]);
        if (t == -32768) return CCI2_ERR_BAD_ARG;
        *out_c = (t + ((t >= 0) ? 128 : -128)) / 256;
        return 0U;
    }
    if (id != QCOM_CAM_REAR_MAIN) return CCI2_ERR_BAD_ARG;
    /* TEMP_SEN_CTL (0x0138) is enabled by the init table. TEMP_SEN_OUT decoding is the one in
     * com.qti.sensor.fuxi_semco_imx800_wide.so (0x5d80) and manual Table 8-1. */
    uint8_t v = 0U;
    const uint32_t err = qcom_cam_cci_read_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                               0x013AU, 2U, &v, 1U);
    if (err) return err;
    if (v == 0x80U)                      *out_c = 0;
    else if (v >= 0x81U && v <= 0xECU)   *out_c = -20;
    else if (v >= 0x55U && v <= 0x7FU)   *out_c = 85;
    else                                 *out_c = (int32_t)(int8_t)v;
    return 0U;
}

/* =========================================================================
 * Official Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM Analog Gain Register Formulas
 * Verified 1:1 from com.qti.sensor.fuxi_*.so RealToRegisterGain disassembly:
 *   - IMX800  : reg = 16384 - base/gain, multiple of 4 (manual Table 5-31), at most 0x3F00.
 *               base = 16384 in full resolution (modes 0/5/6, 1x..16x); in binned modes 1..4 and
 *               7..12 the library scales gain by 1.42892 (16384/11466), so base = 11466 and 1x is
 *               code 4916, the binned minimum of manual Table 5-30
 *   - OV32C   : reg = gain_q8 quantized per band (2/4/8/16), [0x0100..0x0FF0]
 *   - OV13B10 : reg = gain_q8 quantized per band (16/32/64/128), [0x0100..0x0F80]
 *   - S5K3K1  : reg = gain * 32 (gain_q8 >> 3), [0x0020..0x0200] (1x..16x)
 * ========================================================================= */

uint32_t qcom_cam_sensor_max_gain_q8(QcomCamSensorId id)
{
    switch (id) {
    case QCOM_CAM_REAR_MAIN:  return 16384U; /* 64.0x (0x3F00 -> 16384/(16384-16128)) */
    case QCOM_CAM_FRONT:      return 4080U;  /* 15.9375x (0x0FF0) */
    case QCOM_CAM_REAR_ULTRA: return 3968U;  /* 15.5x (0x0F80) */
    case QCOM_CAM_REAR_TELE:  return 4096U;  /* 16.0x (0x0200) */
    default:                  return 256U;
    }
}

/* Numerator of the IMX800 gain formula (see above). Official mode 13 has no scaling. */
static uint32_t imx800_gain_base(const QcomCamSensorModeDesc *m)
{
    return (m && m->binning_h > 1U && m->official_mode_idx <= 12U) ? 11466U : 16384U;
}

void qcom_cam_sensor_ae_limits(QcomCamSensorId id, const QcomCamSensorModeDesc *m,
                               QcomCamSensorAeLimits *out)
{
    if (!out) return;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    out->min_lines   = (d && d->min_exposure_lines) ? d->min_exposure_lines : 4U;
    out->line_step   = 1U;
    out->min_gain_q8 = 256U;
    out->max_gain_q8 = qcom_cam_sensor_max_gain_q8(id);
    if (id == QCOM_CAM_FRONT) out->max_gain_q8 = 4070U; /* sensormodule maxAnalogGain 15.9 */
    if (id != QCOM_CAM_REAR_MAIN || !m) return;

    /* Exposure lines: manual Table 5-27, same rule as the official library (0x5e90).
     * Analog gain: manual Table 5-30, same range as the official library (0x3fc0..0x4004). */
    if (m->binning_h <= 1U) {
        /* Full resolution: 0..15360 (1x..16x) */
        out->min_lines   = 15U;
        out->max_gain_q8 = 4096U;
        return;
    }
    out->max_gain_q8 = imx800_gain_base(m);     /* Largest gain at code 16128 (base / 256) */
    if (imx800_gain_base(m) == 16384U) {
        out->min_gain_q8 = 366U;                /* Code 4916 without the 1.42892 scaling */
    }
    if (m->binning_h == 2U && m->hdr_exp_count <= 1U) {
        out->min_lines = 6U;                    /* 2x2 adjacent pixel binning */
        out->line_step = 2U;
    } else {
        out->min_lines = 8U;                    /* V2H2 and DOL variants */
        out->line_step = 4U;
    }
}

uint16_t qcom_cam_sensor_gain_q8_to_reg(QcomCamSensorId id, const QcomCamSensorModeDesc *m, uint32_t gain_q8)
{
    if (gain_q8 < 256U) gain_q8 = 256U;
    const uint32_t max_q8 = qcom_cam_sensor_max_gain_q8(id);
    if (gain_q8 > max_q8) gain_q8 = max_q8;

    if (id == QCOM_CAM_REAR_MAIN) {
        /* Rounded towards lower gain; gain_reg_to_q8 rounds up so the pair is idempotent. */
        const uint32_t denom = ((imx800_gain_base(m) * 256U + gain_q8 - 1U) / gain_q8 + 3U) & ~3U;
        uint32_t reg = (denom < 16384U) ? (16384U - denom) : 0U;
        if (reg > 0x3F00U) reg = 0x3F00U;
        return (uint16_t)reg;
    }
    if (id == QCOM_CAM_FRONT) {
        /* OV32C band quantization: [1..2):/128, [2..4):/64, [4..8):/32, [8..15.9375]:/16 */
        uint32_t q = gain_q8;
        if (q < 512U)       q &= ~1U;
        else if (q < 1024U) q &= ~3U;
        else if (q < 2048U) q &= ~7U;
        else                q &= ~15U;
        if (q < 0x0100U) q = 0x0100U;
        if (q > 0x0FF0U) q = 0x0FF0U;
        return (uint16_t)q;
    }
    if (id == QCOM_CAM_REAR_ULTRA) {
        /* OV13B10 band quantization: [1..2):/16, [2..4):/8, [4..8):/4, [8..15.5]:/2 */
        uint32_t q = gain_q8;
        if (q < 512U)       q &= ~0x0FU;
        else if (q < 1024U) q &= ~0x1FU;
        else if (q < 2048U) q &= ~0x3FU;
        else                q &= ~0x7FU;
        if (q < 0x0100U) q = 0x0100U;
        if (q > 0x0F80U) q = 0x0F80U;
        return (uint16_t)q;
    }
    if (id == QCOM_CAM_REAR_TELE) {
        uint32_t reg = gain_q8 >> 3;
        if (reg < 0x0020U) reg = 0x0020U;
        if (reg > 0x0200U) reg = 0x0200U;
        return (uint16_t)reg;
    }
    return 0U;
}

uint32_t qcom_cam_sensor_gain_reg_to_q8(QcomCamSensorId id, const QcomCamSensorModeDesc *m, uint16_t gain_reg)
{
    if (id == QCOM_CAM_REAR_MAIN) {
        const uint32_t r = (gain_reg > 0x3F00U) ? 0x3F00U : (uint32_t)gain_reg;
        return (imx800_gain_base(m) * 256U + (16384U - r) - 1U) / (16384U - r);
    }
    if (id == QCOM_CAM_FRONT) {
        uint32_t r = (uint32_t)gain_reg;
        if (r < 0x0100U) r = 0x0100U;
        if (r > 0x0FF0U) r = 0x0FF0U;
        return r;
    }
    if (id == QCOM_CAM_REAR_ULTRA) {
        uint32_t r = (uint32_t)gain_reg;
        if (r < 0x0100U) r = 0x0100U;
        if (r > 0x0F80U) r = 0x0F80U;
        return r;
    }
    if (id == QCOM_CAM_REAR_TELE) {
        uint32_t r = (uint32_t)gain_reg;
        if (r < 0x0020U) r = 0x0020U;
        if (r > 0x0200U) r = 0x0200U;
        return r << 3;
    }
    return 256U;
}

static uint32_t sensor_startup_exposure_lines_fll(const QcomCamSensorDesc *d,
                                                  const QcomCamSensorModeDesc *m, uint32_t fll)
{
    QcomCamSensorAeLimits lim;
    qcom_cam_sensor_ae_limits(d->id, m, &lim);

    /* Default 10 ms (1x 50Hz mains half-cycle) exposure, strictly <= fll - exposure_margin */
    const uint32_t max_l = (fll > d->exposure_margin)
                               ? (fll - d->exposure_margin) : lim.min_lines;
    uint32_t lines = (fll * m->max_fps + 50U) / 100U;
    if (lines > max_l) lines = max_l;
    lines -= lines % lim.line_step;
    if (lines < lim.min_lines) lines = lim.min_lines;
    return lines;
}

static uint32_t sensor_startup_exposure_lines(const QcomCamSensorDesc *d, const QcomCamSensorModeDesc *m)
{
    return sensor_startup_exposure_lines_fll(d, m, m->frame_length_lines);
}

static uint32_t sensor_upload_burst_9(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                      uint16_t base_reg, const uint8_t *data, uint32_t len,
                                      uint32_t *out_bursts)
{
    /* 2B BE reg_addr + 9B payload = 11B <= SM8550 CCI2 max single-command write (11B) */
    uint8_t pkt[11];
    uint32_t bursts = 0U;
    for (uint32_t off = 0U; off < len; ) {
        const uint32_t rem   = len - off;
        const uint32_t chunk = (rem >= 9U) ? 9U : rem;
        const uint16_t reg   = (uint16_t)(base_reg + off);
        pkt[0] = (uint8_t)(reg >> 8);
        pkt[1] = (uint8_t)(reg & 0xFFU);
        for (uint32_t k = 0U; k < chunk; k++) pkt[2U + k] = data[off + k];
        const uint32_t err = qcom_cam_cci_write(ops, d->cci_region, d->cci_master,
                                                d->i2c_addr7, pkt, 2U + chunk);
        if (err != 0U) {
            if (out_bursts) *out_bursts += bursts;
            return err;
        }
        bursts++;
        off += chunk;
    }
    if (out_bursts) *out_bursts += bursts;
    return 0U;
}

uint32_t qcom_cam_sensor_upload_spc_qsc(const QcomCamOps *ops, QcomCamSensorId id,
                                        const uint8_t *lrc_432, int lrc_valid,
                                        const uint8_t *qsc, int qsc_valid,
                                        uint32_t *out_bursts)
{
    if (out_bursts) *out_bursts = 0U;
    if (!ops) return CCI2_ERR_BAD_ARG;

    /* CRITICAL GUARD: S5K3K1 has SPCSettings.isAvailable = 0 (template offsets overlap leftGainMap!).
     * ONLY IMX800 supports sensor-side LRC/SPC (0x7E00) and QSC (0x1000) SRAM uploads. */
    if (id != QCOM_CAM_REAR_MAIN) {
        return 0U;
    }
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    if (!d) return CCI2_ERR_BAD_ARG;

    uint32_t bursts = 0U;
    if (lrc_valid && lrc_432) {
        const uint32_t err = sensor_upload_burst_9(ops, d, FUXI_IMX800_LRC_REG_BASE,
                                                   lrc_432, FUXI_IMX800_LRC_BYTES, &bursts);
        if (err != 0U) {
            if (out_bursts) *out_bursts = bursts;
            return err;
        }
    }
    if (qsc_valid && qsc) {
        const uint32_t err = sensor_upload_burst_9(ops, d, FUXI_IMX800_QSC_REG_BASE,
                                                   qsc, FUXI_IMX800_QSC_BYTES, &bursts);
        if (err != 0U) {
            if (out_bursts) *out_bursts = bursts;
            return err;
        }
    }
    if (out_bursts) *out_bursts = bursts;
    return 0U;
}

/* AON core to standby, initSettings, then the quad pixel calibration of the module, in the order of the captured packets */
static uint32_t ov32c_init(const QcomCamOps *ops, const QcomCamSensorDesc *d, const uint8_t *qsc, int qsc_valid,
                           uint32_t *out_ok)
{
    wake_aon_core(ops, d);
    uint32_t err = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cInitRegs,
                       (uint32_t)(sizeof(kFuxiOv32cInitRegs) / sizeof(kFuxiOv32cInitRegs[0])), out_ok);
    if (qsc_valid && qsc) {
        const uint32_t eq = sensor_upload_burst_9(ops, d, FUXI_OV32C_QSC_REG_BASE, qsc, FUXI_OV32C_QSC_BYTES, out_ok);
        if (err == 0U) err = eq;
    }
    return err;
}

static uint32_t sensor_start_official_mode_cal(const QcomCamOps *ops, QcomCamSensorId id,
                                               uint32_t official_idx, uint32_t vts_override,
                                               const uint8_t *lrc_432, int lrc_valid,
                                               const uint8_t *qsc, int qsc_valid,
                                               uint32_t *out_ok, uint32_t *out_first_err)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_official_mode_desc(id, official_idx);
    if (!ops || !d || !m) return CCI2_ERR_BAD_ARG;
    if (out_ok) *out_ok = 0U;
    if (out_first_err) *out_first_err = 0U;

    uint32_t delta_cnt = 0U;
    const QcomCamSensorReg *delta = qcom_cam_sensor_official_mode_delta_regs(id, official_idx, &delta_cnt);
    const uint32_t eff_fll = (vts_override >= 64U) ? vts_override : m->frame_length_lines;
    uint32_t first_err = 0U;

    if (id == QCOM_CAM_REAR_MAIN) {
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiImx800InitRegs,
                        (uint32_t)(sizeof(kFuxiImx800InitRegs) / sizeof(kFuxiImx800InitRegs[0])), out_ok);
        if ((lrc_valid && lrc_432) || (qsc_valid && qsc)) {
            const uint32_t ec = qcom_cam_sensor_upload_spc_qsc(ops, id, lrc_432, lrc_valid,
                                                               qsc, qsc_valid, NULL);
            if (first_err == 0U) first_err = ec;
        }
        /* Official M08..M12 SHDR/seamless modes have 133 base regs (omit trailing 0x0110/0x3086) */
        const uint32_t base_cnt = (official_idx >= 8U && official_idx <= 12U) ? 133U : 135U;
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiImx800OfficialM01Base, base_cnt, out_ok);
        if (first_err == 0U) first_err = e2;
        if (delta && delta_cnt > 0U) {
            const uint32_t e3 = qcom_cam_sensor_write_table(ops, d, delta, delta_cnt, out_ok);
            if (first_err == 0U) first_err = e3;
        }
        /* Dynamic VC registers for SHDR / seamless modes M08..M12 */
        if (official_idx >= 8U && official_idx <= 12U) {
            (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0110U, 0x00U, 1U);
            if (m->pd_dt != 0U) {
                (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x3086U, m->pd_vc, 1U);
            }
            if (m->hdr_exp_count >= 2U) {
                const uint16_t short_vc = (official_idx == 11U) ? 0x04U : 0x02U;
                (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x30A0U, short_vc, 1U);
            }
            if (m->hdr_exp_count >= 3U) {
                const uint16_t mid_vc = (official_idx == 11U) ? 0x02U : 0x01U;
                (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x30B8U, mid_vc, 1U);
            }
        }
        if (vts_override >= 64U) {
            const uint32_t ev = qcom_cam_sensor_set_vts(ops, id, vts_override);
            if (first_err == 0U) first_err = ev;
        }
        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines_fll(d, m, eff_fll));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        /* Official IMX800 streamOn: 0x0101=0x03 (H+V 180 deg flip -> BGGR), 0x0100=0x01 */
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0101U, 0x0003U, 1U);
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_FRONT) {
        if (m->is_aon_mode) {
            /* Official OV32C M04 AON mode: 816x612@15fps 1-lane RAW8 on AON slave 0x18 */
            (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->aon_i2c_addr7, 0x1000U, 0x00U, 1U);
            if (delta && delta_cnt > 0U) {
                first_err = sensor_write_table_addr(ops, d, d->aon_i2c_addr7, delta, delta_cnt, out_ok);
            }
            const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->aon_i2c_addr7,
                                                       0x1000U, 0x0001U, 1U);
            if (first_err == 0U) first_err = es;
        } else {
            first_err = ov32c_init(ops, d, qsc, qsc_valid, out_ok);
            const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cOfficialM01Base,
                            (uint32_t)(sizeof(kFuxiOv32cOfficialM01Base) / sizeof(kFuxiOv32cOfficialM01Base[0])), out_ok);
            if (first_err == 0U) first_err = e2;
            if (delta && delta_cnt > 0U) {
                const uint32_t e3 = qcom_cam_sensor_write_table(ops, d, delta, delta_cnt, out_ok);
                if (first_err == 0U) first_err = e3;
            }
            if (vts_override >= 64U) {
                const uint32_t ev = qcom_cam_sensor_set_vts(ops, id, vts_override);
                if (first_err == 0U) first_err = ev;
            }
            (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines_fll(d, m, eff_fll));
            (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
            const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                       0x0100U, 0x0001U, 1U);
            if (first_err == 0U) first_err = es;
        }
    } else if (id == QCOM_CAM_REAR_ULTRA) {
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0103U, 0x0001U, 1U);
        sensor_msleep(ops, 5U);
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiOv13b10InitRegs + 1U,
                        (uint32_t)(sizeof(kFuxiOv13b10InitRegs) / sizeof(kFuxiOv13b10InitRegs[0])) - 1U, out_ok);
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv13b10Mode4000x3000Regs,
                        (uint32_t)(sizeof(kFuxiOv13b10Mode4000x3000Regs) / sizeof(kFuxiOv13b10Mode4000x3000Regs[0])), out_ok);
        if (first_err == 0U) first_err = e2;
        if (delta && delta_cnt > 0U) {
            const uint32_t e3 = qcom_cam_sensor_write_table(ops, d, delta, delta_cnt, out_ok);
            if (first_err == 0U) first_err = e3;
        }
        if (vts_override >= 64U) {
            const uint32_t ev = qcom_cam_sensor_set_vts(ops, id, vts_override);
            if (first_err == 0U) first_err = ev;
        }
        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines_fll(d, m, eff_fll));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_REAR_TELE) {
        /* Mandatory 5 ms delay after init_regs[3] (0x6010 = 0x0001) per official S5K3K1 sensormodule */
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs, 4U, out_ok);
        sensor_msleep(ops, 5U);
        const uint32_t e1 = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs + 4U,
                        (uint32_t)(sizeof(kFuxiS5k3k1InitRegs) / sizeof(kFuxiS5k3k1InitRegs[0])) - 4U, out_ok);
        if (first_err == 0U) first_err = e1;
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1OfficialM00Base,
                        (uint32_t)(sizeof(kFuxiS5k3k1OfficialM00Base) / sizeof(kFuxiS5k3k1OfficialM00Base[0])), out_ok);
        if (first_err == 0U) first_err = e2;
        if (delta && delta_cnt > 0U) {
            const uint32_t e3 = qcom_cam_sensor_write_table(ops, d, delta, delta_cnt, out_ok);
            if (first_err == 0U) first_err = e3;
        }
        if (vts_override >= 64U) {
            const uint32_t ev = qcom_cam_sensor_set_vts(ops, id, vts_override);
            if (first_err == 0U) first_err = ev;
        }
        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines_fll(d, m, eff_fll));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        /* Official S5K3K1 streamOn: 0x0100=0x0100, 0x6028=0x4000 */
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0100U, 2U);
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x6028U, 0x4000U, 2U);
        if (first_err == 0U) first_err = es;
    } else {
        return CCI2_ERR_BAD_ARG;
    }

    if (out_first_err) *out_first_err = first_err;
    return first_err;
}

uint32_t qcom_cam_sensor_start_official_mode(const QcomCamOps *ops, QcomCamSensorId id,
                                             uint32_t official_idx, uint32_t vts_override,
                                             uint32_t *out_ok, uint32_t *out_first_err)
{
    return sensor_start_official_mode_cal(ops, id, official_idx, vts_override,
                                          NULL, 0, NULL, 0, out_ok, out_first_err);
}

uint32_t qcom_cam_sensor_start_stream_mode_cal(const QcomCamOps *ops, QcomCamSensorId id, QcomCamModeId mode,
                                               const uint8_t *lrc_432, int lrc_valid,
                                               const uint8_t *qsc, int qsc_valid,
                                               uint32_t *out_ok, uint32_t *out_first_err)
{
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(id, mode);
    if (!ops || !d || !m) return CCI2_ERR_BAD_ARG;

    /* Extended official modes (4..19) dispatch directly to the 27-mode base + delta_regs_vs_base engine */
    if ((unsigned)mode >= (unsigned)QCOM_CAM_CORE_MODE_COUNT) {
        const QcomCamSensorModeDesc *om = qcom_cam_sensor_official_mode_desc(id, m->official_mode_idx);
        const uint32_t vts_override = (om && m->frame_length_lines != om->frame_length_lines)
                                          ? m->frame_length_lines : 0U;
        return sensor_start_official_mode_cal(ops, id, m->official_mode_idx, vts_override,
                                              lrc_432, lrc_valid, qsc, qsc_valid,
                                              out_ok, out_first_err);
    }

    if (out_ok) *out_ok = 0U;
    if (out_first_err) *out_first_err = 0U;

    uint32_t first_err = 0U;
    if (id == QCOM_CAM_REAR_MAIN) {
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiImx800InitRegs,
                        (uint32_t)(sizeof(kFuxiImx800InitRegs) / sizeof(kFuxiImx800InitRegs[0])), out_ok);
        if ((lrc_valid && lrc_432) || (qsc_valid && qsc)) {
            const uint32_t ec = qcom_cam_sensor_upload_spc_qsc(ops, id, lrc_432, lrc_valid,
                                                               qsc, qsc_valid, NULL);
            if (first_err == 0U) first_err = ec;
        }
        const QcomCamSensorIdxPatch *patch = NULL;
        uint32_t patch_cnt = 0U;
        if (mode == QCOM_CAM_MODE_VIDEO_16_9_60) {
            patch = kFuxiImx800Mode60FpsPatch;
            patch_cnt = (uint32_t)(sizeof(kFuxiImx800Mode60FpsPatch) / sizeof(kFuxiImx800Mode60FpsPatch[0]));
        } else if (mode == QCOM_CAM_MODE_STILL_4_3_30) {
            patch = kFuxiImx800Mode4x3Patch;
            patch_cnt = (uint32_t)(sizeof(kFuxiImx800Mode4x3Patch) / sizeof(kFuxiImx800Mode4x3Patch[0]));
        }
        const uint32_t e2 = sensor_write_table_patched(ops, d, kFuxiImx800ModeRegs,
                        (uint32_t)(sizeof(kFuxiImx800ModeRegs) / sizeof(kFuxiImx800ModeRegs[0])),
                        patch, patch_cnt, out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines(d, m));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0101U, 0x0003U, 1U);
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_FRONT) {
        first_err = ov32c_init(ops, d, qsc, qsc_valid, out_ok);
        uint32_t e2;
        if (mode == QCOM_CAM_MODE_VIDEO_16_9_60) {
            e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cMode720pRegs,
                        (uint32_t)(sizeof(kFuxiOv32cMode720pRegs) / sizeof(kFuxiOv32cMode720pRegs[0])), out_ok);
        } else if (mode == QCOM_CAM_MODE_STILL_4_3_30) {
            e2 = sensor_write_table_patched(ops, d, kFuxiOv32cModeRegs,
                        (uint32_t)(sizeof(kFuxiOv32cModeRegs) / sizeof(kFuxiOv32cModeRegs[0])),
                        kFuxiOv32cMode4x3Patch,
                        (uint32_t)(sizeof(kFuxiOv32cMode4x3Patch) / sizeof(kFuxiOv32cMode4x3Patch[0])), out_ok);
        } else {
            e2 = qcom_cam_sensor_write_table(ops, d, kFuxiOv32cModeRegs,
                        (uint32_t)(sizeof(kFuxiOv32cModeRegs) / sizeof(kFuxiOv32cModeRegs[0])), out_ok);
        }
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines(d, m));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_REAR_ULTRA) {
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x0103U, 0x0001U, 1U);
        sensor_msleep(ops, 5U);
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiOv13b10InitRegs + 1U,
                        (uint32_t)(sizeof(kFuxiOv13b10InitRegs) / sizeof(kFuxiOv13b10InitRegs[0])) - 1U, out_ok);
        const QcomCamSensorReg *mtbl = kFuxiOv13b10ModeRegs;
        uint32_t mcnt = (uint32_t)(sizeof(kFuxiOv13b10ModeRegs) / sizeof(kFuxiOv13b10ModeRegs[0]));
        if (mode == QCOM_CAM_MODE_STILL_4_3_30) {
            mtbl = kFuxiOv13b10Mode4000x3000Regs;
            mcnt = (uint32_t)(sizeof(kFuxiOv13b10Mode4000x3000Regs) / sizeof(kFuxiOv13b10Mode4000x3000Regs[0]));
        } else if (mode == QCOM_CAM_MODE_VIDEO_4K_30) {
            mtbl = kFuxiOv13b10Mode4000x2252Regs;
            mcnt = (uint32_t)(sizeof(kFuxiOv13b10Mode4000x2252Regs) / sizeof(kFuxiOv13b10Mode4000x2252Regs[0]));
        }
        const uint32_t e2 = qcom_cam_sensor_write_table(ops, d, mtbl, mcnt, out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines(d, m));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0001U, 1U);
        if (first_err == 0U) first_err = es;
    } else if (id == QCOM_CAM_REAR_TELE) {
        /* Mandatory 5 ms delay after init_regs[3] (0x6010 = 0x0001) per official S5K3K1 sensormodule */
        first_err = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs, 4U, out_ok);
        sensor_msleep(ops, 5U);
        const uint32_t e1 = qcom_cam_sensor_write_table(ops, d, kFuxiS5k3k1InitRegs + 4U,
                        (uint32_t)(sizeof(kFuxiS5k3k1InitRegs) / sizeof(kFuxiS5k3k1InitRegs[0])) - 4U, out_ok);
        if (first_err == 0U) first_err = e1;
        const QcomCamSensorIdxPatch *patch = NULL;
        uint32_t patch_cnt = 0U;
        if (mode == QCOM_CAM_MODE_VIDEO_16_9_60) {
            patch = kFuxiS5k3k1Mode60FpsPatch;
            patch_cnt = (uint32_t)(sizeof(kFuxiS5k3k1Mode60FpsPatch) / sizeof(kFuxiS5k3k1Mode60FpsPatch[0]));
        } else if (mode == QCOM_CAM_MODE_STILL_4_3_30) {
            patch = kFuxiS5k3k1Mode4x3Patch;
            patch_cnt = (uint32_t)(sizeof(kFuxiS5k3k1Mode4x3Patch) / sizeof(kFuxiS5k3k1Mode4x3Patch[0]));
        }
        const uint32_t e2 = sensor_write_table_patched(ops, d, kFuxiS5k3k1ModeRegs,
                        (uint32_t)(sizeof(kFuxiS5k3k1ModeRegs) / sizeof(kFuxiS5k3k1ModeRegs[0])),
                        patch, patch_cnt, out_ok);
        if (first_err == 0U) first_err = e2;

        (void)qcom_cam_sensor_set_exposure(ops, id, sensor_startup_exposure_lines(d, m));
        (void)qcom_cam_sensor_set_gain(ops, id, qcom_cam_sensor_gain_q8_to_reg(id, m, 4U * 256U));
        const uint32_t es = qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7,
                                                   0x0100U, 0x0100U, 2U);
        (void)qcom_cam_cci_write_reg(ops, d->cci_region, d->cci_master, d->i2c_addr7, 0x6028U, 0x4000U, 2U);
        if (first_err == 0U) first_err = es;
    } else {
        return CCI2_ERR_BAD_ARG;
    }

    if (out_first_err) *out_first_err = first_err;
    return first_err;
}

uint32_t qcom_cam_sensor_start_stream_mode(const QcomCamOps *ops, QcomCamSensorId id, QcomCamModeId mode,
                                           uint32_t *out_ok, uint32_t *out_first_err)
{
    return qcom_cam_sensor_start_stream_mode_cal(ops, id, mode, NULL, 0, NULL, 0, out_ok, out_first_err);
}

uint32_t qcom_cam_sensor_start_stream(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint32_t *out_ok, uint32_t *out_first_err)
{
    return qcom_cam_sensor_start_stream_mode(ops, id, QCOM_CAM_MODE_VIDEO_16_9_30, out_ok, out_first_err);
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
