/*
 * QcomCamSensor.h - Image sensor descriptors and control helpers for Xiaomi 13 (fuxi).
 *
 * Sensors:
 *   - Rear Wide 50MP      : Sony IMX800        (CCI0 M1 @ 0x10, CSIPHY2 3-trio C-PHY, RST 118, ID 0x0800)
 *   - Front 32MP          : OmniVision OV32C   (CCI1 M1 @ 0x10 / AON 0x18, CSIPHY4 4-lane, RST 120, ID 0x563243)
 *   - Rear Ultrawide 12MP : OmniVision OV13B10 (CCI0 M0 @ 0x36, CSIPHY0 4-lane, RST 117, ID 0x560D42)
 *   - Rear Telephoto 10MP : Samsung S5K3K1     (CCI1 M0 @ 0x2D, CSIPHY1 4-lane, RST 119, ID 0x30B1)
 */
#ifndef QCOM_CAM_SENSOR_H
#define QCOM_CAM_SENSOR_H

#include "QcomCamCci.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum QcomCamSensorId {
    QCOM_CAM_REAR_MAIN    = 0,
    QCOM_CAM_FRONT        = 1,
    QCOM_CAM_REAR_ULTRA   = 2,
    QCOM_CAM_REAR_TELE    = 3,
    QCOM_CAM_SENSOR_COUNT = 4
} QcomCamSensorId;

typedef enum QcomCamBayerFmt {
    QCOM_CAM_BAYER_GRBG = 0,
    QCOM_CAM_BAYER_BGGR = 1,
    QCOM_CAM_BAYER_RGGB = 2,
    QCOM_CAM_BAYER_GBRG = 3,
} QcomCamBayerFmt;

typedef struct QcomCamSensorReg {
    uint16_t reg;
    uint16_t val;
    uint8_t  nbytes;
} QcomCamSensorReg;

typedef struct QcomCamSensorDesc {
    QcomCamSensorId id;
    const char     *name;
    uint8_t         facing;            /* 0 = front, 1 = back */
    uint8_t         cci_idx;           /* 0 = CCI0, 1 = CCI1 */
    uint8_t         cci_region;
    uint8_t         cci_master;        /* 0 or 1 */
    uint8_t         i2c_addr7;
    uint8_t         aon_i2c_addr7;     /* optional AON wake slave (0x18 for OV32C) */
    uint8_t         csiphy_id;         /* 0, 1, 2, or 4 */
    uint8_t         csiphy_region;
    uint8_t         csid_region;
    uint8_t         vfe_region;
    uint8_t         is_cphy;           /* 1 = 3-trio C-PHY (IMX800), 0 = D-PHY */
    uint8_t         csi_lanes;
    uint8_t         lane_pos[4];
    uint16_t        lane_assign;
    uint16_t        reset_gpio;
    uint32_t        mclk_hz;
    uint64_t        link_freq_hz;
    uint32_t        raw_width;
    uint32_t        raw_height;
    uint32_t        raw_stride;
    uint32_t        raw_bytes;
    QcomCamBayerFmt bayer_fmt;
    uint16_t        chip_id_reg;
    uint8_t         chip_id_reg_bytes;
    uint8_t         chip_id_val_bytes;
    uint32_t        expected_chip_id;
    uint32_t        csid_spi;
    uint32_t        vfe_spi;
    uint32_t        csiphy_spi;
} QcomCamSensorDesc;

#define IMX800_RAW_WIDTH     4384U
#define IMX800_RAW_HEIGHT    2464U
#define IMX800_RAW_STRIDE    5488U /* ALIGN(4384 * 10 / 8 = 5480, 16) */
#define IMX800_RAW_BYTES     (IMX800_RAW_STRIDE * IMX800_RAW_HEIGHT)

#define OV32C_RAW_WIDTH      3264U
#define OV32C_RAW_HEIGHT     1836U
#define OV32C_RAW_STRIDE     4080U /* ALIGN(3264 * 10 / 8 = 4080, 16) */
#define OV32C_RAW_BYTES      (OV32C_RAW_STRIDE * OV32C_RAW_HEIGHT)

#define OV13B10_RAW_WIDTH    2000U
#define OV13B10_RAW_HEIGHT   1500U
#define OV13B10_RAW_STRIDE   2512U /* ALIGN(2000 * 10 / 8 = 2500, 16) */
#define OV13B10_RAW_BYTES    (OV13B10_RAW_STRIDE * OV13B10_RAW_HEIGHT)

#define S5K3K1_RAW_WIDTH     3648U
#define S5K3K1_RAW_HEIGHT    2052U
#define S5K3K1_RAW_STRIDE    4560U /* ALIGN(3648 * 10 / 8 = 4560, 16) */
#define S5K3K1_RAW_BYTES     (S5K3K1_RAW_STRIDE * S5K3K1_RAW_HEIGHT)

const QcomCamSensorDesc *qcom_cam_sensor_desc(QcomCamSensorId id);
uint32_t qcom_cam_parse_be_id(const uint8_t *bytes, uint8_t count);
int      qcom_cam_sensor_validate_id(QcomCamSensorId id, const uint8_t *raw_id, uint8_t len);
uint32_t qcom_cam_sensor_probe(const QcomCamOps *ops, QcomCamSensorId id, uint32_t *out_id);
uint32_t qcom_cam_sensor_write_table(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                     const QcomCamSensorReg *tbl, uint32_t count, uint32_t *out_ok);
uint32_t qcom_cam_sensor_start_stream(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint32_t *out_ok, uint32_t *out_first_err);
void     qcom_cam_sensor_stop_stream(const QcomCamOps *ops, QcomCamSensorId id);
uint32_t qcom_cam_sensor_set_exposure(const QcomCamOps *ops, QcomCamSensorId id, uint32_t lines);
uint32_t qcom_cam_sensor_set_gain(const QcomCamOps *ops, QcomCamSensorId id, uint16_t gain_reg);

const QcomCamSensorReg *qcom_cam_imx800_init_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_imx800_mode_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_ov32c_init_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_ov32c_mode_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_ov13b10_init_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_ov13b10_mode_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_s5k3k1_init_regs(uint32_t *out_count);
const QcomCamSensorReg *qcom_cam_s5k3k1_mode_regs(uint32_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_SENSOR_H */
