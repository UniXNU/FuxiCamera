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

typedef enum QcomCamModeId {
    /* Core cross-sensor modes (0..3, 100% backward compatible across all 4 sensors) */
    QCOM_CAM_MODE_VIDEO_16_9_30   = 0,  /* Default binned 16:9 30fps (OV13B10 2000x1500@60) */
    QCOM_CAM_MODE_VIDEO_16_9_60   = 1,  /* High-framerate 60fps video */
    QCOM_CAM_MODE_STILL_4_3_30    = 2,  /* High-resolution 4:3 still capture */
    QCOM_CAM_MODE_VIDEO_4K_30     = 3,  /* 4K / UHD 16:9 30fps */
    QCOM_CAM_CORE_MODE_COUNT      = 4,

    /* Extended official Xiaomi 13 OS3.0.310.0 modes */
    QCOM_CAM_MODE_STILL_FULL_RES   = 4,  /* Wide 50MP M00, Front 32MP M00, Ultra 12MP M00, Tele 10MP M00 */
    QCOM_CAM_MODE_VIDEO_8K_30      = 5,  /* Wide M05: 7680x4320 @ 30fps remosaic */
    QCOM_CAM_MODE_VIDEO_8K_24      = 6,  /* Wide M05 + FLL=7605: 7680x4320 @ 24fps remosaic */
    QCOM_CAM_MODE_VIDEO_1080P_120  = 7,  /* Wide M04 + FLL=5216: 1920x1080 @ 120fps slow-mo */
    QCOM_CAM_MODE_VIDEO_1080P_240  = 8,  /* Wide M04 + FLL=2608: 1920x1080 @ 240fps slow-mo */
    QCOM_CAM_MODE_VIDEO_1080P_480  = 9,  /* Wide M04: 1920x1080 @ 480fps slow-mo */
    QCOM_CAM_MODE_VIDEO_720P_120   = 10, /* Front M03: 1280x720 @ 120.4fps high-speed */
    QCOM_CAM_MODE_VIDEO_720P_960   = 11, /* Wide M13: 1280x720 @ 960fps super slow-mo */
    QCOM_CAM_MODE_STILL_2X_ISZ     = 12, /* Wide M06: 4096x3072 @ 30fps 1x1 remosaic 2x ISZ */
    QCOM_CAM_MODE_VIDEO_4_3_BIN_30 = 13, /* SAT/Bokeh 4:3 crop (Wide M07, Ultra M03, Tele M03, Front M01) */
    QCOM_CAM_MODE_STILL_SHDR_2EXP  = 14, /* Wide M08: 4096x3072 @ 30fps 2-exp SHDR (PD VC4) */
    QCOM_CAM_MODE_VIDEO_SHDR_2EXP  = 15, /* Wide M09: 4384x2464 @ 30fps 2-exp SHDR (PD VC0) */
    QCOM_CAM_MODE_STILL_SHDR_3EXP  = 16, /* Wide M10: 4096x3072 @ 30fps 3-exp SHDR */
    QCOM_CAM_MODE_VIDEO_SHDR_3EXP  = 17, /* Wide M11: 4384x2464 @ 30fps 3-exp SHDR */
    QCOM_CAM_MODE_VIDEO_SHDR_1EXP  = 18, /* Wide M12: 4384x2464 @ 30fps 1-exp seamless SHDR partner */
    QCOM_CAM_MODE_VIDEO_AON_15     = 19, /* Front M04: 816x612 @ 15fps 1-lane RAW8 AON (slave 0x18) */
    QCOM_CAM_MODE_COUNT            = 20
} QcomCamModeId;

#define FUXI_IMX800_OFFICIAL_MODE_COUNT   14U
#define FUXI_OV13B10_OFFICIAL_MODE_COUNT   4U
#define FUXI_S5K3K1_OFFICIAL_MODE_COUNT    4U
#define FUXI_OV32C_OFFICIAL_MODE_COUNT     5U
#define FUXI_TOTAL_OFFICIAL_MODE_COUNT    27U

typedef struct QcomCamSensorModeDesc {
    QcomCamModeId mode_id;
    uint32_t      raw_width;
    uint32_t      raw_height;
    uint32_t      raw_stride;
    uint32_t      raw_bytes;
    uint32_t      line_length_pclk;
    uint32_t      frame_length_lines;
    uint32_t      max_fps;
    uint8_t       settle_cnt;        /* Official Xiaomi sensormodule CSIPHY settle_cnt */
    uint8_t       official_mode_idx; /* Exact mode index (0..N-1) in Xiaomi sensormodule .bin */
    uint8_t       remosaic_type;     /* 0 = linear/binned, 1 = full-res/ISZ remosaic */
    uint8_t       hdr_exp_count;     /* 1 = linear, 2 = 2-exp SHDR, 3 = 3-exp SHDR */
    uint8_t       raw_dt;            /* CSI-2 primary image Data Type (0x2B RAW10, 0x2A RAW8) */
    uint8_t       pd_vc;             /* PDAF virtual channel (0, 1, or 4) */
    uint8_t       pd_dt;             /* PDAF CSI-2 Data Type (0x30 IMX800, 0x2B S5K3K1, 0 none) */
    uint8_t       csi_lanes;         /* Active CSI lanes/trios (3 C-PHY, 4 D-PHY, 1 AON) */
    uint16_t      pd_width;          /* PDAF stream width (0 if none) */
    uint16_t      pd_height;         /* PDAF stream height (0 if none) */
    uint16_t      mount_roll_deg;    /* Official DT roll angle (90 rear, 270 front) */
    uint8_t       front_mirror;      /* 1 = front-facing mirror (OV32C), 0 = rear */
    uint8_t       binning_h;         /* Horizontal binning factor (1, 2, 4, 8) */
    uint8_t       binning_v;         /* Vertical binning factor (1, 2, 4, 8) */
    uint8_t       is_aon_mode;       /* 1 = OV32C M04 AON mode on slave 0x18 */
    uint8_t       pad[2];
    uint64_t      link_freq_hz;      /* D-PHY DDR clock Hz or C-PHY symbol rate sps/trio */
    uint64_t      pixel_clk_hz;      /* Official vt_pixel_clk_hz (timing pixel clock) */
    uint64_t      op_pixel_clk_hz;   /* Official op_pixel_clk_hz (output pixel clock) */
} QcomCamSensorModeDesc;

typedef struct QcomCamSensorReg {
    uint16_t reg;
    uint16_t val;
    uint8_t  nbytes;
} QcomCamSensorReg;

typedef enum QcomCamPdLayout {
    QCOM_CAM_PD_LAYOUT_NONE           = 0,
    QCOM_CAM_PD_LAYOUT_IMX800_2X1     = 1, /* Alternating L/R pairs on each row */
    QCOM_CAM_PD_LAYOUT_IMX800_QPD_2X2 = 2, /* 2x2 macroblocks [(0,0)=TL,(1,0)=TR,(0,1)=BL,(1,1)=BR] */
    QCOM_CAM_PD_LAYOUT_S5K3K1_1X8     = 3, /* 8 consecutive rows/block: R0,L0,L1,R1,L2,R2,R3,L3 */
} QcomCamPdLayout;

typedef struct QcomCamPdModeInfo {
    uint8_t         pd_enabled;
    uint8_t         pd_vc;
    uint8_t         pd_dt;
    QcomCamPdLayout pd_layout;
    uint16_t        pd_width;
    uint16_t        pd_height;
    uint32_t        pd_stride;       /* 16B-aligned MIPI RAW10 stride */
    uint32_t        pd_bytes;        /* pd_stride * pd_height */
    uint8_t         pd_use_otp_ext;  /* 1 for IMX800 16:9 / 8K modes (+0x3B61 ext OTP) */
    uint8_t         cal_type;        /* IMX800 OffsetMap calType: 0=sparse, 1=2x1 H, 2=QPD 2x2 */
    int16_t         pd_offset_q8;    /* Mode scalar PDOffsetCorrection in Q8 */
    uint16_t        crop_x;          /* Native crop X in full sensor coords */
    uint16_t        crop_y;          /* Native crop Y in full sensor coords */
    uint16_t        full_width;      /* Native full calibration width */
    uint16_t        full_height;     /* Native full calibration height */
    uint16_t        active_width;    /* Native active ROI width before binning */
    uint16_t        active_height;   /* Native active ROI height before binning */
} QcomCamPdModeInfo;

/* IMX800 sensor-side SRAM calibration register destinations (SPC/LRC & QSC) */
#define FUXI_IMX800_LRC_REG_BASE 0x7E00U /* 432 B (216 B Left + 216 B Right LRC) */
#define FUXI_IMX800_LRC_BYTES    432U
#define FUXI_IMX800_QSC_REG_BASE 0x1000U /* 3,456 B Quad Sub-Pixel Crosstalk */
#define FUXI_IMX800_QSC_BYTES    3456U
#define FUXI_OV32C_QSC_REG_BASE  0x6AD0U /* QSCSettings of the OV32C sensormodule */
#define FUXI_OV32C_QSC_BYTES     288U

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
    uint8_t         csid_is_lite;      /* 0 = Full CSID0/1 (Wide/Tele), 1 = CSID_LITE0/1 (Ultra/Front) */
    uint8_t         csid_hw_idx;       /* 0 = CSID0/LITE0, 1 = CSID1/LITE1 */
    uint8_t         vfe_is_lite;       /* 0 = Full VFE0/1 (WM[23]/WM[24]), 1 = VFE_LITE0/1 (WM[0]) */
    uint8_t         rdi0_wm;           /* 23 (Full VFE) or 0 (VFE_LITE) */
    uint8_t         rdi1_wm;           /* 24 (Full VFE PDAF) or 1 (VFE_LITE) */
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
    uint32_t        chip_id_mask;      /* Official sensormodule chip ID comparison mask */
    uint16_t        min_exposure_lines;
    uint16_t        exposure_margin;   /* Vertical offset margin so exposure never drops FPS */
    uint32_t        csid_spi;
    uint32_t        vfe_spi;
    uint32_t        csiphy_spi;
} QcomCamSensorDesc;

#define IMX800_RAW_WIDTH       4384U
#define IMX800_RAW_HEIGHT      2464U
#define IMX800_RAW_STRIDE      5488U /* ALIGN(4384 * 10 / 8 = 5480, 16) */
#define IMX800_RAW_BYTES       (IMX800_RAW_STRIDE * IMX800_RAW_HEIGHT)

#define IMX800_4X3_RAW_WIDTH   4096U
#define IMX800_4X3_RAW_HEIGHT  3072U
#define IMX800_4X3_RAW_STRIDE  5120U /* ALIGN(4096 * 10 / 8 = 5120, 16) */
#define IMX800_4X3_RAW_BYTES   (IMX800_4X3_RAW_STRIDE * IMX800_4X3_RAW_HEIGHT)

#define OV32C_RAW_WIDTH        3264U
#define OV32C_RAW_HEIGHT       1836U
#define OV32C_RAW_STRIDE       4080U /* ALIGN(3264 * 10 / 8 = 4080, 16) */
#define OV32C_RAW_BYTES        (OV32C_RAW_STRIDE * OV32C_RAW_HEIGHT)

#define OV32C_4X3_RAW_WIDTH    3264U
#define OV32C_4X3_RAW_HEIGHT   2448U
#define OV32C_4X3_RAW_STRIDE   4080U
#define OV32C_4X3_RAW_BYTES    (OV32C_4X3_RAW_STRIDE * OV32C_4X3_RAW_HEIGHT)

#define OV32C_720P_RAW_WIDTH   1280U
#define OV32C_720P_RAW_HEIGHT  720U
#define OV32C_720P_RAW_STRIDE  1600U
#define OV32C_720P_RAW_BYTES   (OV32C_720P_RAW_STRIDE * OV32C_720P_RAW_HEIGHT)

#define OV13B10_RAW_WIDTH      2000U
#define OV13B10_RAW_HEIGHT     1500U
#define OV13B10_RAW_STRIDE     2512U /* ALIGN(2000 * 10 / 8 = 2500, 16) */
#define OV13B10_RAW_BYTES      (OV13B10_RAW_STRIDE * OV13B10_RAW_HEIGHT)

#define OV13B10_4K_RAW_WIDTH   4000U
#define OV13B10_4K_RAW_HEIGHT  2252U
#define OV13B10_4K_RAW_STRIDE  5008U /* ALIGN(4000 * 10 / 8 = 5000, 16) */
#define OV13B10_4K_RAW_BYTES   (OV13B10_4K_RAW_STRIDE * OV13B10_4K_RAW_HEIGHT)

#define OV13B10_12M_RAW_WIDTH  4000U
#define OV13B10_12M_RAW_HEIGHT 3000U
#define OV13B10_12M_RAW_STRIDE 5008U
#define OV13B10_12M_RAW_BYTES  (OV13B10_12M_RAW_STRIDE * OV13B10_12M_RAW_HEIGHT)

#define S5K3K1_RAW_WIDTH       3648U
#define S5K3K1_RAW_HEIGHT      2052U
#define S5K3K1_RAW_STRIDE      4560U /* ALIGN(3648 * 10 / 8 = 4560, 16) */
#define S5K3K1_RAW_BYTES       (S5K3K1_RAW_STRIDE * S5K3K1_RAW_HEIGHT)

#define S5K3K1_4X3_RAW_WIDTH   3648U
#define S5K3K1_4X3_RAW_HEIGHT  2736U
#define S5K3K1_4X3_RAW_STRIDE  4560U
#define S5K3K1_4X3_RAW_BYTES   (S5K3K1_4X3_RAW_STRIDE * S5K3K1_4X3_RAW_HEIGHT)

#define IMX800_50M_RAW_WIDTH   8192U
#define IMX800_50M_RAW_HEIGHT  6144U
#define IMX800_50M_RAW_STRIDE  10240U /* ALIGN(8192 * 10 / 8 = 10240, 16) */
#define IMX800_50M_RAW_BYTES   (IMX800_50M_RAW_STRIDE * IMX800_50M_RAW_HEIGHT)

#define IMX800_8K_RAW_WIDTH    7680U
#define IMX800_8K_RAW_HEIGHT   4320U
#define IMX800_8K_RAW_STRIDE   9600U
#define IMX800_8K_RAW_BYTES    (IMX800_8K_RAW_STRIDE * IMX800_8K_RAW_HEIGHT)

#define OV32C_32M_RAW_WIDTH    6528U
#define OV32C_32M_RAW_HEIGHT   4896U
#define OV32C_32M_RAW_STRIDE   8160U
#define OV32C_32M_RAW_BYTES    (OV32C_32M_RAW_STRIDE * OV32C_32M_RAW_HEIGHT)

/* Maximum RAW10 buffer size for default 4-mode streaming (IMX800 4096x3072 = 15 MiB) */
#define QCOM_CAM_MAX_RAW_BYTES      IMX800_4X3_RAW_BYTES
/* Maximum RAW10 buffer size across all 27 official modes (IMX800 50MP 8192x6144 = 60 MiB) */
#define QCOM_CAM_MAX_FULL_RAW_BYTES IMX800_50M_RAW_BYTES

const QcomCamSensorDesc     *qcom_cam_sensor_desc(QcomCamSensorId id);
const QcomCamSensorModeDesc *qcom_cam_sensor_mode_desc(QcomCamSensorId id, QcomCamModeId mode);
int                          qcom_cam_sensor_mode_pd_info(QcomCamSensorId id,
                                                          const QcomCamSensorModeDesc *m,
                                                          QcomCamPdModeInfo *out);
int                          qcom_cam_sensor_mode_is_still(QcomCamModeId mode);

/* Upload IMX800 LRC/SPC (432B -> 0x7E00) and QSC (3456B -> 0x1000) in 9B CCI bursts.
 * Strictly guarded: S5K3K1 has SPCSettings.isAvailable=0 and is ALWAYS a safe no-op! */
uint32_t                     qcom_cam_sensor_upload_spc_qsc(const QcomCamOps *ops, QcomCamSensorId id,
                                                            const uint8_t *lrc_432, int lrc_valid,
                                                            const uint8_t *qsc, int qsc_valid,
                                                            uint32_t *out_bursts);
uint32_t                     qcom_cam_sensor_start_stream_mode_cal(const QcomCamOps *ops, QcomCamSensorId id,
                                                                   QcomCamModeId mode,
                                                                   const uint8_t *lrc_432, int lrc_valid,
                                                                   const uint8_t *qsc, int qsc_valid,
                                                                   uint32_t *out_ok, uint32_t *out_first_err);

/* Complete 27-mode official Xiaomi OS3.0.310.0 sensormodule API (IMX800:14, OV13B10:4, S5K3K1:4, OV32C:5) */
uint32_t                     qcom_cam_sensor_official_mode_count(QcomCamSensorId id);
const QcomCamSensorModeDesc *qcom_cam_sensor_official_mode_desc(QcomCamSensorId id, uint32_t official_idx);
const QcomCamSensorReg      *qcom_cam_sensor_official_mode_delta_regs(QcomCamSensorId id, uint32_t official_idx,
                                                                      uint32_t *out_count);
uint32_t                     qcom_cam_sensor_start_official_mode(const QcomCamOps *ops, QcomCamSensorId id,
                                                                 uint32_t official_idx, uint32_t vts_override,
                                                                 uint32_t *out_ok, uint32_t *out_first_err);
uint32_t qcom_cam_parse_be_id(const uint8_t *bytes, uint8_t count);
int      qcom_cam_sensor_validate_id(QcomCamSensorId id, const uint8_t *raw_id, uint8_t len);
uint32_t qcom_cam_sensor_probe(const QcomCamOps *ops, QcomCamSensorId id, uint32_t *out_id);
uint32_t qcom_cam_sensor_write_table(const QcomCamOps *ops, const QcomCamSensorDesc *d,
                                     const QcomCamSensorReg *tbl, uint32_t count, uint32_t *out_ok);
uint32_t qcom_cam_sensor_start_stream(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint32_t *out_ok, uint32_t *out_first_err);
uint32_t qcom_cam_sensor_start_stream_mode(const QcomCamOps *ops, QcomCamSensorId id, QcomCamModeId mode,
                                           uint32_t *out_ok, uint32_t *out_first_err);
void     qcom_cam_sensor_stop_stream(const QcomCamOps *ops, QcomCamSensorId id);
uint32_t qcom_cam_sensor_set_vts(const QcomCamOps *ops, QcomCamSensorId id, uint32_t frame_length_lines);
/* Exposure / analog gain range of one sensor mode. */
typedef struct QcomCamSensorAeLimits {
    uint32_t min_lines;
    uint32_t line_step;     /* Exposure lines must be a multiple of this */
    uint32_t min_gain_q8;
    uint32_t max_gain_q8;
} QcomCamSensorAeLimits;

void     qcom_cam_sensor_ae_limits(QcomCamSensorId id, const QcomCamSensorModeDesc *m,
                                   QcomCamSensorAeLimits *out);
/* Program exposure and gain so that both take effect on the same frame. */
uint32_t qcom_cam_sensor_set_exposure_gain(const QcomCamOps *ops, QcomCamSensorId id,
                                           const QcomCamSensorModeDesc *m,
                                           uint32_t lines, uint32_t gain_q8);
/* Junction temperature in degrees C; 0 on success. IMX800 and S5K3K1. */
uint32_t qcom_cam_sensor_read_temperature(const QcomCamOps *ops, QcomCamSensorId id, int32_t *out_c);
uint32_t qcom_cam_sensor_set_exposure(const QcomCamOps *ops, QcomCamSensorId id, uint32_t lines);
uint32_t qcom_cam_sensor_set_gain(const QcomCamOps *ops, QcomCamSensorId id, uint16_t gain_reg);

/* Official Xiaomi 13 com.qti.sensor.fuxi_*.so RealToRegisterGain / inverse conversions (Q8: 256 = 1.0x) */
uint32_t qcom_cam_sensor_max_gain_q8(QcomCamSensorId id);
/* IMX800 codes depend on the mode; the other sensors ignore m. */
uint16_t qcom_cam_sensor_gain_q8_to_reg(QcomCamSensorId id, const QcomCamSensorModeDesc *m, uint32_t gain_q8);
uint32_t qcom_cam_sensor_gain_reg_to_q8(QcomCamSensorId id, const QcomCamSensorModeDesc *m, uint16_t gain_reg);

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
