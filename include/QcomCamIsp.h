/*
 * QcomCamIsp.h - Pure-integer 64-bit SWAR MIPI CSI-2 RAW10 Chromatix V3.5.1 ISP
 * grounded in Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM tuning (com.qti.tuned.fuxi_*.bin):
 *   - 4-pixel 64-bit SWAR RAW10 unpack & per-channel gain-adaptive BLS (demuxblklevel14)
 *   - Quad-Bayer 2x2 directional Remosaic (xcfaremosaic20, IMX800 50MP & OV32C 32MP)
 *   - BPC / PDPC defective & PD pixel concealment (bpcabf41 + pdpc31)
 *   - 17x13 Bilinear EEPROM Lens Shading Correction (LSC)
 *   - Dual-quality Demosaic: 5x5 Hamilton-Adams directional (demosaic36) + fast 2x2 quad
 *   - AWB of com.qti.stats.awb.so on a 64x48 grid + continuous 5-CCT 3x3 CCM
 *   - Gain-adaptive spatial ANR14 & motion-gated SWAR temporal TF22 denoise
 *   - Fused LTM20 / TMC14 DRC + 257-knot Gamma15 10->8 LUT
 *   - Gain-adaptive ASF35 coring sharpening (with 0.45x Wide/Ultra camxoverridesettings)
 *   - 32x32 cache-blocked 90/270 deg orientation rotation & front selfie mirror
 *   - BT.601 (cst12_ife) / BT.709 limited & full-range NV12, YUY2, and BGRA32 outputs
 *
 * 100% integer/fixed-point (-mgeneral-regs-only safe, zero floating-point/NEON operations).
 */
#ifndef QCOM_CAM_ISP_H
#define QCOM_CAM_ISP_H

#include "QcomCamSensor.h"

#ifdef __cplusplus
extern "C" {
#endif

struct QcomCamLscTable;
struct QcomCamLscCal;
struct QcomCamAwbState;

#define QCOM_CAM_BG_GRID_W     64U
#define QCOM_CAM_BG_GRID_H     48U
#define QCOM_CAM_AE_GRID_W     16U
#define QCOM_CAM_AE_GRID_H     16U
#define QCOM_CAM_AE_GRID_CELLS (QCOM_CAM_AE_GRID_W * QCOM_CAM_AE_GRID_H) /* 256 */
#define QCOM_CAM_HIST_BINS     64U
#define QCOM_CAM_LTM_GRID_W    16U
#define QCOM_CAM_LTM_GRID_H    12U
#define QCOM_CAM_LTM_CELLS     (QCOM_CAM_LTM_GRID_W * QCOM_CAM_LTM_GRID_H) /* 192 */

typedef enum QcomCamIspQuality {
    QCOM_CAM_ISP_QUALITY_AUTO     = 0, /* 5x5 Hamilton-Adams (<60fps & <=1.5x downscale), 2x2 quad otherwise */
    QCOM_CAM_ISP_QUALITY_FAST_2X2 = 1, /* Force fast 2x2 Bayer-quad path (high-FPS >= 60 fps) */
    QCOM_CAM_ISP_QUALITY_HQ_5X5   = 2, /* Force full 5x5 Hamilton-Adams directional demosaic */
} QcomCamIspQuality;

typedef enum QcomCamIspTransform {
    QCOM_CAM_ISP_XFORM_NONE        = 0, /* 0 deg landscape sensor readout */
    QCOM_CAM_ISP_XFORM_ROT90_CW    = 1, /* Rear portrait (roll=90):  (x_dst,y_dst) = (H-1-y, x) */
    QCOM_CAM_ISP_XFORM_ROT270_CW   = 2, /* Front still (roll=270):   (x_dst,y_dst) = (y, W-1-x) */
    QCOM_CAM_ISP_XFORM_ROT270_HMIR = 3, /* Front selfie (roll=270+M):(x_dst,y_dst) = (y, x) */
    QCOM_CAM_ISP_XFORM_HMIRROR     = 4, /* Horizontal mirror only:   (x_dst,y_dst) = (W-1-x, y) */
} QcomCamIspTransform;

typedef enum QcomCamIspOutputFmt {
    QCOM_CAM_ISP_FMT_NV12_STRIDED = 0,
    QCOM_CAM_ISP_FMT_BGRA_STRIDED = 1,
    QCOM_CAM_ISP_FMT_YUY2         = 2,
} QcomCamIspOutputFmt;

#define QCOM_CAM_AWB_MAX_SA        8U
#define QCOM_CAM_AWB_MAX_SA_ZONES 36U
#define QCOM_CAM_AWB_MAX_MLC       4U
#define QCOM_CAM_AWB_GROUPS        4U

/* SFDistWVV1 / SFIlluWVV1 lux tiers of the current frame */
typedef struct QcomCamAwbWeightCtx {
    uint8_t  dist_i[2];
    uint8_t  illu_i[2];
    uint32_t dist_w1_q16;
    uint32_t illu_w1_q16;
} QcomCamAwbWeightCtx;

/* Cells of a statistics grid that fall in one detection group */
typedef struct QcomCamAwbGroup {
    uint64_t rg_q16;
    uint64_t bg_q16;
    uint32_t count;
} QcomCamAwbGroup;

/* AWB accumulators of one frame: opened by _frame_begin, fed cell by cell, closed by qcom_cam_isp_awb_step. */
typedef struct QcomCamAwbFrame {
    QcomCamSensorId     id;
    QcomCamAwbWeightCtx weight;
    int32_t             lux_q16;
    int32_t             cal_r_q16, cal_b_q16;       /* module R/G, B/G to golden module */
    uint32_t            region_px;                  /* pixels per cell, 0: saturated pixels are not counted */
    uint32_t            cells;                      /* cells of the grid */
    int32_t             scr_min_q16[3];             /* lowest usable 8-bit R, G, B */
    int32_t             scr_sat_q16;                /* rejected from this percentage of saturated pixels */
    int32_t             cust_q16;
    int32_t             sa_zone[QCOM_CAM_AWB_MAX_SA_ZONES][6];
    int32_t             det_zone[QCOM_CAM_AWB_MAX_MLC][6];
    int32_t             mlc_zone[QCOM_CAM_AWB_MAX_MLC][6];
    int32_t             mlc_w_q16[QCOM_CAM_AWB_MAX_MLC];
    QcomCamAwbGroup     sa_group[QCOM_CAM_AWB_MAX_SA][QCOM_CAM_AWB_GROUPS];
    uint32_t            det_count[QCOM_CAM_AWB_GROUPS];
    uint64_t            sum_rg, sum_bg, sum_w;      /* gray world, weights in Q28 */
    uint32_t            weighted;                   /* cells with a non-zero weight */
} QcomCamAwbFrame;

/* Persistent AWB state (temporal filter, lock and manual modes) */
typedef struct QcomCamAwbState {
    uint8_t  initialized;
    uint8_t  locked;
    uint8_t  manual_gains;       /* 1 = use manual_{r,g,b}_q12 gains directly */
    uint8_t  gain_tri;           /* triglGAV1 triangle of the previous frame + 1 */
    uint32_t frame_count;
    uint32_t lux_idx;
    int32_t  raw_rg_q16;         /* Decision of the current frame in golden space */
    int32_t  raw_bg_q16;
    int32_t  filt_rg_q16;        /* Decision after the temporal filter */
    int32_t  filt_bg_q16;
    uint32_t cct_k;              /* CCT of the gain-adjusted decision */
    uint32_t gain_r_q12;         /* Applied WB R gain (Q12: 4096 = 1.0x) */
    uint32_t gain_g_q12;         /* Applied WB G gain (Q12: 4096 = 1.0x) */
    uint32_t gain_b_q12;         /* Applied WB B gain (Q12: 4096 = 1.0x) */
    uint32_t manual_r_q12;
    uint32_t manual_g_q12;
    uint32_t manual_b_q12;
    uint32_t det_count[QCOM_CAM_AWB_GROUPS]; /* SFMLCZV3 detection cells of the previous frame */
    uint32_t det_cells;
    int16_t  ccm_q10[9];         /* 5-CCT interpolated CCM in Q10 (row-sum == 1024) */
    int16_t  ccm_q12[9];         /* 5-CCT interpolated CCM in Q12 (row-sum == 4096) */
    QcomCamAwbFrame frame;
} QcomCamAwbState;

/* Compact stack-safe (~1.9 KiB) 16x16 AE + 64-bin Histogram + 16x12 LTM stats of a 64x48 BG grid */
typedef struct QcomCamCompactStats {
    uint8_t  valid;
    uint8_t  high_contrast;
    uint8_t  pad[2];
    uint32_t avg_luma10;                             /* Linear unweighted green mean (0..1023) */
    uint32_t weighted_luma8;                         /* 16x16 Center-Weighted linear luma (0..255) */
    uint32_t p05_luma8;                              /* 5th percentile linear luma (0..255, DarkPrevSA) */
    uint32_t p98_luma8;                              /* 98th percentile linear luma (0..255, SatPrevSA) */
    uint32_t sat_ratio_q10;                          /* Fraction of clipped highlights (>= 964) in Q10 */
    uint32_t dark_ratio_q10;                         /* Fraction of deep shadows (< 32) in Q10 */
    uint8_t  ae_luma8[QCOM_CAM_AE_GRID_CELLS];       /* 16x16 linear Bayer luma (0..255) */
    uint32_t hist64[QCOM_CAM_HIST_BINS];             /* 64-bin 10-bit linear luma histogram */
    uint16_t ltm_luma_16x12[QCOM_CAM_LTM_CELLS];     /* 16x12 local linear luma (0..1023) */
    uint32_t bg_valid_zones;                         /* 64x48 BG cells that pass SFStatScrV1 */
    uint64_t raw_sum_r;                              /* Unweighted gray-world R sum */
    uint64_t raw_sum_g;                              /* Unweighted gray-world G sum */
    uint64_t raw_sum_b;                              /* Unweighted gray-world B sum */
    uint32_t raw_samples;
} QcomCamCompactStats;

/* Colour space of the output buffers */
typedef enum QcomCamGamut {
    QCOM_CAM_GAMUT_BT709 = 0,
    QCOM_CAM_GAMUT_P3,          /* Display P3, D65 */
    QCOM_CAM_GAMUT_BT2020,
    QCOM_CAM_GAMUT_COUNT
} QcomCamGamut;

typedef enum QcomCamTransfer {
    QCOM_CAM_TRANSFER_SDR = 0,
    QCOM_CAM_TRANSFER_HLG,
    QCOM_CAM_TRANSFER_COUNT
} QcomCamTransfer;

typedef enum QcomCamYcc {
    QCOM_CAM_YCC_BT601_FULL = 0,
    QCOM_CAM_YCC_BT709_VIDEO,
    QCOM_CAM_YCC_BT2020_VIDEO,
    QCOM_CAM_YCC_BT601_VIDEO,
    QCOM_CAM_YCC_BT2020_FULL,
} QcomCamYcc;

typedef struct QcomCamColorSpace {
    uint8_t gamut;    /* QcomCamGamut */
    uint8_t transfer; /* QcomCamTransfer */
    uint8_t ycc;      /* QcomCamYcc */
} QcomCamColorSpace;

typedef struct QcomCamIspConfig {
    QcomCamSensorId sensor_id;
    QcomCamBayerFmt bayer_fmt;
    uint8_t         use_ccm;                /* 1 = apply official Chromatix cc14_ipe_v2 3x3 CCM */
    uint8_t         use_sensor_gamma;       /* 1 = apply official per-sensor gamma15_ipe_v2 curve */
    uint8_t         use_bt709;              /* 0 = BT.601 (cst12_ife default), 1 = BT.709 */
    uint8_t         full_range;             /* 0 = video/limited (Y 16..235), 1 = full (0..255) */
    uint8_t         wb_auto;                /* 1 = multi-zone Chromatix AWB, 0 = manual wb_temp_k */
    uint8_t         ae_auto;                /* 0 = single-master AE (default); 1 = legacy standalone */
    uint8_t         use_bpc;                /* 1 = BPC/PDPC defect concealment (bpcabf41 + pdpc31) */
    uint8_t         use_anr;                /* 1 = gain-adaptive spatial ANR14 denoise (>=2x gain) */
    uint8_t         use_tnr;                /* 1 = motion-gated TF22 temporal denoise (if prev_y set) */
    uint8_t         use_ltm;                /* 1 = fused LTM20/TMC14 local tone mapping & DRC */
    uint8_t         use_asf;                /* 1 = gain-adaptive ASF35 sharpening (0.45x Wide/Ultra) */
    uint8_t         remosaic_type;          /* 0 = Bayer, 1 = Quad-Bayer 2x2 remosaic (50MP/32MP) */
    uint8_t         orientation_compensate; /* 0 = landscape raw, 1 = rotate/mirror upright */
    uint8_t         front_mirror;           /* 1 = selfie H-mirror for front camera when upright */
    uint16_t        mount_roll_deg;         /* Sensor DT mount roll (0, 90 rear, 270 front) */
    uint16_t        target_fps;             /* Stream target FPS (30/60/120; AUTO selects 2x2 >=60) */
    QcomCamIspQuality   quality;            /* AUTO, FAST_2X2, or HQ_5X5 */
    QcomCamIspTransform transform;          /* Explicit transform or NONE to derive from roll/mirror */
    uint32_t        wb_temp_k;              /* Manual WB temperature (1900..8500 K) when wb_auto==0 */
    int32_t         brightness_offset;      /* Signed luma offset (-64..+64) for UVC PU_BRIGHTNESS */
    uint32_t        digital_gain_q8;        /* Synchronized residual ISP gain (256 = 1.0x) */
    uint32_t        analog_gain_q8;         /* Realized sensor analog gain (Q8, 256 = 1.0x) */
    uint32_t        lux_idx;                /* Current Chromatix Lux Index (0..1000) */
    uint16_t        eeprom_rg_q10;          /* Optional EEPROM module R/G * 1024 (0 = unused) */
    uint16_t        eeprom_bg_q10;          /* Optional EEPROM module B/G * 1024 (0 = unused) */
    uint16_t        golden_rg_q10;          /* Optional golden D50 R/G * 1024 (0 = sensorCalV1) */
    uint16_t        golden_bg_q10;          /* Optional golden D50 B/G * 1024 (0 = sensorCalV1) */
    const struct QcomCamLscTable *lsc;      /* Optional 17x13 factory EEPROM lens shading mesh */
    const uint8_t  *prev_y;                 /* Optional read-only previous Y plane for TF22 TNR */
    uint32_t        prev_y_stride;
    const uint8_t  *prev_uv;                /* Optional read-only previous UV plane for TF22 TNR */
    uint32_t        prev_uv_stride;
    QcomCamAwbState *awb_state;             /* Persistent AWB state, NULL: no AWB statistics */
    uint32_t        awb_region_px;          /* AWB_BG cell size in pixels, 0: not known */
    QcomCamColorSpace color;                /* IPE output */
} QcomCamIspConfig;

typedef struct QcomCamIspMetrics {
    uint32_t est_cct_k;          /* Estimated or manual illuminant CCT in Kelvin */
    uint32_t gain_r_q8;          /* Applied R linear gain (Q8) */
    uint32_t gain_g_q8;          /* Applied G linear gain (Q8) */
    uint32_t gain_b_q8;          /* Applied B linear gain (Q8) */
    uint32_t avg_luma10;         /* Measured linear green mean (0..1023) */
    int16_t  ccm_q10[9];         /* Applied 3x3 CCM (row-major Q10, row sums == 1024) */
    uint32_t weighted_luma8;     /* 16x16 Center-Weighted linear luma (0..255) */
    uint32_t p05_luma8;          /* 5th percentile linear luma (0..255) */
    uint32_t p98_luma8;          /* 98th percentile linear luma (0..255) */
    uint32_t sat_ratio_q10;      /* Highlight saturation ratio (Q10) */
    uint32_t dark_ratio_q10;     /* Deep shadow ratio (Q10) */
    uint32_t wb_gains_q12[3];    /* Pure WB [R, G, B] gains in Q12 (4096 = 1.0x) */
    uint32_t rg_gain_q14;        /* Applied R/G gain in Q14 (16384 = 1.0x) */
    uint32_t bg_gain_q14;        /* Applied B/G gain in Q14 (16384 = 1.0x) */
    int16_t  ccm_q12[9];         /* Applied 3x3 CCM in Q12 (row sums == 4096) */
    uint16_t bls_ch10[4];        /* Applied gain-adaptive [R, Gr, Gb, B] black levels */
    uint16_t asf_eff_gain_q8;    /* Effective ASF35 L1 gain (Q8, with 0.45x Wide/Ultra override) */
    uint8_t  used_5x5_demosaic;  /* 1 = 5x5 Hamilton-Adams, 0 = 2x2 fast quad */
    uint8_t  used_remosaic;      /* 1 = Quad-Bayer remosaic active */
    uint8_t  awb_locked;         /* 1 = AWB locked */
} QcomCamIspMetrics;

/* Precomputed read-only per-frame ISP context shared lock-free across all 4 parallel worker bands */
typedef struct QcomCamIspFrameCtx {
    QcomCamSensorId     sensor_id;
    QcomCamBayerFmt     fmt;
    QcomCamIspTransform xform;
    uint8_t             use_5x5;
    uint8_t             use_remosaic;
    uint8_t             use_bpc;
    uint8_t             use_anr;
    uint8_t             use_tnr;
    uint8_t             use_ltm;
    uint8_t             use_asf;
    uint8_t             use_ccm;
    uint8_t             use_bt709;
    uint8_t             full_range;
    uint8_t             demosaic_dyna_clamp_g;
    uint8_t             pad;
    int32_t             brightness;
    uint32_t            raw_w;
    uint32_t            raw_h;
    uint32_t            raw_stride;
    uint32_t            work_w;       /* Pre-rotation width (dst_w or dst_h if rotated 90/270) */
    uint32_t            work_h;       /* Pre-rotation height */
    uint32_t            dst_w;        /* Final output width */
    uint32_t            dst_h;        /* Final output height */
    uint16_t            bls_ch10[4];  /* Per-channel [R, Gr, Gb, B] gain-adaptive BLS */
    uint32_t            gain_r_q8;
    uint32_t            gain_g_q8;
    uint32_t            gain_b_q8;
    int16_t             ccm_q10[9];
    uint16_t            bpc_fmax;
    uint16_t            bpc_fmin;
    uint16_t            bpc_hot_cor;
    uint16_t            bpc_cold_cor;
    uint16_t            bpc_noise_q4[9];
    uint16_t            demosaic_noise_off;
    uint16_t            anr_y_thr;
    uint16_t            anr_c_thr;
    uint16_t            tf_blend_y_max;
    uint16_t            tf_motion_thr;
    uint16_t            asf_eff_gain_q8;
    int16_t             asf_clamp_pos;
    int16_t             asf_clamp_neg;
    uint16_t            asf_coring_thr;
    uint16_t            ltm_master_q8;
    uint16_t            ltm_gain_q8[QCOM_CAM_LTM_CELLS]; /* 16x12 local tone gain map */
    uint8_t             tone_lut[1024];                  /* Fused TMC14/DRC + Gamma15 10->8 LUT */
    const struct QcomCamLscTable *lsc;
    const uint8_t      *prev_y;
    uint32_t            prev_y_stride;
    const uint8_t      *prev_uv;
    uint32_t            prev_uv_stride;
    QcomCamIspMetrics   metrics;
} QcomCamIspFrameCtx;

/* Initialize QcomCamIspConfig with verified defaults for a Xiaomi 13 sensor */
void   qcom_cam_isp_default_config(QcomCamIspConfig *cfg, QcomCamSensorId id);

/* Required output buffer sizes in bytes (0 if dimensions invalid) */
size_t qcom_cam_nv12_bytes(uint32_t width, uint32_t height);
size_t qcom_cam_yuy2_bytes(uint32_t width, uint32_t height);
size_t qcom_cam_bgra_bytes(uint32_t width, uint32_t height);

/* Extract top-8-bit [9:2] or 10-bit [9:0] sample, plus 4-pixel 64-bit SWAR RAW10 unpack & BLS */
uint8_t  qcom_cam_raw10_px8(const uint8_t *row, uint32_t x);
uint16_t qcom_cam_raw10_px10(const uint8_t *row, uint32_t x);
uint64_t qcom_cam_raw10_unpack4_swar(const uint8_t *src, size_t src_rem);
uint64_t qcom_cam_swar_sub_bls4(uint64_t px4, uint64_t bl4);
void     qcom_cam_raw10_unpack_row_swar(const uint8_t *raw_row, uint32_t raw_w,
                                        uint32_t raw_stride, uint16_t *dst_u16);

/* Pack 4 10-bit pixels into 5 MIPI RAW10 bytes (inverse helper for verification/tests) */
void qcom_cam_raw10_pack4(uint8_t out[5], uint16_t p0, uint16_t p1, uint16_t p2, uint16_t p3);

/* Pure Chromatix color-science & tuning helpers (grounded in com.qti.tuned.fuxi_*.bin) */
uint16_t            qcom_cam_isp_black_level10(QcomCamSensorId id);
uint32_t            qcom_cam_isp_bls12_threshold14(QcomCamSensorId id);
void                qcom_cam_isp_black_level14(QcomCamSensorId id, uint32_t analog_gain_q8, uint16_t out_ch14[4]);
void                qcom_cam_isp_black_level_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                                      uint16_t out_ch10[4]);
void                qcom_cam_isp_bpc_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                                     uint16_t *out_fmax, uint16_t *out_fmin,
                                                     uint16_t *out_hot_cor, uint16_t *out_cold_cor,
                                                     uint16_t out_noise_q4[9]);
void                qcom_cam_isp_denoise_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                                         uint16_t *out_anr_y_thr, uint16_t *out_anr_c_thr,
                                                         uint16_t *out_tf_max, uint16_t *out_tf_min,
                                                         uint8_t *out_tf_light);
void                qcom_cam_isp_asf_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                                     uint16_t *out_raw_gain_q8, uint16_t *out_eff_gain_q8,
                                                     int16_t *out_clamp_pos, int16_t *out_clamp_neg,
                                                     uint16_t *out_comp_ratio_q8);
void                qcom_cam_isp_ltm_params(QcomCamSensorId id, uint32_t lux_idx, uint32_t analog_gain_q8,
                                            uint16_t *out_master_q8, uint16_t *out_dark_q8,
                                            uint16_t *out_bright_q8);
void                qcom_cam_isp_golden_d50(QcomCamSensorId id, uint16_t *out_rg_q10, uint16_t *out_bg_q10);
uint32_t            qcom_cam_isp_estimate_cct(QcomCamSensorId id, uint32_t rg_q10, uint32_t bg_q10);
void                qcom_cam_isp_wb_gains_for_cct(QcomCamSensorId id, uint32_t cct_k,
                                                  uint32_t *out_rg_gain_q8, uint32_t *out_bg_gain_q8);
void                qcom_cam_isp_interp_ccm(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q10[9]);
void                qcom_cam_isp_ccm_q13(QcomCamSensorId id, QcomCamGamut gamut, uint32_t lux_idx, uint32_t cct_k,
                                         int16_t out_ccm_q13[9]);
/* IPE CV12 registers 0x11668..0x11688 */
uint32_t            qcom_cam_isp_adrc_max_q8(QcomCamSensorId id, uint32_t lux_idx);
void                qcom_cam_isp_tone_curve(QcomCamSensorId id, uint32_t lux_idx, uint32_t adrc_q8, uint16_t out[65]);
void                qcom_cam_isp_ltm_gain_luts(QcomCamSensorId id, uint32_t lux_node, uint32_t adrc_q8, uint32_t lut3[64],
                                               uint32_t lut4[128]);
void                qcom_cam_isp_cv12_regs(QcomCamSensorId id, QcomCamYcc ycc, uint32_t lux_idx, uint32_t cct_k,
                                           uint32_t out_regs[9]);
/* gamma15_ipe_v2 curve, 10 bits */
void                qcom_cam_isp_gamma_knots(QcomCamSensorId id, QcomCamTransfer transfer, uint32_t lux_idx,
                                             uint16_t out_knots[257]);
void                qcom_cam_isp_interp_ccm_q12(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q12[9]);
const uint8_t      *qcom_cam_isp_sensor_gamma_lut(QcomCamSensorId id); /* 257-knot Chromatix curve */
/* 257 knots of gamma15_ife_v2, 0..4095 */
const uint16_t     *qcom_cam_isp_ife_gamma_knots(QcomCamSensorId id);
QcomCamIspTransform qcom_cam_isp_mode_transform(const QcomCamSensorModeDesc *m, int allow_front_mirror);

/* Chromatix AE table query accessors (single RO copy in QcomCamIsp.o __DATA,__firmware) */
uint16_t qcom_cam_chromatix_ae_center_weight_q8(uint32_t row, uint32_t col);
uint8_t  qcom_cam_chromatix_ae_target_luma8(QcomCamSensorId id, uint32_t lux_idx, int readout_2x);
uint8_t  qcom_cam_chromatix_ae_sat_upper8(QcomCamSensorId id, uint32_t lux_idx, uint32_t sat_ratio_q10);
uint32_t qcom_cam_chromatix_ae_sat_min_q8(QcomCamSensorId id, uint32_t lux_idx);
/* Whether automatic flash fires at this lux index, given the previous answer */
uint8_t  qcom_cam_chromatix_ae_flash_needed(QcomCamSensorId id, uint32_t lux_idx, uint8_t needed);
void     qcom_cam_chromatix_ae_dark_floor(QcomCamSensorId id, uint32_t lux_idx,
                                          uint16_t *out_floor_q4, uint8_t *out_ceil);
uint32_t qcom_cam_chromatix_ae_exp_knee_count(QcomCamSensorId id);
void     qcom_cam_chromatix_ae_exp_knee(QcomCamSensorId id, uint32_t knee_idx,
                                        uint32_t *out_gain_q8, uint32_t *out_exp_ns);
void     qcom_cam_chromatix_ae_conv_params(QcomCamSensorId id,
                                           uint16_t *out_rate_up_q8, uint16_t *out_rate_down_q8,
                                           uint16_t *out_step_min_q8, uint16_t *out_step_max_q8,
                                           uint16_t *out_settle_tol8);
uint32_t qcom_cam_chromatix_ev_bias_mult_q10(int32_t ev_bias_q8);

/* AWB statistics of one frame. Sums are 16-bit samples after black level; region_px is the cell size in pixels, or 0. */
void qcom_cam_awb_frame_begin(QcomCamAwbState *awb, const QcomCamIspConfig *cfg, uint32_t cells);
int  qcom_cam_awb_frame_cell(QcomCamAwbState *awb, uint64_t r_sum, uint64_t g_sum, uint64_t b_sum,
                             uint32_t r_cnt, uint32_t g_cnt, uint32_t b_cnt, uint32_t shift);

/* Multi-zone 64x48 Chromatix AWB & single-pass 3A stats collection */
void qcom_cam_awb_init(QcomCamAwbState *awb, QcomCamSensorId id);
void qcom_cam_awb_set_lock(QcomCamAwbState *awb, int lock);
void qcom_cam_awb_set_manual_gains(QcomCamAwbState *awb, uint32_t r_q12, uint32_t g_q12, uint32_t b_q12);
void qcom_cam_awb_set_auto(QcomCamAwbState *awb);
int  qcom_cam_isp_collect_stats_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                      uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                      QcomCamCompactStats *out_stats);
void qcom_cam_isp_awb_step(QcomCamAwbState *awb, const QcomCamIspConfig *cfg,
                           const QcomCamCompactStats *stats);

/* Quad-Bayer 2x2 directional remosaic helper (10-bit unpacked buffer -> standard Bayer) */
int qcom_cam_isp_remosaic_quad_block(const uint16_t *in_quad, uint32_t w, uint32_t h,
                                     QcomCamBayerFmt fmt, uint16_t *out_bayer);

/* Band-level parallel ISP building blocks (used by QcomCamIspWorkers.c) */
int  qcom_cam_isp_prepare_frame_ctx(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                    uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                    uint32_t dst_w, uint32_t dst_h,
                                    QcomCamCompactStats *opt_stats,
                                    QcomCamIspFrameCtx *out_ctx);
void qcom_cam_isp_process_band(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                               QcomCamIspOutputFmt out_fmt,
                               uint8_t *plane0, uint32_t stride0,
                               uint8_t *plane1, uint32_t stride1,
                               uint32_t wy_start, uint32_t wy_end);

/* Full Chromatix ISP pipeline entry points (returns 0 on success, negative on error) */
int qcom_cam_isp_process_raw10_to_nv12_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *y_dst, uint32_t y_stride,
                                               uint8_t *uv_dst, uint32_t uv_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics);
int qcom_cam_isp_process_raw10_to_bgra_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *bgra_dst, uint32_t bgra_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics);
int qcom_cam_isp_process_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics);
int qcom_cam_isp_process_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics);
int qcom_cam_isp_process_raw10_to_bgra(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics);

/* Backwards-compatible convenience entry points (BT.601 limited-range NV12 / YUY2) */
int qcom_cam_debayer_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h);
int qcom_cam_debayer_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h);

/* Expose legacy 256-entry sRGB gamma LUT for verification */
const uint8_t *qcom_cam_gamma_lut(void);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_ISP_H */
