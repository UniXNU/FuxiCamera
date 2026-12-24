/*
 * QcomCamIsp.h - Pure-integer MIPI CSI-2 packed RAW10 ISP pipeline grounded in
 * Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM Chromatix tuning (com.qti.tuned.fuxi_*.bin):
 *   - 10-bit per-sensor black-level subtraction (bls12_ife_v2 / demuxblklevel14_ife_v2)
 *   - Gray-world + EEPROM calibrated AWB + 10-illuminant refPtV1 CCT estimation
 *   - Per-sensor 5-CCT 3x3 Color Correction Matrix (cc14_ipe_v2, Q10 exact row-sum=1024)
 *   - Per-sensor 257-knot Chromatix Gamma LUT (gamma15_ipe_v2)
 *   - BT.601 (cst12_ife) / BT.709 limited & full-range NV12, YUY2, and BGRA32 outputs
 *
 * 100% integer/fixed-point (-mgeneral-regs-only safe, zero floating-point operations).
 */
#ifndef QCOM_CAM_ISP_H
#define QCOM_CAM_ISP_H

#include "QcomCamSensor.h"

#ifdef __cplusplus
extern "C" {
#endif

struct QcomCamLscTable;

typedef struct QcomCamIspConfig {
    QcomCamSensorId sensor_id;
    QcomCamBayerFmt bayer_fmt;
    uint8_t         use_ccm;           /* 1 = apply official Chromatix cc14_ipe_v2 3x3 CCM */
    uint8_t         use_sensor_gamma;  /* 1 = apply official per-sensor gamma15_ipe_v2 curve */
    uint8_t         use_bt709;         /* 0 = BT.601 (cst12_ife default), 1 = BT.709 */
    uint8_t         full_range;        /* 0 = video/limited (Y 16..235), 1 = full (0..255) */
    uint8_t         wb_auto;           /* 1 = gray-world AWB + CCT est, 0 = manual wb_temp_k */
    uint8_t         ae_auto;           /* 1 = auto digital exposure gain, 0 = manual digital_gain_q8 */
    uint32_t        wb_temp_k;         /* Manual WB temperature (2000..8500 K) when wb_auto==0 */
    int32_t         brightness_offset; /* Signed luma offset (-64..+64) for UVC PU_BRIGHTNESS */
    uint32_t        digital_gain_q8;   /* Manual linear gain (256 = 1.0x) when ae_auto==0 */
    uint16_t        eeprom_rg_q10;     /* Optional EEPROM module R/G * 1024 (0 = unused) */
    uint16_t        eeprom_bg_q10;     /* Optional EEPROM module B/G * 1024 (0 = unused) */
    uint16_t        golden_rg_q10;     /* Optional EEPROM golden R/G * 1024 (0 = unused) */
    uint16_t        golden_bg_q10;     /* Optional EEPROM golden B/G * 1024 (0 = unused) */
    const struct QcomCamLscTable *lsc; /* Optional 17x13 factory EEPROM lens shading mesh */
} QcomCamIspConfig;

typedef struct QcomCamIspMetrics {
    uint32_t est_cct_k;       /* Estimated or manual illuminant CCT in Kelvin */
    uint32_t gain_r_q8;       /* Applied R linear gain (Q8) */
    uint32_t gain_g_q8;       /* Applied G linear gain (Q8) */
    uint32_t gain_b_q8;       /* Applied B linear gain (Q8) */
    uint32_t avg_luma10;      /* Measured linear green mean (0..1023) */
    int16_t  ccm_q10[9];      /* Applied 3x3 CCM (row-major Q10, row sums == 1024) */
} QcomCamIspMetrics;

/* Initialize QcomCamIspConfig with verified defaults for a Xiaomi 13 sensor */
void   qcom_cam_isp_default_config(QcomCamIspConfig *cfg, QcomCamSensorId id);

/* Required output buffer sizes in bytes (0 if dimensions invalid) */
size_t qcom_cam_nv12_bytes(uint32_t width, uint32_t height);
size_t qcom_cam_yuy2_bytes(uint32_t width, uint32_t height);
size_t qcom_cam_bgra_bytes(uint32_t width, uint32_t height);

/* Extract top-8-bit sample [9:2] or full 10-bit sample [9:0] from MIPI packed RAW10 row */
uint8_t  qcom_cam_raw10_px8(const uint8_t *row, uint32_t x);
uint16_t qcom_cam_raw10_px10(const uint8_t *row, uint32_t x);

/* Pack 4 10-bit pixels into 5 MIPI RAW10 bytes (inverse helper for verification/tests) */
void qcom_cam_raw10_pack4(uint8_t out[5], uint16_t p0, uint16_t p1, uint16_t p2, uint16_t p3);

/* Pure Chromatix color-science helpers (grounded in com.qti.tuned.fuxi_*.bin) */
uint16_t       qcom_cam_isp_black_level10(QcomCamSensorId id);
void           qcom_cam_isp_golden_d50(QcomCamSensorId id, uint16_t *out_rg_q10, uint16_t *out_bg_q10);
uint32_t       qcom_cam_isp_estimate_cct(QcomCamSensorId id, uint32_t rg_q10, uint32_t bg_q10);
void           qcom_cam_isp_wb_gains_for_cct(QcomCamSensorId id, uint32_t cct_k,
                                             uint32_t *out_rg_gain_q8, uint32_t *out_bg_gain_q8);
void           qcom_cam_isp_interp_ccm(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q10[9]);
const uint8_t *qcom_cam_isp_sensor_gamma_lut(QcomCamSensorId id); /* 257-knot Chromatix curve */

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
