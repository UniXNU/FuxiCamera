/*
 * QcomCamChromatixTables.h - Official Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM
 * Chromatix V3.5.1 pure-integer fixed-point tables for all 4 sensors:
 *   [0] QCOM_CAM_REAR_MAIN  : Sony IMX800 (Wide 50MP)
 *   [1] QCOM_CAM_FRONT      : OmniVision OV32C (Front 32MP)
 *   [2] QCOM_CAM_REAR_ULTRA : OmniVision OV13B10 (UltraWide 12MP)
 *   [3] QCOM_CAM_REAR_TELE  : Samsung S5K3K1 (Telephoto 10MP)
 *
 * Deterministically generated from fuxi_chromatix_extracted.json + official
 * com.qti.tuned.fuxi_*.bin and camxoverridesettings.txt (0.45x Wide/Ultra ASF).
 * Every static const table is annotated QCOM_CAM_RO_DATA (__DATA,__firmware)
 * so __TEXT,__const == 0 B across every arm64e kernel object.
 */
#ifndef QCOM_CAM_CHROMATIX_TABLES_H
#define QCOM_CAM_CHROMATIX_TABLES_H

#include "QcomCamIsp.h"

#define CHROMATIX_BLS_MAX_TIERS     10U
#define CHROMATIX_BPC_MAX_TIERS     10U
#define CHROMATIX_ANR_MAX_TIERS      9U
#define CHROMATIX_TF_MAX_TIERS       9U
#define CHROMATIX_ASF_MAX_TIERS      7U
#define CHROMATIX_LTM_MAX_ENTRIES   12U
#define CHROMATIX_TMC_MAX_ENTRIES   12U
#define CHROMATIX_ILLU_MAX_PTS      16U
#define CHROMATIX_DIST_MAX_TIERS     5U
#define CHROMATIX_DIST_MAX_BANDS     4U
#define CHROMATIX_AE_FRAME_MAX_PTS   9U
#define CHROMATIX_AE_SAT_MAX_PTS     6U
#define CHROMATIX_AE_DARK_MAX_PTS    6U
#define CHROMATIX_AE_EXP_MAX_KNEES   9U
#define CHROMATIX_EV_TABLE_LEN      73U /* -6.0 .. +6.0 EV in 1/6-EV steps */

typedef struct QcomCamChromatixBlsTier {
    uint32_t gain_q8;
    uint16_t ch14[4]; /* R, Gr, Gb, B, 14-bit units above bls12_ceiling_14b / 16 */
} QcomCamChromatixBlsTier;

typedef struct QcomCamChromatixBlsTable {
    uint16_t                bls12_ceiling_14b;
    uint16_t                tier_count;
    QcomCamChromatixBlsTier tiers[CHROMATIX_BLS_MAX_TIERS];
} QcomCamChromatixBlsTable;

typedef struct QcomCamChromatixPdpc {
    uint16_t pdpc15_fmax;
    uint16_t pdpc15_fmin;
    uint16_t pdpc15_bpc_off;
    uint16_t pdpc15_bcc_off;
    uint16_t fmax;
    uint16_t fmin;
    uint16_t pdpc_fmax;
    uint16_t pdpc_fmin;
    uint16_t pdpc_offset;
    uint16_t pdpc_max_thresh;
} QcomCamChromatixPdpc;

typedef struct QcomCamChromatixBpcTier {
    uint32_t gain_q8;
    uint16_t fmax_10b;
    uint16_t fmin_10b;
    uint16_t hot_cor;
    uint16_t cold_cor;
    uint16_t max_thresh_10b;
    uint16_t hot_off_10b;
    uint16_t cold_off_10b;
    uint16_t bpc_off_10b;
    uint16_t edge_soft_q8;
    uint16_t abf_level;
    uint16_t noise_std_q4[9]; /* 9 evenly spaced knots (0,8,16,...,64) in 10-bit Q4 (=14b ADU) */
} QcomCamChromatixBpcTier;

typedef struct QcomCamChromatixBpcTable {
    uint32_t                tier_count;
    QcomCamChromatixBpcTier tiers[CHROMATIX_BPC_MAX_TIERS];
} QcomCamChromatixBpcTable;

typedef struct QcomCamChromatixDemosaic36 {
    uint16_t edge_det_weight_q8;
    uint16_t edge_det_noise_off_10b;
    uint16_t lambda_g_q8;
    uint16_t lambda_rb_q8;
    uint8_t  dis_dir_g;
    uint8_t  dis_dir_rb;
    uint8_t  en_dyna_clamp_g;
    uint8_t  en_dyna_clamp_rb;
} QcomCamChromatixDemosaic36;

typedef struct QcomCamChromatixXcfa {
    uint16_t edge_ratio_q8;
    uint16_t w_h_q8;
    uint16_t w_v_q8;
    uint16_t w_d_q8;
    uint16_t crosstalk_q8;
    uint16_t pdpc_fmax;
    uint16_t pdpc_fmin;
    uint16_t pdpc_offset;
    uint8_t  noise_lut[65];
} QcomCamChromatixXcfa;

typedef struct QcomCamChromatixAnrTier {
    uint32_t gain_q8;
    uint16_t y_thr;
    uint16_t c_thr;
    uint16_t y_bil;
    uint16_t c_bil;
    uint16_t pyr_edge[4];
} QcomCamChromatixAnrTier;

typedef struct QcomCamChromatixAnrTable {
    uint32_t                tier_count;
    QcomCamChromatixAnrTier tiers[CHROMATIX_ANR_MAX_TIERS];
} QcomCamChromatixAnrTable;

typedef struct QcomCamChromatixTfTier {
    uint32_t gain_q8;
    uint16_t blend_y_max;
    uint16_t blend_y_min;
    uint8_t  lightweight;
    uint8_t  pad[3];
} QcomCamChromatixTfTier;

typedef struct QcomCamChromatixTfTable {
    uint32_t               tier_count;
    QcomCamChromatixTfTier tiers[CHROMATIX_TF_MAX_TIERS];
} QcomCamChromatixTfTable;

typedef struct QcomCamChromatixAsfTier {
    uint32_t gain_q8;
    int16_t  kernel_half[5];
    uint16_t l1_gain_raw_q8;
    uint16_t l1_gain_eff_q8; /* With SharpnessCompensateRatio (0.45x Wide/Ultra) */
    int16_t  l1_clamp_pos;
    int16_t  l1_clamp_neg;
    uint16_t l2_gain_q8;
    uint16_t pad;
} QcomCamChromatixAsfTier;

typedef struct QcomCamChromatixAsfTable {
    uint16_t                comp_ratio_q8;
    uint16_t                tier_count;
    QcomCamChromatixAsfTier tiers[CHROMATIX_ASF_MAX_TIERS];
} QcomCamChromatixAsfTable;

typedef struct QcomCamChromatixLtmEntry {
    uint16_t lux_lo;
    uint16_t lux_hi;
    uint32_t gain_lo_q8;
    uint32_t gain_hi_q8;
    uint16_t master_scale_q8;
    uint16_t dark_boost_q8;
    uint16_t bright_suppress_q8;
    uint16_t shift_scale_q8;
} QcomCamChromatixLtmEntry;

typedef struct QcomCamChromatixLtmTable {
    uint32_t                 count;
    QcomCamChromatixLtmEntry entries[CHROMATIX_LTM_MAX_ENTRIES];
} QcomCamChromatixLtmTable;

typedef struct QcomCamChromatixTmcEntry {
    uint16_t lux_lo;
    uint16_t lux_hi;
    uint16_t dark_boost_q8;
    uint16_t bright_sup_q8;
    uint16_t curve_x_q8[6];
    uint16_t curve_y_q8[6];
} QcomCamChromatixTmcEntry;

typedef struct QcomCamChromatixTmcTable {
    uint32_t                 count;
    QcomCamChromatixTmcEntry entries[CHROMATIX_TMC_MAX_ENTRIES];
} QcomCamChromatixTmcTable;

typedef struct QcomCamRefPt {
    uint16_t rg_q10;
    uint16_t bg_q10;
    uint16_t cct_k;
} QcomCamRefPt;

typedef struct QcomCamSensorCalD50 {
    uint16_t cct_k;
    uint16_t rg_q10;
    uint16_t bg_q10;
} QcomCamSensorCalD50;

typedef struct QcomCamCcmAnchor {
    uint16_t cct_k;
    int16_t  m[9];
} QcomCamCcmAnchor;

typedef struct QcomCamAwbTempConv {
    uint16_t conv_speed_q8;
    uint16_t frame_count;
    uint16_t hysteresis_q10;
    uint16_t iir_in_q10;
    uint16_t iir_out_q10;
    uint16_t sat_thresh_10b;
} QcomCamAwbTempConv;

typedef struct QcomCamAwbIlluPt {
    uint16_t cct_lo;
    uint16_t cct_hi;
    uint16_t weight_q8;
} QcomCamAwbIlluPt;

typedef struct QcomCamAwbIlluTier {
    uint16_t        lux_lo;
    uint16_t        lux_hi;
    uint16_t        pt_count;
    uint16_t        pad;
    QcomCamAwbIlluPt pts[CHROMATIX_ILLU_MAX_PTS];
} QcomCamAwbIlluTier;

typedef struct QcomCamAwbDistPt {
    int16_t  d_lo_q10;
    int16_t  d_hi_q10;
    uint16_t weight_q8;
} QcomCamAwbDistPt;

typedef struct QcomCamAwbDistBand {
    uint16_t        cct_lo;
    uint16_t        cct_hi;
    QcomCamAwbDistPt pts[5];
} QcomCamAwbDistBand;

typedef struct QcomCamAwbDistTier {
    uint16_t          lux_lo;
    uint16_t          lux_hi;
    uint16_t          band_count;
    uint16_t          pad;
    QcomCamAwbDistBand bands[CHROMATIX_DIST_MAX_BANDS];
} QcomCamAwbDistTier;

typedef struct QcomCamAwbDistTable {
    uint32_t          tier_count;
    QcomCamAwbDistTier tiers[CHROMATIX_DIST_MAX_TIERS];
} QcomCamAwbDistTable;

typedef struct QcomCamAwbZoneBox {
    uint16_t rg_min_q10;
    uint16_t rg_max_q10;
    uint16_t bg_min_q10;
    uint16_t bg_max_q10;
} QcomCamAwbZoneBox;

typedef struct QcomCamAwbMlczTable {
    QcomCamAwbZoneBox day_detect[2];
    QcomCamAwbZoneBox fl_detect[2];
    QcomCamAwbZoneBox yellow_mlcz[5];
    uint16_t          atten_q8;
    uint16_t          pad;
} QcomCamAwbMlczTable;

typedef struct QcomCamAeFrameSaPt {
    uint16_t lux_lo;
    uint16_t lux_hi;
    uint8_t  target_flat;
    uint8_t  target_contrast;
} QcomCamAeFrameSaPt;

typedef struct QcomCamAeFrameSaTable {
    uint32_t           count;
    QcomCamAeFrameSaPt pts[CHROMATIX_AE_FRAME_MAX_PTS];
} QcomCamAeFrameSaTable;

typedef struct QcomCamAeSatPrevPt {
    uint16_t lux_lo;
    uint16_t lux_hi;
    uint8_t  upper_lo;
    uint8_t  upper_hi;
} QcomCamAeSatPrevPt;

typedef struct QcomCamAeSatPrevTable {
    uint32_t           count;
    QcomCamAeSatPrevPt pts[CHROMATIX_AE_SAT_MAX_PTS];
} QcomCamAeSatPrevTable;

typedef struct QcomCamAeDarkPrevPt {
    uint16_t lux_lo;
    uint16_t lux_hi;
    uint16_t dark_floor_q4;
    uint8_t  target_ceil;
    uint8_t  pad;
} QcomCamAeDarkPrevPt;

typedef struct QcomCamAeDarkPrevTable {
    uint32_t            count;
    QcomCamAeDarkPrevPt pts[CHROMATIX_AE_DARK_MAX_PTS];
} QcomCamAeDarkPrevTable;

typedef struct QcomCamAeExpKnee {
    uint32_t gain_q8;
    uint32_t exp_time_ns;
} QcomCamAeExpKnee;

typedef struct QcomCamAeExpTable {
    uint32_t         count;
    QcomCamAeExpKnee knees[CHROMATIX_AE_EXP_MAX_KNEES];
} QcomCamAeExpTable;

typedef struct QcomCamAeConvParams {
    uint16_t rate_up_q8;
    uint16_t rate_down_q8;
    uint16_t step_min_q8;
    uint16_t step_max_q8;
    uint16_t settle_tol_luma8;
    uint16_t afd_default_hz;
    uint16_t afd_frame_skip;
    uint16_t afd_default_fps;
} QcomCamAeConvParams;

/* 1. Gain-adaptive Black Level (demuxblklevel14_ife_v2 + bls12_ife_v2) */
static const QcomCamChromatixBlsTable kChromatixBls[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (bls12_14b=15360) */
    { 15360U, 10U, {
        { 256U, { 64U, 64U, 64U, 64U } },
        { 512U, { 64U, 64U, 64U, 64U } },
        { 1024U, { 64U, 64U, 64U, 64U } },
        { 2048U, { 64U, 64U, 64U, 64U } },
        { 4096U, { 64U, 65U, 65U, 64U } },
        { 8192U, { 64U, 65U, 65U, 64U } },
        { 16384U, { 64U, 65U, 65U, 64U } },
        { 24576U, { 64U, 65U, 65U, 64U } },
        { 32768U, { 64U, 65U, 65U, 64U } },
        { 65536U, { 64U, 65U, 65U, 64U } },
    } },
    /* QCOM_CAM_FRONT: OV32C (bls12_14b=16352) */
    { 16352U, 8U, {
        { 256U, { 2U, 2U, 2U, 2U } },
        { 1024U, { 2U, 2U, 2U, 2U } },
        { 4096U, { 2U, 2U, 2U, 2U } },
        { 12288U, { 2U, 2U, 1U, 2U } },
        { 15360U, { 2U, 2U, 2U, 2U } },
        { 19200U, { 1U, 1U, 2U, 1U } },
        { 24576U, { 2U, 2U, 2U, 2U } },
        { 30720U, { 1U, 2U, 2U, 2U } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (bls12_14b=15360) */
    { 15360U, 8U, {
        { 256U, { 65U, 65U, 65U, 66U } },
        { 512U, { 65U, 64U, 65U, 64U } },
        { 1024U, { 65U, 66U, 64U, 65U } },
        { 2048U, { 66U, 66U, 66U, 66U } },
        { 4096U, { 66U, 67U, 65U, 66U } },
        { 8192U, { 67U, 65U, 66U, 66U } },
        { 16384U, { 66U, 67U, 68U, 67U } },
        { 24576U, { 65U, 65U, 66U, 67U } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (bls12_14b=15360) */
    { 15360U, 8U, {
        { 256U, { 64U, 64U, 64U, 65U } },
        { 512U, { 64U, 65U, 65U, 65U } },
        { 1024U, { 65U, 66U, 67U, 67U } },
        { 2048U, { 65U, 68U, 69U, 68U } },
        { 4096U, { 66U, 70U, 71U, 71U } },
        { 8192U, { 66U, 70U, 71U, 71U } },
        { 16384U, { 66U, 70U, 71U, 71U } },
        { 24576U, { 66U, 70U, 71U, 71U } },
    } },
};

/* 2. PDPC defect/PD pixel thresholds (pdpc15_ife_v2 + pdpc31_ife_v2) */
static const QcomCamChromatixPdpc kChromatixPdpc[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 128U, 32U, 10240U, 10240U, 128U, 32U, 96U, 32U, 20U, 2000U },
    /* QCOM_CAM_FRONT: OV32C */
    { 128U, 32U, 10240U, 10240U, 128U, 32U, 96U, 32U, 20U, 2000U },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 128U, 32U, 10240U, 10240U, 128U, 32U, 96U, 32U, 20U, 2000U },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 128U, 32U, 10240U, 10240U, 128U, 32U, 65U, 63U, 64U, 256U },
};

/* 3. Gain-adaptive BPC + Bayer ABF 4.1 (bpcabf41_ife_v2) */
static const QcomCamChromatixBpcTable kChromatixBpc[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 8U, {
        { 256U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 5U, 14U, 19U, 23U, 26U, 29U, 31U, 31U, 31U } },
        { 486U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 6U, 18U, 25U, 30U, 34U, 38U, 41U, 41U, 41U } },
        { 998U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 8U, 25U, 34U, 41U, 47U, 53U, 57U, 57U, 57U } },
        { 2022U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 11U, 33U, 46U, 56U, 64U, 71U, 77U, 77U, 77U } },
        { 4070U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 16U, 47U, 65U, 79U, 91U, 101U, 110U, 110U, 110U } },
        { 7936U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 22U, 66U, 90U, 109U, 126U, 140U, 152U, 152U, 152U } },
        { 16128U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 31U, 94U, 129U, 157U, 180U, 201U, 217U, 217U, 217U } },
        { 18176U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 35U, 104U, 143U, 173U, 199U, 222U, 240U, 240U, 240U } },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 9U, {
        { 256U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 3U, 10U, 14U, 17U, 20U, 22U, 24U, 24U, 24U } },
        { 461U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 4U, 12U, 16U, 20U, 22U, 25U, 27U, 27U, 27U } },
        { 973U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 5U, 15U, 21U, 26U, 29U, 33U, 36U, 36U, 36U } },
        { 1997U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 7U, 21U, 29U, 36U, 41U, 46U, 49U, 49U, 49U } },
        { 4019U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 8U, 24U, 33U, 40U, 46U, 51U, 55U, 55U, 55U } },
        { 8064U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 11U, 33U, 45U, 54U, 62U, 70U, 75U, 75U, 75U } },
        { 11776U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 13U, 39U, 54U, 66U, 76U, 84U, 91U, 91U, 91U } },
        { 15872U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 15U, 47U, 64U, 78U, 89U, 99U, 107U, 107U, 107U } },
        { 23040U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 160U, 154U, 3U, { 19U, 58U, 80U, 97U, 112U, 125U, 135U, 135U, 135U } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 7U, {
        { 256U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 4U, 12U, 17U, 21U, 24U, 26U, 28U, 28U, 28U } },
        { 486U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 5U, 16U, 22U, 27U, 31U, 34U, 37U, 37U, 37U } },
        { 998U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 7U, 22U, 30U, 37U, 42U, 47U, 51U, 51U, 51U } },
        { 2022U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 10U, 31U, 42U, 51U, 59U, 65U, 71U, 71U, 71U } },
        { 4070U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 14U, 43U, 59U, 71U, 82U, 91U, 99U, 99U, 99U } },
        { 7936U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 21U, 62U, 85U, 103U, 119U, 132U, 143U, 143U, 143U } },
        { 16128U, 16U, 16U, 3U, 3U, 256U, 80U, 32U, 512U, 154U, 3U, { 30U, 91U, 125U, 152U, 174U, 194U, 210U, 210U, 210U } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 10U, {
        { 256U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 205U, 3U, { 4U, 12U, 16U, 20U, 23U, 25U, 27U, 27U, 27U } },
        { 507U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 205U, 3U, { 5U, 16U, 22U, 26U, 30U, 34U, 36U, 36U, 36U } },
        { 1019U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 3U, { 7U, 21U, 29U, 36U, 41U, 46U, 49U, 49U, 49U } },
        { 2043U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 3U, { 10U, 30U, 41U, 49U, 57U, 63U, 68U, 68U, 68U } },
        { 5115U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 3U, { 14U, 43U, 59U, 71U, 82U, 91U, 98U, 98U, 98U } },
        { 10235U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 128U, { 19U, 56U, 77U, 93U, 107U, 119U, 129U, 129U, 129U } },
        { 15360U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 128U, { 23U, 70U, 96U, 117U, 134U, 149U, 161U, 161U, 161U } },
        { 21248U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 102U, 255U, { 29U, 86U, 118U, 143U, 164U, 183U, 198U, 198U, 198U } },
        { 30720U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 102U, 255U, { 83U, 124U, 171U, 207U, 238U, 265U, 287U, 287U, 287U } },
        { 35840U, 16U, 16U, 3U, 3U, 256U, 68U, 60U, 512U, 154U, 255U, { 46U, 69U, 94U, 114U, 132U, 147U, 159U, 159U, 159U } },
    } },
};

/* 4. Directional Demosaic 3.6 thresholds (demosaic36_ife_v2) */
static const QcomCamChromatixDemosaic36 kChromatixDemosaic36[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 26U, 8U, 128U, 0U, 0U, 0U, 1U, 0U },
    /* QCOM_CAM_FRONT: OV32C */
    { 26U, 8U, 128U, 0U, 0U, 0U, 1U, 0U },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 26U, 8U, 128U, 0U, 0U, 0U, 1U, 0U },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 26U, 8U, 128U, 0U, 0U, 0U, 1U, 0U },
};

/* 5. Quad-Bayer Remosaic (xcfaremosaic20_sfe_v2 + xcfapdpc20_sfe_v2, IMX800 50MP & OV32C 32MP) */
static const QcomCamChromatixXcfa kChromatixXcfa QCOM_CAM_RO_DATA = {
    384U, 63U, 135U, 56U, 60U,
    96U, 32U, 20U,
    {
          0U,   6U,   9U,  11U,  12U,  14U,  15U,  16U,  18U,  19U,  20U,  21U,  22U,  23U,  24U,  24U,
         25U,  26U,  27U,  27U,  28U,  29U,  30U,  30U,  31U,  32U,  32U,  33U,  33U,  34U,  35U,  35U,
         36U,  36U,  37U,  37U,  38U,  39U,  39U,  40U,  40U,  41U,  41U,  42U,  42U,  43U,  43U,  44U,
         44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,  44U,
         44U,
    }
};

/* 6. Gain-adaptive spatial luma/chroma denoise (anr14_ipe_v2) */
static const QcomCamChromatixAnrTable kChromatixAnr[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 8U, {
        { 256U, 8U, 3U, 12U, 3U, { 16U, 32U, 48U, 64U } },
        { 486U, 9U, 3U, 12U, 3U, { 16U, 32U, 48U, 64U } },
        { 998U, 12U, 4U, 15U, 4U, { 17U, 34U, 51U, 69U } },
        { 2022U, 17U, 5U, 21U, 5U, { 19U, 38U, 56U, 75U } },
        { 4070U, 24U, 6U, 31U, 7U, { 20U, 40U, 60U, 81U } },
        { 7936U, 43U, 12U, 56U, 11U, { 20U, 40U, 60U, 82U } },
        { 16128U, 43U, 12U, 56U, 11U, { 20U, 40U, 60U, 82U } },
        { 18176U, 38U, 11U, 49U, 10U, { 20U, 40U, 60U, 82U } },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 9U, {
        { 256U, 6U, 6U, 7U, 6U, { 16U, 32U, 48U, 64U } },
        { 461U, 6U, 6U, 7U, 7U, { 16U, 32U, 48U, 64U } },
        { 973U, 7U, 8U, 9U, 7U, { 16U, 32U, 48U, 64U } },
        { 1997U, 8U, 8U, 11U, 8U, { 16U, 33U, 49U, 66U } },
        { 3789U, 11U, 11U, 15U, 10U, { 17U, 34U, 51U, 67U } },
        { 7629U, 21U, 21U, 28U, 20U, { 19U, 37U, 56U, 74U } },
        { 11469U, 22U, 23U, 32U, 21U, { 19U, 39U, 58U, 78U } },
        { 16077U, 32U, 30U, 46U, 28U, { 20U, 40U, 60U, 81U } },
        { 23040U, 40U, 38U, 56U, 36U, { 20U, 40U, 60U, 82U } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 8U, {
        { 256U, 6U, 3U, 8U, 3U, { 16U, 32U, 48U, 64U } },
        { 486U, 10U, 3U, 11U, 4U, { 17U, 34U, 50U, 67U } },
        { 998U, 15U, 4U, 14U, 4U, { 19U, 37U, 56U, 74U } },
        { 2022U, 21U, 6U, 21U, 5U, { 20U, 40U, 60U, 80U } },
        { 4070U, 30U, 8U, 30U, 7U, { 20U, 40U, 60U, 82U } },
        { 7936U, 46U, 11U, 45U, 10U, { 20U, 40U, 60U, 82U } },
        { 16128U, 57U, 14U, 57U, 13U, { 20U, 40U, 60U, 82U } },
        { 24320U, 78U, 14U, 57U, 13U, { 20U, 40U, 60U, 82U } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 8U, {
        { 256U, 8U, 3U, 12U, 3U, { 16U, 32U, 48U, 64U } },
        { 486U, 9U, 3U, 12U, 3U, { 16U, 32U, 48U, 64U } },
        { 998U, 12U, 4U, 15U, 4U, { 17U, 34U, 51U, 69U } },
        { 2022U, 17U, 5U, 21U, 5U, { 19U, 38U, 56U, 75U } },
        { 4070U, 24U, 6U, 31U, 7U, { 20U, 40U, 60U, 81U } },
        { 7936U, 43U, 12U, 56U, 11U, { 20U, 40U, 60U, 82U } },
        { 16128U, 43U, 12U, 56U, 11U, { 20U, 40U, 60U, 82U } },
        { 18176U, 38U, 11U, 49U, 10U, { 20U, 40U, 60U, 82U } },
    } },
};

/* 7. Gain-adaptive motion-gated temporal filter (tf22_ipe_v2) */
static const QcomCamChromatixTfTable kChromatixTf[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 8U, {
        { 256U, 100U, 30U, 1U, { 0U, 0U, 0U } },
        { 486U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 998U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 2022U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 4070U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 7936U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 16128U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 18176U, 100U, 30U, 0U, { 0U, 0U, 0U } },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 9U, {
        { 256U, 23U, 10U, 1U, { 0U, 0U, 0U } },
        { 461U, 36U, 15U, 1U, { 0U, 0U, 0U } },
        { 996U, 57U, 24U, 1U, { 0U, 0U, 0U } },
        { 1997U, 46U, 20U, 1U, { 0U, 0U, 0U } },
        { 4045U, 75U, 27U, 1U, { 0U, 0U, 0U } },
        { 8064U, 104U, 49U, 1U, { 0U, 0U, 0U } },
        { 11776U, 121U, 58U, 1U, { 0U, 0U, 0U } },
        { 15872U, 130U, 74U, 1U, { 0U, 0U, 0U } },
        { 23040U, 148U, 86U, 1U, { 0U, 0U, 0U } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 8U, {
        { 256U, 100U, 30U, 1U, { 0U, 0U, 0U } },
        { 486U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 998U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 2022U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 4070U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 7936U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 16128U, 100U, 30U, 0U, { 0U, 0U, 0U } },
        { 24320U, 100U, 30U, 0U, { 0U, 0U, 0U } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 1U, {
        { 256U, 100U, 30U, 1U, { 0U, 0U, 0U } },
    } },
};

/* 8. Gain-adaptive ASF 3.5 sharpening (asf35_ipe_v2 + 0.45x Wide/Ultra camxoverridesettings) */
static const QcomCamChromatixAsfTable kChromatixAsf[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (SharpnessCompensateRatio=0.45) */
    { 115U, 6U, {
        { 256U, { -25, -86, -173, -180, 1968 }, 797U, 359U, 12, -12, 141U, 0U },
        { 998U, { -57, -106, -132, 65, 1232 }, 571U, 257U, 20, -20, 128U, 0U },
        { 2022U, { -57, -106, -132, 65, 1232 }, 503U, 226U, 20, -20, 90U, 0U },
        { 4070U, { -57, -106, -132, 65, 1232 }, 457U, 205U, 24, -20, 77U, 0U },
        { 7936U, { -57, -106, -132, 65, 1232 }, 137U, 62U, 24, -20, 51U, 0U },
        { 16128U, { -67, -89, -46, 144, 736 }, 130U, 59U, 24, -20, 51U, 0U },
    } },
    /* QCOM_CAM_FRONT: OV32C (SharpnessCompensateRatio=1.00) */
    { 256U, 7U, {
        { 256U, { -25, -86, -173, -180, 1968 }, 256U, 256U, 20, -24, 38U, 0U },
        { 461U, { -25, -86, -173, -180, 1968 }, 256U, 256U, 20, -24, 38U, 0U },
        { 973U, { -25, -86, -173, -180, 1968 }, 154U, 154U, 20, -24, 26U, 0U },
        { 1997U, { -25, -86, -173, -180, 1968 }, 154U, 154U, 18, -20, 26U, 0U },
        { 3789U, { -25, -86, -173, -180, 1968 }, 102U, 102U, 18, -24, 26U, 0U },
        { 7629U, { -25, -86, -173, -180, 1968 }, 102U, 102U, 16, -24, 26U, 0U },
        { 11469U, { -25, -86, -173, -180, 1968 }, 77U, 77U, 16, -20, 26U, 0U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (SharpnessCompensateRatio=0.45) */
    { 115U, 6U, {
        { 256U, { -25, -86, -173, -180, 1968 }, 797U, 359U, 20, -20, 141U, 0U },
        { 998U, { -57, -106, -132, 65, 1232 }, 571U, 257U, 20, -20, 128U, 0U },
        { 2022U, { -57, -106, -132, 65, 1232 }, 503U, 226U, 20, -20, 90U, 0U },
        { 4070U, { -57, -106, -132, 65, 1232 }, 457U, 205U, 24, -20, 77U, 0U },
        { 7936U, { -57, -106, -132, 65, 1232 }, 137U, 62U, 24, -20, 51U, 0U },
        { 16128U, { -67, -89, -46, 144, 736 }, 130U, 59U, 24, -20, 51U, 0U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (SharpnessCompensateRatio=1.00) */
    { 256U, 6U, {
        { 256U, { -25, -86, -173, -180, 1968 }, 797U, 797U, 8, -8, 141U, 0U },
        { 998U, { -57, -106, -132, 65, 1232 }, 571U, 571U, 8, -8, 128U, 0U },
        { 2022U, { -57, -106, -132, 65, 1232 }, 503U, 503U, 20, -20, 90U, 0U },
        { 4070U, { -57, -106, -132, 65, 1232 }, 457U, 457U, 24, -20, 77U, 0U },
        { 7936U, { -57, -106, -132, 65, 1232 }, 137U, 137U, 24, -20, 51U, 0U },
        { 16128U, { -67, -89, -46, 144, 736 }, 130U, 130U, 24, -20, 51U, 0U },
    } },
};

/* 9. Lux-adaptive Local Tone Mapping (ltm20_ipe_v2) */
static const QcomCamChromatixLtmTable kChromatixLtm[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 7U, {
        { 1U, 135U, 0U, 512U, 410U, 256U, 230U, 333U },
        { 1U, 135U, 768U, 256000U, 333U, 230U, 230U, 333U },
        { 155U, 255U, 0U, 512U, 333U, 256U, 230U, 358U },
        { 155U, 255U, 768U, 256000U, 282U, 256U, 230U, 358U },
        { 275U, 350U, 0U, 256000U, 230U, 230U, 205U, 256U },
        { 370U, 450U, 0U, 256000U, 51U, 256U, 256U, 0U },
        { 480U, 1000U, 0U, 256000U, 0U, 256U, 256U, 0U },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 6U, {
        { 1U, 155U, 0U, 256000U, 230U, 128U, 256U, 26U },
        { 185U, 235U, 0U, 256000U, 230U, 128U, 256U, 26U },
        { 255U, 305U, 0U, 256000U, 230U, 128U, 256U, 0U },
        { 325U, 355U, 0U, 256000U, 77U, 26U, 256U, 0U },
        { 375U, 405U, 0U, 256000U, 77U, 26U, 0U, 0U },
        { 430U, 1000U, 0U, 256000U, 0U, 0U, 0U, 0U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 4U, {
        { 1U, 181U, 0U, 256000U, 425U, 282U, 256U, 384U },
        { 220U, 271U, 0U, 256000U, 384U, 256U, 256U, 297U },
        { 301U, 401U, 0U, 256000U, 51U, 256U, 256U, 256U },
        { 431U, 1000U, 0U, 256000U, 0U, 256U, 256U, 26U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 11U, {
        { 1U, 143U, 256U, 1254U, 384U, 205U, 230U, 358U },
        { 1U, 143U, 1280U, 2534U, 384U, 256U, 230U, 358U },
        { 1U, 143U, 2560U, 7680U, 333U, 205U, 205U, 358U },
        { 163U, 263U, 256U, 2534U, 333U, 256U, 230U, 358U },
        { 163U, 263U, 2560U, 7680U, 256U, 256U, 230U, 358U },
        { 283U, 373U, 256U, 1254U, 256U, 256U, 256U, 256U },
        { 283U, 373U, 1280U, 2534U, 77U, 51U, 256U, 205U },
        { 283U, 373U, 2560U, 7680U, 0U, 0U, 256U, 256U },
        { 393U, 463U, 256U, 2534U, 26U, 77U, 256U, 0U },
        { 393U, 463U, 2560U, 7680U, 0U, 0U, 256U, 0U },
        { 493U, 1000U, 256U, 7680U, 0U, 0U, 256U, 0U },
    } },
};

/* 10. Tone Mapping / DRC curves (tmc14_sw_v2) */
static const QcomCamChromatixTmcTable kChromatixTmc[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 12U, {
        { 0U, 65U, 64U, 51U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 128U, 230U, 233U, 253U, 256U } },
        { 0U, 65U, 38U, 26U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 128U, 230U, 233U, 253U, 256U } },
        { 80U, 135U, 115U, 72U, { 90U, 141U, 179U, 205U, 230U, 256U }, { 90U, 123U, 230U, 233U, 253U, 256U } },
        { 80U, 135U, 44U, 26U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 84U, 128U, 243U, 246U, 253U, 256U } },
        { 155U, 215U, 128U, 77U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 141U, 238U, 246U, 253U, 256U } },
        { 155U, 215U, 90U, 26U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 154U, 243U, 246U, 248U, 256U } },
        { 240U, 280U, 118U, 115U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 154U, 243U, 246U, 253U, 256U } },
        { 240U, 280U, 115U, 90U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 148U, 243U, 246U, 253U, 256U } },
        { 305U, 345U, 97U, 72U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 146U, 243U, 246U, 253U, 256U } },
        { 305U, 345U, 64U, 46U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 146U, 243U, 246U, 253U, 256U } },
        { 365U, 380U, 84U, 90U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 141U, 243U, 246U, 253U, 256U } },
        { 365U, 380U, 51U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 146U, 243U, 246U, 253U, 256U } },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 6U, {
        { 1U, 155U, 0U, 0U, { 102U, 154U, 179U, 205U, 230U, 256U }, { 77U, 77U, 255U, 255U, 256U, 256U } },
        { 185U, 235U, 0U, 0U, { 102U, 154U, 179U, 205U, 230U, 256U }, { 77U, 77U, 255U, 255U, 256U, 256U } },
        { 255U, 305U, 0U, 0U, { 128U, 166U, 179U, 205U, 230U, 256U }, { 77U, 77U, 154U, 188U, 222U, 256U } },
        { 325U, 365U, 0U, 0U, { 102U, 166U, 205U, 222U, 234U, 256U }, { 51U, 51U, 255U, 255U, 256U, 256U } },
        { 385U, 415U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 51U, 51U, 255U, 255U, 256U, 256U } },
        { 435U, 1000U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 77U, 255U, 255U, 256U, 256U } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 10U, {
        { 1U, 69U, 230U, 230U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 118U, 255U, 255U, 256U, 256U } },
        { 119U, 169U, 230U, 169U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 92U, 237U, 245U, 253U, 256U } },
        { 219U, 269U, 205U, 154U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 118U, 232U, 248U, 256U, 256U } },
        { 319U, 330U, 92U, 92U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 118U, 255U, 255U, 256U, 256U } },
        { 390U, 883U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 54U, 74U, 255U, 255U, 256U, 256U } },
        { 1U, 69U, 220U, 154U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 128U, 255U, 255U, 256U, 256U } },
        { 119U, 176U, 195U, 67U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 118U, 209U, 211U, 229U, 256U } },
        { 219U, 269U, 169U, 154U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 125U, 222U, 230U, 233U, 256U } },
        { 300U, 330U, 101U, 92U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 77U, 102U, 255U, 255U, 256U, 256U } },
        { 390U, 883U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 36U, 74U, 232U, 255U, 256U, 256U } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 12U, {
        { 0U, 78U, 38U, 64U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 148U, 255U, 255U, 256U, 256U } },
        { 93U, 143U, 26U, 51U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 84U, 128U, 255U, 255U, 256U, 256U } },
        { 93U, 143U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 84U, 128U, 255U, 255U, 256U, 256U } },
        { 93U, 143U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 64U, 90U, 255U, 255U, 256U, 256U } },
        { 163U, 223U, 128U, 115U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 154U, 255U, 255U, 256U, 256U } },
        { 253U, 293U, 128U, 115U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 90U, 148U, 255U, 255U, 256U, 256U } },
        { 323U, 363U, 13U, 51U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 64U, 115U, 255U, 255U, 256U, 256U } },
        { 373U, 398U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 51U, 77U, 166U, 212U, 230U, 256U } },
        { 408U, 423U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 26U, 38U, 146U, 200U, 230U, 256U } },
        { 408U, 423U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 13U, 38U, 146U, 200U, 230U, 256U } },
        { 443U, 463U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 26U, 38U, 154U, 179U, 230U, 256U } },
        { 443U, 463U, 0U, 0U, { 77U, 141U, 179U, 205U, 230U, 256U }, { 5U, 23U, 154U, 179U, 230U, 256U } },
    } },
};

/* 11. Legacy 256-entry sRGB 2.2 LUT & official 257-knot Chromatix gamma15_ipe_v2 curves */
static const uint8_t kGammaLut[256] QCOM_CAM_RO_DATA = {
      0U,  13U,  22U,  28U,  34U,  38U,  42U,  46U,  50U,  53U,  56U,  59U,  61U,  64U,  66U,  69U,
     71U,  73U,  75U,  77U,  79U,  81U,  83U,  85U,  86U,  88U,  90U,  92U,  93U,  95U,  96U,  98U,
     99U, 101U, 102U, 104U, 105U, 106U, 108U, 109U, 110U, 112U, 113U, 114U, 115U, 117U, 118U, 119U,
    120U, 121U, 122U, 124U, 125U, 126U, 127U, 128U, 129U, 130U, 131U, 132U, 133U, 134U, 135U, 136U,
    137U, 138U, 139U, 140U, 141U, 142U, 143U, 144U, 145U, 146U, 147U, 148U, 148U, 149U, 150U, 151U,
    152U, 153U, 154U, 155U, 155U, 156U, 157U, 158U, 159U, 159U, 160U, 161U, 162U, 163U, 163U, 164U,
    165U, 166U, 167U, 167U, 168U, 169U, 170U, 170U, 171U, 172U, 173U, 173U, 174U, 175U, 175U, 176U,
    177U, 178U, 178U, 179U, 180U, 180U, 181U, 182U, 182U, 183U, 184U, 184U, 185U, 186U, 186U, 187U,
    188U, 188U, 189U, 190U, 190U, 191U, 192U, 192U, 193U, 193U, 194U, 195U, 195U, 196U, 197U, 197U,
    198U, 198U, 199U, 200U, 200U, 201U, 201U, 202U, 203U, 203U, 204U, 204U, 205U, 206U, 206U, 207U,
    207U, 208U, 208U, 209U, 210U, 210U, 211U, 211U, 212U, 212U, 213U, 213U, 214U, 215U, 215U, 216U,
    216U, 217U, 217U, 218U, 218U, 219U, 219U, 220U, 220U, 221U, 222U, 222U, 223U, 223U, 224U, 224U,
    225U, 225U, 226U, 226U, 227U, 227U, 228U, 228U, 229U, 229U, 230U, 230U, 231U, 231U, 232U, 232U,
    233U, 233U, 234U, 234U, 235U, 235U, 236U, 236U, 237U, 237U, 238U, 238U, 238U, 239U, 239U, 240U,
    240U, 241U, 241U, 242U, 242U, 243U, 243U, 244U, 244U, 245U, 245U, 246U, 246U, 246U, 247U, 247U,
    248U, 248U, 249U, 249U, 250U, 250U, 251U, 251U, 251U, 252U, 252U, 253U, 253U, 254U, 254U, 255U,
};

static const uint8_t kChromatixGamma[QCOM_CAM_SENSOR_COUNT][257] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 gamma15_ipe_v2 */
    {
          0U,   3U,   6U,   8U,  11U,  14U,  17U,  20U,  23U,  26U,  29U,  31U,  34U,  37U,  40U,  43U,
         46U,  49U,  52U,  55U,  58U,  60U,  63U,  66U,  69U,  72U,  74U,  77U,  80U,  82U,  85U,  87U,
         90U,  92U,  95U,  97U, 100U, 102U, 105U, 107U, 109U, 111U, 113U, 115U, 117U, 119U, 121U, 123U,
        125U, 127U, 128U, 130U, 132U, 133U, 135U, 137U, 138U, 140U, 141U, 142U, 144U, 145U, 147U, 148U,
        149U, 150U, 152U, 153U, 154U, 155U, 157U, 158U, 159U, 160U, 161U, 162U, 164U, 165U, 166U, 167U,
        168U, 169U, 170U, 171U, 172U, 173U, 174U, 175U, 176U, 178U, 179U, 180U, 181U, 182U, 183U, 184U,
        184U, 185U, 186U, 187U, 188U, 189U, 190U, 191U, 191U, 192U, 193U, 194U, 194U, 195U, 196U, 197U,
        197U, 198U, 198U, 199U, 200U, 200U, 201U, 201U, 202U, 203U, 203U, 204U, 205U, 205U, 206U, 206U,
        207U, 208U, 208U, 209U, 209U, 210U, 211U, 211U, 212U, 212U, 213U, 213U, 214U, 214U, 215U, 215U,
        216U, 216U, 217U, 217U, 218U, 218U, 219U, 220U, 220U, 220U, 221U, 221U, 222U, 222U, 223U, 223U,
        224U, 224U, 225U, 225U, 225U, 226U, 226U, 227U, 227U, 228U, 228U, 228U, 229U, 229U, 230U, 230U,
        231U, 231U, 232U, 232U, 232U, 233U, 233U, 234U, 234U, 235U, 235U, 235U, 236U, 236U, 236U, 237U,
        237U, 238U, 238U, 238U, 239U, 239U, 239U, 240U, 240U, 240U, 241U, 241U, 241U, 242U, 242U, 242U,
        243U, 243U, 243U, 244U, 244U, 244U, 244U, 245U, 245U, 245U, 245U, 246U, 246U, 246U, 247U, 247U,
        247U, 247U, 248U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U, 250U, 250U, 250U, 251U, 251U,
        251U, 251U, 252U, 252U, 252U, 252U, 253U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U, 255U,
        255U,
    },
    /* QCOM_CAM_FRONT: OV32C gamma15_ipe_v2 */
    {
          0U,   3U,   7U,  10U,  14U,  17U,  21U,  24U,  27U,  31U,  34U,  38U,  41U,  44U,  48U,  51U,
         54U,  57U,  60U,  63U,  66U,  69U,  72U,  75U,  78U,  80U,  83U,  85U,  87U,  89U,  92U,  94U,
         96U,  98U, 100U, 102U, 104U, 106U, 108U, 109U, 111U, 113U, 115U, 117U, 119U, 121U, 122U, 124U,
        126U, 128U, 129U, 131U, 133U, 134U, 136U, 138U, 139U, 141U, 142U, 144U, 145U, 146U, 148U, 149U,
        150U, 152U, 153U, 154U, 155U, 156U, 157U, 158U, 159U, 160U, 161U, 162U, 163U, 164U, 165U, 166U,
        167U, 168U, 169U, 170U, 170U, 171U, 172U, 173U, 174U, 175U, 176U, 177U, 177U, 178U, 179U, 180U,
        181U, 182U, 182U, 183U, 184U, 185U, 185U, 186U, 187U, 188U, 188U, 189U, 190U, 190U, 191U, 192U,
        193U, 193U, 194U, 195U, 195U, 196U, 197U, 197U, 198U, 199U, 199U, 200U, 200U, 201U, 202U, 202U,
        203U, 204U, 204U, 205U, 206U, 206U, 207U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 211U, 212U,
        212U, 213U, 213U, 214U, 214U, 215U, 215U, 216U, 216U, 217U, 217U, 217U, 218U, 218U, 219U, 219U,
        220U, 220U, 221U, 221U, 222U, 222U, 222U, 223U, 223U, 224U, 224U, 225U, 225U, 226U, 226U, 226U,
        227U, 227U, 228U, 228U, 229U, 229U, 229U, 230U, 230U, 231U, 231U, 231U, 232U, 232U, 233U, 233U,
        233U, 234U, 234U, 235U, 235U, 235U, 236U, 236U, 237U, 237U, 237U, 238U, 238U, 239U, 239U, 239U,
        240U, 240U, 240U, 241U, 241U, 241U, 242U, 242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 245U,
        245U, 245U, 246U, 246U, 246U, 247U, 247U, 247U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U,
        250U, 250U, 251U, 251U, 251U, 252U, 252U, 252U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U,
        255U,
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 gamma15_ipe_v2 */
    {
          0U,   3U,   6U,  10U,  13U,  15U,  18U,  21U,  23U,  26U,  28U,  31U,  33U,  36U,  38U,  41U,
         43U,  46U,  48U,  51U,  53U,  55U,  58U,  60U,  63U,  65U,  67U,  70U,  72U,  74U,  76U,  79U,
         81U,  83U,  85U,  88U,  90U,  92U,  94U,  96U,  99U, 101U, 103U, 105U, 107U, 109U, 111U, 113U,
        115U, 117U, 119U, 121U, 122U, 124U, 126U, 128U, 129U, 131U, 133U, 134U, 136U, 137U, 139U, 141U,
        142U, 144U, 145U, 146U, 148U, 149U, 150U, 152U, 153U, 154U, 156U, 157U, 158U, 160U, 161U, 162U,
        163U, 165U, 166U, 167U, 168U, 169U, 170U, 171U, 172U, 173U, 175U, 176U, 177U, 178U, 179U, 180U,
        181U, 182U, 183U, 184U, 185U, 186U, 186U, 187U, 188U, 189U, 190U, 191U, 191U, 192U, 193U, 194U,
        194U, 195U, 196U, 197U, 197U, 198U, 199U, 199U, 200U, 201U, 202U, 202U, 203U, 204U, 204U, 205U,
        206U, 207U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 211U, 212U, 212U, 213U, 213U, 214U, 214U,
        215U, 215U, 216U, 216U, 217U, 217U, 218U, 218U, 219U, 219U, 219U, 220U, 220U, 221U, 221U, 222U,
        222U, 223U, 223U, 223U, 224U, 224U, 225U, 225U, 226U, 226U, 226U, 227U, 227U, 228U, 228U, 229U,
        229U, 229U, 230U, 230U, 231U, 231U, 231U, 232U, 232U, 232U, 233U, 233U, 234U, 234U, 234U, 235U,
        235U, 235U, 236U, 236U, 237U, 237U, 237U, 238U, 238U, 238U, 239U, 239U, 239U, 240U, 240U, 240U,
        241U, 241U, 241U, 242U, 242U, 242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 245U, 245U, 245U,
        246U, 246U, 246U, 246U, 247U, 247U, 247U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U, 250U,
        250U, 251U, 251U, 251U, 251U, 252U, 252U, 252U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U,
        255U,
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 gamma15_ipe_v2 */
    {
          0U,   4U,   7U,  11U,  14U,  17U,  20U,  23U,  26U,  28U,  31U,  34U,  36U,  39U,  42U,  44U,
         47U,  50U,  52U,  55U,  58U,  60U,  63U,  65U,  68U,  71U,  73U,  76U,  78U,  81U,  83U,  85U,
         88U,  90U,  92U,  95U,  97U,  99U, 101U, 104U, 106U, 108U, 110U, 112U, 115U, 117U, 119U, 121U,
        123U, 125U, 127U, 128U, 130U, 132U, 134U, 135U, 137U, 139U, 140U, 142U, 144U, 145U, 147U, 148U,
        150U, 151U, 153U, 154U, 156U, 157U, 158U, 160U, 161U, 163U, 164U, 165U, 167U, 168U, 169U, 171U,
        172U, 173U, 175U, 176U, 177U, 178U, 180U, 181U, 182U, 183U, 184U, 185U, 187U, 188U, 189U, 190U,
        191U, 192U, 193U, 194U, 195U, 196U, 197U, 198U, 199U, 200U, 201U, 202U, 202U, 203U, 204U, 205U,
        205U, 206U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 212U, 212U, 213U, 214U, 214U, 215U, 216U,
        216U, 217U, 218U, 218U, 219U, 219U, 220U, 221U, 221U, 222U, 222U, 223U, 223U, 224U, 224U, 225U,
        225U, 226U, 226U, 226U, 227U, 227U, 228U, 228U, 229U, 229U, 229U, 230U, 230U, 231U, 231U, 232U,
        232U, 233U, 233U, 234U, 234U, 234U, 235U, 235U, 236U, 236U, 236U, 237U, 237U, 237U, 238U, 238U,
        238U, 238U, 239U, 239U, 239U, 239U, 240U, 240U, 240U, 240U, 241U, 241U, 241U, 241U, 242U, 242U,
        242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 244U, 244U, 245U, 245U, 245U, 245U, 246U, 246U,
        246U, 246U, 247U, 247U, 247U, 247U, 248U, 248U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 249U,
        250U, 250U, 250U, 250U, 250U, 250U, 251U, 251U, 251U, 251U, 251U, 251U, 251U, 252U, 252U, 252U,
        252U, 252U, 252U, 253U, 253U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 254U, 254U, 255U, 255U,
        255U,
    },
};

/* 12. Official 5-CCT Chromatix cc14_ipe_v2 3x3 CCMs (Q10, exact row-sum == 1024) */
static const QcomCamCcmAnchor kChromatixCcm[QCOM_CAM_SENSOR_COUNT][5] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    {
        { 2500U, {  1212,   141,  -329,  -388,  1341,    71,   -67, -1593,  2684 } },
        { 3000U, {  1052,   -55,    27,  -417,  1252,   189,  -173,  -642,  1839 } },
        { 3900U, {  1395,  -369,    -2,  -127,  1068,    83,    87,  -798,  1735 } },
        { 5000U, {  1556,  -436,   -96,  -253,  1620,  -343,   -59,  -791,  1874 } },
        { 6500U, {  1629,  -484,  -121,  -197,  1471,  -250,     0,  -651,  1675 } },
    },
    /* QCOM_CAM_FRONT: OV32C */
    {
        { 2500U, {  2267,  -910,  -333,  -366,  1800,  -410,  -612,  -202,  1838 } },
        { 2925U, {  2621, -1122,  -475,  -265,  1857,  -568,  -494,  -165,  1683 } },
        { 3925U, {  2206, -1096,   -86,  -308,  1802,  -470,  -319,  -536,  1879 } },
        { 5125U, {  2255,  -862,  -369,  -357,  1775,  -394,  -253,  -409,  1686 } },
        { 6400U, {  2250,  -879,  -347,  -380,  1744,  -340,  -254,  -332,  1610 } },
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    {
        { 2500U, {  1312,  -628,   340,  -199,   956,   267,  -166, -1076,  2266 } },
        { 2975U, {  1340,  -460,   144,  -224,  1180,    68,   -99,  -968,  2091 } },
        { 3950U, {  1512,  -710,   222,  -236,  1350,   -90,   -76,  -682,  1782 } },
        { 5000U, {  1712,  -860,   172,  -122,  1305,  -159,   123,  -673,  1574 } },
        { 6500U, {  1706,  -771,    89,  -131,  1444,  -289,     2,  -554,  1576 } },
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    {
        { 2500U, {  1641,  -410,  -207,  -342,  1436,   -70,  -312,  -551,  1887 } },
        { 3000U, {  1394,  -257,  -113,  -333,  1490,  -133,  -170,  -637,  1831 } },
        { 3900U, {  1541,  -432,   -85,  -243,  1410,  -143,    14,  -721,  1731 } },
        { 5000U, {  1590,  -421,  -145,  -283,  1534,  -227,    28,  -754,  1750 } },
        { 6500U, {  1522,  -337,  -161,  -300,  1582,  -258,     1,  -659,  1682 } },
    },
};

/* 13. Official 10-illuminant Chromatix refPtV1 locus (Q10, cool -> warm) */
static const QcomCamRefPt kChromatixRefPts[QCOM_CAM_SENSOR_COUNT][10] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (refPtV1 eid=212) */
    {
        {  225U,  922U, 7500U }, /* D75 */
        {  373U,  680U, 6500U }, /* D65 */
        {  406U,  641U, 5500U }, /* D55 */
        {  475U,  573U, 5000U }, /* D50 */
        {  476U,  412U, 4200U }, /* CW */
        {  522U,  428U, 4000U }, /* TL84 */
        {  568U,  443U, 3500U }, /* U30 */
        {  756U,  365U, 2850U }, /* A */
        {  953U,  301U, 2300U }, /* H */
        { 1398U,  205U, 1900U }, /* LowK */
    },
    /* QCOM_CAM_FRONT: OV32C (refPtV1 eid=214) */
    {
        {  238U, 1098U, 7500U }, /* D75 */
        {  500U,  795U, 6500U }, /* D65 */
        {  544U,  733U, 5500U }, /* D55 */
        {  609U,  639U, 5000U }, /* D50 */
        {  621U,  500U, 4200U }, /* CW */
        {  640U,  494U, 4000U }, /* TL84 */
        {  659U,  489U, 3500U }, /* U30 */
        {  885U,  459U, 2850U }, /* A */
        { 1060U,  414U, 2300U }, /* H */
        { 1323U,  383U, 1900U }, /* LowK */
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (refPtV1 eid=214) */
    {
        {  228U, 1140U, 7500U }, /* D75 */
        {  435U,  823U, 6500U }, /* D65 */
        {  466U,  782U, 5500U }, /* D55 */
        {  561U,  678U, 5000U }, /* D50 */
        {  607U,  519U, 4200U }, /* CW */
        {  621U,  529U, 4000U }, /* TL84 */
        {  635U,  538U, 3500U }, /* U30 */
        {  916U,  457U, 2850U }, /* A */
        { 1167U,  389U, 2300U }, /* H */
        { 1485U,  273U, 1900U }, /* LowK */
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (refPtV1 eid=210) */
    {
        {  197U, 1058U, 7500U }, /* D75 */
        {  428U,  802U, 6500U }, /* D65 */
        {  466U,  751U, 5500U }, /* D55 */
        {  557U,  659U, 5000U }, /* D50 */
        {  559U,  477U, 4200U }, /* CW */
        {  600U,  500U, 4000U }, /* TL84 */
        {  641U,  523U, 3500U }, /* U30 */
        {  877U,  417U, 2850U }, /* A */
        { 1100U,  349U, 2300U }, /* H */
        { 1459U,  241U, 1900U }, /* LowK */
    },
};

/* 14. True Golden Module D50 Calibration (sensorCalV1 - fixes refPtV1[3] tint bias) */
static const QcomCamSensorCalD50 kChromatixSensorCalD50[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (0.48828 / 0.58594) */
    { 5000U, 500U, 600U },
    /* QCOM_CAM_FRONT: OV32C (0.61724 / 0.60673) */
    { 5000U, 632U, 621U },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (0.57617 / 0.66211) */
    { 5000U, 590U, 678U },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (0.55762 / 0.65918) */
    { 5000U, 571U, 675U },
};

/* 15. AWB temporal convergence (tmpConvV1), IIR (temporalAWBV1), & BG saturation (bgStatsConfigV1) */
static const QcomCamAwbTempConv kChromatixAwbTempConv[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 154U, 30U, 12U, 251U, 522U, 964U },
    /* QCOM_CAM_FRONT: OV32C */
    { 154U, 30U, 12U, 251U, 522U, 964U },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 154U, 30U, 12U, 251U, 522U, 964U },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 154U, 30U, 12U, 251U, 522U, 964U },
};

/* 16. Multi-zone AWB illuminant prior weights (SFIlluWVV1: outdoor / indoor / low-light) */
static const QcomCamAwbIlluTier kChromatixAwbIllu[QCOM_CAM_SENSOR_COUNT][3] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    {
        { 0U, 75U, 13U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1750U, 0U },
            { 1900U, 2200U, 0U },
            { 2500U, 2800U, 0U },
            { 3000U, 3200U, 0U },
            { 3500U, 3700U, 13U },
            { 4000U, 4200U, 20U },
            { 4800U, 5200U, 256U },
            { 5500U, 5700U, 205U },
            { 6100U, 6400U, 102U },
            { 6800U, 7200U, 26U },
            { 7500U, 8000U, 3U },
            { 8500U, 12000U, 0U },
        } },
        { 296U, 306U, 15U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1700U, 0U },
            { 2100U, 2250U, 3U },
            { 2300U, 2450U, 5U },
            { 2600U, 2700U, 77U },
            { 2900U, 3300U, 90U },
            { 3600U, 3800U, 128U },
            { 4100U, 4300U, 205U },
            { 4600U, 5000U, 218U },
            { 5500U, 5900U, 256U },
            { 6100U, 6600U, 205U },
            { 7000U, 7500U, 154U },
            { 8000U, 8500U, 51U },
            { 9500U, 10000U, 0U },
            { 11000U, 12000U, 0U },
        } },
        { 536U, 999U, 13U, 0U, {
            { 0U, 1500U, 0U },
            { 1550U, 1750U, 51U },
            { 1900U, 2200U, 77U },
            { 2500U, 2800U, 102U },
            { 3000U, 3200U, 128U },
            { 3500U, 3800U, 192U },
            { 4100U, 4500U, 230U },
            { 4800U, 5200U, 256U },
            { 5500U, 5900U, 179U },
            { 6100U, 6600U, 77U },
            { 7000U, 7500U, 0U },
            { 8000U, 8500U, 0U },
            { 9000U, 12000U, 0U },
        } },
    },
    /* QCOM_CAM_FRONT: OV32C */
    {
        { 0U, 1U, 14U, 0U, {
            { 0U, 2000U, 8U },
            { 2200U, 2400U, 15U },
            { 2550U, 2650U, 15U },
            { 2750U, 2950U, 15U },
            { 3200U, 3500U, 15U },
            { 3750U, 4200U, 15U },
            { 4400U, 4600U, 51U },
            { 4800U, 5100U, 154U },
            { 5300U, 5600U, 102U },
            { 5900U, 6200U, 77U },
            { 6400U, 6600U, 51U },
            { 6900U, 7100U, 38U },
            { 7400U, 7600U, 26U },
            { 7800U, 12000U, 3U },
        } },
        { 270U, 271U, 15U, 0U, {
            { 0U, 2000U, 8U },
            { 2200U, 2400U, 12U },
            { 2550U, 2650U, 14U },
            { 2750U, 2950U, 15U },
            { 3200U, 3500U, 15U },
            { 3750U, 3900U, 15U },
            { 4050U, 4200U, 15U },
            { 4400U, 4600U, 20U },
            { 4800U, 5100U, 26U },
            { 5300U, 5600U, 20U },
            { 5900U, 6200U, 15U },
            { 6400U, 6600U, 13U },
            { 6900U, 7100U, 12U },
            { 7400U, 7600U, 10U },
            { 7800U, 12000U, 3U },
        } },
        { 470U, 500U, 15U, 0U, {
            { 0U, 2000U, 8U },
            { 2200U, 2400U, 12U },
            { 2550U, 2650U, 14U },
            { 2750U, 2950U, 15U },
            { 3200U, 3500U, 15U },
            { 3750U, 3900U, 15U },
            { 4050U, 4200U, 15U },
            { 4400U, 4600U, 20U },
            { 4800U, 5100U, 26U },
            { 5300U, 5600U, 20U },
            { 5900U, 6200U, 15U },
            { 6400U, 6600U, 13U },
            { 6900U, 7100U, 12U },
            { 7400U, 7600U, 10U },
            { 7800U, 12000U, 3U },
        } },
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    {
        { 0U, 80U, 14U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1750U, 0U },
            { 1900U, 2200U, 0U },
            { 2500U, 2800U, 0U },
            { 3000U, 3200U, 0U },
            { 3500U, 3800U, 0U },
            { 4000U, 4200U, 51U },
            { 4400U, 4600U, 90U },
            { 4900U, 5200U, 256U },
            { 5600U, 6000U, 3U },
            { 6200U, 6600U, 3U },
            { 7000U, 7500U, 0U },
            { 8000U, 8500U, 0U },
            { 9000U, 12000U, 0U },
        } },
        { 255U, 306U, 14U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1750U, 3U },
            { 1900U, 2300U, 8U },
            { 2600U, 2800U, 38U },
            { 3000U, 3200U, 77U },
            { 3500U, 3800U, 128U },
            { 4000U, 4200U, 179U },
            { 4400U, 4600U, 230U },
            { 4900U, 5200U, 256U },
            { 5600U, 6000U, 205U },
            { 6200U, 6600U, 154U },
            { 7000U, 7500U, 77U },
            { 8000U, 8500U, 26U },
            { 9500U, 12000U, 3U },
        } },
        { 522U, 999U, 14U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1750U, 51U },
            { 1900U, 2200U, 77U },
            { 2500U, 2800U, 102U },
            { 3000U, 3200U, 128U },
            { 3500U, 3800U, 179U },
            { 4000U, 4200U, 205U },
            { 4400U, 4600U, 230U },
            { 4900U, 5200U, 256U },
            { 5600U, 5900U, 166U },
            { 6200U, 6600U, 77U },
            { 7000U, 7500U, 3U },
            { 8000U, 8500U, 0U },
            { 9000U, 12000U, 0U },
        } },
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    {
        { 0U, 105U, 13U, 0U, {
            { 0U, 1500U, 0U },
            { 1650U, 1750U, 0U },
            { 1900U, 2200U, 0U },
            { 2500U, 2800U, 0U },
            { 3000U, 3200U, 0U },
            { 3500U, 3700U, 13U },
            { 4000U, 4200U, 20U },
            { 4800U, 5100U, 256U },
            { 5400U, 5700U, 166U },
            { 6100U, 6400U, 90U },
            { 7000U, 7500U, 26U },
            { 8000U, 8500U, 3U },
            { 9000U, 12000U, 0U },
        } },
        { 255U, 300U, 16U, 0U, {
            { 0U, 1500U, 0U },
            { 1800U, 1950U, 0U },
            { 2200U, 2400U, 1U },
            { 2600U, 3000U, 13U },
            { 3300U, 3500U, 97U },
            { 3700U, 3900U, 102U },
            { 4100U, 4300U, 128U },
            { 4500U, 4700U, 154U },
            { 4900U, 5100U, 179U },
            { 5200U, 5300U, 256U },
            { 5400U, 5700U, 166U },
            { 5800U, 6300U, 102U },
            { 6700U, 7200U, 77U },
            { 7700U, 8200U, 38U },
            { 9200U, 9700U, 26U },
            { 9800U, 12000U, 0U },
        } },
        { 495U, 999U, 14U, 0U, {
            { 0U, 1200U, 0U },
            { 1300U, 1500U, 51U },
            { 1550U, 1750U, 77U },
            { 1900U, 2200U, 128U },
            { 2400U, 2800U, 179U },
            { 3000U, 3200U, 205U },
            { 3500U, 3800U, 230U },
            { 4100U, 4500U, 256U },
            { 4800U, 5200U, 218U },
            { 5500U, 5900U, 154U },
            { 6100U, 6600U, 102U },
            { 7000U, 7500U, 26U },
            { 8000U, 8500U, 0U },
            { 9000U, 12000U, 0U },
        } },
    },
};

/* 17. Multi-zone AWB Planckian-locus distance weights (SFDistWVV1) */
static const QcomCamAwbDistTable kChromatixAwbDist[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 3U, {
        { 0U, 206U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 2400U, 2800U, { { -588, -67, 0U }, { -61, -56, 128U }, { -51, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 3000U, 3400U, { { -588, -77, 0U }, { -72, -67, 128U }, { -61, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 3600U, 3800U, { { -588, -94, 0U }, { -82, -72, 128U }, { -61, 72, 256U }, { 82, 92, 128U }, { 102, 598, 0U } } },
        } },
        { 226U, 336U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1700U, 2400U, { { -588, -77, 0U }, { -67, -61, 128U }, { -51, 72, 256U }, { 82, 92, 128U }, { 102, 588, 0U } } },
            { 2600U, 2800U, { { -588, -92, 0U }, { -82, -77, 128U }, { -67, 51, 256U }, { 61, 67, 128U }, { 77, 588, 0U } } },
            { 3000U, 3300U, { { -588, -92, 0U }, { -82, -77, 128U }, { -67, 51, 256U }, { 61, 67, 128U }, { 77, 588, 0U } } },
        } },
        { 376U, 456U, 4U, 0U, {
            { 0U, 1500U, { { -588, -164, 0U }, { -159, -154, 0U }, { -148, 77, 0U }, { 82, 92, 0U }, { 102, 588, 0U } } },
            { 1600U, 1700U, { { -588, -164, 0U }, { -159, -154, 128U }, { -148, 77, 256U }, { 82, 92, 128U }, { 102, 588, 0U } } },
            { 1800U, 2400U, { { -588, -164, 0U }, { -159, -154, 128U }, { -148, 77, 256U }, { 82, 92, 128U }, { 102, 588, 0U } } },
            { 2600U, 2800U, { { -588, -159, 0U }, { -154, -148, 128U }, { -143, 102, 256U }, { 113, 123, 128U }, { 133, 588, 0U } } },
        } },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 5U, {
        { 0U, 115U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1650U, 1750U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 1850U, 2000U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 2200U, 2400U, { { -588, -77, 0U }, { -67, -61, 128U }, { -51, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
        } },
        { 130U, 200U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1650U, 1750U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 1850U, 2000U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 2200U, 2400U, { { -588, -77, 0U }, { -67, -61, 128U }, { -51, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
        } },
        { 215U, 335U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1650U, 1750U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 1850U, 2000U, { { -588, -61, 0U }, { -57, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 2200U, 2400U, { { -588, -77, 0U }, { -67, -61, 128U }, { -51, 51, 256U }, { 61, 72, 128U }, { 82, 588, 0U } } },
        } },
        { 375U, 385U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1650U, 1750U, { { -588, -82, 0U }, { -77, -72, 128U }, { -67, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 1850U, 2000U, { { -588, -82, 0U }, { -77, -72, 128U }, { -67, 47, 256U }, { 59, 65, 128U }, { 71, 588, 0U } } },
            { 2200U, 2400U, { { -588, -87, 0U }, { -82, -72, 128U }, { -67, 47, 256U }, { 59, 69, 128U }, { 79, 588, 0U } } },
        } },
        { 405U, 500U, 4U, 0U, {
            { 0U, 1500U, { { -588, -82, 0U }, { -76, -71, 0U }, { -52, 51, 0U }, { 71, 76, 0U }, { 82, 588, 0U } } },
            { 1650U, 1750U, { { -588, -82, 0U }, { -76, -71, 128U }, { -52, 51, 256U }, { 71, 76, 128U }, { 82, 588, 0U } } },
            { 1850U, 2000U, { { -588, -82, 0U }, { -76, -71, 128U }, { -52, 51, 256U }, { 71, 76, 128U }, { 82, 588, 0U } } },
            { 2200U, 2400U, { { -588, -108, 0U }, { -87, -77, 128U }, { -61, 47, 256U }, { 59, 69, 128U }, { 87, 588, 0U } } },
        } },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 3U, {
        { 0U, 230U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 2400U, 2800U, { { -588, -67, 0U }, { -56, -51, 128U }, { -46, 47, 256U }, { 59, 65, 128U }, { 70, 584, 0U } } },
            { 3000U, 3400U, { { -588, -77, 0U }, { -72, -67, 128U }, { -61, 77, 256U }, { 82, 87, 128U }, { 92, 584, 0U } } },
            { 3600U, 3800U, { { -588, -94, 0U }, { -82, -72, 128U }, { -61, 205, 256U }, { 205, 225, 128U }, { 256, 588, 0U } } },
        } },
        { 240U, 310U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1800U, 2400U, { { -588, -97, 0U }, { -87, -82, 128U }, { -72, 51, 256U }, { 61, 72, 128U }, { 82, 588, 0U } } },
            { 2600U, 2800U, { { -588, -92, 0U }, { -82, -77, 128U }, { -67, 46, 256U }, { 51, 61, 128U }, { 77, 588, 0U } } },
            { 3000U, 3300U, { { -588, -92, 0U }, { -82, -77, 128U }, { -67, 56, 256U }, { 67, 77, 128U }, { 87, 588, 0U } } },
        } },
        { 340U, 440U, 4U, 0U, {
            { 0U, 1500U, { { -588, -108, 0U }, { -92, -82, 0U }, { -77, 102, 0U }, { 113, 118, 0U }, { 123, 588, 0U } } },
            { 1600U, 1700U, { { -588, -108, 0U }, { -92, -82, 128U }, { -77, 102, 256U }, { 113, 118, 128U }, { 123, 588, 0U } } },
            { 1800U, 2400U, { { -588, -108, 0U }, { -92, -82, 128U }, { -77, 102, 256U }, { 113, 118, 128U }, { 123, 588, 0U } } },
            { 2600U, 2800U, { { -588, -128, 0U }, { -108, -97, 128U }, { -92, 102, 256U }, { 113, 123, 128U }, { 133, 588, 0U } } },
        } },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 4U, {
        { 1U, 156U, 4U, 0U, {
            { 0U, 1500U, { { -588, -61, 0U }, { -57, -51, 0U }, { -46, 47, 0U }, { 59, 65, 0U }, { 71, 588, 0U } } },
            { 1600U, 1700U, { { -588, -77, 0U }, { -67, -61, 26U }, { -51, 47, 51U }, { 59, 65, 26U }, { 71, 588, 0U } } },
            { 1800U, 2400U, { { -588, -72, 0U }, { -61, -51, 77U }, { -41, 41, 154U }, { 51, 61, 77U }, { 71, 588, 0U } } },
            { 2600U, 2800U, { { -588, -61, 0U }, { -56, -51, 128U }, { -41, 41, 256U }, { 51, 61, 128U }, { 71, 588, 0U } } },
        } },
        { 180U, 306U, 4U, 0U, {
            { 0U, 1500U, { { -588, -77, 0U }, { -67, -61, 0U }, { -51, 51, 0U }, { 61, 67, 0U }, { 77, 588, 0U } } },
            { 1600U, 1700U, { { -588, -77, 0U }, { -67, -61, 51U }, { -51, 51, 128U }, { 61, 67, 51U }, { 77, 588, 0U } } },
            { 1800U, 2400U, { { -588, -61, 0U }, { -51, -46, 128U }, { -41, 51, 256U }, { 61, 67, 128U }, { 77, 588, 0U } } },
            { 2600U, 2800U, { { -588, -92, 0U }, { -82, -77, 128U }, { -67, 51, 256U }, { 61, 67, 128U }, { 77, 588, 0U } } },
        } },
        { 326U, 360U, 4U, 0U, {
            { 0U, 1500U, { { -588, -108, 0U }, { -92, -82, 0U }, { -77, 51, 0U }, { 67, 72, 0U }, { 87, 588, 0U } } },
            { 1600U, 1700U, { { -588, -108, 0U }, { -92, -82, 128U }, { -77, 51, 256U }, { 67, 72, 128U }, { 87, 588, 0U } } },
            { 1800U, 2400U, { { -588, -118, 0U }, { -113, -102, 128U }, { -92, 61, 256U }, { 77, 87, 128U }, { 108, 588, 0U } } },
            { 2600U, 2800U, { { -588, -123, 0U }, { -113, -102, 128U }, { -92, 61, 256U }, { 77, 87, 128U }, { 108, 588, 0U } } },
        } },
        { 368U, 900U, 4U, 0U, {
            { 0U, 1500U, { { -588, -159, 0U }, { -138, -128, 0U }, { -118, 51, 0U }, { 67, 72, 0U }, { 87, 588, 0U } } },
            { 1600U, 1700U, { { -588, -159, 0U }, { -138, -128, 128U }, { -118, 51, 256U }, { 67, 72, 128U }, { 87, 588, 0U } } },
            { 1800U, 2400U, { { -588, -159, 0U }, { -138, -128, 128U }, { -118, 61, 256U }, { 67, 72, 128U }, { 87, 588, 0U } } },
            { 2600U, 2800U, { { -588, -159, 0U }, { -138, -128, 128U }, { -118, 61, 256U }, { 77, 87, 128U }, { 108, 588, 0U } } },
        } },
    } },
};

/* 18. Misleading Color Zone detection & yellow rejection (SFMLCZV1, spec §2.8.4) */
static const QcomCamAwbMlczTable kChromatixAwbMlcz[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    {
        { {  362U,  588U,  471U,  696U }, {  520U,  684U,  459U,  664U } },
        { {  687U,  810U,  331U,  443U }, {  797U,  930U,  356U,  469U } },
        { {  543U,  727U,  246U,  410U }, {  660U,  855U,  189U,  364U }, {  778U,  983U,  159U,  333U }, {  891U, 1116U,  133U,  297U }, {  599U,  753U,  353U,  486U } },
        64U, 0U /* 0.25x yellow MLC attenuation when daylight cells > 10% */
    },
    /* QCOM_CAM_FRONT: OV32C */
    {
        { {  458U,  743U,  488U,  721U }, {  658U,  865U,  475U,  687U } },
        { {  869U, 1024U,  342U,  459U }, { 1007U, 1175U,  369U,  486U } },
        { {  686U,  919U,  254U,  424U }, {  835U, 1081U,  196U,  376U }, {  984U, 1243U,  164U,  345U }, { 1126U, 1411U,  138U,  307U }, {  757U,  951U,  366U,  504U } },
        64U, 0U /* 0.25x yellow MLC attenuation when daylight cells > 10% */
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    {
        { {  428U,  694U,  532U,  787U }, {  614U,  807U,  518U,  750U } },
        { {  811U,  956U,  374U,  501U }, {  940U, 1097U,  403U,  530U } },
        { {  640U,  858U,  278U,  463U }, {  779U, 1009U,  214U,  411U }, {  918U, 1160U,  179U,  376U }, { 1051U, 1317U,  150U,  336U }, {  707U,  888U,  399U,  550U } },
        64U, 0U /* 0.25x yellow MLC attenuation when daylight cells > 10% */
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    {
        { {  414U,  671U,  530U,  783U }, {  594U,  781U,  516U,  746U } },
        { {  785U,  925U,  372U,  499U }, {  910U, 1062U,  401U,  528U } },
        { {  620U,  830U,  276U,  461U }, {  754U,  976U,  213U,  409U }, {  889U, 1123U,  179U,  374U }, { 1017U, 1275U,  150U,  334U }, {  684U,  860U,  397U,  547U } },
        64U, 0U /* 0.25x yellow MLC attenuation when daylight cells > 10% */
    },
};

/* 19. Official Chromatix 16x16 Center-Weighted AE metering matrix (Q8: 0..256) */
static const uint16_t kChromatixAeCenter16x16[16][16] QCOM_CAM_RO_DATA = {
    {  26U,  26U,  28U,  29U,  32U,  34U,  35U,  36U,  36U,  35U,  34U,  32U,  29U,  28U,  26U,  26U },
    {  26U,  27U,  30U,  34U,  38U,  42U,  46U,  48U,  48U,  46U,  42U,  38U,  34U,  30U,  27U,  26U },
    {  28U,  30U,  36U,  46U,  57U,  67U,  75U,  80U,  80U,  75U,  67U,  57U,  46U,  36U,  30U,  28U },
    {  29U,  34U,  46U,  64U,  84U, 104U, 119U, 127U, 127U, 119U, 104U,  84U,  64U,  46U,  34U,  29U },
    {  32U,  38U,  57U,  84U, 115U, 145U, 169U, 182U, 182U, 169U, 145U, 115U,  84U,  57U,  38U,  32U },
    {  34U,  42U,  67U, 104U, 145U, 185U, 217U, 234U, 234U, 217U, 185U, 145U, 104U,  67U,  42U,  34U },
    {  35U,  46U,  75U, 119U, 169U, 217U, 254U, 256U, 256U, 254U, 217U, 169U, 119U,  75U,  46U,  35U },
    {  36U,  48U,  80U, 127U, 182U, 234U, 256U, 256U, 256U, 256U, 234U, 182U, 127U,  80U,  48U,  36U },
    {  36U,  48U,  80U, 127U, 182U, 234U, 256U, 256U, 256U, 256U, 234U, 182U, 127U,  80U,  48U,  36U },
    {  35U,  46U,  75U, 119U, 169U, 217U, 254U, 256U, 256U, 254U, 217U, 169U, 119U,  75U,  46U,  35U },
    {  34U,  42U,  67U, 104U, 145U, 185U, 217U, 234U, 234U, 217U, 185U, 145U, 104U,  67U,  42U,  34U },
    {  32U,  38U,  57U,  84U, 115U, 145U, 169U, 182U, 182U, 169U, 145U, 115U,  84U,  57U,  38U,  32U },
    {  29U,  34U,  46U,  64U,  84U, 104U, 119U, 127U, 127U, 119U, 104U,  84U,  64U,  46U,  34U,  29U },
    {  28U,  30U,  36U,  46U,  57U,  67U,  75U,  80U,  80U,  75U,  67U,  57U,  46U,  36U,  30U,  28U },
    {  26U,  27U,  30U,  34U,  38U,  42U,  46U,  48U,  48U,  46U,  42U,  38U,  34U,  30U,  27U,  26U },
    {  26U,  26U,  28U,  29U,  32U,  34U,  35U,  36U,  36U,  35U,  34U,  32U,  29U,  28U,  26U,  26U },
};

/* 20. Lux-adaptive AE target luma (FrameSA*, 0..255 linear Bayer luma) */
static const QcomCamAeFrameSaTable kChromatixAeFrameSa[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (FrameSA_WideDefault1124) */
    { 9U, {
        {    0U,   70U,  54U,  46U },
        {   80U,  125U,  50U,  40U },
        {  180U,  250U,  49U,  36U },
        {  255U,  290U,  49U,  34U },
        {  315U,  343U,  45U,  34U },
        {  345U,  355U,  42U,  33U },
        {  375U,  415U,  38U,  32U },
        {  455U,  495U,  32U,  31U },
        {  525U, 1000U,  20U,  20U },
    } },
    /* QCOM_CAM_FRONT: OV32C (FrameSA) */
    { 7U, {
        {    0U,  140U,  75U,  55U },
        {  160U,  240U,  73U,  53U },
        {  260U,  320U,  66U,  45U },
        {  340U,  360U,  60U,  45U },
        {  380U,  415U,  53U,  40U },
        {  430U,  450U,  50U,  40U },
        {  460U,  900U,  40U,  35U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (FrameSA_DC_221117_1441) */
    { 8U, {
        {    0U,   70U,  60U,  60U },
        {   80U,  175U,  59U,  59U },
        {  180U,  230U,  58U,  58U },
        {  260U,  310U,  53U,  53U },
        {  320U,  370U,  48U,  48U },
        {  380U,  430U,  45U,  45U },
        {  440U,  530U,  42U,  42U },
        {  580U, 1000U,  35U,  35U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (FrameSA_PDM0_1111OTA1) */
    { 9U, {
        {    0U,   93U,  50U,  40U },
        {  103U,  133U,  50U,  40U },
        {  188U,  258U,  52U,  43U },
        {  263U,  293U,  52U,  40U },
        {  323U,  351U,  50U,  33U },
        {  353U,  363U,  50U,  25U },
        {  383U,  423U,  48U,  20U },
        {  463U,  503U,  35U,  15U },
        {  533U, 1000U,  25U,  15U },
    } },
};

/* 21. Highlight-protection upper luma bounds (SatPrevSA, 0..255 linear scale) */
static const QcomCamAeSatPrevTable kChromatixAeSatPrev[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 6U, {
        {    0U,   80U, 150U, 185U },
        {   90U,  100U, 120U, 185U },
        {  110U,  153U, 130U, 185U },
        {  170U,  195U, 130U, 190U },
        {  220U,  235U, 120U, 190U },
        {  245U,  260U, 130U, 210U },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 6U, {
        {    0U,  155U, 100U, 100U },
        {  185U,  235U, 105U, 105U },
        {  255U,  305U, 105U, 105U },
        {  325U,  355U, 105U, 105U },
        {  375U,  405U, 105U, 105U },
        {  415U,  455U, 105U, 105U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 6U, {
        {    0U,   85U, 150U, 180U },
        {   95U,  105U, 110U, 180U },
        {  115U,  160U, 100U, 170U },
        {  180U,  200U, 120U, 180U },
        {  230U,  240U, 120U, 180U },
        {  250U,  265U, 126U, 200U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 6U, {
        {    0U,   88U, 160U, 180U },
        {   98U,  108U, 125U, 180U },
        {  118U,  163U, 118U, 170U },
        {  183U,  203U, 120U, 195U },
        {  233U,  243U, 120U, 180U },
        {  253U,  268U, 126U, 200U },
    } },
};

/* 22. Dark-region shadow floor guard (DarkPrevSA, floor in Q4 linear 0..255) */
static const QcomCamAeDarkPrevTable kChromatixAeDarkPrev[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 6U, {
        {    0U,   70U, 115U,  70U, 0U },
        {   85U,  130U, 104U,  70U, 0U },
        {  145U,  165U, 104U,  70U, 0U },
        {  183U,  195U,  99U,  70U, 0U },
        {  215U,  240U,  96U,  70U, 0U },
        {  255U,  265U,  96U,  70U, 0U },
    } },
    /* QCOM_CAM_FRONT: OV32C */
    { 6U, {
        {    0U,  195U,  48U,  27U, 0U },
        {  225U,  275U,  48U,  27U, 0U },
        {  295U,  345U,  48U,  27U, 0U },
        {  365U,  405U,  48U,  27U, 0U },
        {  425U,  455U,  48U,  27U, 0U },
        {  475U,  505U,  48U,  27U, 0U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 6U, {
        {    0U,   80U, 120U,  70U, 0U },
        {   90U,  130U, 128U,  70U, 0U },
        {  150U,  170U, 115U,  70U, 0U },
        {  188U,  200U, 112U,  70U, 0U },
        {  220U,  240U,  96U,  70U, 0U },
        {  260U,  270U, 104U,  70U, 0U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 6U, {
        {    0U,   83U, 112U,  70U, 0U },
        {   93U,  133U, 112U,  70U, 0U },
        {  153U,  173U, 104U,  70U, 0U },
        {  191U,  203U,  96U,  70U, 0U },
        {  223U,  243U,  96U,  70U, 0U },
        {  263U,  273U, 104U,  70U, 0U },
    } },
};

/* 23. Official Chromatix DefaultExpTable 50/60 Hz anti-banding knee tables */
static const QcomCamAeExpTable kChromatixAeExpTable[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 (DefaultExpTable) */
    { 8U, {
        {    256U,      35627U },
        {   2048U,   10000000U },
        {   3072U,   20000000U },
        {  17408U,   40000000U },
        {  18432U,   40000000U },
        {  24576U,   50000000U },
        {  32768U,   60000000U },
        {  65536U,   70000000U },
    } },
    /* QCOM_CAM_FRONT: OV32C (DefaultExpTable) */
    { 9U, {
        {    256U,      51007U },
        {   1024U,   10000000U },
        {   2048U,   20000000U },
        {   6144U,   30000000U },
        {   8192U,   40000000U },
        {  12288U,   50000000U },
        {  15360U,   60000000U },
        {  19200U,   70000000U },
        {  40960U,  100000000U },
    } },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 (DefaultExpTable) */
    { 6U, {
        {    256U,      42008U },
        {   1536U,   20000000U },
        {   3072U,   30000000U },
        {   7680U,   40000000U },
        {  10752U,   60000000U },
        {  28160U,   70000000U },
    } },
    /* QCOM_CAM_REAR_TELE: S5K3K1 (Default) */
    { 8U, {
        {    256U,      45000U },
        {   1024U,   10000000U },
        {   1536U,   10000000U },
        {   2816U,   30000000U },
        {   4096U,   40000000U },
        {   5632U,   50000000U },
        {   7424U,   60000000U },
        {  24576U,   70000000U },
    } },
};

/* 24. AE convergence damping, settle tolerance, and AFD anti-banding parameters */
static const QcomCamAeConvParams kChromatixAeConv[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 */
    { 205U, 84U, 38U, 154U, 2U, 50U, 3U, 30U },
    /* QCOM_CAM_FRONT: OV32C */
    { 205U, 84U, 38U, 256U, 2U, 50U, 3U, 30U },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 */
    { 205U, 84U, 38U, 154U, 2U, 50U, 3U, 30U },
    /* QCOM_CAM_REAR_TELE: S5K3K1 */
    { 205U, 84U, 38U, 154U, 2U, 50U, 3U, 30U },
};

/* 25. Official 1/6-EV bias table (aecxev: -6.0..+6.0 EV in Q10, index 36 == 1024 == 0 EV) */
static const uint32_t kChromatixEvMultQ10[CHROMATIX_EV_TABLE_LEN] QCOM_CAM_RO_DATA = {
       16U,    18U,    20U,    23U,    25U,    29U,    32U,    36U,    40U,    45U,    51U,    57U,
       64U,    72U,    81U,    91U,   102U,   114U,   128U,   144U,   161U,   181U,   203U,   228U,
      256U,   287U,   323U,   362U,   406U,   456U,   512U,   575U,   645U,   724U,   813U,   912U,
     1024U,  1149U,  1290U,  1448U,  1625U,  1825U,  2048U,  2299U,  2580U,  2896U,  3251U,  3649U,
     4096U,  4598U,  5161U,  5793U,  6502U,  7298U,  8192U,  9195U, 10321U, 11585U, 13004U, 14596U,
    16384U, 18390U, 20643U, 23170U, 26008U, 29193U, 32768U, 36781U, 41285U, 46341U, 52016U, 58386U,
    65536U,
};

#endif /* QCOM_CAM_CHROMATIX_TABLES_H */
