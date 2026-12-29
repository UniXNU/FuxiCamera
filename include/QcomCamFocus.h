/*
 * QcomCamFocus.h - Pure-kernel VCM actuator (AK7314), OIS centering (BU24721 / BU24618),
 * EEPROM calibration reader/validator, and integer CDAF autofocus for Xiaomi 13 (fuxi).
 *
 * Grounded 1:1 in Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM sensormodule/EEPROM firmware
 * and MiCode fuxi-t-oss cam_ois/bu24721.c.
 */
#ifndef QCOM_CAM_FOCUS_H
#define QCOM_CAM_FOCUS_H

#include "QcomCamSensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Verified Xiaomi 13 (fuxi) 7-bit I2C subdevice addresses ---- */
#define FUXI_VCM_AK7314_ADDR7        0x0CU  /* 8-bit 0x18 (Wide CCI0 M1 & Tele CCI1 M0) */
#define FUXI_OIS_ROHM_ADDR7          0x3EU  /* 8-bit 0x7C (BU24721 / BU24618 on Wide & Tele) */
#define FUXI_OIS_FLASH_ADDR7         0x50U  /* 8-bit 0xA0 (BU24721 NVM flash — NEVER erase on normal boot!) */
#define FUXI_EEPROM_WIDE_ADDR7       0x51U  /* 8-bit 0xA2 (P24C128F / GT24P256F, CCI0 M1) */
#define FUXI_EEPROM_ULTRA_ADDR7      0x50U  /* 8-bit 0xA0 (GT24P64E, CCI0 M0) */
#define FUXI_EEPROM_TELE_ADDR7       0x54U  /* 8-bit 0xA8 (P24C64F, CCI1 M0) */
#define FUXI_EEPROM_FRONT_ADDR7      0x51U  /* 8-bit 0xA2 (GT24P64E, CCI1 M1) */

#define FUXI_VENDOR_ID_SUNNY         0x01U  /* Sunny Optical (Wide II 0x6F, Front 0x67) */
#define FUXI_VENDOR_ID_SEMCO         0x03U  /* SEMCO (Wide 0x6C, Tele 0x6B, Tele II 0x72) */
#define FUXI_VENDOR_ID_OFILM         0x07U  /* OFILM (Ultra 0x52) */

/* Official Xiaomi 13 sensormodule/EEPROM module IDs (auto-selects OIS & EEPROM variant) */
#define FUXI_MOD_ID_WIDE_SEMCO       0x6CU  /* Wide IMX800 Semco + BU24721 (flag 1, FW 0x1A8F025B, 10b VCM) */
#define FUXI_MOD_ID_WIDE_SUNNY_II    0x6FU  /* Wide IMX800 Sunny II + BU24721_2 (flag 4, FW 0x1A940043, 12b VCM) */
#define FUXI_MOD_ID_TELE_SEMCO       0x6BU  /* Tele S5K3K1 Semco + BU24721 (flag 2, FW 0x1A930253, 10b VCM) */
#define FUXI_MOD_ID_TELE_SEMCO_II    0x72U  /* Tele S5K3K1 Semco II + BU24618 (flag 0, SRAM 0x0006CEBF, 10b VCM) */

/* Official OS3.0.310.0 camera.ko BU24721 expected NVM FW versions */
#define FUXI_OIS_FW_WIDE_SEMCO       0x1A8F025BU /* customized_ois_flag = 1 */
#define FUXI_OIS_FW_TELE_SEMCO       0x1A930253U /* customized_ois_flag = 2 */
#define FUXI_OIS_FW_FLAG3            0x1A8F024BU /* customized_ois_flag = 3 */
#define FUXI_OIS_FW_WIDE_SUNNY_II    0x1A940043U /* customized_ois_flag = 4 */
#define FUXI_OIS_FW_BU24618_CSUM     0x0006CEBFU /* BU24618 SRAM poll 0xF008 checksum */

/* Official EEPROM OIS & AF-DAC Drift calibration block offsets */
#define FUXI_OIS_DRIFT_STEPS              9U
#define FUXI_OIS_BU24618_CALIB_WORDS      19U
#define FUXI_OIS_GYRO_OFFSET_ABS_MAX      250

#define FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG   0x2BD1U
#define FUXI_EEPROM_OIS_WIDE_SEMCO_START  0x2BD2U
#define FUXI_EEPROM_OIS_WIDE_SEMCO_END    0x2C14U
#define FUXI_EEPROM_OIS_WIDE_SEMCO_CSUM   0x2C15U
#define FUXI_EEPROM_OIS_WIDE_SEMCO_BYTES  (FUXI_EEPROM_OIS_WIDE_SEMCO_CSUM - FUXI_EEPROM_OIS_WIDE_SEMCO_FLAG + 1U) /* 69 B */

#define FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG   0x2B7EU
#define FUXI_EEPROM_OIS_WIDE_SUNNY_START  0x2B7FU
#define FUXI_EEPROM_OIS_WIDE_SUNNY_END    0x2BC8U
#define FUXI_EEPROM_OIS_WIDE_SUNNY_CSUM   0x2BC9U
#define FUXI_EEPROM_OIS_WIDE_SUNNY_BYTES  (FUXI_EEPROM_OIS_WIDE_SUNNY_CSUM - FUXI_EEPROM_OIS_WIDE_SUNNY_FLAG + 1U) /* 76 B */

#define FUXI_EEPROM_OIS_TELE_FLAG         0x170EU
#define FUXI_EEPROM_OIS_TELE_START        0x170FU
#define FUXI_EEPROM_OIS_TELE_END          0x1751U
#define FUXI_EEPROM_OIS_TELE_CSUM         0x1752U
#define FUXI_EEPROM_OIS_TELE_BYTES        (FUXI_EEPROM_OIS_TELE_CSUM - FUXI_EEPROM_OIS_TELE_FLAG + 1U) /* 69 B */

#define FUXI_EEPROM_DRIFT_WIDE_SEMCO_FLAG 0x2C24U
#define FUXI_EEPROM_DRIFT_WIDE_SEMCO_CSUM 0x2C49U
#define FUXI_EEPROM_DRIFT_TELE_FLAG       0x1761U
#define FUXI_EEPROM_DRIFT_TELE_CSUM       0x1786U
#define FUXI_EEPROM_DRIFT_BLK_BYTES       38U /* 1B flag + 36B payload + 1B csum */

/* Official 509 Hz Hall FIFO & QTimer timestamp constants (com.qti.ois.fuxi_*.so) */
#define FUXI_OIS_HALL_FIFO_REG_BU24721    0xF200U
#define FUXI_OIS_HALL_FIFO_REG_BU24618    0x6200U
#define FUXI_OIS_GYRO_RAW_REG_BU24721     0xF0E0U
#define FUXI_OIS_HALL_BURST_BYTES         52U
#define FUXI_OIS_HALL_MAX_SAMPLES         12U
#define FUXI_OIS_HALL_BATCH_CAP           40U /* 509.89 Hz samples over two frames at 30 fps, with margin */
#define FUXI_OIS_TICK_NS                  17667ULL   /* 0x4503 ns/tick (~56.60 kHz) */
#define FUXI_OIS_MAX_AGE_TICKS            112U       /* 0x70 (~1.979 ms max age) */
#define FUXI_OIS_SAMPLE_PERIOD_NS         1961200ULL /* 0x1DECF0 ns (~509.89 Hz) */
#define FUXI_OIS_MIN_GAP_NS               245150ULL  /* 0x3BD9E ns (1/8 sample period) */

#define FUXI_VCM_DAC_MIN             0U
#define FUXI_VCM_DAC_MAX             1023U
#define FUXI_VCM_DAC_MAX_12B         4095U
/* Used without a valid EEPROM AF block: sensormodule minDacofActuator / maxDacofActuator */
#define FUXI_VCM_DEFAULT_INF_DAC     0U
#define FUXI_VCM_DEFAULT_MACRO_DAC   1023U

#define FUXI_EEPROM_HDR_BYTES        84U    /* 0x0000..0x0053 covers Module + AF + AWB blocks */
#define FUXI_EEPROM_LSC_W            17U    /* Official 17x13 LSC mesh (221 nodes) */
#define FUXI_EEPROM_LSC_H            13U
#define FUXI_EEPROM_LSC_NODES        (FUXI_EEPROM_LSC_W * FUXI_EEPROM_LSC_H)
#define FUXI_EEPROM_LSC_OFF          0x0060U /* Valid flag [0x60]==1, sum[0x61..0x74C] -> [0x74D] */
#define FUXI_EEPROM_LSC_EXT_OFF      0x0750U /* IMX800 second mesh, same layout, checksum at 0x0E3D */
#define FUXI_EEPROM_LSC_DATA_OFF     0x0065U /* 221 * 8 B (R, Gr, Gb, B BE16) [0x65..0x74C] */
#define FUXI_EEPROM_LSC_CSUM_OFF     0x074DU
#define FUXI_EEPROM_LSC_BLK_BYTES    (FUXI_EEPROM_LSC_CSUM_OFF - FUXI_EEPROM_LSC_OFF + 1U) /* 1774 B */

/* Official Xiaomi 13 PDAF2D, IMX800 LRC/SPC, and IMX800 QSC EEPROM block layouts */
#define FUXI_EEPROM_PDAF_GM_W             17U
#define FUXI_EEPROM_PDAF_GM_H             13U
#define FUXI_EEPROM_PDAF_GM_NODES         (FUXI_EEPROM_PDAF_GM_W * FUXI_EEPROM_PDAF_GM_H) /* 221 */
#define FUXI_EEPROM_PDAF_DCC_W            8U
#define FUXI_EEPROM_PDAF_DCC_H            6U
#define FUXI_EEPROM_PDAF_DCC_NODES        (FUXI_EEPROM_PDAF_DCC_W * FUXI_EEPROM_PDAF_DCC_H) /* 48 */

#define FUXI_EEPROM_IMX800_PDAF_PRI_BASE  0x0E70U /* Primary PDAF2D: 0x0E70..0x1AB3 (3,140 B) */
#define FUXI_EEPROM_IMX800_PDAF_EXT_DELTA 0x3B61U /* Exact +0x3B61 mirror for 16:9 / 8K modes */
#define FUXI_EEPROM_IMX800_PDAF_EXT_BASE  (FUXI_EEPROM_IMX800_PDAF_PRI_BASE + FUXI_EEPROM_IMX800_PDAF_EXT_DELTA) /* 0x49D1 */
#define FUXI_EEPROM_IMX800_PDAF_BYTES     0x0C44U /* 0x1AB3 - 0x0E70 + 1 = 3,140 B */

#define FUXI_EEPROM_IMX800_LRC_FLAG       0x2572U /* IMX800 SPC/LRC: 0x2572..0x272F (446 B) */
#define FUXI_EEPROM_IMX800_LRC_DATA       0x2578U /* 432 B -> IMX800 reg 0x7E00 */
#define FUXI_EEPROM_IMX800_LRC_CSUM       0x272FU
#define FUXI_EEPROM_IMX800_LRC_BLK_BYTES  (FUXI_EEPROM_IMX800_LRC_CSUM - FUXI_EEPROM_IMX800_LRC_FLAG + 1U) /* 446 B */

#define FUXI_EEPROM_IMX800_QSC_FLAG       0x3C4CU /* IMX800 QSC: 0x3C4C..0x49CE (3,459 B) */
#define FUXI_EEPROM_IMX800_QSC_DATA       0x3C4EU /* 3,456 B -> IMX800 reg 0x1000 */
#define FUXI_EEPROM_IMX800_QSC_CSUM       0x49CEU
#define FUXI_EEPROM_IMX800_QSC_BLK_BYTES  (FUXI_EEPROM_IMX800_QSC_CSUM - FUXI_EEPROM_IMX800_QSC_FLAG + 1U) /* 3,459 B */

#define FUXI_EEPROM_OV32C_QSC_FLAG        0x1334U /* OV32C QSC: flag, checksum over 0x1335..0x1455, checksum at 0x1456 */
#define FUXI_EEPROM_OV32C_QSC_DATA        0x1336U
#define FUXI_EEPROM_OV32C_QSC_BLK_BYTES   0x123U

#define FUXI_EEPROM_S5K3K1_PDAF_BASE      0x0760U /* S5K3K1 PDAF2D: 0x0760..0x0B42 (995 B), SPC isAvailable=0! */
#define FUXI_EEPROM_S5K3K1_PDAF_CSUM      0x0B42U
#define FUXI_EEPROM_S5K3K1_PDAF_BYTES     (FUXI_EEPROM_S5K3K1_PDAF_CSUM - FUXI_EEPROM_S5K3K1_PDAF_BASE + 1U) /* 995 B */

/* Face region hysteresis */
#define FUXI_AF_FACE_HOLD_FRAMES          15U     /* Hold last face ROI 15 frames (~500 ms @ 30fps) */
#define FUXI_AF_FACE_DEADBAND_POS_Q16     1966U   /* 3% of 65536 center deadband */
#define FUXI_AF_FACE_DEADBAND_SIZE_Q16    5243U   /* 8% of 65536 size deadband */

typedef enum QcomCamOisChip {
    QCOM_CAM_OIS_NONE    = 0,
    QCOM_CAM_OIS_BU24721 = 1, /* Primary Wide & Tele OIS (0xF0xx bank, internal flash FW) */
    QCOM_CAM_OIS_BU24618 = 2, /* Second-source Tele II OIS (0x60xx bank, SRAM FW) */
} QcomCamOisChip;

typedef enum QcomCamOisVariant {
    QCOM_CAM_OIS_VARIANT_NONE            = 0,
    QCOM_CAM_OIS_VARIANT_WIDE_SEMCO      = 1, /* Wide IMX800 Semco + BU24721 (flag 1, mod 0x6C) */
    QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II   = 2, /* Wide IMX800 Sunny II + BU24721_2 (flag 4, mod 0x6F) */
    QCOM_CAM_OIS_VARIANT_TELE_SEMCO      = 3, /* Tele S5K3K1 Semco + BU24721 (flag 2, mod 0x6B) */
    QCOM_CAM_OIS_VARIANT_TELE_BU24618_II = 4, /* Tele S5K3K1 Semco II + BU24618 (flag 0, mod 0x72) */
} QcomCamOisVariant;

typedef enum QcomCamOisMode {
    QCOM_CAM_OIS_MODE_OFF       = 0, /* oisOffSettings (+ IMX800 oisSyncOffSettings) */
    QCOM_CAM_OIS_MODE_CENTER    = 1, /* centeringOnSettings (optical center hold) */
    QCOM_CAM_OIS_MODE_STABILIZE = 2, /* Active still stabilization (sceneFilterOff + enableOIS) */
    QCOM_CAM_OIS_MODE_STILL     = 2, /* Alias for QCOM_CAM_OIS_MODE_STABILIZE */
    QCOM_CAM_OIS_MODE_MOVIE     = 3, /* Active video panning (enableOIS + sceneFilterOn + sceneRangeOn) */
} QcomCamOisMode;

typedef struct QcomCamOisInfo {
    QcomCamOisChip    chip;
    QcomCamOisVariant variant;
    QcomCamOisMode    mode;
    uint8_t           gyro_is_master;
    uint8_t           cal_applied;
    uint8_t           fw_known;       /* 1 if FW matches OS3.0.310.0 LUT or BU24618 0x0006CEBF */
    uint8_t           pad;
    uint32_t          fw_version;     /* 0xF01C (BU24721) or 0x0006CEBF (BU24618) */
    uint16_t          default_gain_x; /* Default 0xF07A read during BU24721 init */
    uint16_t          default_gain_y; /* Default 0xF07C read during BU24721 init */
    uint32_t          init_err;
} QcomCamOisInfo;

/* Parsed EEPROM factory OIS calibration (gyro offset/gain, 9-step AF drift, 19W BU24618 block) */
typedef struct QcomCamOisCal {
    uint8_t           valid;         /* OIS block checksum valid & |gyro_offset| <= 250 */
    uint8_t           gain_valid;    /* Gyro gain X/Y available in EEPROM (Wide Semco / Tele) */
    uint8_t           drift_valid;   /* 9-step AF-DAC drift block checksum valid */
    uint8_t           bu24618_valid; /* 19-word BU24618 SRAM calib block (0x1712..0x1737) valid */
    QcomCamOisVariant variant;
    int16_t           gyro_offset_x;
    int16_t           gyro_offset_y;
    uint16_t          gyro_gain_x;
    uint16_t          gyro_gain_y;
    int16_t           drift_x[FUXI_OIS_DRIFT_STEPS];
    int16_t           drift_y[FUXI_OIS_DRIFT_STEPS];
    uint16_t          bu24618_words[FUXI_OIS_BU24618_CALIB_WORDS];
} QcomCamOisCal;

/* 509 Hz Hall FIFO sample + QTimer (CNTVCT_EL0 -> ns) timestamp */
typedef struct QcomCamOisHallSample {
    int16_t  hall_x;       /* Signed big-endian 16-bit raw Hall ADC count */
    int16_t  hall_y;       /* Signed big-endian 16-bit raw Hall ADC count */
    uint64_t timestamp_ns; /* QTimer nanosecond timestamp (shared with CSID SOF & QSH IMU) */
} QcomCamOisHallSample;

typedef struct QcomCamOisHallBatch {
    uint32_t             count;         /* 0..12 samples decoded */
    uint16_t             age_ticks;     /* Raw OIS timer age_ticks (17,667 ns/tick, <= 112) */
    uint64_t             qtime_read_ns; /* QTimer capture immediately before I2C burst read */
    uint64_t             latest_ts_ns;  /* Reconstructed QTimer timestamp of newest sample */
    QcomCamOisHallSample samples[FUXI_OIS_HALL_BATCH_CAP];
} QcomCamOisHallBatch;

/* Official com.qti.tuned.fuxi_*.bin eis15_sw OIS/EIS calibration (pure integer Q16) */
typedef struct QcomCamOisEisParams {
    uint32_t gyro_freq_hz;       /* 400 Hz */
    uint32_t ois_freq_hz;        /* 509 Hz */
    uint32_t ref_focal_len_px;   /* 1218 (Wide) / 3758 (Tele) */
    uint32_t ois_focal_len_um;   /* 5350 (Wide 5.35 mm) / 7060 (Tele 7.06 mm) */
    uint32_t ois_margin_q16;     /* 3932 (Wide 0.06) / 5243 (Tele 0.08) */
    int32_t  gyro_sof_offset_ns; /* -122000 ns (Wide) / -445000 ns (Tele) */
    int32_t  ois_sof_offset_ns;  /* -1513000 ns (Wide) / -374000 ns (Tele) */
    int32_t  hall_x_scale_q16;   /* -888 (Wide -0.0135491) / +2544 (Tele +0.0388130) */
    int32_t  hall_y_scale_q16;   /* -909 (Wide -0.0138726) / -2666 (Tele -0.0406746) */
} QcomCamOisEisParams;

/* BU24721 raw 8-byte gyro readback (0xF0E0) */
typedef struct QcomCamOisRawGyro {
    uint8_t raw[8];
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t status;
} QcomCamOisRawGyro;

#define FUXI_EEPROM_AF_POINTS 6U /* (0x42 - 0x2B + 1) / 4 */

/* Lens CMCapture is advised to take from 3x: by the subject distance, never or always the telephoto */
enum { QCOM_CAM_TELE_AUTO = 0, QCOM_CAM_TELE_NEVER = 1, QCOM_CAM_TELE_ALWAYS = 2 };
extern uint32_t qcom_cam_tele_choice;

/* Parsed factory calibration from Xiaomi 13 sensor EEPROM */
typedef struct QcomCamEepromCal {
    uint8_t       present;
    uint8_t       module_valid;
    uint8_t       af_valid;
    uint8_t       awb_valid;
    uint8_t       module_id;         /* hdr[0x01]: 0x6C/0x6F Wide, 0x6B/0x72 Tele, or vendorId 0x01/0x03/0x07 */
    uint8_t       vendor_id;         /* hdr[0x01]: 0x01=Sunny, 0x03=Semco, 0x07=Ofilm */
    uint8_t       sensor_id_tag;     /* hdr[0x0C]: 0x6C/0x6F Wide, 0x6B/0x72 Tele, 0x52 Ultra, 0x67 Front */
    uint8_t       vcm_data_bits;     /* 10 (shift 6, max 1023) or 12 (shift 4, max 4095 for Sunny Wide II) */
    uint8_t       vcm_shift;         /* 6 (10-bit) or 4 (12-bit) */
    uint8_t       pad;
    uint16_t      vcm_dac_max;       /* 1023 (10-bit) or 4095 (12-bit) */
    uint16_t      af_inf_dac;        /* Calibrated infinity DAC (0..vcm_dac_max) */
    uint16_t      af_macro_dac;      /* Calibrated macro DAC (0..vcm_dac_max) */
    uint8_t       af_point_cnt;      /* Distance points of the module, 0 when the block does not hold them */
    uint8_t       af_pad;
    uint16_t      af_point_dist[FUXI_EEPROM_AF_POINTS]; /* BE16 @ 0x2B + 4n, cm */
    uint16_t      af_point_dac[FUXI_EEPROM_AF_POINTS];  /* BE16 @ 0x2D + 4n */
    uint16_t      awb_rg_q10;        /* Module D50 R/G * 1024 (BE16 @ 0x4B) */
    uint16_t      awb_bg_q10;        /* Module D50 B/G * 1024 (BE16 @ 0x4D) */
    uint16_t      awb_gbgr_q10;      /* Module D50 Gb/Gr * 1024 (BE16 @ 0x4F) */
    uint32_t      read_err;
    QcomCamOisCal ois_cal;
} QcomCamEepromCal;

/* Parsed EEPROM PDAF2D map (17x13 GainMaps + 8x6 DCC + optional IMX800 OffsetMaps) */
typedef struct QcomCamPdafMap {
    uint8_t  valid;
    uint8_t  has_vert;        /* 1 on IMX800 (QPD up/down GainMaps + vert DCC) */
    uint8_t  has_offsets;     /* 1 on IMX800 (8x6 OffsetMaps) */
    uint8_t  dcc_q_format;    /* 4 on IMX800; EEPROM [0x0ADC] (1..12, fallback 4) on S5K3K1 */
    uint8_t  le_fallback;     /* 1 if runtime endianness self-check detected LE16 swapped header */
    uint8_t  pad[3];
    uint16_t version;
    uint16_t gm_w;            /* 17 */
    uint16_t gm_h;            /* 13 */
    uint16_t dcc_w;           /* 8 */
    uint16_t dcc_h;           /* 6 */
    uint16_t left_gm[FUXI_EEPROM_PDAF_GM_NODES];
    uint16_t right_gm[FUXI_EEPROM_PDAF_GM_NODES];
    uint16_t up_gm[FUXI_EEPROM_PDAF_GM_NODES];
    uint16_t down_gm[FUXI_EEPROM_PDAF_GM_NODES];
    int16_t  dcc_h_q[FUXI_EEPROM_PDAF_DCC_NODES];
    int16_t  dcc_v_q[FUXI_EEPROM_PDAF_DCC_NODES];
    int32_t  off_cal0_h_q16[FUXI_EEPROM_PDAF_DCC_NODES];
    int32_t  off_cal1_h_q16[FUXI_EEPROM_PDAF_DCC_NODES];
    int32_t  off_cal2_h_q16[FUXI_EEPROM_PDAF_DCC_NODES];
    int32_t  off_cal2_v_q16[FUXI_EEPROM_PDAF_DCC_NODES];
} QcomCamPdafMap;

/* Complete cached PDAF + sensor SRAM calibration for Wide (IMX800) or Tele (S5K3K1) */
typedef struct QcomCamPdafCal {
    uint8_t        spc_available; /* 1 ONLY on IMX800; ALWAYS 0 on S5K3K1 (overlap collision guard) */
    uint8_t        lrc_valid;     /* IMX800 432 B LRC/SPC valid */
    uint8_t        qsc_valid;     /* IMX800 3456 B QSC valid */
    uint8_t        pad;
    QcomCamPdafMap primary;       /* IMX800 0x0E70..0x1AB3 or S5K3K1 0x0760..0x0B42 */
    QcomCamPdafMap ext;           /* IMX800 +0x3B61 Ext OTP 0x49D1..0x5614 */
    uint8_t        lrc[FUXI_IMX800_LRC_BYTES];
    uint8_t        qsc[FUXI_IMX800_QSC_BYTES];
} QcomCamPdafCal;

/* Parsed & center-normalized 17x13 lens shading table (Q10 corrective gains, 1024 = 1.0x) */
typedef struct QcomCamLscTable {
    uint8_t  valid;
    uint8_t  pad[3];
    uint16_t gain_q10[4][FUXI_EEPROM_LSC_NODES]; /* 0=R, 1=Gr, 2=Gb, 3=B */
} QcomCamLscTable;

/* Module shading mesh from EEPROM in readout order: R, Gr, Gb, B luma counts, centre near 1023.
 * mesh[0]: block at 0x0060. mesh[1]: IMX800 block at 0x0750, calibrated over the 8768x4928 field. */
typedef struct QcomCamLscCal {
    uint8_t  valid[2];
    uint16_t mesh[2][4][FUXI_EEPROM_LSC_NODES];
} QcomCamLscCal;

typedef enum QcomCamAntibandingMode {
    QCOM_CAM_ANTIBAND_OFF  = 0,
    QCOM_CAM_ANTIBAND_50HZ = 1, /* 10.0 ms mains flicker step (CN / EU) */
    QCOM_CAM_ANTIBAND_60HZ = 2, /*  8.33 ms mains flicker step (US / JP) */
} QcomCamAntibandingMode;

typedef enum QcomCamAeMeterMode {
    QCOM_CAM_AE_METER_CENTER = 0, /* Official Chromatix 16x16 Center Weighted (default) */
    QCOM_CAM_AE_METER_EQUAL  = 1, /* Uniform 16x16 weighting */
    QCOM_CAM_AE_METER_SPOT   = 2, /* Central 2x2 spot weighting */
    QCOM_CAM_AE_METER_ROI    = 3, /* Custom touch/face AE metering ROI */
} QcomCamAeMeterMode;

typedef struct QcomCamAeRoi {
    uint32_t x_q16;   /* Left edge [0..65536] */
    uint32_t y_q16;   /* Top edge  [0..65536] */
    uint32_t w_q16;   /* Width     [4096..65536] */
    uint32_t h_q16;   /* Height    [4096..65536] */
    uint32_t weight;  /* Priority weight (1..1000) */
} QcomCamAeRoi;

/* N+2 pipeline exposure-delay tracking entry (CMOS group-hold latency = 2 frames) */
typedef struct QcomCamAePending {
    uint32_t frame_seq;
    uint32_t shutter_lines;
    uint64_t shutter_ns;
    uint32_t analog_gain_q8;
    uint32_t sensor_dgain_q8;
    uint32_t isp_dgain_q8;
} QcomCamAePending;

/* Exposure of one frame of a still capture (frame record of the capture command 0x025d). */
/* Output encoding of a still frame: the ToneCurve values of the 0x0a3f records (H16ISP 0x24ec2428c), and the state of
 * the multi-band noise reduction they ask for (+0x18 = 2, 0x24ec245ac) */
#define QCOM_CAM_STILL_TONE_CURVE_MASK 0x03U /* 0: tone mapped, 1: square root of the linear light, 2: BT.709, 3: sRGB */
#define QCOM_CAM_STILL_TONE_SQRT       1U
#define QCOM_CAM_STILL_TONE_BT709      2U
#define QCOM_CAM_STILL_TONE_SRGB       3U
#define QCOM_CAM_STILL_SRGB_PEDESTAL10 132U  /* Black of the sRGB encoding in Y, of 1024: 0.128908 = 8448 / 65535 (NRFV4) */
#define QCOM_CAM_STILL_TONE_NR_OFF     0x80U

typedef struct QcomCamStillFrame {
    int16_t  bias_q8;          /* EV against the running AE */
    uint8_t  manual;           /* 1: gain_q8 and time_us instead of the AE */
    uint8_t  tone;             /* QCOM_CAM_STILL_TONE_* asked for this frame */
    uint32_t gain_q8;
    uint32_t time_us;
} QcomCamStillFrame;

/* Statistics of one frame and what it was exposed with */
typedef struct QcomCamAeMeter {
    uint8_t  grid[256];
    uint64_t exposure;         /* Lines x analog gain (Q8), 0 = none */
} QcomCamAeMeter;

typedef struct QcomCamAeDecision {
    uint8_t  hw_update;        /* 1 if sensor exposure/analog-gain I2C registers changed */
    uint8_t  settled;          /* 1 if within Chromatix +/-2 luma deadband */
    uint8_t  locked;           /* 1 if AE lock active */
    uint8_t  manual_mode;      /* 1 if manual AE active */
    uint32_t shutter_lines;    /* Next sensor shutter lines to write via CCI */
    uint64_t shutter_ns;       /* Next sensor exposure time in ns */
    uint32_t analog_gain_q8;   /* Next sensor analog gain in Q8 (quantized to HW reg) */
    uint32_t sensor_dgain_q8;  /* Next sensor digital gain in Q8 */
    uint32_t next_isp_dgain_q8;/* Queued residual ISP dgain for N+2 frame */
    uint32_t frame_isp_dgain_q8;/* Realized residual ISP dgain synchronized to current frame N */
    uint32_t lux_idx;          /* Chromatix Lux Index (0..1000) */
    uint32_t est_lux;          /* Estimated scene illuminance in Lux */
    uint32_t target_luma8;     /* Target linear luma (0..255) */
    uint32_t measured_luma8;   /* Weighted measured linear luma (0..255) */
} QcomCamAeDecision;

/* Luma at which the exposure gives the illumination index (LuxSA_Target) */
#define QCOM_CAM_AE_LUX_TARGET  50U

/* Unified single-master N+2 hardware AE + Chromatix anti-banding controller */
typedef struct QcomCamAeState {
    QcomCamSensorId        sensor_id;
    QcomCamModeId          mode_id;
    QcomCamAntibandingMode antiband;
    QcomCamAeMeterMode     metering_mode;
    uint8_t                auto_enabled;
    uint8_t                settled;
    uint8_t                locked;
    uint8_t                manual_mode;
    uint8_t                roi_active;
    uint8_t                steady;               /* Commanded exposure equal to that of the frame for some frames */
    uint8_t                steady_cnt;
    uint8_t                pad;
    int32_t                ev_bias_q8;           /* EV exposure bias in Q7.8 (-1536..+1536) */
    uint32_t               cur_lines;            /* Latest commanded sensor exposure lines */
    uint32_t               cur_gain_q8;          /* Latest commanded sensor analog gain (Q8) */
    uint64_t               cur_shutter_ns;       /* Latest commanded shutter duration (ns) */
    uint32_t               cur_sensor_dgain_q8;  /* Latest commanded sensor digital gain (Q8) */
    uint32_t               cur_isp_dgain_q8;     /* Latest queued residual ISP digital gain (Q8) */
    uint32_t               applied_lines;        /* Realized sensor lines on current frame N */
    uint64_t               applied_shutter_ns;   /* Realized shutter ns on current frame N */
    uint32_t               applied_gain_q8;      /* Realized analog gain on current frame N */
    uint32_t               applied_sensor_dgain_q8;
    uint32_t               applied_isp_dgain_q8; /* Synchronized ISP residual gain for frame N */
    uint32_t               line_time_ns;         /* Exact mode line duration in nanoseconds */
    uint32_t               min_lines;
    uint32_t               max_lines;            /* Strictly frame_length_lines - exposure_margin */
    uint32_t               max_gain_q8;          /* Sensor analog gain cap in Q8 */
    uint32_t               min_gain_q8;          /* Sensor analog gain floor in Q8 */
    uint32_t               line_step;            /* Exposure line granularity */
    uint32_t               band_step_50hz;       /* Exact lines per 10.0 ms at mode FPS */
    uint32_t               band_step_60hz;       /* Exact lines per  8.33 ms at mode FPS */
    uint32_t               target_luma10;        /* Legacy scalar target (256) */
    uint32_t               target_luma8;         /* Active Chromatix FrameSA/SatPrevSA target (0..255) */
    uint32_t               measured_luma8;       /* Last 16x16 weighted linear luma (0..255) */
    uint32_t               adrc_q8;              /* Safe over short exposure, left to the tone mapping (256 = 1) */
    uint32_t               lux_idx;              /* Chromatix Lux Index (0..1000) */
    uint32_t               est_lux;              /* Estimated physical illuminance in Lux */
    uint8_t                luma_shift;           /* Bits by which the luma is above its 18-bit scale */
    uint32_t               frame_seq;            /* Monotonic AE step frame sequence */
    QcomCamAeRoi           roi;
    QcomCamAePending       pending[4];           /* N+2 pipeline delay ring indexed by seq & 3 */
} QcomCamAeState;

typedef enum QcomCamAfRoiSource {
    QCOM_CAM_AF_ROI_CENTER = 0, /* Default center box, 34% of each side */
    QCOM_CAM_AF_ROI_TOUCH  = 1, /* User tap-to-focus box (highest priority) */
    QCOM_CAM_AF_ROI_FACE   = 2, /* Subject/face bounding box with EMA/deadband/15-frame hold */
    QCOM_CAM_AF_ROI_WINDOW = 3, /* Continuous-AF window from the client: a new window keeps a lock */
} QcomCamAfRoiSource;

typedef struct QcomCamAfRoi {
    QcomCamAfRoiSource source;
    uint32_t           x_q16;   /* Left edge [0..65536] */
    uint32_t           y_q16;   /* Top edge  [0..65536] */
    uint32_t           w_q16;   /* Width     [4096..65536] (min 6.25%) */
    uint32_t           h_q16;   /* Height    [4096..65536] */
    uint32_t           weight;  /* Priority weight (1..1000) */
    uint32_t           face_id; /* Tracking ID for hysteresis */
} QcomCamAfRoi;

typedef struct QcomCamPdafResult {
    uint8_t  valid;          /* 1 if PD buffer + calibration produced a valid measurement */
    uint8_t  edge_saturated; /* 1 if |d_min| == D_max */
    uint8_t  used_ext_otp;   /* 1 if IMX800 Ext OTP (+0x3B61) was used */
    uint8_t  pad;
    int32_t  pd_raw_q8;      /* Phase in the unit of the EEPROM offset map, Q8 */
    int32_t  pd_corr_q8;     /* Offset - phase, Q8 */
    int32_t  dcc_q;          /* DCC coefficient in dcc_q_format */
    uint32_t dcc_q_format;   /* Q-format shift of dcc_q */
    int32_t  delta_dac;      /* Signed defocus in VCM DAC codes (with dcc_sign applied) */
    uint32_t conf_q10;       /* Confidence [0..1023] */
    uint32_t conf_min;       /* Lowest usable confidence at the gain of the frame */
    uint8_t  multi_depth;    /* The region holds objects at different distances */
    uint8_t  deep_frames;    /* Frames in a row with a difference of more than 200 lens steps */
    uint8_t  win_conf;       /* Confident windows of the grid */
    int16_t  near_steps;     /* Lens steps to the focus of the nearest and of the farthest confident window */
    int16_t  far_steps;
    uint32_t win_x_q16;      /* Window the values come from; a width of 0 stands for the region */
    uint32_t win_y_q16;
    uint32_t win_w_q16;
    uint32_t win_h_q16;
} QcomCamPdafResult;

/* Line buffers of the phase correlation. */
#define QCOM_CAM_PDAF_LINE_MAX 2192U  /* Pairs per row in the 16:9 modes of IMX800 */
typedef struct QcomCamPdafScratch {
    uint32_t sum[2][QCOM_CAM_PDAF_LINE_MAX];
    uint16_t gain[2][QCOM_CAM_PDAF_LINE_MAX];
    int16_t  line[2][QCOM_CAM_PDAF_LINE_MAX];
} QcomCamPdafScratch;

typedef enum QcomCamAfPhase {
    QCOM_CAM_AF_IDLE             = 0,
    QCOM_CAM_AF_COARSE_SWEEP     = 1, /* Also CDAF coarse fallback */
    QCOM_CAM_AF_FINE_SWEEP       = 2,
    QCOM_CAM_AF_LOCKED           = 3,
    QCOM_CAM_AF_MANUAL           = 4,
    QCOM_CAM_AF_PDAF_JUMP_1      = 5,
    QCOM_CAM_AF_PDAF_JUMP_2      = 6,
    QCOM_CAM_AF_CDAF_FINE_VERIFY = 7,
} QcomCamAfPhase;

#define QCOM_CAM_AF_CELL_GRID 5U /* The focus statistics split the region into 5 x 5 cells */
#define QCOM_CAM_AF_SCAN_MAX  50U /* Samples of one contrast search */

/* Contrast search. Positions are lens steps: 0 is the nearest one. */
typedef struct QcomCamAfScan {
    uint64_t fv[QCOM_CAM_AF_SCAN_MAX];
    uint64_t fv_min;
    uint16_t step[QCOM_CAM_AF_SCAN_MAX];
    uint8_t  trend[QCOM_CAM_AF_SCAN_MAX]; /* Change against the previous sample */
    uint8_t  n;
    uint8_t  best;        /* Sample with the highest score */
    uint8_t  pass;        /* First sample of the current direction */
    uint8_t  noise;       /* Triples without a clear course */
    uint8_t  peak_down;   /* Falling samples in a row */
    uint8_t  peak_seen;
    uint8_t  far;         /* Direction of the scan */
    uint8_t  reversed;
    uint8_t  fine;
    uint8_t  wait_ae;     /* The search starts once the exposure is stable */
    uint16_t pos;
    uint16_t start;
    uint16_t end;         /* Last position of the fine pass */
} QcomCamAfScan;

typedef struct QcomCamAfState {
    QcomCamAfPhase    phase;
    QcomCamSensorId   sensor_id;
    uint8_t           auto_enabled;
    uint8_t           has_vcm;
    uint8_t           vcm_data_bits;       /* 10 or 12 */
    int8_t            dcc_sign;            /* +1, or -1 after the first move of the telephoto lens raised the defocus */
    uint8_t           dcc_sign_verified;
    uint8_t           pd_turns;            /* Large sign changes of the defocus during the phase search */
    uint8_t           pd_same;             /* Measurements in a row with the same sign */
    uint8_t           low_conf_frames;
    uint8_t           pd_retrigger_frames;
    uint8_t           first_run;           /* No search has ended since the stream started */
    uint8_t           launch_wait;         /* The first search needs a settled exposure */
    uint8_t           lock_ok;             /* The last search found a peak */
    uint8_t           ae_settled;          /* Exposure state of the frame, with the distance of its luma from the target */
    uint8_t           spotlight;           /* Saturated cells in the focus region */
    uint8_t           ae_luma_cnt;
    uint8_t           ae_wait_cnt;
    uint8_t           ae_ready_cnt;
    uint16_t          ae_error;
    uint8_t           face_hold_frames;
    uint8_t           verify_idx;
    uint8_t           continuous;          /* 1 = keep tracking after a lock; 0 = hold the lens once locked */
    uint8_t           now_active;          /* A requested focus operation is running */
    uint8_t           settle_frames;       /* Frames still exposed during a lens move or with the previous grid */
    uint8_t           rebaseline;          /* Take the next score as the locked score (window changed while locked) */
    uint8_t           check;               /* Measure the defocus of the locked lens on the next frame */
    uint16_t          dac_max;             /* 1023 or 4095 */
    uint16_t          min_dac;             /* Honoring infinityMargin */
    uint16_t          max_dac;             /* Honoring macroMargin */
    uint16_t          inf_dac;
    uint16_t          macro_dac;
    uint16_t          inf_cm;              /* Distance in focus at inf_dac and macro_dac, 0 without factory points */
    uint16_t          macro_cm;
    uint16_t          cur_dac;
    uint16_t          best_dac;
    uint16_t          start_dac;           /* Start position not taken yet, the lens is where the last stream left it */
    uint16_t          lens_steps;          /* Lens steps between max_dac and min_dac */
    uint16_t          verify_dacs[3];
    int16_t           verify_step;         /* Signed step of the contrast climb */
    uint8_t           verify_wait;         /* The contrast check waits for the exposure */
    uint8_t           verify_unsettled;    /* The exposure was changing during the contrast check */
    uint8_t           ref_retry;           /* Scene or exposure changed during the check: 1 until the next lock */
    uint8_t           verify_edge;         /* The climb has reached the end of its range */
    uint8_t           pd_conflict;         /* Phase and contrast of the lock name different positions */
    uint8_t           pd_run;              /* Entries of pd_track */
    int16_t           pd_track[8];         /* Defocus of the last confident measurements of the locked lens */
    int32_t           verify_zero_dac;     /* Lens position of zero phase at the start of the check, below 0 without one */
    uint32_t          verify_x_q16;        /* Window of that phase; a width of 0 stands for the region */
    uint32_t          verify_y_q16;
    uint32_t          verify_w_q16;
    uint32_t          verify_h_q16;
    uint8_t           pd_ref_wait;         /* Measurements left for the phase reference of the lock */
    int32_t           pd_ref_dac;          /* Defocus reported by the phase at the contrast peak */
    uint8_t           pd_ref_ok;           /* pd_ref_dac holds for the searches that follow the lock */
    uint8_t           refocus;             /* The search follows a defocus of the locked lens */
    uint64_t          verify_scores[3];
    uint64_t          best_score;
    uint64_t          locked_score;
    uint64_t          last_score;
    int32_t           prev_pd_corr_q8;
    int32_t           prev_moved_dac;
    int32_t           prev_defocus;
    int32_t           pd_hist[3];          /* Last confident defocus values while locked */
    uint8_t           pd_hist_cnt;
    uint8_t           scene_ref_valid;
    uint8_t           scene_state;         /* 1 while the scene differs from the one at the lock */
    uint8_t           scene_hold;
    uint8_t           scene_cnt;           /* Frames with a changed scene, falling again without */
    uint16_t          scene_ref[64];       /* Luma of the centre cells at the lock, mean of the grid 60, Q4 */
    uint32_t          scene_raw[3];
    uint32_t          scene_med[3];
    uint32_t          scene_diff_q8;
    uint32_t          gain_q8;
    uint32_t          bv_q8;               /* Scene brightness 2^BV */
    uint8_t           temp_valid;          /* Sensor temperature, now and at the start */
    uint8_t           temp_restart;        /* The next temperature is the first one of the stream */
    int32_t           temp_c;
    int32_t           temp_start_c;
    uint64_t          temp_start_qtimer;
    QcomCamAfScan     scan;
    QcomCamAfRoi      roi;
    QcomCamAfRoi      face_roi;
    QcomCamPdafResult last_pdaf;
    uint64_t          cell_sum[QCOM_CAM_AF_CELL_GRID * QCOM_CAM_AF_CELL_GRID]; /* Sharpness sum per cell of the grid */
    uint32_t          grid_x_q16;          /* Columns the grid covers; a width of 0 stands for the region */
    uint32_t          grid_w_q16;
} QcomCamAfState;

/* Distance in focus at a lens position in cm Q8, 0 when the module has no factory points */
uint32_t qcom_cam_af_distance_cm_q8(const QcomCamAfState *af, uint16_t dac);

/* ---- AK7314 Closed-Loop Hall VCM API (Wide IMX800 & Tele S5K3K1) ---- */
int      qcom_cam_sensor_has_vcm(QcomCamSensorId id);
int      qcom_cam_sensor_has_ois(QcomCamSensorId id);
uint8_t  qcom_cam_eeprom_addr7(QcomCamSensorId id);

uint32_t qcom_cam_vcm_init(const QcomCamOps *ops, QcomCamSensorId id);
uint32_t qcom_cam_vcm_standby(const QcomCamOps *ops, QcomCamSensorId id);
uint32_t qcom_cam_vcm_set_dac_ex(const QcomCamOps *ops, QcomCamSensorId id, uint16_t dac, uint8_t data_bits);
uint32_t qcom_cam_vcm_step_to_ex(const QcomCamOps *ops, QcomCamSensorId id, uint16_t from_dac,
                                 uint16_t to_dac, uint8_t data_bits);
uint32_t qcom_cam_vcm_read_hall_ex(const QcomCamOps *ops, QcomCamSensorId id, uint8_t data_bits,
                                   uint16_t *out_dac);
uint32_t qcom_cam_vcm_park_lens(const QcomCamOps *ops, QcomCamSensorId id, uint16_t cur_dac,
                                uint8_t data_bits, int park_high,
                                uint16_t *out_final_dac, uint32_t *out_steps);
uint32_t qcom_cam_vcm_set_dac(const QcomCamOps *ops, QcomCamSensorId id, uint16_t dac);
uint32_t qcom_cam_vcm_step_to(const QcomCamOps *ops, QcomCamSensorId id, uint16_t from_dac, uint16_t to_dac);
uint32_t qcom_cam_vcm_read_hall(const QcomCamOps *ops, QcomCamSensorId id, uint16_t *out_dac);

/* ---- Rohm BU24721 / BU24618 Complete Official OIS & EIS API (4 variants) ---- */
/* NEVER erases or reflashes BU24721 internal NVM (0xA0)! */
uint32_t qcom_cam_ois_fw_version_known(uint32_t fw_version);
uint32_t qcom_cam_ois_init(const QcomCamOps *ops, QcomCamSensorId id,
                           const QcomCamEepromCal *cal, QcomCamOisInfo *out_info);
uint32_t qcom_cam_ois_init_center(const QcomCamOps *ops, QcomCamSensorId id, QcomCamOisInfo *out_info);
uint32_t qcom_cam_ois_set_mode(const QcomCamOps *ops, QcomCamSensorId id,
                               QcomCamOisChip chip, QcomCamOisMode mode);
uint32_t qcom_cam_ois_set_mode_info(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisInfo *info, QcomCamOisMode mode);
void     qcom_cam_ois_interp_af_drift(const QcomCamOisCal *ois_cal, uint16_t af_dac,
                                      int16_t *out_x, int16_t *out_y);
uint32_t qcom_cam_ois_apply_af_drift(const QcomCamOps *ops, QcomCamSensorId id,
                                     const QcomCamOisInfo *info, const QcomCamEepromCal *cal,
                                     uint16_t af_dac);
uint32_t qcom_cam_ois_set_gyro_role(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisInfo *info, int is_master);
const QcomCamOisEisParams *qcom_cam_ois_eis_params(QcomCamSensorId id);
/* Focal length in um and pixel pitch in nm from the official sensor module files (focalLength, pixelSize). */
uint32_t qcom_cam_lens_focal_um(QcomCamSensorId id);
uint32_t qcom_cam_lens_pitch_nm(QcomCamSensorId id);
/* Gyro-to-SOF time offset of the official eis15_sw settings. */
int32_t  qcom_cam_gyro_sof_offset_ns(QcomCamSensorId id);
/* Lens shift on the sensor in um, Q8, from raw Hall counts. */
void     qcom_cam_ois_hall_to_um_q8(QcomCamSensorId id, int16_t hall_x, int16_t hall_y,
                                    int32_t *out_dx_q8, int32_t *out_dy_q8);
int      qcom_cam_ois_parse_hall_packet(const uint8_t *buf, uint32_t len, uint64_t qtime_ns,
                                        uint64_t prev_last_ts_ns, QcomCamOisHallBatch *out_samples);
uint32_t qcom_cam_ois_read_hall_samples(const QcomCamOps *ops, QcomCamSensorId id,
                                        QcomCamOisChip chip, uint64_t qtime_ns,
                                        uint64_t prev_last_ts_ns, QcomCamOisHallBatch *out_samples);
uint32_t qcom_cam_ois_read_raw_gyro(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisChip chip, QcomCamOisRawGyro *out_gyro);

/* ---- Xiaomi 13 EEPROM Calibration Reader & Parser ---- */
void     qcom_cam_eeprom_defaults(QcomCamEepromCal *out_cal);
uint8_t  qcom_cam_eeprom_checksum(const uint8_t *buf, uint32_t start, uint32_t end_inclusive);
int      qcom_cam_eeprom_parse(QcomCamSensorId id, const uint8_t *hdr, uint32_t len, QcomCamEepromCal *out_cal);
uint32_t qcom_cam_eeprom_read(const QcomCamOps *ops, QcomCamSensorId id, QcomCamEepromCal *out_cal);
/* Reads [from, to) and looks for the start of a dual camera calibration block. *out_off is 0xFFFFFFFF without a match. */
uint32_t qcom_cam_eeprom_find_dual_cal(const QcomCamOps *ops, QcomCamSensorId id, uint32_t from, uint32_t to,
                                       uint32_t *out_off);
int      qcom_cam_eeprom_parse_ois_cal(QcomCamSensorId id, uint8_t module_id,
                                       const uint8_t *ois_blk, uint32_t ois_len,
                                       const uint8_t *drift_blk, uint32_t drift_len,
                                       QcomCamOisCal *out_ois);
uint32_t qcom_cam_eeprom_read_ois_cal(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint8_t module_id, QcomCamOisCal *out_ois);
int      qcom_cam_eeprom_parse_lsc(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                                   QcomCamLscTable *out_lsc);
uint32_t qcom_cam_eeprom_read_lsc(const QcomCamOps *ops, QcomCamSensorId id, QcomCamLscTable *out_lsc,
                                  QcomCamLscCal *out_cal);
int      qcom_cam_eeprom_parse_lsc_mesh(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                                        uint16_t out_mesh[4][FUXI_EEPROM_LSC_NODES]);
/* Implemented in QcomCamIsp.c next to the tuning tables. official_mode is official_mode_idx. */
int      qcom_cam_isp_lsc42_mesh(QcomCamSensorId id, uint32_t official_mode, const struct QcomCamLscCal *cal,
                                 uint32_t lux_idx, uint32_t cct_k,
                                 uint32_t out_q16[4][FUXI_EEPROM_LSC_NODES]);
int      qcom_cam_eeprom_parse_pdaf(QcomCamSensorId id, const uint8_t *blk, uint32_t len,
                                    QcomCamPdafMap *out_map);
int      qcom_cam_eeprom_parse_imx800_lrc(const uint8_t *lrc_blk, uint32_t len, uint8_t out_lrc[FUXI_IMX800_LRC_BYTES]);
int      qcom_cam_eeprom_parse_imx800_qsc(const uint8_t *qsc_blk, uint32_t len, uint8_t out_qsc[FUXI_IMX800_QSC_BYTES]);
uint32_t qcom_cam_eeprom_read_ov32c_qsc(const QcomCamOps *ops, uint8_t out[FUXI_OV32C_QSC_BYTES], uint8_t *out_valid);
uint32_t qcom_cam_eeprom_read_pdaf(const QcomCamOps *ops, QcomCamSensorId id, QcomCamPdafCal *out_cal);

/* ---- Unified Single-Master N+2 Hardware AE + 50Hz/60Hz Anti-Banding Controller ---- */
void     qcom_cam_ae_compute_band_steps(uint64_t pixel_clk_hz, uint32_t line_length_pclk,
                                        uint32_t *out_50hz, uint32_t *out_60hz);
void     qcom_cam_ae_init(QcomCamAeState *ae, QcomCamSensorId id, QcomCamModeId mode,
                          QcomCamAntibandingMode antiband);
void     qcom_cam_ae_update_dynamic_fll(QcomCamAeState *ae, uint32_t new_frame_length_lines);
void     qcom_cam_ae_set_antibanding(QcomCamAeState *ae, QcomCamAntibandingMode antiband);
void     qcom_cam_ae_apply_hw_afd(QcomCamAeState *ae, QcomCamAntibandingMode detected_mode);
void     qcom_cam_ae_set_auto(QcomCamAeState *ae, int auto_enable);
void     qcom_cam_ae_set_lock(QcomCamAeState *ae, int lock);
void     qcom_cam_ae_set_bias(QcomCamAeState *ae, int32_t ev_bias_q8);
int      qcom_cam_ae_set_roi(QcomCamAeState *ae, const QcomCamAeRoi *roi);
void     qcom_cam_ae_set_metering(QcomCamAeState *ae, QcomCamAeMeterMode mode);
void     qcom_cam_ae_set_max_gain(QcomCamAeState *ae, uint32_t max_gain_q8);
void     qcom_cam_ae_set_manual(QcomCamAeState *ae, uint64_t shutter_ns, uint32_t again_q8);
int      qcom_cam_ae_flash_exposure(const QcomCamAeState *ae, const QcomCamAeMeter *off, const QcomCamAeMeter *low,
                                    uint32_t flux_q8, QcomCamStillFrame *f, uint32_t *out_lux_idx);
void     qcom_cam_ae_still_exposure(const QcomCamAeState *ae, const QcomCamStillFrame *f,
                                    QcomCamAePending *out);
uint32_t qcom_cam_ae_frame_isp_dgain_q8(const QcomCamAeState *ae, uint32_t frame_seq);
/* Unified Chromatix N+2 AE step (16x16 metering, FrameSA, SatPrevSA, DarkPrevSA, knee table, anti-banding). */
int      qcom_cam_ae_step_unified(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
                                  uint32_t p05_luma8, uint32_t p98_luma8,
                                  uint32_t sat_ratio_q10, uint32_t frame_seq,
                                  QcomCamAeDecision *out_dec);
/* Direct hardware IFE 780 AEC_BE (WM[11]) hook into unified N+2 AE controller. */
int      qcom_cam_ae_step_from_hw_be(QcomCamAeState *ae, const uint8_t ae_grid_luma8[256],
                                     uint32_t p05_luma8, uint32_t p98_luma8,
                                     uint32_t sat_ratio_q10, uint32_t frame_seq,
                                     QcomCamAeDecision *out_dec);
/* Legacy scalar step helper; returns 1 if sensor exposure/gain registers should be updated. */
int      qcom_cam_ae_step(QcomCamAeState *ae, uint32_t avg_luma10,
                          uint32_t *out_lines, uint32_t *out_gain_q8);

/* ---- Pure-Integer Hybrid PDAF + ROI-Aware CDAF Autofocus Engine ---- */
void     qcom_cam_af_default_roi(QcomCamAfRoi *out_roi);
uint64_t qcom_cam_cdaf_score_raw10_roi(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, QcomCamBayerFmt fmt,
                                       const QcomCamAfRoi *roi);
uint64_t qcom_cam_cdaf_score_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt);
int      qcom_cam_pdaf_compute_defocus(QcomCamSensorId id, const uint8_t *pd_buf, uint32_t pd_bytes,
                                       const QcomCamPdModeInfo *pd_mode, const QcomCamPdafCal *cal,
                                       const QcomCamAfRoi *roi, uint32_t gain_q8, int8_t dcc_sign,
                                       QcomCamPdafScratch *scratch, QcomCamPdafResult *out_res);
uint32_t qcom_cam_pdaf_conf_min(QcomCamSensorId id, uint32_t gain_q8);
/* The same over the focus region of af: one window, or the nearest one of a grid when the region holds several
 * distances. out_res carries the result of the previous frame in. */
extern uint32_t qcom_cam_af_single_window; /* camdbg af 0 near: 1 measures the whole region only */
int      qcom_cam_pdaf_measure(const QcomCamAfState *af, const uint8_t *pd_buf, uint32_t pd_bytes,
                               const QcomCamPdModeInfo *pd_mode, const QcomCamPdafCal *cal,
                               const QcomCamAfRoi *roi, uint32_t gain_q8, int8_t dcc_sign, uint16_t cur_dac,
                               QcomCamPdafScratch *scratch, QcomCamPdafResult *out_res);
void     qcom_cam_af_init(QcomCamAfState *af, QcomCamSensorId id, const QcomCamEepromCal *cal);
void     qcom_cam_af_stream_start(QcomCamAfState *af, uint32_t peer_cm_q8, int use_pdaf);
void     qcom_cam_af_set_temperature(QcomCamAfState *af, int32_t temp_c, uint64_t qtimer);
int      qcom_cam_af_searching(const QcomCamAfState *af);
/* Exposure of the frame and luma grid (16 x 16, 256 per 8-bit code) behind the next steps */
void     qcom_cam_af_set_exposure(QcomCamAfState *af, const QcomCamAeState *ae, uint32_t gain_q8);
void     qcom_cam_af_scene_luma(QcomCamAfState *af, const uint16_t luma[256]);
/* Share of saturated pixels of a cell and number of such cells that make a spotlight; 0 when none is looked for */
int      qcom_cam_af_spotlight_limits(const QcomCamAfState *af, uint32_t lux_idx, uint32_t *out_pct, uint32_t *out_cells);
void     qcom_cam_af_trigger(QcomCamAfState *af);
void     qcom_cam_af_trigger_hybrid(QcomCamAfState *af, int use_pdaf);
void     qcom_cam_af_set_auto(QcomCamAfState *af, int auto_enable);
/* Requested one-time focus. With continuous AF off, the lens stays where the search locks. */
void     qcom_cam_af_start_now(QcomCamAfState *af, int use_pdaf);
/* The client suspects a changed scene: check the focus of the locked lens and refocus only when needed. */
void     qcom_cam_af_hint(QcomCamAfState *af, int use_pdaf);
void     qcom_cam_af_finish_now(QcomCamAfState *af);
int      qcom_cam_af_set_roi(QcomCamAfState *af, const QcomCamAfRoi *roi);
int      qcom_cam_af_update_face_roi(QcomCamAfState *af, const QcomCamAfRoi *face_roi, int face_present);
uint16_t qcom_cam_af_set_manual(QcomCamAfState *af, uint16_t dac);
/* Advance CDAF by one frame's focus metric; returns 1 if lens should move to *out_next_dac. */
int      qcom_cam_af_step(QcomCamAfState *af, uint64_t score, uint16_t *out_next_dac);
/* Advance 6-state Hybrid PDAF -> CDAF fine-verify FSM by one frame. */
int      qcom_cam_af_step_hybrid(QcomCamAfState *af, const QcomCamPdafResult *pd,
                                 uint64_t cdaf_score, uint32_t avg_luma10, uint16_t *out_next_dac);
/* Direct hardware IFE 780 CAF10 (WM[16]) sharpness hook into Hybrid PDAF / CDAF AF FSM. */
int      qcom_cam_af_step_from_hw_caf(QcomCamAfState *af, uint64_t hw_caf_score,
                                      const QcomCamPdafResult *opt_pd, uint32_t avg_luma10,
                                      uint16_t *out_next_dac);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_FOCUS_H */
