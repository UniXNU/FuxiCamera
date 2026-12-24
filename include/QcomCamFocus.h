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

/* Official Xiaomi 13 sensormodule/EEPROM module IDs (auto-selects OIS & EEPROM variant) */
#define FUXI_MOD_ID_WIDE_SEMCO       0x6CU  /* Wide IMX800 Semco + BU24721 (flag 1, FW 0x1A8F025B) */
#define FUXI_MOD_ID_WIDE_SUNNY_II    0x6FU  /* Wide IMX800 Sunny II + BU24721_2 (flag 4, FW 0x1A940043) */
#define FUXI_MOD_ID_TELE_SEMCO       0x6BU  /* Tele S5K3K1 Semco + BU24721 (flag 2, FW 0x1A930253) */
#define FUXI_MOD_ID_TELE_SEMCO_II    0x72U  /* Tele S5K3K1 Semco II + BU24618 (flag 0, SRAM 0x0006CEBF) */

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
#define FUXI_OIS_TICK_NS                  17667ULL   /* 0x4503 ns/tick (~56.60 kHz) */
#define FUXI_OIS_MAX_AGE_TICKS            112U       /* 0x70 (~1.979 ms max age) */
#define FUXI_OIS_SAMPLE_PERIOD_NS         1961200ULL /* 0x1DECF0 ns (~509.89 Hz) */
#define FUXI_OIS_MIN_GAP_NS               245150ULL  /* 0x3BD9E ns (1/8 sample period) */

#define FUXI_VCM_DAC_MIN             0U
#define FUXI_VCM_DAC_MAX             1023U
#define FUXI_VCM_DEFAULT_INF_DAC     180U
#define FUXI_VCM_DEFAULT_MACRO_DAC   820U
#define FUXI_VCM_DEFAULT_HYPER_DAC   300U

#define FUXI_EEPROM_HDR_BYTES        84U    /* 0x0000..0x0053 covers Module + AF + AWB blocks */
#define FUXI_EEPROM_LSC_W            17U    /* Official 17x13 LSC mesh (221 nodes) */
#define FUXI_EEPROM_LSC_H            13U
#define FUXI_EEPROM_LSC_NODES        (FUXI_EEPROM_LSC_W * FUXI_EEPROM_LSC_H)
#define FUXI_EEPROM_LSC_OFF          0x0060U /* Valid flag [0x60]==1, sum[0x61..0x74C] -> [0x74D] */
#define FUXI_EEPROM_LSC_DATA_OFF     0x0065U /* 221 * 8 B (R, Gr, Gb, B BE16) [0x65..0x74C] */
#define FUXI_EEPROM_LSC_CSUM_OFF     0x074DU
#define FUXI_EEPROM_LSC_BLK_BYTES    (FUXI_EEPROM_LSC_CSUM_OFF - FUXI_EEPROM_LSC_OFF + 1U) /* 1774 B */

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
    QcomCamOisHallSample samples[FUXI_OIS_HALL_MAX_SAMPLES];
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

/* Parsed factory calibration from Xiaomi 13 sensor EEPROM */
typedef struct QcomCamEepromCal {
    uint8_t       present;
    uint8_t       module_valid;
    uint8_t       af_valid;
    uint8_t       awb_valid;
    uint8_t       module_id;         /* hdr[0x01]: 0x6C/0x6F Wide, 0x6B/0x72 Tele */
    uint8_t       pad[3];
    uint16_t      af_inf_dac;        /* Calibrated infinity DAC (0..1023) */
    uint16_t      af_macro_dac;      /* Calibrated macro DAC (0..1023) */
    uint16_t      af_hyperfocal_dac; /* Starting focus DAC */
    uint16_t      awb_rg_q10;        /* Module D50 R/G * 1024 (BE16 @ 0x4B) */
    uint16_t      awb_bg_q10;        /* Module D50 B/G * 1024 (BE16 @ 0x4D) */
    uint16_t      awb_gbgr_q10;      /* Module D50 Gb/Gr * 1024 (BE16 @ 0x4F) */
    uint32_t      read_err;
    QcomCamOisCal ois_cal;
} QcomCamEepromCal;

/* Parsed & center-normalized 17x13 lens shading table (Q10 corrective gains, 1024 = 1.0x) */
typedef struct QcomCamLscTable {
    uint8_t  valid;
    uint8_t  pad[3];
    uint16_t gain_q10[4][FUXI_EEPROM_LSC_NODES]; /* 0=R, 1=Gr, 2=Gb, 3=B */
} QcomCamLscTable;

typedef enum QcomCamAntibandingMode {
    QCOM_CAM_ANTIBAND_OFF  = 0,
    QCOM_CAM_ANTIBAND_50HZ = 1, /* 10.0 ms mains flicker step (CN / EU) */
    QCOM_CAM_ANTIBAND_60HZ = 2, /*  8.33 ms mains flicker step (US / JP) */
} QcomCamAntibandingMode;

/* Closed-loop pure-integer hardware AE + anti-banding controller (never exceeds FLL - margin) */
typedef struct QcomCamAeState {
    QcomCamSensorId        sensor_id;
    QcomCamModeId          mode_id;
    QcomCamAntibandingMode antiband;
    uint8_t                auto_enabled;
    uint8_t                settled;
    uint32_t               cur_lines;
    uint32_t               cur_gain_q8;     /* Current analog gain in Q8 (256 = 1.0x) */
    uint32_t               min_lines;
    uint32_t               max_lines;       /* Strictly frame_length_lines - exposure_margin */
    uint32_t               max_gain_q8;     /* Sensor analog gain cap in Q8 */
    uint32_t               band_step_50hz;  /* Exact lines per 10.0 ms at mode FPS */
    uint32_t               band_step_60hz;  /* Exact lines per  8.33 ms at mode FPS */
    uint32_t               target_luma10;   /* Target linear 10-bit green mean (default 256) */
} QcomCamAeState;

typedef enum QcomCamAfPhase {
    QCOM_CAM_AF_IDLE         = 0,
    QCOM_CAM_AF_COARSE_SWEEP = 1,
    QCOM_CAM_AF_FINE_SWEEP   = 2,
    QCOM_CAM_AF_LOCKED       = 3,
    QCOM_CAM_AF_MANUAL       = 4,
} QcomCamAfPhase;

typedef struct QcomCamAfState {
    QcomCamAfPhase phase;
    uint8_t        auto_enabled;
    uint8_t        has_vcm;
    uint16_t       inf_dac;
    uint16_t       macro_dac;
    uint16_t       cur_dac;
    uint16_t       best_dac;
    uint16_t       sweep_start;
    uint16_t       sweep_end;
    uint16_t       sweep_step;
    uint64_t       best_score;
    uint64_t       locked_score;
    uint64_t       last_score;
    uint32_t       stable_frames;
} QcomCamAfState;

/* ---- AK7314 Closed-Loop Hall VCM API (Wide IMX800 & Tele S5K3K1) ---- */
int      qcom_cam_sensor_has_vcm(QcomCamSensorId id);
int      qcom_cam_sensor_has_ois(QcomCamSensorId id);
uint8_t  qcom_cam_eeprom_addr7(QcomCamSensorId id);

uint32_t qcom_cam_vcm_init(const QcomCamOps *ops, QcomCamSensorId id);
uint32_t qcom_cam_vcm_standby(const QcomCamOps *ops, QcomCamSensorId id);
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
void     qcom_cam_ois_hall_to_shift_q16(QcomCamSensorId id, int16_t hall_x, int16_t hall_y,
                                        int32_t *out_dx_q16, int32_t *out_dy_q16);
int      qcom_cam_ois_parse_hall_packet(const uint8_t *buf, uint32_t len, uint64_t qtime_ns,
                                        uint64_t prev_last_ts_ns, QcomCamOisHallBatch *out_samples);
uint32_t qcom_cam_ois_read_hall_samples(const QcomCamOps *ops, QcomCamSensorId id,
                                        QcomCamOisChip chip, uint64_t qtime_ns,
                                        QcomCamOisHallBatch *out_samples);
uint32_t qcom_cam_ois_read_raw_gyro(const QcomCamOps *ops, QcomCamSensorId id,
                                    QcomCamOisChip chip, QcomCamOisRawGyro *out_gyro);

/* ---- Xiaomi 13 EEPROM Calibration Reader & Parser ---- */
void     qcom_cam_eeprom_defaults(QcomCamEepromCal *out_cal);
uint8_t  qcom_cam_eeprom_checksum(const uint8_t *buf, uint32_t start, uint32_t end_inclusive);
int      qcom_cam_eeprom_parse(QcomCamSensorId id, const uint8_t *hdr, uint32_t len, QcomCamEepromCal *out_cal);
uint32_t qcom_cam_eeprom_read(const QcomCamOps *ops, QcomCamSensorId id, QcomCamEepromCal *out_cal);
int      qcom_cam_eeprom_parse_ois_cal(QcomCamSensorId id, uint8_t module_id,
                                       const uint8_t *ois_blk, uint32_t ois_len,
                                       const uint8_t *drift_blk, uint32_t drift_len,
                                       QcomCamOisCal *out_ois);
uint32_t qcom_cam_eeprom_read_ois_cal(const QcomCamOps *ops, QcomCamSensorId id,
                                      uint8_t module_id, QcomCamOisCal *out_ois);
int      qcom_cam_eeprom_parse_lsc(QcomCamSensorId id, const uint8_t *lsc_blk, uint32_t len,
                                   QcomCamLscTable *out_lsc);
uint32_t qcom_cam_eeprom_read_lsc(const QcomCamOps *ops, QcomCamSensorId id, QcomCamLscTable *out_lsc);

/* ---- Closed-Loop Hardware AE + 50Hz/60Hz Anti-Banding Controller ---- */
void     qcom_cam_ae_init(QcomCamAeState *ae, QcomCamSensorId id, QcomCamModeId mode,
                          QcomCamAntibandingMode antiband);
void     qcom_cam_ae_set_antibanding(QcomCamAeState *ae, QcomCamAntibandingMode antiband);
void     qcom_cam_ae_set_auto(QcomCamAeState *ae, int auto_enable);
/* Returns 1 if sensor exposure/gain registers should be updated to (*out_lines, *out_gain_q8). */
int      qcom_cam_ae_step(QcomCamAeState *ae, uint32_t avg_luma10,
                          uint32_t *out_lines, uint32_t *out_gain_q8);

/* ---- Pure-Integer RAW10 CDAF Sharpness & Autofocus State Machine ---- */
uint64_t qcom_cam_cdaf_score_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt);
void     qcom_cam_af_init(QcomCamAfState *af, QcomCamSensorId id, const QcomCamEepromCal *cal);
void     qcom_cam_af_trigger(QcomCamAfState *af);
void     qcom_cam_af_set_auto(QcomCamAfState *af, int auto_enable);
uint16_t qcom_cam_af_set_manual(QcomCamAfState *af, uint16_t dac);
/* Advance CDAF by one frame's focus metric; returns 1 if lens should move to *out_next_dac. */
int      qcom_cam_af_step(QcomCamAfState *af, uint64_t score, uint16_t *out_next_dac);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_FOCUS_H */
