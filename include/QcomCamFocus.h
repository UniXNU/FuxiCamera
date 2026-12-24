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
#define FUXI_EEPROM_WIDE_ADDR7       0x51U  /* 8-bit 0xA2 (P24C128F / GT24P256F, CCI0 M1) */
#define FUXI_EEPROM_ULTRA_ADDR7      0x50U  /* 8-bit 0xA0 (GT24P64E, CCI0 M0) */
#define FUXI_EEPROM_TELE_ADDR7       0x54U  /* 8-bit 0xA8 (P24C64F, CCI1 M0) */
#define FUXI_EEPROM_FRONT_ADDR7      0x51U  /* 8-bit 0xA2 (GT24P64E, CCI1 M1) */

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
    QCOM_CAM_OIS_BU24618 = 2, /* Second-source Tele II OIS (0x60xx bank) */
} QcomCamOisChip;

typedef enum QcomCamOisMode {
    QCOM_CAM_OIS_MODE_OFF       = 0, /* Servo off */
    QCOM_CAM_OIS_MODE_CENTER    = 1, /* Servo on + optical center hold (prevents lens sag/blur) */
    QCOM_CAM_OIS_MODE_STABILIZE = 2, /* Active gyro optical stabilization */
} QcomCamOisMode;

typedef struct QcomCamOisInfo {
    QcomCamOisChip chip;
    QcomCamOisMode mode;
    uint32_t       fw_version;
    uint32_t       init_err;
} QcomCamOisInfo;

/* Parsed factory calibration from Xiaomi 13 sensor EEPROM */
typedef struct QcomCamEepromCal {
    uint8_t  present;
    uint8_t  module_valid;
    uint8_t  af_valid;
    uint8_t  awb_valid;
    uint16_t af_inf_dac;        /* Calibrated infinity DAC (0..1023) */
    uint16_t af_macro_dac;      /* Calibrated macro DAC (0..1023) */
    uint16_t af_hyperfocal_dac; /* Starting focus DAC */
    uint16_t awb_rg_q10;        /* Module D50 R/G * 1024 (BE16 @ 0x4B) */
    uint16_t awb_bg_q10;        /* Module D50 B/G * 1024 (BE16 @ 0x4D) */
    uint16_t awb_gbgr_q10;      /* Module D50 Gb/Gr * 1024 (BE16 @ 0x4F) */
    uint32_t read_err;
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

/* ---- Rohm BU24721 / BU24618 Safe OIS Centering & Mode API ---- */
/* NEVER erases or reflashes OIS internal NVM; releases standby and engages center hold. */
uint32_t qcom_cam_ois_init_center(const QcomCamOps *ops, QcomCamSensorId id, QcomCamOisInfo *out_info);
uint32_t qcom_cam_ois_set_mode(const QcomCamOps *ops, QcomCamSensorId id,
                               QcomCamOisChip chip, QcomCamOisMode mode);

/* ---- Xiaomi 13 EEPROM Calibration Reader & Parser ---- */
void     qcom_cam_eeprom_defaults(QcomCamEepromCal *out_cal);
uint8_t  qcom_cam_eeprom_checksum(const uint8_t *buf, uint32_t start, uint32_t end_inclusive);
int      qcom_cam_eeprom_parse(QcomCamSensorId id, const uint8_t *hdr, uint32_t len, QcomCamEepromCal *out_cal);
uint32_t qcom_cam_eeprom_read(const QcomCamOps *ops, QcomCamSensorId id, QcomCamEepromCal *out_cal);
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
