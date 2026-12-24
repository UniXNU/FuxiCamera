/*
 * QcomCamPipeline.h - Pure-kernel SM8550 Titan 780 4-camera concurrent pipeline
 * with lock-free 3-slot RAW10 + PDAF DMA rings for Xiaomi 13 (fuxi).
 */
#ifndef QCOM_CAM_PIPELINE_H
#define QCOM_CAM_PIPELINE_H

#include "QcomCamHw.h"
#include "QcomCamCci.h"
#include "QcomCamCsiphy.h"
#include "QcomCamCsid.h"
#include "QcomCamVfe.h"
#include "QcomCamSensor.h"
#include "QcomCamFocus.h"
#include "QcomCamIsp.h"
#include "QcomCamIspWorkers.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Dedicated 1:1 hardware streams:
 *   0 = Wide IMX800      (CSIPHY2 -> CSID0      -> VFE0      WM[23] RAW + WM[24] PD)
 *   1 = Front OV32C      (CSIPHY4 -> CSID_LITE1 -> VFE_LITE1 WM[0]  RAW)
 *   2 = Ultra OV13B10    (CSIPHY0 -> CSID_LITE0 -> VFE_LITE0 WM[0]  RAW)
 *   3 = Tele S5K3K1      (CSIPHY1 -> CSID1      -> VFE1      WM[23] RAW + WM[24] PD) */
#define QCOM_CAM_ACTIVE_STREAMS 4U
#define QCOM_CAM_RAW_RING_SLOTS 3U
#define QCOM_CAM_PD_RING_SLOTS  3U
#define QCOM_CAM_SLOT_FRESH_BIT 0x80000000U
#define QCOM_CAM_SLOT_IDX_MASK  0x00000003U

typedef struct QcomCamStreamState {
    QcomCamSensorId   sensor_id;
    QcomCamModeId     mode_id;

    /* Per-stream independent 3-slot (or 2-slot fallback) RAW10 DMA ring */
    uint8_t          *dma_va[QCOM_CAM_RAW_RING_SLOTS];
    uint64_t          dma_pa[QCOM_CAM_RAW_RING_SLOTS];
    uint32_t          dma_bytes;
    uint32_t          raw_ring_count;

    /* Per-stream independent 3-slot (or 2-slot) PDAF DMA ring (Wide & Tele) */
    uint8_t          *pd_va[QCOM_CAM_PD_RING_SLOTS];
    uint64_t          pd_pa[QCOM_CAM_PD_RING_SLOTS];
    uint32_t          pd_bytes;
    uint32_t          pd_ring_count;
    uint8_t           pd_active;
    uint8_t           pad[3];
    QcomCamPdModeInfo pd_mode;

    /* Lock-free atomic mailbox indices (disjoint permutation of {0,1,2} when 3-slot) */
    volatile int32_t  streaming;
    volatile int32_t  rst_done;
    uint32_t          raw_hw_slot;
    volatile uint32_t raw_latest_slot; /* slot_idx | QCOM_CAM_SLOT_FRESH_BIT */
    uint32_t          raw_cpu_slot;
    uint32_t          pd_hw_slot;
    volatile uint32_t pd_latest_slot;  /* slot_idx | QCOM_CAM_SLOT_FRESH_BIT */
    uint32_t          pd_cpu_slot;

    uint32_t          active_buf;
    uint32_t          ready_buf;
    uint32_t          hw_frames;
    uint32_t          pd_frames;
    uint32_t          isr_count;
    uint32_t          rx_irq_last;
    uint32_t          rdi_irq_last;
    uint32_t          pd_rdi_irq_last;
    uint32_t          csid_ver;
    uint32_t          sensor_wr_ok;
    uint32_t          sensor_wr_err;
    uint32_t          probed;
    uint32_t          chip_id;
    uint32_t          probe_err;
    QcomCamAfState      af;
    QcomCamAeState      ae;
    QcomCamAwbState     awb;
    QcomCamIspConfig    isp_cfg;
    QcomCamIspMetrics   last_metrics;
    QcomCamCompactStats last_stats;
} QcomCamStreamState;

/* Complete 3A telemetry snapshot (ready for V57AP 79-slot META) */
typedef struct QcomCamera3ATelemetry {
    uint64_t shutter_ns;        /* Realized exposure integration time in nanoseconds */
    uint32_t shutter_lines;     /* Realized exposure lines */
    uint32_t again_q8;          /* Realized sensor analog gain (Q8: 256 = 1.0x) */
    uint32_t sensor_dgain_q8;   /* Realized sensor digital gain (Q8: 256 = 1.0x) */
    uint32_t isp_dgain_q8;      /* Synchronized frame-aligned ISP residual digital gain (Q8) */
    uint32_t lux;               /* Estimated physical scene illuminance in Lux */
    uint32_t lux_idx;           /* Chromatix Lux Index (0..1000) */
    int32_t  ae_bias_q8;        /* Active EV exposure bias in Q7.8 (-1536..+1536) */
    uint8_t  ae_locked;         /* 1 if AE lock active */
    uint8_t  ae_settled;        /* 1 if unified AE settled within deadband */
    uint8_t  ae_manual;         /* 1 if manual AE active */
    uint8_t  antibanding_mode;  /* QcomCamAntibandingMode (0=off, 1=50Hz, 2=60Hz) */
    uint32_t avg_luma10;        /* Linear 10-bit green mean (0..1023) */
    uint32_t target_luma8;      /* Chromatix FrameSA/SatPrevSA target luma (0..255) */
    uint32_t cct_kelvin;        /* Smoothed multi-zone Chromatix CCT in Kelvin */
    uint32_t wb_gains_q12[3];   /* Applied [R, G, B] WB gains in Q12 (4096 = 1.0x) */
    uint32_t rg_gain_q14;       /* Applied R/G gain in Q14 (16384 = 1.0x) */
    uint32_t bg_gain_q14;       /* Applied B/G gain in Q14 (16384 = 1.0x) */
    int16_t  ccm_q12[9];        /* Applied 5-CCT 3x3 CCM in Q12 (row-sum == 4096) */
    uint8_t  awb_locked;        /* 1 if AWB lock active */
    uint8_t  awb_manual;        /* 1 if manual AWB active */
    uint8_t  isp_quality;       /* Active QcomCamIspQuality */
    uint8_t  orientation_comp;  /* 1 if orientation rotation/mirror enabled */
} QcomCamera3ATelemetry;

typedef struct QcomCamPipeline {
    QcomCamOps          ops;
    QcomCamBringupState bringup;
    QcomCamPowerState   power;
    uint32_t            powered_up;
    uint32_t            sensors_awake;
    uint32_t            smmu_cb;
    uint32_t            cci0_ver;
    uint32_t            cci1_ver;
    uint32_t            cci0_rst_ok;
    uint32_t            cci1_rst_ok;
    uint32_t            ultra_probed;
    uint32_t            ultra_chip_id;
    uint32_t            ultra_err;
    uint32_t            tele_probed;
    uint32_t            tele_chip_id;
    uint32_t            tele_err;
    uint8_t             lrc_uploaded;
    uint8_t             qsc_uploaded;
    uint8_t             pad[2];
    QcomCamEepromCal    eeprom[QCOM_CAM_SENSOR_COUNT];
    QcomCamLscTable     lsc[QCOM_CAM_SENSOR_COUNT];
    QcomCamOisInfo      ois[QCOM_CAM_SENSOR_COUNT];
    QcomCamPdafCal      pdaf_cal[2]; /* [0] = Wide IMX800, [1] = Tele S5K3K1 */
    QcomCamStreamState  streams[QCOM_CAM_ACTIVE_STREAMS];
} QcomCamPipeline;

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops);
int  qcom_cam_pipeline_bringup(QcomCamPipeline *p, const uint8_t *cmd_db, uint32_t db_sz, uint32_t tcs_idx);
int  qcom_cam_pipeline_select_rear(QcomCamPipeline *p, QcomCamSensorId sensor_id);
int  qcom_cam_pipeline_set_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode);

/* Per-stream independent 3-slot (or 2-slot) RAW10 & PD DMA ring attachment */
int  qcom_cam_pipeline_attach_raw_ring(QcomCamPipeline *p, uint32_t idx,
                                       uint8_t *const *vas, const uint64_t *pas,
                                       uint32_t slot_count, uint32_t bytes);
int  qcom_cam_pipeline_attach_pd_ring(QcomCamPipeline *p, uint32_t idx,
                                      uint8_t *const *vas, const uint64_t *pas,
                                      uint32_t slot_count, uint32_t bytes);
void qcom_cam_pipeline_detach_rings(QcomCamPipeline *p, uint32_t idx);

/* Backward-compatible 2-slot RAW attachment (per-stream, zero global shared-DMA lockout) */
int  qcom_cam_pipeline_attach_dma(QcomCamPipeline *p, uint32_t idx,
                                  uint8_t *va0, uint64_t pa0,
                                  uint8_t *va1, uint64_t pa1,
                                  uint32_t bytes, int shared);

int  qcom_cam_pipeline_start(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_start_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode);
void qcom_cam_pipeline_stop(QcomCamPipeline *p, uint32_t idx);
void qcom_cam_pipeline_idle(QcomCamPipeline *p);
void qcom_cam_pipeline_wake(QcomCamPipeline *p);

int  qcom_cam_pipeline_isr_ex(QcomCamPipeline *p, uint32_t idx, int *out_raw_ready, int *out_pd_ready);
int  qcom_cam_pipeline_isr(QcomCamPipeline *p, uint32_t idx, int *out_frame_ready);

/* Lock-free consumer slot acquisition (swaps fresh latest_slot into exclusive cpu_slot) */
int  qcom_cam_pipeline_acquire_raw_slot(QcomCamPipeline *p, uint32_t idx,
                                        const uint8_t **out_va, uint32_t *out_bytes);
int  qcom_cam_pipeline_acquire_pd_slot(QcomCamPipeline *p, uint32_t idx,
                                       const uint8_t **out_va, uint32_t *out_bytes);
const QcomCamPdafCal *qcom_cam_pipeline_pdaf_cal(const QcomCamPipeline *p, QcomCamSensorId id);

/* Focus (Hybrid PDAF + Touch/Face ROI + AK7314), AE/Anti-banding, OIS, and ISP control helpers */
int  qcom_cam_pipeline_set_focus_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable);
int  qcom_cam_pipeline_set_focus_dac(QcomCamPipeline *p, uint32_t idx, uint16_t dac);
int  qcom_cam_pipeline_set_af_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAfRoi *roi);
int  qcom_cam_pipeline_update_face_roi(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamAfRoi *face_roi, int face_present);
int  qcom_cam_pipeline_trigger_af(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_step_af(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_set_ae_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable);
int  qcom_cam_pipeline_set_ae_lock(QcomCamPipeline *p, uint32_t idx, int lock);
int  qcom_cam_pipeline_set_ae_bias(QcomCamPipeline *p, uint32_t idx, int32_t bias_ev_q8);
int  qcom_cam_pipeline_set_ae_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAeRoi *roi);
int  qcom_cam_pipeline_set_ae_metering(QcomCamPipeline *p, uint32_t idx, QcomCamAeMeterMode mode);
int  qcom_cam_pipeline_set_ae_max_gain(QcomCamPipeline *p, uint32_t idx, uint32_t max_gain_q8);
int  qcom_cam_pipeline_set_manual_ae(QcomCamPipeline *p, uint32_t idx,
                                     uint64_t shutter_ns, uint32_t again_q8);
int  qcom_cam_pipeline_set_awb_lock(QcomCamPipeline *p, uint32_t idx, int lock);
int  qcom_cam_pipeline_set_manual_awb(QcomCamPipeline *p, uint32_t idx,
                                      uint32_t r_gain_q12, uint32_t g_gain_q12, uint32_t b_gain_q12);
int  qcom_cam_pipeline_set_isp_quality(QcomCamPipeline *p, uint32_t idx, QcomCamIspQuality quality);
int  qcom_cam_pipeline_set_orientation_compensate(QcomCamPipeline *p, uint32_t idx,
                                                  int enable, int allow_front_mirror);
int  qcom_cam_pipeline_set_antibanding(QcomCamPipeline *p, uint32_t idx, QcomCamAntibandingMode mode);
int  qcom_cam_pipeline_step_ae(QcomCamPipeline *p, uint32_t idx, uint32_t avg_luma10);
int  qcom_cam_pipeline_step_ae_unified(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamCompactStats *stats, uint32_t frame_seq);
int  qcom_cam_pipeline_get_3a_telemetry(const QcomCamPipeline *p, uint32_t idx,
                                        QcomCamera3ATelemetry *out);
void qcom_cam_pipeline_sync_frame_isp_cfg(QcomCamPipeline *p, uint32_t idx, uint32_t frame_seq);
int  qcom_cam_pipeline_set_ois_mode(QcomCamPipeline *p, uint32_t idx, QcomCamOisMode mode);
int  qcom_cam_pipeline_set_ois_gyro_role(QcomCamPipeline *p, uint32_t idx, int is_master);
int  qcom_cam_pipeline_read_ois_hall(QcomCamPipeline *p, uint32_t idx, uint64_t qtime_ns,
                                     QcomCamOisHallBatch *out_samples);
QcomCamIspConfig *qcom_cam_pipeline_isp_config(QcomCamPipeline *p, uint32_t idx);

/* Frame debayer + RAW10 / PD output helpers */
int  qcom_cam_pipeline_copy_pd(QcomCamPipeline *p, uint32_t idx,
                               uint8_t *dst, size_t dst_bytes, uint32_t *out_bytes);
int  qcom_cam_pipeline_copy_nv12_strided_metrics(QcomCamPipeline *p, uint32_t idx,
                                                 uint8_t *y_dst, uint32_t y_stride,
                                                 uint8_t *uv_dst, uint32_t uv_stride,
                                                 uint32_t dst_w, uint32_t dst_h,
                                                 QcomCamIspMetrics *out_metrics);
int  qcom_cam_pipeline_copy_bgra_strided_metrics(QcomCamPipeline *p, uint32_t idx,
                                                 uint8_t *bgra_dst, uint32_t bgra_stride,
                                                 uint32_t dst_w, uint32_t dst_h,
                                                 QcomCamIspMetrics *out_metrics);
int  qcom_cam_pipeline_copy_raw10(const QcomCamPipeline *p, uint32_t idx,
                                  uint8_t *dst, uint32_t dst_stride,
                                  uint32_t dst_h, size_t dst_bytes);
int  qcom_cam_pipeline_copy_nv12_metrics(QcomCamPipeline *p, uint32_t idx,
                                         uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                         QcomCamIspMetrics *out_metrics);
int  qcom_cam_pipeline_copy_yuy2_metrics(QcomCamPipeline *p, uint32_t idx,
                                         uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                         QcomCamIspMetrics *out_metrics);
int  qcom_cam_pipeline_copy_bgra_metrics(QcomCamPipeline *p, uint32_t idx,
                                         uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h,
                                         QcomCamIspMetrics *out_metrics);
int  qcom_cam_pipeline_copy_nv12(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_cam_pipeline_copy_yuy2(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_cam_pipeline_copy_bgra(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_PIPELINE_H */
