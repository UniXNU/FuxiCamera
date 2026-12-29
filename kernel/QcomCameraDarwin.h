/*
 * QcomCameraDarwin.h - XNU/IOKit kernel bridge ABI for Xiaomi 13 (fuxi) SM8550 cameras.
 */
#ifndef QCOM_CAMERA_DARWIN_H
#define QCOM_CAMERA_DARWIN_H

#include <stdint.h>
#include "QcomCamPipeline.h"

#ifdef __cplusplus
class IOMemoryDescriptor;
extern "C" {
#endif

typedef enum QcomCamFlashMode {
    QCOM_CAM_FLASH_OFF   = 0,
    QCOM_CAM_FLASH_AUTO  = 1,
    QCOM_CAM_FLASH_ON    = 2,
    QCOM_CAM_FLASH_TORCH = 3,
} QcomCamFlashMode;

typedef struct QcomCameraInfo {
    uint32_t powered_up;
    uint32_t sensors_awake;
    uint32_t smmu_cb;
    uint32_t cci0_ver;
    uint32_t cci1_ver;
    uint32_t rear_probed;
    uint32_t rear_chip_id;
    uint32_t rear_probe_err;
    uint32_t front_probed;
    uint32_t front_chip_id;
    uint32_t front_probe_err;
    uint32_t ultra_probed;
    uint32_t ultra_chip_id;
    uint32_t tele_probed;
    uint32_t tele_chip_id;
    uint32_t rear_frames;
    uint32_t front_frames;
    uint32_t rear_isr_count;
    uint32_t front_isr_count;
    uint32_t rear_streaming;
    uint32_t front_streaming;
    int32_t  bringup_error;
    uint32_t ultra_frames;
    uint32_t tele_frames;
    uint32_t ultra_isr_count;
    uint32_t tele_isr_count;
    uint32_t ultra_streaming;
    uint32_t tele_streaming;
    uint32_t wide_pd_frames;
    uint32_t tele_pd_frames;
    uint64_t total_dma_bytes;
    /* Live pure-hardware Titan 780 zero-copy pipeline telemetry */
    uint32_t hw_mode;
    uint32_t smmu_ready;
    uint32_t icp_ready;
    uint32_t cdm_submits;
    uint32_t ife_frames;
    uint32_t ipe_frames;
    uint32_t bps_frames;
    uint32_t zero_copy_done;
    uint32_t scratch_drops;
    uint32_t afd_hz;
    uint32_t ois_mode;
    uint32_t eis_samples;
} QcomCameraInfo;

typedef struct QcomCameraStreamTelemetry {
    uint32_t sensor_id;
    uint32_t mode_id;
    uint32_t streaming;
    uint32_t hw_frames;
    uint32_t raw_width;
    uint32_t raw_height;
    uint32_t max_fps;
    uint32_t exposure_lines;
    uint32_t gain_q8;
    uint32_t ae_settled;
    uint32_t focus_dac;
    uint32_t af_phase;
    uint32_t est_cct_k;
    uint32_t avg_luma10;
    uint32_t gain_r_q8;
    uint32_t gain_g_q8;
    uint32_t gain_b_q8;
    uint32_t reserved;
} QcomCameraStreamTelemetry;

typedef struct QcomCamPdafTelemetry {
    uint32_t     pd_active;
    uint32_t     pd_frames;
    uint32_t     pd_width;
    uint32_t     pd_height;
    uint32_t     pd_stride;
    uint32_t     pd_bytes;
    uint32_t     af_phase;
    uint32_t     cur_dac;
    uint32_t     vcm_data_bits;
    uint32_t     conf_q10;
    int32_t      pd_raw_q8;
    int32_t      pd_corr_q8;
    int32_t      delta_dac;
    int32_t      dcc_q;
    uint32_t     dcc_q_format;
    int8_t       dcc_sign;
    uint8_t      used_ext_otp;
    uint8_t      lrc_uploaded;
    uint8_t      qsc_uploaded;
    QcomCamAfRoi roi;
} QcomCamPdafTelemetry;

extern volatile int32_t native_camera_stats[16];
extern volatile int32_t native_camera_hw_stats[12];

int  qcom_camera_probe(void);
void qcom_camera_shutdown(void);

int  qcom_camera_start(uint32_t idx);
int  qcom_camera_start_stream(uint32_t idx, QcomCamModeId mode);
void qcom_camera_stop(uint32_t idx);
void qcom_camera_stop_stream(uint32_t idx);
void qcom_camera_idle(void);
int  qcom_camera_select_rear(QcomCamSensorId sensor_id);
QcomCamSensorId qcom_camera_get_rear_sensor(void);
size_t qcom_camera_total_dma_bytes(void);

/* Multi-resolution / multi-framerate mode selection */
int           qcom_camera_set_mode(uint32_t idx, QcomCamModeId mode);
QcomCamModeId qcom_camera_get_mode(uint32_t idx);

/* Frame copy, RAW10 / PD read & blocking grab helpers (lock-free 3-slot rings) */
int  qcom_camera_read_frame(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                            uint32_t dst_h, size_t dst_bytes,
                            uint32_t *last_seq, uint32_t timeout_ms);
int  qcom_camera_read_pd(uint32_t idx, uint8_t *dst, size_t dst_bytes,
                         uint32_t *out_bytes, uint32_t *last_pd_seq, uint32_t timeout_ms);
int  qcom_camera_copy_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_camera_copy_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_camera_copy_bgra(uint32_t idx, uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_camera_copy_raw10(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                            uint32_t dst_h, size_t dst_bytes);
int  qcom_camera_grab_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                           uint32_t *last_seq, uint32_t timeout_ms);
int  qcom_camera_grab_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                           uint32_t *last_seq, uint32_t timeout_ms);
int  qcom_camera_grab_nv12_strided(uint32_t idx, uint8_t *y_dst, uint32_t y_stride,
                                   uint8_t *uv_dst, uint32_t uv_stride,
                                   uint32_t dst_w, uint32_t dst_h,
                                   uint32_t *last_seq, uint32_t timeout_ms);
int  qcom_camera_grab_bgra_strided(uint32_t idx, uint8_t *bgra_dst, uint32_t bgra_stride,
                                   uint32_t dst_w, uint32_t dst_h,
                                   uint32_t *last_seq, uint32_t timeout_ms);

/* Exposure, Gain, Anti-Banding, White Balance, Brightness, and Color Space controls (UVC CT/PU) */
int  qcom_camera_set_exposure(uint32_t idx, uint32_t lines);
int  qcom_camera_set_gain(uint32_t idx, uint16_t gain_reg);
int  qcom_camera_set_gain_q8(uint32_t idx, uint32_t gain_q8);
int  qcom_camera_set_ae_auto(uint32_t idx, int auto_enable);
int  qcom_camera_set_antibanding(uint32_t idx, QcomCamAntibandingMode mode);
int  qcom_camera_set_wb_auto(uint32_t idx, int auto_enable);
int  qcom_camera_set_wb_temp(uint32_t idx, uint32_t temp_k);
int  qcom_camera_set_brightness(uint32_t idx, int32_t offset);
int  qcom_camera_set_color_space(uint32_t idx, const QcomCamColorSpace *color);

/* Focus (AK7314 VCM AF/MF + Hybrid PDAF + Touch/Face ROI) & OIS (BU24721 / BU24618) controls */
int      qcom_camera_set_focus_auto(uint32_t idx, int auto_enable);
int      qcom_camera_set_focus_dac(uint32_t idx, uint16_t dac);
uint16_t qcom_camera_get_focus_dac(uint32_t idx);
int      qcom_camera_set_af_roi(uint32_t idx, const QcomCamAfRoi *roi);
int      qcom_camera_set_focus_roi(uint32_t idx, const QcomCamAfRoi *roi);
int      qcom_camera_update_face_roi(uint32_t idx, const QcomCamAfRoi *face_roi, int face_present);
int      qcom_camera_get_focus_state(uint32_t idx, QcomCamAfState *out_state);
int      qcom_camera_get_pdaf_telemetry(uint32_t idx, QcomCamPdafTelemetry *out);
int      qcom_camera_trigger_af(uint32_t idx);
int      qcom_camera_hint_af(uint32_t idx);
int      qcom_camera_capture_stills(uint32_t idx, const QcomCamStillFrame *frames, uint32_t count);
int      qcom_camera_frame_exposure(uint32_t idx, uint64_t sof_qtimer, QcomCamAePending *out);
int      qcom_camera_set_ois_mode(uint32_t idx, QcomCamOisMode mode);
int      qcom_camera_set_ois_gyro_role(uint32_t idx, int is_master);
int      qcom_camera_get_ois_info(QcomCamSensorId id, QcomCamOisInfo *out);
int      qcom_camera_read_ois_hall(uint32_t idx, QcomCamOisHallBatch *out_samples);
int      qcom_camera_read_motion(uint32_t idx, QcomCamMotionBatch *out);
uint64_t qcom_camera_qtimer_ticks(void); /* 19.2 MHz system counter */
int      qcom_camera_get_eeprom(QcomCamSensorId id, QcomCamEepromCal *out);
int      qcom_camera_get_lsc(QcomCamSensorId id, QcomCamLscTable *out);

/* Synchronized QcomPmicFlash hooks (weak extern "C" link, safe when QcomPmicFlash absent) */
int  qcom_camera_flash_available(void);
int  qcom_camera_set_flash_mode(uint32_t idx, QcomCamFlashMode mode);
QcomCamFlashMode qcom_camera_get_flash_mode(uint32_t idx);
int  qcom_camera_set_torch_cct(uint32_t level_milli, uint32_t warm_permille);
int  qcom_camera_capture_still_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                    int use_flash, uint32_t timeout_ms);
int  qcom_camera_capture_still_nv12_strided(uint32_t idx, uint8_t *y_dst, uint32_t y_stride,
                                            uint8_t *uv_dst, uint32_t uv_stride,
                                            uint32_t dst_w, uint32_t dst_h,
                                            int use_flash, uint32_t warm_permille,
                                            uint32_t timeout_ms, uint32_t *out_flash_fired,
                                            uint32_t *out_strobe_ma, uint32_t *out_strobe_cct);
int  qcom_camera_capture_still_bgra_strided(uint32_t idx, uint8_t *bgra_dst, uint32_t bgra_stride,
                                            uint32_t dst_w, uint32_t dst_h,
                                            int use_flash, uint32_t warm_permille,
                                            uint32_t timeout_ms, uint32_t *out_flash_fired,
                                            uint32_t *out_strobe_ma, uint32_t *out_strobe_cct);

/* Unified single-master 3A (AE/AWB) & Chromatix ISP controls + V57AP META telemetry */
int  qcom_camera_set_ae_lock(uint32_t idx, int lock);
int  qcom_camera_set_ae_bias(uint32_t idx, int32_t bias_ev_q8);
int  qcom_camera_set_ae_roi(uint32_t idx, const QcomCamAeRoi *roi);
int  qcom_camera_set_ae_metering(uint32_t idx, QcomCamAeMeterMode mode);
int  qcom_camera_set_ae_max_gain(uint32_t idx, uint32_t max_gain_q8);
int  qcom_camera_set_manual_ae(uint32_t idx, uint64_t shutter_ns, uint32_t again_q8);
int  qcom_camera_set_awb_lock(uint32_t idx, int lock);
int  qcom_camera_set_manual_awb(uint32_t idx, uint32_t r_gain_q12, uint32_t g_gain_q12, uint32_t b_gain_q12);
int  qcom_camera_set_frame_skip(uint32_t idx, uint32_t ratio);
int  qcom_camera_set_rate_ratio(uint32_t idx, uint32_t ratio);
int  qcom_camera_set_fps_limit(uint32_t idx, uint32_t fps_q8);
void qcom_camera_set_three_rear(int on);
int  qcom_camera_set_isp_quality(uint32_t idx, QcomCamIspQuality quality);
int  qcom_camera_set_orientation_compensate(uint32_t idx, int enable, int allow_front_mirror);
int  qcom_camera_get_3a_telemetry(uint32_t idx, QcomCamera3ATelemetry *out);

void qcom_camera_get_info(QcomCameraInfo *out);
int  qcom_camera_get_stream_telemetry(uint32_t idx, QcomCameraStreamTelemetry *out);

/* ---- Pure-Hardware Titan 780 Zero-Copy SMMU / IFE / IPE / BPS Bridge APIs ---- */
int      qcom_camera_smmu_map_surface(const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                                      uint32_t cb_mask, uint64_t *out_iova, uint64_t *out_bytes);
int      qcom_camera_smmu_unmap_surface(uint64_t iova, uint64_t bytes, uint32_t cb_mask);
void     qcom_camera_set_completion_cb(QcomCamHwDoneFn cb, void *ctx);
int      qcom_camera_submit_zero_copy_job(uint32_t idx, const QcomCamZeroCopyTarget *target);
int      qcom_camera_attach_zero_copy_video(uint32_t idx, uint64_t primary_cookie,
                                            const QcomCamZeroCopyTarget *video_fields);
void     qcom_camera_flush_zero_copy_jobs(uint32_t idx, int status);
int      qcom_camera_capture_still_zero_copy(uint32_t idx, const QcomCamZeroCopyTarget *target,
                                             uint32_t timeout_ms, uint32_t *out_flash_fired,
                                             uint32_t *out_strobe_ma, uint32_t *out_strobe_cct);
int      qcom_camera_set_eis_enable(uint32_t idx, int enable);
void     qcom_camera_get_hw_telemetry(QcomCamHwTelemetry *out);
void     qcom_camera_get_hw_debug(QcomCamHwDebug *out, uint32_t out_isr[4]);
void     qcom_camera_get_hw_fault(QcomCamHwFaultDiag *out);
uint32_t qcom_camera_hw_process_pending(void);

/* ---- JPEG encoder core (cam-jpeg=1, or `camdbg jpeg 1`), for the VideoToolbox host in drivers/QcomIris ---- */
/* 1 when encode requests are served. The core has power only while a stream runs. */
int      qcom_camera_jpeg_available(void);
#ifdef __cplusplus
/* One NV12 image (Cb first, both planes of the same stride) from src into dst as a complete baseline JPEG file, 4:2:0. quant is
 * the luma and then the chroma table, 64 entries each, by rows. Returns an IOReturn; kIOReturnOverrun: dst is too small. */
int      qcom_camera_jpeg_encode(IOMemoryDescriptor *src, uint32_t width, uint32_t height, uint32_t stride,
                                 uint64_t luma_offset, uint64_t chroma_offset, const uint16_t quant[128],
                                 IOMemoryDescriptor *dst, uint32_t *out_bytes);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAMERA_DARWIN_H */
