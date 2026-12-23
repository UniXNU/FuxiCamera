/*
 * QcomCameraDarwin.h - XNU/IOKit kernel bridge ABI for Xiaomi 13 (fuxi) SM8550 cameras.
 */
#ifndef QCOM_CAMERA_DARWIN_H
#define QCOM_CAMERA_DARWIN_H

#include <stdint.h>
#include "QcomCamPipeline.h"

#ifdef __cplusplus
extern "C" {
#endif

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
} QcomCameraInfo;

extern volatile int32_t native_camera_stats[16];

int  qcom_camera_probe(void);
void qcom_camera_shutdown(void);

int  qcom_camera_start(uint32_t idx);
void qcom_camera_stop(uint32_t idx);
void qcom_camera_idle(void);
int  qcom_camera_select_rear(QcomCamSensorId sensor_id);
int  qcom_camera_copy_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_camera_copy_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_camera_grab_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                           uint32_t *last_seq, uint32_t timeout_ms);
int  qcom_camera_set_exposure(uint32_t idx, uint32_t lines);
int  qcom_camera_set_gain(uint32_t idx, uint16_t gain_reg);
void qcom_camera_get_info(QcomCameraInfo *out);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAMERA_DARWIN_H */
