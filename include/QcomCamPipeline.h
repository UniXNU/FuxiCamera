/*
 * QcomCamPipeline.h - Pure-kernel SM8550 Titan 780 camera pipeline for Xiaomi 13 (fuxi).
 */
#ifndef QCOM_CAM_PIPELINE_H
#define QCOM_CAM_PIPELINE_H

#include "QcomCamHw.h"
#include "QcomCamCci.h"
#include "QcomCamCsiphy.h"
#include "QcomCamCsid.h"
#include "QcomCamVfe.h"
#include "QcomCamSensor.h"
#include "QcomCamIsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_CAM_ACTIVE_STREAMS 2U /* 0 = Rear (IMX800/OV13B10/S5K3K1), 1 = Front (OV32C) */

typedef struct QcomCamStreamState {
    QcomCamSensorId  sensor_id;
    uint8_t         *dma_va[2];
    uint64_t         dma_pa[2];
    uint32_t         dma_bytes;
    uint32_t         dma_shared;

    volatile int32_t streaming;
    volatile int32_t rst_done;
    uint32_t         active_buf;
    uint32_t         ready_buf;
    uint32_t         hw_frames;
    uint32_t         isr_count;
    uint32_t         rx_irq_last;
    uint32_t         rdi_irq_last;
    uint32_t         csid_ver;
    uint32_t         sensor_wr_ok;
    uint32_t         sensor_wr_err;
    uint32_t         probed;
    uint32_t         chip_id;
    uint32_t         probe_err;
} QcomCamStreamState;

typedef struct QcomCamPipeline {
    QcomCamOps          ops;
    QcomCamBringupState bringup;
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
    uint32_t            shared_dma_owner;
    QcomCamStreamState  streams[QCOM_CAM_ACTIVE_STREAMS];
} QcomCamPipeline;

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops);
int  qcom_cam_pipeline_bringup(QcomCamPipeline *p, const uint8_t *cmd_db, uint32_t db_sz, uint32_t tcs_idx);
int  qcom_cam_pipeline_select_rear(QcomCamPipeline *p, QcomCamSensorId sensor_id);
int  qcom_cam_pipeline_attach_dma(QcomCamPipeline *p, uint32_t idx,
                                  uint8_t *va0, uint64_t pa0,
                                  uint8_t *va1, uint64_t pa1,
                                  uint32_t bytes, int shared);
int  qcom_cam_pipeline_start(QcomCamPipeline *p, uint32_t idx);
void qcom_cam_pipeline_stop(QcomCamPipeline *p, uint32_t idx);
void qcom_cam_pipeline_idle(QcomCamPipeline *p);
void qcom_cam_pipeline_wake(QcomCamPipeline *p);
int  qcom_cam_pipeline_isr(QcomCamPipeline *p, uint32_t idx, int *out_frame_ready);
int  qcom_cam_pipeline_copy_nv12(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h);
int  qcom_cam_pipeline_copy_yuy2(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_PIPELINE_H */
