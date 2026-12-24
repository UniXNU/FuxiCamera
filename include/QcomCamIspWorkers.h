/*
 * QcomCamIspWorkers.h - Freestanding 4-band parallel Chromatix ISP dispatch
 * for SM8550 Gold-core kernel workers (zero FP/NEON, bit-exact 4-band == 1-band).
 */
#ifndef QCOM_CAM_ISP_WORKERS_H
#define QCOM_CAM_ISP_WORKERS_H

#include "QcomCamIsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_CAM_ISP_WORKERS 4U

typedef struct QcomCamIspBand {
    uint32_t wy_start;    /* Working (pre-rotation) start row, even/tile-aligned */
    uint32_t wy_end;      /* Working end row (exclusive) */
    uint32_t raw_y_start; /* First raw row read by this band (including halo) */
    uint32_t raw_y_end;   /* Last raw row read (exclusive, including halo) */
} QcomCamIspBand;

typedef void (*QcomCamIspInvalFn)(void *ctx, const void *addr, size_t len);
typedef void (*QcomCamIspDispatchFn)(void *ctx, uint32_t band_count);

typedef struct QcomCamIspJob {
    const uint8_t      *raw;
    QcomCamIspOutputFmt out_fmt;
    uint8_t            *plane0;
    uint32_t            stride0;
    uint8_t            *plane1;
    uint32_t            stride1;
    uint32_t            band_count;
    QcomCamIspBand      bands[QCOM_CAM_ISP_WORKERS];
    QcomCamIspInvalFn   inval_fn;
    void               *inval_ctx;
    QcomCamIspFrameCtx  ctx;
} QcomCamIspJob;

/* Partition work_h into 1..4 non-overlapping bands with raw read halos for 5x5 demosaic & ASF35 */
uint32_t qcom_cam_isp_compute_bands(uint32_t raw_h, uint32_t work_h, uint32_t requested_bands,
                                    QcomCamIspBand out_bands[QCOM_CAM_ISP_WORKERS]);

/* Prepare frame context & band table once per frame (returns 0 on success, negative on error) */
int qcom_cam_isp_job_prepare(QcomCamIspJob *job,
                             const uint8_t *raw, uint32_t raw_w, uint32_t raw_h, uint32_t raw_stride,
                             const QcomCamIspConfig *cfg,
                             QcomCamIspOutputFmt out_fmt,
                             uint8_t *plane0, uint32_t stride0,
                             uint8_t *plane1, uint32_t stride1,
                             uint32_t dst_w, uint32_t dst_h,
                             uint32_t requested_bands,
                             QcomCamIspInvalFn inval_fn, void *inval_ctx,
                             QcomCamCompactStats *opt_stats);

/* Execute a single horizontal band (thread-safe across disjoint band_idx 0..band_count-1) */
void qcom_cam_isp_job_run_band(const QcomCamIspJob *job, uint32_t band_idx);

/* Execute all bands synchronously in order (100% bit-exact fallback when workers unavailable) */
void qcom_cam_isp_job_run_sync(const QcomCamIspJob *job);

/* Dispatch bands via custom parallel worker pool callback (or sync fallback if dispatch == NULL) */
void qcom_cam_isp_job_execute(const QcomCamIspJob *job, QcomCamIspDispatchFn dispatch,
                              void *dispatch_ctx, QcomCamIspMetrics *out_metrics);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_ISP_WORKERS_H */
