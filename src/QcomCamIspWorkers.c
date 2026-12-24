/*
 * QcomCamIspWorkers.c - Freestanding 4-band parallel Chromatix ISP engine
 * for SM8550 Gold-core kernel workers.
 *
 * Splits each frame's working height into 1..4 non-overlapping even/tile-aligned
 * horizontal bands with exact raw read halos so 4-band parallel execution produces
 * 100% bit-exact identical output to 1-band serial execution across all ISP stages
 * (5x5 Hamilton-Adams, 2x2 quad, Quad-Bayer remosaic, BPC, LSC, ANR14, TF22, LTM20,
 * Gamma15, ASF35, and 32x32 cache-blocked 90/270/mirror rotation).
 */
#include "QcomCamIspWorkers.h"

uint32_t qcom_cam_isp_compute_bands(uint32_t raw_h, uint32_t work_h, uint32_t requested_bands,
                                    QcomCamIspBand out_bands[QCOM_CAM_ISP_WORKERS])
{
    if (!out_bands || work_h == 0U || raw_h == 0U) return 0U;

    uint32_t n = requested_bands;
    if (n < 1U) n = 1U;
    if (n > QCOM_CAM_ISP_WORKERS) n = QCOM_CAM_ISP_WORKERS;
    /* Require at least 4 even rows per band */
    while (n > 1U && work_h < n * 4U) {
        n--;
    }

    /* Align interior band splits to 32-row tile boundaries when tall enough (else even rows) */
    const uint32_t align = (work_h >= n * 64U) ? 32U : 2U;
    uint32_t cur = 0U;
    uint32_t actual = 0U;

    for (uint32_t b = 0U; b < n && cur < work_h; b++) {
        uint32_t end;
        if (b + 1U == n) {
            end = work_h;
        } else {
            const uint32_t rem_rows = work_h - cur;
            const uint32_t rem_bands = n - b;
            uint32_t chunk = (rem_rows + rem_bands - 1U) / rem_bands;
            chunk = ((chunk + align - 1U) / align) * align;
            if (chunk == 0U) chunk = align;
            end = cur + chunk;
            if (end > work_h) end = work_h;
        }
        if (end <= cur) break;

        /* Compute conservative raw row read range including 5x5 + BPC + ANR/ASF halo (+8 raw rows) */
        const uint32_t raw_lo_base = (uint32_t)(((uint64_t)cur * (uint64_t)raw_h) / (uint64_t)work_h);
        const uint32_t raw_hi_base = (uint32_t)(((uint64_t)end * (uint64_t)raw_h + (uint64_t)work_h - 1ULL) / (uint64_t)work_h);
        const uint32_t raw_lo = (raw_lo_base > 8U) ? (raw_lo_base - 8U) : 0U;
        const uint32_t raw_hi = (raw_hi_base + 8U < raw_h) ? (raw_hi_base + 8U) : raw_h;

        out_bands[actual].wy_start    = cur;
        out_bands[actual].wy_end      = end;
        out_bands[actual].raw_y_start = raw_lo;
        out_bands[actual].raw_y_end   = raw_hi;
        actual++;
        cur = end;
    }
    return actual;
}

int qcom_cam_isp_job_prepare(QcomCamIspJob *job,
                             const uint8_t *raw, uint32_t raw_w, uint32_t raw_h, uint32_t raw_stride,
                             const QcomCamIspConfig *cfg,
                             QcomCamIspOutputFmt out_fmt,
                             uint8_t *plane0, uint32_t stride0,
                             uint8_t *plane1, uint32_t stride1,
                             uint32_t dst_w, uint32_t dst_h,
                             uint32_t requested_bands,
                             QcomCamIspInvalFn inval_fn, void *inval_ctx,
                             QcomCamCompactStats *opt_stats)
{
    if (!job || !raw || !cfg || !plane0) return -1;
    if (out_fmt == QCOM_CAM_ISP_FMT_NV12_STRIDED) {
        if (!plane1 || dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) return -1;
        if (stride0 < dst_w || stride1 < dst_w) return -3;
    } else if (out_fmt == QCOM_CAM_ISP_FMT_BGRA_STRIDED) {
        if (dst_w < 1U || dst_h < 1U || dst_w > (0xFFFFFFFFU / 4U)) return -1;
        if (stride0 < dst_w * 4U) return -3;
    } else {
        if (dst_w < 2U || dst_h < 1U || (dst_w & 1U)) return -1;
        if (stride0 < dst_w * 2U) return -3;
    }

    job->raw       = raw;
    job->out_fmt   = out_fmt;
    job->plane0    = plane0;
    job->stride0   = stride0;
    job->plane1    = plane1;
    job->stride1   = stride1;
    job->inval_fn  = inval_fn;
    job->inval_ctx = inval_ctx;

    const int rc = qcom_cam_isp_prepare_frame_ctx(raw, raw_w, raw_h, raw_stride, cfg,
                                                  dst_w, dst_h, opt_stats, &job->ctx);
    if (rc != 0) return rc;

    job->band_count = qcom_cam_isp_compute_bands(raw_h, job->ctx.work_h, requested_bands, job->bands);
    return (job->band_count > 0U) ? 0 : -4;
}

void qcom_cam_isp_job_run_band(const QcomCamIspJob *job, uint32_t band_idx)
{
    if (!job || band_idx >= job->band_count) return;
    const QcomCamIspBand *b = &job->bands[band_idx];

    /* Optional parallel per-band dcache invalidation on this worker's raw strip + halo */
    if (job->inval_fn && b->raw_y_end > b->raw_y_start) {
        const uint8_t *strip = job->raw + (size_t)b->raw_y_start * (size_t)job->ctx.raw_stride;
        const size_t bytes   = (size_t)(b->raw_y_end - b->raw_y_start) * (size_t)job->ctx.raw_stride;
        job->inval_fn(job->inval_ctx, strip, bytes);
    }

    qcom_cam_isp_process_band(&job->ctx, job->raw, job->out_fmt,
                              job->plane0, job->stride0,
                              job->plane1, job->stride1,
                              b->wy_start, b->wy_end);
}

void qcom_cam_isp_job_run_sync(const QcomCamIspJob *job)
{
    if (!job) return;
    for (uint32_t b = 0U; b < job->band_count; b++) {
        qcom_cam_isp_job_run_band(job, b);
    }
}

void qcom_cam_isp_job_execute(const QcomCamIspJob *job, QcomCamIspDispatchFn dispatch,
                              void *dispatch_ctx, QcomCamIspMetrics *out_metrics)
{
    if (!job) return;
    if (dispatch && job->band_count > 1U) {
        dispatch(dispatch_ctx, job->band_count);
    } else {
        qcom_cam_isp_job_run_sync(job);
    }
    if (out_metrics) {
        *out_metrics = job->ctx.metrics;
    }
}
