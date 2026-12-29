/*
 * QcomCamPipeline.c - 100% Pure-Hardware SM8550 Titan 780 4-Camera Zero-Copy Pipeline
 * for Xiaomi 13 (fuxi):
 *   - 4-CB Stage-1 4 KiB SMMU (CB_IFE, CB_ICP, CB_CDM, CB_JPEG)
 *   - 5x RT-CDM 2.1 engines + atomic CSID_RUP_AUP_CMD
 *   - 13-NIU CAMNOC + dynamic 4-NIU SmartQoS + Lucid Ole PLL scaling
 *   - Path A: CSID -> Full/Dual IFE 780 -> 4-slot UBWC 4.0 TP10 -> IPE 680 (ICA411 OIS+EIS,
 *             ANR14, TF22, LTM20, ASF35 0.45x) -> simultaneous Display+Video+App IOSurface IOVAs
 *   - Path B: CSID -> Full/Dual IFE 780 DISPLAY_FULL WM[4..5] -> direct Linear NV12 IOSurface
 *             (1080p@120/240 slow-mo OR direct-IFE mode when ICP PIL is unavailable)
 *   - Path C: BPS 680 offline Bayer -> IPE 680 STILL_OUT -> direct NC-OS still IOSurface
 *             (50MP/32MP/12MP ZSL stills & 4th concurrent camera)
 *   - Hardware 3A/AFD/CAF10/LTM/FD closed loop (AEC_BE, AWB_BG, CAF10, RS16 AFD, LTM_STATS, FD)
 *   - ZERO CPU pixel computation!
 */
#include "QcomCamPipeline.h"
#include "QcomCamGoldenReplay.h"
#include "QcomCamIpeIqTables.h"
#include <string.h>

static void pipe_zero(void *dst, size_t n)
{
    uint8_t *b = (uint8_t *)dst;
    for (size_t i = 0U; i < n; i++) b[i] = 0U;
}

static int pipeline_sensor_is_streaming(const QcomCamPipeline *p, QcomCamSensorId sid, uint32_t skip_idx)
{
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (i == skip_idx) continue;
        if (p->streams[i].sensor_id == sid &&
            __atomic_load_n(&p->streams[i].streaming, __ATOMIC_ACQUIRE) != 0) {
            return 1;
        }
    }
    return 0;
}

/* CAMNOC HF bandwidth of the BW_CONFIG_V3 blobs in the official captures (ab = ib), in kB/s. The first
 * request of a stream asks for more than the following ones. Modes without a capture keep the value of
 * the first request. */
typedef struct PipeHfBw {
    uint32_t first;
    uint32_t steady;
} PipeHfBw;

static PipeHfBw pipeline_hf_bw(uint32_t sensor_id, uint32_t mode_id)
{
    /* [sensor][photo and preview, 1080p, 4K] */
    static const PipeHfBw kBw[4][3] QCOM_CAM_RO_DATA = {
        [QCOM_CAM_REAR_MAIN]  = { { 41308800U, 10266200U }, { 40184700U, 8893000U }, { 44182900U, 12891300U } },
        [QCOM_CAM_FRONT]      = { { 10567500U, 3203300U },  { 7457300U, 1158400U },  { 0U, 0U } },
        [QCOM_CAM_REAR_ULTRA] = { { 7992900U, 1323200U },   { 7726800U, 955900U },   { 8900200U, 2129300U } },
        [QCOM_CAM_REAR_TELE]  = { { 14565800U, 2616600U },  { 11509900U, 1589500U }, { 0U, 0U } },
    };
    const PipeHfBw *row = kBw[sensor_id & 3U];
    PipeHfBw bw = row[0];
    if (mode_id == (uint32_t)QCOM_CAM_MODE_STILL_4_3_30) return bw;
    if (mode_id == (uint32_t)QCOM_CAM_MODE_VIDEO_16_9_30) return row[1];
    if (mode_id == (uint32_t)QCOM_CAM_MODE_VIDEO_4K_30 && row[2].first != 0U) return row[2];
    if (row[2].first > bw.first) bw = row[2];
    bw.steady = bw.first;
    return bw;
}

/* The IPE's share: the main context of ov32c_photo_3264x2448, the capture whose IPE reads a frame in full sensor size
 * as here, asks for 981 MB/s on its five paths and the small context for 51 MB/s, at 30 fps. Taken per input pixel. */
static uint64_t pipeline_sf_kbps(const QcomCamStreamState *s)
{
    if (s->hw.exec_path != QCOM_CAM_HW_PATH_A_IFE_IPE) return 0ULL;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m) return 0ULL;
    return ((uint64_t)m->raw_width * m->raw_height * m->max_fps * 1032000ULL) / (3264ULL * 2448ULL * 30ULL);
}

static void pipeline_vote_hf_bandwidth(QcomCamPipeline *p)
{
    uint64_t kbps = 0ULL, sf = 0ULL;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamStreamState *s = &p->streams[i];
        if (!__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) continue;
        const PipeHfBw bw = pipeline_hf_bw((uint32_t)s->sensor_id, (uint32_t)s->mode_id);
        kbps += (s->hw.hf_steady != 0U) ? bw.steady : bw.first;
        sf += pipeline_sf_kbps(s);
    }
    if (kbps > 0xFFFFFFFFULL) kbps = 0xFFFFFFFFULL;
    if (sf > 0xFFFFFFFFULL) sf = 0xFFFFFFFFULL;
    (void)qcom_cam_hw_vote_sf_bandwidth((uint32_t)sf);
    (void)qcom_cam_hw_vote_hf_bandwidth(&p->ops, &p->power, (uint32_t)kbps);
}

FuxiH16AfWindows g_fuxi_h16_af_windows[QCOM_CAM_ACTIVE_STREAMS];

const QcomCamPdafCal *qcom_cam_pipeline_pdaf_cal(const QcomCamPipeline *p, QcomCamSensorId id)
{
    if (!p) return NULL;
    if (id == QCOM_CAM_REAR_MAIN) return &p->pdaf_cal[0];
    if (id == QCOM_CAM_REAR_TELE) return &p->pdaf_cal[1];
    return NULL;
}

/* Distance at the lens position of the other running camera, 0 without one. The official AF core receives the same value
 * from its peer (af_haf_set_peer_focus_info, com.qti.stats.af.so 0x34ef0). */
static uint32_t pipeline_peer_distance(const QcomCamPipeline *p, uint32_t idx)
{
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamStreamState *o = &p->streams[i];
        if (i == idx || !o->af.has_vcm || o->sensor_id == p->streams[idx].sensor_id ||
            !__atomic_load_n(&o->streaming, __ATOMIC_ACQUIRE)) {
            continue;
        }
        return qcom_cam_af_distance_cm_q8(&o->af, o->af.cur_dac);
    }
    return 0U;
}

static int pdaf_cal_usable(const QcomCamPdafCal *cal, const QcomCamPdModeInfo *pm)
{
    if (!cal || !pm || !pm->pd_enabled) return 0;
    if (pm->pd_use_otp_ext && cal->ext.valid) return 1;
    return cal->primary.valid ? 1 : 0;
}

/* Wait-free multi-producer single-consumer push into done_ring (100% ISR-safe!) */
static int pipeline_done_push(QcomCamPipeline *p, uint32_t stream_idx,
                              const QcomCamZeroCopyTarget *target, int32_t status)
{
    if (!p || !target) return 0;
    if (target->pair != 0U && stream_idx < QCOM_CAM_ACTIVE_STREAMS) {
        /* The frame is returned once, by the request that ends last */
        QcomCamStreamHwState *hw = &p->streams[stream_idx].hw;
        const uint32_t n = ((uint32_t)target->pair - 1U) / 2U, part = ((uint32_t)target->pair - 1U) & 1U;
        if (status != 0) __atomic_store_n(&hw->ipe_pair[n].status, status, __ATOMIC_RELAXED);
        if (part == 0U) hw->ipe_pair[n].first = *target;
        if (__atomic_sub_fetch(&hw->ipe_pair[n].left, 1U, __ATOMIC_ACQ_REL) != 0U) return 1;
        target = &hw->ipe_pair[n].first;
        status = __atomic_load_n(&hw->ipe_pair[n].status, __ATOMIC_RELAXED);
    }
    uint32_t tail = __atomic_load_n(&p->done_tail, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t head = __atomic_load_n(&p->done_head, __ATOMIC_ACQUIRE);
        if ((tail - head) >= QCOM_CAM_HW_DONE_RING_CAP) {
            return 0;
        }
        const uint32_t next = tail + 1U;
        if (__atomic_compare_exchange_n(&p->done_tail, &tail, next, 0,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            const uint32_t slot = tail & (QCOM_CAM_HW_DONE_RING_CAP - 1U);
            p->done_ring[slot].stream_idx = stream_idx;
            p->done_ring[slot].status     = status;
            p->done_ring[slot].target     = *target;
            __atomic_store_n(&p->done_ring[slot].ready, 1U, __ATOMIC_RELEASE);
            return 1;
        }
    }
}

/* Cookie encoding for ICP frame callbacks: [56]=is_bps, [55:48]=stream_idx, [47:40]=slot_idx, [39:0]=req_id */
static uint64_t pipeline_make_icp_cookie(uint32_t is_bps, uint32_t stream_idx,
                                         uint32_t slot_idx, uint32_t req_id)
{
    return (((uint64_t)(is_bps & 1U)) << 56) |
           (((uint64_t)(stream_idx & 0xFFU)) << 48) |
           (((uint64_t)(slot_idx & 0xFFU)) << 40) |
           ((uint64_t)req_id);
}

static void pipeline_icp_on_config_io_done(void *ctx, uint32_t session_idx,
                                           uint32_t scratch_bytes, uint32_t cdm_bytes, uint32_t err)
{
    QcomCamPipeline *p = (QcomCamPipeline *)ctx;
    if (!p) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        QcomCamStreamHwState *hw = &p->streams[i].hw;
        if (hw->icp_ipe_sess == session_idx) {
            hw->ipe_fw_scratch_req = scratch_bytes;
            hw->ipe_fw_cdm_req     = cdm_bytes;
            __atomic_store_n(&p->dbg_ipe_cfg_err, err, __ATOMIC_RELAXED);
            __atomic_store_n(&p->dbg_ipe_scratch_req, scratch_bytes, __ATOMIC_RELAXED);
            __atomic_store_n(&p->dbg_ipe_cdm_req, cdm_bytes, __ATOMIC_RELAXED);
            const uint8_t ok = (err == QCOM_CAM_HFI_ERR_NONE &&
                                scratch_bytes <= QCOM_CAM_ICPW_CAP_IPE_SCRATCH) ? 1U : 0U;
            __atomic_store_n(&hw->ipe_io_configured, ok, __ATOMIC_RELEASE);
        }
        if (hw->icp_ipe_still_sess == session_idx) {
            hw->still_ipe_err = err;
            const uint8_t ok = (err == QCOM_CAM_HFI_ERR_NONE && scratch_bytes <= hw->bufs.tnr_slot_bytes) ? 1U : 0U;
            __atomic_store_n(&hw->ipe_still_io_configured, ok, __ATOMIC_RELEASE);
        }
        if (hw->icp_bps_sess == session_idx) {
            hw->bps_fw_scratch_req = scratch_bytes;
            hw->bps_fw_cdm_req     = cdm_bytes;
            __atomic_store_n(&p->dbg_bps_cfg_err, err, __ATOMIC_RELAXED);
            __atomic_store_n(&p->dbg_bps_scratch_req, scratch_bytes, __ATOMIC_RELAXED);
            __atomic_store_n(&p->dbg_bps_cdm_req, cdm_bytes, __ATOMIC_RELAXED);
            const uint8_t ok = (err == QCOM_CAM_HFI_ERR_NONE &&
                                scratch_bytes <= QCOM_CAM_ICPW_CAP_BPS_SCRATCH &&
                                cdm_bytes <= QCOM_CAM_ICPW_CAP_BPS_FW_CDM) ? 1U : 0U;
            __atomic_store_n(&hw->bps_io_configured, ok, __ATOMIC_RELEASE);
        }
    }
}

static void pipeline_icp_on_frame_done(void *ctx, uint32_t session_idx, uint64_t frame_cookie,
                                       uint32_t err, uint32_t hang_addr, uint32_t hang_size)
{
    (void)session_idx;
    (void)hang_addr;
    (void)hang_size;
    QcomCamPipeline *p = (QcomCamPipeline *)ctx;
    if (!p) return;

    const uint32_t is_bps     = (uint32_t)((frame_cookie >> 56) & 1ULL);
    const uint32_t stream_idx = (uint32_t)((frame_cookie >> 48) & 0xFFULL);
    const uint32_t slot_idx   = (uint32_t)((frame_cookie >> 40) & 0x3ULL);
    if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) return;

    QcomCamStreamState   *s  = &p->streams[stream_idx];
    QcomCamStreamHwState *hw = &s->hw;

    if (is_bps) {
        __atomic_add_fetch(&hw->bps_frames, 1U, __ATOMIC_RELAXED);
        __atomic_add_fetch(&p->dbg_bps_done_cnt, 1U, __ATOMIC_RELAXED);
        __atomic_store_n(&p->dbg_bps_done_err, err, __ATOMIC_RELAXED);
        __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_BPS_DONE, __ATOMIC_RELEASE);
        return;
    }

    if (hw->inflight_ipe[slot_idx].pair == 0U || (hw->inflight_ipe[slot_idx].pair & 1U) != 0U) {
        __atomic_add_fetch(&hw->ipe_frames, 1U, __ATOMIC_RELAXED);
    }
    __atomic_add_fetch(&p->dbg_ipe_done_cnt, 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_done_err, err, __ATOMIC_RELAXED);
    /* Claim slot exclusively (1 -> 2), copy payload BEFORE releasing slot (2 -> 0) so worker cannot stomp it! */
    uint8_t expected = 1U;
    if (__atomic_compare_exchange_n(&hw->inflight_ipe_valid[slot_idx], &expected, 2U,
                                    0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        const uint8_t is_scratch = hw->inflight_ipe_scratch[slot_idx];
        const QcomCamZeroCopyTarget tgt = hw->inflight_ipe[slot_idx];
        if (p->ops.qtimer_ticks && err == QCOM_CAM_HFI_ERR_NONE && hw->inflight_ipe_ticks[slot_idx] != 0ULL) {
            const uint32_t dt = (uint32_t)(p->ops.qtimer_ticks(p->ops.ctx) - hw->inflight_ipe_ticks[slot_idx]);
            __atomic_add_fetch(&p->dbg_ipe_time_cnt, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&p->dbg_ipe_time_sum, dt, __ATOMIC_RELAXED);
            if (dt > __atomic_load_n(&p->dbg_ipe_time_max, __ATOMIC_RELAXED)) {
                __atomic_store_n(&p->dbg_ipe_time_max, dt, __ATOMIC_RELAXED);
            }
        }
        if (tgt.is_still != 0U) {
            if (err == QCOM_CAM_HFI_ERR_NONE) hw->still_ipe_ok++;
            else hw->still_ipe_bad++;
            hw->still_ipe_err = err;
            if (p->ops.qtimer_ticks) {
                hw->still_ipe_us = (uint32_t)((p->ops.qtimer_ticks(p->ops.ctx) - hw->inflight_ipe_ticks[slot_idx]) * 10ULL / 192ULL);
            }
        }
        /* An IPE error ends one frame; the firmware resets the IPE and goes on. The frame and the ones behind it are
         * taken again, in order, by pipeline_still_retry(). */
        if (tgt.still_idx != 0U && !is_scratch && tgt.still_gen == hw->still_gen) {
            if (tgt.still_try == hw->still_try && err != QCOM_CAM_HFI_ERR_NONE && hw->still_try < QCOM_CAM_STILL_TRIES) {
                hw->still_try++;
                hw->still_retries++;
            }
            if (tgt.still_try != hw->still_try) {
                __atomic_store_n(&hw->inflight_ipe_valid[slot_idx], QCOM_CAM_IPE_SLOT_RETRY, __ATOMIC_RELEASE);
                __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_ICP_DONE, __ATOMIC_RELEASE);
                return;
            }
        }
        hw->inflight_ipe_scratch[slot_idx]      = 0U;
        hw->inflight_ipe_is_bps_still[slot_idx] = 0U;
        __atomic_store_n(&hw->inflight_ipe_valid[slot_idx], 0U, __ATOMIC_RELEASE);
        if (!is_scratch) {
            if (err == QCOM_CAM_HFI_ERR_NONE) {
                __atomic_add_fetch(&hw->zero_copy_done, 1U, __ATOMIC_RELAXED);
            }
            (void)pipeline_done_push(p, stream_idx, &tgt,
                                     (err == QCOM_CAM_HFI_ERR_NONE) ? 0 : -5);
        }
    }
    __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_ICP_DONE, __ATOMIC_RELEASE);
}

static void pipeline_icp_on_destroy_done(void *ctx, uint32_t session_idx, uint32_t err)
{
    (void)err;
    QcomCamPipeline *p = (QcomCamPipeline *)ctx;
    if (!p) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        QcomCamStreamHwState *hw = &p->streams[i].hw;
        if (hw->icp_ipe_sess == session_idx) {
            hw->icp_ipe_sess = 0xFFFFFFFFU;
            __atomic_store_n(&hw->ipe_io_configured, 0U, __ATOMIC_RELEASE);
        }
        if (hw->icp_ipe_still_sess == session_idx) {
            hw->icp_ipe_still_sess = 0xFFFFFFFFU;
            __atomic_store_n(&hw->ipe_still_io_configured, 0U, __ATOMIC_RELEASE);
        }
        if (hw->icp_bps_sess == session_idx) {
            hw->icp_bps_sess = 0xFFFFFFFFU;
            __atomic_store_n(&hw->bps_io_configured, 0U, __ATOMIC_RELEASE);
        }
    }
}

/* Realistic ICP firmware HFI response polling with polite progressive backoff.
 * Exits on the first poll when an IRQ/response is already queued (e.g. host mock or fast FW). */
static void pipeline_icp_poll_us(QcomCamPipeline *p, uint32_t timeout_us)
{
    if (!p || !__atomic_load_n(&p->icp.booted, __ATOMIC_ACQUIRE)) return;
    uint32_t elapsed = 0U;
    uint32_t iter    = 0U;
    while (elapsed <= timeout_us) {
        QcomCamIcpIrqEvent iev;
        if (qcom_cam_icp_handle_irq(&p->icp, &iev) != 0) {
            break;
        }
        const uint32_t step = (iter < 16U) ? 10U : ((iter < 36U) ? 50U : 200U);
        if (p->ops.udelay) p->ops.udelay(p->ops.ctx, step);
        elapsed += step;
        iter++;
    }
}

static void pipeline_icp_poll_brief(QcomCamPipeline *p, uint32_t timeout_us)
{
    pipeline_icp_poll_us(p, timeout_us);
}

static void pipeline_icp_poll_until_sys_init(QcomCamPipeline *p, uint32_t timeout_us)
{
    if (!p || !__atomic_load_n(&p->icp.booted, __ATOMIC_ACQUIRE)) return;
    uint32_t elapsed = 0U;
    uint32_t iter    = 0U;
    while (elapsed <= timeout_us) {
        if (__atomic_load_n(&p->icp.sys_init_done, __ATOMIC_ACQUIRE) != 0U) {
            return;
        }
        QcomCamIcpIrqEvent iev;
        (void)qcom_cam_icp_handle_irq(&p->icp, &iev);
        if (__atomic_load_n(&p->icp.sys_init_done, __ATOMIC_ACQUIRE) != 0U) {
            return;
        }
        const uint32_t step = (iter < 16U) ? 10U : ((iter < 36U) ? 50U : 200U);
        if (p->ops.udelay) p->ops.udelay(p->ops.ctx, step);
        elapsed += step;
        iter++;
    }
}

static void pipeline_icp_poll_until_sess_ready(QcomCamPipeline *p, uint32_t sess_idx,
                                               QcomCamIcpSessionState target_state,
                                               uint32_t timeout_us)
{
    if (!p || !__atomic_load_n(&p->icp.booted, __ATOMIC_ACQUIRE) ||
        sess_idx >= QCOM_CAM_ICP_MAX_SESSIONS) {
        return;
    }
    uint32_t elapsed = 0U;
    uint32_t iter    = 0U;
    while (elapsed <= timeout_us) {
        const QcomCamIcpSessionState st = __atomic_load_n(&p->icp.sessions[sess_idx].state, __ATOMIC_ACQUIRE);
        if (st == target_state || st == QCOM_CAM_ICP_SESS_FREE) {
            return;
        }
        QcomCamIcpIrqEvent iev;
        (void)qcom_cam_icp_handle_irq(&p->icp, &iev);
        const QcomCamIcpSessionState st2 = __atomic_load_n(&p->icp.sessions[sess_idx].state, __ATOMIC_ACQUIRE);
        if (st2 == target_state || st2 == QCOM_CAM_ICP_SESS_FREE) {
            return;
        }
        const uint32_t step = (iter < 16U) ? 10U : ((iter < 36U) ? 50U : 200U);
        if (p->ops.udelay) p->ops.udelay(p->ops.ctx, step);
        elapsed += step;
        iter++;
    }
}

/* Coordinate shared-gyro OIS master/slave role between Wide (IMX800) and Tele (S5K3K1):
 *   - Wide + Tele both active -> Wide = Master (1), Tele = Slave (0)
 *   - Only Wide active        -> Wide = Master (1)
 *   - Only Tele active        -> Tele = Master (1) (auto-promotes Tele if Wide stops!) */
static void pipeline_sync_ois_gyro_roles(QcomCamPipeline *p)
{
    const int wide_on = pipeline_sensor_is_streaming(p, QCOM_CAM_REAR_MAIN, QCOM_CAM_ACTIVE_STREAMS) &&
                        (p->ois[QCOM_CAM_REAR_MAIN].chip != QCOM_CAM_OIS_NONE);
    const int tele_on = pipeline_sensor_is_streaming(p, QCOM_CAM_REAR_TELE, QCOM_CAM_ACTIVE_STREAMS) &&
                        (p->ois[QCOM_CAM_REAR_TELE].chip != QCOM_CAM_OIS_NONE);

    if (wide_on && tele_on) {
        if (!p->ois[QCOM_CAM_REAR_MAIN].gyro_is_master) {
            (void)qcom_cam_ois_set_gyro_role(&p->ops, QCOM_CAM_REAR_MAIN,
                                             &p->ois[QCOM_CAM_REAR_MAIN], 1);
        }
        (void)qcom_cam_ois_set_gyro_role(&p->ops, QCOM_CAM_REAR_TELE,
                                         &p->ois[QCOM_CAM_REAR_TELE], 0);
    } else if (wide_on) {
        if (!p->ois[QCOM_CAM_REAR_MAIN].gyro_is_master) {
            (void)qcom_cam_ois_set_gyro_role(&p->ops, QCOM_CAM_REAR_MAIN,
                                             &p->ois[QCOM_CAM_REAR_MAIN], 1);
        }
    } else if (tele_on) {
        if (!p->ois[QCOM_CAM_REAR_TELE].gyro_is_master) {
            (void)qcom_cam_ois_set_gyro_role(&p->ops, QCOM_CAM_REAR_TELE,
                                             &p->ois[QCOM_CAM_REAR_TELE], 1);
        }
    }
}

static void sync_stream_isp_calibration(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorId sid = s->sensor_id;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(sid);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(sid, s->mode_id);
    if (!d) return;

    s->isp_cfg.sensor_id      = sid;
    s->isp_cfg.bayer_fmt      = d->bayer_fmt;
    s->isp_cfg.ae_auto        = 0U; /* Single-master AE strictly owns exposure & residual dgain */
    s->isp_cfg.awb_state      = &s->awb;
    if (m) {
        s->isp_cfg.remosaic_type  = m->remosaic_type;
        s->isp_cfg.mount_roll_deg = m->mount_roll_deg;
        s->isp_cfg.front_mirror   = m->front_mirror;
        s->isp_cfg.target_fps     = (uint16_t)m->max_fps;
    }
    const QcomCamEepromCal *cal = &p->eeprom[sid];
    if (cal->awb_valid) {
        s->isp_cfg.eeprom_rg_q10 = cal->awb_rg_q10;
        s->isp_cfg.eeprom_bg_q10 = cal->awb_bg_q10;
        qcom_cam_isp_golden_d50(sid, &s->isp_cfg.golden_rg_q10, &s->isp_cfg.golden_bg_q10);
    } else {
        s->isp_cfg.eeprom_rg_q10 = 0U;
        s->isp_cfg.eeprom_bg_q10 = 0U;
        s->isp_cfg.golden_rg_q10 = 0U;
        s->isp_cfg.golden_bg_q10 = 0U;
    }
    s->isp_cfg.lsc = p->lsc[sid].valid ? &p->lsc[sid] : NULL;
}

void qcom_cam_pipeline_sync_frame_isp_cfg(QcomCamPipeline *p, uint32_t idx, uint32_t frame_seq)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamAePending *app = &s->ae.pending[frame_seq & 3U];
    s->isp_cfg.ae_auto         = 0U;
    s->isp_cfg.digital_gain_q8 = app->isp_dgain_q8 ? app->isp_dgain_q8 : 256U;
    s->isp_cfg.analog_gain_q8  = app->analog_gain_q8 ? app->analog_gain_q8 : s->ae.cur_gain_q8;
    s->isp_cfg.lux_idx         = s->ae.lux_idx;
    s->isp_cfg.awb_state       = &s->awb;
}

static const uint8_t *stream_peek_raw_va(const QcomCamStreamState *s)
{
    if (!s || s->raw_ring_count < 2U) return NULL;
    if (s->raw_ring_count >= 3U) {
        const uint32_t lat = __atomic_load_n(&s->raw_latest_slot, __ATOMIC_ACQUIRE);
        const uint32_t slot = ((lat & QCOM_CAM_SLOT_FRESH_BIT) != 0U)
                                  ? (lat & QCOM_CAM_SLOT_IDX_MASK)
                                  : s->raw_cpu_slot;
        return (slot < QCOM_CAM_RAW_RING_SLOTS) ? s->dma_va[slot] : NULL;
    }
    return s->dma_va[s->ready_buf & 1U];
}

static QcomCamIfe780ColorSpace pipeline_ife_color_space(const QcomCamIspConfig *cfg, uint32_t pixel_fmt)
{
    const int full = qcom_cam_px_full_range(pixel_fmt, (int)cfg->full_range);
    if (cfg->use_bt709) {
        return full ? IFE780_CS_BT709_FULL : IFE780_CS_BT709_VIDEO;
    }
    return full ? IFE780_CS_BT601_FULL : IFE780_CS_BT601_VIDEO;
}

static QcomCamColorStd pipeline_ipe_color_std(const QcomCamIspConfig *cfg, uint32_t pixel_fmt)
{
    const int full = qcom_cam_px_full_range(pixel_fmt, (int)cfg->full_range);
    if (cfg->use_bt709) {
        return full ? QCOM_CAM_CST_BT709_FULL : QCOM_CAM_CST_BT709_VIDEO;
    }
    return full ? QCOM_CAM_CST_BT601_FULL : QCOM_CAM_CST_BT601_VIDEO;
}

static uint32_t pipeline_cdm_idx_for_region(uint32_t region)
{
    if (region >= QCOM_CAM_REG_RT_CDM0 && region <= QCOM_CAM_REG_RT_CDM4) {
        return region - QCOM_CAM_REG_RT_CDM0;
    }
    return 0U;
}

/* Recompute the stream's LSC mesh when the lux index or the CCT moved. Full sensor field per mode group:
 * sensormodule .bin resolutionData (IMX800 4:3 field 8192x6144, 16:9 field 8768x4928). */
static void pipeline_update_lsc(QcomCamPipeline *p, uint32_t idx, int force)
{
    QcomCamStreamState *s = &p->streams[idx];
    QcomCamLscState    *l = &s->lsc;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m) return;
    const uint32_t lux = s->ae.lux_idx;
    const uint32_t cct = s->awb.cct_k ? s->awb.cct_k : 5000U;
    if (!force && l->table.valid && lux == l->lux_idx && cct == l->cct_k) return;

    QcomCamLscWindow w;
    w.stream_w = m->raw_width;
    w.stream_h = m->raw_height;
    w.scale    = m->binning_h ? m->binning_h : 1U;
    switch (s->sensor_id) {
    case QCOM_CAM_REAR_MAIN:
        if (w.stream_w * w.scale > 8192U || m->official_mode_idx == 5U) { w.full_w = 8768U; w.full_h = 4928U; }
        else { w.full_w = 8192U; w.full_h = 6144U; }
        break;
    case QCOM_CAM_FRONT:      w.full_w = 6528U; w.full_h = 4896U; break;
    case QCOM_CAM_REAR_ULTRA: w.full_w = 4000U; w.full_h = 3000U; break;
    case QCOM_CAM_REAR_TELE:  w.full_w = 3648U; w.full_h = 2736U; break;
    default: return;
    }
    l->lux_idx = lux;
    l->cct_k   = cct;
    if (qcom_cam_isp_lsc42_mesh(s->sensor_id, m->official_mode_idx, &p->lsc_cal[s->sensor_id], lux, cct,
                                l->mesh_q16) != 0 ||
        qcom_cam_ife780_lsc421_scale((const uint32_t (*)[FUXI_EEPROM_LSC_NODES])l->mesh_q16, &w, l->ext,
                                     &l->next) != 0) {
        l->table.valid = 0U;
        return;
    }
    if (!l->table.valid || memcmp(l->table.gain_q10, l->next.gain_q10, sizeof(l->next.gain_q10)) != 0) {
        memcpy(&l->table, &l->next, sizeof(l->table));
        l->dirty = 1U;
    }
}

static void pipeline_pack_stream_luts(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (!hw->bufs.lut_va || hw->bufs.lut_bytes < QCOM_CAM_LUT_SLAB_BYTES) return;

    uint32_t *grr  = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_LSC_GRR / 4U);
    uint32_t *gbb  = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_LSC_GBB / 4U);
    uint32_t *grid = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_LSC_GRID / 4U);
    pipeline_update_lsc(p, idx, 1);
    qcom_cam_ife780_pack_lsc421_luts(&s->lsc.table, grr, gbb, grid);
    s->lsc.bank     = 0U;
    s->lsc.dirty    = 0U;
    s->lsc.last_seq = 0U;

    uint32_t *gam_r = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_GAMMA_R / 4U);
    uint32_t *gam_g = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_GAMMA_G / 4U);
    uint32_t *gam_b = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_GAMMA_B / 4U);
    const int level16 = ((__atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE) & QCOM_CAM_IQ_LEVEL_16BIT) != 0U) ? 1 : 0;
    hw->ife_gamma = level16 ? QCOM_CAM_IFE_GAMMA_DISPLAY : QCOM_CAM_IFE_GAMMA_OFFICIAL;
    hw->bg_shift  = level16 ? 6U : IFE780_BG_SHIFT_10BIT;
    qcom_cam_ife780_pack_gamma151_lut(s->sensor_id, hw->ife_gamma, gam_r);
    memcpy(gam_g, gam_r, IFE780_GAMMA151_DMI_BYTES);
    memcpy(gam_b, gam_r, IFE780_GAMMA151_DMI_BYTES);
    pipe_zero(hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_IHIST_ZERO / 4U), 1024U);
    pipe_zero(hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_ZERO_4K / 4U), 4096U);
    uint32_t *dsx_y = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_DSX_Y / 4U);
    uint32_t *dsx_c = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_DSX_C / 4U);
    qcom_cam_ife780_pack_dsx_luts(dsx_y, dsx_c);
    uint32_t *uvg = hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_UVGAMMA / 4U);
    qcom_cam_ife780_pack_uvgamma101_lut(uvg);
    qcom_cam_ife780_pack_gtm131(s->sensor_id, 0U, 256U, 1, hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_GTM131 / 4U));
    qcom_cam_ife780_pack_iq_luts(s->sensor_id, (uint8_t *)(void *)(hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_IFE_IQ / 4U)));
}

static int pipeline_peek_zc_target(const QcomCamStreamHwState *hw, QcomCamZeroCopyTarget *out)
{
    if (!hw || !out || hw->zc_count == 0U) return 0;
    *out = hw->zc_queue[hw->zc_head];
    return 1;
}

static int pipeline_pop_zc_target(QcomCamStreamHwState *hw, QcomCamZeroCopyTarget *out)
{
    if (!hw || !out || hw->zc_count == 0U) return 0;
    *out = hw->zc_queue[hw->zc_head];
    hw->zc_head = (hw->zc_head + 1U) % QCOM_CAM_ZC_QUEUE_CAP;
    hw->zc_count--;
    return 1;
}

static int pipeline_pop_still_target(QcomCamStreamHwState *hw, QcomCamZeroCopyTarget *out)
{
    if (hw->still_count == 0U) return 0;
    *out = hw->still_queue[hw->still_head];
    hw->still_head = (hw->still_head + 1U) % QCOM_CAM_STILL_QUEUE;
    hw->still_count--;
    return 1;
}

/* Frames of an attempt that ended in an IPE error: when none of them is at the IPE any more, the surfaces go back to the
 * head of the queue and the exposures start again at the first of them. Returns 1 while frames wait for that. */
static int pipeline_still_retry(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    uint32_t held = 0U;
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        if (__atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE) == QCOM_CAM_IPE_SLOT_RETRY) held |= 1U << k;
    }
    if (held == 0U) return 0;
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        const uint8_t v = __atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE);
        if ((v == QCOM_CAM_IPE_SLOT_BUSY || v == QCOM_CAM_IPE_SLOT_DONE) && hw->inflight_ipe[k].still_idx != 0U) return 1;
    }
    uint32_t first = 0U;
    while (held != 0U) {
        uint32_t last = 0U;
        for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
            if ((held & (1U << k)) != 0U &&
                ((held & (1U << last)) == 0U || hw->inflight_ipe[k].still_idx > hw->inflight_ipe[last].still_idx)) last = k;
        }
        const QcomCamZeroCopyTarget tgt = hw->inflight_ipe[last];
        held &= ~(1U << last);
        hw->inflight_ipe_scratch[last]      = 0U;
        hw->inflight_ipe_is_bps_still[last] = 0U;
        __atomic_store_n(&hw->inflight_ipe_valid[last], QCOM_CAM_IPE_SLOT_FREE, __ATOMIC_RELEASE);
        if (tgt.still_gen != hw->still_gen || hw->still_count >= QCOM_CAM_STILL_QUEUE) {
            (void)pipeline_done_push(p, idx, &tgt, -5);
            continue;
        }
        hw->still_head = (hw->still_head + QCOM_CAM_STILL_QUEUE - 1U) % QCOM_CAM_STILL_QUEUE;
        hw->still_queue[hw->still_head] = tgt;
        hw->still_count++;
        hw->still_done -= tgt.on_capture;
        hw->still_redo++;
        first = tgt.still_idx;
    }
    if (first != 0U) {
        pipe_zero(hw->exp_still, sizeof(hw->exp_still));
        hw->still_plan_next = first - 1U;
        hw->still_expect    = first;
    }
    return 0;
}

/* Still index of a finished frame, 0 for a streaming frame. Surfaces are matched to still frames by order, so
 * when one was skipped it and the later ones are taken again. */
static uint32_t pipeline_still_index(QcomCamStreamHwState *hw, uint32_t frame, int busy)
{
    if (hw->still_expect == 0U || hw->still_expect > hw->still_plan_cnt) return 0U;
    const uint32_t still = hw->exp_still[frame % QCOM_CAM_EXP_HIST];
    if (still == hw->still_expect && !busy) {
        hw->still_expect++;
        return still;
    }
    int coming = 0;
    for (uint32_t k = 0U; k < QCOM_CAM_EXP_HIST; k++) {
        if (hw->exp_still[k] == hw->still_expect && (int32_t)(hw->exp_hist[k].frame_seq - frame) > 0) coming = 1;
    }
    if (!coming && hw->still_plan_next >= hw->still_expect) {
        pipe_zero(hw->exp_still, sizeof(hw->exp_still));
        hw->still_plan_next = hw->still_expect - 1U;
        hw->still_redo++;
    }
    return 0U;
}

static void pipeline_make_scratch_target(const QcomCamStreamHwState *hw,
                                         const QcomCamSensorModeDesc *m,
                                         QcomCamZeroCopyTarget *out)
{
    pipe_zero(out, sizeof(*out));
    out->y_iova       = hw->bufs.scratch_y_iova;
    out->uv_iova      = hw->bufs.scratch_uv_iova;
    out->y_stride     = hw->bufs.scratch_stride;
    out->uv_stride    = hw->bufs.scratch_stride;
    out->width        = hw->bufs.scratch_w ? hw->bufs.scratch_w : (m ? m->raw_width : 640U);
    out->height       = hw->bufs.scratch_h ? hw->bufs.scratch_h : (m ? m->raw_height : 480U);
    out->pixel_format = 0x34323066U; /* '420f' */
}

static inline void pipe_trace(const QcomCamPipeline *p, uint32_t step, uint32_t a, uint32_t b)
{
    if (p && p->trace_step) {
        p->trace_step(p->trace_ctx, step, a, b);
    }
}

static int pipeline_emit_reg_pairs_cont(QcomCamCdmBuf *cbuf, const QcomCamCdmRegPair *pairs, uint32_t count)
{
    uint32_t i = 0U;
    while (i < count) {
        uint32_t vals[64];
        const uint32_t start = pairs[i].offset;
        uint32_t run = 0U;
        while (i + run < count && run < 64U && pairs[i + run].offset == start + 4U * run) {
            vals[run] = pairs[i + run].value;
            run++;
        }
        int rc = qcom_cam_cdm_emit_reg_cont(cbuf, start, vals, run);
        if (rc != 0) return rc;
        i += run;
    }
    return 0;
}

static int pipeline_emit_golden_replay_cdm(QcomCamPipeline *p, uint32_t idx,
                                           int is_initial,
                                           const QcomCamZeroCopyTarget *disp_target,
                                           uint32_t tp10_slot)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const uint32_t dbgf = __atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE);
    const uint32_t bank = (uint32_t)(hw->cdm_bank & 1U);
    hw->cdm_bank ^= 1U;
    if (!hw->bufs.cdm_va[bank] || hw->bufs.cdm_iova[bank] == 0U ||
        !hw->bufs.cdm_sec_va[bank] || hw->bufs.cdm_sec_iova[bank] == 0U ||
        hw->bufs.cdm_cap_words < 1024U) {
        return -2;
    }

    /* Exact golden Xiaomi 13 imx800_photo_4096x3072 Dual-IFE CSID windows:
     *   CSID0 = 0x0A5F0000 (0..2655 = 2656 px), CSID1 = 0x0FFF0620 (1568..4095 = 2528 px) */
    hw->stripe_plan.is_dual             = 1U;
    hw->stripe_plan.in_w                = 4096U;
    hw->stripe_plan.in_h                = 3072U;
    hw->stripe_plan.out_w               = 1920U;
    hw->stripe_plan.out_h               = 1440U;
    hw->stripe_plan.left.csid_first_px  = 0U;
    hw->stripe_plan.left.csid_last_px   = 2655U;
    hw->stripe_plan.left.stripe_in_w    = 2656U;
    hw->stripe_plan.left.out_w          = 960U;
    hw->stripe_plan.left.wm_h_init_y    = 0U;
    hw->stripe_plan.left.wm_h_init_uv   = 0U;
    hw->stripe_plan.right.csid_first_px = 1568U;
    hw->stripe_plan.right.csid_last_px  = 4095U;
    hw->stripe_plan.right.stripe_in_w   = 2528U;
    hw->stripe_plan.right.out_w         = 960U;
    hw->stripe_plan.right.wm_h_init_y   = 960U;
    hw->stripe_plan.right.wm_h_init_uv  = 960U;

    const uint32_t slot = (hw->bufs.tp10_slots > 0U) ? (tp10_slot % hw->bufs.tp10_slots) : 0U;
    const uint64_t tp10_base = hw->bufs.tp10_iova[slot];
    if (tp10_base == 0ULL) return -3;

    const uint64_t disp_y  = (disp_target && disp_target->y_iova != 0ULL) ? disp_target->y_iova : hw->bufs.scratch_y_iova;
    const uint64_t disp_uv = (disp_target && disp_target->uv_iova != 0ULL) ? disp_target->uv_iova : hw->bufs.scratch_uv_iova;
    const uint32_t disp_st = (disp_target && disp_target->y_stride >= 1920U) ? disp_target->y_stride : hw->bufs.scratch_stride;
    const uint32_t z_iova  = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_ZERO_4K;

    for (uint32_t step = 0U; step < 2U; step++) {
        const uint32_t st = 1U - step; /* Secondary (VFE1) first, then Primary (VFE0) */
        const int is_sec = (st == 1U) ? 1 : 0;
        const QcomCamIfe780CoreDesc *core = is_sec ? &hw->route.secondary : &hw->route.primary;
        const QcomCamIfe780StripeGeom *sg = is_sec ? &hw->stripe_plan.right : &hw->stripe_plan.left;
        uint32_t *words = is_sec ? hw->bufs.cdm_sec_va[bank] : hw->bufs.cdm_va[bank];
        uint32_t  iova  = is_sec ? hw->bufs.cdm_sec_iova[bank] : hw->bufs.cdm_iova[bank];
        const uint32_t cdm_idx = pipeline_cdm_idx_for_region(core->cdm_region);

        QcomCamCdmBuf cbuf;
        qcom_cam_cdm_buf_init(&cbuf, words, hw->bufs.cdm_cap_words);
        int rc = qcom_cam_cdm_emit_change_base(&cbuf, core->ife_cam_base);
        if (rc != 0) return rc;

        if (is_initial) {
            rc = qcom_cam_ife780_emit_safe_bypass(&cbuf);
            if (rc != 0) return rc;
            uint32_t dbg_en = 3U, epoch_h = 0x05FFU, ubwc_st = IFE780_UBWC_STATIC_CFG_HBB16;
            (void)qcom_cam_cdm_emit_reg_cont(&cbuf, IFE780_TOP_DEBUG_CFG, &dbg_en, 1U);
            (void)qcom_cam_cdm_emit_reg_cont(&cbuf, IFE780_EPOCH_HEIGHT_CFG, &epoch_h, 1U);
            (void)qcom_cam_cdm_emit_reg_cont(&cbuf, IFE780_BUS_UBWC_STATIC_CFG, &ubwc_st, 1U);

            rc = pipeline_emit_reg_pairs_cont(&cbuf, kGoldenImx800Common,
                                              (uint32_t)(sizeof(kGoldenImx800Common) / sizeof(kGoldenImx800Common[0])));
            if (rc != 0) return rc;
            const QcomCamCdmRegPair *diff = is_sec ? kGoldenImx800RightDiff : kGoldenImx800LeftDiff;
            const uint32_t diff_cnt = is_sec
                                          ? (uint32_t)(sizeof(kGoldenImx800RightDiff) / sizeof(kGoldenImx800RightDiff[0]))
                                          : (uint32_t)(sizeof(kGoldenImx800LeftDiff) / sizeof(kGoldenImx800LeftDiff[0]));
            rc = pipeline_emit_reg_pairs_cont(&cbuf, diff, diff_cnt);
            if (rc != 0) return rc;

            /* Always bypass LCAC (0x5460, no calibrated LCAC DMI LUT) & RAW_OUT (0x7660, WM10 disabled),
             * enable 0x6560 = 1 (verified 14/14 golden modes & live VFE1/2), and force Bank 0 LUT_BANK_SEL
             * matching the Bank 0 DMI LUT uploads below! */
            {
                uint32_t z0 = 0U;
                uint32_t one = 1U;
                uint32_t z2[2] = { 0U, 0U };
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x5460U, &z0, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, IFE780_SFE_HDR_MUX_CFG, &one, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x7660U, &z0, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x4358U, z2, 2U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x5F58U, z2, 2U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x6358U, z2, 2U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0xA058U, z2, 2U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0xA258U, z2, 2U);
            }

            /* If MINIMAL_IFE (0x002) is also set (0x402), bypass optional pre-demosaic DMI modules */
            if ((dbgf & QCOM_CAM_DBG_MINIMAL_IFE) != 0U) {
                uint32_t z0 = 0U;
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x3D60U, &z0, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x4760U, &z0, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x4960U, &z0, 1U);
                (void)qcom_cam_cdm_emit_reg_cont(&cbuf, 0x5A60U, &z0, 1U);
            } else if (hw->bufs.lut_iova != 0U) {
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, z_iova, 512U, 1U, 0x3D08U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, z_iova, 512U, 1U, 0x4708U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, z_iova, 256U, 1U, 0x4908U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, z_iova, 2048U, 1U, 0x5A08U);
            }

            /* Upload all required DMI LUTs (LSC x7, Gamma x3, UVGamma, DSX Y x2, DSX C x2) */
            if (hw->bufs.lut_iova != 0U) {
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GRR, 884U, 1U, 0x4308U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GBB, 884U, 2U, 0x4308U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GRID, 884U, 3U, 0x4308U);
                for (uint8_t tbl = 4U; tbl <= 7U; tbl++) {
                    (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, z_iova, 1024U, tbl, 0x4308U);
                }
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_R, 1024U, 1U, 0x5F08U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_G, 1024U, 2U, 0x5F08U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_B, 1024U, 3U, 0x5F08U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_UVGAMMA, 512U, 1U, 0x6308U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_Y, 768U, 1U, 0xA008U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_Y, 768U, 2U, 0xA008U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_C, 384U, 1U, 0xA208U);
                (void)qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_C, 384U, 2U, 0xA208U);
            }
        }

        /* Exact golden WM0..WM9 dimensions matching kGoldenImx800 RNDCLAMP crops */
        rc = qcom_cam_ife780_emit_video_full_ubwc_tp10(&cbuf, tp10_base, 1920U, 1440U, sg,
                                                       is_sec ? NULL : &hw->tp10_layout);
        if (rc != 0) return rc;

        if (hw->bufs.stats_iova != 0ULL && hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES) {
            QcomCamIfe780WmCfg w;
            /* WM2 VID_DS4 (240x180 full -> L:120 h_init=0, R:120 h_init=120) */
            pipe_zero(&w, sizeof(w));
            w.wm_id = (uint8_t)IFE780_WM_VIDEO_DS4; w.fmt = IFE780_FMT_STATS_PLAIN64;
            w.image_iova = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS4;
            w.width = 120U; w.height = 180U; w.h_init = is_sec ? 120U : 0U; w.stride = 2048U; w.frame_bytes = 2048U * 192U;
            (void)qcom_cam_ife780_emit_wm_config(&cbuf, &w);
            /* WM3 VID_DS16 (60x45 full -> L:32 h_init=0, R:28 h_init=32) */
            pipe_zero(&w, sizeof(w));
            w.wm_id = (uint8_t)IFE780_WM_VIDEO_DS16; w.fmt = IFE780_FMT_STATS_PLAIN64;
            w.image_iova = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS16;
            w.width = is_sec ? 28U : 32U; w.height = 45U; w.h_init = is_sec ? 32U : 0U; w.stride = 512U; w.frame_bytes = 512U * 64U;
            (void)qcom_cam_ife780_emit_wm_config(&cbuf, &w);

            /* WM4/5 DISP 1920x1080 Linear NV12 (L:960 h_init=0, R:960 h_init=960) */
            if (disp_y != 0ULL && disp_uv != 0ULL && disp_st >= 1920U) {
                (void)qcom_cam_ife780_emit_display_full_iosurface(&cbuf, disp_y, disp_st, disp_uv, disp_st, 1920U, 1080U, sg);
            }
            /* WM6 DISP_DS4 (240x135 full -> L:120 h_init=0, R:120 h_init=120) */
            pipe_zero(&w, sizeof(w));
            w.wm_id = (uint8_t)IFE780_WM_DISPLAY_DS4; w.fmt = IFE780_FMT_STATS_PLAIN64;
            w.image_iova = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS4;
            w.width = 120U; w.height = 135U; w.h_init = is_sec ? 120U : 0U; w.stride = 2048U; w.frame_bytes = 2048U * 144U;
            (void)qcom_cam_ife780_emit_wm_config(&cbuf, &w);
            /* WM7 DISP_DS16 (60x34 full -> L:32 h_init=0, R:28 h_init=32) */
            pipe_zero(&w, sizeof(w));
            w.wm_id = (uint8_t)IFE780_WM_DISPLAY_DS16; w.fmt = IFE780_FMT_STATS_PLAIN64;
            w.image_iova = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS16;
            w.width = is_sec ? 28U : 32U; w.height = 34U; w.h_init = is_sec ? 32U : 0U; w.stride = 512U; w.frame_bytes = 512U * 48U;
            (void)qcom_cam_ife780_emit_wm_config(&cbuf, &w);
            /* WM8/9 FD 640x480 NV12 (L:320 h_init=0, R:320 h_init=320) */
            QcomCamIfe780StripeGeom fd_sg;
            pipe_zero(&fd_sg, sizeof(fd_sg));
            fd_sg.out_w = 320U; fd_sg.wm_h_init_y = is_sec ? 320U : 0U; fd_sg.wm_h_init_uv = is_sec ? 320U : 0U;
            (void)qcom_cam_ife780_emit_fd_nv12_ex(&cbuf, hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_FD_Y8,
                                                  hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_FD_C,
                                                  640U, 480U, 30U, &fd_sg);
        }

        uint32_t grp_masks[IFE780_COMP_GROUP_COUNT] = { 0U, 0U, 0U, 0U, 0U };
        const uint32_t irq_mask1 = ((dbgf & QCOM_CAM_DBG_UNMASK_WM_DONE) != 0U) ? 0x07FFFFFFU : 0U;
        rc = qcom_cam_ife780_emit_comp_groups(&cbuf, grp_masks, IFE780_BUS_IRQ0_ERR_MASK, irq_mask1);
        if (rc != 0) return rc;
        if (!is_initial && !is_sec) {
            rc = qcom_cam_cdm_emit_csid_rup(&cbuf, core->csid_cam_base, CSID780_RUP_AUP_IPP);
            if (rc != 0) return rc;
        }
        const uint8_t done_cookie = (uint8_t)(0x60U | (is_sec ? 0x10U : 0U) | (idx & 0x0FU));
        rc = qcom_cam_cdm_emit_gen_irq(&cbuf, 0U, done_cookie, 1);
        if (rc != 0) return rc;

        QcomCamCdmBlEntry bl;
        bl.iova     = iova;
        bl.byte_len = qcom_cam_cdm_buf_bytes(&cbuf);
        bl.arb_en   = 1U;
        bl.pad[0] = bl.pad[1] = bl.pad[2] = 0U;
        rc = qcom_cam_cdm_submit_bl(&p->cdm[cdm_idx], 0U, &bl, 1U);
        if (is_initial || is_sec) {
            for (uint32_t t = 0U; t < 200U; t++) {
                uint32_t cst = p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_IRQ_STATUS(0U)) : 0U;
                uint32_t cusr = p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_USR_DATA) : 0U;
                if ((cusr & 0xFFU) == done_cookie || (cst & 0x00070000U) != 0U) break;
                if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 50U);
            }
        }
        if (rc != 0) return rc;
        hw->cdm_submits++;
    }
    hw->cdm_seq++;
    return 0;
}

/* The next command buffer of a start goes behind the submitted one, as the official driver gives every BL its own memory
 * (cam_hw_cdm_submit_bl): the engine may still read the earlier one. */
static void pipeline_cdm_advance(const QcomCamCdmBuf *buf, uint32_t **words, uint32_t *iova, uint32_t *cap)
{
    *words += buf->len_words;
    *iova  += buf->len_words * 4U;
    *cap   -= buf->len_words;
}

static int pipeline_emit_and_submit_ife_cdm(QcomCamPipeline *p, uint32_t idx,
                                            int is_initial,
                                            const QcomCamZeroCopyTarget *disp_target,
                                            uint32_t tp10_slot)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!d || !m || !p->cdm_ready || hw->route.is_lite) return -1;

    if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_GOLDEN_REPLAY) != 0U &&
        hw->route.is_dual_ife && m->raw_width == 4096U && m->raw_height == 3072U) {
        return pipeline_emit_golden_replay_cdm(p, idx, is_initial, disp_target, tp10_slot);
    }

    const uint32_t bank = (uint32_t)(hw->cdm_bank & 1U);
    hw->cdm_bank ^= 1U;
    if (!hw->bufs.cdm_va[bank] || hw->bufs.cdm_iova[bank] == 0U || hw->bufs.cdm_cap_words < 256U) {
        return -2;
    }

    const uint32_t in_w = m->raw_width;
    const uint32_t in_h = m->raw_height;
    const int is_path_a = (hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE) ? 1 : 0;

    const uint32_t dbgf   = __atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE);
    const int has_aux_ds  = (hw->bufs.stats_iova != 0ULL && hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES &&
                             (dbgf & QCOM_CAM_DBG_NO_DS) == 0U) ? 1 : 0;
    const int has_scratch = (hw->bufs.scratch_y_iova != 0ULL && hw->bufs.scratch_uv_iova != 0ULL &&
                             hw->bufs.scratch_w >= 64U && hw->bufs.scratch_h >= 64U) ? 1 : 0;
    const uint32_t scr_w  = (hw->bufs.scratch_w <= in_w) ? (hw->bufs.scratch_w & ~1U) : (in_w & ~1U);
    const uint32_t scr_h  = (hw->bufs.scratch_h <= in_h) ? (hw->bufs.scratch_h & ~1U) : (in_h & ~1U);

    uint32_t vid_w = ((dbgf & QCOM_CAM_DBG_VID_1080P) != 0U && in_w >= 1920U) ? 1920U : in_w;
    uint32_t vid_h = ((dbgf & QCOM_CAM_DBG_VID_1080P) != 0U && in_h >= 1080U) ? 1080U : in_h;
    /* The IPE reads DS16 in PD10 groups of 10 pixels. Every official capture has a width of 1920, 3840 or
     * 4000 here (IMX800 4096x3072 -> 4000x3000), so DS16 is 120, 240 or 250 wide. Scale the whole field of
     * view down to the next multiple of 160; the IPE hangs on 3264 (OV32C, DS16 204). */
    if (is_path_a && (dbgf & QCOM_CAM_DBG_VID_1080P) == 0U && in_w >= 640U && (in_w % 160U) != 0U) {
        vid_w = in_w - (in_w % 160U);
        vid_h = (((in_h * vid_w) + in_w / 2U) / in_w) & ~1U;
    }
    uint32_t disp_w = in_w;
    uint32_t disp_h = in_h;
    if (is_path_a) {
        disp_w = has_scratch ? scr_w : vid_w;
        disp_h = has_scratch ? scr_h : vid_h;
    } else {
        if (disp_target && disp_target->width >= 64U && disp_target->height >= 64U) {
            disp_w = (disp_target->width <= in_w) ? disp_target->width : in_w;
            disp_h = (disp_target->height <= in_h) ? disp_target->height : in_h;
        }
        if (has_scratch) {
            vid_w = scr_w;
            vid_h = scr_h;
        }
    }
    const uint32_t out_w = is_path_a ? vid_w : disp_w;
    const uint32_t out_h = is_path_a ? vid_h : disp_h;

    const uint32_t stripe_cnt = hw->route.is_dual_ife ? 2U : 1U;
    QcomCamIfe780StripePlan disp_plan;
    QcomCamIfe780StripePlan vid_plan;
    QcomCamIfe780StripePlan fd_plan;
    int has_disp_plan = 0;
    int has_vid_plan  = 0;
    int has_fd_plan   = 0;
    if (hw->route.is_dual_ife) {
        (void)qcom_cam_ife780_compute_stripes(in_w, in_h, out_w, out_h, is_path_a, 1, &hw->stripe_plan);
        if (is_path_a) {
            has_vid_plan  = 1;
            vid_plan      = hw->stripe_plan;
            has_disp_plan = (qcom_cam_ife780_derive_sub_stripe(&hw->stripe_plan, disp_w, disp_h, 0, &disp_plan) == 0) ? 1 : 0;
        } else {
            has_disp_plan = 1;
            disp_plan     = hw->stripe_plan;
            has_vid_plan  = (qcom_cam_ife780_derive_sub_stripe(&hw->stripe_plan, vid_w, vid_h, 0, &vid_plan) == 0) ? 1 : 0;
        }
        if (in_w >= IFE780_FD_DEFAULT_W && in_h >= IFE780_FD_DEFAULT_H) {
            has_fd_plan = (qcom_cam_ife780_derive_sub_stripe(&hw->stripe_plan,
                                                             IFE780_FD_DEFAULT_W, IFE780_FD_DEFAULT_H,
                                                             0, &fd_plan) == 0) ? 1 : 0;
        }
    }

    /* A new LSC mesh goes to the idle DMI bank and its own LUT slot. Two submissions between uploads keep the
     * slot of the previous upload untouched until its CDM fetch is over. */
    uint8_t lsc_upload = 0U;
    if (is_initial == 0 && s->lsc.dirty != 0U && s->lsc.table.valid != 0U && hw->bufs.lut_va != NULL &&
        hw->bufs.lut_bytes >= QCOM_CAM_LUT_SLAB_BYTES && (hw->cdm_seq - s->lsc.last_seq) >= 2U) {
        s->lsc.bank ^= 1U;
        qcom_cam_ife780_pack_lsc421_luts(&s->lsc.table,
            hw->bufs.lut_va + ((s->lsc.bank ? QCOM_CAM_LUT_OFF_LSC_GRR1 : QCOM_CAM_LUT_OFF_LSC_GRR) / 4U),
            hw->bufs.lut_va + ((s->lsc.bank ? QCOM_CAM_LUT_OFF_LSC_GBB1 : QCOM_CAM_LUT_OFF_LSC_GBB) / 4U), NULL);
        s->lsc.last_seq = hw->cdm_seq;
        s->lsc.dirty    = 0U;
        s->lsc.uploads++;
        lsc_upload = 1U;
    }

    /* GTM131 has 0.2 of the tone gain in the exponent, LTM201 of the IPE the rest (tmc14_sw_v2). A new table goes to the
     * idle bank. The frames of a photo get a gain of 1.0: iOS wants them linear, and a gain by the luma cannot be taken
     * out again by a curve per channel. */
    uint8_t gtm_upload = 0U;
    if (is_initial == 0 && hw->gtm_on != 0U) {
        const uint32_t f     = __atomic_load_n(&hw->sof_id, __ATOMIC_ACQUIRE) + 1U;
        const uint32_t still = hw->exp_still[f % QCOM_CAM_EXP_HIST];
        const uint32_t adrc  = s->ae.adrc_q8 ? s->ae.adrc_q8 : 256U;
        const uint32_t key   = (still != 0U) ? 0U : ((s->ae.lux_idx << 16) | (adrc & 0xFFFFU));
        if (key != hw->gtm_key) {
            hw->gtm_key   = key;
            hw->gtm_bank ^= 1U;
            qcom_cam_ife780_pack_gtm131(s->sensor_id, s->ae.lux_idx, adrc, still != 0U, hw->bufs.lut_va +
                                        (QCOM_CAM_LUT_OFF_GTM131 + hw->gtm_bank * IFE780_GTM131_DMI_BYTES) / 4U);
            gtm_upload = 1U;
        }
    }

    /* Official Xiaomi 13 Dual-IFE CDM order: submit Secondary (Right/Slave) BEFORE Primary (Left/Master)
     * so Primary's final atomic CSID_RUP_AUP_CMD latches both master & slave IFEs at the exact same VSYNC! */
    for (uint32_t step = 0U; step < stripe_cnt; step++) {
        const uint32_t st = (stripe_cnt - 1U) - step;
        const int is_sec = (st == 1U) ? 1 : 0;
        uint32_t *words = is_sec ? hw->bufs.cdm_sec_va[bank] : hw->bufs.cdm_va[bank];
        uint32_t  iova  = is_sec ? hw->bufs.cdm_sec_iova[bank] : hw->bufs.cdm_iova[bank];
        if (!words || iova == 0U) return -2;

        const QcomCamIfe780CoreDesc *core = is_sec ? &hw->route.secondary : &hw->route.primary;
        const QcomCamIfe780StripeGeom *sgeom = hw->route.is_dual_ife
                                                   ? (is_sec ? &hw->stripe_plan.right : &hw->stripe_plan.left)
                                                   : NULL;
        const QcomCamIfe780StripeGeom *vid_sgeom  = has_vid_plan
                                                        ? (is_sec ? &vid_plan.right : &vid_plan.left)
                                                        : NULL;
        const QcomCamIfe780StripeGeom *disp_sgeom = has_disp_plan
                                                        ? (is_sec ? &disp_plan.right : &disp_plan.left)
                                                        : NULL;
        const QcomCamIfe780StripeGeom *fd_sgeom   = has_fd_plan
                                                        ? (is_sec ? &fd_plan.right : &fd_plan.left)
                                                        : NULL;

        uint32_t  cap   = hw->bufs.cdm_cap_words;
        QcomCamCdmBuf cbuf;
        qcom_cam_cdm_buf_init(&cbuf, words, cap);

        QcomCamIfe780PipeCfg pcfg;
        pipe_zero(&pcfg, sizeof(pcfg));
        pcfg.sensor_id        = s->sensor_id;
        pcfg.bayer_fmt        = d->bayer_fmt;
        /* Official Xiaomi 13 14/14 golden modes: IFE feeds IPE in BT.601 Full with identity CC141
         * (IPE0 Pre0 0x11068 expects BT.601 Full; IPE0 Pst0 0x15768 applies sensor CCM). */
        pcfg.color_space      = is_path_a ? IFE780_CS_BT601_FULL
                                          : pipeline_ife_color_space(&s->isp_cfg,
                                                                     disp_target ? disp_target->pixel_format : 0x34323066U);
        pcfg.cc141_identity_q7 = is_path_a ? 1U : 0U;
        pcfg.custom_ccm_valid  = 1U;
        memcpy(pcfg.custom_ccm_q10, s->awb.ccm_q10, sizeof(pcfg.custom_ccm_q10));
        pcfg.in_w             = in_w;
        pcfg.in_h             = in_h;
        pcfg.analog_gain_q8   = s->ae.cur_gain_q8 ? s->ae.cur_gain_q8 : 256U;
        pcfg.cct_k            = s->awb.cct_k ? s->awb.cct_k : 5000U;
        pcfg.wb_r_q10         = s->awb.gain_r_q12 >> 2;
        pcfg.wb_g_q10         = s->awb.gain_g_q12 >> 2;
        pcfg.wb_b_q10         = s->awb.gain_b_q12 >> 2;
        const int minimal_ife = ((dbgf & QCOM_CAM_DBG_MINIMAL_IFE) != 0U) ? 1 : 0;
        const int no_stats    = ((dbgf & QCOM_CAM_DBG_NO_STATS) != 0U) ? 1 : 0;
        /* Exact Xiaomi 13 official topology (14/14 golden modes): always drive BOTH VID (WM0..3) and
         * DISP (WM4..7) + their DS4/DS16 R2PD sub-paths + FD (WM8..9) so no R2PD branch backpressures VFE! */
        const int enable_dual_branch = (has_aux_ds && has_scratch) ? 1 : 0;
        pcfg.frame_seq           = hw->cdm_seq;
        pcfg.emit_safe_bypass    = is_initial ? 1U : 0U;
        pcfg.skip_dmi_luts       = is_initial ? 0U : 1U;
        pcfg.minimal_passthrough = minimal_ife ? 1U : 0U;
        pcfg.enable_lsc          = (!minimal_ife && hw->bufs.lut_iova != 0U) ? 1U : 0U;
        pcfg.enable_gamma        = (!minimal_ife && hw->bufs.lut_iova != 0U) ? 1U : 0U;
        pcfg.enable_ltm_stats    = (!no_stats && hw->bufs.stats_iova != 0ULL) ? 1U : 0U;
        pcfg.enable_disp_out     = ((dbgf & QCOM_CAM_DBG_NO_DISP_WM) == 0U && (!is_path_a || enable_dual_branch)) ? 1U : 0U;
        pcfg.enable_vid_out      = ((dbgf & QCOM_CAM_DBG_NO_VID_WM)  == 0U && (is_path_a || enable_dual_branch)) ? 1U : 0U;
        pcfg.enable_vid_ds       = (pcfg.enable_vid_out && has_aux_ds) ? 1U : 0U;
        pcfg.enable_disp_ds      = (pcfg.enable_disp_out && has_aux_ds) ? 1U : 0U;
        pcfg.enable_fd_out       = (hw->bufs.stats_iova != 0ULL && in_w >= 640U && in_h >= 480U &&
                                    (!no_stats || has_aux_ds)) ? 1U : 0U;
        pcfg.enable_fd_chroma    = (pcfg.enable_fd_out && has_aux_ds) ? 1U : 0U;
        pcfg.enable_raw_out      = ((dbgf & QCOM_CAM_DBG_ENABLE_WM10_RAW) != 0U && !is_sec &&
                                    hw->bufs.tp10_iova[0] != 0ULL) ? 1U : 0U;
        pcfg.dual_ife_stripe     = hw->route.is_dual_ife ? (is_sec ? 2U : 1U) : 0U;
        pcfg.disp_out_w          = disp_w;
        pcfg.disp_out_h          = disp_h;
        pcfg.vid_out_w           = vid_w;
        pcfg.vid_out_h           = vid_h;
        pcfg.vid_is_10bit        = is_path_a ? 1U : 0U;
        pcfg.fd_fps_src          = (uint8_t)((m->max_fps > 255U) ? 255U : m->max_fps);
        pcfg.fd_out_w            = IFE780_FD_DEFAULT_W;
        pcfg.fd_out_h            = IFE780_FD_DEFAULT_H;
        if (hw->bufs.lut_iova != 0U) {
            pcfg.lsc_bank       = s->lsc.bank;
            pcfg.lsc_dmi_update = lsc_upload;
            pcfg.lsc_grr_iova  = hw->bufs.lut_iova + (s->lsc.bank ? QCOM_CAM_LUT_OFF_LSC_GRR1 : QCOM_CAM_LUT_OFF_LSC_GRR);
            pcfg.lsc_gbb_iova  = hw->bufs.lut_iova + (s->lsc.bank ? QCOM_CAM_LUT_OFF_LSC_GBB1 : QCOM_CAM_LUT_OFF_LSC_GBB);
            pcfg.lsc_grid_iova = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GRID;
            pcfg.lsc_zero_iova = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_ZERO_4K;
            pcfg.gamma_r_iova  = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_R;
            pcfg.gamma_g_iova  = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_G;
            pcfg.gamma_b_iova  = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_B;
            pcfg.uvgamma_iova  = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_UVGAMMA;
            pcfg.dsx_y_iova    = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_Y;
            pcfg.dsx_c_iova    = hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_DSX_C;
        }
        pcfg.stripe_geom      = vid_sgeom ? vid_sgeom : sgeom;
        pcfg.disp_stripe_geom = disp_sgeom ? disp_sgeom : sgeom;
        pcfg.fd_stripe_geom   = fd_sgeom;

        const uint32_t cdm_idx = pipeline_cdm_idx_for_region(core->cdm_region);
        if (is_initial) {
            const uint32_t iq_on = (minimal_ife || hw->bufs.lut_iova == 0U || hw->bufs.lut_bytes < QCOM_CAM_LUT_SLAB_BYTES)
                                       ? 0U : __atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE);
            hw->ife_iq_mask = iq_on & QCOM_CAM_IQ_IFE_MASK;
            /* Off for the front camera, as in its official packets */
            hw->gtm_on      = ((iq_on & QCOM_CAM_IQ_IFE_GTM) != 0U && s->sensor_id != QCOM_CAM_FRONT) ? 1U : 0U;
            hw->gtm_bank    = 0U;
            hw->gtm_key     = 0U;
        }
        const int staged_init = (is_initial && !is_sec && p->trace_step != NULL &&
                                 (dbgf & QCOM_CAM_DBG_SINGLE_BL) == 0U) ? 1 : 0;

        /* Helper: for initial primary IFE bringup with tracing enabled, submit each logical
         * RT-CDM section as a sequential spec-standard BL and wait for inline GEN_IRQ
         * completion (~50 us each) so every hardware block is individually verified. */
        uint32_t grp_masks[IFE780_COMP_GROUP_COUNT] = { 0U, 0U, 0U, 0U, 0U };
        /* Exact live Xiaomi 13 VFE1/VFE2 BUS_IRQ_MASK_0 (+0x0C18) = 0xD0000000 (errors only;
         * RUP_DONE & COMP_GRP 0..11 BUF_DONE IRQs are routed via CSID!). */
        uint32_t irq_mask0 = IFE780_BUS_IRQ0_ERR_MASK;
        int rc = 0;

        if (staged_init) {
            for (uint32_t stg = 0U; stg < 3U; stg++) {
                const uint32_t stage_bit = (1U << stg);
                const uint8_t cookie = (uint8_t)(0xB1U + stg);
                qcom_cam_cdm_buf_init(&cbuf, words, cap);
                rc = qcom_cam_ife780_emit_pipeline_cdm_stages(&cbuf, &hw->route, &pcfg,
                                                              stage_bit, is_sec, 0, 1, cookie);
                if (rc != 0) return rc;
                if (qcom_cam_cdm_buf_bytes(&cbuf) <= 12U) continue;
                QcomCamCdmBlEntry sbl;
                sbl.iova     = iova;
                sbl.byte_len = qcom_cam_cdm_buf_bytes(&cbuf);
                sbl.arb_en   = 1U;
                sbl.pad[0] = sbl.pad[1] = sbl.pad[2] = 0U;
                pipe_trace(p, 3310U + stg * 10U, sbl.iova, sbl.byte_len);
                rc = qcom_cam_cdm_submit_bl(&p->cdm[cdm_idx], 0U, &sbl, 1U);
                uint32_t cst = 0U, cusr = 0U;
                for (uint32_t t = 0U; t < 100U; t++) {
                    if (p->ops.rd32) {
                        cst  = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_IRQ_STATUS(0U));
                        cusr = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_USR_DATA);
                    }
                    if ((cusr & 0xFFU) == cookie || (cst & 0x00070000U) != 0U) break;
                    if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 50U);
                }
                pipe_trace(p, 3311U + stg * 10U, (uint32_t)rc | ((cst & 0xFFFFU) << 16),
                           p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_AHB_ADDR) : 0U);
                pipe_trace(p, 3312U + stg * 10U,
                           p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR) : 0U,
                           cusr);
                if (rc != 0) return rc;
                hw->cdm_submits++;
                pipeline_cdm_advance(&cbuf, &words, &iova, &cap);
            }

            /* BL4: BUS_WR WMs (VIDEO_FULL UBWC TP10 / DISPLAY_FULL + FD_Y8) */
            qcom_cam_cdm_buf_init(&cbuf, words, cap);
            rc = qcom_cam_cdm_emit_change_base(&cbuf, core->ife_cam_base);
            if (rc != 0) return rc;
        } else {
            /* Keep CHANGE_BASE on IFEk until all BUS_WR WMs & stats are emitted! */
            rc = qcom_cam_ife780_emit_pipeline_cdm(&cbuf, &hw->route, &pcfg, is_sec, 0, 0, 0U);
            if (rc != 0) return rc;
        }

        if ((is_initial && hw->gtm_on != 0U) || gtm_upload != 0U) {
            rc = qcom_cam_ife780_emit_gtm131(&cbuf, hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GTM131 +
                                             hw->gtm_bank * IFE780_GTM131_DMI_BYTES, hw->gtm_bank);
            if (rc != 0) return rc;
        }

        if (hw->ife_iq_mask != 0U && !hw->route.is_dual_ife) {
            rc = qcom_cam_ife780_emit_iq_modules(&cbuf, s->sensor_id, in_w, in_h, hw->ife_iq_mask >> 8,
                                                 qcom_cam_iq_gain_node((uint32_t)(((uint64_t)pcfg.analog_gain_q8 *
                                                     (s->ae.cur_isp_dgain_q8 ? s->ae.cur_isp_dgain_q8 : 256U)) >> 8)),
                                                 pcfg.wb_r_q10, pcfg.wb_g_q10, pcfg.wb_b_q10,
                                                 is_initial ? hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_IFE_IQ : 0U);
            if (rc != 0) return rc;
        }

        const uint32_t ov = (idx == __atomic_load_n(&p->dbg_ife_ov_stream, __ATOMIC_RELAXED)) ? __atomic_load_n(&p->dbg_ife_ov_cnt, __ATOMIC_ACQUIRE) : 0U;
        for (uint32_t i = 0U; i < ov && i < QCOM_CAM_DBG_IFE_OV_MAX; i++) {
            rc = qcom_cam_cdm_emit_reg_cont(&cbuf, p->dbg_ife_ov[i][0], &p->dbg_ife_ov[i][1], 1U);
            if (rc != 0) return rc;
        }

        if (is_path_a) {
            const uint32_t slot = (hw->bufs.tp10_slots > 0U) ? (tp10_slot % hw->bufs.tp10_slots) : 0U;
            const uint64_t tp10_base = hw->bufs.tp10_iova[slot];
            if (tp10_base == 0ULL) return -3;
            rc = qcom_cam_ife780_emit_video_full_ubwc_tp10(&cbuf, tp10_base, pcfg.vid_out_w, pcfg.vid_out_h,
                                                           vid_sgeom, is_sec ? NULL : &hw->tp10_layout);
            if (rc != 0) return rc;
            grp_masks[IFE780_COMP_GRP_VIDEO_FULL] = (1U << IFE780_WM_VIDEO_FULL_Y) | (1U << IFE780_WM_VIDEO_FULL_C);
            if (pcfg.enable_vid_ds) {
                uint32_t vid_ds_h = pcfg.vid_out_h;
                if (in_w > 0U && (uint64_t)in_h * (uint64_t)pcfg.vid_out_w > (uint64_t)in_w * (uint64_t)pcfg.vid_out_h) {
                    uint32_t sh = (uint32_t)(((uint64_t)pcfg.vid_out_w * (uint64_t)in_h) / (uint64_t)in_w) & ~1U;
                    if (sh > vid_ds_h && sh <= in_h) vid_ds_h = sh;
                }
                rc = qcom_cam_ife780_emit_vid_ds_wms(&cbuf,
                                                     hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS4,
                                                     hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS16,
                                                     pcfg.vid_out_w, vid_ds_h, vid_sgeom);
                if (rc != 0) return rc;
                grp_masks[IFE780_COMP_GRP_VIDEO_FULL] |= (1U << IFE780_WM_VIDEO_DS4) | (1U << IFE780_WM_VIDEO_DS16);
            }
            if (pcfg.enable_disp_out && has_scratch) {
                rc = qcom_cam_ife780_emit_display_full_iosurface(&cbuf,
                                                                 hw->bufs.scratch_y_iova, hw->bufs.scratch_stride,
                                                                 hw->bufs.scratch_uv_iova, hw->bufs.scratch_stride,
                                                                 pcfg.disp_out_w, pcfg.disp_out_h, disp_sgeom);
                if (rc != 0) return rc;
                grp_masks[IFE780_COMP_GRP_DISPLAY_FULL] =
                    (1U << IFE780_WM_DISPLAY_FULL_Y) | (1U << IFE780_WM_DISPLAY_FULL_C);
                if (pcfg.enable_disp_ds) {
                    rc = qcom_cam_ife780_emit_disp_ds_wms(&cbuf,
                                                          hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS4,
                                                          hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS16,
                                                          pcfg.disp_out_w, pcfg.disp_out_h, disp_sgeom);
                    if (rc != 0) return rc;
                    grp_masks[IFE780_COMP_GRP_DISPLAY_FULL] |= (1U << IFE780_WM_DISPLAY_DS4) | (1U << IFE780_WM_DISPLAY_DS16);
                }
            }
        } else {
            if (!disp_target || disp_target->y_iova == 0ULL || disp_target->uv_iova == 0ULL) return -3;
            rc = qcom_cam_ife780_emit_display_full_iosurface(&cbuf,
                                                             disp_target->y_iova, disp_target->y_stride,
                                                             disp_target->uv_iova, disp_target->uv_stride,
                                                             pcfg.disp_out_w, pcfg.disp_out_h, disp_sgeom);
            if (rc != 0) return rc;
            grp_masks[IFE780_COMP_GRP_DISPLAY_FULL] = (1U << IFE780_WM_DISPLAY_FULL_Y) | (1U << IFE780_WM_DISPLAY_FULL_C);
            if (pcfg.enable_disp_ds) {
                rc = qcom_cam_ife780_emit_disp_ds_wms(&cbuf,
                                                      hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS4,
                                                      hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_DISP_DS16,
                                                      pcfg.disp_out_w, pcfg.disp_out_h, disp_sgeom);
                if (rc != 0) return rc;
                grp_masks[IFE780_COMP_GRP_DISPLAY_FULL] |= (1U << IFE780_WM_DISPLAY_DS4) | (1U << IFE780_WM_DISPLAY_DS16);
            }
            if (pcfg.enable_vid_out && has_scratch) {
                rc = qcom_cam_ife780_emit_video_full_linear_nv12(&cbuf,
                                                                 hw->bufs.scratch_y_iova, hw->bufs.scratch_stride,
                                                                 hw->bufs.scratch_uv_iova, hw->bufs.scratch_stride,
                                                                 pcfg.vid_out_w, pcfg.vid_out_h, vid_sgeom);
                if (rc != 0) return rc;
                grp_masks[IFE780_COMP_GRP_VIDEO_FULL] = (1U << IFE780_WM_VIDEO_FULL_Y) | (1U << IFE780_WM_VIDEO_FULL_C);
                if (pcfg.enable_vid_ds) {
                    rc = qcom_cam_ife780_emit_vid_ds_wms(&cbuf,
                                                         hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS4,
                                                         hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS16,
                                                         pcfg.vid_out_w, pcfg.vid_out_h, vid_sgeom);
                    if (rc != 0) return rc;
                    grp_masks[IFE780_COMP_GRP_VIDEO_FULL] |= (1U << IFE780_WM_VIDEO_DS4) | (1U << IFE780_WM_VIDEO_DS16);
                }
            }
        }

        /* TMP_CAMDBG: optional WM10 PIXEL_RAW tap before Demosaic (matches 0x7660 cropped width!) */
        if (pcfg.enable_raw_out) {
            const uint32_t w10_w = sgeom ? (uint32_t)sgeom->stats_h_width : in_w;
            QcomCamIfe780WmCfg w10;
            pipe_zero(&w10, sizeof(w10));
            w10.wm_id       = (uint8_t)IFE780_WM_PIXEL_RAW;
            w10.fmt         = IFE780_FMT_LINEAR_Y8;
            w10.image_iova  = hw->bufs.tp10_iova[0];
            w10.width       = w10_w;
            w10.height      = in_h;
            w10.stride      = (w10_w + 15U) & ~15U;
            w10.frame_bytes = w10.stride * in_h;
            (void)qcom_cam_ife780_emit_wm_config(&cbuf, &w10);
        }

        if (pcfg.enable_fd_out) {
            const uint64_t fd_uv = pcfg.enable_fd_chroma ? (hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_FD_C) : 0ULL;
            rc = qcom_cam_ife780_emit_fd_nv12_ex(&cbuf, hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_FD_Y8, fd_uv,
                                                 IFE780_FD_DEFAULT_W, IFE780_FD_DEFAULT_H, m->max_fps, fd_sgeom);
            if (rc == 0) {
                grp_masks[IFE780_COMP_GRP_FD] = (1U << IFE780_WM_FD_Y) | (fd_uv ? (1U << IFE780_WM_FD_C) : 0U);
            }
        }

        if (staged_init) {
            rc = qcom_cam_cdm_emit_gen_irq(&cbuf, 0U, 0xB4U, 1);
            if (rc != 0) return rc;
            QcomCamCdmBlEntry wbl;
            wbl.iova     = iova;
            wbl.byte_len = qcom_cam_cdm_buf_bytes(&cbuf);
            wbl.arb_en   = 1U;
            wbl.pad[0] = wbl.pad[1] = wbl.pad[2] = 0U;
            pipe_trace(p, 3340U, wbl.iova, wbl.byte_len);
            rc = qcom_cam_cdm_submit_bl(&p->cdm[cdm_idx], 0U, &wbl, 1U);
            uint32_t cst = 0U, cusr = 0U;
            for (uint32_t t = 0U; t < 100U; t++) {
                if (p->ops.rd32) {
                    cst  = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_IRQ_STATUS(0U));
                    cusr = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_USR_DATA);
                }
                if ((cusr & 0xFFU) == 0xB4U || (cst & 0x00070000U) != 0U) break;
                if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 50U);
            }
            pipe_trace(p, 3341U, (uint32_t)rc | ((cst & 0xFFFFU) << 16),
                       p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_AHB_ADDR) : 0U);
            pipe_trace(p, 3342U,
                       p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR) : 0U,
                       cusr);
            if (rc != 0) return rc;
            hw->cdm_submits++;

            /* BL5: Hardware 3A/AFD/CAF10/LTM stats + BUS_WR comp_groups */
            pipeline_cdm_advance(&cbuf, &words, &iova, &cap);
            qcom_cam_cdm_buf_init(&cbuf, words, cap);
            rc = qcom_cam_cdm_emit_change_base(&cbuf, core->ife_cam_base);
            if (rc != 0) return rc;
        }

        /* Emit hardware 3A/AFD stats on primary IFE core in Bayer-quad units (in_w/2, in_h/2).
         * BLTM121 (0x5258 inline Bayer module) stays bypassed via safe_bypass. */
        if (!no_stats && !is_sec && hw->bufs.stats_iova != 0ULL && hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES) {
            const uint32_t st_w   = sgeom ? sgeom->stats_h_width  : in_w;
            const uint32_t st_x   = sgeom ? sgeom->stats_h_offset : 0U;
            const uint16_t quad_w = (uint16_t)(st_w / 2U);
            const uint16_t quad_h = (uint16_t)(in_h / 2U);
            const uint16_t quad_x = (uint16_t)(st_x / 2U);

            /* Live Titan 780 silicon proof (H16CamHw17 0x059a/0x0b8b & imx800_preview 0xB860=0xFFFF0201):
             * AEC_BE & AWB_BG grid dimensions are in full sensor pixels and hardware ALWAYS emits 80-byte
             * 64-bit/ch cells ([33:0]=sum of 18-bit pixels, [63:48]=16b quad count). Clamp rgn_w/h <= 510 even. */
            uint32_t aec_rw = (st_w / QCOM_CAM_AE_GRID_W) & ~1U;
            uint32_t aec_rh = (in_h / QCOM_CAM_AE_GRID_H) & ~1U;
            if (aec_rw > 510U) aec_rw = 510U;
            if (aec_rh > 510U) aec_rh = 510U;
            while ((aec_rw / 2U) * (aec_rh / 2U) > 65000U && aec_rh > 2U) aec_rh -= 2U;
            QcomCamIfe780BgCfg aec_cfg;
            pipe_zero(&aec_cfg, sizeof(aec_cfg));
            aec_cfg.mod_base       = IFE780_STATS_AEC_BE_CFG;
            aec_cfg.wm_id          = (uint8_t)IFE780_WM_STATS_AEC_BE;
            aec_cfg.extended       = 1U;
            aec_cfg.h_offset       = (uint16_t)(st_x & ~1U);
            aec_cfg.v_offset       = 0U;
            aec_cfg.h_num          = QCOM_CAM_AE_GRID_W;
            aec_cfg.v_num          = QCOM_CAM_AE_GRID_H;
            aec_cfg.rgn_width      = (uint16_t)aec_rw;
            aec_cfg.rgn_height     = (uint16_t)aec_rh;
            aec_cfg.sat_thresh_18b = (s->sensor_id == QCOM_CAM_FRONT) ? IFE780_AEC_SAT_FRONT : IFE780_AEC_SAT_REAR;
            aec_cfg.dma_iova       = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_AEC_BE;
            if (aec_cfg.rgn_width >= 2U && aec_cfg.rgn_height >= 2U) {
                (void)qcom_cam_ife780_emit_bg_stats(&cbuf, &aec_cfg);
                grp_masks[IFE780_COMP_GRP_STATS_3A] |= (1U << IFE780_WM_STATS_AEC_BE);
            }

            uint32_t awb_rw = (st_w / QCOM_CAM_BG_GRID_W) & ~1U;
            uint32_t awb_rh = (in_h / QCOM_CAM_BG_GRID_H) & ~1U;
            if (awb_rw > 510U) awb_rw = 510U;
            if (awb_rh > 510U) awb_rh = 510U;
            QcomCamIfe780BgCfg awb_cfg;
            pipe_zero(&awb_cfg, sizeof(awb_cfg));
            awb_cfg.mod_base       = IFE780_STATS_AWB_BG_CFG;
            awb_cfg.wm_id          = (uint8_t)IFE780_WM_STATS_AWB_BG;
            awb_cfg.extended       = 1U;
            awb_cfg.h_offset       = (uint16_t)(st_x & ~1U);
            awb_cfg.v_offset       = 0U;
            awb_cfg.h_num          = QCOM_CAM_BG_GRID_W;
            awb_cfg.v_num          = QCOM_CAM_BG_GRID_H;
            awb_cfg.rgn_width      = (uint16_t)awb_rw;
            awb_cfg.rgn_height     = (uint16_t)awb_rh;
            awb_cfg.sat_thresh_18b = (s->sensor_id == QCOM_CAM_FRONT) ? IFE780_AWB_SAT_FRONT : IFE780_AWB_SAT_REAR;
            s->isp_cfg.awb_region_px = awb_rw * awb_rh;
            awb_cfg.dma_iova       = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_AWB_BG;
            if (awb_cfg.rgn_width >= 2U && awb_cfg.rgn_height >= 2U) {
                (void)qcom_cam_ife780_emit_bg_stats(&cbuf, &awb_cfg);
                grp_masks[IFE780_COMP_GRP_STATS_3A] |= (1U << IFE780_WM_STATS_AWB_BG);
            }

            QcomCamIfe780Rs16Cfg rs_cfg;
            pipe_zero(&rs_cfg, sizeof(rs_cfg));
            rs_cfg.h_offset       = quad_x;
            rs_cfg.v_offset       = 0U;
            rs_cfg.h_num          = IFE780_RS16_MAX_H_NUM;
            uint32_t rs_rgn_h = ((uint32_t)quad_h + 255U) / 256U;
            if (rs_rgn_h < 2U) rs_rgn_h = 2U;
            if ((rs_rgn_h & 1U) != 0U) rs_rgn_h++;
            if (rs_rgn_h > 32U) rs_rgn_h = 32U;
            rs_cfg.rgn_height     = (uint8_t)rs_rgn_h;
            rs_cfg.v_num          = (uint16_t)((uint32_t)quad_h / rs_rgn_h);
            if (rs_cfg.v_num > 256U) rs_cfg.v_num = 256U;
            rs_cfg.rgn_width      = (uint16_t)((uint32_t)quad_w / rs_cfg.h_num);
            rs_cfg.bright_thr_18b = 0x3FC00U;
            rs_cfg.dark_thr_18b   = 0x00400U;
            rs_cfg.dma_iova       = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_RS16;
            if (rs_cfg.rgn_width >= 4U && rs_cfg.v_num >= 32U) {
                (void)qcom_cam_ife780_emit_rs16_stats(&cbuf, &rs_cfg);
                grp_masks[IFE780_COMP_GRP_STATS_3A] |= (1U << IFE780_WM_STATS_RS);
            }

            /* CAF10 sharpness grid over the AF region (WM16, comp_grp 7). The grid tables go to the DMI bank
             * of this frame, so the frame being processed keeps its own tables. Single-IFE modes only: the
             * dual-IFE split of the grid needs WM16 on both cores. */
            const uint32_t caf_bank = hw->cdm_seq & 1U;
            const uint32_t caf_lut  = caf_bank ? QCOM_CAM_LUT_OFF_CAF_GRID1 : QCOM_CAM_LUT_OFF_CAF_GRID0;
            QcomCamIfe780Caf10Cfg caf_cfg;
            if (hw->caf_active && qcom_cam_ife780_caf10_layout(in_w, in_h, &s->af.roi, &caf_cfg) == 0) {
                s->af.grid_x_q16 = (uint32_t)(((uint64_t)caf_cfg.h_offset << 16) / in_w);
                s->af.grid_w_q16 = (uint32_t)(((uint64_t)caf_cfg.h_num * caf_cfg.rgn_width << 16) / in_w);
                qcom_cam_ife780_pack_caf10_grid(&caf_cfg, hw->bufs.lut_va + (caf_lut / 4U));
                caf_cfg.lut_bank      = caf_bank;
                caf_cfg.grid_dmi_iova = hw->bufs.lut_iova + caf_lut;
                caf_cfg.dma_iova      = hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_CAF10;
                caf_cfg.dma_bytes     = QCOM_CAM_STATS_CAF10_SLOT;
                rc = qcom_cam_ife780_emit_caf10_stats(&cbuf, &caf_cfg);
                if (rc != 0) return rc;
            }

            /* Post-Gamma/CST IHIST (WM19, comp_grp 10): exact camera.qcom.so 4x1024B zero DMI init on start */
            const uint32_t ihist_dmi_iova = (is_initial && hw->bufs.lut_iova != 0U)
                                                ? (hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_IHIST_ZERO)
                                                : 0U;
            (void)qcom_cam_ife780_emit_ihist_stats_win(&cbuf, in_w, in_h, st_x, st_w,
                                                       pcfg.skip_dmi_luts ? 0U : (pcfg.frame_seq & 1U),
                                                       ihist_dmi_iova,
                                                       hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_IHIST);
        }

        const uint32_t irq_mask1 = ((dbgf & QCOM_CAM_DBG_UNMASK_WM_DONE) != 0U) ? 0x07FFFFFFU : 0U;
        rc = qcom_cam_ife780_emit_comp_groups(&cbuf, grp_masks, irq_mask0, irq_mask1);
        if (rc != 0) return rc;

        if (staged_init) {
            rc = qcom_cam_cdm_emit_gen_irq(&cbuf, 0U, 0xB5U, 1);
            if (rc != 0) return rc;
            QcomCamCdmBlEntry sbl;
            sbl.iova     = iova;
            sbl.byte_len = qcom_cam_cdm_buf_bytes(&cbuf);
            sbl.arb_en   = 1U;
            sbl.pad[0] = sbl.pad[1] = sbl.pad[2] = 0U;
            pipe_trace(p, 3350U, sbl.iova, sbl.byte_len);
            rc = qcom_cam_cdm_submit_bl(&p->cdm[cdm_idx], 0U, &sbl, 1U);
            uint32_t cst = 0U, cusr = 0U;
            for (uint32_t t = 0U; t < 100U; t++) {
                if (p->ops.rd32) {
                    cst  = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_IRQ_STATUS(0U));
                    cusr = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_USR_DATA);
                }
                if ((cusr & 0xFFU) == 0xB5U || (cst & 0x00070000U) != 0U) break;
                if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 50U);
            }
            pipe_trace(p, 3351U, (uint32_t)rc | ((cst & 0xFFFFU) << 16),
                       p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_AHB_ADDR) : 0U);
            pipe_trace(p, 3352U,
                       p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR) : 0U,
                       cusr);
            if (rc != 0) return rc;
            hw->cdm_submits++;

            /* BL6: Atomic CSID_RUP_AUP_CMD = 0x00010001 + inline GEN_IRQ */
            pipeline_cdm_advance(&cbuf, &words, &iova, &cap);
            qcom_cam_cdm_buf_init(&cbuf, words, cap);
        }

        /* Atomic CSID_RUP_AUP_CMD = 0x00010001 on per-frame updates (is_initial == 0).
         * On Dual-IFE, Master CSID drives Slave sync so only Primary (!is_sec) emits CSID_RUP_AUP! */
        if (!is_initial && !is_sec) {
            rc = qcom_cam_cdm_emit_csid_rup(&cbuf, core->csid_cam_base, CSID780_RUP_AUP_IPP);
            if (rc != 0) return rc;
        }
        const uint8_t done_cookie = (uint8_t)(0x40U | ((hw->cdm_seq & 1U) << 5) |
                                              (is_sec ? 0x10U : 0U) | (idx & 0x0FU));
        rc = qcom_cam_cdm_emit_gen_irq(&cbuf, 0U, done_cookie, 1);
        if (rc != 0) return rc;

        QcomCamCdmBlEntry bl;
        bl.iova     = iova;
        bl.byte_len = qcom_cam_cdm_buf_bytes(&cbuf);
        bl.arb_en   = 1U;
        bl.pad[0] = bl.pad[1] = bl.pad[2] = 0U;
        if (staged_init) {
            pipe_trace(p, 3360U, bl.iova, bl.byte_len);
        }
        rc = qcom_cam_cdm_submit_bl(&p->cdm[cdm_idx], 0U, &bl, 1U);
        if (is_initial || is_sec) {
            uint32_t cdm_st = 0U, cusr = 0U;
            for (uint32_t t = 0U; t < 100U; t++) {
                if (p->ops.rd32) {
                    cdm_st = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_IRQ_STATUS(0U));
                    cusr   = p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_USR_DATA);
                }
                if ((cusr & 0xFFU) == done_cookie || (cdm_st & 0x00070000U) != 0U) break;
                if (p->ops.udelay) p->ops.udelay(p->ops.ctx, is_sec ? 15U : 50U);
            }
            if (staged_init) {
                pipe_trace(p, 3361U, (uint32_t)rc | ((cdm_st & 0xFFFFU) << 16),
                           p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_AHB_ADDR) : 0U);
                pipe_trace(p, 3362U,
                           p->ops.rd32 ? p->ops.rd32(p->ops.ctx, core->cdm_region, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR) : 0U,
                           cusr);
            }
        }
        if (rc != 0) return rc;
        hw->cdm_submits++;
    }
    hw->cdm_seq++;
    return 0;
}

static void pipeline_build_ipe_multi_out(const QcomCamStreamState *s,
                                         const QcomCamStreamHwState *hw,
                                         uint32_t tp10_slot,
                                         int use_bps_tp10,
                                         const QcomCamZeroCopyTarget *target,
                                         QcomCamIpeMultiOutCfg *mo)
{
    pipe_zero(mo, sizeof(*mo));
    const QcomCamIfe780UbwcLayout *lay = &hw->tp10_layout;
    uint32_t tp_base = 0U;
    if (use_bps_tp10 && hw->bufs.bps_tp10_iova != 0ULL) {
        tp_base = (uint32_t)hw->bufs.bps_tp10_iova;
    } else {
        const uint32_t slot = (hw->bufs.tp10_slots > 0U) ? (tp10_slot % hw->bufs.tp10_slots) : 0U;
        tp_base = (uint32_t)hw->bufs.tp10_iova[slot];
    }

    mo->input_full.format           = QCOM_CAM_ICP_FMT_UBWC_TP_10;
    mo->input_full.width            = lay->width;
    mo->input_full.height           = lay->height;
    mo->input_full.y_stride         = lay->y_data_stride;
    mo->input_full.y_scanline       = lay->y_data_scanlines;
    mo->input_full.uv_stride        = lay->uv_data_stride;
    mo->input_full.uv_scanline      = lay->uv_data_scanlines;
    mo->input_full.y_meta_stride    = lay->y_meta_stride;
    mo->input_full.y_meta_scanline  = lay->y_meta_scanlines;
    mo->input_full.uv_meta_stride   = lay->uv_meta_stride;
    mo->input_full.uv_meta_scanline = lay->uv_meta_scanlines;
    mo->input_full.y_meta_iova      = tp_base;
    mo->input_full.y_data_iova      = tp_base + lay->y_meta_size;
    mo->input_full.uv_meta_iova     = mo->input_full.y_data_iova + lay->y_data_size;
    mo->input_full.uv_data_iova     = mo->input_full.uv_meta_iova + lay->uv_meta_size;

    /* Official Xiaomi 13 3-pass (DS16->DS4->FULL) PD_10 pyramid inputs from IFE WM2/WM3 */
    if (!use_bps_tp10 && hw->bufs.stats_iova != 0ULL && lay->width >= 16U && lay->height >= 16U) {
        QcomCamIfe780DsLayout dsl;
        if (qcom_cam_ife780_calc_ds_layout(lay->width, lay->height, &dsl) == 0) {
            mo->input_ds4.width     = dsl.ds4_w;
            mo->input_ds4.height    = dsl.ds4_h;
            mo->input_ds4.stride    = dsl.ds4_stride;
            mo->input_ds4.scanline  = dsl.ds4_scanlines;
            mo->input_ds4.iova      = (uint32_t)(hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS4);
            mo->input_ds16.width    = dsl.ds16_w;
            mo->input_ds16.height   = dsl.ds16_h;
            mo->input_ds16.stride   = dsl.ds16_stride;
            mo->input_ds16.scanline = dsl.ds16_scanlines;
            mo->input_ds16.iova     = (uint32_t)(hw->bufs.stats_iova + QCOM_CAM_STATS_OFF_VID_DS16);
        }
    }

    if (target && target->y_iova != 0ULL && target->uv_iova != 0ULL) {
        uint32_t disp_y_scan = target->height;
        if (target->uv_iova > target->y_iova && target->y_stride > 0U) {
            const uint64_t diff = target->uv_iova - target->y_iova;
            if ((diff % target->y_stride) == 0ULL) {
                const uint64_t rows = diff / target->y_stride;
                if (rows >= target->height && rows <= (uint64_t)target->height + 128ULL) {
                    disp_y_scan = (uint32_t)rows;
                }
            }
        }
        mo->disp_out.enabled     = 1U;
        mo->disp_out.full_range  = (uint8_t)qcom_cam_px_full_range(target->pixel_format, s->isp_cfg.full_range);
        mo->disp_out.format      = qcom_cam_px_is_tp10(target->pixel_format)   ? QCOM_CAM_ICP_FMT_LINEAR_TP_10
                                   : qcom_cam_px_is_p010(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_P010
                                                                               : QCOM_CAM_ICP_FMT_LINEAR_NV12;
        mo->disp_out.width       = target->width;
        mo->disp_out.height      = target->height;
        mo->disp_out.y_stride    = target->y_stride;
        mo->disp_out.y_scanline  = disp_y_scan;
        mo->disp_out.uv_stride   = target->uv_stride;
        mo->disp_out.uv_scanline = (disp_y_scan + 1U) / 2U;
        mo->disp_out.y_iova      = target->y_iova;
        mo->disp_out.uv_iova     = target->uv_iova;
    }

    if (target && target->pair == 0U && target->video_y_iova != 0ULL && target->video_uv_iova != 0ULL) {
        mo->video_out.enabled     = 1U;
        mo->video_out.full_range  = (uint8_t)qcom_cam_px_full_range(target->video_pixel_format, 0);
        mo->video_out.format      = qcom_cam_px_is_p010(target->video_pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_P010
                                                                                   : QCOM_CAM_ICP_FMT_LINEAR_NV12;
        mo->video_out.width       = target->video_width;
        mo->video_out.height      = target->video_height;
        mo->video_out.y_stride    = target->video_y_stride;
        mo->video_out.y_scanline  = target->video_height;
        mo->video_out.uv_stride   = target->video_uv_stride;
        mo->video_out.uv_scanline = target->video_height / 2U;
        mo->video_out.y_iova      = target->video_y_iova;
        mo->video_out.uv_iova     = target->video_uv_iova;
    } else if (mo->disp_out.format != QCOM_CAM_ICP_FMT_LINEAR_TP_10 && hw->bufs.icp_work_iova != 0U &&
               hw->bufs.icp_work_bytes >= QCOM_CAM_ICP_WORK_SLAB_BYTES) {
        /* Official Xiaomi 13 R21/R27 (4/4 cameras): keep slot 9 (OUT_VIDEO NV12) enabled alongside
         * slot 8 within the 8x IPE MNDS downscale cap (640x480 for 4000x3000 -> 6.25x, 480 KiB < 1 MiB
         * AUX_VID; 320x240 for <=2560 px inputs). */
        const uint32_t aux_y = hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_IPE_AUX_VID;
        const uint32_t aux_w = (lay->width > 2560U) ? 640U : 320U;
        const uint32_t aux_h = (lay->width > 2560U) ? 480U : 240U;
        const uint32_t aux_ys = (lay->width > 2560U) ? 512U : 256U;
        const uint32_t aux_cs = (lay->width > 2560U) ? 256U : 128U;
        mo->video_out.enabled     = 1U;
        mo->video_out.full_range  = 1U;
        /* Same format as the display output, so that both entries of the striping format list agree */
        const uint32_t aux_str = aux_w * ((mo->disp_out.format == QCOM_CAM_ICP_FMT_LINEAR_P010) ? 2U : 1U);
        mo->video_out.format      = mo->disp_out.enabled ? mo->disp_out.format : QCOM_CAM_ICP_FMT_LINEAR_NV12;
        mo->video_out.width       = aux_w;
        mo->video_out.height      = aux_h;
        mo->video_out.y_stride    = aux_str;
        mo->video_out.y_scanline  = aux_ys;
        mo->video_out.uv_stride   = aux_str;
        mo->video_out.uv_scanline = aux_cs;
        mo->video_out.y_iova      = aux_y;
        mo->video_out.uv_iova     = aux_y + (aux_str * aux_ys);
    }

    if (target && target->app_y_iova != 0ULL && target->app_uv_iova != 0ULL) {
        mo->app_out.enabled     = 1U;
        mo->app_out.full_range  = 1U;
        mo->app_out.format      = QCOM_CAM_ICP_FMT_LINEAR_NV12;
        mo->app_out.width       = target->app_width;
        mo->app_out.height      = target->app_height;
        mo->app_out.y_stride    = target->app_y_stride;
        mo->app_out.y_scanline  = target->app_height;
        mo->app_out.uv_stride   = target->app_uv_stride;
        mo->app_out.uv_scanline = target->app_height / 2U;
        mo->app_out.y_iova      = target->app_y_iova;
        mo->app_out.uv_iova     = target->app_uv_iova;
    }

    mo->scratch_iova   = hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_IPE_SCRATCH;
    mo->scratch_bytes  = QCOM_CAM_ICPW_CAP_IPE_SCRATCH;
    /* Slot 60 (BLTM_STATS) is Bayer-only and NEVER enabled on YUV TOPOLOGY_TYPE_DEFAULT
     * (prevents aliasing IFE WM[26] LTM_DC stats slab!). */
    mo->ltm_stats_iova  = 0U;
    mo->ltm_stats_bytes = 0U;
    /* Live Xiaomi 13 R21/R27/R31/R33 (7/7 dumps): stabilizationMargins=0 when ICA1 warp is disabled.
     * Live PR #110 proof: marg=408x306 with ica_enable=0 hangs 0xa0007, whereas marg=0 yields
     * cfg_rc=0 sub_rc=0 cfg_err=0 done_err=0 smmu=0x400 zc=17 at 4096x3072->2304x1650. */
    mo->eis_margin_x    = 0U;
    mo->eis_margin_y    = 0U;
    mo->max_batch_size  = 1U;
    mo->topology        = QCOM_CAM_IPE_TOPO_DEFAULT;
    /* Disable TF22 TNR ref slots (4/10) until DS4/DS16/DS64 ref pyramid slots (5..7/11..13) are
     * bound too: live PR #81 dbg=0x4000 proved enabling slots 4/10 alone hits
     * CAMERA_ICP.elf IcaConfigurator_FormatTranslation assert (ipeicaconfigurator.c:857). */
    mo->tnr_enable      = 0U;
}

static int pipeline_ipe_cfg_matches(const QcomCamIpeIoCfg *c, const QcomCamIpeMultiOutCfg *mo)
{
    return c->w == mo->disp_out.width &&
           c->h == mo->disp_out.height &&
           c->y_stride == mo->disp_out.y_stride &&
           c->uv_stride == mo->disp_out.uv_stride &&
           c->full_range == mo->disp_out.full_range &&
           c->fmt == mo->disp_out.format &&
           c->vid_fmt == mo->video_out.format &&
           c->eis_mx == mo->eis_margin_x &&
           c->eis_my == mo->eis_margin_y &&
           c->vid_en == mo->video_out.enabled &&
           c->vid_full_range == mo->video_out.full_range &&
           c->vid_w == mo->video_out.width &&
           c->vid_h == mo->video_out.height &&
           c->vid_y_stride == mo->video_out.y_stride &&
           c->vid_uv_stride == mo->video_out.uv_stride &&
           c->app_en == mo->app_out.enabled &&
           c->tnr_en == mo->tnr_enable &&
           c->app_w == mo->app_out.width &&
           c->app_h == mo->app_out.height &&
           c->app_y_stride == mo->app_out.y_stride &&
           c->app_uv_stride == mo->app_out.uv_stride;
}

static void pipeline_ipe_cfg_record(QcomCamIpeIoCfg *c, const QcomCamIpeMultiOutCfg *mo)
{
    c->w              = mo->disp_out.width;
    c->h              = mo->disp_out.height;
    c->y_stride       = mo->disp_out.y_stride;
    c->uv_stride      = mo->disp_out.uv_stride;
    c->full_range     = mo->disp_out.full_range;
    c->fmt            = mo->disp_out.format;
    c->vid_fmt        = mo->video_out.format;
    c->eis_mx         = mo->eis_margin_x;
    c->eis_my         = mo->eis_margin_y;
    c->vid_en         = mo->video_out.enabled;
    c->vid_full_range = mo->video_out.full_range;
    c->vid_w          = mo->video_out.width;
    c->vid_h          = mo->video_out.height;
    c->vid_y_stride   = mo->video_out.y_stride;
    c->vid_uv_stride  = mo->video_out.uv_stride;
    c->app_en         = mo->app_out.enabled;
    c->tnr_en         = mo->tnr_enable;
    c->app_w          = mo->app_out.width;
    c->app_h          = mo->app_out.height;
    c->app_y_stride   = mo->app_out.y_stride;
    c->app_uv_stride  = mo->app_out.uv_stride;
}

static int pipeline_ipe_has_inflight(const QcomCamStreamHwState *hw)
{
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        const uint8_t v = __atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE);
        if (v == QCOM_CAM_IPE_SLOT_BUSY || v == QCOM_CAM_IPE_SLOT_DONE) {
            return 1;
        }
    }
    return 0;
}

static int pipeline_ipe_handle_busy(const QcomCamStreamHwState *hw, int offline)
{
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        const uint8_t v = __atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE);
        if ((v == QCOM_CAM_IPE_SLOT_BUSY || v == QCOM_CAM_IPE_SLOT_DONE) &&
            hw->inflight_ipe_offline[k] == (offline ? 1U : 0U)) {
            return 1;
        }
    }
    return 0;
}

static int pipeline_ensure_ipe_configured(QcomCamPipeline *p, uint32_t idx,
                                          const QcomCamZeroCopyTarget *target,
                                          int use_bps_tp10, int offline)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (!p->icp_ready || !hw->bufs.icp_work_va || hw->bufs.icp_work_bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES) {
        return -1;
    }

    uint32_t *const        sess_idx   = offline ? &hw->icp_ipe_still_sess : &hw->icp_ipe_sess;
    uint8_t *const         configured = offline ? &hw->ipe_still_io_configured : &hw->ipe_io_configured;
    QcomCamIpeIoCfg *const cur        = offline ? &hw->ipe_still_cfg : &hw->ipe_cfg;
    const uint32_t         cfg_off    = offline ? QCOM_CAM_ICPW_OFF_IPE_STILL_CFG : QCOM_CAM_ICPW_OFF_IPE_CFG;
    if (*sess_idx >= QCOM_CAM_ICP_MAX_SESSIONS) {
        uint32_t sess = 0xFFFFFFFFU;
        /* As the official kernel driver: one firmware handle per device, its type is the device type
         * (cam_icp_hw_mgr.c:6198, cam_icp.h CAM_ICP_RES_TYPE_IPE_RT = 2, CAM_ICP_RES_TYPE_IPE = 3) */
        if (qcom_cam_icp_create_handle(&p->icp, offline ? QCOM_CAM_HFI_HANDLE_IPE_NRT : QCOM_CAM_HFI_HANDLE_IPE_RT,
                                       (uint64_t)idx, &sess) != 0) {
            return -2;
        }
        *sess_idx = sess;
        __atomic_store_n(configured, 0U, __ATOMIC_RELEASE);
        pipeline_icp_poll_until_sess_ready(p, sess, QCOM_CAM_ICP_SESS_READY, 10000U); /* 10 ms */
    }

    QcomCamIcpSession *sess = &p->icp.sessions[*sess_idx];
    if (__atomic_load_n(&sess->state, __ATOMIC_ACQUIRE) == QCOM_CAM_ICP_SESS_CREATING) {
        pipeline_icp_poll_until_sess_ready(p, *sess_idx, QCOM_CAM_ICP_SESS_READY, 10000U); /* 10 ms */
    }
    const QcomCamIcpSessionState st_now = __atomic_load_n(&sess->state, __ATOMIC_ACQUIRE);
    if (st_now != QCOM_CAM_ICP_SESS_READY && st_now != QCOM_CAM_ICP_SESS_CONFIGURED) {
        return -3;
    }

    QcomCamIpeMultiOutCfg mo;
    pipeline_build_ipe_multi_out(s, hw, 0U, use_bps_tp10, target, &mo);
    if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_IPE_NO_TNR) != 0U) {
        mo.tnr_enable = 0U;
    }
    if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_IPE_NO_EIS_MARG) != 0U) {
        mo.eis_margin_x = 0U;
        mo.eis_margin_y = 0U;
    }

    /* Fast path: reuse active IPE_CONFIG_IO only when dims, format, strides, TNR, and EIS margin match */
    if (st_now == QCOM_CAM_ICP_SESS_CONFIGURED && __atomic_load_n(configured, __ATOMIC_ACQUIRE) != 0U &&
        pipeline_ipe_cfg_matches(cur, &mo)) {
        return 0;
    }

    /* Drain any in-flight IPE frames on this stream BEFORE re-issuing IPE_CONFIG_IO so we never
     * stomp an active session geometry while earlier hardware frames are still executing! */
    if (pipeline_ipe_handle_busy(hw, offline)) {
        uint32_t waited_us = 0U;
        while (pipeline_ipe_handle_busy(hw, offline) && waited_us < 120000U) {
            QcomCamIcpIrqEvent iev;
            if (qcom_cam_icp_handle_irq(&p->icp, &iev) != 0) {
                continue;
            }
            if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 100U);
            waited_us += 100U;
        }
        if (pipeline_ipe_handle_busy(hw, offline)) {
            return -7; /* In-flight IPE did not drain before geometry change */
        }
    }

    __atomic_store_n(configured, 0U, __ATOMIC_RELEASE);
    QcomCamIpeConfigIo *cfg_io = (QcomCamIpeConfigIo *)(void *)(hw->bufs.icp_work_va + cfg_off);
    if (qcom_cam_ipe_build_config_io(&mo, cfg_io) != 0) return -4;
    if ((__atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG2_IN_UBWC_M18) != 0U) {
        cfg_io->cmdData.images[0].info.ubwcBwLimit      = 4U;
        cfg_io->cmdData.images[0].info.ubwcThreshLossy0 = 0x08440000U;
        cfg_io->cmdData.images[0].info.ubwcThreshLossy1 = 0x00040406U;
    }
    if ((__atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG2_NO_SCALE_OUT) != 0U) {
        cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_DISPLAY].bufferLayout[0].bufferHeight = mo.disp_out.height;
        cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_DISPLAY].bufferLayout[1].bufferHeight = mo.disp_out.height / 2U;
    }
    if (qcom_cam_icp_config_io(&p->icp, *sess_idx,
                               hw->bufs.icp_work_iova + cfg_off,
                               (uint64_t)idx) != 0) {
        return -5;
    }
    /* Wait until on_config_io_done validates scratch/CDM caps and marks ipe_io_configured = 1! */
    uint32_t cfg_elapsed = 0U;
    uint32_t cfg_iter    = 0U;
    while (cfg_elapsed <= 10000U) {
        if (__atomic_load_n(configured, __ATOMIC_ACQUIRE) != 0U) break;
        QcomCamIcpIrqEvent iev;
        (void)qcom_cam_icp_handle_irq(&p->icp, &iev);
        if (__atomic_load_n(configured, __ATOMIC_ACQUIRE) != 0U) break;
        if (iev.config_done_count > 0U) break; /* Ack arrived but failed err or cap check */
        const uint32_t step = (cfg_iter < 16U) ? 10U : ((cfg_iter < 36U) ? 50U : 200U);
        if (p->ops.udelay) p->ops.udelay(p->ops.ctx, step);
        cfg_elapsed += step;
        cfg_iter++;
    }
    if (__atomic_load_n(&sess->state, __ATOMIC_ACQUIRE) == QCOM_CAM_ICP_SESS_CONFIGURED &&
        __atomic_load_n(configured, __ATOMIC_ACQUIRE) != 0U) {
        pipeline_ipe_cfg_record(cur, &mo);
        return 0;
    }
    return -6;
}

/* Drain the OIS Hall FIFO into the stream history. The packet carries the age of its newest sample, so
 * the counter is read right before the transfer. */
static void pipeline_poll_hall(QcomCamPipeline *p, QcomCamStreamState *s)
{
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamOisInfo *oi = &p->ois[s->sensor_id];
    if (!qcom_cam_sensor_has_ois(s->sensor_id) || oi->chip == QCOM_CAM_OIS_NONE || !p->ops.qtimer_ticks) return;
    const uint64_t last_ns = (hw->hall_cnt != 0U) ? hw->hall_hist[hw->hall_cnt - 1U].timestamp_ns : 0ULL;
    const uint64_t now_ns  = qcom_cam_csid_qtimer_to_ns(p->ops.qtimer_ticks(p->ops.ctx));
    QcomCamOisHallBatch batch;
    if (qcom_cam_ois_read_hall_samples(&p->ops, s->sensor_id, oi->chip, now_ns, last_ns, &batch) != 0U) return;
    uint32_t drop = (hw->hall_cnt + batch.count > QCOM_CAM_HALL_HIST) ? (hw->hall_cnt + batch.count - QCOM_CAM_HALL_HIST) : 0U;
    if (drop != 0U) {
        for (uint32_t i = drop; i < hw->hall_cnt; i++) hw->hall_hist[i - drop] = hw->hall_hist[i];
        hw->hall_cnt -= drop;
    }
    for (uint32_t i = 0U; i < batch.count; i++) hw->hall_hist[hw->hall_cnt++] = batch.samples[i];
    hw->eis_samples += batch.count;
}

static int pipeline_submit_ipe_frame(QcomCamPipeline *p, uint32_t idx, uint32_t tp10_slot,
                                     const QcomCamZeroCopyTarget *target, int is_scratch,
                                     QcomCamIpeFrameOpMode op_mode, int use_bps_tp10)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || !target || !hw->bufs.icp_work_va || hw->bufs.icp_work_bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES) {
        __atomic_store_n(&p->dbg_ipe_work_iova, hw->bufs.icp_work_iova, __ATOMIC_RELAXED);
        __atomic_store_n(&p->dbg_ipe_work_bytes, hw->bufs.icp_work_bytes, __ATOMIC_RELAXED);
        return -1;
    }
    if ((__atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG2_NO_IPE_SUBMIT) != 0U) {
        return -9;
    }
    if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_IPE_ONE_SHOT) != 0U &&
        __atomic_load_n(&p->dbg_ipe_done_cnt, __ATOMIC_ACQUIRE) >= 1U &&
        __atomic_load_n(&p->dbg_ipe_done_err, __ATOMIC_ACQUIRE) != 0U) {
        return -9;
    }
    __atomic_store_n(&p->dbg_ipe_tgt_y, target->y_iova, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_tgt_uv, target->uv_iova, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_tgt_wh, ((target->width & 0xFFFFU) << 16) | (target->height & 0xFFFFU), __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_tgt_fmt, target->pixel_format, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_tp10_iova, (uint32_t)(hw->bufs.tp10_iova[tp10_slot % (hw->bufs.tp10_slots ? hw->bufs.tp10_slots : 1U)]), __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_work_iova, hw->bufs.icp_work_iova, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_work_bytes, hw->bufs.icp_work_bytes, __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_is_scratch, is_scratch ? 1U : 0U, __ATOMIC_RELAXED);
    __atomic_add_fetch(&p->dbg_ipe_sub_cnt, 1U, __ATOMIC_RELAXED);
    /* The official driver hands the IPE addresses near the end of the 64 GiB io region (0xf_fd006000 in the
     * 1920x1440 capture). TCR T0SZ=28 is the limit. */
    if ((target->y_iova | target->uv_iova | target->video_y_iova | target->video_uv_iova |
         target->app_y_iova | target->app_uv_iova) >= QCOM_CAM_SMMU_ICP_VA_LIMIT) {
        return -7;
    }
    if (!qcom_cam_ipe_output_supported(hw->tp10_layout.width, hw->tp10_layout.height, target->width, target->height,
                                       qcom_cam_px_is_tp10(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_TP_10
                                       : qcom_cam_px_is_p010(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_P010
                                                                                   : QCOM_CAM_ICP_FMT_LINEAR_NV12)) {
        return -10;
    }
    /* Stills have a handle of their own, so the configuration of the preview stays. Its scratch buffer is slot 0 of the
     * TNR ring, which is free while TNR is off (tnr_en below). */
    int offline = ((target->is_still != 0U || (target->pair != 0U && (target->pair & 1U) == 0U)) &&
                   !use_bps_tp10 && hw->ipe_still_failed == 0U &&
                   hw->bufs.tnr_slots != 0U && hw->bufs.tnr_iova[0] != 0ULL &&
                   (__atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG2_STILL_SHARED) == 0U) ? 1 : 0;
    int cfg_rc = pipeline_ensure_ipe_configured(p, idx, target, use_bps_tp10, offline);
    if (cfg_rc != 0 && offline) {
        hw->ipe_still_failed = 1U;
        offline = 0;
        cfg_rc = pipeline_ensure_ipe_configured(p, idx, target, use_bps_tp10, 0);
    }
    __atomic_store_n(&p->dbg_ipe_cfg_rc, (int32_t)cfg_rc, __ATOMIC_RELAXED);
    __atomic_add_fetch(&p->dbg_ipe_cfg_cnt, 1U, __ATOMIC_RELAXED);
    if (cfg_rc != 0) return -2;

    /* Find an open in-flight IPE tracking slot (0..3) */
    uint32_t if_slot = QCOM_CAM_IPE_INFLIGHT_SLOTS;
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        if (__atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE) == 0U) {
            if_slot = k;
            break;
        }
    }
    if (if_slot >= QCOM_CAM_IPE_INFLIGHT_SLOTS) return -3;

    /* Disjoint per-slot descriptor + Xtensa FW-compiled CDM slice so frame N+1 never overwrites frame N! */
    const uint32_t slot_base     = QCOM_CAM_ICPW_SLOT_BASE(if_slot);
    const uint32_t off_fp        = slot_base + QCOM_CAM_ICPW_SLOT_IPE_FP;
    const uint32_t off_iq        = slot_base + QCOM_CAM_ICPW_SLOT_IPE_IQ;
    const uint32_t off_stripe    = slot_base + QCOM_CAM_ICPW_SLOT_IPE_STRIPE;
    const uint32_t off_ica_even  = slot_base + QCOM_CAM_ICPW_SLOT_ICA_EVEN;
    const uint32_t off_ica_odd   = slot_base + QCOM_CAM_ICPW_SLOT_ICA_ODD;
    const uint32_t off_arr_iq    = slot_base + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ;
    const uint32_t off_arr_ica   = slot_base + QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA;
    const uint32_t off_cdm_iq    = slot_base + QCOM_CAM_ICPW_SLOT_IPE_CDM_IQ;
    const uint32_t off_cdm_ica   = slot_base + QCOM_CAM_ICPW_SLOT_IPE_CDM_ICA;
    const uint32_t off_fw_cdm    = QCOM_CAM_ICPW_IPE_FW_CDM(if_slot);

    /* Working IPE pass resolution MUST match IN_FULL (hw->tp10_layout) on Titan 780 3-pass
     * (DS16->DS4->FULL) per 4/4 official Xiaomi 13 dumps (1920x1440 in/pass -> 1920x1080 disp,
     * 320x240 aux). Live PR #107 proved pass_h=1080 != in_h=1440 triggers done_err=0x9 / BLPAC
     * Exception 13 while pass_h=1440 passes cleanly with done_err=0! */
    const uint32_t in_full_w = hw->tp10_layout.width  ? hw->tp10_layout.width  : m->raw_width;
    const uint32_t in_full_h = hw->tp10_layout.height ? hw->tp10_layout.height : m->raw_height;
    uint32_t pass_w = in_full_w ? in_full_w : target->width;
    uint32_t pass_h = in_full_h ? in_full_h : target->height;
    /* A surface larger than the input (4224x3024 stills): the ICA window crops to its shape and the upscaler behind
     * the LTM enlarges, so the passes keep the size of the input. */
    const int enlarge = (target->width > pass_w || target->height > pass_h) ? 1 : 0;
    pass_w = (pass_w + 1U) & ~1U;
    pass_h = (pass_h + 1U) & ~1U;

    /* 1. Cooperative 400 Hz QSH Gyro + 509 Hz OIS Hall -> ICA411 67x51 pure-integer warp grid */
    QcomCamIcaWarpCfg wcfg;
    pipe_zero(&wcfg, sizeof(wcfg));
    wcfg.in_w          = (uint16_t)(hw->tp10_layout.width ? hw->tp10_layout.width : m->raw_width);
    wcfg.in_h          = (uint16_t)(hw->tp10_layout.height ? hw->tp10_layout.height : m->raw_height);
    wcfg.out_w         = (uint16_t)pass_w;
    wcfg.out_h         = (uint16_t)pass_h;
    wcfg.roll_deg      = s->isp_cfg.orientation_compensate ? m->mount_roll_deg : 0U;
    wcfg.h_mirror      = (s->isp_cfg.orientation_compensate && s->isp_cfg.front_mirror &&
                          s->sensor_id == QCOM_CAM_FRONT) ? 1U : 0U;
    wcfg.grid_geometry = QCOM_CAM_ICA_GRID_GEOM_67X51;
    /* Focal length in virtual px. The virtual canvas is 8192 x 6144 over the whole input, so the
     * vertical value differs from the horizontal one for inputs that are not 4:3. */
    const uint64_t active_um = ((uint64_t)m->raw_width * (m->binning_h ? m->binning_h : 1U) *
                                (uint64_t)qcom_cam_lens_pitch_nm(s->sensor_id)) / 1000ULL;
    if (active_um != 0ULL && wcfg.in_w != 0U && wcfg.in_h != 0U) {
        const uint64_t f_q16 = (((uint64_t)qcom_cam_lens_focal_um(s->sensor_id) * QCOM_CAM_ICA_VIRT_W) << 16) / active_um;
        wcfg.f_vpx_q16     = (uint32_t)f_q16;
        wcfg.inv_f_vpx_q24 = (uint32_t)((1ULL << 40) / f_q16);
        wcfg.fy_vpx_q16    = (uint32_t)((f_q16 * wcfg.in_w * QCOM_CAM_ICA_VIRT_H) / ((uint64_t)wcfg.in_h * QCOM_CAM_ICA_VIRT_W));
    }
    wcfg.eis_scale_q16 = hw->eis_enabled ? 58982U : 65536U; /* 0.90x EIS crop margin or 1.0x */
    /* iOS sizes the surfaces for its own sensor: 2304x1650 for 4224x3024, 2112x2112 for the square front
     * sensor. Use the centre of the image with the shape of the surface. */
    {
        const int turned       = (wcfg.roll_deg == 90U || wcfg.roll_deg == 270U);
        const uint64_t src_w   = turned ? wcfg.in_h : wcfg.in_w;
        const uint64_t src_h   = turned ? wcfg.in_w : wcfg.in_h;
        const uint64_t out_x_h = (uint64_t)target->width * src_h;
        const uint64_t src_x_h = src_w * (uint64_t)target->height;
        wcfg.crop_x_q16 = (!enlarge && out_x_h < src_x_h) ? (uint32_t)((out_x_h << 16) / src_x_h) : 65536U;
        wcfg.crop_y_q16 = (!enlarge && out_x_h > src_x_h) ? (uint32_t)((src_x_h << 16) / out_x_h) : 65536U;
    }

    /* SOF of the frame in this TP10 slot. By now the CSID may have latched the next one. */
    uint64_t sof_ticks = use_bps_tp10 ? 0ULL : hw->tp10_sof[tp10_slot % QCOM_CAM_TP10_SOF_SLOTS];
    if (sof_ticks == 0ULL) sof_ticks = hw->last_sof_qtimer;
    const uint64_t sof_ns = qcom_cam_csid_qtimer_to_ns(sof_ticks);

    /* The gyro is integrated for every frame, also while EIS is off, so the orientation history is continuous. */
    const uint64_t exp_ns  = s->ae.cur_shutter_ns ? s->ae.cur_shutter_ns : 10000000ULL;
    const uint64_t line_ns = s->ae.line_time_ns ? (uint64_t)s->ae.line_time_ns : 10000ULL;
    const uint64_t read_ns = line_ns * (uint64_t)m->raw_height;
    const uint64_t fper_ns = (m->max_fps > 0U) ? (1000000000ULL / (uint64_t)m->max_fps) : 33333333ULL;
    QcomCamEisQueryWindow qwin;
    qcom_cam_eis_compute_query_windows(s->sensor_id, sof_ns, exp_ns, read_ns, fper_ns, &qwin);
    QcomCamGyroSample gyro_buf[32]; /* 80 ms of 400 Hz samples */
    uint32_t gyro_cnt = 0U;
    if (p->gyro_fn) {
        const uint64_t oldest_ns = (qwin.gyro_end_ns > 75000000ULL) ? (qwin.gyro_end_ns - 75000000ULL) : 0ULL;
        const uint64_t start_ns  = (hw->eis.last_gyro_ts_ns > oldest_ns) ? hw->eis.last_gyro_ts_ns
                                   : ((hw->eis.last_gyro_ts_ns != 0ULL) ? oldest_ns : qwin.gyro_start_ns);
        /* 192 ticks per 10000 ns, the inverse of qcom_cam_csid_qtimer_to_ns(). ns * 19200000 exceeds 64 bits at 960 s. */
        const uint64_t t0_ticks = start_ns / 10000ULL * 192ULL + start_ns % 10000ULL * 192ULL / 10000ULL;
        const uint64_t t1_ticks = qwin.gyro_end_ns / 10000ULL * 192ULL + qwin.gyro_end_ns % 10000ULL * 192ULL / 10000ULL;
        gyro_cnt = p->gyro_fn(p->gyro_ctx, t0_ticks, t1_ticks, gyro_buf, 32U);
        if (gyro_cnt > 32U) gyro_cnt = 32U;
    }
    pipeline_poll_hall(p, s);
    hw->eis_samples += gyro_cnt;

    if (hw->eis_enabled && !target->is_still) {
        QcomCamEisFrameInput fin;
        pipe_zero(&fin, sizeof(fin));
        fin.sof_qtimer_ticks = sof_ticks;
        fin.exposure_ns      = exp_ns;
        fin.line_time_ns     = (uint32_t)line_ns;
        fin.mount_roll_deg   = m->mount_roll_deg;
        fin.gyro_samples     = gyro_buf;
        fin.gyro_count       = gyro_cnt;
        fin.ois_samples      = hw->hall_hist;
        fin.ois_count        = hw->hall_cnt;
        (void)qcom_cam_eis_solve_row_poses(&hw->eis, &wcfg, &fin, hw->ica_poses, QCOM_CAM_ICA_GRID_67X51_H);
    } else {
        qcom_cam_eis_feed_gyro(&hw->eis, m->mount_roll_deg, gyro_buf, gyro_cnt);
        for (uint32_t r = 0U; r < QCOM_CAM_ICA_GRID_67X51_H; r++) {
            qcom_cam_ica411_identity_pose(&hw->ica_poses[r]);
        }
    }

    uint64_t *ica_even = (uint64_t *)(void *)(hw->bufs.icp_work_va + off_ica_even);
    uint64_t *ica_odd  = (uint64_t *)(void *)(hw->bufs.icp_work_va + off_ica_odd);
    (void)qcom_cam_ica411_build_grid(&wcfg, hw->ica_poses, QCOM_CAM_ICA_GRID_67X51_H,
                                     ica_even, QCOM_CAM_ICA_DMI_BANK_WORDS_64,
                                     ica_odd,  QCOM_CAM_ICA_DMI_BANK_WORDS_64,
                                     NULL, NULL);

    const uint32_t dbgf_ipe = __atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE);
    const uint32_t dbgf2    = __atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE);
    const uint32_t off_ica_persp = slot_base + QCOM_CAM_ICPW_SLOT_ICA_PERSP;
    pipe_zero(hw->bufs.icp_work_va + off_ica_persp, QCOM_CAM_ICA_DMI_PERSP_BYTES);
    const uint8_t lut_bank = (uint8_t)qcom_cam_cdm_next_lut_bank(hw->next_req_id);
    uint32_t *ica_cdm_va = (uint32_t *)(void *)(hw->bufs.icp_work_va + off_cdm_ica);
    QcomCamCdmBuf ica_cbuf;
    qcom_cam_cdm_buf_init(&ica_cbuf, ica_cdm_va, 1536U);
    (void)qcom_cam_ipe_emit_ica_cdm(&ica_cbuf, 0, &wcfg, QCOM_CAM_ICA_INFMT_UBWC_TP10,
                                    hw->bufs.icp_work_iova + off_ica_even,
                                    hw->bufs.icp_work_iova + off_ica_odd,
                                    hw->bufs.icp_work_iova + off_ica_persp, lut_bank);

    /* Contiguous per-slot CDMProgramArray table slab starting at off_arr_iq (0x39400..0x3A000).
     * Golden Xiaomi 13 hal3_dump PKT #2 uses byte offsets relative to cdmProgramArrayBase:
     *   +0x0040: empty {0, 0} array (disabled passes)
     *   +0x0100: Pre-LTM IQ CDM program array (programType = 0x48 GENERIC)
     *   +0x0400: ICA1 CDM program array (programType = 0x0F IPE_ICA1_LUT) */
    pipe_zero(hw->bufs.icp_work_va + off_arr_iq, (size_t)(off_cdm_iq - off_arr_iq));
    QcomCamIcpCdmProgramArray *arr_ica = (QcomCamIcpCdmProgramArray *)(void *)(hw->bufs.icp_work_va + off_arr_ica);
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_EMPTY_ICA1) == 0U) {
        arr_ica->numPrograms            = 1U;
        arr_ica->programs[0].base       = hw->bufs.icp_work_iova + off_cdm_ica;
        arr_ica->programs[0].lenAndReserved = QCOM_CAM_ICP_CDM_PACK_LEN(qcom_cam_cdm_buf_bytes(&ica_cbuf));
        arr_ica->programs[0].programType = (dbgf_ipe & QCOM_CAM_DBG_IPE_ICA_SKIP)
                                               ? QCOM_CAM_ICP_PROG_SKIP
                                               : QCOM_CAM_ICP_PROG_IPE_ICA1_LUT;
        arr_ica->programs[0].uID        = 0U;
    }

    /* 2. Compile IPE 680 IQ (ANR14, TF22, LTM20, ASF35 0.45x Wide/Ultra, CC14 GBR+Q9) */
    const int tnr_en = 0;
    const int min_iq = (dbgf_ipe & QCOM_CAM_DBG_IPE_MIN_IQ) != 0U;
    QcomCamIpeIqParams iqp;
    pipe_zero(&iqp, sizeof(iqp));
    iqp.sensor_id       = s->sensor_id;
    iqp.color_std       = pipeline_ipe_color_std(&s->isp_cfg, target->pixel_format);
    iqp.analog_gain_q8  = s->ae.cur_gain_q8 ? s->ae.cur_gain_q8 : 256U;
    iqp.lux_idx         = s->ae.lux_idx;
    /* Match R22 IQ + R28 active ANR/LTM/ASF BLs unconditionally unless MIN_IQ is requested. */
    iqp.anr_enable      = min_iq ? 0U : 1U;
    iqp.tf_enable       = (uint8_t)tnr_en;
    iqp.tf_invalid_ref  = (tnr_en && hw->tnr_ring.valid_count == 0U) ? 1U : 0U;
    iqp.ltm_enable      = min_iq ? 0U : 1U;
    iqp.asf_enable      = min_iq ? 0U : 1U;

    /* Still frame in the encoding iOS asks for (0x0a3f): the input with white balance and shading in one of the fixed
     * curves of NRFV4 0x79590. The client applies the matrix and the tone curve of the metadata after its fusion, so
     * matrix, LTM, 2D LUT, CS, SCE and sharpening stay out of the picture. */
    const uint32_t curve = target->tone & QCOM_CAM_STILL_TONE_CURVE_MASK;
    const uint32_t still_fmt = qcom_cam_px_is_tp10(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_TP_10
                               : qcom_cam_px_is_p010(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_P010
                               : qcom_cam_px_is_nv12(target->pixel_format) ? QCOM_CAM_ICP_FMT_LINEAR_NV12 : 0U;
    uint8_t why = QCOM_CAM_TONE_WHY_LINEAR;
    if (target->is_still == 0U || curve == 0U) why = QCOM_CAM_TONE_WHY_NONE;
    else if (use_bps_tp10) why = QCOM_CAM_TONE_WHY_BPS;
    else if (min_iq) why = QCOM_CAM_TONE_WHY_MIN_IQ;
    else if (still_fmt == 0U) why = QCOM_CAM_TONE_WHY_FORMAT;
    else if (target->video_y_iova != 0ULL) why = QCOM_CAM_TONE_WHY_SECOND;
    else if ((__atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE) & QCOM_CAM_IQ_STILL_TONE_MAPPED) != 0U) why = QCOM_CAM_TONE_WHY_SWITCH;
    else if (!qcom_cam_ipe_linear_supported(hw->tp10_layout.width, hw->tp10_layout.height, target->width,
                                            target->height, still_fmt)) why = QCOM_CAM_TONE_WHY_SIZE;
    const int linear = (why == QCOM_CAM_TONE_WHY_LINEAR) ? 1 : 0;
    const int anr_off = (linear && (target->tone & QCOM_CAM_STILL_TONE_NR_OFF) != 0U &&
                         (__atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE) & QCOM_CAM_IQ_STILL_ANR) == 0U) ? 1 : 0;
    if (linear) {
        iqp.linear     = 1U;
        iqp.color_std  = QCOM_CAM_CST_BT601_FULL; /* NRFV4 0x79590 decodes every format as full range */
        iqp.ltm_enable = 0U;
        iqp.asf_enable = 0U;
        iqp.anr_enable = anr_off ? 0U : 1U;
    }
    iqp.ica_enable      = 0U; /* Matches R22 IQ +0x00b0=0 and R26 ARR IC1=SKIP (0xFF) */
    iqp.ica_rotation_en = (wcfg.roll_deg == 90U || wcfg.roll_deg == 270U) ? 1U : 0U;
    iqp.ica_grid_geom   = wcfg.grid_geometry;
    iqp.ltm_stats_16x12 = s->last_stats.valid ? s->last_stats.ltm_luma_16x12 : NULL;
    memcpy(iqp.ccm_rgb_q10, s->awb.ccm_q10, sizeof(iqp.ccm_rgb_q10));

    QcomCamIpeCompiledIq compiled;
    qcom_cam_ipe_compile_iq(&iqp, &compiled);
    if (hw->bufs.lut_va && hw->bufs.lut_bytes >= QCOM_CAM_LUT_SLAB_BYTES) {
        memcpy(hw->bufs.lut_va + (QCOM_CAM_LUT_OFF_LTM_LA / 4U), compiled.ltm_la_curve, sizeof(compiled.ltm_la_curve));
    }

    /* Omit LTM20 (0x15508) / Gamma15 (0x14E08) OP_DMI uploads from PreLtm (type=0x48):
     * live PR #83 dbg=0x200000 proved emitting them in PreLtm triggers CDMPrivate.c:156,
     * and golden hal3_dump PKT #2 PreLtm[0] (type=0x48) contains REG_CONT only! */
    static const uint32_t kGoldenPreLtm0[96] QCOM_CAM_RO_DATA = {
        0x03000030U, 0x00010268U, 0x80808000U, 0x80808080U, 0x80808080U, 0x80808080U, 0x80808080U, 0x80808080U,
        0x80808080U, 0x80808080U, 0x00000080U, 0x00021021U, 0x00000204U, 0x20820820U, 0x20820820U, 0x20820820U,
        0x20820820U, 0x20820820U, 0x22016466U, 0x08070effU, 0x14cd463bU, 0x00000000U, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000200U, 0x00290200U, 0x005c01e0U, 0x00a401c0U, 0x01710180U, 0x028f0140U, 0x00000000U,
        0x057e000aU, 0x0472000bU, 0x0581000bU, 0x046c000cU, 0x053a000cU, 0x3c403d30U, 0x0015f900U, 0x00002e08U,
        0x00020000U, 0x00021020U, 0x03000008U, 0x00010330U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x03000008U, 0x00010370U, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x03000004U, 0x00010a68U,
        0xf0000000U, 0x0000000aU, 0x0a000000U, 0x0a000000U, 0x03000012U, 0x00011068U, 0x1e9e0400U, 0x00001d22U,
        0x00000000U, 0x00000000U, 0x00000000U, 0xfffc0000U, 0x071e0400U, 0x00000000U, 0x00000000U, 0x40000000U,
        0x00000000U, 0xfffc0000U, 0x00000400U, 0x000005a1U, 0x00000000U, 0x40000000U, 0x00000000U, 0xfffc0000U,
    };
    static const uint32_t kGoldenPostLtm0[177] QCOM_CAM_RO_DATA = {
        0x03000013U, 0x00011468U, 0x00000001U, 0x00000000U, 0x00000000U, 0x00000000U, 0x000007ffU, 0x000007ffU,
        0x00000001U, 0x00000001U, 0x00000010U, 0x0000003aU, 0x00000099U, 0x00000000U, 0x000007ffU, 0x000007ffU,
        0x000007ffU, 0x00000001U, 0x00000001U, 0x00000001U, 0x00000000U, 0x03000001U, 0x000114c0U, 0x00000001U,
        0x03000001U, 0x000114e0U, 0x00000000U, 0x03000001U, 0x00015760U, 0x00000001U, 0x0300000aU, 0x00015768U,
        0x0fab00a9U, 0x00000fa7U, 0x00df0ff5U, 0x0000001cU, 0x0ff70fe3U, 0x000000bdU, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x0300000aU, 0x00015794U, 0x00000080U, 0x00000000U, 0x00800000U, 0x00000000U,
        0x00000000U, 0x00000080U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x03000009U, 0x00011668U,
        0x00000000U, 0x0096004dU, 0x0000001dU, 0x00800080U, 0x0fa90fa9U, 0x00800080U, 0x0fd70fd7U, 0x10000000U,
        0x10000000U, 0x03000002U, 0x00011c68U, 0x7f8061f4U, 0x7f800000U, 0x03000002U, 0x00011c74U, 0x0000b480U,
        0x00005555U, 0x0300000aU, 0x00011c7cU, 0x00000000U, 0x03ff0000U, 0x03e703feU, 0x035303aaU, 0x07b0074cU,
        0x00080004U, 0x0010000cU, 0x00180010U, 0x00240020U, 0x00400030U, 0x03000006U, 0x00011cb0U, 0x00fc00ffU,
        0x00f000faU, 0x00dc01e8U, 0x00100004U, 0x00400018U, 0x00900060U, 0x03000006U, 0x00011cd4U, 0x3d303c40U,
        0x00000465U, 0x00000697U, 0x000008caU, 0x00002e08U, 0x0015f900U, 0x03000012U, 0x00011cecU, 0x00000100U,
        0x00000100U, 0x00000100U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000002U, 0x00000002U, 0x00000002U,
        0x00000100U, 0x00000100U, 0x00000100U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000002U, 0x00000002U,
        0x00000002U, 0x03000002U, 0x00011d34U, 0x00300000U, 0x08000800U, 0x03000003U, 0x00011d3cU, 0x01a36680U,
        0x401c1ce6U, 0x0d404080U, 0x0300000cU, 0x00011d48U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x03000001U, 0x00011d80U, 0x70808080U, 0x03000003U, 0x00011d84U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x03000003U, 0x00011d90U, 0x0080003fU, 0x00200020U, 0x00000004U, 0x03000008U, 0x00011da0U, 0x00000000U,
        0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x03000008U,
        0x00011dc8U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
        0x00000000U,
    };
    /* Official Xiaomi 13 R21/R22/R24/R25/R26/R28 3-pass CDMProgramArray & BLs — zero double
     * standard between replay and production! Populate real 10-bit Gamma15 (G/B/R) and 14-bit
     * UVGamma101 (0x01010e08, 512 B) in Pst2 at distinct DMI slab offsets so Y and Cb/Cr are
     * never zeroed. Pst4 (0x11408) stays SKIP until its raw curve payload is dumped from TWRP. */
    (void)kGoldenPreLtm0;
    (void)kGoldenPostLtm0;
    uint8_t *bl_va = hw->bufs.icp_work_va + off_cdm_iq;
    const uint32_t dmi_slot_off = QCOM_CAM_ICPW_OFF_IPE_DMI + if_slot * QCOM_CAM_ICPW_IPE_DMI_STRIDE;
    uint8_t *dmi_va = hw->bufs.icp_work_va + dmi_slot_off;
    const uint32_t bl_iova = hw->bufs.icp_work_iova + off_cdm_iq;
    const uint32_t dmi_iova = hw->bufs.icp_work_iova + dmi_slot_off;
    uint8_t *arr_base_va = hw->bufs.icp_work_va + off_arr_iq;
    pipe_zero(dmi_va, 0x4000U);
    pipe_zero(bl_va, 0x2C00U);

    {
        uint16_t knots[257];
        const QcomCamTransfer transfer = (QcomCamTransfer)s->isp_cfg.color.transfer;
        if (linear) {
            qcom_cam_ipe_tone_knots(s->sensor_id, hw->ife_gamma, curve, knots);
        } else if (transfer != QCOM_CAM_TRANSFER_SDR ||
            (__atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE) & QCOM_CAM_IQ_GAMMA10) != 0U) {
            qcom_cam_isp_gamma_knots(s->sensor_id, transfer, s->ae.lux_idx, knots);
        } else {
            const uint8_t *g257 = qcom_cam_isp_sensor_gamma_lut(s->sensor_id);
            for (uint32_t i = 0U; i < 257U; i++) {
                const uint32_t g = g257 ? (uint32_t)g257[i] : ((i < 256U) ? i : 255U);
                knots[i] = (uint16_t)((g * 1023U + 127U) / 255U);
            }
        }
        uint32_t *gam_g = (uint32_t *)(void *)(dmi_va + 0x0000U);
        uint32_t *gam_b = (uint32_t *)(void *)(dmi_va + 0x0400U);
        uint32_t *gam_r = (uint32_t *)(void *)(dmi_va + 0x0800U);
        qcom_cam_ipe_pack_gamma15(knots, 10U, gam_g);
        memcpy(gam_b, gam_g, 0x0400U);
        memcpy(gam_r, gam_g, 0x0400U);
        uint32_t *uvg = (uint32_t *)(void *)(dmi_va + 0x0C00U);
        qcom_cam_ipe_pack_uvgamma101_lut(uvg);
    }

    /* ANR141 and ASF351 settings of this sensor at the current total gain */
    uint32_t lnr_scale[2] = { 0U, 0U };
    const uint32_t iqf       = __atomic_load_n(&p->dbg_iq, __ATOMIC_ACQUIRE);
    const uint32_t gain_node = qcom_cam_iq_gain_node((uint32_t)(((uint64_t)iqp.analog_gain_q8 *
                                   (s->ae.cur_isp_dgain_q8 ? s->ae.cur_isp_dgain_q8 : 256U)) >> 8));

    memcpy(bl_va + 0x0000U, kFuxiIpePre0,  sizeof(kFuxiIpePre0));
    memcpy(bl_va + 0x0200U, kFuxiIpePre2,  sizeof(kFuxiIpePre2));
    memcpy(bl_va + 0x0400U, kFuxiIpePst0,  sizeof(kFuxiIpePst0));
    {
        /* The captured block carries the matrices of its own scene and of BT.601 full range; put in the ones for this
         * sensor, light and output colour space. */
        uint32_t *pst0 = (uint32_t *)(void *)(bl_va + 0x0400U);
        const uint32_t cct = s->awb.cct_k ? s->awb.cct_k : 5000U;
        int16_t m13[9] = { 8192, 0, 0, 0, 8192, 0, 0, 0, 8192 };
        if (!linear) {
            qcom_cam_isp_ccm_q13(s->sensor_id, (QcomCamGamut)s->isp_cfg.color.gamut, s->ae.lux_idx, cct, m13);
            qcom_cam_isp_cv12_regs(s->sensor_id, (QcomCamYcc)s->isp_cfg.color.ycc, s->ae.lux_idx, cct,
                                   &pst0[QCOM_CAM_IPE_PST0_CV12_WORD + 2U]);
        } else {
            qcom_cam_ipe_tone_cv12(curve, &pst0[QCOM_CAM_IPE_PST0_CV12_WORD + 2U]);
        }
        qcom_cam_ipe_pack_cc141_q7(m13, &pst0[QCOM_CAM_IPE_PST0_CC141_WORD + 2U]);
    }
    memcpy(bl_va + 0x0A00U, kFuxiIpePst2,  sizeof(kFuxiIpePst2));
    memcpy(bl_va + 0x0C00U, kFuxiIpePst4,  sizeof(kFuxiIpePst4));
    memcpy(bl_va + 0x0E00U, kFuxiIpeAnrF,  sizeof(kFuxiIpeAnrF));
    memcpy(bl_va + 0x1400U, kFuxiIpeAnr4,  sizeof(kFuxiIpeAnr4));
    memcpy(bl_va + 0x1A00U, kFuxiIpeAnr16, sizeof(kFuxiIpeAnr16));
    memcpy(bl_va + 0x2000U, kFuxiIpeLtmF,  sizeof(kFuxiIpeLtmF));
    memcpy(bl_va + 0x2200U, kFuxiIpeLtm4,  sizeof(kFuxiIpeLtm4));
    memcpy(bl_va + 0x2400U, kFuxiIpeLtm16, sizeof(kFuxiIpeLtm16));
    if ((iqf & QCOM_CAM_IQ_ANR) != 0U) {
        /* Unpacked in the ASF LUT area, which is written further below */
        uint32_t *anr = (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_ASF);
        if (qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_ANR_REGS, gain_node, anr,
                                 3U * QCOM_CAM_IPE_ANR_REGS_WORDS) != 0U) {
            for (uint32_t k = 0U; k < 3U; k++) {
                memcpy(bl_va + 0x0E00U + k * 0x0600U, &anr[k * QCOM_CAM_IPE_ANR_REGS_WORDS], sizeof(kFuxiIpeAnrF));
            }
        }
    }
    uint32_t *asf = (uint32_t *)(void *)(bl_va + 0x0400U + sizeof(kFuxiIpePst0)) - QCOM_CAM_IPE_ASF_REGS_WORDS;
    if ((iqf & QCOM_CAM_IQ_ASF) != 0U) {
        (void)qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_ASF_REGS, gain_node, asf, QCOM_CAM_IPE_ASF_REGS_WORDS);
    }
    if ((iqf & QCOM_CAM_IQ_ASF_GEOMETRY) != 0U) {
        qcom_cam_ipe_asf_geometry(s->sensor_id, pass_w, pass_h, asf);
    }
    if ((iqf & QCOM_CAM_IQ_LNR_GEOMETRY) != 0U) {
        (void)qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_LNR, gain_node, lnr_scale, 2U);
    }
    /* Append mandatory IPEUVGamma101 (0x01010e08, 512 B) OP_DMI to Pst2 (type=0x12). */
    uint32_t *pst2_w = (uint32_t *)(void *)(bl_va + 0x0A00U);
    pst2_w[1]  = dmi_iova + 0x0000U; /* Gamma15 G */
    pst2_w[4]  = dmi_iova + 0x0400U; /* Gamma15 B */
    pst2_w[7]  = dmi_iova + 0x0800U; /* Gamma15 R */
    pst2_w[9]  = 0x012101FFU;
    pst2_w[10] = dmi_iova + 0x0C00U; /* UVGamma101 (128 x u32, 14-bit) */
    pst2_w[11] = 0x01010E08U;
    const uint32_t pst2_bytes = (uint32_t)sizeof(kFuxiIpePst2) + 12U;
    /* Relocate OP_DMI source pointers in Pre2/Pst4 to distinct CB_ICP-mapped dmi_iova slots */
    for (uint32_t pass_i = 0U; pass_i < 2U; pass_i++) {
        static const uint32_t kDmiOff[2] QCOM_CAM_RO_DATA = { 0x0200U, 0x0C00U };
        static const uint32_t kDmiWords[2] QCOM_CAM_RO_DATA = { 30U, 66U };
        uint32_t *dw = (uint32_t *)(void *)(bl_va + kDmiOff[pass_i]);
        uint32_t rel_off = QCOM_CAM_IPE_DMI_OFF_2DLUT;
        for (uint32_t k = 0U; k + 2U < kDmiWords[pass_i]; k += 3U) {
            if ((dw[k] & 0xFF000000U) == 0x01000000U) {
                const uint32_t dlen = (dw[k] & 0xFFFFU) + 1U;
                if (rel_off + dlen <= 0x4000U) {
                    dw[k + 1U] = dmi_iova + rel_off;
                    rel_off += (dlen + 0x3U) & ~0x3U;
                } else {
                    dw[k + 1U] = dmi_iova + 0x1000U;
                }
            }
        }
    }
    /* LUT programs of the official arrays: LTM (0x11), ANR (0x24), 2D LUT (0x13) and ASF (0x14) */
    static const uint8_t kAsfSel[13] QCOM_CAM_RO_DATA = { 1U, 2U, 3U, 4U, 5U, 6U, 9U, 10U, 11U, 12U, 13U, 14U, 15U };
    static const uint16_t kAsfLen[13] QCOM_CAM_RO_DATA = {
        1024U, 1024U, 1024U, 1024U, 1024U, 1024U, 68U, 1024U, 1024U, 128U, 32U, 128U, 32U
    };
    static const uint16_t kLtmLen[7] QCOM_CAM_RO_DATA = { 96U, 256U, 256U, 512U, 256U, 64U, 64U };
    const uint32_t lux_node = qcom_cam_ipe_iq_lux_node(s->ae.lux_idx);
    uint32_t n_ltm = 1U, n_anr = anr_off ? 0U : 1U, /* 0 as in the official frames without noise reduction */
             n_pst = 3U, t_2dlut = QCOM_CAM_ICP_PROG_SKIP;
    #define PIPE_DMI(bl, i, reg, sel, off, len) do { \
        uint32_t *_w = (uint32_t *)(void *)(bl_va + (bl)) + (i) * 3U; \
        _w[0] = 0x01210000U | ((uint32_t)(len) - 1U); \
        _w[1] = dmi_iova + (off); \
        _w[2] = ((uint32_t)(sel) << 24) | (reg); \
    } while (0)
    if ((iqf & QCOM_CAM_IQ_LTM_LUT) != 0U && !linear &&
        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_LTM_LUT, lux_node,
                             (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_LTM),
                             3U * QCOM_CAM_IPE_LTM_LUT_BYTES / 4U) != 0U) {
        for (uint32_t k = 0U; k < 3U; k++) {
            uint32_t off = QCOM_CAM_IPE_DMI_OFF_LTM + k * QCOM_CAM_IPE_LTM_LUT_BYTES;
            uint8_t *lut3 = dmi_va + off + kLtmLen[0] + kLtmLen[1];
            qcom_cam_isp_ltm_gain_luts(s->sensor_id, lux_node, s->ae.adrc_q8 ? s->ae.adrc_q8 : 256U,
                                       (uint32_t *)(void *)lut3, (uint32_t *)(void *)(lut3 + kLtmLen[2]));
            for (uint32_t i = 0U; i < 7U; i++) {
                PIPE_DMI(0x2100U + k * 0x0200U, i, QCOM_CAM_IPE_LTM20_DMI, i + 1U, off, kLtmLen[i]);
                off += kLtmLen[i];
            }
        }
        n_ltm = 2U;
    }
    if ((iqf & QCOM_CAM_IQ_ANR) != 0U && !anr_off &&
        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_ANR_LUT, gain_node,
                             (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_ANR),
                             3U * QCOM_CAM_IPE_ANR_LUT_BYTES / 4U) != 0U) {
        for (uint32_t k = 0U; k < 3U; k++) {
            uint32_t off = QCOM_CAM_IPE_DMI_OFF_ANR + k * QCOM_CAM_IPE_ANR_LUT_BYTES;
            for (uint32_t i = 0U; i < 6U; i++) {
                const uint32_t len = ((i & 1U) != 0U) ? 32U : 128U;
                PIPE_DMI(0x2180U + k * 0x0200U, i, 0x4808U, i + 1U, off, len);
                off += len;
            }
        }
        n_anr = 2U;
    }
    if ((iqf & QCOM_CAM_IQ_2DLUT) != 0U && !linear &&
        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_2DLUT,
                             qcom_cam_ipe_iq_2dlut_node(s->ae.lux_idx, s->awb.cct_k ? s->awb.cct_k : 5000U),
                             (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_2DLUT),
                             QCOM_CAM_IPE_2DLUT_BYTES / 4U) != 0U) {
        t_2dlut = 0x13U;
    }
    if ((iqf & QCOM_CAM_IQ_ASF) != 0U && !linear &&
        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_ASF_LUT, gain_node,
                             (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_ASF),
                             QCOM_CAM_IPE_ASF_LUT_BYTES / 4U) != 0U) {
        uint32_t off = QCOM_CAM_IPE_DMI_OFF_ASF;
        for (uint32_t i = 0U; i < 13U; i++) {
            PIPE_DMI(0x0B00U, i, 0x11C08U, kAsfSel[i], off, kAsfLen[i]);
            off += kAsfLen[i];
        }
        n_pst = 4U;
    }
    /* HNR: registers in front of the generic program of PreLtm, LUTs as program 0x16. Its stripes are wider, so the
     * stored splits of enlarged and linear still frames stay without it. */
    uint32_t hnr_regs[QCOM_CAM_IPE_HNR_REGS_WORDS];
    const int hnr_on = ((iqf & QCOM_CAM_IQ_HNR) != 0U && !linear && !enlarge && !min_iq &&
                        (dbgf_ipe & QCOM_CAM_DBG_IPE_4PASS) == 0U &&
                        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_HNR_REGS, gain_node, hnr_regs,
                                             QCOM_CAM_IPE_HNR_REGS_WORDS) != 0U &&
                        qcom_cam_ipe_iq_copy(s->sensor_id, QCOM_CAM_IPE_IQ_HNR_LUT, gain_node,
                                             (uint32_t *)(void *)(dmi_va + QCOM_CAM_IPE_DMI_OFF_HNR),
                                             QCOM_CAM_IPE_HNR_LUT_BYTES / 4U) != 0U) ? 1 : 0;
    if (hnr_on) {
        static const uint8_t kHnrLen[10] QCOM_CAM_RO_DATA = { 132U, 68U, 68U, 68U, 68U, 68U, 128U, 32U, 128U, 32U };
        uint32_t off = QCOM_CAM_IPE_DMI_OFF_HNR;
        for (uint32_t i = 0U; i < 10U; i++) {
            PIPE_DMI(0x0180U, i, 0x10208U, i + 1U, off, kHnrLen[i]);
            off += kHnrLen[i];
        }
    }
    #undef PIPE_DMI
    /* Write CDMProgramArray entries via typed 24-byte QcomCamIcpCdmProgram (DIE 0x257c4)!
     * NOTE: Prior idx*3U wrote 12 B stride (corrupting half-structs and leaving programType=0,
     * which caused BLPAC:Unsupported programType skipped spam and Exception 13 @ PC 0x58863). */
    #define PIPE_SET_CDM_PROG(arr_off, nprog, idx, base_iova, byte_len, ptype) do { \
        QcomCamIcpCdmProgramArray *_pa = (QcomCamIcpCdmProgramArray *)(void *)(arr_base_va + (arr_off)); \
        _pa->allocator = 0U; \
        _pa->numPrograms = (nprog); \
        _pa->programs[(idx)].base = (base_iova); \
        _pa->programs[(idx)].lenAndReserved = QCOM_CAM_ICP_CDM_PACK_LEN(byte_len); \
        _pa->programs[(idx)].programType = (ptype); \
        _pa->programs[(idx)].uID = 0U; \
        _pa->programs[(idx)].hasSingleReg = 0U; \
        _pa->programs[(idx)].bufferAllocatedInternally = 0U; \
    } while (0)
    const uint32_t ltm_prog = linear ? QCOM_CAM_ICP_PROG_SKIP : QCOM_CAM_ICP_PROG_GENERIC;
    const uint32_t anr_prog = anr_off ? QCOM_CAM_ICP_PROG_SKIP : 0x42U;
    PIPE_SET_CDM_PROG(0x0100U, 2U, 0U, bl_iova + 0x0000U,
                      (uint32_t)(sizeof(kFuxiIpePre0) + (hnr_on ? sizeof(hnr_regs) : 0U)), QCOM_CAM_ICP_PROG_GENERIC);
    if (hnr_on) {
        PIPE_SET_CDM_PROG(0x0100U, 2U, 1U, bl_iova + 0x0180U, 10U * 12U, QCOM_CAM_ICP_PROG_IPE_HNR_LUT);
    } else {
        PIPE_SET_CDM_PROG(0x0100U, 2U, 1U, bl_iova + 0x0200U, (uint32_t)sizeof(kFuxiIpePre2), QCOM_CAM_ICP_PROG_SKIP);
    }
    PIPE_SET_CDM_PROG(0x0198U, n_pst, 0U, bl_iova + 0x0400U, (uint32_t)sizeof(kFuxiIpePst0),   QCOM_CAM_ICP_PROG_GENERIC);
    PIPE_SET_CDM_PROG(0x0198U, n_pst, 1U, bl_iova + 0x0A00U, pst2_bytes,
                      (dbgf2 & QCOM_CAM_DBG2_SKIP_PST24) ? QCOM_CAM_ICP_PROG_SKIP : 0x12U);
    PIPE_SET_CDM_PROG(0x0198U, n_pst, 2U, bl_iova + 0x0C00U, (uint32_t)sizeof(kFuxiIpePst4), t_2dlut);
    if (n_pst > 3U) {
        PIPE_SET_CDM_PROG(0x0198U, n_pst, 3U, bl_iova + 0x0B00U, 13U * 12U, QCOM_CAM_ICP_PROG_IPE_ASF_LUT);
    }
    PIPE_SET_CDM_PROG(0x0330U, 1U, 0U, hw->bufs.icp_work_iova + off_cdm_ica, (uint32_t)qcom_cam_cdm_buf_bytes(&ica_cbuf), QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0350U, 1U, 0U, bl_iova + 0x2600U, 0x24U,  QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0370U, 1U, 0U, bl_iova + 0x2600U, 0x120U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x03C0U, 1U, 0U, bl_iova + 0x2600U, 0x120U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0410U, 1U, 0U, bl_iova + 0x2600U, 0x120U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0A80U, n_ltm, 0U, bl_iova + 0x2000U, (uint32_t)sizeof(kFuxiIpeLtmF),   ltm_prog);
    PIPE_SET_CDM_PROG(0x0AB8U, n_ltm, 0U, bl_iova + 0x2200U, (uint32_t)sizeof(kFuxiIpeLtm4),   ltm_prog);
    PIPE_SET_CDM_PROG(0x0AF0U, n_ltm, 0U, bl_iova + 0x2400U, (uint32_t)sizeof(kFuxiIpeLtm16),  ltm_prog);
    PIPE_SET_CDM_PROG(0x0B28U, 1U, 0U, bl_iova + 0x2600U, 0xE8U,  QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0D48U, n_anr, 0U, bl_iova + 0x0E00U, (uint32_t)sizeof(kFuxiIpeAnrF),   anr_prog);
    PIPE_SET_CDM_PROG(0x0D80U, n_anr, 0U, bl_iova + 0x1400U, (uint32_t)sizeof(kFuxiIpeAnr4),   anr_prog);
    PIPE_SET_CDM_PROG(0x0DB8U, n_anr, 0U, bl_iova + 0x1A00U, (uint32_t)sizeof(kFuxiIpeAnr16),  anr_prog);
    PIPE_SET_CDM_PROG(0x0DF0U, anr_off ? 0U : 1U, 0U, bl_iova + 0x2600U, 0x5DCU, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0E28U, 1U, 0U, bl_iova + 0x2600U, 0x234U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0E60U, 1U, 0U, bl_iova + 0x2600U, 0x234U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0E98U, 1U, 0U, bl_iova + 0x2600U, 0x234U, QCOM_CAM_ICP_PROG_SKIP);
    PIPE_SET_CDM_PROG(0x0ED0U, 1U, 0U, bl_iova + 0x2600U, 0x234U, QCOM_CAM_ICP_PROG_SKIP);
    for (uint32_t k = 0U; k < 3U; k++) {
        if (n_ltm > 1U) {
            PIPE_SET_CDM_PROG(0x0A80U + k * 0x38U, n_ltm, 1U, bl_iova + 0x2100U + k * 0x0200U, 7U * 12U,
                              QCOM_CAM_ICP_PROG_IPE_LTM_LUT);
        }
        if (n_anr > 1U) {
            PIPE_SET_CDM_PROG(0x0D48U + k * 0x38U, n_anr, 1U, bl_iova + 0x2180U + k * 0x0200U, 6U * 12U,
                              QCOM_CAM_ICP_PROG_IPE_ANR_LUT);
        }
    }
    #undef PIPE_SET_CDM_PROG

    /* 3. Build Multi-Output IPE Config, IQ Blob, Striping Blob, and FrameProcess Packet */
    QcomCamIpeMultiOutCfg mo;
    pipeline_build_ipe_multi_out(s, hw, tp10_slot, use_bps_tp10, target, &mo);
    if (offline) {
        mo.scratch_iova  = (uint32_t)hw->bufs.tnr_iova[0];
        mo.scratch_bytes = hw->bufs.tnr_slot_bytes;
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_NO_TNR) != 0U) {
        mo.tnr_enable = 0U;
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_NO_EIS_MARG) != 0U) {
        mo.eis_margin_x = 0U;
        mo.eis_margin_y = 0U;
    }

    QcomCamIpeIqSettingsBlob *iq_blob = (QcomCamIpeIqSettingsBlob *)(void *)(hw->bufs.icp_work_va + off_iq);
    (void)qcom_cam_ipe_build_iq_blob(&iqp, &mo, iq_blob);
    if (lnr_scale[0] != 0U) {
        qcom_cam_ipe_iq_blob_lnr(pass_w, pass_h, lnr_scale[0], lnr_scale[1], iq_blob);
    }
    if ((iqf & QCOM_CAM_IQ_ANR) != 0U) qcom_cam_ipe_iq_blob_anr_bypass(s->sensor_id, iq_blob);
    if (hnr_on) {
        qcom_cam_ipe_hnr_setup(pass_w, pass_h, hnr_regs, iq_blob);
        memcpy(bl_va, hnr_regs, sizeof(hnr_regs));
        memcpy(bl_va + sizeof(hnr_regs), kFuxiIpePre0, sizeof(kFuxiIpePre0));
    }
    if ((iqf & QCOM_CAM_IQ_CS_MAIN_ONLY) != 0U && s->sensor_id != QCOM_CAM_REAR_MAIN) {
        iq_blob->words[0x0CC4U / 4U] = 0U; /* chroma suppression (0x11868) */
        iq_blob->words[0x0CC8U / 4U] = 0U; /* skin enhancement (0x11a68) */
    }
    if ((dbgf2 & QCOM_CAM_DBG2_NO_ICA_EN) != 0U) {
        iq_blob->words[0x0034U / 4U] = 0U;
        iq_blob->words[0x0044U / 4U] = 0U;
        iq_blob->words[0x00B0U / 4U] = 0U;
        iq_blob->words[0x0280U / 4U] = 0U;
        iq_blob->words[0x0290U / 4U] = 0U;
    }

    QcomCamStripingCfg scfg;
    pipe_zero(&scfg, sizeof(scfg));
    scfg.in_width        = mo.input_full.width;
    scfg.in_height       = mo.input_full.height;
    scfg.out_width       = pass_w;
    scfg.out_height      = pass_h;
    scfg.disp_width      = mo.disp_out.width;
    scfg.disp_height     = mo.disp_out.height;
    scfg.video_width     = mo.video_out.width;
    scfg.video_height    = mo.video_out.height;
    scfg.out_format      = mo.disp_out.enabled ? mo.disp_out.format : QCOM_CAM_ICP_FMT_LINEAR_NV12;
    scfg.video_format    = mo.video_out.enabled ? mo.video_out.format : 0U;
    scfg.app_width       = mo.app_out.width;
    scfg.app_height      = mo.app_out.height;
    /* Official Xiaomi 13 Titan 780 topology: 3-pass (DS16 -> DS4 -> FULL) across all 4 cameras (R23/R26/R27). */
    scfg.num_passes      = (dbgf_ipe & QCOM_CAM_DBG_IPE_4PASS) ? 4U : 3U;
    scfg.ica_rotation_en = iqp.ica_rotation_en;
    scfg.lightweight_ipe = (m->max_fps >= 60U) ? 1U : 0U;
    scfg.ubwc_output     = 0U;
    scfg.lnr_scale[0]    = lnr_scale[0];
    scfg.lnr_scale[1]    = lnr_scale[1];
    scfg.radius_by_size  = ((iqf & QCOM_CAM_IQ_ASF_GEOMETRY) != 0U) ? 1U : 0U;
    scfg.linear          = linear ? 1U : 0U;
    scfg.anr_off         = anr_off ? 1U : 0U;
    scfg.hnr             = hnr_on ? 1U : 0U;
    uint32_t stripe_bytes = 0U, full_stripes = 0U;
    if (qcom_cam_ipe_build_striping_blob(&scfg,
                                         hw->bufs.icp_work_va + off_stripe,
                                         QCOM_CAM_ICPW_CAP_IPE_STRIPE,
                                         &stripe_bytes, &full_stripes) != 0) {
        return -4;
    }
    if (enlarge) {
        /* ica1Parameters.zoomWindow: the part of the input the surface shows, ispConfig.zoom.outCrop[0][display] */
        const QcomCamIpeStripingOutMultiFrame *mf =
            (const QcomCamIpeStripingOutMultiFrame *)(const void *)(hw->bufs.icp_work_va + off_stripe);
        const uint32_t *crop = (const uint32_t *)(const void *)(mf->ispConfig + 0x12CU);
        for (uint32_t k = 0U; k < 6U; k++) iq_blob->words[k] = crop[k];
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_OLD_MNDS) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            QcomCamIpeStripingOutPass *pp = &mf->frame.passes[pi];
            pipe_zero(pp->mndsPass, sizeof(pp->mndsPass));
            if (pi == 0U && pass_h > 0U && target->height > 0U) {
                const uint32_t dh = target->height, dhc = (dh > 1U) ? (dh >> 1) : 1U, phc = (pass_h > 1U) ? (pass_h >> 1) : 1U;
                QcomCamStripingMnds1d *m1 = &pp->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y], *m2 = &pp->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C];
                m1->cropParams.enable = 1; m1->cropParams.lastOut = (int16_t)(dh - 1U);
                m1->phase_step = (uint32_t)(((uint64_t)pass_h << 21) / dh);
                m1->en = (pass_h != dh) ? 1U : 0U; m1->input_l = (uint16_t)pass_h; m1->output_l = (uint16_t)dh; m1->interp_reso = 3U;
                m2->cropParams.enable = 1; m2->cropParams.lastOut = (int16_t)(dhc - 1U);
                m2->phase_step = (uint32_t)(((uint64_t)phc << 21) / dhc);
                m2->en = (phc != dhc) ? 1U : 0U; m2->input_l = (uint16_t)phc; m2->output_l = (uint16_t)dhc; m2->interp_reso = 3U;
            }
            QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(void *)((uint8_t *)pp + pp->stripesArrayOffset);
            for (uint32_t si = 0U; si < pp->numStripes; si++) {
                pipe_zero(s_arr[si].mndsStripe, sizeof(s_arr[si].mndsStripe));
                if (pi == 0U && pass_w > 0U && target->width > 0U) {
                    const uint32_t s0 = s_arr[si].pixelRange[20][0], s1 = (uint32_t)s_arr[si].pixelRange[20][1] + 1U;
                    const uint32_t inf = s_arr[si].pixelRange[0][0];
                    const uint32_t dlen = (s1 > s0) ? (s1 - s0) : 1U;
                    const uint32_t dlenc = (dlen > 1U) ? (dlen >> 1) : 1U;
                    const uint32_t pwc = (pass_w > 1U) ? (pass_w >> 1) : 1U;
                    const uint32_t dwc = (target->width > 1U) ? (target->width >> 1) : 1U;
                    QcomCamStripingMnds1d *m1 = &s_arr[si].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_DISP_Y], *m2 = &s_arr[si].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_DISP_C];
                    m1->cropParams.enable = 1; m1->cropParams.firstOut = (int16_t)s0; m1->cropParams.lastOut = (int16_t)(s1 - 1U);
                    m1->phase_step = (uint32_t)(((uint64_t)pass_w << 21) / target->width);
                    m1->en = (pass_w != target->width) ? 1U : 0U; m1->input_l = (uint16_t)pass_w; m1->output_l = (uint16_t)dlen;
                    m1->pixel_offset = (uint16_t)inf; m1->overlap = (uint16_t)((s0 >= inf) ? (s0 - inf) : 0U); m1->interp_reso = 3U;
                    m2->cropParams.enable = 1; m2->cropParams.firstOut = (int16_t)(s0 >> 1); m2->cropParams.lastOut = (int16_t)((s0 >> 1) + dlenc - 1U);
                    m2->phase_step = (uint32_t)(((uint64_t)pwc << 21) / dwc);
                    m2->en = (pwc != dwc) ? 1U : 0U; m2->input_l = (uint16_t)pwc; m2->output_l = (uint16_t)dlenc;
                    m2->pixel_offset = (uint16_t)(inf >> 1); m2->overlap = (uint16_t)(m1->overlap >> 1); m2->interp_reso = 3U;
                }
            }
        }
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_NO_CROPPASS) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            pipe_zero(mf->frame.passes[pi].cropPass, sizeof(mf->frame.passes[pi].cropPass));
        }
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_EN_CROPSTRIPE) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            QcomCamIpeStripingOutPass *pp = &mf->frame.passes[pi];
            QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(void *)((uint8_t *)pp + pp->stripesArrayOffset);
            for (uint32_t si = 0U; si < pp->numStripes; si++) {
                const uint16_t inf = s_arr[si].pixelRange[0][0];
                const uint16_t outf = s_arr[si].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0];
                const uint16_t outl = s_arr[si].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1];
                const uint16_t lov = (outf >= inf) ? (uint16_t)(outf - inf) : 0U;
                s_arr[si].cropStripe[0].enable = 1;
                s_arr[si].cropStripe[0].firstOut = (int16_t)lov;
                s_arr[si].cropStripe[0].lastOut  = (int16_t)(lov + (outl - outf));
            }
        }
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_SWAP_DV) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            QcomCamIpeStripingOutPass *pp = &mf->frame.passes[pi];
            const uint16_t t0 = pp->lineRange[20][0], t1 = pp->lineRange[20][1];
            pp->lineRange[20][0] = pp->lineRange[21][0]; pp->lineRange[20][1] = pp->lineRange[21][1];
            pp->lineRange[21][0] = t0; pp->lineRange[21][1] = t1;
            QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(void *)((uint8_t *)pp + pp->stripesArrayOffset);
            for (uint32_t si = 0U; si < pp->numStripes; si++) {
                const uint16_t p0 = s_arr[si].pixelRange[20][0], p1 = s_arr[si].pixelRange[20][1];
                s_arr[si].pixelRange[20][0] = s_arr[si].pixelRange[21][0]; s_arr[si].pixelRange[20][1] = s_arr[si].pixelRange[21][1];
                s_arr[si].pixelRange[21][0] = p0; s_arr[si].pixelRange[21][1] = p1;
            }
        }
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_GOLDEN_FMT) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        mf->recalculate = 1U;
        mf->formats[0]  = 20;
        mf->formats[1]  = 20;
        mf->formats[19] = 10;
        mf->formats[20] = 10;
        mf->formats[21] = 0;
    }

    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_RTL_STRIPES) != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        mf->recalculate = 1U;
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            QcomCamIpeStripingOutPass *pp = &mf->frame.passes[pi];
            const uint32_t ns = pp->numStripes;
            pp->right_stripe_count = 1;
            if (ns > 1U) {
                QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(void *)(
                    (uint8_t *)pp + pp->stripesArrayOffset);
                for (uint32_t a = 0U, b = ns - 1U; a < b; a++, b--) {
                    QcomCamIpeStripingOutStripe tmp = s_arr[a];
                    s_arr[a] = s_arr[b];
                    s_arr[b] = tmp;
                }
            }
        }
    }
    if (dbgf2 != 0U) {
        QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)(hw->bufs.icp_work_va + off_stripe);
        if ((dbgf2 & QCOM_CAM_DBG2_RECALC_0) != 0U) mf->recalculate = 0U;
        if ((dbgf2 & QCOM_CAM_DBG2_OLD_FMT) != 0U) {
            mf->formats[0] = 14; mf->formats[1] = 14;
            mf->formats[19] = 0; mf->formats[20] = 20; mf->formats[21] = 20;
        }
        if ((dbgf2 & QCOM_CAM_DBG2_STR_MAX_22) != 0U) {
            mf->numStripesMax = 22U;
        }
        if ((dbgf2 & QCOM_CAM_DBG2_M15_ISPCONFIG) != 0U) {
            const uint32_t w = pass_w, h = pass_h;
            const uint32_t w4 = w / 4U, h4 = h / 4U, w16 = w / 16U, h16 = h / 16U;
            const uint32_t w64 = (w + 63U) / 64U, h64 = (h + 63U) / 64U;
            uint32_t *ic = (uint32_t *)(void *)mf->ispConfig;
            ic[0x004U / 4U] = 8U; ic[0x008U / 4U] = 8U;
            ic[0x024U / 4U] = w; ic[0x028U / 4U] = h; ic[0x034U / 4U] = w; ic[0x038U / 4U] = h;
            ic[0x03CU / 4U] = w; ic[0x040U / 4U] = h; ic[0x04CU / 4U] = w; ic[0x050U / 4U] = h;
            ic[0x054U / 4U] = w << 16; ic[0x058U / 4U] = h << 16; ic[0x064U / 4U] = w << 16; ic[0x068U / 4U] = h << 16;
            ic[0x06CU / 4U] = w4 << 16; ic[0x070U / 4U] = h4 << 16; ic[0x07CU / 4U] = w4 << 16; ic[0x080U / 4U] = h4 << 16;
            ic[0x084U / 4U] = w16 << 16; ic[0x088U / 4U] = h16 << 16; ic[0x094U / 4U] = w16 << 16; ic[0x098U / 4U] = h16 << 16;
            ic[0x09CU / 4U] = w64 << 16; ic[0x0A0U / 4U] = h64 << 16; ic[0x0ACU / 4U] = w64 << 16; ic[0x0B0U / 4U] = h64 << 16;
            ic[0x270U / 4U] = 0x00200000U; ic[0x274U / 4U] = 0x00200000U; ic[0x278U / 4U] = 3U; ic[0x27CU / 4U] = 3U;
            ic[0x284U / 4U] = 0x00200000U; ic[0x288U / 4U] = 0x00200000U; ic[0x28CU / 4U] = 3U; ic[0x290U / 4U] = 3U;
        }
        for (uint32_t pi = 0U; pi < mf->frame.numPassesUsed; pi++) {
            QcomCamIpeStripingOutPass *pp = &mf->frame.passes[pi];
            if ((dbgf2 & (QCOM_CAM_DBG2_NO_MOD1D | QCOM_CAM_DBG2_ZERO_STR_ALL)) != 0U) {
                pipe_zero(pp->module1d, sizeof(pp->module1d));
            }
            if ((dbgf2 & QCOM_CAM_DBG2_NO_ZOOMWIN) != 0U) {
                pipe_zero(pp->zoomWindow, sizeof(pp->zoomWindow));
            }
            if ((dbgf2 & QCOM_CAM_DBG2_LTM_EN_1) != 0U) {
                pp->LTMDCEnable = 1; pp->LTMIPEnable = 1;
            }
            if ((dbgf2 & QCOM_CAM_DBG2_ZERO_STR_ALL) != 0U) {
                pipe_zero(pp->cropPass, sizeof(pp->cropPass));
            }
            if ((dbgf2 & QCOM_CAM_DBG2_ALL_PORTS) != 0U) {
                for (uint32_t port = 0U; port < QCOM_CAM_IPE_STRIPE_PORT_COUNT; port++) {
                    if (port == 20U || port == 21U || port == 30U) continue;
                    pp->lineRange[port][0] = 0U;
                    pp->lineRange[port][1] = (uint16_t)(pass_h - 1U);
                }
            }
            if ((dbgf2 & QCOM_CAM_DBG2_DISP_IN_M12) != 0U) {
                pp->mndsPass[1] = pp->mndsPass[3]; pp->mndsPass[2] = pp->mndsPass[4];
                pipe_zero(&pp->mndsPass[3], sizeof(QcomCamStripingMnds1d) * 2U);
                pp->cropPass[6] = pp->cropPass[8]; pp->cropPass[7] = pp->cropPass[9];
                pipe_zero(&pp->cropPass[8], sizeof(QcomCamStripingCrc1d) * 2U);
            }
            if ((dbgf2 & QCOM_CAM_DBG2_MNDS_OUT_LAST) != 0U) {
                for (uint32_t mi = 1U; mi <= 6U; mi++) {
                    if (pp->mndsPass[mi].output_l > 0U)
                        pp->mndsPass[mi].cropParams.lastOut = (int16_t)(pp->mndsPass[mi].output_l - 1U);
                }
            }
            if ((dbgf2 & QCOM_CAM_DBG2_M14_MOD1D_EXT) != 0U) {
                *(uint32_t *)(void *)(pp->module1d + 0x0F8U) = 0x00A00000U;
                *(uint32_t *)(void *)(pp->module1d + 0x0FCU) = 0x00000199U;
                *(uint32_t *)(void *)(pp->module1d + 0x110U) = 0x00020000U;
                *(uint32_t *)(void *)(pp->module1d + 0x114U) = 0x00020000U;
                *(uint32_t *)(void *)(pp->module1d + 0x118U) = 1U;
                *(uint32_t *)(void *)(pp->module1d + 0x120U) = 1U;
                *(uint32_t *)(void *)(pp->module1d + 0x164U) = pass_h - 1U;
                *(uint32_t *)(void *)(pp->module1d + 0x16CU) = 0x00010000U;
                *(uint32_t *)(void *)(pp->module1d + 0x190U) = 0x002E0008U;
                *(uint32_t *)(void *)(pp->module1d + 0x19CU) = 0x002E0008U;
                *(uint32_t *)(void *)(pp->anrPassParams + 0x04U) = (pass_h / 4U) - 1U;
                *(uint32_t *)(void *)(pp->anrPassParams + 0x08U) = pass_h - 1U;
                *(uint32_t *)(void *)(pp->anrPassParams + 0x10U) = 1U;
                *(uint32_t *)(void *)(pp->anrPassParams + 0x14U) = pass_h - 1U;
            }
            QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(void *)((uint8_t *)pp + pp->stripesArrayOffset);
            for (uint32_t si = 0U; si < pp->numStripes; si++) {
                QcomCamIpeStripingOutStripe *st = &s_arr[si];
                if ((dbgf2 & (QCOM_CAM_DBG2_NO_MOD1D | QCOM_CAM_DBG2_ZERO_STR_ALL)) != 0U) {
                    pipe_zero(st->module1d, sizeof(st->module1d));
                }
                if ((dbgf2 & (QCOM_CAM_DBG2_NO_CS89 | QCOM_CAM_DBG2_ZERO_STR_ALL)) != 0U) {
                    pipe_zero(st->cropStripe, sizeof(st->cropStripe));
                }
                if ((dbgf2 & QCOM_CAM_DBG2_NO_MNDS_STRIPE) != 0U) {
                    pipe_zero(st->mndsStripe, sizeof(st->mndsStripe));
                }
                if ((dbgf2 & QCOM_CAM_DBG2_STRIPE1_COPY) != 0U) {
                    st->stripe[1][0] = st->stripe[0][0]; st->stripe[1][1] = st->stripe[0][1];
                }
                if ((dbgf2 & QCOM_CAM_DBG2_ALL_PORTS) != 0U) {
                    const uint16_t inf = st->pixelRange[0][0], inl = st->pixelRange[0][1];
                    const uint16_t of = st->pixelRange[20][0], ol = st->pixelRange[20][1];
                    for (uint32_t port = 1U; port < QCOM_CAM_IPE_STRIPE_PORT_COUNT; port++) {
                        if (port == 20U || port == 21U || port == 30U) continue;
                        st->pixelRange[port][0] = (port < 20U) ? inf : of;
                        st->pixelRange[port][1] = (port < 20U) ? inl : ol;
                    }
                }
                if ((dbgf2 & QCOM_CAM_DBG2_DISP_IN_M12) != 0U) {
                    st->mndsStripe[1] = st->mndsStripe[3]; st->mndsStripe[2] = st->mndsStripe[4];
                    pipe_zero(&st->mndsStripe[3], sizeof(QcomCamStripingMnds1d) * 2U);
                    st->cropStripe[6] = st->cropStripe[8]; st->cropStripe[7] = st->cropStripe[9];
                    pipe_zero(&st->cropStripe[8], sizeof(QcomCamStripingCrc1d) * 2U);
                }
                if ((dbgf2 & QCOM_CAM_DBG2_MNDS_OUT_LAST) != 0U) {
                    for (uint32_t mi = 1U; mi <= 6U; mi++) {
                        if (st->mndsStripe[mi].output_l > 0U)
                            st->mndsStripe[mi].cropParams.lastOut = (int16_t)(st->mndsStripe[mi].output_l - 1U);
                    }
                }
                if ((dbgf2 & QCOM_CAM_DBG2_M14_MOD1D_EXT) != 0U) {
                    const uint32_t cw = (uint32_t)(st->pixelRange[20][1] - st->pixelRange[20][0] + 1U);
                    st->ltm_rgb_in_width = cw;
                    st->mfhdr_ltm_rgb_in_width = 1U;
                    st->qosIPEcounter = cw * pass_h;
                }
            }
        }
    }

    const uint32_t req_id = ++hw->next_req_id;
    const uint32_t target_ns = (m->max_fps > 0U) ? (uint32_t)(1000000000ULL / (uint64_t)m->max_fps) : 33333333U;
    QcomCamIpeFrameProcess *fp = (QcomCamIpeFrameProcess *)(void *)(hw->bufs.icp_work_va + off_fp);
    if (qcom_cam_ipe_build_frame_process(&mo, tnr_en ? &hw->tnr_ring : NULL, req_id, sof_ns, op_mode, target_ns,
                                         hw->bufs.icp_work_iova + off_stripe,
                                         hw->bufs.icp_work_iova + off_iq,
                                         hw->bufs.icp_work_iova + off_fw_cdm,
                                         QCOM_CAM_ICPW_CAP_IPE_FW_CDM,
                                         hw->bufs.icp_work_iova + off_arr_iq,
                                         QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA_OFF,
                                         0x0350U, &wcfg, fp) != 0) {
        return -5;
    }
    if ((dbgf2 & QCOM_CAM_DBG2_BYPASS_IQ_CDM) != 0U) {
        fp->cmdData.cdmProgramArrayPreLtmAddr  = 0x0040U;
        fp->cmdData.cdmProgramArrayPostLtmAddr = 0x0040U;
    }
    if ((dbgf_ipe & QCOM_CAM_DBG_IPE_NO_PP_EMPTY) != 0U || (dbgf2 & 0x00F00000U) != 0U) {
        QcomCamIpeFrameProcessData *d = &fp->cmdData;
        const int all_pp = (dbgf_ipe & QCOM_CAM_DBG_IPE_NO_PP_EMPTY) != 0U;
        if (all_pp || (dbgf2 & QCOM_CAM_DBG2_NO_PST) != 0U) {
            d->cdmProgramArrayPostLtmAddr      = 0U;
        }
        if (all_pp || (dbgf2 & QCOM_CAM_DBG2_NO_ANR) != 0U) {
            d->cdmProgramArrayAnrFullPassAddr  = 0U;
            d->cdmProgramArrayAnrDc4Addr       = 0U;
            d->cdmProgramArrayAnrDc16Addr      = 0U;
            d->cdmProgramArrayAnrDc64Addr      = 0U;
        }
        if (all_pp || (dbgf2 & QCOM_CAM_DBG2_NO_TF_DSX_MFH) != 0U) {
            d->cdmProgramArrayTfFullPassAddr   = 0U;
            d->cdmProgramArrayTfDc4Addr        = 0U;
            d->cdmProgramArrayTfDc16Addr       = 0U;
            d->cdmProgramArrayTfDc64Addr       = 0U;
            d->cdmProgramArrayDsxDc4Addr       = 0U;
            d->cdmProgramArrayDsxDc16Addr      = 0U;
            d->cdmProgramArrayDsxDc64Addr      = 0U;
            d->cdmProgramArrayMfhdrPreLtmAddr  = 0U;
            d->cdmProgramArrayMfhdrPostLtmAddr = 0U;
        }
        if (all_pp || (dbgf2 & QCOM_CAM_DBG2_NO_LTM) != 0U) {
            d->cdmProgramArrayLtmMpFullAddr    = 0U;
            d->cdmProgramArrayLtmMpDc4Addr     = 0U;
            d->cdmProgramArrayLtmMpDc16Addr    = 0U;
            d->cdmProgramArrayLtmMpDc64Addr    = 0U;
        }
    }

    hw->inflight_ipe[if_slot]             = *target;
    hw->inflight_ipe[if_slot].sof_qtimer  = sof_ticks;
    hw->inflight_ipe[if_slot].tone        = linear ? (uint8_t)curve : 0U;
    hw->inflight_ipe[if_slot].gamut       = (uint8_t)s->isp_cfg.color.gamut;
    hw->inflight_ipe[if_slot].lux_idx     = (uint16_t)s->ae.lux_idx;
    hw->inflight_ipe[if_slot].adrc_q8     = ((iqf & QCOM_CAM_IQ_STILL_NO_CURVE) != 0U) ? 0U
                                            : (uint16_t)(s->ae.adrc_q8 ? s->ae.adrc_q8 : 256U);
    hw->inflight_ipe[if_slot].cct_k       = (uint16_t)(s->awb.cct_k ? s->awb.cct_k : 5000U);
    hw->inflight_ipe[if_slot].tone_reason = why;
    hw->inflight_ipe[if_slot].ipe_in_w    = (uint16_t)hw->tp10_layout.width;
    hw->inflight_ipe[if_slot].ipe_in_h    = (uint16_t)hw->tp10_layout.height;
    if (target->is_still != 0U) {
        hw->still_tone_req = target->tone;
        hw->still_tone_out = linear ? (uint8_t)(curve | (anr_off ? QCOM_CAM_STILL_TONE_NR_OFF : 0U)) : 0U;
        hw->still_linear  += linear ? 1U : 0U;
        hw->still_tone_why = why;
        hw->still_fmt      = target->pixel_format;
        hw->still_in[0]    = (uint16_t)hw->tp10_layout.width;
        hw->still_in[1]    = (uint16_t)hw->tp10_layout.height;
        hw->still_out[0]   = (uint16_t)target->width;
        hw->still_out[1]   = (uint16_t)target->height;
    }
    hw->inflight_ipe_scratch[if_slot]     = is_scratch ? 1U : 0U;
    hw->inflight_ipe_tp10_slot[if_slot]   = (uint8_t)tp10_slot;
    hw->inflight_ipe_is_bps_still[if_slot] = use_bps_tp10 ? 1U : 0U;
    hw->inflight_ipe_offline[if_slot]      = offline ? 1U : 0U;
    hw->inflight_ipe_ticks[if_slot] = p->ops.qtimer_ticks ? p->ops.qtimer_ticks(p->ops.ctx) : 0ULL;
    __atomic_store_n(&hw->inflight_ipe_valid[if_slot], 1U, __ATOMIC_RELEASE);

    const uint64_t cookie = pipeline_make_icp_cookie(0U, idx, if_slot, req_id);
    const int rc = qcom_cam_icp_submit_frame_indirect(&p->icp, offline ? hw->icp_ipe_still_sess : hw->icp_ipe_sess,
                                                      hw->bufs.icp_work_iova + off_fp,
                                                      req_id, cookie);
    if (rc != 0) {
        __atomic_store_n(&hw->inflight_ipe_valid[if_slot], 0U, __ATOMIC_RELEASE);
        hw->inflight_ipe_scratch[if_slot]     = 0U;
        hw->inflight_ipe_is_bps_still[if_slot] = 0U;
        return rc;
    }

    if (tnr_en) {
        qcom_cam_ipe_tnr_ring_advance(&hw->tnr_ring);
    }
    return 0;
}

/* ---- Flash capture ----
 * Order of the official one: the frame without light, the pre-flash until exposure, white balance and focus settle, then the
 * main flash. The kernel driver turns the LEDs on at the SOF before the frame (cam_flash_publish_dev_info of camera.ko: pipeline
 * delay 1, trigger SOF), so every row of a rolling shutter gets the light; they go off when the frame has been read out. */

static int pipeline_flash_led(QcomCamPipeline *p, uint32_t idx, uint32_t ma, uint32_t ms)
{
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    const int rc = p->flash_led ? p->flash_led(idx, ma, ms) : -1;
    if (rc != 0) hw->flash_rc = rc;
    if (ma == 0U || rc != 0) hw->flash_led = 0U;
    return rc;
}

static uint32_t pipeline_frame_us(const QcomCamStreamState *s, const QcomCamSensorModeDesc *m)
{
    const uint32_t lines = s->hw.fll_set ? s->hw.fll_set : m->frame_length_lines;
    const uint32_t us = (uint32_t)((uint64_t)lines * (s->ae.line_time_ns ? s->ae.line_time_ns : 10000U) / 1000ULL);
    return us ? us : 33333U;
}

/* White balance and tone of the flash for its frame, and back */
static void pipeline_flash_swap(QcomCamStreamState *s, int on)
{
    QcomCamStreamHwState *hw = &s->hw;
    if (on != 0 && hw->flash_swapped == 0U) {
        hw->ambient_awb   = s->awb;
        s->awb            = hw->flash_awb;
        s->ae.adrc_q8     = 256U;
        s->ae.lux_idx     = hw->flash_lux_idx;
        hw->flash_swapped = 1U;
    } else if (on == 0 && hw->flash_swapped != 0U) {
        s->awb            = hw->ambient_awb;
        s->ae.adrc_q8     = hw->flash_ae.adrc_q8;
        s->ae.lux_idx     = hw->flash_ae.lux_idx;
        hw->flash_swapped = 0U;
    }
}

/* Light off and everything as before the pre-flash */
static void pipeline_flash_end(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (hw->flash_led != 0U) (void)pipeline_flash_led(p, idx, 0U, 0U);
    pipeline_flash_swap(s, 0);
    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER) {
        s->ae             = hw->flash_ae;
        hw->exp_write_due = 1U;
    }
    hw->flash_state = QCOM_CAM_FLASH_SEQ_IDLE;
}

/* The frames that the capture still lacks, without flash */
static void pipeline_flash_give_up(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    const uint32_t next = (hw->flash_state == QCOM_CAM_FLASH_SEQ_MAIN) ? hw->still_expect : 1U;
    pipeline_flash_end(p, idx);
    memcpy(hw->still_plan, hw->flash_frames, sizeof(hw->still_plan));
    pipe_zero(hw->exp_still, sizeof(hw->exp_still));
    hw->still_plan_next = next - 1U;
    hw->still_expect    = next;
    hw->still_plan_cnt  = hw->flash_frame_cnt;
}

/* At SOF n, before anything else of the frame */
static void pipeline_flash_at_sof(QcomCamPipeline *p, uint32_t idx, const QcomCamSensorModeDesc *m)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_IDLE) return;
    const uint32_t n  = __atomic_load_n(&hw->sof_id, __ATOMIC_ACQUIRE);
    const uint32_t us = pipeline_frame_us(s, m);

    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_START) {
        hw->flash_ae          = s->ae;
        hw->meter_low.exposure = 0ULL;
        hw->flash_awb.initialized = 0U;
        if (pipeline_flash_led(p, idx, QCOM_CAM_FLASH_PRE_MA, QCOM_CAM_FLASH_MAX_MS) != 0) {
            pipeline_flash_give_up(p, idx);
            return;
        }
        hw->flash_led   = 1U;
        hw->flash_state = QCOM_CAM_FLASH_SEQ_METER;
        /* The rows of frame n + 1 may have been exposed in part already. The last frame ends within the time limit. */
        const uint32_t frames = QCOM_CAM_FLASH_MAX_MS * 1000U / us;
        hw->flash_from  = n + 2U;
        hw->flash_until = n + ((frames > 4U) ? frames - 2U : 2U);
        return;
    }
    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER) {
        /* The statistics of the last frame should have ended the metering */
        if ((int32_t)(n - hw->flash_until) > 1) pipeline_flash_give_up(p, idx);
        return;
    }
    if (hw->exp_still[(n + 1U) % QCOM_CAM_EXP_HIST] != 0U && hw->exp_hist[(n + 1U) % QCOM_CAM_EXP_HIST].frame_seq == n + 1U) {
        if (hw->flash_led != 2U) {
            /* From this SOF to the end of the last frame */
            uint32_t ms = ((hw->flash_frame_cnt + 1U) * us + 999U) / 1000U + 10U;
            if (ms < QCOM_CAM_FLASH_DEFAULT_MS) ms = QCOM_CAM_FLASH_DEFAULT_MS;
            if (ms > QCOM_CAM_FLASH_MAX_MS)     ms = QCOM_CAM_FLASH_MAX_MS;
            if (hw->flash_tries > QCOM_CAM_STILL_TRIES || pipeline_flash_led(p, idx, hw->flash_ma, ms) != 0) {
                pipeline_flash_give_up(p, idx);
                return;
            }
            hw->flash_led   = 2U;
            hw->flash_first = n + 1U;
            hw->flash_tries++;
            hw->flash_shots++;
        }
        hw->flash_fired = n + 1U;
    } else if (hw->flash_led == 2U) {
        if (hw->exp_still[n % QCOM_CAM_EXP_HIST] == 0U) {
            (void)pipeline_flash_led(p, idx, 0U, 0U);
            hw->flash_until = n + 2U;
        }
    } else if (hw->flash_swapped != 0U && hw->flash_until != 0U && (int32_t)(n - hw->flash_until) >= -1) {
        /* One frame later: the last lit frame has gone to the IPE by now */
        pipeline_flash_swap(s, 0);
    }
}

/* With every new statistics of a frame with the pre-flash: when it has settled, or at its last frame, the exposure of the
 * main flash is computed and the capture starts. */
static void pipeline_flash_metered(QcomCamPipeline *p, uint32_t idx, uint32_t frame)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const int searching = (s->af.phase != QCOM_CAM_AF_IDLE && s->af.phase != QCOM_CAM_AF_LOCKED &&
                           s->af.phase != QCOM_CAM_AF_MANUAL) ? 1 : 0;
    const int settled = ((s->ae.settled != 0U || s->ae.steady != 0U) && hw->flash_awb.initialized != 0U &&
                         !(hw->flash_wait_af != 0U && searching)) ? 1 : 0;
    if (!settled && (int32_t)(frame - hw->flash_until) < 0) return;

    /* aecxflash: flux of 450 mA against 90 mA. Below 450 mA, for the first tests, on the line between the two. */
    const uint32_t full_q8 = (s->sensor_id == QCOM_CAM_REAR_ULTRA) ? 922U : 1075U; /* 3.6 and 4.2 */
    const uint32_t limit = __atomic_load_n(&p->flash_limit_ma, __ATOMIC_ACQUIRE);
    hw->flash_ma = (limit < QCOM_CAM_FLASH_MAIN_MA) ? limit : QCOM_CAM_FLASH_MAIN_MA;
    if (hw->flash_ma < QCOM_CAM_FLASH_PRE_MA) hw->flash_ma = QCOM_CAM_FLASH_PRE_MA;
    const uint32_t flux_q8 = 256U + (full_q8 - 256U) * (hw->flash_ma - QCOM_CAM_FLASH_PRE_MA) /
                                    (QCOM_CAM_FLASH_MAIN_MA - QCOM_CAM_FLASH_PRE_MA);
    QcomCamStillFrame f;
    pipe_zero(&f, sizeof(f));
    if (qcom_cam_ae_flash_exposure(&hw->flash_ae, &hw->meter_last, &hw->meter_low, flux_q8, &f, &hw->flash_lux_idx) != 0) {
        pipeline_flash_give_up(p, idx);
        return;
    }
    if (hw->flash_awb.initialized == 0U) hw->flash_awb = s->awb;
    (void)pipeline_flash_led(p, idx, 0U, 0U);
    s->ae             = hw->flash_ae;
    hw->exp_write_due = 1U;
    for (uint32_t k = 0U; k < hw->flash_frame_cnt; k++) {
        const uint8_t tone = hw->flash_frames[k].tone;
        hw->still_plan[k]      = f;
        hw->still_plan[k].tone = tone;
    }
    pipe_zero(hw->exp_still, sizeof(hw->exp_still));
    hw->flash_state     = QCOM_CAM_FLASH_SEQ_MAIN;
    hw->flash_first     = 1U; /* None yet: the last is before the first */
    hw->flash_fired     = 0U;
    hw->flash_tries     = 0U;
    hw->flash_until     = 0U;
    hw->still_plan_next = 0U;
    hw->still_expect    = 1U;
    hw->still_plan_cnt  = hw->flash_frame_cnt;
}

/* Frames whose light is not that of the scene leave the running exposure and white balance alone. */
static int pipeline_flash_holds(const QcomCamStreamHwState *hw, uint32_t frame)
{
    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_IDLE || hw->flash_state == QCOM_CAM_FLASH_SEQ_START) return 0;
    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER) return 1;
    return (hw->flash_until == 0U || (int32_t)(frame - hw->flash_until) < 0) ? 1 : 0;
}

static void pipeline_exposure_reset(QcomCamStreamState *s)
{
    QcomCamStreamHwState *hw = &s->hw;
    hw->flash_state         = QCOM_CAM_FLASH_SEQ_IDLE;
    hw->flash_led           = 0U;
    hw->flash_swapped       = 0U;
    hw->flash_shots         = 0U;
    hw->flash_rc            = 0;
    hw->meter_last.exposure = 0ULL;
    hw->sof_id         = 0U;
    hw->done_frame_id  = 0U;
    hw->stats_be_frame = 0U;
    hw->stats_groups   = 0U;
    hw->exp_hist_last  = 0U;
    hw->exp_write_due  = 0U;
    for (uint32_t k = 0U; k < QCOM_CAM_EXP_HIST; k++) hw->exp_hist[k] = s->ae.pending[0];
    pipe_zero(hw->exp_still, sizeof(hw->exp_still));
    pipe_zero(hw->exp_sof, sizeof(hw->exp_sof));
    hw->still_plan_cnt  = 0U;
    hw->still_plan_next = 0U;
    hw->still_expect    = 0U;
}

/* ISP gain and white balance state of the frame the next register update is for */
static void pipeline_exposure_for_next_frame(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamStreamState *s = &p->streams[idx];
    const uint32_t f = __atomic_load_n(&s->hw.sof_id, __ATOMIC_ACQUIRE) + 1U;
    s->ae.pending[f & 3U] = s->hw.exp_hist[f % QCOM_CAM_EXP_HIST];
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, f);
}

/* Sensor frame rate. A client limit below the rate of the mode (24 or 25 fps in the 30 fps mode) lengthens the frame in
 * proportion. Line length, exposure and gain stay; the length takes effect with the next frame. S5K3K1 counts up to 39210
 * lines (max_line_count of its sensor module), OV13B10 up to 0x7fff (Linux ov13b10.c OV13B10_VTS_MAX), IMX800 and OV32C
 * fill the 16-bit register. */
static void pipeline_apply_fps_limit(QcomCamPipeline *p, uint32_t idx, const QcomCamSensorModeDesc *m)
{
    static const uint32_t kMaxLines[4] QCOM_CAM_RO_DATA = {
        [QCOM_CAM_REAR_MAIN] = 0xFFFFU, [QCOM_CAM_FRONT] = 0xFFFFU, [QCOM_CAM_REAR_ULTRA] = 0x7FFFU, [QCOM_CAM_REAR_TELE] = 39210U,
    };
    QcomCamStreamState *s = &p->streams[idx];
    if (m->frame_length_lines == 0U) return;
    const uint32_t lim = __atomic_load_n(&s->hw.fps_limit_q8, __ATOMIC_ACQUIRE), top = m->max_fps << 8;
    const uint32_t len = (lim != 0U && lim < top) ? (uint32_t)(((uint64_t)m->frame_length_lines * top + lim / 2U) / lim)
                                                  : m->frame_length_lines;
    const uint32_t fll = (len < kMaxLines[(uint32_t)s->sensor_id & 3U]) ? len : m->frame_length_lines;
    if (fll == (s->hw.fll_set ? s->hw.fll_set : m->frame_length_lines)) return;
    if (qcom_cam_sensor_set_vts(&p->ops, s->sensor_id, fll) == 0U) s->hw.fll_set = fll;
}

/* After SOF n: write the exposure the AE decided on and note it for frame n + 2. Writing at a fixed point of
 * the frame keeps the delay constant; the ultra wide sensor reads out for 31.5 of its 33.3 ms, so registers
 * written when the statistics arrive land before or after the next SOF by chance. */
static void pipeline_exposure_at_sof(QcomCamPipeline *p, uint32_t idx, const QcomCamSensorModeDesc *m)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const uint32_t n = __atomic_load_n(&hw->sof_id, __ATOMIC_ACQUIRE);
    pipeline_apply_fps_limit(p, idx, m);
    QcomCamAePending next;
    pipe_zero(&next, sizeof(next));
    next.shutter_lines   = s->ae.cur_lines;
    next.shutter_ns      = s->ae.cur_shutter_ns;
    next.analog_gain_q8  = s->ae.cur_gain_q8;
    next.sensor_dgain_q8 = s->ae.cur_sensor_dgain_q8;
    next.isp_dgain_q8    = s->ae.cur_isp_dgain_q8;
    uint8_t still = 0U;
    if (hw->still_plan_next < hw->still_plan_cnt) {
        qcom_cam_ae_still_exposure(&s->ae, &hw->still_plan[hw->still_plan_next], &next);
        still = (uint8_t)(++hw->still_plan_next);
        if (hw->flash_state == QCOM_CAM_FLASH_SEQ_MAIN) {
            pipeline_flash_swap(s, 1);
            hw->flash_until = 0U;
        }
        hw->exp_write_due = 1U;
    }
    if (hw->exp_write_due != 0U) {
        /* After the last still frame the running AE exposure is written again. */
        hw->exp_write_due = still;
        (void)qcom_cam_sensor_set_exposure_gain(&p->ops, s->sensor_id, m, next.shutter_lines, next.analog_gain_q8);
    }
    /* Frames whose SOF was handled together with this one still have the previous exposure. */
    const QcomCamAePending prev = hw->exp_hist[hw->exp_hist_last % QCOM_CAM_EXP_HIST];
    for (uint32_t f = hw->exp_hist_last + 1U; f < n + 2U && n + 2U - f < QCOM_CAM_EXP_HIST; f++) {
        hw->exp_hist[f % QCOM_CAM_EXP_HIST]  = prev;
        hw->exp_still[f % QCOM_CAM_EXP_HIST] = 0U;
    }
    next.frame_seq = n + 2U;
    hw->exp_hist[(n + 2U) % QCOM_CAM_EXP_HIST]  = next;
    hw->exp_still[(n + 2U) % QCOM_CAM_EXP_HIST] = still;
    hw->exp_hist_last  = n + 2U;
}

/* groups: the statistics that are new. Each one is used once; a second pass over the same AEC_BE data would
 * apply the same correction again. */
static void pipeline_run_hw_3a_stats(QcomCamPipeline *p, uint32_t idx, uint32_t groups)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || !hw->bufs.stats_va || hw->bufs.stats_bytes < QCOM_CAM_STATS_SLAB_BYTES) return;

    const uint32_t bg_shift = hw->bg_shift ? hw->bg_shift : IFE780_BG_SHIFT_10BIT;
    s->ae.luma_shift = (uint8_t)(IFE780_BG_SHIFT_10BIT - bg_shift);

    /* 1. Hardware AEC_BE (WM[11]) -> unified N+2 AE controller (80-byte unsaturated + saturated cells) */
    QcomCamIfe780AecBeParsed aec;
    if ((groups & (1U << IFE780_COMP_GRP_STATS_BE0)) != 0U &&
        qcom_cam_ife780_parse_aec_be(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_AEC_BE,
                                     QCOM_CAM_AE_GRID_W, QCOM_CAM_AE_GRID_H, 1, bg_shift, &aec) == 0 && aec.valid) {
        s->last_metrics.avg_luma10    = aec.avg_luma10;
        s->last_metrics.p05_luma8     = aec.p05_luma8;
        s->last_metrics.p98_luma8     = aec.p98_luma8;
        s->last_metrics.sat_ratio_q10 = aec.sat_ratio_q10;
        qcom_cam_af_scene_luma(&s->af, aec.ae_grid_luma16);

        QcomCamAeDecision dec;
        const uint32_t f = hw->stats_be_frame;
        const QcomCamAePending *fe = &hw->exp_hist[f % QCOM_CAM_EXP_HIST];
        s->ae.pending[f & 3U] = *fe;
        const int hold  = pipeline_flash_holds(hw, f);
        const int meter = (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER && (int32_t)(f - hw->flash_from) >= 0) ? 1 : 0;
        if (hw->exp_still[f % QCOM_CAM_EXP_HIST] == 0U && (!hold || meter)) {
            QcomCamAeMeter *mt = meter ? &hw->meter_low : &hw->meter_last;
            memcpy(mt->grid, aec.ae_grid_luma8, sizeof(mt->grid));
            mt->exposure = (uint64_t)fe->shutter_lines * fe->analog_gain_q8;
        }
        if (hw->exp_still[f % QCOM_CAM_EXP_HIST] == 0U && (!hold || meter) &&
            qcom_cam_ae_step_from_hw_be(&s->ae, aec.ae_grid_luma8, aec.p05_luma8, aec.p98_luma8,
                                        aec.sat_ratio_q10, f, &dec) != 0) {
            hw->exp_write_due = 1U;
        }
    }

    /* Thermal meter output is settled a few frames after stream-on and changes slowly. */
    if ((groups & (1U << IFE780_COMP_GRP_STATS_BE0)) != 0U && (hw->ife_frames % 60U) == 30U) {
        int32_t temp_c = 0;
        if (qcom_cam_sensor_read_temperature(&p->ops, s->sensor_id, &temp_c) == 0U) {
            s->sensor_temp_c     = temp_c;
            s->sensor_temp_valid = 1U;
            qcom_cam_af_set_temperature(&s->af, temp_c, p->ops.qtimer_ticks ? p->ops.qtimer_ticks(p->ops.ctx) : 0ULL);
        }
    }

    /* 2. Hardware AWB_BG (WM[14]) -> multi-zone Chromatix AWB (80-byte unsaturated + saturated cells) */
    if ((groups & (1U << IFE780_COMP_GRP_STATS_BG)) != 0U &&
        qcom_cam_ife780_parse_awb_bg(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_AWB_BG,
                                     QCOM_CAM_BG_GRID_W, QCOM_CAM_BG_GRID_H, 1, bg_shift, &s->isp_cfg, &s->last_stats) == 0) {
        uint32_t sat_pct = 0U, sat_cells = 0U;
        s->af.spotlight = (qcom_cam_af_spotlight_limits(&s->af, s->ae.lux_idx, &sat_pct, &sat_cells) &&
                           qcom_cam_ife780_saturated_cells(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_AWB_BG, QCOM_CAM_BG_GRID_W,
                                                           QCOM_CAM_BG_GRID_H, &s->af.roi, sat_pct) >= sat_cells) ? 1U : 0U;
        const uint32_t wf = hw->stats_be_frame;
        if (!pipeline_flash_holds(hw, wf)) {
            qcom_cam_isp_awb_step(&s->awb, &s->isp_cfg, &s->last_stats);
        } else if (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER && (int32_t)(wf - hw->flash_from) >= 0) {
            /* The decision of this frame alone. Without the values of flashDecV1 for the main flash the library takes the
             * gains of the pre-flash for it ("Invalid Algo Main Flash gain"). */
            hw->flash_awb             = s->awb;
            hw->flash_awb.initialized = 0U;
            qcom_cam_isp_awb_step(&hw->flash_awb, &s->isp_cfg, &s->last_stats);
        }
        pipeline_update_lsc(p, idx, 0);
        s->last_metrics.est_cct_k       = s->awb.cct_k;
        s->last_metrics.wb_gains_q12[0] = s->awb.gain_r_q12;
        s->last_metrics.wb_gains_q12[1] = s->awb.gain_g_q12;
        s->last_metrics.wb_gains_q12[2] = s->awb.gain_b_q12;
        s->last_metrics.gain_r_q8       = s->awb.gain_r_q12 >> 4;
        s->last_metrics.gain_g_q8       = s->awb.gain_g_q12 >> 4;
        s->last_metrics.gain_b_q8       = s->awb.gain_b_q12 >> 4;
        for (uint32_t k = 0U; k < 9U; k++) {
            s->last_metrics.ccm_q10[k] = s->awb.ccm_q10[k];
            s->last_metrics.ccm_q12[k] = s->awb.ccm_q12[k];
        }
    }

    if (hw->flash_state == QCOM_CAM_FLASH_SEQ_METER && (groups & (1U << IFE780_COMP_GRP_STATS_BE0)) != 0U &&
        hw->meter_low.exposure != 0ULL && (int32_t)(hw->stats_be_frame - hw->flash_from) >= 0) {
        pipeline_flash_metered(p, idx, hw->stats_be_frame);
    }

    /* 3. Hardware RS16 (WM[18]) -> 50/60 Hz Anti-Flicker (AFD) -> FLL-invariant band step
     *    RS16 operates in Bayer quads (2x2), so each RS bin spans (rgn_h * 2) sensor lines. */
    const uint32_t quad_h = m->raw_height / 2U;
    uint32_t rgn_h = (quad_h + 255U) / 256U;
    if (rgn_h < 2U) rgn_h = 2U;
    if ((rgn_h & 1U) != 0U) rgn_h++;
    if (rgn_h > 32U) rgn_h = 32U;
    uint32_t v_num = quad_h / rgn_h;
    if (v_num > 256U) v_num = 256U;
    const uint32_t rgn_w = (m->raw_width / 2U) / IFE780_RS16_MAX_H_NUM;
    const uint64_t sof_ns = qcom_cam_csid_qtimer_to_ns(hw->last_sof_qtimer);
    const QcomCamIfe780Rs16Word *rs_words =
        (const QcomCamIfe780Rs16Word *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_RS16);
    QcomCamIfe780AfdResult afd_res;
    if ((groups & (1U << IFE780_COMP_GRP_STATS_RS)) != 0U &&
        qcom_cam_ife780_afd_process_rs16(&hw->afd, rs_words, IFE780_RS16_MAX_H_NUM, NULL, 0U,
                                         v_num, rgn_w, rgn_h * 2U, m->pixel_clk_hz, m->line_length_pclk,
                                         sof_ns, &afd_res) == 0) {
        if (afd_res.state == IFE780_AFD_LOCKED_50HZ) {
            hw->afd_hz = 50U;
            qcom_cam_ae_apply_hw_afd(&s->ae, QCOM_CAM_ANTIBAND_50HZ);
        } else if (afd_res.state == IFE780_AFD_LOCKED_60HZ) {
            hw->afd_hz = 60U;
            qcom_cam_ae_apply_hw_afd(&s->ae, QCOM_CAM_ANTIBAND_60HZ);
        }
    }

    /* 4. Hardware LTM_STATS (WM[26]) -> LTM20 DC mean + 16x12 feed */
    if ((groups & (1U << IFE780_COMP_GRP_LTM_RAW)) == 0U) return;
    const QcomCamIfe780LtmDcStats *ltm =
        (const QcomCamIfe780LtmDcStats *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_LTM_DC);
    hw->ltm_dc_mean = qcom_cam_ife780_parse_ltm_dc_mean(ltm);
    for (uint32_t r = 0U; r < QCOM_CAM_LTM_GRID_H; r++) {
        const uint32_t sr = (r * IFE780_LTM_DC_H) / QCOM_CAM_LTM_GRID_H;
        for (uint32_t c = 0U; c < QCOM_CAM_LTM_GRID_W; c++) {
            const uint32_t sc = (c * IFE780_LTM_DC_W) / QCOM_CAM_LTM_GRID_W;
            const uint32_t v  = ltm->dc_grid[sr][sc];
            s->last_stats.ltm_luma_16x12[r * QCOM_CAM_LTM_GRID_W + c] = (uint16_t)((v > 1023U) ? 1023U : v);
        }
    }
}

static uint32_t pipeline_total_gain_q8(const QcomCamAeState *ae)
{
    const uint32_t dg = ae->applied_sensor_dgain_q8 ? ae->applied_sensor_dgain_q8 : 256U;
    const uint32_t ig = ae->applied_isp_dgain_q8 ? ae->applied_isp_dgain_q8 : 256U;
    return (uint32_t)(((uint64_t)ae->applied_gain_q8 * dg * ig) >> 16);
}

/* One AF step per frame: CAF10 score (WM16) + PDAF defocus (RDI1) -> FSM -> AK7314 + OIS drift. The step
 * has three parts, because the phase correlation takes milliseconds: pipeline_af_begin under the
 * stream lock, qcom_cam_pipeline_af_compute without it, pipeline_af_finish under it again. */
static int pipeline_af_begin(QcomCamPipeline *p, uint32_t idx, QcomCamAfJob *job)
{
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return 0;

    /* The client watches the sums for scene changes, also while the lens is held. */
    if (hw->caf_active && s->af.settle_frames == 0U) {
        _Static_assert(QCOM_CAM_AF_CELL_GRID == IFE780_CAF10_ROI_GRID, "focus cell grid");
        const QcomCamIfe780CafRoiCell *c =
            (const QcomCamIfe780CafRoiCell *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_CAF10);
        for (uint32_t i = 0U; i < IFE780_CAF10_ROI_CELLS; i++) {
            s->af.cell_sum[i] = (c[i].h1_sum_sq & 0xFFFFFFFFFFULL) + (c[i].v_sum_sq & 0xFFFFFFFFFFULL);
        }
    }

    /* A frame counts only if all of its lines were exposed with the lens at rest and with the current
     * CAF10 grid. The position command follows frame N, whose successor is already being exposed. */
    if (s->af.settle_frames > 0U) {
        s->af.settle_frames--;
        return 0;
    }
    /* Monitoring with a lens that is locked or held runs on every third frame to limit the CPU cost of the IMX800
     * phase correlation. A held lens is measured, never moved. */
    const int monitor = !s->af.auto_enabled || (s->af.phase == QCOM_CAM_AF_LOCKED && !s->af.rebaseline && !s->af.check);
    if (monitor && s->pd_active && (hw->ife_frames % 3U) != 0U) {
        return 0;
    }
    /* The job of an earlier frame still owns the PD buffer. */
    if (__atomic_load_n(&job->state, __ATOMIC_ACQUIRE) != QCOM_CAM_AF_JOB_NONE) return 0;

    job->pd_va     = NULL;
    job->pd_valid  = 0U;
    job->sensor_id = s->sensor_id;
    job->roi       = s->af.roi;
    job->phase     = s->af.phase;
    job->cur_dac   = s->af.cur_dac;
    job->dcc_sign  = s->af.dcc_sign;
    job->luma10    = s->last_metrics.avg_luma10;
    job->gain_q8   = pipeline_total_gain_q8(&s->ae);
    qcom_cam_af_set_exposure(&s->af, &s->ae, job->gain_q8);
    job->caf_score = 0ULL;
    if (hw->caf_active) {
        job->caf_score = qcom_cam_ife780_parse_caf10(
            (const QcomCamIfe780CafRoiCell *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_CAF10),
            IFE780_CAF10_ROI_GRID, IFE780_CAF10_ROI_GRID, NULL);
    }
    job->cal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
    if (s->pd_active && s->pd_frames > 0U && hw->caf_since_pd < 3U && pdaf_cal_usable(job->cal, &s->pd_mode)) {
        const uint8_t *pd_va = NULL;
        if (qcom_cam_pipeline_acquire_pd_slot(p, idx, &pd_va, &job->pd_bytes) == 0) {
            job->pd_va   = pd_va;
            job->pd_mode = s->pd_mode;
        }
    }
    return 1;
}

void qcom_cam_pipeline_af_compute(QcomCamPipeline *p, QcomCamAfJob *job)
{
    if (!p || !job || !job->pd_va) return;
    const QcomCamAfState *af = &p->streams[job - p->af_jobs].af;
    job->pd_valid = (qcom_cam_pdaf_measure(af, job->pd_va, job->pd_bytes, &job->pd_mode, job->cal, &job->roi,
                                           job->gain_q8, job->dcc_sign, job->cur_dac, &p->pdaf_scratch,
                                           &job->pd) == 0) ? 1U : 0U;
}

/* Returns 1 when the lens was commanded to a new position. */
static int pipeline_af_finish(QcomCamPipeline *p, uint32_t idx, const QcomCamAfJob *job)
{
    QcomCamStreamState *s = &p->streams[idx];
    /* A tap, a new window or a moved lens meanwhile makes the measurement void. */
    if (s->sensor_id != job->sensor_id || s->af.phase != job->phase ||
        s->af.cur_dac != job->cur_dac || s->af.settle_frames != 0U ||
        s->af.roi.x_q16 != job->roi.x_q16 || s->af.roi.y_q16 != job->roi.y_q16 ||
        s->af.roi.w_q16 != job->roi.w_q16 || s->af.roi.h_q16 != job->roi.h_q16) {
        return 0;
    }

    if (!s->af.auto_enabled) {
        s->af.last_score = job->caf_score;
        if (job->pd_valid) s->af.last_pdaf = job->pd;
        else               s->af.last_pdaf.valid = 0U;
        return 0;
    }

    if (s->af.rebaseline) {
        s->af.rebaseline = 0U;
        if (s->af.phase == QCOM_CAM_AF_LOCKED) s->af.locked_score = job->caf_score;
    }

    const uint16_t prev_dac = s->af.cur_dac;
    uint16_t next_dac = prev_dac;
    const int moved = qcom_cam_af_step_from_hw_caf(&s->af, job->caf_score, job->pd_valid ? &job->pd : NULL,
                                                   job->luma10, &next_dac);
    qcom_cam_af_finish_now(&s->af);
    if (!moved || next_dac == prev_dac) return 0;
    s->af.settle_frames = 1U;
    if (qcom_cam_vcm_step_to_ex(&p->ops, s->sensor_id, prev_dac, next_dac, s->af.vcm_data_bits) == 0U) {
        (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                          &p->eeprom[s->sensor_id], next_dac);
    }
    return 1;
}

static int pipeline_run_hw_af(QcomCamPipeline *p, uint32_t idx)
{
    QcomCamAfJob *job = &p->af_jobs[idx];
    if (!pipeline_af_begin(p, idx, job)) return 0;
    if (p->af_async != 0U) {
        __atomic_store_n(&job->state, QCOM_CAM_AF_JOB_QUEUED, __ATOMIC_RELEASE);
        return 0;
    }
    qcom_cam_pipeline_af_compute(p, job);
    return pipeline_af_finish(p, idx, job);
}

int qcom_cam_pipeline_af_complete(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0;
    QcomCamAfJob *job = &p->af_jobs[idx];
    /* The stream was stopped meanwhile. */
    if (__atomic_load_n(&job->state, __ATOMIC_ACQUIRE) != QCOM_CAM_AF_JOB_DONE) return 0;
    const int moved = __atomic_load_n(&p->streams[idx].streaming, __ATOMIC_ACQUIRE) ? pipeline_af_finish(p, idx, job) : 0;
    __atomic_store_n(&job->state, QCOM_CAM_AF_JOB_NONE, __ATOMIC_RELEASE);
    return moved;
}

static void pipeline_update_smart_qos(QcomCamPipeline *p)
{
    if (!p || !p->camnoc_qos.initialized) return;
    uint64_t bw[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT] = { 0ULL, 0ULL, 0ULL, 0ULL };
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamStreamState *s = &p->streams[i];
        if (!__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) continue;
        const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
        if (!m) continue;
        const uint64_t yuv_bps = ((uint64_t)m->raw_width * (uint64_t)m->raw_height * 3ULL / 2ULL) *
                                 (uint64_t)(m->max_fps ? m->max_fps : 30U);
        if (s->hw.hw_active && !s->hw.route.is_lite) {
            bw[0] += yuv_bps;                /* RT1-IFE_UBWC_LINEAR */
            bw[1] += 180000000ULL;           /* RT2-IFE_STATS */
            if (s->pd_active) bw[2] += 120000000ULL; /* RT3-IFE_PDAF */
        } else {
            bw[2] += (uint64_t)m->raw_bytes * (uint64_t)(m->max_fps ? m->max_fps : 30U);
            bw[3] += (uint64_t)m->raw_bytes * (uint64_t)(m->max_fps ? m->max_fps : 30U);
        }
    }
    (void)qcom_cam_camnoc_update_smart_qos(&p->ops, &p->camnoc_qos, bw, NULL);
}

/* ============================================================================
 * Pipeline Init, Bringup, Mode Selection
 * ============================================================================ */

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops)
{
    if (!p || !ops) return;
    pipe_zero(p, sizeof(*p));
    p->ops     = *ops;
    p->smmu_cb = 0xFFFFFFFFU;
    qcom_cam_ife780_router_init(&p->ife_router);
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        qcom_cam_eeprom_defaults(&p->eeprom[s]);
    }
    /* Static 1:1 sensor assignment matching QcomCamSensorId (0=Wide, 1=Front, 2=Ultra, 3=Tele) */
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamSensorId sid = (QcomCamSensorId)i;
        p->streams[i].sensor_id       = sid;
        p->streams[i].mode_id         = QCOM_CAM_MODE_VIDEO_16_9_30;
        p->streams[i].hw.icp_ipe_sess = 0xFFFFFFFFU;
        p->streams[i].hw.icp_ipe_still_sess = 0xFFFFFFFFU;
        p->streams[i].hw.icp_bps_sess = 0xFFFFFFFFU;
        p->streams[i].hw.eis_enabled  = 1U;
        qcom_cam_isp_default_config(&p->streams[i].isp_cfg, sid);
        qcom_cam_awb_init(&p->streams[i].awb, sid);
        p->streams[i].isp_cfg.awb_state = &p->streams[i].awb;
        qcom_cam_af_init(&p->streams[i].af, sid, &p->eeprom[sid]);
        qcom_cam_ae_init(&p->streams[i].ae, sid, p->streams[i].mode_id, QCOM_CAM_ANTIBAND_50HZ);
        qcom_cam_ife780_afd_init(&p->streams[i].hw.afd);
        qcom_cam_eis_init(&p->streams[i].hw.eis, sid, 6554U, 20000000ULL);
        sync_stream_isp_calibration(p, i);
    }
}

int qcom_cam_pipeline_select_rear(QcomCamPipeline *p, QcomCamSensorId sensor_id)
{
    if (!p) return -1;
    if (sensor_id != QCOM_CAM_REAR_MAIN &&
        sensor_id != QCOM_CAM_REAR_ULTRA &&
        sensor_id != QCOM_CAM_REAR_TELE) {
        return -2;
    }
    if (__atomic_load_n(&p->streams[0].streaming, __ATOMIC_ACQUIRE)) return -3;
    if (pipeline_sensor_is_streaming(p, sensor_id, 0U)) return -4;

    p->streams[0].sensor_id = sensor_id;
    if (!qcom_cam_sensor_mode_desc(sensor_id, p->streams[0].mode_id)) {
        p->streams[0].mode_id = QCOM_CAM_MODE_VIDEO_16_9_30;
    }
    qcom_cam_awb_init(&p->streams[0].awb, sensor_id);
    sync_stream_isp_calibration(p, 0U);
    qcom_cam_af_init(&p->streams[0].af, sensor_id, &p->eeprom[sensor_id]);
    qcom_cam_ae_init(&p->streams[0].ae, sensor_id, p->streams[0].mode_id, p->streams[0].ae.antiband);
    qcom_cam_eis_init(&p->streams[0].hw.eis, sensor_id, 6554U, 20000000ULL);
    return 0;
}

int qcom_cam_pipeline_set_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || (unsigned)mode >= (unsigned)QCOM_CAM_MODE_COUNT) {
        return -1;
    }
    if (__atomic_load_n(&p->streams[idx].streaming, __ATOMIC_ACQUIRE)) return -3;
    if (!qcom_cam_sensor_mode_desc(p->streams[idx].sensor_id, mode)) return -2;
    p->streams[idx].mode_id = mode;
    qcom_cam_ae_init(&p->streams[idx].ae, p->streams[idx].sensor_id, mode, p->streams[idx].ae.antiband);
    sync_stream_isp_calibration(p, idx);
    return 0;
}

int qcom_cam_pipeline_bringup(QcomCamPipeline *p, const uint8_t *cmd_db, uint32_t db_sz, uint32_t tcs_idx)
{
    if (!p || !cmd_db) return -1;
    if (qcom_cam_hw_power_up(&p->ops, cmd_db, db_sz, tcs_idx, &p->bringup) != 0) {
        return p->bringup.error ? p->bringup.error : -1;
    }
    qcom_cam_hw_power_state_init(&p->power, &p->bringup, tcs_idx);
    p->powered_up    = 1U;
    p->sensors_awake = 1U;

    const int cci_bus_on = (((p->bringup.camnoc_axi & 0x80000001U) == 1U) &&
                            ((p->bringup.cpas_ahb   & 0x80000001U) == 1U));
    const int is_37m5    = (int)p->bringup.cci_clk_37m5;

    if (cci_bus_on && (p->bringup.cci0_cbcr & 0x80000001U) == 1U) {
        p->cci0_ver    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CCI0, CCI2_HW_VERSION);
        p->cci0_rst_ok = (uint32_t)qcom_cam_cci_reset_init(&p->ops, QCOM_CAM_REG_CCI0, is_37m5, QCOM_CAM_CCI_FAST);

        p->streams[0].probe_err = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_MAIN, &p->streams[0].chip_id);
        p->streams[0].probed    = (p->streams[0].probe_err == 0U) ? 1U : 0U;
        if (p->streams[0].probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_MAIN, &p->eeprom[QCOM_CAM_REAR_MAIN]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_MAIN].module_valid || p->eeprom[QCOM_CAM_REAR_MAIN].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_MAIN, &p->lsc[QCOM_CAM_REAR_MAIN],
                                               &p->lsc_cal[QCOM_CAM_REAR_MAIN]);
                (void)qcom_cam_eeprom_read_ois_cal(&p->ops, QCOM_CAM_REAR_MAIN,
                                                   p->eeprom[QCOM_CAM_REAR_MAIN].module_id,
                                                   &p->eeprom[QCOM_CAM_REAR_MAIN].ois_cal);
                (void)qcom_cam_eeprom_read_pdaf(&p->ops, QCOM_CAM_REAR_MAIN, &p->pdaf_cal[0]);
            }
        }

        p->ultra_err            = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_ULTRA, &p->ultra_chip_id);
        p->ultra_probed         = (p->ultra_err == 0U) ? 1U : 0U;
        p->streams[2].probe_err = p->ultra_err;
        p->streams[2].chip_id   = p->ultra_chip_id;
        p->streams[2].probed    = p->ultra_probed;
        if (p->ultra_probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_ULTRA, &p->eeprom[QCOM_CAM_REAR_ULTRA]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_ULTRA].module_valid || p->eeprom[QCOM_CAM_REAR_ULTRA].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_ULTRA, &p->lsc[QCOM_CAM_REAR_ULTRA],
                                               &p->lsc_cal[QCOM_CAM_REAR_ULTRA]);
            }
        }
    }

    if (cci_bus_on && (p->bringup.cci1_cbcr & 0x80000001U) == 1U) {
        p->cci1_ver    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CCI1, CCI2_HW_VERSION);
        p->cci1_rst_ok = (uint32_t)qcom_cam_cci_reset_init(&p->ops, QCOM_CAM_REG_CCI1, is_37m5, QCOM_CAM_CCI_FAST);

        p->streams[1].probe_err = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_FRONT, &p->streams[1].chip_id);
        p->streams[1].probed    = (p->streams[1].probe_err == 0U) ? 1U : 0U;
        if (p->streams[1].probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_FRONT, &p->eeprom[QCOM_CAM_FRONT]) == 0U &&
                (p->eeprom[QCOM_CAM_FRONT].module_valid || p->eeprom[QCOM_CAM_FRONT].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_FRONT, &p->lsc[QCOM_CAM_FRONT],
                                               &p->lsc_cal[QCOM_CAM_FRONT]);
            }
            (void)qcom_cam_eeprom_read_ov32c_qsc(&p->ops, p->front_qsc, &p->front_qsc_valid);
        }

        p->tele_err             = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_TELE, &p->tele_chip_id);
        p->tele_probed          = (p->tele_err == 0U) ? 1U : 0U;
        p->streams[3].probe_err = p->tele_err;
        p->streams[3].chip_id   = p->tele_chip_id;
        p->streams[3].probed    = p->tele_probed;
        if (p->tele_probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_TELE, &p->eeprom[QCOM_CAM_REAR_TELE]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_TELE].module_valid || p->eeprom[QCOM_CAM_REAR_TELE].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_TELE, &p->lsc[QCOM_CAM_REAR_TELE],
                                               &p->lsc_cal[QCOM_CAM_REAR_TELE]);
                (void)qcom_cam_eeprom_read_ois_cal(&p->ops, QCOM_CAM_REAR_TELE,
                                                   p->eeprom[QCOM_CAM_REAR_TELE].module_id,
                                                   &p->eeprom[QCOM_CAM_REAR_TELE].ois_cal);
                (void)qcom_cam_eeprom_read_pdaf(&p->ops, QCOM_CAM_REAR_TELE, &p->pdaf_cal[1]);
            }
        }
    }

    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        sync_stream_isp_calibration(p, i);
        qcom_cam_af_init(&p->streams[i].af, p->streams[i].sensor_id, &p->eeprom[p->streams[i].sensor_id]);
    }
    return 0;
}

static void pipeline_dma_wmb(void *ctx)
{
    const QcomCamPipeline *p = (const QcomCamPipeline *)ctx;
    if (p && p->icp.pil && p->icp.pil->dma_wmb) {
        p->icp.pil->dma_wmb(p->icp.pil->ctx);
        return;
    }
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb oshst" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

static void pipeline_snapshot_icp_diag(QcomCamPipeline *p)
{
    if (!p || !p->ops.rd32) return;
    QcomCamHwFaultDiag *hf = &p->hw_fault;
    hf->icp_ob_status  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS);
    hf->icp_ob_mask    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_MASK);
    hf->icp_h2i_status = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_HOST2ICP_STATUS);
    hf->icp_c120       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0120U);
    hf->icp_c40        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0040U);
    hf->icp_c44        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0044U);
    hf->icp_c80        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0080U);
    hf->icp_c50_end    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0050U);
    hf->icp_c54_end    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0054U);
    hf->icp_c124_end   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_HOST2ICP_SET);
    hf->icp_c600       = 0U; /* SM8550_CAM_SZ_ICP_CSR is 0x400; never read past region end */
    hf->icp_gp[0]      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR,  0x0020U);
    hf->icp_gp[1]      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR,  QCOM_CAM_ICP_CSR_GP1_FW_VERSION);
    hf->icp_gp[2]      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR,  QCOM_CAM_ICP_CSR_GP2_HOST_INIT);
    hf->icp_gp[3]      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR,  QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE);
    hf->icp_gp9        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP9_API_VERSION);
    for (uint32_t k = 0U; k < 8U; k++) {
        hf->icp_csr[k] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR, k * 4U);
    }
    hf->icp_c70        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0070U);
    hf->icp_c74        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0074U);
    hf->icp_c84        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0084U);
    hf->icp_c88        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0088U);
    hf->icp_c8c        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x008CU);
    hf->icp_c90        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0090U);
    for (uint32_t k = 0U; k < 4U; k++) {
        hf->icp_wd[k]  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_WD0, k * 4U);
    }
    hf->gcc_cam[0]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_BCR);
    hf->gcc_cam[1]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_AHB_CBCR);
    hf->gcc_cam[2]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_NRT_AHB_CBCR);
    hf->gcc_cam[3]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_RT_AHB_CBCR);
    hf->gcc_cam[4]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_HF_AXI_CBCR);
    hf->gcc_cam[5]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_SF_AXI_CBCR);
    hf->gcc_cam[6]     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_XO_CBCR);
    hf->camcc_icp_rcgr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_ICP_CLK_SRC);
    hf->camcc_icp_cbcr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_ICP_CBCR);
    hf->camcc_icp_ahb  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_ICP_AHB_CBCR);
    hf->camcc_drv_ahb  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_DRV_AHB_CBCR);
    hf->camcc_slow_rcgr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_SLOW_AHB_RCGR);
    hf->camcc_slow_cfg = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_SLOW_AHB_RCGR + 4U);
    hf->camcc_fast_cfg = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_FAST_AHB_RCGR + 4U);
    hf->camcc_camnoc_cfg = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_AXI_RCGR + 4U);
    hf->camcc_core_ahb_rb = p->bringup.core_ahb_rb;
    if (p->icp.mem.qtbl_va) {
        const volatile QcomCamHfiQHdr *q0h = &p->icp.mem.qtbl_va->qhdr[0];
        hf->icp_q0_hdr[0] = q0h->qhdr_status;
        hf->icp_q0_hdr[1] = q0h->qhdr_start_addr;
        hf->icp_q0_hdr[2] = q0h->qhdr_type;
        hf->icp_q0_hdr[3] = q0h->qhdr_q_size;
        hf->icp_q0_hdr[4] = q0h->qhdr_rx_req;
        hf->icp_q0_hdr[5] = q0h->qhdr_write_idx;
        for (uint32_t q = 0U; q < 3U; q++) {
            const volatile QcomCamHfiQHdr *qh = &p->icp.mem.qtbl_va->qhdr[q];
            hf->icp_q_r[q] = qh->qhdr_read_idx;
            hf->icp_q_w[q] = qh->qhdr_write_idx;
        }
    }
    if (p->icp.mem.q0_cmd_va) {
        hf->icp_q0_w[0] = p->icp.mem.q0_cmd_va[0];
        hf->icp_q0_w[1] = p->icp.mem.q0_cmd_va[1];
    }
    hf->icp_q2_recs = 0U;
    hf->icp_q2_text[0] = '\0';
    if (p->icp.mem.q2_dbg_va) {
        const uint32_t w2 = hf->icp_q_w[2];
        const uint32_t raw_n = (w2 < 16U) ? w2 : 16U;
        for (uint32_t k = 0U; k < raw_n; k++) {
            hf->icp_q2_raw[k] = p->icp.mem.q2_dbg_va[k];
        }
        /* Copy printable ASCII runs from Q2 directly BEFORE draining (works regardless of HFI framing). */
        const uint32_t nbytes = (w2 > 0U && w2 <= 0x6400U) ? (w2 * 4U) : 0U;
        const uint8_t *q2b = (const uint8_t *)p->icp.mem.q2_dbg_va;
        uint32_t outp = 0U;
        int prev_sep = 1;
        for (uint32_t bi = 0U; bi < nbytes && outp + 1U < (uint32_t)sizeof(hf->icp_q2_text); bi++) {
            const uint8_t c = q2b[bi];
            if (c >= 0x20U && c <= 0x7EU) {
                hf->icp_q2_text[outp++] = (char)c;
                prev_sep = 0;
            } else if (!prev_sep) {
                hf->icp_q2_text[outp++] = '|';
                prev_sep = 1;
            }
        }
        hf->icp_q2_text[outp] = '\0';
        QcomCamIcpDbgRecord recs[4];
        uint32_t cnt = 0U;
        if (qcom_cam_icp_drain_debug_queue(&p->icp, recs, 4U, &cnt) == QCOM_CAM_ICP_OK) {
            hf->icp_q2_recs = cnt;
        }
    }
    if (p->smmu_ready) {
        QcomCamSmmuFaultInfo fi;
        if (qcom_cam_smmu_read_fault(&p->smmu, QCOM_CAM_SMMU_CB_ICP, 0, &fi) == QCOM_CAM_SMMU_OK) {
            hf->smmu_fsr[QCOM_CAM_SMMU_CB_ICP]    = fi.fsr;
            hf->smmu_fsynr0[QCOM_CAM_SMMU_CB_ICP] = fi.fsynr0;
            hf->smmu_far[QCOM_CAM_SMMU_CB_ICP]    = fi.far;
            hf->smmu_snap_valid = 1U;
        }
    }
    hf->icp_snap_valid = 1U;
}

/* ============================================================================
 * Pure-Hardware Titan 780 Zero-Copy Lifecycle (SMMU + CAMNOC + RT-CDM + ICP)
 * ============================================================================ */

int qcom_cam_pipeline_boot_icp(QcomCamPipeline *p, const QcomCamIcpPilOps *icp_pil,
                               const QcomCamIcpMemMap *icp_mem, QcomCamClkCorner corner)
{
    if (!p || !icp_pil || !icp_mem) return -1;
    if (p->icp_ready && p->icp.booted) return 0;

    QcomCamIcpEventCallbacks cbs;
    pipe_zero(&cbs, sizeof(cbs));
    cbs.ctx               = p;
    cbs.on_config_io_done = pipeline_icp_on_config_io_done;
    cbs.on_frame_done     = pipeline_icp_on_frame_done;
    cbs.on_destroy_done   = pipeline_icp_on_destroy_done;

    if (qcom_cam_icp_init(&p->icp, &p->ops, icp_pil, icp_mem, &cbs) != QCOM_CAM_ICP_OK) {
        p->icp_boot_rc = -2;
        return -2;
    }

    /* Exact Xiaomi 13 camera.ko cam_icp_mgr_hw_open order (0x110c90 -> 0x110f40 -> 0x111120 -> 0x11150c):
     * Enable BPS0 and IPE0 GDSCs + clocks BEFORE booting CAMERA_ICP.mbn and signaling GP_2 = 1!
     * Proven from CAMERA_ICP.elf disassembly: ICPHostInterface_driverTask calls IpeBpsDomainCreate ->
     * HighLevelDriverInit -> CtrModuleInit -> InitBpsModule/InitIpeModule -> HardwareDriver_Init ->
     * CDMInit/ResetHw on BPS0/IPE0 MMIO immediately after icphostinterface.c:811, BEFORE entering
     * vSYS_WaitForSignal() to read HFI_CMD_SYS_INIT from Q0. Without BPS0/IPE0 powered, FW hangs
     * in ResetHw and never acknowledges SYS_INIT. */
    pipe_trace(p, 26U, (uint32_t)corner, 0U);
    if (qcom_cam_hw_enable_bps(&p->ops, corner, NULL, NULL) != 0) {
        p->icp_ready = 0U;
        p->icp_boot_rc = -52;
        return -5;
    }
    pipe_trace(p, 27U, (uint32_t)corner, 0U);
    /* 4096x3072, 4000x3000 and 3648x2736 at 30 fps take 31 ms of every 33 ms at 575 MHz. The rails are voted for the
     * nominal corner since bring-up. */
    if (qcom_cam_hw_enable_ipe0(&p->ops, (p->three_rear != 0U) ? QCOM_CAM_CLK_NOMINAL : corner, NULL, NULL) != 0) {
        qcom_cam_hw_disable_bps(&p->ops);
        p->icp_ready = 0U;
        p->icp_boot_rc = -51;
        return -5;
    }

    /* The last close left a collapse request in CPAS_TOP. On Android it is lost with the Titan top power
     * domain, which stays on here, and firmware init of a core that is asked to collapse times out in
     * DMI_STATUS polling, after which every frame of the session fails. */
    qcom_cam_icp_cancel_core_collapse(&p->ops);

    pipe_trace(p, 22U, (uint32_t)corner, 0U);
    const int brc = qcom_cam_icp_boot(&p->icp, corner);
    p->icp_gp3_last = p->ops.rd32 ? p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE) : 0U;
    pipe_trace(p, 23U, (uint32_t)brc, p->icp_gp3_last);
    if (brc != QCOM_CAM_ICP_OK) {
        qcom_cam_hw_disable_ipe0(&p->ops);
        qcom_cam_hw_disable_bps(&p->ops);
        p->icp_boot_rc = -3;
        return -3;
    }
    pipe_trace(p, 24U, p->icp.fw_version, p->icp.api_version);
    if (qcom_cam_icp_sys_init(&p->icp) != QCOM_CAM_ICP_OK) {
        pipeline_snapshot_icp_diag(p);
        (void)qcom_cam_icp_shutdown(&p->icp, 0);
        qcom_cam_hw_disable_ipe0(&p->ops);
        qcom_cam_hw_disable_bps(&p->ops);
        p->icp_ready = 0U;
        p->icp_boot_rc = -41;
        return -4;
    }
    if (p->ops.rd32) {
        p->hw_fault.icp_h2i_imm = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_HOST2ICP_STATUS);
        p->hw_fault.icp_c50_imm = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0050U);
        p->hw_fault.icp_c54_imm = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0054U);
        p->hw_fault.icp_c80_imm = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CIRQ, 0x0080U);
    } else {
        p->hw_fault.icp_h2i_imm = 0U;
        p->hw_fault.icp_c50_imm = 0U;
        p->hw_fault.icp_c54_imm = 0U;
        p->hw_fault.icp_c80_imm = 0U;
    }
    pipeline_icp_poll_until_sys_init(p, 500000U); /* 500 ms SYS_INIT_DONE timeout */
    if (__atomic_load_n(&p->icp.sys_init_done, __ATOMIC_ACQUIRE) == 0U) {
        /* SYS_INIT never acknowledged: snapshot ICP + CB_ICP state before shutting down ICP. */
        p->icp_gp3_last = p->ops.rd32 ? p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE) : 0U;
        pipeline_snapshot_icp_diag(p);
        (void)qcom_cam_icp_shutdown(&p->icp, 0);
        qcom_cam_hw_disable_ipe0(&p->ops);
        qcom_cam_hw_disable_bps(&p->ops);
        p->icp_ready = 0U;
        p->icp_boot_rc = -42;
        return -4;
    }

    /* Mandatory Xiaomi 13 (fuxi) LPDDR5X HBB=16 UBWC 4.0 {0x7083, 0x1620f, 0x7083, 0x1620f} */
    pipe_trace(p, 25U, 1U, 0U);
    if (qcom_cam_icp_set_fuxi_lpddr5_ubwc(&p->icp) != QCOM_CAM_ICP_OK) {
        pipeline_snapshot_icp_diag(p);
        (void)qcom_cam_icp_shutdown(&p->icp, 0);
        qcom_cam_hw_disable_ipe0(&p->ops);
        qcom_cam_hw_disable_bps(&p->ops);
        p->icp_ready = 0U;
        p->icp_boot_rc = -43;
        return -4;
    }

    /* Hand IPE0 & BPS0 GDSC HW_CONTROL over to ICP firmware after SYS_INIT_DONE + UBWC config. */
    pipe_trace(p, 28U, QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0, 0U);
    if (qcom_cam_icp_core_handover_to_fw(&p->icp,
                                         QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0, 1) != QCOM_CAM_ICP_OK) {
        pipeline_snapshot_icp_diag(p);
        (void)qcom_cam_icp_shutdown(&p->icp, 0);
        qcom_cam_hw_disable_bps(&p->ops);
        qcom_cam_hw_disable_ipe0(&p->ops);
        p->icp_ready = 0U;
        p->icp_boot_rc = -53;
        return -5;
    }
    p->icp_ready = 1U;
    p->icp_boot_rc = 0;
    return 0;
}

void qcom_cam_pipeline_idle_icp(QcomCamPipeline *p)
{
    if (!p || !p->icp_ready) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        QcomCamStreamHwState *hw = &p->streams[i].hw;
        if (hw->icp_ipe_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, hw->icp_ipe_sess, (uint64_t)i);
            hw->icp_ipe_sess      = 0xFFFFFFFFU;
            hw->ipe_io_configured = 0U;
        }
        if (hw->icp_ipe_still_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, hw->icp_ipe_still_sess, (uint64_t)i);
            hw->icp_ipe_still_sess      = 0xFFFFFFFFU;
            hw->ipe_still_io_configured = 0U;
        }
        if (hw->icp_bps_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, hw->icp_bps_sess, (uint64_t)i);
            hw->icp_bps_sess      = 0xFFFFFFFFU;
            hw->bps_io_configured = 0U;
        }
    }
    pipeline_icp_poll_brief(p, 10000U); /* 10 ms destroy timeout */
    (void)qcom_cam_icp_core_reclaim_from_fw(&p->icp,
                                            QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0, 1);
    (void)qcom_cam_icp_shutdown(&p->icp, 1);
    qcom_cam_hw_disable_ipe0(&p->ops);
    qcom_cam_hw_disable_bps(&p->ops);
    p->icp_ready = 0U;
}

int qcom_cam_pipeline_init_hw_zero_copy_ex(QcomCamPipeline *p,
                                           const QcomCamSmmuMemOps *smmu_mem,
                                           const QcomCamIcpPilOps *icp_pil,
                                           const QcomCamIcpMemMap *icp_mem,
                                           QcomCamGyroWindowFn gyro_fn, void *gyro_ctx,
                                           QcomCamHwDoneFn done_fn, void *done_ctx,
                                           QcomCamHwInitStageFn stage_fn, void *stage_ctx)
{
    if (!p || !smmu_mem) return -1;
    p->gyro_fn  = gyro_fn;
    p->gyro_ctx = gyro_ctx;
    p->done_fn  = done_fn;
    p->done_ctx = done_ctx;

    /* 1. Initialize 4-CB Stage-1 4 KiB SMMU (CB_IFE, CB_ICP, CB_CDM, CB_JPEG, all 9 SIDs) */
    if (!p->smmu_ready) {
        const int src = qcom_cam_smmu_init(&p->smmu, &p->ops, smmu_mem);
        if (src != QCOM_CAM_SMMU_OK) {
            return src;
        }
        p->smmu_ready      = 1U;
        p->smmu_cb         = (uint32_t)p->smmu.domains[QCOM_CAM_SMMU_CB_IFE].cb_idx;
        p->bringup.smmu_cb = p->smmu_cb;
    }
    if (stage_fn) stage_fn(stage_ctx, 12);

    /* 2. Program 13-NIU CAMNOC static QoS & SmartQoS baseline */
    (void)qcom_cam_camnoc_init_qos(&p->ops, &p->camnoc_qos);
    if (stage_fn) stage_fn(stage_ctx, 13);

    /* 3. Initialize all 5 standalone RT-CDM 2.1 engines (0x0AC25000..0x0AC29000) */
    uint32_t cdm_ok = 0U;
    for (uint32_t c = 0U; c < 5U; c++) {
        if (qcom_cam_cdm_init(&p->cdm[c], &p->ops, QCOM_CAM_REG_RT_CDM0 + c, NULL,
                              pipeline_dma_wmb, p) == 0) {
            cdm_ok++;
        }
    }
    p->cdm_ready = (cdm_ok >= 3U) ? 1U : 0U;
    if (!p->cdm_ready) {
        return -20;
    }
    if (stage_fn) stage_fn(stage_ctx, 14);

    qcom_cam_ife780_router_init(&p->ife_router);

    /* 4. Optional ICP v2 TZ PIL boot (non-fatal if absent -> Path B Direct-IFE zero-copy runs!) */
    if (icp_pil && icp_mem) {
        (void)qcom_cam_pipeline_boot_icp(p, icp_pil, icp_mem, QCOM_CAM_CLK_SVS);
    }
    return 0;
}

int qcom_cam_pipeline_init_hw_zero_copy(QcomCamPipeline *p,
                                        const QcomCamSmmuMemOps *smmu_mem,
                                        const QcomCamIcpPilOps *icp_pil,
                                        const QcomCamIcpMemMap *icp_mem,
                                        QcomCamGyroWindowFn gyro_fn, void *gyro_ctx,
                                        QcomCamHwDoneFn done_fn, void *done_ctx)
{
    return qcom_cam_pipeline_init_hw_zero_copy_ex(p, smmu_mem, icp_pil, icp_mem,
                                                  gyro_fn, gyro_ctx, done_fn, done_ctx,
                                                  NULL, NULL);
}

void qcom_cam_pipeline_teardown_hw_zero_copy(QcomCamPipeline *p)
{
    if (!p) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        qcom_cam_pipeline_stop_hw_zero_copy(p, i);
    }
    qcom_cam_pipeline_idle_icp(p);
    if (p->smmu_ready) {
        qcom_cam_smmu_teardown(&p->smmu);
        p->smmu_ready = 0U;
        p->smmu_cb    = 0xFFFFFFFFU;
    }
    p->cdm_ready = 0U;
}

int qcom_cam_pipeline_attach_hw_workspace(QcomCamPipeline *p, uint32_t idx,
                                          const QcomCamStreamHwBuffers *bufs)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !bufs) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return -4;
    if (bufs->scratch_y_iova == 0ULL || bufs->scratch_uv_iova == 0ULL ||
        !bufs->cdm_va[0] || bufs->cdm_iova[0] == 0U || bufs->cdm_cap_words < 256U) {
        return -2;
    }
    s->hw.bufs = *bufs;
    return 0;
}

void qcom_cam_pipeline_detach_hw_workspace(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return;
    pipe_zero(&s->hw.bufs, sizeof(s->hw.bufs));
}

int qcom_cam_pipeline_start_hw_zero_copy(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !p->powered_up || !p->smmu_ready || !p->cdm_ready) {
        return -1;
    }
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, mode);
    if (!d || !m) return -2;
    if (hw->bufs.scratch_y_iova == 0ULL || !hw->bufs.cdm_va[0]) return -3;
    if (pipeline_sensor_is_streaming(p, s->sensor_id, idx)) return -6;
    if (__atomic_exchange_n(&s->streaming, 1, __ATOMIC_ACQ_REL) != 0) return 0;

    s->mode_id = mode;
    /* Acquire sensor-dedicated rails/MCLK/CSIPHY only; Full CSID0/1/2 + IFE0/1/2 + IFE_LITE clocks
     * are reference-counted dynamically from the allocated QcomCamIfe780Route below! */
    if (qcom_cam_hw_sensor_power_get_ex(&p->ops, &p->power, (uint32_t)s->sensor_id, 0) != 0) {
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -7;
    }
    p->sensors_awake = 1U;

    /* 1. Dynamic 4-Sensor -> Full IFE0/1/2 / Dual-IFE (>3264 px) / IFE_LITE router */
    if (qcom_cam_ife780_router_alloc(&p->ife_router, s->sensor_id, m, 1, &hw->route) != 0) {
        qcom_cam_hw_sensor_power_put_ex(&p->ops, &p->power, (uint32_t)s->sensor_id, 0);
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -8;
    }
    if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_FORCE_SINGLE_IFE) != 0U &&
        hw->route.is_dual_ife) {
        QcomCamIfe780Route sec_only;
        pipe_zero(&sec_only, sizeof(sec_only));
        sec_only.primary = hw->route.secondary;
        qcom_cam_ife780_router_free(&p->ife_router, &sec_only);
        hw->route.is_dual_ife = 0U;
    }

    /* 2. Select execution path:
     *    - IFE_LITE (4th concurrent camera) -> Path C (RDI -> BPS 680 -> IPE 680)
     *    - High-speed >= 120 fps OR ICP unavailable -> Path B (Direct Full IFE DISPLAY_FULL WM[4..5])
     *    - Default Preview / Photo / Video <= 60 fps -> Path A (Full/Dual IFE -> UBWC TP10 -> IPE 680) */
    if (hw->route.is_lite) {
        hw->exec_path = QCOM_CAM_HW_PATH_C_BPS_STILL;
    } else if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_FORCE_PATH_B) != 0U ||
               m->max_fps >= 120U || !p->icp_ready ||
               hw->bufs.tp10_slots < 2U || hw->bufs.tp10_iova[0] == 0ULL || !hw->bufs.icp_work_va) {
        hw->exec_path = QCOM_CAM_HW_PATH_B_IFE_DIR;
    } else {
        hw->exec_path = QCOM_CAM_HW_PATH_A_IFE_IPE;
    }

    /* 3. Reference-count exact allocated CSID/IFE0..2/IFE_LITE clocks & GDSCs + scale Bus PLLs & BCM */
    const QcomCamClkCorner corner = hw->route.recommended_corner;
    pipe_trace(p, 31U, (uint32_t)hw->exec_path, hw->route.primary.ife_idx);
    if (qcom_cam_hw_ife_route_power_get(&p->ops, &p->power,
                                        hw->route.is_lite ? 1 : 0,
                                        hw->route.primary.ife_idx,
                                        hw->route.is_dual_ife ? 1 : 0,
                                        hw->route.secondary.ife_idx,
                                        corner) != 0) {
        qcom_cam_ife780_router_free(&p->ife_router, &hw->route);
        qcom_cam_hw_sensor_power_put_ex(&p->ops, &p->power, (uint32_t)s->sensor_id, 0);
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -8;
    }
    (void)qcom_cam_hw_set_bus_clocks(&p->ops, corner);
    hw->hf_steady = 0U;
    pipeline_vote_hf_bandwidth(p);

    /* 4. Enable CSIPHY & configure Full CSID IPP (with 19.2 MHz QTimer SOF latch) or IFE_LITE RDI */
    const uint8_t active_lanes = (m->csi_lanes != 0U) ? m->csi_lanes : d->csi_lanes;
    const uint8_t active_dt    = (m->raw_dt != 0U) ? m->raw_dt : CSID780_DT_RAW10;
    if (d->is_cphy) {
        qcom_cam_csiphy_enable_cphy(&p->ops, d->csiphy_region);
    } else if (m->settle_cnt != 0U) {
        qcom_cam_csiphy_enable_with_settle(&p->ops, d->csiphy_region, active_lanes, d->lane_pos, m->settle_cnt);
    } else {
        qcom_cam_csiphy_enable(&p->ops, d->csiphy_region, active_lanes, d->lane_pos,
                               m->link_freq_hz, CSIPHY_SM8550_DEFAULT_TIMER);
    }

    hw->hw_active             = 1U;
    hw->cdm_bank              = 0U;
    hw->tp10_hw_slot          = 0U;
    hw->tp10_open_mask        = 1U;
    hw->tp10_ready_slot       = 0U;
    hw->tp10_armed_slot       = 0U;
    hw->tp10_next_armed       = 0U;
    hw->ife_next_armed        = 0U;
    hw->cdm_seq               = 0U;
    hw->armed_ife_is_scratch  = 1U;
    hw->tp10_submit_mask      = 0U;
    hw->sof_steps             = 0U;
    hw->fll_set               = 0U;
    hw->arm_cnt               = 0U;
    hw->arm_sof               = 0U;
    hw->arm_none              = 0U;
    hw->arm_pending           = 0U;
    hw->arm_rc                = 0;
    hw->done_unarmed          = 0U;
    hw->done_same             = 0U;
    hw->done_slot             = 0U;
    hw->pending_events        = 0U;
    hw->pending_still_active  = 0U;
    hw->active_ife_is_scratch = 1U;
    hw->ipe_io_configured     = 0U;
    hw->ipe_still_io_configured = 0U;
    hw->ipe_still_failed      = 0U;
    hw->still_ipe_ok          = 0U;
    hw->still_ipe_bad         = 0U;
    hw->still_ipe_err         = 0U;
    hw->still_ipe_us          = 0U;
    hw->tnr_active            = 0U;
    for (uint32_t k = 0U; k < 4U; k++) {
        hw->inflight_ipe_valid[k]       = 0U;
        hw->inflight_ipe_scratch[k]     = 0U;
        hw->inflight_ipe_tp10_slot[k]   = 0U;
        hw->inflight_ipe_is_bps_still[k] = 0U;
    }
    hw->ipe_pair[0].left = 0U;
    hw->ipe_pair[1].left = 0U;
    s->hw_frames     = 0U;
    s->pd_frames     = 0U;
    s->sensor_wr_ok  = 0U;
    s->sensor_wr_err = 0U;
    s->pd_hw_slot    = 0U;
    __atomic_store_n(&s->pd_latest_slot, (s->pd_ring_count >= 3U) ? 1U : 0U, __ATOMIC_RELEASE);
    s->pd_cpu_slot   = (s->pd_ring_count >= 3U) ? 2U : 0U;
    s->pd_rdi_irq_last = 0U;
    const int has_pd = qcom_cam_sensor_mode_pd_info(s->sensor_id, m, &s->pd_mode);
    const uint32_t start_dbg2 = __atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE);
    const int pd_active = (has_pd && !hw->route.is_lite && s->pd_ring_count >= 2U &&
                           s->pd_pa[0] != 0ULL && s->pd_pa[1] != 0ULL &&
                           s->pd_bytes >= s->pd_mode.pd_bytes &&
                           (start_dbg2 & QCOM_CAM_DBG2_NO_PD) == 0U) ? 1 : 0;
    s->pd_active     = (uint8_t)pd_active;
    hw->caf_active   = (qcom_cam_sensor_has_vcm(s->sensor_id) && !hw->route.is_lite && !hw->route.is_dual_ife &&
                        hw->bufs.lut_va != NULL && hw->bufs.lut_iova != 0U &&
                        hw->bufs.stats_va != NULL && hw->bufs.stats_iova != 0ULL &&
                        hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES &&
                        (start_dbg2 & QCOM_CAM_DBG2_NO_CAF) == 0U &&
                        (__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_NO_STATS) == 0U) ? 1U : 0U;
    hw->caf_since_pd = 0U;
    __atomic_store_n(&s->rst_done, 0, __ATOMIC_RELEASE);

    /* Reset 3A/AFD/EIS while preserving user lock/bias/antibanding preferences */
    const uint8_t  ae_auto   = s->ae.auto_enabled;
    const uint8_t  ae_locked = s->ae.locked;
    const int32_t  ae_bias   = s->ae.ev_bias_q8;
    const uint8_t  awb_lock  = s->awb.locked;
    const uint8_t  awb_man   = s->awb.manual_gains;
    const uint32_t awb_mr    = s->awb.manual_r_q12;
    const uint32_t awb_mg    = s->awb.manual_g_q12;
    const uint32_t awb_mb    = s->awb.manual_b_q12;
    qcom_cam_ae_init(&s->ae, s->sensor_id, s->mode_id, s->ae.antiband);
    s->sensor_temp_valid = 0U;
    s->ae.auto_enabled = ae_auto;
    s->ae.locked       = ae_locked;
    s->ae.ev_bias_q8   = ae_bias;
    qcom_cam_awb_init(&s->awb, s->sensor_id);
    s->awb.locked       = awb_lock;
    s->awb.manual_gains = awb_man;
    if (awb_man) qcom_cam_awb_set_manual_gains(&s->awb, awb_mr, awb_mg, awb_mb);
    sync_stream_isp_calibration(p, idx);
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, 0U);
    pipeline_exposure_reset(s);
    qcom_cam_ife780_afd_init(&hw->afd);
    qcom_cam_eis_init(&hw->eis, s->sensor_id, 6554U, 20000000ULL);
    hw->hall_cnt        = 0U;
    hw->hall_meta_ts_ns = 0ULL;
    hw->motion_meta_ts_ns = 0ULL;
    pipe_zero(hw->tp10_sof, sizeof(hw->tp10_sof));
    pipeline_pack_stream_luts(p, idx);

    if (!hw->route.is_lite) {
        if (hw->route.is_dual_ife) {
            (void)qcom_cam_ife780_compute_stripes(m->raw_width, m->raw_height, m->raw_width, m->raw_height,
                                                  (hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE) ? 1 : 0,
                                                  1, &hw->stripe_plan);
        }

        const uint32_t core_cnt = hw->route.is_dual_ife ? 2U : 1U;
        /* Exact Titan 780 CSID780_BUF_DONE_IRQ_MASK (0x0090) bits for hardwired Full-IFE comp_grps
         * (verified verbatim in camera.ko vfe780_bus_hw_info WM[0..26].comp_grp & cam_vfe_bus_ver3_start_vfe_out):
         *   0=VIDEO_FULL, 1=DISPLAY_FULL, 2=FD, 3=LTM, 4=BE0, 6=AWB_BG, 7=CAF, 9=RS16, 10=IHIST. */
        const uint32_t pri_bd_mask =
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_VIDEO_FULL) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_DISPLAY_FULL) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_FD) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_LTM_RAW) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_STATS_BE0) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_STATS_BG) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_STATS_CAF) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_STATS_RS) |
            CSID780_FULL_BUF_DONE_COMP(IFE780_COMP_GRP_STATS_IHIST) |
            (pd_active ? CSID780_FULL_BUF_DONE_RDI(1U) : 0U); /* Official CSID1 +0x90 = 0xE7FF has bit 15 set */
        pipe_trace(p, 32U, core_cnt, hw->route.primary.vfe_region);
        /* TMP_CAMDBG: arm VFE0 PERF_COUNT_0/1 right before CSID0 starts */
        if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_ENABLE_PERF) != 0U && p->ops.wr32) {
            const uint32_t pc0 = __atomic_load_n(&p->dbg_perf0, __ATOMIC_ACQUIRE);
            const uint32_t pc1 = __atomic_load_n(&p->dbg_perf1, __ATOMIC_ACQUIRE);
            if (pc0 != 0U) p->ops.wr32(p->ops.ctx, hw->route.primary.vfe_region, 0x0100U, pc0);
            if (pc1 != 0U) p->ops.wr32(p->ops.ctx, hw->route.primary.vfe_region, 0x0118U, pc1);
        }

        for (uint32_t c = 0U; c < core_cnt; c++) {
            const QcomCamIfe780CoreDesc *core = (c == 0U) ? &hw->route.primary : &hw->route.secondary;
            const uint8_t sync_mode = hw->route.is_dual_ife ? ((c == 0U) ? 1U : 2U) : 0U;
            const uint8_t peer_idx  = hw->route.is_dual_ife
                                          ? ((c == 0U) ? hw->route.secondary.ife_idx : hw->route.primary.ife_idx)
                                          : 0U;
            /* Exact cam_ife_csid_ver2_init_hw & live Xiaomi 13 MMIO readback:
             * Only Master CSID (c == 0) enables BUF_DONE_IRQ_MASK (0x0090); Slave CSID keeps 0x0! */
            qcom_cam_csid_set_wrapper_cfg(&p->ops, core->ife_idx, sync_mode, peer_idx);
            const uint32_t csid_bd = (c == 0U) ? pri_bd_mask : 0U;
            (void)qcom_cam_csid_reset_ex(&p->ops, core->csid_region, 0, 1, 0, 0U, csid_bd, &s->rst_done, &s->csid_ver);
            const int vrc = qcom_cam_ife780_reset(&p->ops, core->vfe_region);
            if (c == 0U) {
                p->hw_fault.vfe_rst_rc      = vrc;
                p->hw_fault.vfe_top_st0_rst = p->ops.rd32(p->ops.ctx, core->vfe_region, IFE780_TOP_IRQ_STATUS_0);
            }
        }

        /* Seed initial frame target (queued IOSurface if ready for Path B, else scratch_sink) */
        QcomCamZeroCopyTarget init_tgt;
        if (hw->exec_path == QCOM_CAM_HW_PATH_B_IFE_DIR && pipeline_pop_zc_target(hw, &init_tgt)) {
            hw->active_ife_target     = init_tgt;
            hw->active_ife_is_scratch = 0U;
        } else {
            pipeline_make_scratch_target(hw, m, &init_tgt);
            hw->active_ife_target     = init_tgt;
            hw->active_ife_is_scratch = 1U;
        }

        /* Exact SM8550 camera.ko cam_ife_hw_mgr_start_hw order: program IFE780 modules + BUS_WR WMs
         * via RT-CDM FIRST, then start CSID780 IPP (CFG0 -> CFG1 -> EN -> RUP_AUP -> RX -> RESUME_FRAME)! */
        pipe_trace(p, 33U, (uint32_t)hw->exec_path, hw->route.primary.ife_idx);
        const int crc = pipeline_emit_and_submit_ife_cdm(p, idx, 1, &hw->active_ife_target, 0U);
        pipe_trace(p, 34U, (uint32_t)crc, (uint32_t)p->icp_ready);
        if (crc != 0) {
            hw->hw_active = 0U;
            qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);
            qcom_cam_hw_ife_route_power_put(&p->ops, &p->power,
                                            hw->route.is_lite ? 1 : 0,
                                            hw->route.primary.ife_idx,
                                            hw->route.is_dual_ife ? 1 : 0,
                                            hw->route.secondary.ife_idx);
            qcom_cam_ife780_router_free(&p->ife_router, &hw->route);
            qcom_cam_hw_sensor_power_put_ex(&p->ops, &p->power, (uint32_t)s->sensor_id, 0);
            __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
            return -9;
        }

        /* TMP_CAMDBG: arm VFE0 PERF_COUNT_0/1 right before CSID0 starts */
        if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_ENABLE_PERF) != 0U && p->ops.wr32) {
            const uint32_t pc0 = __atomic_load_n(&p->dbg_perf0, __ATOMIC_ACQUIRE);
            const uint32_t pc1 = __atomic_load_n(&p->dbg_perf1, __ATOMIC_ACQUIRE);
            if (pc0 != 0U) p->ops.wr32(p->ops.ctx, hw->route.primary.vfe_region, 0x0100U, pc0);
            if (pc1 != 0U) p->ops.wr32(p->ops.ctx, hw->route.primary.vfe_region, 0x0118U, pc1);
        }

        /* Exact live Xiaomi 13 SM8550 Dual-IFE CSID start sequence (cam_ife_csid_ver2_start):
         *   - Always program H_CROP, V_CROP, DROP_H_EN (CFG1 = 0x17000) & FMT_MEAS_CFG0/1 on BOTH Single & Dual IFE
         *   - On Dual-IFE: configure Slave (c=1, dual_sync_mode=2, CTRL=0x0C, no RUP_AUP, no RESUME) FIRST,
         *     then configure Master (c=0, dual_sync_mode=1, CTRL=0x08 -> RUP_AUP -> RX -> CTRL=0x09) SECOND! */
        for (uint32_t step = 0U; step < core_cnt; step++) {
            const uint32_t c = (core_cnt - 1U) - step;
            const QcomCamIfe780CoreDesc *core = (c == 0U) ? &hw->route.primary : &hw->route.secondary;
            QcomCamCsidPxlConfig pxl;
            pipe_zero(&pxl, sizeof(pxl));
            pxl.csiphy_id     = d->csiphy_id;
            pxl.lane_cnt      = active_lanes;
            pxl.lane_assign   = d->lane_assign;
            pxl.vc            = 0U;
            pxl.data_type     = active_dt;
            pxl.decode_format = (active_dt == CSID780_DT_RAW12) ? CSID780_DECODE_RAW12 : CSID780_DECODE_RAW10;
            pxl.is_cphy       = d->is_cphy;
            pxl.ts_stb_eof    = 0U; /* Latch 19.2 MHz QTimer on SOF */
            pxl.bayer_hw      = (uint8_t)qcom_cam_ife780_bayer_hw_phase(d->bayer_fmt);
            pxl.h_crop_en     = 1U;
            pxl.v_crop_en     = 1U;
            pxl.first_line    = 0U;
            pxl.last_line     = (uint16_t)(m->raw_height - 1U);
            pxl.full_width    = (uint16_t)m->raw_width;
            pxl.full_height   = (uint16_t)m->raw_height;
            if (hw->route.is_dual_ife) {
                const QcomCamIfe780StripeGeom *sg = (c == 0U) ? &hw->stripe_plan.left : &hw->stripe_plan.right;
                pxl.dual_sync_mode = (c == 0U) ? 1U : 2U; /* Master=1 (0x8->0x9), Slave=2 (0xC) */
                pxl.dual_core_idx  = (c == 0U) ? hw->route.secondary.ife_idx : hw->route.primary.ife_idx;
                pxl.first_pixel    = sg->csid_first_px;
                pxl.last_pixel     = sg->csid_last_px;
            } else {
                pxl.dual_sync_mode = 0U;
                pxl.dual_core_idx  = 0U;
                pxl.first_pixel    = 0U;
                pxl.last_pixel     = (uint16_t)(m->raw_width - 1U);
            }
            pxl.epoch0_line = (uint16_t)((m->raw_height > 1U) ? ((m->raw_height / 2U) - 1U) : 0U);
            (void)qcom_cam_csid_configure_pxl(&p->ops, core->csid_region, core->ife_idx, &pxl, 1, 1);
        }

        /* Wire PDAF RDI1 sideband on primary CSID/VFE when sensor supports PD and PD ring is attached */
        if (pd_active) {
            QcomCamCsidConfig pd_ccfg;
            pipe_zero(&pd_ccfg, sizeof(pd_ccfg));
            pd_ccfg.csiphy_id   = d->csiphy_id;
            pd_ccfg.lane_cnt    = active_lanes;
            pd_ccfg.lane_assign = d->lane_assign;
            pd_ccfg.rdi         = 1U;
            pd_ccfg.vc          = s->pd_mode.pd_vc;
            pd_ccfg.data_type   = s->pd_mode.pd_dt;
            pd_ccfg.is_cphy     = d->is_cphy;
            qcom_cam_csid_configure_rdi_aux(&p->ops, hw->route.primary.csid_region, &pd_ccfg, 1);
            if (qcom_cam_vfe_wm_start_ex(&p->ops, hw->route.primary.vfe_region, 0, d->rdi1_wm,
                                         s->pd_pa[0], s->pd_mode.pd_stride, s->pd_mode.pd_height) != 0) {
                s->pd_active = 0U;
            } else {
                /* The official full-IFE readback has BUS_CGC_OVERRIDE = 0; the WM start above sets it. */
                p->ops.wr32(p->ops.ctx, hw->route.primary.vfe_region, IFE780_BUS_CGC_OVERRIDE, 0U);
                qcom_cam_csid_rup_aup_mask(&p->ops, hw->route.primary.csid_region, 0x02U);
            }
        }

        /* Pre-initialize dedicated non-aliased TF22 TNR ring & IPE_RT handle for Path A.
         * Never alias hw->bufs.tp10_iova into tnr_ring! If no dedicated TNR buffers are attached,
         * leave tnr_active = 0 so IFE never overwrites a live IPE TNR reference frame. */
        if (hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE && p->icp_ready) {
            if (hw->bufs.tnr_slots >= 2U && hw->bufs.tnr_iova[0] != 0ULL && hw->bufs.tnr_iova[1] != 0ULL) {
                QcomCamIcpFrameBuffers tnr_slots[QCOM_CAM_IPE_TNR_RING_SLOTS];
                pipe_zero(tnr_slots, sizeof(tnr_slots));
                for (uint32_t k = 0U; k < QCOM_CAM_IPE_TNR_RING_SLOTS; k++) {
                    const uint32_t src_slot = k % hw->bufs.tnr_slots;
                    const uint64_t base = hw->bufs.tnr_iova[src_slot];
                    const uint64_t yd   = base + (uint64_t)hw->tp10_layout.y_meta_size;
                    const uint64_t uvm  = yd + (uint64_t)hw->tp10_layout.y_data_size;
                    const uint64_t uvd  = uvm + (uint64_t)hw->tp10_layout.uv_meta_size;
                    tnr_slots[k].metadataBufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(base);
                    tnr_slots[k].bufferPtr[0]         = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(yd);
                    tnr_slots[k].metadataBufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(uvm);
                    tnr_slots[k].bufferPtr[1]         = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(uvd);
                }
                qcom_cam_ipe_tnr_ring_init(&hw->tnr_ring, tnr_slots);
                hw->tnr_active = 1U;
            } else {
                qcom_cam_ipe_tnr_ring_init(&hw->tnr_ring, NULL);
                hw->tnr_active = 0U;
            }
            /* Peek real queued IOSurface if already present so IPE_CONFIG_IO isn't locked to scratch dims */
            QcomCamZeroCopyTarget ipe_init_tgt = init_tgt;
            (void)pipeline_peek_zc_target(hw, &ipe_init_tgt);
            pipe_trace(p, 35U, ipe_init_tgt.width, ipe_init_tgt.height);
            (void)pipeline_ensure_ipe_configured(p, idx, &ipe_init_tgt, 0, 0);
            pipe_trace(p, 36U, hw->icp_ipe_sess, hw->ipe_io_configured);
        }
    } else {
        /* Path C (IFE_LITE 4th concurrent camera): CSID_LITE -> VFE_LITE RDI0 -> BPS -> IPE */
        (void)qcom_cam_csid_reset_multi(&p->ops, hw->route.primary.csid_region, 1, 0x01U, &s->rst_done, &s->csid_ver);
        QcomCamCsidConfig ccfg;
        ccfg.csiphy_id   = d->csiphy_id;
        ccfg.lane_cnt    = active_lanes;
        ccfg.lane_assign = d->lane_assign;
        ccfg.rdi         = 0U;
        ccfg.vc          = 0U;
        ccfg.data_type   = active_dt;
        ccfg.is_cphy     = d->is_cphy;
        qcom_cam_csid_configure_multi(&p->ops, hw->route.primary.csid_region, hw->route.primary.ife_idx, 1, &ccfg, 1U, 1);
        /* Only start RDI0 WM when a real RAW10 capture buffer is attached (never feed NV12 scratch!) */
        if (s->raw_ring_count > 0U && s->dma_pa[0] != 0ULL) {
            (void)qcom_cam_vfe_wm_start_ex(&p->ops, hw->route.primary.vfe_region, 1, 0U,
                                           s->dma_pa[0], m->raw_stride, m->raw_height);
            qcom_cam_csid_rup_aup_mask(&p->ops, hw->route.primary.csid_region, 0x01U);
        }
    }

    /* 5. Per-master CCI reset, IMX800 LRC/QSC upload, Sensor Stream-On, OIS & VCM init */
    pipe_trace(p, 37U, (uint32_t)s->sensor_id, (uint32_t)s->mode_id);
    (void)qcom_cam_cci_reset_master(&p->ops, d->cci_region, d->cci_master,
                                    (int)p->bringup.cci_clk_37m5, QCOM_CAM_CCI_FAST);
    const uint8_t *lrc_ptr = NULL;
    const uint8_t *qsc_ptr = NULL;
    int lrc_ok = 0, qsc_ok = 0;
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && !p->power.imx800_sram_valid && p->pdaf_cal[0].spc_available) {
        if (p->pdaf_cal[0].lrc_valid) { lrc_ptr = p->pdaf_cal[0].lrc; lrc_ok = 1; }
        if (p->pdaf_cal[0].qsc_valid) { qsc_ptr = p->pdaf_cal[0].qsc; qsc_ok = 1; }
    } else if (s->sensor_id == QCOM_CAM_FRONT && p->front_qsc_valid) {
        qsc_ptr = p->front_qsc;
        qsc_ok  = 1;
    }
    (void)qcom_cam_sensor_start_stream_mode_cal(&p->ops, s->sensor_id, s->mode_id,
                                                lrc_ptr, lrc_ok, qsc_ptr, qsc_ok,
                                                &s->sensor_wr_ok, &s->sensor_wr_err);
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && s->sensor_wr_err == 0U && (lrc_ok || qsc_ok)) {
        p->power.imx800_sram_valid = 1U;
        if (lrc_ok) p->lrc_uploaded = 1U;
        if (qsc_ok) p->qsc_uploaded = 1U;
    }

    if (qcom_cam_sensor_has_ois(s->sensor_id)) {
        if (qcom_cam_ois_init(&p->ops, s->sensor_id, &p->eeprom[s->sensor_id],
                              &p->ois[s->sensor_id]) == 0U) {
            const QcomCamOisMode target_ois = qcom_cam_sensor_mode_is_still(s->mode_id)
                                                  ? QCOM_CAM_OIS_MODE_STILL
                                                  : QCOM_CAM_OIS_MODE_MOVIE;
            (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id, &p->ois[s->sensor_id], target_ois);
            pipeline_sync_ois_gyro_roles(p);
        }
    }

    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        if (qcom_cam_vcm_init(&p->ops, s->sensor_id) == 0U) {
            const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
            const int use_pdaf = (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
            qcom_cam_af_stream_start(&s->af, pipeline_peer_distance(p, idx), use_pdaf);
            if (s->af.auto_enabled || s->af.continuous) {
                qcom_cam_af_trigger_hybrid(&s->af, use_pdaf);
            }
            if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac, s->af.vcm_data_bits) == 0U) {
                (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                                  &p->eeprom[s->sensor_id], s->af.cur_dac);
            }
        }
    }

    pipeline_update_smart_qos(p);
    return 0;
}

/* camera.ko cam_hw_cdm_deinit (0x6c7e8..0x6ca10) at the end of a stream: pause the core, reset it and its FIFO, wait for
 * the reset. No command buffer is fetched afterwards, so the buffers may be unmapped and the IFE may lose its power.
 * An error not handled yet keeps its registers. */
static void pipeline_cdm_quiesce(QcomCamPipeline *p, const QcomCamStreamHwState *hw)
{
    if (!p->cdm_ready || hw->route.is_lite) return;
    for (uint32_t c = 0U; c < (hw->route.is_dual_ife ? 2U : 1U); c++) {
        QcomCamCdmEngine *eng = &p->cdm[pipeline_cdm_idx_for_region(c == 0U ? hw->route.primary.cdm_region
                                                                             : hw->route.secondary.cdm_region)];
        if (!qcom_cam_cdm_recover_error(eng)) (void)qcom_cam_cdm_pause_and_recover(eng, NULL);
    }
}

void qcom_cam_pipeline_stop_hw_zero_copy(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (!hw->hw_active) {
        qcom_cam_pipeline_stop(p, idx);
        return;
    }
    if (hw->flash_state != QCOM_CAM_FLASH_SEQ_IDLE || hw->flash_led != 0U) pipeline_flash_end(p, idx);
    if (__atomic_exchange_n(&s->streaming, 0, __ATOMIC_ACQ_REL) == 0) {
        hw->hw_active = 0U;
        return;
    }

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);

    /* Park AK7314 VCM soft-landing curve before standby */
    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        uint16_t final_dac = s->af.cur_dac;
        (void)qcom_cam_vcm_park_lens(&p->ops, s->sensor_id, s->af.cur_dac,
                                     s->af.vcm_data_bits, 0, &final_dac, NULL);
        s->af.cur_dac = final_dac;
        (void)qcom_cam_vcm_standby(&p->ops, s->sensor_id);
    }

    /* Turn off OIS and promote sibling shared-gyro master if active */
    if (qcom_cam_sensor_has_ois(s->sensor_id) && p->ois[s->sensor_id].chip != QCOM_CAM_OIS_NONE) {
        (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id,
                                         &p->ois[s->sensor_id], QCOM_CAM_OIS_MODE_OFF);
        p->ois[s->sensor_id].gyro_is_master = 0U;
        pipeline_sync_ois_gyro_roles(p);
    }

    qcom_cam_sensor_stop_stream(&p->ops, s->sensor_id);

    if (!hw->route.is_lite) {
        qcom_cam_csid_stop_pxl(&p->ops, hw->route.primary.csid_region, 0, 1);
        if (s->pd_active && d) {
            qcom_cam_vfe_wm_stop_ex(&p->ops, hw->route.primary.vfe_region, 0, d->rdi1_wm);
            qcom_cam_csid_stop_multi(&p->ops, hw->route.primary.csid_region, 0x02U);
            s->pd_active = 0U;
        }
        if (hw->route.is_dual_ife) {
            qcom_cam_csid_stop_pxl(&p->ops, hw->route.secondary.csid_region, 0, 1);
            qcom_cam_csid_set_wrapper_cfg(&p->ops, hw->route.secondary.ife_idx, 0U, 0U);
            qcom_cam_csid_set_wrapper_cfg(&p->ops, hw->route.primary.ife_idx, 0U, 0U);
        }
    } else {
        qcom_cam_vfe_wm_stop_ex(&p->ops, hw->route.primary.vfe_region, 1, 0U);
        qcom_cam_csid_stop_multi(&p->ops, hw->route.primary.csid_region, 0x01U);
    }
    pipeline_cdm_quiesce(p, hw);
    if (d) qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);

    /* Drain all in-flight IPE frames BEFORE destroying ICP handles or unmapping icp_work/tp10/scratch!
     * Prevents CB_ICP SMMU fault & Xtensa Exception 13 when flipping cameras or tearing down sessions. */
    if (p->icp_ready) {
        if (pipeline_ipe_has_inflight(hw)) {
            uint32_t waited_us = 0U;
            while (pipeline_ipe_has_inflight(hw) && waited_us < 150000U) {
                QcomCamIcpIrqEvent iev;
                if (qcom_cam_icp_handle_irq(&p->icp, &iev) != 0) {
                    continue;
                }
                if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 100U);
                waited_us += 100U;
            }
        }
        const uint32_t ipe_sess = hw->icp_ipe_sess;
        const uint32_t bps_sess = hw->icp_bps_sess;
        const uint32_t still_sess = hw->icp_ipe_still_sess;
        if (still_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, still_sess, (uint64_t)idx);
            pipeline_icp_poll_until_sess_ready(p, still_sess, QCOM_CAM_ICP_SESS_FREE, 25000U);
            hw->icp_ipe_still_sess      = 0xFFFFFFFFU;
            hw->ipe_still_io_configured = 0U;
        }
        if (ipe_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, ipe_sess, (uint64_t)idx);
            pipeline_icp_poll_until_sess_ready(p, ipe_sess, QCOM_CAM_ICP_SESS_FREE, 25000U);
            hw->icp_ipe_sess      = 0xFFFFFFFFU;
            hw->ipe_io_configured = 0U;
        }
        if (bps_sess < QCOM_CAM_ICP_MAX_SESSIONS) {
            (void)qcom_cam_icp_destroy_handle(&p->icp, bps_sess, (uint64_t)idx);
            pipeline_icp_poll_until_sess_ready(p, bps_sess, QCOM_CAM_ICP_SESS_FREE, 25000U);
            hw->icp_bps_sess      = 0xFFFFFFFFU;
            hw->bps_io_configured = 0U;
        }
    }

    /* Flush any in-flight, pre-armed, or queued targets with aborted status so SEL 82 never hangs */
    if (!hw->active_ife_is_scratch && hw->active_ife_target.y_iova != 0ULL) {
        (void)pipeline_done_push(p, idx, &hw->active_ife_target, -16);
        hw->active_ife_is_scratch = 1U;
    }
    if (hw->ife_next_armed) {
        if (!hw->armed_ife_is_scratch && hw->armed_ife_target.y_iova != 0ULL) {
            (void)pipeline_done_push(p, idx, &hw->armed_ife_target, -16);
        }
        hw->ife_next_armed       = 0U;
        hw->armed_ife_is_scratch = 1U;
    }
    hw->tp10_next_armed  = 0U;
    hw->tp10_submit_mask = 0U;
    for (uint32_t k = 0U; k < 4U; k++) {
        uint8_t expected = (__atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE) == QCOM_CAM_IPE_SLOT_RETRY)
                               ? QCOM_CAM_IPE_SLOT_RETRY : QCOM_CAM_IPE_SLOT_BUSY;
        if (__atomic_compare_exchange_n(&hw->inflight_ipe_valid[k], &expected, 2U,
                                        0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            const uint8_t is_scratch = hw->inflight_ipe_scratch[k];
            const QcomCamZeroCopyTarget tgt = hw->inflight_ipe[k];
            hw->inflight_ipe_scratch[k]      = 0U;
            hw->inflight_ipe_is_bps_still[k] = 0U;
            __atomic_store_n(&hw->inflight_ipe_valid[k], 0U, __ATOMIC_RELEASE);
            if (!is_scratch) {
                (void)pipeline_done_push(p, idx, &tgt, -16);
            }
        }
    }
    if (hw->pending_still_active) {
        hw->pending_still_active = 0U;
        (void)pipeline_done_push(p, idx, &hw->pending_still_target, -16);
    }
    qcom_cam_pipeline_flush_zc_queue(p, idx, -16);

    qcom_cam_hw_ife_route_power_put(&p->ops, &p->power,
                                    hw->route.is_lite ? 1 : 0,
                                    hw->route.primary.ife_idx,
                                    hw->route.is_dual_ife ? 1 : 0,
                                    hw->route.secondary.ife_idx);
    qcom_cam_ife780_router_free(&p->ife_router, &hw->route);
    hw->hw_active = 0U;
    hw->exec_path = QCOM_CAM_HW_PATH_NONE;
    qcom_cam_hw_sensor_power_put_ex(&p->ops, &p->power, (uint32_t)s->sensor_id, 0);
    pipeline_update_smart_qos(p);
    pipeline_vote_hf_bandwidth(p);
}

int qcom_cam_pipeline_queue_zc_target(QcomCamPipeline *p, uint32_t idx,
                                      const QcomCamZeroCopyTarget *target)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !target) return -1;
    if (target->y_iova == 0ULL || target->uv_iova == 0ULL ||
        target->width < 64U || target->height < 64U ||
        (target->y_stride & 15U) != 0U || (target->uv_stride & 15U) != 0U) {
        return -2;
    }
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    if (target->on_capture != 0U) {
        if (hw->still_count >= QCOM_CAM_STILL_QUEUE) return -3;
        hw->still_queue[(hw->still_head + hw->still_count) % QCOM_CAM_STILL_QUEUE] = *target;
        hw->still_count++;
        return 0;
    }
    if (hw->zc_count >= QCOM_CAM_ZC_QUEUE_CAP) return -3;
    hw->zc_queue[hw->zc_tail] = *target;
    hw->zc_tail = (hw->zc_tail + 1U) % QCOM_CAM_ZC_QUEUE_CAP;
    hw->zc_count++;
    return 0;
}

int qcom_cam_pipeline_attach_zc_video(QcomCamPipeline *p, uint32_t idx, uint64_t primary_cookie,
                                      uint64_t video_y_iova, uint64_t video_uv_iova,
                                      uint32_t video_y_stride, uint32_t video_uv_stride,
                                      uint32_t video_width, uint32_t video_height,
                                      uint32_t video_pixel_format, uint64_t video_job_cookie)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || primary_cookie == 0ULL) return -1;
    if (video_y_iova == 0ULL || video_uv_iova == 0ULL ||
        video_y_iova >= QCOM_CAM_SMMU_ICP_VA_LIMIT || video_uv_iova >= QCOM_CAM_SMMU_ICP_VA_LIMIT ||
        video_width < 64U || video_height < 64U ||
        (video_y_stride & 15U) != 0U || (video_uv_stride & 15U) != 0U) {
        return -2;
    }
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    for (uint32_t k = 0U; k < hw->zc_count; k++) {
        const uint32_t pos = (hw->zc_head + k) % QCOM_CAM_ZC_QUEUE_CAP;
        QcomCamZeroCopyTarget *t = &hw->zc_queue[pos];
        if (t->job_cookie == primary_cookie && t->video_y_iova == 0ULL) {
            t->video_y_iova       = video_y_iova;
            t->video_uv_iova      = video_uv_iova;
            t->video_y_stride     = video_y_stride;
            t->video_uv_stride    = video_uv_stride;
            t->video_width        = video_width;
            t->video_height       = video_height;
            t->video_pixel_format = video_pixel_format;
            t->video_job_cookie   = video_job_cookie;
            return 0;
        }
    }
    return -3;
}

void qcom_cam_pipeline_flush_zc_queue(QcomCamPipeline *p, uint32_t idx, int status)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    QcomCamZeroCopyTarget tgt;
    while (pipeline_pop_zc_target(hw, &tgt)) {
        (void)pipeline_done_push(p, idx, &tgt, (int32_t)status);
    }
    hw->still_plan_cnt  = 0U;
    hw->still_plan_next = 0U;
    hw->still_expect    = 0U;
    while (pipeline_pop_still_target(hw, &tgt)) {
        (void)pipeline_done_push(p, idx, &tgt, (int32_t)status);
    }
}

int qcom_cam_pipeline_capture_stills(QcomCamPipeline *p, uint32_t idx,
                                     const QcomCamStillFrame *frames, uint32_t count, uint32_t flash)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !frames || count == 0U || count > QCOM_CAM_STILL_FRAMES) return -1;
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    if (hw->hw_active == 0U || hw->exec_path != QCOM_CAM_HW_PATH_A_IFE_IPE) return -2;
    if (hw->flash_state != QCOM_CAM_FLASH_SEQ_IDLE) pipeline_flash_end(p, idx);
    hw->still_gen++;
    hw->still_try = 0U;
    memcpy(hw->still_plan, frames, count * sizeof(frames[0]));
    pipe_zero(hw->exp_still, sizeof(hw->exp_still));
    hw->still_plan_next = 0U;
    hw->still_expect    = 1U;
    hw->still_plan_cnt  = count;
    if ((flash & 1U) != 0U && p->flash_led != NULL && p->streams[idx].sensor_id != QCOM_CAM_FRONT &&
        __atomic_load_n(&p->flash_limit_ma, __ATOMIC_ACQUIRE) != 0U && hw->meter_last.exposure != 0ULL) {
        /* The frames wait for the metering */
        memcpy(hw->flash_frames, hw->still_plan, sizeof(hw->flash_frames));
        hw->flash_frame_cnt = count;
        hw->still_plan_cnt  = 0U;
        hw->still_expect    = 0U;
        hw->flash_wait_af   = ((flash & 2U) != 0U) ? 1U : 0U;
        hw->flash_state     = QCOM_CAM_FLASH_SEQ_START;
    }
    return 0;
}

int qcom_cam_pipeline_frame_exposure(const QcomCamPipeline *p, uint32_t idx, uint64_t sof_qtimer,
                                     QcomCamAePending *out)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out || sof_qtimer == 0ULL) return -1;
    const QcomCamStreamHwState *hw = &p->streams[idx].hw;
    for (uint32_t k = 0U; k < QCOM_CAM_EXP_HIST; k++) {
        if (hw->exp_sof[k] == sof_qtimer && hw->exp_hist[k].shutter_lines != 0U) {
            *out = hw->exp_hist[k];
            return 0;
        }
    }
    return -1;
}

int qcom_cam_pipeline_submit_bps_still(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamZeroCopyTarget *target,
                                       uint64_t raw_iova, uint32_t raw_stride)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !target || target->y_iova == 0ULL || target->uv_iova == 0ULL) {
        return -1;
    }
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!d || !m) return -2;

    /* Guard against overwriting an in-flight BPS still target (leaks DMA/callback!) */
    if (hw->pending_still_active) {
        return -16; /* -EBUSY */
    }

    /* Never feed NV12 scratch_y_iova as MIPI_RAW10 into BPS!
     * Require a genuine RAW10 RDI capture buffer AND a dedicated BPS TP10 output buffer. */
    if (raw_iova == 0ULL) {
        if (!hw->route.is_lite) {
            return qcom_cam_pipeline_queue_zc_target(p, idx, target);
        }
        return -2;
    }

    /* If ICP/BPS unavailable or no dedicated BPS TP10 output buffer, route Full IFE still to queue */
    if (!p->icp_ready || !hw->bufs.icp_work_va || hw->bufs.icp_work_bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES ||
        hw->bufs.bps_tp10_iova == 0ULL) {
        if (!hw->route.is_lite) {
            return qcom_cam_pipeline_queue_zc_target(p, idx, target);
        }
        return -3;
    }

    if (hw->tp10_layout.total_bytes == 0U) {
        (void)qcom_cam_ife780_calc_ubwc_planes(IFE780_FMT_UBWC_TP10, m->raw_width, m->raw_height, 0U, &hw->tp10_layout);
    }

    /* 1. Build BPS 680 job config (real MIPI RAW10 -> dedicated UBWC 4.0 TP10 buffer for IPE STILL_OUT) */
    const uint32_t tp0 = (uint32_t)hw->bufs.bps_tp10_iova;
    QcomCamBpsJobCfg bcfg;
    pipe_zero(&bcfg, sizeof(bcfg));
    bcfg.sensor_id       = s->sensor_id;
    bcfg.color_std       = pipeline_ipe_color_std(&s->isp_cfg, target->pixel_format);
    bcfg.raw_format      = QCOM_CAM_ICP_FMT_MIPI_10;
    bcfg.bayer_order     = qcom_cam_ife780_bayer_hw_phase(d->bayer_fmt);
    bcfg.raw_width       = m->raw_width;
    bcfg.raw_height      = m->raw_height;
    bcfg.raw_stride      = raw_stride ? raw_stride : m->raw_stride;
    bcfg.raw_iova        = (uint32_t)raw_iova;
    bcfg.out_format      = QCOM_CAM_ICP_FMT_UBWC_TP_10;
    bcfg.out_y_stride    = hw->tp10_layout.y_data_stride;
    bcfg.out_y_scanline  = hw->tp10_layout.y_data_scanlines;
    bcfg.out_uv_stride   = hw->tp10_layout.uv_data_stride;
    bcfg.out_uv_scanline = hw->tp10_layout.uv_data_scanlines;
    bcfg.out_y_meta_iova  = tp0;
    bcfg.out_y_iova       = tp0 + hw->tp10_layout.y_meta_size;
    bcfg.out_uv_meta_iova = bcfg.out_y_iova + hw->tp10_layout.y_data_size;
    bcfg.out_uv_iova      = bcfg.out_uv_meta_iova + hw->tp10_layout.uv_meta_size;
    bcfg.scratch_iova     = hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_SCRATCH;
    bcfg.scratch_bytes    = QCOM_CAM_ICPW_CAP_BPS_SCRATCH;
    bcfg.is_realtime      = hw->route.is_lite ? 1U : 0U;

    qcom_cam_isp_black_level_for_gain(s->sensor_id, s->ae.cur_gain_q8 ? s->ae.cur_gain_q8 : 256U, bcfg.bls_10b);
    bcfg.wb_gain_q10[0] = s->awb.gain_g_q12 ? (s->awb.gain_g_q12 >> 2) : 1024U;
    bcfg.wb_gain_q10[1] = s->awb.gain_b_q12 ? (s->awb.gain_b_q12 >> 2) : 1024U;
    bcfg.wb_gain_q10[2] = s->awb.gain_r_q12 ? (s->awb.gain_r_q12 >> 2) : 1024U;
    memcpy(bcfg.ccm_rgb_q10, s->awb.ccm_q10, sizeof(bcfg.ccm_rgb_q10));

    /* 2. Create & configure BPS handle if not yet configured */
    if (hw->icp_bps_sess >= QCOM_CAM_ICP_MAX_SESSIONS) {
        uint32_t sess = 0xFFFFFFFFU;
        const QcomCamHfiHandleType htype = bcfg.is_realtime ? QCOM_CAM_HFI_HANDLE_BPS_RT : QCOM_CAM_HFI_HANDLE_BPS;
        if (qcom_cam_icp_create_handle(&p->icp, htype, (uint64_t)idx, &sess) != 0) return -3;
        hw->icp_bps_sess = sess;
        __atomic_store_n(&hw->bps_io_configured, 0U, __ATOMIC_RELEASE);
        pipeline_icp_poll_until_sess_ready(p, sess, QCOM_CAM_ICP_SESS_READY, 10000U); /* 10 ms create timeout */
    }

    QcomCamIcpSession *bsess = &p->icp.sessions[hw->icp_bps_sess];
    if (__atomic_load_n(&bsess->state, __ATOMIC_ACQUIRE) == QCOM_CAM_ICP_SESS_CREATING) {
        pipeline_icp_poll_until_sess_ready(p, hw->icp_bps_sess, QCOM_CAM_ICP_SESS_READY, 10000U);
    }
    if (__atomic_load_n(&bsess->state, __ATOMIC_ACQUIRE) == QCOM_CAM_ICP_SESS_READY) {
        __atomic_store_n(&hw->bps_io_configured, 0U, __ATOMIC_RELEASE);
        QcomCamBpsConfigIo *bcfg_io = (QcomCamBpsConfigIo *)(void *)(hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_BPS_CFG);
        if (qcom_cam_bps_build_config_io(&bcfg, bcfg_io) != 0) return -4;
        if (qcom_cam_icp_config_io(&p->icp, hw->icp_bps_sess,
                                   hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_CFG,
                                   (uint64_t)idx) != 0) {
            return -5;
        }
        uint32_t belapsed = 0U, biter = 0U;
        while (belapsed <= 10000U) {
            if (__atomic_load_n(&hw->bps_io_configured, __ATOMIC_ACQUIRE) != 0U) break;
            QcomCamIcpIrqEvent iev;
            (void)qcom_cam_icp_handle_irq(&p->icp, &iev);
            if (__atomic_load_n(&hw->bps_io_configured, __ATOMIC_ACQUIRE) != 0U) break;
            if (iev.config_done_count > 0U) break;
            const uint32_t step = (biter < 16U) ? 10U : ((biter < 36U) ? 50U : 200U);
            if (p->ops.udelay) p->ops.udelay(p->ops.ctx, step);
            belapsed += step;
            biter++;
        }
    }
    if (__atomic_load_n(&bsess->state, __ATOMIC_ACQUIRE) != QCOM_CAM_ICP_SESS_CONFIGURED ||
        __atomic_load_n(&hw->bps_io_configured, __ATOMIC_ACQUIRE) == 0U) {
        return -6;
    }

    /* 3. Emit BPS embedded CDM + Striping blob + FrameProcess packet */
    const uint8_t lut_bank = (uint8_t)qcom_cam_cdm_next_lut_bank(hw->next_req_id);
    uint32_t *bps_cdm_va = (uint32_t *)(void *)(hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_BPS_CDM);
    QcomCamCdmBuf bps_cbuf;
    qcom_cam_cdm_buf_init(&bps_cbuf, bps_cdm_va, 4096U);
    const uint32_t lsc1 = hw->bufs.lut_iova ? (hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GRR) : 0U;
    const uint32_t lsc2 = hw->bufs.lut_iova ? (hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_LSC_GBB) : 0U;
    const uint32_t gam  = hw->bufs.lut_iova ? (hw->bufs.lut_iova + QCOM_CAM_LUT_OFF_GAMMA_R) : 0U;
    (void)qcom_cam_bps_emit_cdm(&bps_cbuf, &bcfg, lsc1, lsc2, gam, lut_bank);

    QcomCamIcpCdmProgramArray *arr_bps = (QcomCamIcpCdmProgramArray *)(void *)(hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_CDM_ARR_BPS);
    pipe_zero(arr_bps, sizeof(*arr_bps));
    arr_bps->numPrograms             = 1U;
    arr_bps->programs[0].base        = hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_CDM;
    arr_bps->programs[0].lenAndReserved = QCOM_CAM_ICP_CDM_PACK_LEN(qcom_cam_cdm_buf_bytes(&bps_cbuf));
    arr_bps->programs[0].programType = QCOM_CAM_ICP_PROG_GENERIC;
    arr_bps->programs[0].uID         = hw->next_req_id + 1U;

    QcomCamStripingCfg bscfg;
    pipe_zero(&bscfg, sizeof(bscfg));
    bscfg.in_width   = bcfg.raw_width;
    bscfg.in_height  = bcfg.raw_height;
    bscfg.out_width  = bcfg.raw_width;
    bscfg.out_height = bcfg.raw_height;
    bscfg.num_passes = 1U;
    bscfg.ubwc_output = 1U;
    uint32_t sb = 0U, ns = 0U;
    if (qcom_cam_bps_build_striping_blob(&bscfg,
                                         hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_BPS_STRIPE,
                                         QCOM_CAM_ICPW_CAP_BPS_STRIPE, &sb, &ns) != 0) {
        return -7;
    }

    QcomCamBpsIqSettingsBlob *biq = (QcomCamBpsIqSettingsBlob *)(void *)(hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_BPS_IQ);
    pipe_zero(biq, sizeof(*biq));
    biq->words[0] = (uint32_t)s->sensor_id;
    biq->words[1] = bcfg.raw_width;
    biq->words[2] = bcfg.raw_height;

    const uint32_t req_id = ++hw->next_req_id;
    const uint64_t ts_ns  = qcom_cam_csid_qtimer_to_ns(hw->last_sof_qtimer);
    QcomCamBpsFrameProcess *bfp = (QcomCamBpsFrameProcess *)(void *)(hw->bufs.icp_work_va + QCOM_CAM_ICPW_OFF_BPS_FP);
    if (qcom_cam_bps_build_frame_process(&bcfg, req_id, ts_ns, 33333333U,
                                         hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_STRIPE,
                                         hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_IQ,
                                         hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_FW_CDM,
                                         QCOM_CAM_ICPW_CAP_BPS_FW_CDM,
                                         hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_CDM_ARR_BPS,
                                         bfp) != 0) {
        return -8;
    }

    hw->pending_still_target = *target;
    hw->pending_still_active = 1U;
    const uint64_t cookie = pipeline_make_icp_cookie(1U, idx, 0U, req_id);
    const int rc = qcom_cam_icp_submit_frame_indirect(&p->icp, hw->icp_bps_sess,
                                                      hw->bufs.icp_work_iova + QCOM_CAM_ICPW_OFF_BPS_FP,
                                                      req_id, cookie);
    if (rc != 0) {
        hw->pending_still_active = 0U;
        return rc;
    }
    return 0;
}

/* ============================================================================
 * Hard ISRs (100% Lock-Free — ZERO IOLock or SMMU Lock!)
 * ============================================================================ */

/* A frame with an enlarged output and a second output. The stripes of the enlarged ones come from the official library for
 * the output alone, so the second one gets a request of its own on the other handle. The frame returns to the client when both
 * requests have ended. */
static int pipeline_submit_ipe_target(QcomCamPipeline *p, uint32_t idx, uint32_t slot, const QcomCamZeroCopyTarget *target)
{
    QcomCamStreamHwState *hw = &p->streams[idx].hw;
    __atomic_store_n(&p->dbg_ipe_vid_wh, (target->video_width << 16) | (target->video_height & 0xFFFFU), __ATOMIC_RELAXED);
    __atomic_store_n(&p->dbg_ipe_vid_fmt, target->video_pixel_format, __ATOMIC_RELAXED);
    if (target->video_y_iova == 0ULL ||
        (target->width <= hw->tp10_layout.width && target->height <= hw->tp10_layout.height)) {
        return pipeline_submit_ipe_frame(p, idx, slot, target, 0, QCOM_CAM_IPE_OP_RT, 0);
    }
    const uint32_t n = hw->ipe_pair_next & 1U;
    if (__atomic_load_n(&hw->ipe_pair[n].left, __ATOMIC_ACQUIRE) != 0U) return -3;
    QcomCamZeroCopyTarget part = *target;
    part.pair = (uint8_t)(1U + 2U * n);
    hw->ipe_pair[n].status = 0;
    __atomic_store_n(&hw->ipe_pair[n].left, 2U, __ATOMIC_RELEASE);
    const int rc = pipeline_submit_ipe_frame(p, idx, slot, &part, 0, QCOM_CAM_IPE_OP_RT, 0);
    if (rc != 0) {
        __atomic_store_n(&hw->ipe_pair[n].left, 0U, __ATOMIC_RELEASE);
        return rc;
    }
    hw->ipe_pair_next++;
    part.pair          = (uint8_t)(2U + 2U * n);
    part.y_iova        = target->video_y_iova;
    part.uv_iova       = target->video_uv_iova;
    part.y_stride      = target->video_y_stride;
    part.uv_stride     = target->video_uv_stride;
    part.width         = target->video_width;
    part.height        = target->video_height;
    part.pixel_format  = target->video_pixel_format;
    part.video_y_iova  = 0ULL;
    part.video_uv_iova = 0ULL;
    const int rc2 = pipeline_submit_ipe_frame(p, idx, slot, &part, 0, QCOM_CAM_IPE_OP_RT, 0);
    if (rc2 != 0) (void)pipeline_done_push(p, idx, &part, -5);
    return 0;
}

static uint32_t pipeline_consumed_tp10_slot(const QcomCamPipeline *p, const QcomCamStreamHwState *hw)
{
    if (p->ops.rd32) {
        const uint64_t iova = (uint64_t)p->ops.rd32(p->ops.ctx, hw->route.primary.vfe_region,
                                                    IFE780_WM_BASE(0U) + IFE780_WM_ADDR_STATUS_0) << 8;
        for (uint32_t k = 0U; k < hw->bufs.tp10_slots; k++) {
            if (iova >= hw->bufs.tp10_iova[k] && iova < hw->bufs.tp10_iova[k] + hw->bufs.tp10_slot_bytes) return k;
        }
    }
    return hw->tp10_hw_slot;
}

static uint32_t pipeline_dispatch_ife_comp_done(QcomCamPipeline *p, QcomCamStreamState *s,
                                                uint32_t comp_mask, int is_titan780_csid_bd)
{
    QcomCamStreamHwState *hw = &s->hw;
    uint32_t ev_bits = 0U;
    uint32_t closed  = 0U;
    if ((comp_mask & (1U << IFE780_COMP_GRP_VIDEO_FULL)) != 0U) {
        __atomic_add_fetch(&p->ife_vid_cnt, 1U, __ATOMIC_RELAXED);
        if (hw->exec_path != QCOM_CAM_HW_PATH_B_IFE_DIR) {
            hw->ife_frames++;
            s->hw_frames++;
            /* The write master reports the address it finished, as cam_vfe_bus_ver3 checks with
             * last_consumed_addr. A slot the IFE still has as its newest address is not handed out. */
            const uint32_t slot  = pipeline_consumed_tp10_slot(p, hw);
            const uint32_t armed = __atomic_load_n(&hw->tp10_next_armed, __ATOMIC_ACQUIRE);
            hw->done_slot = slot;
            closed = 1U << slot;
            const uint32_t newest = (armed != 0U) ? hw->tp10_armed_slot : hw->tp10_hw_slot;
            if (newest != slot) {
                hw->tp10_sof[slot % QCOM_CAM_TP10_SOF_SLOTS] = hw->done_sof_qtimer;
                hw->tp10_frame[slot % QCOM_CAM_TP10_SOF_SLOTS] = hw->done_frame_id;
                __atomic_store_n(&hw->tp10_ready_slot, slot, __ATOMIC_RELEASE);
                ev_bits |= QCOM_CAM_HWEVT_IFE_VIDEO;
            } else {
                if (armed == 0U) hw->done_unarmed++;
                else             hw->done_same++;
                hw->ipe_busy_drops++;
            }
        }
    }
    if ((comp_mask & (1U << IFE780_COMP_GRP_DISPLAY_FULL)) != 0U) {
        __atomic_add_fetch(&p->ife_disp_cnt, 1U, __ATOMIC_RELAXED);
        if (hw->exec_path != QCOM_CAM_HW_PATH_A_IFE_IPE) {
            hw->ife_frames++;
            s->hw_frames++;
            ev_bits |= QCOM_CAM_HWEVT_IFE_DISP;
        }
    }
    if ((comp_mask & (1U << IFE780_COMP_GRP_FD)) != 0U) {
        ev_bits |= QCOM_CAM_HWEVT_IFE_FD;
    }
    const uint32_t stats_mask = is_titan780_csid_bd
                                    ? ((1U << IFE780_COMP_GRP_LTM_RAW) |
                                       (1U << IFE780_COMP_GRP_STATS_BE0) |
                                       (1U << IFE780_COMP_GRP_STATS_BG) |
                                       (1U << IFE780_COMP_GRP_STATS_CAF) |
                                       (1U << IFE780_COMP_GRP_STATS_RS))
                                    : (1U << IFE780_COMP_GRP_STATS_3A);
    if ((comp_mask & stats_mask) != 0U) {
        /* The bus IRQ of the VFE reports all statistics as one group. */
        const uint32_t groups = is_titan780_csid_bd ? (comp_mask & stats_mask) : 0x0FFFU;
        if ((groups & (1U << IFE780_COMP_GRP_STATS_BE0)) != 0U) hw->stats_be_frame = hw->done_frame_id;
        __atomic_or_fetch(&hw->stats_groups, groups, __ATOMIC_RELEASE);
        ev_bits |= QCOM_CAM_HWEVT_IFE_STATS;
    }
    /* AF clock without PD data: CAF10 done, or AWB_BG done on routes that run without CAF10 */
    const uint32_t af_bit = !is_titan780_csid_bd
                                ? (1U << IFE780_COMP_GRP_STATS_3A)
                                : (hw->caf_active ? (1U << IFE780_COMP_GRP_STATS_CAF)
                                                  : (1U << IFE780_COMP_GRP_STATS_BG));
    if ((comp_mask & af_bit) != 0U) {
        ev_bits |= QCOM_CAM_HWEVT_IFE_CAF;
    }
    const uint32_t pdaf_bit = is_titan780_csid_bd ? (1U << IFE780_COMP_GRP_PDAF) : (1U << 4U);
    if ((comp_mask & pdaf_bit) != 0U) {
        ev_bits |= QCOM_CAM_HWEVT_IFE_PDAF;
    }
    if (ev_bits != 0U) {
        __atomic_or_fetch(&hw->pending_events, ev_bits, __ATOMIC_RELEASE);
    }
    /* After the event is visible: a finished slot must not look free before the worker has seen it. */
    if (closed != 0U) __atomic_and_fetch(&hw->tp10_open_mask, ~closed, __ATOMIC_ACQ_REL);
    return ev_bits;
}

int qcom_cam_pipeline_hw_csid_isr(QcomCamPipeline *p, uint32_t csid_region, uint32_t *out_stream_mask)
{
    if (out_stream_mask) *out_stream_mask = 0U;
    if (!p) return 0;

    int handled_any = 0;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        QcomCamStreamState   *s  = &p->streams[i];
        QcomCamStreamHwState *hw = &s->hw;
        if (!hw->hw_active || !__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) continue;

        const int is_pri = (hw->route.primary.csid_region == csid_region);
        const int is_sec = (hw->route.is_dual_ife && hw->route.secondary.csid_region == csid_region);
        if (!is_pri && !is_sec) continue;

        const int is_lite = (int)hw->route.is_lite;
        const uint32_t rdi_mask = is_lite ? 0x01U : (s->pd_active ? 0x02U : 0U);
        QcomCamCsidIrqEvent ev;
        if (!qcom_cam_csid_handle_irq_ex(&p->ops, csid_region, is_lite, !is_lite, 0,
                                         rdi_mask, &ev)) {
            continue;
        }
        handled_any = 1;
        s->isr_count++;
        __atomic_store_n(&p->hw_fault.csid_last_reg, csid_region, __ATOMIC_RELAXED);
        __atomic_store_n(&p->hw_fault.csid_last_top, ev.top_status, __ATOMIC_RELAXED);
        __atomic_store_n(&p->hw_fault.csid_last_rx, ev.rx_status, __ATOMIC_RELAXED);
        __atomic_store_n(&p->hw_fault.csid_last_ipp, ev.ipp_status, __ATOMIC_RELAXED);
        if (csid_region == QCOM_CAM_REG_CSID0) {
            __atomic_or_fetch(&p->csid0_ipp_seen, ev.ipp_status, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&p->hw_fault.csid_last_rdi, ev.rdi_status, __ATOMIC_RELAXED);
        __atomic_or_fetch(&p->hw_fault.csid_last_bd, ev.buf_done_status, __ATOMIC_RELAXED);
        if (!ev.ipp_sof && (ev.buf_done_rdi_mask & 1U) == 0U) {
            __atomic_add_fetch(&p->hw_fault.csid_nonsof_cnt, 1U, __ATOMIC_RELAXED);
        }
        if (ev.reset_done) __atomic_store_n(&s->rst_done, 1, __ATOMIC_RELEASE);

        if (is_pri && !is_lite && ev.ipp_sof) {
            __atomic_add_fetch(&p->csid_sof_cnt, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&hw->sof_id, 1U, __ATOMIC_RELEASE);
            uint64_t curr_t = 0ULL, prev_t = 0ULL;
            if (qcom_cam_csid_read_sof_qtimer(&p->ops, csid_region, QCOM_CAM_CSID_PATH_IPP,
                                              &curr_t, &prev_t) == 0) {
                hw->last_sof_qtimer = curr_t;
                hw->prev_sof_qtimer = prev_t;
            }
            hw->exp_sof[hw->sof_id % QCOM_CAM_EXP_HIST] = hw->last_sof_qtimer;
            __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_CSID_SOF, __ATOMIC_RELEASE);
            if (out_stream_mask) *out_stream_mask |= (1U << i);
        }

        /* RUP_DONE: the address written for the next frame is now the one in use, as
         * __cam_isp_ctx_reg_upd_in_applied_state moves a request to the active list. A frame without a new
         * address is not written and raises no BUF_DONE, so the next slot is armed from here on, and once
         * more at EPOCH0 when no slot was free. */
        if (is_pri && !is_lite && hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE &&
            (ev.ipp_rup_done || ev.ipp_epoch0)) {
            if (ev.ipp_rup_done && __atomic_load_n(&hw->tp10_next_armed, __ATOMIC_ACQUIRE) != 0U) {
                hw->tp10_open_mask = (hw->tp10_open_mask & (1U << hw->tp10_hw_slot)) | (1U << hw->tp10_armed_slot);
                hw->tp10_hw_slot   = hw->tp10_armed_slot;
                __atomic_store_n(&hw->tp10_next_armed, 0U, __ATOMIC_RELEASE);
            }
            __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_CSID_RUP, __ATOMIC_RELEASE);
            if (out_stream_mask) *out_stream_mask |= (1U << i);
        }

        /* Titan 780 Full-IFE BUS_WR comp_grp 0..11 BUF_DONE IRQs arrive in CSID780_BUF_DONE_IRQ_STATUS (0x008C)
         * (verified verbatim in camera.ko cam_vfe_bus_ver3_acquire_vfe_out 0xaec24 & cam_ife_csid_ver2_start 0x83b48)! */
        if (is_pri && !is_lite && (ev.buf_done_status & 0x0FFFU) != 0U) {
            /* An IRQ that reports SOF and BUF_DONE together finishes the previous frame. */
            hw->done_sof_qtimer = ev.ipp_sof ? hw->prev_sof_qtimer : hw->last_sof_qtimer;
            hw->done_frame_id   = ev.ipp_sof ? (hw->sof_id - 1U) : hw->sof_id;
            if (pipeline_dispatch_ife_comp_done(p, s, ev.buf_done_status & 0x0FFFU, 1) != 0U) {
                if (out_stream_mask) *out_stream_mask |= (1U << i);
            }
        }

        if (is_pri && !is_lite && s->pd_active && (ev.buf_done_rdi_mask & 2U) != 0U) {
            uint32_t next_pd;
            if (s->pd_ring_count >= 3U) {
                const uint32_t done = s->pd_hw_slot;
                const uint32_t prev = __atomic_exchange_n(&s->pd_latest_slot,
                                                          done | QCOM_CAM_SLOT_FRESH_BIT,
                                                          __ATOMIC_ACQ_REL);
                next_pd       = prev & QCOM_CAM_SLOT_IDX_MASK;
                s->pd_hw_slot = next_pd;
            } else {
                const uint32_t done = s->pd_hw_slot & 1U;
                next_pd             = done ^ 1U;
                s->pd_hw_slot       = next_pd;
                __atomic_store_n(&s->pd_latest_slot, done | QCOM_CAM_SLOT_FRESH_BIT, __ATOMIC_RELEASE);
            }
            const QcomCamSensorDesc *sd = qcom_cam_sensor_desc(s->sensor_id);
            if (sd && next_pd < s->pd_ring_count && s->pd_pa[next_pd] != 0ULL) {
                (void)qcom_cam_vfe_wm_update_ex(&p->ops, hw->route.primary.vfe_region, 0,
                                                sd->rdi1_wm, s->pd_pa[next_pd]);
                qcom_cam_csid_rup_aup_mask(&p->ops, csid_region, 0x02U);
            }
            s->pd_frames++;
            __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_IFE_PDAF, __ATOMIC_RELEASE);
            if (out_stream_mask) *out_stream_mask |= (1U << i);
        }

        if (is_lite && (ev.buf_done_rdi_mask & 1U) != 0U) {
            hw->ife_frames++;
            s->hw_frames++;
            __atomic_or_fetch(&hw->pending_events, QCOM_CAM_HWEVT_STILL_REQ, __ATOMIC_RELEASE);
            if (out_stream_mask) *out_stream_mask |= (1U << i);
        }
    }
    return handled_any;
}

static uint32_t pipeline_ipe_inflight_tp10_mask(const QcomCamStreamHwState *hw)
{
    uint32_t mask = 0U;
    for (uint32_t k = 0U; k < QCOM_CAM_IPE_INFLIGHT_SLOTS; k++) {
        if (__atomic_load_n(&hw->inflight_ipe_valid[k], __ATOMIC_ACQUIRE) != 0U &&
            hw->inflight_ipe_is_bps_still[k] == 0U) {
            mask |= (1U << hw->inflight_ipe_tp10_slot[k]);
        }
    }
    return mask;
}

/* A slot that neither the IFE nor the IPE uses, or QCOM_CAM_TP10_NONE. The IPE decompressor hangs on a UBWC
 * image that changes while it is read. */
static uint32_t pipeline_pick_free_tp10_slot(const QcomCamStreamHwState *hw, uint32_t busy_mask)
{
    busy_mask |= (1U << hw->tp10_hw_slot) | pipeline_ipe_inflight_tp10_mask(hw) |
                 __atomic_load_n(&hw->tp10_submit_mask, __ATOMIC_ACQUIRE);
    for (uint32_t step = 1U; step < hw->bufs.tp10_slots; step++) {
        const uint32_t cand = (hw->tp10_hw_slot + step) % hw->bufs.tp10_slots;
        if ((busy_mask & (1U << cand)) == 0U) return cand;
    }
    return QCOM_CAM_TP10_NONE;
}

int qcom_cam_pipeline_hw_vfe_isr(QcomCamPipeline *p, uint32_t vfe_region, uint32_t *out_stream_idx)
{
    if (out_stream_idx) *out_stream_idx = 0xFFFFFFFFU;
    if (!p) return 0;

    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        QcomCamStreamState   *s  = &p->streams[i];
        QcomCamStreamHwState *hw = &s->hw;
        if (!hw->hw_active || hw->route.is_lite || !__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) continue;

        const int is_pri = (hw->route.primary.vfe_region == vfe_region);
        const int is_sec = (hw->route.is_dual_ife && hw->route.secondary.vfe_region == vfe_region);
        if (!is_pri && !is_sec) continue;

        QcomCamIfe780BusIrqEvent bev;
        if (!qcom_cam_ife780_handle_bus_irq(&p->ops, vfe_region, &bev)) continue;

        __atomic_store_n(&p->last_vfe_st0, bev.status0, __ATOMIC_RELAXED);
        const uint32_t vidx = (vfe_region == QCOM_CAM_REG_VFE1) ? 1U : 0U;
        __atomic_or_fetch(&p->vfe_top_st0_seen[vidx], bev.top_status0, __ATOMIC_RELAXED);
        __atomic_or_fetch(&p->vfe_top_st1_seen[vidx], bev.top_status1, __ATOMIC_RELAXED);
        __atomic_or_fetch(&p->vfe_top_err_seen[vidx], bev.top_err, __ATOMIC_RELAXED);
        __atomic_or_fetch(&p->vfe_bus_st0_seen[vidx], bev.status0, __ATOMIC_RELAXED);
        __atomic_or_fetch(&p->vfe_bus_st1_seen[vidx], bev.status1, __ATOMIC_RELAXED);
        if (bev.ccif_status != 0U) __atomic_or_fetch(&p->vfe_ccif_seen[vidx], bev.ccif_status, __ATOMIC_RELAXED);
        if (bev.ovf_status  != 0U) __atomic_or_fetch(&p->vfe_ovf_seen[vidx],  bev.ovf_status,  __ATOMIC_RELAXED);
        if (bev.isz_status  != 0U) __atomic_or_fetch(&p->vfe_isz_seen[vidx],  bev.isz_status,  __ATOMIC_RELAXED);
        const uint32_t lc = __atomic_add_fetch(&p->vfe_latch_cnt[vidx], 1U, __ATOMIC_RELAXED);
        if ((bev.status0 & IFE780_BUS_IRQ0_ERR_MASK) != 0U) {
            __atomic_add_fetch(&p->vfe_err_cnt[vidx], 1U, __ATOMIC_RELAXED);
        }
        if (p->ops.rd32 && (lc <= 8U || (bev.status0 & IFE780_BUS_IRQ0_ERR_MASK) != 0U)) {
            for (uint32_t w = 0U; w < 10U; w++) {
                const uint32_t wb  = IFE780_WM_BASE(w);
                const uint32_t d1  = p->ops.rd32(p->ops.ctx, vfe_region, wb + IFE780_WM_DEBUG_STATUS_1);
                const uint32_t as0 = p->ops.rd32(p->ops.ctx, vfe_region, wb + IFE780_WM_ADDR_STATUS_0);
                const uint32_t as3 = p->ops.rd32(p->ops.ctx, vfe_region, wb + 0x80U);
                if (d1  != 0U) __atomic_or_fetch(&p->vfe_wm_err_dbg1[vidx][w], d1, __ATOMIC_RELAXED);
                if (as0 != 0U) __atomic_store_n(&p->vfe_wm_as0_seen[vidx][w], as0, __ATOMIC_RELAXED);
                if (as3 != 0U) __atomic_store_n(&p->vfe_wm_as3_seen[vidx][w], as3, __ATOMIC_RELAXED);
            }
            static const uint8_t kSwm[4] QCOM_CAM_RO_DATA = { 11U, 14U, 18U, 19U };
            for (uint32_t k = 0U; k < 4U; k++) {
                const uint32_t as0 = p->ops.rd32(p->ops.ctx, vfe_region, IFE780_WM_BASE(kSwm[k]) + IFE780_WM_ADDR_STATUS_0);
                if (as0 != 0U) __atomic_store_n(&p->vfe_wm_stats_as0[vidx][k], as0, __ATOMIC_RELAXED);
            }
        }
        if (vfe_region == QCOM_CAM_REG_VFE0) {
            __atomic_or_fetch(&p->vfe0_top_st0_seen, bev.top_status0, __ATOMIC_RELAXED);
            __atomic_or_fetch(&p->vfe0_top_st1_seen, bev.top_status1, __ATOMIC_RELAXED);
            __atomic_or_fetch(&p->vfe0_bus_st0_seen, bev.status0, __ATOMIC_RELAXED);
        }
        if ((bev.status0 & IFE780_BUS_IRQ0_ERR_MASK) != 0U) {
            __atomic_add_fetch(&p->vfe_ovf_cnt, 1U, __ATOMIC_RELAXED);
        }
        s->isr_count++;
        if (is_sec) {
            if (out_stream_idx) *out_stream_idx = i;
            return 1;
        }

        if (bev.comp_group_mask != 0U) {
            s->hw.done_sof_qtimer = s->hw.last_sof_qtimer;
            (void)pipeline_dispatch_ife_comp_done(p, s, bev.comp_group_mask, 0);
        }
        if (out_stream_idx) *out_stream_idx = i;
        return 1;
    }
    return 0;
}

int qcom_cam_pipeline_hw_cdm_isr(QcomCamPipeline *p, uint32_t cdm_idx)
{
    if (!p || cdm_idx >= 5U || !p->cdm[cdm_idx].initialized) return 0;
    QcomCamCdmIrqEvent cev;
    if (!qcom_cam_cdm_handle_irq(&p->cdm[cdm_idx], &cev)) return 0;

    if (cev.err_mask) {
        __atomic_add_fetch(&p->cdm_err_cnt, 1U, __ATOMIC_RELAXED);
    }
    if (cev.inline_mask || cev.bl_done_mask) {
        __atomic_add_fetch(&p->cdm_done_cnt, 1U, __ATOMIC_RELAXED);
    }
    const uint32_t reg = QCOM_CAM_REG_RT_CDM0 + cdm_idx;
    const uint32_t bits = (cev.err_mask ? QCOM_CAM_HWEVT_CDM_ERR : 0U) |
                          ((cev.inline_mask || cev.bl_done_mask) ? QCOM_CAM_HWEVT_CDM_DONE : 0U);
    if (bits != 0U) {
        for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
            QcomCamStreamHwState *hw = &p->streams[i].hw;
            if (!hw->hw_active) continue;
            if (hw->route.primary.cdm_region == reg ||
                (hw->route.is_dual_ife && hw->route.secondary.cdm_region == reg)) {
                __atomic_or_fetch(&hw->pending_events, bits, __ATOMIC_RELEASE);
            }
        }
    }
    return 1;
}

int qcom_cam_pipeline_hw_icp_isr(QcomCamPipeline *p)
{
    if (!p || !p->icp.booted) return 0;
    QcomCamIcpIrqEvent iev;
    return qcom_cam_icp_handle_irq(&p->icp, &iev);
}

/* ============================================================================
 * Non-ISR RT Completion Worker Step & Wait-Free Completion Drain
 * ============================================================================ */

int qcom_cam_pipeline_hw_worker_step(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0;
    QcomCamStreamState   *s  = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    if (!hw->hw_active || !__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return 0;

    const uint32_t ev = __atomic_exchange_n(&hw->pending_events, 0U, __ATOMIC_ACQ_REL);
    if (ev == 0U) return 0;

    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m) return 0;

    int work_done = 0;

    const int still_wait = pipeline_still_retry(p, idx);

    /* 1. Recover RT-CDM if hardware reported an error */
    if ((ev & QCOM_CAM_HWEVT_CDM_ERR) != 0U) {
        (void)qcom_cam_cdm_recover_error(&p->cdm[pipeline_cdm_idx_for_region(hw->route.primary.cdm_region)]);
        if (hw->route.is_dual_ife) {
            (void)qcom_cam_cdm_recover_error(&p->cdm[pipeline_cdm_idx_for_region(hw->route.secondary.cdm_region)]);
        }
        work_done = 1;
    }

    if ((ev & QCOM_CAM_HWEVT_CSID_SOF) != 0U) pipeline_flash_at_sof(p, idx, m);

    /* 2. Path A: arm the slot of the next frame. This comes first so that a slow IPE_CONFIG_IO cannot
     *    delay it past the next SOF. */
    if ((ev & (QCOM_CAM_HWEVT_CSID_SOF | QCOM_CAM_HWEVT_CSID_RUP)) != 0U &&
        hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE && hw->bufs.tp10_slots > 1U) {
        hw->sof_steps += (ev & QCOM_CAM_HWEVT_CSID_SOF) != 0U;
        if (__atomic_load_n(&hw->tp10_next_armed, __ATOMIC_ACQUIRE) != 0U) {
            hw->arm_pending++;
            /* The update takes effect at the next SOF. Two SOFs without RUP_DONE: send the command again. */
            if (hw->sof_steps - hw->arm_sof >= 2U) {
                hw->arm_sof = hw->sof_steps;
                qcom_cam_csid_rup_aup_ex(&p->ops, hw->route.primary.csid_region, 1, 0, 0U);
            }
        } else {
            const uint32_t open       = __atomic_load_n(&hw->tp10_open_mask, __ATOMIC_ACQUIRE);
            const uint32_t seen       = ev | __atomic_load_n(&hw->pending_events, __ATOMIC_ACQUIRE);
            const uint32_t ready_busy = ((seen & QCOM_CAM_HWEVT_IFE_VIDEO) != 0U) ? (1U << hw->tp10_ready_slot) : 0U;
            const uint32_t next_slot  = pipeline_pick_free_tp10_slot(hw, ready_busy | open);
            if (next_slot != QCOM_CAM_TP10_NONE) {
                hw->tp10_armed_slot = next_slot;
                __atomic_store_n(&hw->tp10_next_armed, 1U, __ATOMIC_RELEASE);
                hw->arm_cnt++;
                hw->arm_sof = hw->sof_steps;
                pipeline_exposure_for_next_frame(p, idx);
                hw->arm_rc = pipeline_emit_and_submit_ife_cdm(p, idx, 0, NULL, next_slot);
                /* The second request is the first one with the steady bandwidth. */
                if (hw->arm_cnt == 2U) {
                    hw->hf_steady = 1U;
                    pipeline_vote_hf_bandwidth(p);
                }
                if ((__atomic_load_n(&p->dbg_flags, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG_CPU_CSID_RUP) != 0U) {
                    qcom_cam_csid_rup_aup_ex(&p->ops, hw->route.primary.csid_region, 1, 0, 0U);
                }
            } else {
                hw->arm_none++;
            }
        }
        work_done = 1;
    }

    if ((ev & QCOM_CAM_HWEVT_CSID_SOF) != 0U) {
        pipeline_exposure_at_sof(p, idx, m);
        work_done = 1;
    }

    /* 3. Run hardware AE / AWB / AFD / LTM closed loop from WM11/14/18/26 stats */
    if ((ev & QCOM_CAM_HWEVT_IFE_STATS) != 0U) {
        pipeline_run_hw_3a_stats(p, idx, __atomic_exchange_n(&hw->stats_groups, 0U, __ATOMIC_ACQ_REL));
        work_done = 1;
    }

    /* 4. Path A (IFE VIDEO_FULL UBWC TP10 BUF_DONE -> ICA411 + IPE 680 -> pinned IOSurface(s)) */
    if ((ev & QCOM_CAM_HWEVT_IFE_VIDEO) != 0U && hw->exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE) {
        /* Reserve the newest finished slot; the ISR may finish another one meanwhile. */
        uint32_t slot;
        do {
            slot = __atomic_load_n(&hw->tp10_ready_slot, __ATOMIC_ACQUIRE);
            __atomic_store_n(&hw->tp10_submit_mask, 1U << slot, __ATOMIC_SEQ_CST);
        } while (slot != __atomic_load_n(&hw->tp10_ready_slot, __ATOMIC_SEQ_CST));

        /* The IFE needs one slot to write and one armed, so the IPE gets the rest. A frame beyond that is
         * dropped here and its target stays queued for the next one. */
        const uint32_t ipe_max = (hw->bufs.tp10_slots > 3U) ? (hw->bufs.tp10_slots - 2U) : 1U;
        const uint32_t frame   = hw->tp10_frame[slot % QCOM_CAM_TP10_SOF_SLOTS];
        const int busy = (uint32_t)__builtin_popcount(pipeline_ipe_inflight_tp10_mask(hw)) >= ipe_max;
        /* A frame of a flash capture whose SOF was handled too late for the LEDs is taken again. */
        const int unlit = (hw->flash_state == QCOM_CAM_FLASH_SEQ_MAIN &&
                           ((int32_t)(frame - hw->flash_first) < 0 || (int32_t)(frame - hw->flash_fired) > 0)) ? 1 : 0;
        const uint32_t still = pipeline_still_index(hw, frame, busy || still_wait || unlit);
        /* The IFE statistics of a skipped frame still feed exposure, white balance and focus. */
        const uint32_t skip = __atomic_load_n(&hw->frame_skip, __ATOMIC_ACQUIRE);
        if (busy) {
            hw->ipe_busy_drops++;
        } else if (skip > 1U && still == 0U && (skip == QCOM_CAM_FRAME_SKIP_ALL || (frame % skip) != 0U)) {
            hw->skipped_frames++;
        } else {
            QcomCamZeroCopyTarget tgt;
            const int have = (still != 0U && pipeline_pop_still_target(hw, &tgt)) || pipeline_pop_zc_target(hw, &tgt);
            if (!have) {
                hw->scratch_drops++;
            } else {
                hw->still_done += tgt.on_capture;
                tgt.tone = (still != 0U && tgt.on_capture != 0U) ? hw->still_plan[still - 1U].tone : 0U;
                tgt.still_idx = (tgt.on_capture != 0U) ? (uint8_t)still : 0U;
                tgt.still_gen = hw->still_gen;
                tgt.still_try = hw->still_try;
                tgt.strobe_ma = (still != 0U && tgt.on_capture != 0U && hw->flash_state == QCOM_CAM_FLASH_SEQ_MAIN)
                                    ? (uint16_t)(hw->flash_ma * QCOM_CAM_FLASH_LEDS) : 0U;
                const int ipe_rc = pipeline_submit_ipe_target(p, idx, slot, &tgt);
                __atomic_store_n(&p->dbg_ipe_sub_rc, (int32_t)ipe_rc, __ATOMIC_RELAXED);
                if (ipe_rc != 0) (void)pipeline_done_push(p, idx, &tgt, -5);
            }
        }
        __atomic_store_n(&hw->tp10_submit_mask, 0U, __ATOMIC_RELEASE);
        work_done = 1;
    }

    /* 5. Path B (IFE DISPLAY_FULL WM[4..5] BUF_DONE -> direct Linear NV12 IOSurface complete!) */
    if ((ev & QCOM_CAM_HWEVT_IFE_DISP) != 0U && hw->exec_path == QCOM_CAM_HW_PATH_B_IFE_DIR) {
        if (!hw->active_ife_is_scratch) {
            __atomic_add_fetch(&hw->zero_copy_done, 1U, __ATOMIC_RELAXED);
            hw->active_ife_target.sof_qtimer = hw->done_sof_qtimer;
            (void)pipeline_done_push(p, idx, &hw->active_ife_target, 0);
        }
        if (hw->ife_next_armed) {
            /* Frame N+1 target (or scratch_sink) was ALREADY pre-armed on Frame N CSID_SOF! */
            hw->active_ife_target     = hw->armed_ife_target;
            hw->active_ife_is_scratch = hw->armed_ife_is_scratch;
            hw->ife_next_armed        = 0U;
            hw->armed_ife_is_scratch  = 1U;
        } else {
            QcomCamZeroCopyTarget next_tgt;
            if (pipeline_pop_zc_target(hw, &next_tgt)) {
                hw->active_ife_target     = next_tgt;
                hw->active_ife_is_scratch = 0U;
            } else {
                pipeline_make_scratch_target(hw, m, &next_tgt);
                hw->active_ife_target     = next_tgt;
                hw->active_ife_is_scratch = 1U;
                hw->scratch_drops++;
            }
            (void)pipeline_emit_and_submit_ife_cdm(p, idx, 0, &hw->active_ife_target, 0U);
        }
        work_done = 1;
    }

    /* 5b. Path B SOF Pre-Arm: on Frame N CSID_SOF, immediately arm Frame N+1's queued IOSurface
     *     (or safe scratch_sink) + CSID_RUP_AUP_CMD so Frame N+1 NEVER overwrites Frame N's returned IOSurface! */
    if ((ev & QCOM_CAM_HWEVT_CSID_SOF) != 0U && hw->exec_path == QCOM_CAM_HW_PATH_B_IFE_DIR) {
        if (!hw->ife_next_armed) {
            QcomCamZeroCopyTarget next_tgt;
            if (pipeline_pop_zc_target(hw, &next_tgt)) {
                hw->armed_ife_target     = next_tgt;
                hw->armed_ife_is_scratch = 0U;
            } else {
                pipeline_make_scratch_target(hw, m, &next_tgt);
                hw->armed_ife_target     = next_tgt;
                hw->armed_ife_is_scratch = 1U;
                hw->scratch_drops++;
            }
            hw->ife_next_armed = 1U;
            (void)pipeline_emit_and_submit_ife_cdm(p, idx, 0, &hw->armed_ife_target, 0U);
        } else {
            /* Keep CSID_IPP RUP alive on Master CSID so CSID never stalls in FRAME_DROP! */
            qcom_cam_csid_rup_aup_ex(&p->ops, hw->route.primary.csid_region, 1, 0, 0U);
        }
        work_done = 1;
    }

    /* 5. Path C (IFE_LITE RDI BUF_DONE -> BPS 680 -> IPE 680) */
    if ((ev & QCOM_CAM_HWEVT_STILL_REQ) != 0U && hw->exec_path == QCOM_CAM_HW_PATH_C_BPS_STILL) {
        QcomCamZeroCopyTarget tgt;
        if (pipeline_pop_zc_target(hw, &tgt)) {
            if (s->raw_ring_count > 0U && s->dma_pa[0] != 0ULL) {
                if (qcom_cam_pipeline_submit_bps_still(p, idx, &tgt, s->dma_pa[0], m->raw_stride) != 0) {
                    (void)pipeline_done_push(p, idx, &tgt, -5);
                }
            } else {
                (void)pipeline_done_push(p, idx, &tgt, -2);
            }
        } else {
            hw->scratch_drops++;
        }
        work_done = 1;
    }

    /* 6. Path C Stage 2 (BPS 680 DONE -> IPE 680 STILL_OUT directly into pinned still IOSurface!) */
    if ((ev & QCOM_CAM_HWEVT_BPS_DONE) != 0U && hw->pending_still_active) {
        QcomCamZeroCopyTarget still_tgt = hw->pending_still_target;
        hw->pending_still_active = 0U;
        const QcomCamIpeFrameOpMode op = still_tgt.is_still ? QCOM_CAM_IPE_OP_NRT : QCOM_CAM_IPE_OP_RT;
        if (pipeline_submit_ipe_frame(p, idx, 0U, &still_tgt, 0, op, 1) != 0) {
            (void)pipeline_done_push(p, idx, &still_tgt, -5);
        }
        work_done = 1;
    }

    /* 7. One AF step per frame, after all frame submissions: the phase correlation takes milliseconds and
     *    the lens ramp sleeps. The PD buffer completes at the end of the frame, after the CAF10 grid of
     *    the same frame, so with PD data both inputs come from one frame. Three CAF10 frames without a PD
     *    buffer select contrast AF. */
    if (hw->bufs.stats_va && hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES) {
        int af_due = 0;
        if (s->pd_active && (ev & QCOM_CAM_HWEVT_IFE_PDAF) != 0U) {
            hw->caf_since_pd = 0U;
            af_due = 1;
        } else if ((ev & QCOM_CAM_HWEVT_IFE_CAF) != 0U) {
            if (hw->caf_since_pd < 3U) hw->caf_since_pd++;
            af_due = (!s->pd_active || hw->caf_since_pd >= 3U) ? 1 : 0;
        }
        if (af_due) {
            (void)pipeline_run_hw_af(p, idx);
            work_done = 1;
        }
    }

    return work_done;
}

uint32_t qcom_cam_pipeline_hw_drain_done(QcomCamPipeline *p)
{
    if (!p) return 0U;
    uint32_t drained = 0U;
    uint32_t head = __atomic_load_n(&p->done_head, __ATOMIC_ACQUIRE);
    while (head != __atomic_load_n(&p->done_tail, __ATOMIC_ACQUIRE)) {
        const uint32_t slot = head & (QCOM_CAM_HW_DONE_RING_CAP - 1U);
        if (__atomic_load_n(&p->done_ring[slot].ready, __ATOMIC_ACQUIRE) == 0U) {
            break;
        }
        QcomCamHwDoneItem item = p->done_ring[slot];
        __atomic_store_n(&p->done_ring[slot].ready, 0U, __ATOMIC_RELEASE);
        head++;
        __atomic_store_n(&p->done_head, head, __ATOMIC_RELEASE);
        if (p->done_fn) {
            p->done_fn(p->done_ctx, item.stream_idx, &item.target, (int)item.status);
        }
        drained++;
    }
    return drained;
}

int qcom_cam_pipeline_set_eis_enable(QcomCamPipeline *p, uint32_t idx, int enable)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    p->streams[idx].hw.eis_enabled = enable ? 1U : 0U;
    return 0;
}

void qcom_cam_pipeline_get_hw_telemetry(const QcomCamPipeline *p, QcomCamHwTelemetry *out)
{
    if (!out) return;
    pipe_zero(out, sizeof(*out));
    if (!p) return;

    out->smmu_ready = p->smmu_ready;
    out->icp_ready  = p->icp_ready;
    out->ois_mode   = (uint32_t)p->ois[QCOM_CAM_REAR_MAIN].mode;

    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamStreamHwState *hw = &p->streams[i].hw;
        if (hw->hw_active && out->hw_mode == 0U) {
            out->hw_mode = (uint32_t)hw->exec_path;
        }
        out->cdm_submits    += hw->cdm_submits;
        out->ife_frames     += hw->ife_frames;
        out->ipe_frames     += hw->ipe_frames;
        out->bps_frames     += hw->bps_frames;
        out->zero_copy_done += hw->zero_copy_done;
        out->scratch_drops  += hw->scratch_drops;
        out->ipe_busy_drops += hw->ipe_busy_drops;
        out->eis_samples    += hw->eis_samples;
        if (hw->afd_hz != 0U && out->afd_hz == 0U) {
            out->afd_hz = hw->afd_hz;
        }
    }
    if (out->hw_mode == 0U && p->smmu_ready) {
        out->hw_mode = p->icp_ready ? (uint32_t)QCOM_CAM_HW_PATH_A_IFE_IPE : (uint32_t)QCOM_CAM_HW_PATH_B_IFE_DIR;
    }
}

void qcom_cam_pipeline_get_hw_debug(const QcomCamPipeline *p, QcomCamHwDebug *out)
{
    if (!out) return;
    pipe_zero(out, sizeof(*out));
    if (!p) return;

    out->icp_boot_rc  = p->icp_boot_rc;
    out->icp_gp3_last = p->icp_gp3_last;
    out->icp_fw_ver   = p->icp.fw_version;
    out->icp_sys_init = __atomic_load_n(&p->icp.sys_init_done, __ATOMIC_ACQUIRE);
    out->icp_tx_pkts  = p->icp.tx_packets;
    out->icp_rx_pkts  = p->icp.rx_packets;
    out->icp_sfr_len  = p->icp.sfr_last_len;
    out->csid_sof_cnt = __atomic_load_n(&p->csid_sof_cnt, __ATOMIC_RELAXED);
    out->ife_disp_cnt = __atomic_load_n(&p->ife_disp_cnt, __ATOMIC_RELAXED);
    out->ife_vid_cnt  = __atomic_load_n(&p->ife_vid_cnt, __ATOMIC_RELAXED);
    out->vfe_ovf_cnt  = __atomic_load_n(&p->vfe_ovf_cnt, __ATOMIC_RELAXED);
    out->last_vfe_st0 = __atomic_load_n(&p->last_vfe_st0, __ATOMIC_RELAXED);
    out->cdm_err_cnt  = __atomic_load_n(&p->cdm_err_cnt, __ATOMIC_RELAXED);
    out->cdm_done_cnt = __atomic_load_n(&p->cdm_done_cnt, __ATOMIC_RELAXED);
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS && i < 4U; i++) {
        const QcomCamStreamState *s = &p->streams[i];
        if (s->hw.route.is_dual_ife) out->dual_mask |= (1U << i);
        out->mode_id[i]       = (uint32_t)s->mode_id;
        out->exec_path[i]     = (uint32_t)s->hw.exec_path;
        out->csid_ver[i]      = s->csid_ver;
        out->rst_done[i]      = (uint32_t)__atomic_load_n(&s->rst_done, __ATOMIC_ACQUIRE);
        out->sensor_wr_ok[i]  = s->sensor_wr_ok;
        out->sensor_wr_err[i] = s->sensor_wr_err;
    }
}

void qcom_cam_pipeline_snapshot_hw_fault(QcomCamPipeline *p, int include_vfe_cdm)
{
    if (!p || !p->ops.rd32) return;
    QcomCamHwFaultDiag *hf = &p->hw_fault;
    if (p->smmu_ready) {
        for (uint32_t cb = 0U; cb < QCOM_CAM_SMMU_CB_COUNT; cb++) {
            QcomCamSmmuFaultInfo fi;
            if (qcom_cam_smmu_read_fault(&p->smmu, (QcomCamSmmuCbId)cb, 0, &fi) == QCOM_CAM_SMMU_OK) {
                hf->smmu_fsr[cb]    = fi.fsr;
                hf->smmu_fsynr0[cb] = fi.fsynr0;
                hf->smmu_far[cb]    = fi.far;
            }
        }
        hf->smmu_scr0    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_SCR0);
        hf->smmu_gfsr    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFSR);
        hf->smmu_gfsynr0 = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFSYNR0);
        const uint32_t gf_lo = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFAR_LO);
        const uint32_t gf_hi = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFAR_HI);
        hf->smmu_gfar    = (uint64_t)gf_lo | ((uint64_t)gf_hi << 32);

        const QcomCamSmmuDomain *cdom = &p->smmu.domains[QCOM_CAM_SMMU_CB_CDM];
        const uint32_t cbi = (uint32_t)cdom->cb_idx;
        const uint32_t cbb = cdom->cb_mmio_base;
        const uint32_t gr1 = p->smmu.page_size;
        hf->cdm_cb_idx   = cbi;
        hf->cdm_cb_sctlr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_SCTLR);
        hf->cdm_cb_tcr   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TCR);
        hf->cdm_cb_tcr2  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TCR2);
        hf->cdm_cb_mair0 = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_MAIR0);
        hf->cdm_cb_cbar  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, gr1 + QCOM_CAM_SMMU_GR1_CBAR(cbi));
        hf->cdm_cb_cba2r = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, gr1 + QCOM_CAM_SMMU_GR1_CBA2R(cbi));
        const uint32_t tt_lo = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TTBR0_LO);
        const uint32_t tt_hi = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TTBR0_HI);
        hf->cdm_cb_ttbr0 = (uint64_t)tt_lo | ((uint64_t)tt_hi << 32);
        const uint32_t cdm_slot = (uint32_t)p->smmu.sid_smr_slot[7];
        hf->cdm_sid_smr  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_SMR(cdm_slot));
        hf->cdm_sid_s2cr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_S2CR(cdm_slot));
        hf->smmu_snap_valid = 1U;
    }
    if (!include_vfe_cdm) return;

    if (p->cdm_ready && p->cdm[0].initialized) {
        hf->cdm_pend_rb0      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_BL_FIFO_PEND_RB0);
        hf->cdm_irq_st0       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_IRQ_STATUS(0U));
        hf->cdm_irq_mask0     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_IRQ_MASK(0U));
        hf->cdm_dbg_st        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_DEBUG_STATUS);
        hf->cdm_cur_bl_base   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CURRENT_BL_BASE);
        hf->cdm_cur_bl_len    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CURRENT_BL_LEN);
        hf->cdm_last_ahb_addr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_LAST_AHB_ADDR);
        hf->cdm_bad_ahb_addr  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR);
        hf->cdm_core_en       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CORE_EN);
        hf->cdm_wait_st       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_WAIT_STATUS);
        hf->cdm_ahb_base      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CURRENT_USED_AHB_BASE);
        hf->cdm_last_ahb_data = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_LAST_AHB_DATA);
        hf->cdm_bad_ahb_data  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_LAST_BAD_AHB_DATA);
        hf->cdm_icl_st        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_ICL_STATUS);
        hf->cdm_icl_bl        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_ICL_LAST_INV_BL_BASE);
        for (uint32_t k = 0U; k < 4U; k++) {
            hf->cdm_icl_d[k] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_ICL_DATA(k));
        }
        hf->cdm_core_cfg      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CORE_CFG);
        hf->cdm_fe_cfg        = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_FE_CFG);
        hf->cdm_fifo_cfg0     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_BL_FIFO_CFG(0U));
        hf->cdm_cgc_cfg       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CGC_CFG);
        hf->cdm_titan_ver     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_TITAN_VERSION);
        hf->cdm_core_dbug     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_CORE_DBUG);
        hf->cdm_comp_wait0    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_COMP_WAIT_STATUS0);
        hf->cdm_comp_wait1    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_COMP_WAIT_STATUS1);
        hf->cdm_fifo_base_rb  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_BL_FIFO_BASE_RB);
        hf->cdm_fifo_len_rb   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_RT_CDM0, QCOM_CAM_CDM_BL_FIFO_LEN_RB);
        hf->camcc_cpas_ahb      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_AHB_CBCR);
        hf->camcc_cpas_fast_ahb = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_FAST_AHB_CBCR);
        hf->camcc_camnoc_axi    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_AXI_CBCR);
        hf->camcc_core_ahb      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CORE_AHB_CBCR);
        hf->camcc_camnoc_rcgr   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_AXI_RCGR);
        hf->camcc_fast_ahb_rcgr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_FAST_AHB_RCGR);
        hf->cpas_qchan_ctrl     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_CTRL);
        hf->cpas_qchan_status   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_STATUS);
        hf->camnoc_sbm_st       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMNOC, SM8550_CAMNOC_SBM_STATUS);
        hf->cdm_snap_valid    = 1U;
    }

    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamStreamHwState *hw = &p->streams[i].hw;
        if (hw->hw_active && !hw->route.is_lite &&
            (hw->route.primary.vfe_region == QCOM_CAM_REG_VFE0 ||
             (hw->route.is_dual_ife && hw->route.secondary.vfe_region == QCOM_CAM_REG_VFE0))) {
            hf->vfe_bus_st0     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_IRQ_STATUS_0);
            hf->vfe_bus_st1     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_IRQ_STATUS_1);
            hf->vfe_img_sz_viol = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_IMAGE_SIZE_VIOLATION);
            hf->vfe_bus_ovf     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_OVERFLOW_STATUS);
            hf->vfe_cons_viol   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_CONS_VIOLATION_STATUS);
            hf->vfe_core_cfg0   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_CORE_CFG_0);
            hf->vfe_top_st0    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_IRQ_STATUS_0);
            hf->vfe_hw_ver     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_HW_VERSION);
            hf->camcc_ife0_bcr   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_IFE_0_BCR);
            hf->camcc_ife0_gdscr = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_IFE_0_GDSCR);
            hf->camcc_ife0_cbcr  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_IFE_0_CBCR);
            hf->camcc_ife0_cpas  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IFE_0_CBCR);
            hf->camcc_ife0_ahb   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_IFE_0_FAST_AHB_CBCR);
            hf->camcc_pll3_mode  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CAMCC, CAMCC_PLL3_BASE + CAMCC_PLL_MODE);
            hf->csid0_cfg0       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_CFG0(CSID780_IPP_BASE));
            hf->csid0_ctrl       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_CTRL(CSID780_IPP_BASE));
            hf->csid0_cfg1       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_CFG1(CSID780_IPP_BASE));
            hf->csid0_dbg0       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_IPP_BASE + 0x44U);
            hf->csid0_dbg1       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_IPP_BASE + 0x40U);
            hf->csid0_halt       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_IPP_BASE + 0x48U);
            hf->csid0_fdrop      = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_FRM_DROP_PAT(CSID780_IPP_BASE));
            hf->csid0_rx_pkts    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_RX_TOTAL_PKTS_RCVD);
            hf->csid_wrap0       = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID_WRAPPER, CSID780_WRAPPER_IO_PATH_CFG0(0U));
            hf->vfe0_top_mask0   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_IRQ_MASK_0);
            hf->vfe0_bus_mask0   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_IRQ_MASK_0);
            hf->vfe0_wm0_cfg     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_CFG);
            hf->vfe0_wm0_addr    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_IMAGE_ADDR);
            hf->vfe0_wm0_img0    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_IMAGE_CFG_0);
            hf->vfe0_wm4_cfg     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(4U) + IFE780_WM_CFG);
            hf->vfe0_top_st0_seen = __atomic_load_n(&p->vfe0_top_st0_seen, __ATOMIC_RELAXED);
            hf->vfe0_top_st1     = __atomic_load_n(&p->vfe0_top_st1_seen, __ATOMIC_RELAXED) |
                                   p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_IRQ_STATUS_1);
            hf->vfe0_ipp_viol    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_IPP_VIOLATION_STATUS);
            hf->vfe0_diag_fc     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_DIAG_FRM_CNT_STATUS_0);
            /* Scan all 27 WMs for constraint errors (cam_vfe_bus_ver3_get_constraint_errors).
             * When zero constraint errors exist, snapshot WM0 & WM8 ADDR_STATUS_0 (+0x74)
             * so live telemetry shows whether BUS_WR consumed frame IOVAs. */
            uint32_t wm_err_mask = 0U, first_err_dbg1 = 0U;
            for (uint32_t w = 0U; w < IFE780_WM_COUNT; w++) {
                const uint32_t d1 = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(w) + IFE780_WM_DEBUG_STATUS_1);
                if (d1 != 0U) {
                    wm_err_mask |= (1U << w);
                    if (first_err_dbg1 == 0U) first_err_dbg1 = d1;
                }
            }
            if (wm_err_mask != 0U) {
                hf->vfe0_wm0_dbg0 = wm_err_mask;
                hf->vfe0_wm0_dbg1 = first_err_dbg1;
            } else {
                hf->vfe0_wm0_dbg0 = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_ADDR_STATUS_0);
                hf->vfe0_wm0_dbg1 = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_ADDR_STATUS_0);
            }
            hf->vfe0_bus_st0_seen = __atomic_load_n(&p->vfe0_bus_st0_seen, __ATOMIC_RELAXED) |
                                    p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_IRQ_STATUS_0);
            hf->vfe0_bus_dbg_top  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_DEBUG_STATUS_TOP);
            hf->csid0_ipp_seen    = __atomic_load_n(&p->csid0_ipp_seen, __ATOMIC_RELAXED);
            hf->vfe0_wm0_ubwc     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + 0x80U); /* WM0 ADDR_STATUS_3 */
            static const uint8_t kTdIdx[9] QCOM_CAM_RO_DATA = { 3U, 4U, 6U, 7U, 8U, 9U, 10U, 13U, 14U };
            for (uint32_t k = 0U; k < 9U; k++) {
                hf->vfe0_top_dbg[k] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_DEBUG((uint32_t)kTdIdx[k]));
            }
            /* H16CamHw16: Deep BUS_WR WM0/WM1/WM8/WM11 readback */
            hf->vfe0_bus_ubwc_static = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_BUS_UBWC_STATIC_CFG);
            hf->vfe0_wm0_extra[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_IMAGE_CFG_2);
            hf->vfe0_wm0_extra[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_PACKER_CFG);
            hf->vfe0_wm0_extra[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_MODE_CFG);
            hf->vfe0_wm0_extra[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + 0x78U); /* ADDR_STATUS_1 */
            hf->vfe0_wm0_extra[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_DEBUG_STATUS_0);
            hf->vfe0_wm1_extra[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(1U) + IFE780_WM_CFG);
            hf->vfe0_wm1_extra[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(1U) + IFE780_WM_IMAGE_CFG_0);
            hf->vfe0_wm1_extra[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(1U) + IFE780_WM_ADDR_STATUS_0);
            hf->vfe0_wm1_extra[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(1U) + 0x80U);
            hf->vfe0_wm1_extra[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(1U) + IFE780_WM_DEBUG_STATUS_0);
            hf->vfe0_wm8_extra[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_CFG);
            hf->vfe0_wm8_extra[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_IMAGE_ADDR);
            hf->vfe0_wm8_extra[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_IMAGE_CFG_0);
            hf->vfe0_wm8_extra[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_FRAMEDROP_PAT);
            hf->vfe0_wm8_extra[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + 0x80U);
            hf->vfe0_wm8_extra[5] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(8U) + IFE780_WM_DEBUG_STATUS_0);
            hf->vfe0_wm11_extra[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(11U) + IFE780_WM_CFG);
            hf->vfe0_wm11_extra[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(11U) + IFE780_WM_IMAGE_ADDR);
            hf->vfe0_wm11_extra[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(11U) + IFE780_WM_ADDR_STATUS_0);
            hf->vfe0_wm11_extra[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(11U) + 0x80U);
            /* H16CamHw17: Post-BLS IFE module readback + DIAG_SENSOR_STATUS + stats_va words */
            hf->vfe0_mod_rb[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_DEMOSAIC361_CFG);
            hf->vfe0_mod_rb[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_CC141_CFG);
            hf->vfe0_mod_rb[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_GAMMA151_BASE + 0x60U);
            hf->vfe0_mod_rb[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_CST12_CFG);
            hf->vfe0_mod_rb[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_SFE_HDR_MUX_CFG);
            hf->vfe0_mod_rb[5] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_CORE_CFG_1);
            hf->vfe0_vid_rb[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_Y);
            hf->vfe0_vid_rb[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_C);
            hf->vfe0_vid_rb[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_RNDCLAMP);
            hf->vfe0_vid_rb[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_CROP);
            hf->vfe0_vid_rb[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_CROP + 4U);
            hf->vfe0_vid_rb[5] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_RNDCLAMP + 0x200U);
            hf->vfe0_fd_rb[0]  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_FD_MNDS_Y);
            hf->vfe0_fd_rb[1]  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_FD_RNDCLAMP);
            hf->vfe0_fd_rb[2]  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_FD_CROP);
            hf->vfe0_fd_rb[3]  = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_FD_CROP + 4U);
            hf->vfe0_diag_s[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0054U); /* DIAG_SENSOR_STATUS_0 */
            hf->vfe0_diag_s[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0058U); /* DIAG_SENSOR_STATUS_1 */
            if (hw->bufs.stats_va && hw->bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES) {
                const uint32_t *aec = (const uint32_t *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_AEC_BE);
                const uint32_t *awb = (const uint32_t *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_AWB_BG);
                const uint32_t *rs  = (const uint32_t *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_RS16);
                const uint32_t *ih  = (const uint32_t *)(const void *)(hw->bufs.stats_va + QCOM_CAM_STATS_OFF_IHIST);
                hf->vfe0_stats_w[0] = aec[0];
                hf->vfe0_stats_w[1] = aec[1];
                hf->vfe0_stats_w[2] = awb[0];
                hf->vfe0_stats_w[3] = rs[0];
                hf->vfe0_ihist_w[0] = ih[0];
                uint32_t ih_sum = 0U;
                for (uint32_t k = 0U; k < 64U; k++) ih_sum += ih[k];
                hf->vfe0_ihist_w[1] = ih_sum;
            }
            /* H16CamHw18: Post-CST IHIST (WM19) tap + top/bus/pre-Demosaic/WM0 readbacks */
            hf->vfe0_wm19[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(19U) + IFE780_WM_CFG);
            hf->vfe0_wm19[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(19U) + IFE780_WM_IMAGE_ADDR);
            hf->vfe0_wm19[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(19U) + IFE780_WM_ADDR_STATUS_0);
            hf->vfe0_wm19[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(19U) + 0x80U);
            hf->vfe0_top_misc[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0018U);
            hf->vfe0_top_misc[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x001CU);
            hf->vfe0_top_misc[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0020U);
            hf->vfe0_top_misc[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0080U);
            hf->vfe0_top_misc[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0084U);
            hf->vfe0_top_misc[5] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0088U);
            hf->vfe0_top_misc[6] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0C5CU);
            hf->vfe0_pre_mod[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_DEMUX10_CFG);
            hf->vfe0_pre_mod[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_DEMUXBLS14_CFG);
            hf->vfe0_pre_mod[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_LSC421_BASE + 0x60U);
            hf->vfe0_pre_mod[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_WB211_CFG);
            hf->vfe0_pre_mod[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_BLS121_CFG);
            hf->vfe0_td_extra[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_DEBUG(1U));
            hf->vfe0_td_extra[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_DEBUG(2U));
            hf->vfe0_td_extra[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_DEBUG(11U));
            hf->vfe0_td_extra[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_TOP_DEBUG(12U));
            hf->vfe0_wm0_more[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_FRAME_INCR);
            hf->vfe0_wm0_more[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_IMAGE_CFG_1);
            hf->vfe0_wm0_more[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_FRAMEDROP_PER);
            hf->vfe0_wm0_more[3] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_FRAMEDROP_PAT);
            hf->vfe0_wm0_more[4] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_META_ADDR);
            hf->vfe0_wm0_more[5] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_META_CFG);
            /* H16CamHw19: CSID0 format-measure/RUP + VFE0 LSC/MNDS/WM14/WM18 readbacks */
            hf->csid0_rup_aup     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_RUP_AUP_CMD);
            hf->csid0_fdrop_per   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_FRM_DROP_PER(CSID780_IPP_BASE));
            hf->csid0_fmt_meas[0] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_FMT_MEAS_H(CSID780_IPP_BASE));
            hf->csid0_fmt_meas[1] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_PXL_FMT_MEAS_V(CSID780_IPP_BASE));
            hf->csid0_fmt_meas[2] = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CSID0, CSID780_IPP_BASE + 0x94U);
            hf->vfe0_diag_fc1     = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, 0x0060U);
            hf->vfe0_wm14_18[0]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(14U) + IFE780_WM_ADDR_STATUS_0);
            hf->vfe0_wm14_18[1]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_WM_BASE(18U) + IFE780_WM_ADDR_STATUS_0);
            hf->vfe0_lsc_rb[0]    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_LSC421_BASE + 0x58U);
            hf->vfe0_lsc_rb[1]    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_LSC421_BASE + 0x68U);
            hf->vfe0_lsc_rb[2]    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_LSC421_BASE + 0x6CU);
            hf->vfe0_lsc_rb[3]    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_MOD_LSC421_BASE + 0x70U);
            hf->vfe0_mnds_rb[0]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_Y + 0x04U);
            hf->vfe0_mnds_rb[1]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_Y + 0x08U);
            hf->vfe0_mnds_rb[2]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_C + 0x04U);
            hf->vfe0_mnds_rb[3]   = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_VFE0, IFE780_PATH_VID_MNDS_C + 0x08U);
            hf->vfe_snap_valid = 1U;
            break;
        }
    }
}

void qcom_cam_pipeline_get_hw_fault(const QcomCamPipeline *p, QcomCamHwFaultDiag *out)
{
    if (!out) return;
    pipe_zero(out, sizeof(*out));
    if (!p) return;
    *out = p->hw_fault;
}

/* ============================================================================
 * RAW10 / PD Ring Attachment & Legacy RDI Capture Path (Zero CPU Pixel Debayer)
 * ============================================================================ */

int qcom_cam_pipeline_attach_raw_ring(QcomCamPipeline *p, uint32_t idx,
                                      uint8_t *const *vas, const uint64_t *pas,
                                      uint32_t slot_count, uint32_t bytes)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !vas || !pas) return -1;
    if (slot_count < 2U || slot_count > QCOM_CAM_RAW_RING_SLOTS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return -4;

    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || bytes < m->raw_bytes) return -2;

    for (uint32_t i = 0U; i < slot_count; i++) {
        if (!vas[i] || !pas[i] || (pas[i] & 0xFFULL) != 0ULL ||
            pas[i] + (uint64_t)m->raw_bytes > VFE780_MAX_PA) {
            return -3;
        }
    }
    for (uint32_t i = 0U; i < QCOM_CAM_RAW_RING_SLOTS; i++) {
        s->dma_va[i] = (i < slot_count) ? vas[i] : NULL;
        s->dma_pa[i] = (i < slot_count) ? pas[i] : 0ULL;
    }
    s->dma_bytes      = bytes;
    s->raw_ring_count = slot_count;
    return 0;
}

int qcom_cam_pipeline_attach_pd_ring(QcomCamPipeline *p, uint32_t idx,
                                     uint8_t *const *vas, const uint64_t *pas,
                                     uint32_t slot_count, uint32_t bytes)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !vas || !pas) return -1;
    if (slot_count < 2U || slot_count > QCOM_CAM_PD_RING_SLOTS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return -4;

    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    QcomCamPdModeInfo pm;
    if (!m || !qcom_cam_sensor_mode_pd_info(s->sensor_id, m, &pm) || bytes < pm.pd_bytes) {
        return -2;
    }

    for (uint32_t i = 0U; i < slot_count; i++) {
        if (!vas[i] || !pas[i] || (pas[i] & 0xFFULL) != 0ULL ||
            pas[i] + (uint64_t)pm.pd_bytes > VFE780_MAX_PA) {
            return -3;
        }
    }
    for (uint32_t i = 0U; i < QCOM_CAM_PD_RING_SLOTS; i++) {
        s->pd_va[i] = (i < slot_count) ? vas[i] : NULL;
        s->pd_pa[i] = (i < slot_count) ? pas[i] : 0ULL;
    }
    s->pd_bytes      = bytes;
    s->pd_ring_count = slot_count;
    return 0;
}

void qcom_cam_pipeline_detach_rings(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return;
    for (uint32_t i = 0U; i < QCOM_CAM_RAW_RING_SLOTS; i++) {
        s->dma_va[i] = NULL;
        s->dma_pa[i] = 0ULL;
    }
    for (uint32_t i = 0U; i < QCOM_CAM_PD_RING_SLOTS; i++) {
        s->pd_va[i] = NULL;
        s->pd_pa[i] = 0ULL;
    }
    s->dma_bytes      = 0U;
    s->raw_ring_count = 0U;
    s->pd_bytes       = 0U;
    s->pd_ring_count  = 0U;
    s->pd_active      = 0U;
}

int qcom_cam_pipeline_attach_dma(QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *va0, uint64_t pa0,
                                 uint8_t *va1, uint64_t pa1,
                                 uint32_t bytes, int shared)
{
    (void)shared;
    uint8_t *vas[2] = { va0, va1 };
    const uint64_t pas[2] = { pa0, pa1 };
    return qcom_cam_pipeline_attach_raw_ring(p, idx, vas, pas, 2U, bytes);
}

int qcom_cam_pipeline_start_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !p->powered_up) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, mode);
    if (!d || !m) return -2;
    if (s->raw_ring_count < 2U || !s->dma_pa[0] || !s->dma_pa[1] || s->dma_bytes < m->raw_bytes) {
        return -3;
    }
    if (pipeline_sensor_is_streaming(p, s->sensor_id, idx)) return -6;
    if (__atomic_exchange_n(&s->streaming, 1, __ATOMIC_ACQ_REL) != 0) return 0;

    s->mode_id = mode;
    if (qcom_cam_hw_sensor_power_get(&p->ops, &p->power, (uint32_t)s->sensor_id) != 0) {
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -7;
    }
    p->sensors_awake = 1U;

    const int has_pd = qcom_cam_sensor_mode_pd_info(s->sensor_id, m, &s->pd_mode);
    const int pd_active = (has_pd && s->pd_ring_count >= 2U &&
                           s->pd_pa[0] && s->pd_pa[1] && s->pd_bytes >= s->pd_mode.pd_bytes) ? 1 : 0;
    s->pd_active = (uint8_t)pd_active;

    for (uint32_t i = 0U; i < s->raw_ring_count; i++) {
        uint32_t cb = p->smmu_cb;
        if (qcom_cam_smmu_ensure_bypass_range(&p->ops, s->dma_pa[i], s->dma_bytes,
                                              (p->smmu_cb == 0xFFFFFFFFU) ? &cb : NULL) != 0) {
            qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
            __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
            return -4;
        }
        if (p->smmu_cb == 0xFFFFFFFFU) {
            p->smmu_cb         = cb;
            p->bringup.smmu_cb = cb;
        }
    }
    if (pd_active) {
        for (uint32_t i = 0U; i < s->pd_ring_count; i++) {
            if (qcom_cam_smmu_ensure_bypass_range(&p->ops, s->pd_pa[i], s->pd_bytes, NULL) != 0) {
                qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
                __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
                return -4;
            }
        }
    }

    s->raw_hw_slot = 0U;
    __atomic_store_n(&s->raw_latest_slot, (s->raw_ring_count >= 3U) ? 1U : 0U, __ATOMIC_RELEASE);
    s->raw_cpu_slot = (s->raw_ring_count >= 3U) ? 2U : 0U;
    s->pd_hw_slot   = 0U;
    __atomic_store_n(&s->pd_latest_slot, (s->pd_ring_count >= 3U) ? 1U : 0U, __ATOMIC_RELEASE);
    s->pd_cpu_slot  = (s->pd_ring_count >= 3U) ? 2U : 0U;

    s->active_buf      = 0U;
    s->ready_buf       = 0U;
    s->hw_frames       = 0U;
    s->pd_frames       = 0U;
    s->sensor_wr_ok    = 0U;
    s->sensor_wr_err   = 0U;
    s->pd_rdi_irq_last = 0U;
    __atomic_store_n(&s->rst_done, 0, __ATOMIC_RELEASE);

    const uint8_t active_lanes = (m->csi_lanes != 0U) ? m->csi_lanes : d->csi_lanes;
    const uint8_t active_dt    = (m->raw_dt != 0U) ? m->raw_dt : CSID780_DT_RAW10;
    const uint32_t rdi_mask    = pd_active ? 0x03U : 0x01U;

    if (d->is_cphy) {
        qcom_cam_csiphy_enable_cphy(&p->ops, d->csiphy_region);
    } else if (m->settle_cnt != 0U) {
        qcom_cam_csiphy_enable_with_settle(&p->ops, d->csiphy_region, active_lanes,
                                           d->lane_pos, m->settle_cnt);
    } else {
        qcom_cam_csiphy_enable(&p->ops, d->csiphy_region, active_lanes, d->lane_pos,
                               m->link_freq_hz, CSIPHY_SM8550_DEFAULT_TIMER);
    }

    (void)qcom_cam_csid_reset_multi(&p->ops, d->csid_region, (int)d->csid_is_lite, rdi_mask,
                                    &s->rst_done, &s->csid_ver);

    QcomCamCsidConfig ccfgs[2];
    ccfgs[0].csiphy_id   = d->csiphy_id;
    ccfgs[0].lane_cnt    = active_lanes;
    ccfgs[0].lane_assign = d->lane_assign;
    ccfgs[0].rdi         = 0U;
    ccfgs[0].vc          = 0U;
    ccfgs[0].data_type   = active_dt;
    ccfgs[0].is_cphy     = d->is_cphy;

    if (pd_active) {
        ccfgs[1]           = ccfgs[0];
        ccfgs[1].rdi       = 1U;
        ccfgs[1].vc        = s->pd_mode.pd_vc;
        ccfgs[1].data_type = s->pd_mode.pd_dt;
    }

    qcom_cam_csid_configure_multi(&p->ops, d->csid_region, d->csid_hw_idx, (int)d->csid_is_lite,
                                  ccfgs, pd_active ? 2U : 1U, 1);

    if (qcom_cam_vfe_wm_start_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite, d->rdi0_wm,
                                 s->dma_pa[0], m->raw_stride, m->raw_height) != 0) {
        qcom_cam_csid_stop_multi(&p->ops, d->csid_region, rdi_mask);
        qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);
        qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -5;
    }
    if (pd_active) {
        if (qcom_cam_vfe_wm_start_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite, d->rdi1_wm,
                                     s->pd_pa[0], s->pd_mode.pd_stride, s->pd_mode.pd_height) != 0) {
            qcom_cam_vfe_wm_stop_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite, d->rdi0_wm);
            qcom_cam_csid_stop_multi(&p->ops, d->csid_region, rdi_mask);
            qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);
            qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
            __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
            return -5;
        }
    }

    qcom_cam_csid_rup_aup_mask(&p->ops, d->csid_region, rdi_mask);
    (void)qcom_cam_cci_reset_master(&p->ops, d->cci_region, d->cci_master,
                                    (int)p->bringup.cci_clk_37m5, QCOM_CAM_CCI_FAST);

    const uint8_t *lrc_ptr = NULL;
    const uint8_t *qsc_ptr = NULL;
    int lrc_ok = 0, qsc_ok = 0;
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && !p->power.imx800_sram_valid && p->pdaf_cal[0].spc_available) {
        if (p->pdaf_cal[0].lrc_valid) { lrc_ptr = p->pdaf_cal[0].lrc; lrc_ok = 1; }
        if (p->pdaf_cal[0].qsc_valid) { qsc_ptr = p->pdaf_cal[0].qsc; qsc_ok = 1; }
    } else if (s->sensor_id == QCOM_CAM_FRONT && p->front_qsc_valid) {
        qsc_ptr = p->front_qsc;
        qsc_ok  = 1;
    }
    (void)qcom_cam_sensor_start_stream_mode_cal(&p->ops, s->sensor_id, s->mode_id,
                                                lrc_ptr, lrc_ok, qsc_ptr, qsc_ok,
                                                &s->sensor_wr_ok, &s->sensor_wr_err);
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && s->sensor_wr_err == 0U && (lrc_ok || qsc_ok)) {
        p->power.imx800_sram_valid = 1U;
        if (lrc_ok) p->lrc_uploaded = 1U;
        if (qsc_ok) p->qsc_uploaded = 1U;
    }

    if (qcom_cam_sensor_has_ois(s->sensor_id)) {
        if (qcom_cam_ois_init(&p->ops, s->sensor_id, &p->eeprom[s->sensor_id],
                              &p->ois[s->sensor_id]) == 0U) {
            const QcomCamOisMode target_ois = qcom_cam_sensor_mode_is_still(s->mode_id)
                                                  ? QCOM_CAM_OIS_MODE_STILL
                                                  : QCOM_CAM_OIS_MODE_MOVIE;
            (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id, &p->ois[s->sensor_id], target_ois);
            pipeline_sync_ois_gyro_roles(p);
        }
    }

    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        if (qcom_cam_vcm_init(&p->ops, s->sensor_id) == 0U) {
            const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
            const int use_pdaf = (pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
            qcom_cam_af_stream_start(&s->af, pipeline_peer_distance(p, idx), use_pdaf);
            if (s->af.auto_enabled || s->af.continuous) {
                qcom_cam_af_trigger_hybrid(&s->af, use_pdaf);
            }
            if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac,
                                        s->af.vcm_data_bits) == 0U) {
                (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                                  &p->eeprom[s->sensor_id], s->af.cur_dac);
            }
        }
    }

    const uint8_t  ae_auto   = s->ae.auto_enabled;
    const uint8_t  ae_locked = s->ae.locked;
    const int32_t  ae_bias   = s->ae.ev_bias_q8;
    const uint8_t  awb_lock  = s->awb.locked;
    const uint8_t  awb_man   = s->awb.manual_gains;
    const uint32_t awb_mr    = s->awb.manual_r_q12;
    const uint32_t awb_mg    = s->awb.manual_g_q12;
    const uint32_t awb_mb    = s->awb.manual_b_q12;
    qcom_cam_ae_init(&s->ae, s->sensor_id, s->mode_id, s->ae.antiband);
    s->sensor_temp_valid = 0U;
    s->ae.auto_enabled = ae_auto;
    s->ae.locked       = ae_locked;
    s->ae.ev_bias_q8   = ae_bias;
    qcom_cam_awb_init(&s->awb, s->sensor_id);
    s->awb.locked       = awb_lock;
    s->awb.manual_gains = awb_man;
    if (awb_man) qcom_cam_awb_set_manual_gains(&s->awb, awb_mr, awb_mg, awb_mb);
    sync_stream_isp_calibration(p, idx);
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, 0U);
    return 0;
}

int qcom_cam_pipeline_start(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    return qcom_cam_pipeline_start_mode(p, idx, p->streams[idx].mode_id);
}

void qcom_cam_pipeline_stop(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    if (s->hw.hw_active) {
        qcom_cam_pipeline_stop_hw_zero_copy(p, idx);
        return;
    }
    if (__atomic_exchange_n(&s->streaming, 0, __ATOMIC_ACQ_REL) == 0) return;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    if (!d) return;

    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        uint16_t final_dac = s->af.cur_dac;
        (void)qcom_cam_vcm_park_lens(&p->ops, s->sensor_id, s->af.cur_dac,
                                     s->af.vcm_data_bits, 0, &final_dac, NULL);
        s->af.cur_dac = final_dac;
        (void)qcom_cam_vcm_standby(&p->ops, s->sensor_id);
    }

    if (qcom_cam_sensor_has_ois(s->sensor_id) && p->ois[s->sensor_id].chip != QCOM_CAM_OIS_NONE) {
        (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id,
                                         &p->ois[s->sensor_id], QCOM_CAM_OIS_MODE_OFF);
        p->ois[s->sensor_id].gyro_is_master = 0U;
        pipeline_sync_ois_gyro_roles(p);
    }

    const uint32_t rdi_mask = s->pd_active ? 0x03U : 0x01U;
    qcom_cam_sensor_stop_stream(&p->ops, s->sensor_id);
    qcom_cam_vfe_wm_stop_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite, d->rdi0_wm);
    if (s->pd_active) {
        qcom_cam_vfe_wm_stop_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite, d->rdi1_wm);
    }
    qcom_cam_csid_stop_multi(&p->ops, d->csid_region, rdi_mask);
    qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);
    s->pd_active = 0U;
    qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
}

void qcom_cam_pipeline_idle(QcomCamPipeline *p)
{
    if (!p || !p->powered_up) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        qcom_cam_pipeline_stop(p, i);
    }
    qcom_cam_pipeline_idle_icp(p);
    qcom_cam_hw_idle_collapse(&p->ops, &p->power);
    p->power.imx800_sram_valid = 0U;
    p->sensors_awake           = 0U;
}

void qcom_cam_pipeline_wake(QcomCamPipeline *p)
{
    if (!p || !p->powered_up || p->sensors_awake) return;
    pipe_trace(p, 11U, (uint32_t)p->smmu_ready, 0U);
    (void)qcom_cam_hw_idle_resume(&p->ops, &p->power);
    if (p->smmu_ready) {
        pipe_trace(p, 12U, 0U, 0U);
        (void)qcom_cam_camnoc_init_qos(&p->ops, &p->camnoc_qos);
        pipe_trace(p, 13U, 0U, 0U);
        for (uint32_t c = 0U; c < 5U; c++) {
            if (p->cdm[c].initialized) {
                (void)qcom_cam_cdm_reset(&p->cdm[c], 1);
            }
        }
    }
    p->power.imx800_sram_valid = 0U;
    p->sensors_awake           = 1U;
}

int qcom_cam_pipeline_isr_ex(QcomCamPipeline *p, uint32_t idx, int *out_raw_ready, int *out_pd_ready)
{
    if (out_raw_ready) *out_raw_ready = 0;
    if (out_pd_ready)  *out_pd_ready  = 0;
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0;
    QcomCamStreamState *s = &p->streams[idx];
    if (!__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return 0;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    if (!d) return 0;

    const uint32_t rdi_mask = s->pd_active ? 0x03U : 0x01U;
    QcomCamCsidIrqEvent ev;
    if (!qcom_cam_csid_handle_irq_multi(&p->ops, d->csid_region, (int)d->csid_is_lite, rdi_mask, &ev)) {
        return 0;
    }

    s->isr_count++;
    if (ev.rx_status)       s->rx_irq_last     = ev.rx_status;
    if (ev.rdi_statuses[0]) s->rdi_irq_last    = ev.rdi_statuses[0];
    if (ev.rdi_statuses[1]) s->pd_rdi_irq_last = ev.rdi_statuses[1];
    if (ev.reset_done)      __atomic_store_n(&s->rst_done, 1, __ATOMIC_RELEASE);

    uint32_t rup_bits = 0U;
    if ((ev.buf_done_rdi_mask & 1U) != 0U) {
        uint32_t next_slot;
        if (s->raw_ring_count >= 3U) {
            const uint32_t done = s->raw_hw_slot;
            const uint32_t prev = __atomic_exchange_n(&s->raw_latest_slot,
                                                      done | QCOM_CAM_SLOT_FRESH_BIT,
                                                      __ATOMIC_ACQ_REL);
            next_slot      = prev & QCOM_CAM_SLOT_IDX_MASK;
            s->raw_hw_slot = next_slot;
            s->ready_buf   = done;
            s->active_buf  = next_slot;
        } else {
            const uint32_t done = s->raw_hw_slot & 1U;
            next_slot           = done ^ 1U;
            s->raw_hw_slot      = next_slot;
            s->ready_buf        = done;
            s->active_buf       = next_slot;
            __atomic_store_n(&s->raw_latest_slot, done | QCOM_CAM_SLOT_FRESH_BIT, __ATOMIC_RELEASE);
        }
        if (next_slot < s->raw_ring_count && s->dma_pa[next_slot] != 0ULL) {
            (void)qcom_cam_vfe_wm_update_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite,
                                            d->rdi0_wm, s->dma_pa[next_slot]);
            rup_bits |= 1U;
        }
        s->hw_frames++;
        if (out_raw_ready) *out_raw_ready = 1;
    }

    if (s->pd_active && (ev.buf_done_rdi_mask & 2U) != 0U) {
        uint32_t next_pd;
        if (s->pd_ring_count >= 3U) {
            const uint32_t done = s->pd_hw_slot;
            const uint32_t prev = __atomic_exchange_n(&s->pd_latest_slot,
                                                      done | QCOM_CAM_SLOT_FRESH_BIT,
                                                      __ATOMIC_ACQ_REL);
            next_pd       = prev & QCOM_CAM_SLOT_IDX_MASK;
            s->pd_hw_slot = next_pd;
        } else {
            const uint32_t done = s->pd_hw_slot & 1U;
            next_pd             = done ^ 1U;
            s->pd_hw_slot       = next_pd;
            __atomic_store_n(&s->pd_latest_slot, done | QCOM_CAM_SLOT_FRESH_BIT, __ATOMIC_RELEASE);
        }
        if (next_pd < s->pd_ring_count && s->pd_pa[next_pd] != 0ULL) {
            (void)qcom_cam_vfe_wm_update_ex(&p->ops, d->vfe_region, (int)d->vfe_is_lite,
                                            d->rdi1_wm, s->pd_pa[next_pd]);
            rup_bits |= 2U;
        }
        s->pd_frames++;
        if (out_pd_ready) *out_pd_ready = 1;
    }

    if (rup_bits != 0U) {
        qcom_cam_csid_rup_aup_mask(&p->ops, d->csid_region, rup_bits);
    }
    return 1;
}

int qcom_cam_pipeline_isr(QcomCamPipeline *p, uint32_t idx, int *out_frame_ready)
{
    return qcom_cam_pipeline_isr_ex(p, idx, out_frame_ready, NULL);
}

int qcom_cam_pipeline_acquire_raw_slot(QcomCamPipeline *p, uint32_t idx,
                                       const uint8_t **out_va, uint32_t *out_bytes)
{
    if (out_va) *out_va = NULL;
    if (out_bytes) *out_bytes = 0U;
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (s->hw_frames == 0U || s->raw_ring_count < 2U) return -2;

    uint32_t slot;
    if (s->raw_ring_count >= 3U) {
        uint32_t cur = __atomic_load_n(&s->raw_latest_slot, __ATOMIC_ACQUIRE);
        while ((cur & QCOM_CAM_SLOT_FRESH_BIT) != 0U) {
            const uint32_t want = s->raw_cpu_slot & QCOM_CAM_SLOT_IDX_MASK;
            if (__atomic_compare_exchange_n(&s->raw_latest_slot, &cur, want, 0,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                s->raw_cpu_slot = cur & QCOM_CAM_SLOT_IDX_MASK;
                break;
            }
        }
        slot = s->raw_cpu_slot;
    } else {
        slot = s->ready_buf & 1U;
    }
    if (slot >= s->raw_ring_count || !s->dma_va[slot]) return -3;
    if (out_va)    *out_va    = s->dma_va[slot];
    if (out_bytes) *out_bytes = s->dma_bytes;
    return 0;
}

int qcom_cam_pipeline_acquire_pd_slot(QcomCamPipeline *p, uint32_t idx,
                                      const uint8_t **out_va, uint32_t *out_bytes)
{
    if (out_va) *out_va = NULL;
    if (out_bytes) *out_bytes = 0U;
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!s->pd_active || s->pd_frames == 0U || s->pd_ring_count < 2U) return -2;

    uint32_t slot;
    if (s->pd_ring_count >= 3U) {
        uint32_t cur = __atomic_load_n(&s->pd_latest_slot, __ATOMIC_ACQUIRE);
        while ((cur & QCOM_CAM_SLOT_FRESH_BIT) != 0U) {
            const uint32_t want = s->pd_cpu_slot & QCOM_CAM_SLOT_IDX_MASK;
            if (__atomic_compare_exchange_n(&s->pd_latest_slot, &cur, want, 0,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                s->pd_cpu_slot = cur & QCOM_CAM_SLOT_IDX_MASK;
                break;
            }
        }
        slot = s->pd_cpu_slot;
    } else {
        slot = __atomic_load_n(&s->pd_latest_slot, __ATOMIC_ACQUIRE) & 1U;
    }
    if (slot >= s->pd_ring_count || !s->pd_va[slot]) return -3;
    if (out_va)    *out_va    = s->pd_va[slot];
    if (out_bytes) *out_bytes = s->pd_mode.pd_bytes ? s->pd_mode.pd_bytes : s->pd_bytes;
    return 0;
}

/* ============================================================================
 * 3A, AF, OIS & ISP Config Controls
 * ============================================================================ */

int qcom_cam_pipeline_set_focus_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    /* Enabling continuous AF while it already runs keeps the current search or lock */
    const int starts = (auto_enable && (!s->af.auto_enabled || s->af.phase == QCOM_CAM_AF_MANUAL ||
                                        s->af.phase == QCOM_CAM_AF_IDLE)) ? 1 : 0;
    qcom_cam_af_set_auto(&s->af, auto_enable);
    if (starts && __atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
        if (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) {
            qcom_cam_af_trigger_hybrid(&s->af, 1);
        }
        s->af.settle_frames = 1U;
        if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac, s->af.vcm_data_bits) == 0U) {
            (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                              &p->eeprom[s->sensor_id], s->af.cur_dac);
        }
    }
    return 0;
}

int qcom_cam_pipeline_set_focus_dac(QcomCamPipeline *p, uint32_t idx, uint16_t dac)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const uint16_t prev = s->af.cur_dac;
    const uint16_t clamped = qcom_cam_af_set_manual(&s->af, dac);
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        if (s->af.settle_frames == 0U) s->af.settle_frames = 1U;
        const uint32_t err = qcom_cam_vcm_step_to_ex(&p->ops, s->sensor_id, prev, clamped, s->af.vcm_data_bits);
        if (err != 0U) return -3;
        (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                          &p->eeprom[s->sensor_id], clamped);
    }
    return 0;
}

/* The CDM list for the next frame already carries the previous CAF10 grid. Skip those frames when the region
 * jumps; a tracked region that drifts within the face deadband keeps the AF loop running. */
static void pipeline_af_region_changed(QcomCamAfState *af, const QcomCamAfRoi *prev)
{
    const uint32_t dx = (af->roi.x_q16 > prev->x_q16) ? (af->roi.x_q16 - prev->x_q16) : (prev->x_q16 - af->roi.x_q16);
    const uint32_t dy = (af->roi.y_q16 > prev->y_q16) ? (af->roi.y_q16 - prev->y_q16) : (prev->y_q16 - af->roi.y_q16);
    if (dx >= FUXI_AF_FACE_DEADBAND_POS_Q16 || dy >= FUXI_AF_FACE_DEADBAND_POS_Q16) {
        af->settle_frames = 2U;
    }
}

int qcom_cam_pipeline_set_af_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAfRoi *roi)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const QcomCamAfRoi prev = s->af.roi;
    const int rc = qcom_cam_af_set_roi(&s->af, roi);
    if (rc == 0 && s->af.has_vcm && s->af.auto_enabled &&
        (s->af.phase == QCOM_CAM_AF_PDAF_JUMP_1 || s->af.phase == QCOM_CAM_AF_PDAF_JUMP_2)) {
        const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
        const int use_pdaf = (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
        if (!use_pdaf) {
            qcom_cam_af_trigger(&s->af);
            if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
                (void)qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac, s->af.vcm_data_bits);
            }
        }
    }
    if (rc == 0) pipeline_af_region_changed(&s->af, &prev);
    return rc;
}

int qcom_cam_pipeline_update_face_roi(QcomCamPipeline *p, uint32_t idx,
                                      const QcomCamAfRoi *face_roi, int face_present)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const QcomCamAfRoi prev = s->af.roi;
    const int changed = qcom_cam_af_update_face_roi(&s->af, face_roi, face_present);
    if (changed > 0) {
        s->af.rebaseline = 1U;
        pipeline_af_region_changed(&s->af, &prev);
    }
    return changed;
}

int qcom_cam_pipeline_trigger_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
    const int use_pdaf = (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
    qcom_cam_af_start_now(&s->af, use_pdaf);
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        if (s->af.settle_frames == 0U) s->af.settle_frames = 1U;
        if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac, s->af.vcm_data_bits) == 0U) {
            (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                              &p->eeprom[s->sensor_id], s->af.cur_dac);
        }
    }
    return 0;
}

int qcom_cam_pipeline_hint_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
    qcom_cam_af_hint(&s->af, (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0);
    return 0;
}

int qcom_cam_pipeline_step_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return 0;

    if (s->hw.hw_active && s->hw.bufs.stats_va && s->hw.bufs.stats_bytes >= QCOM_CAM_STATS_SLAB_BYTES) {
        return pipeline_run_hw_af(p, idx);
    }
    if (!s->af.auto_enabled) return 0;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!d || !m || s->hw_frames == 0U) return 0;

    const uint8_t *raw = NULL;
    uint32_t raw_bytes = 0U;
    if (qcom_cam_pipeline_acquire_raw_slot(p, idx, &raw, &raw_bytes) != 0 ||
        !raw || raw_bytes < m->raw_bytes) {
        return 0;
    }

    const uint64_t score = qcom_cam_cdaf_score_raw10_roi(raw, m->raw_width, m->raw_height,
                                                         m->raw_stride, d->bayer_fmt, &s->af.roi);
    QcomCamPdafResult pd_res;
    const QcomCamPdafResult *pd_ptr = NULL;
    const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
    if (s->pd_active && s->pd_frames > 0U && pdaf_cal_usable(pcal, &s->pd_mode)) {
        const uint8_t *pd_va = NULL;
        uint32_t pd_bytes = 0U;
        if (qcom_cam_pipeline_acquire_pd_slot(p, idx, &pd_va, &pd_bytes) == 0 && pd_va) {
            if (qcom_cam_pdaf_compute_defocus(s->sensor_id, pd_va, pd_bytes, &s->pd_mode, pcal,
                                              &s->af.roi, pipeline_total_gain_q8(&s->ae), s->af.dcc_sign,
                                              &p->pdaf_scratch, &pd_res) == 0) {
                pd_ptr = &pd_res;
            }
        }
    }

    const uint16_t prev_dac = s->af.cur_dac;
    uint16_t next_dac = prev_dac;
    if (qcom_cam_af_step_hybrid(&s->af, pd_ptr, score, s->last_metrics.avg_luma10, &next_dac)) {
        if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
            if (qcom_cam_vcm_step_to_ex(&p->ops, s->sensor_id, prev_dac, next_dac,
                                        s->af.vcm_data_bits) == 0U) {
                (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                                  &p->eeprom[s->sensor_id], next_dac);
            }
        }
        return 1;
    }
    return 0;
}

int qcom_cam_pipeline_set_ae_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    qcom_cam_ae_set_auto(&s->ae, auto_enable);
    s->isp_cfg.ae_auto = 0U;
    return 0;
}

int qcom_cam_pipeline_set_ae_lock(QcomCamPipeline *p, uint32_t idx, int lock)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_ae_set_lock(&p->streams[idx].ae, lock);
    return 0;
}

int qcom_cam_pipeline_set_ae_bias(QcomCamPipeline *p, uint32_t idx, int32_t bias_ev_q8)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_ae_set_bias(&p->streams[idx].ae, bias_ev_q8);
    return 0;
}

int qcom_cam_pipeline_set_ae_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAeRoi *roi)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    return qcom_cam_ae_set_roi(&p->streams[idx].ae, roi);
}

int qcom_cam_pipeline_set_ae_metering(QcomCamPipeline *p, uint32_t idx, QcomCamAeMeterMode mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_ae_set_metering(&p->streams[idx].ae, mode);
    return 0;
}

int qcom_cam_pipeline_set_ae_max_gain(QcomCamPipeline *p, uint32_t idx, uint32_t max_gain_q8)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_ae_set_max_gain(&p->streams[idx].ae, max_gain_q8);
    return 0;
}

int qcom_cam_pipeline_set_manual_ae(QcomCamPipeline *p, uint32_t idx,
                                    uint64_t shutter_ns, uint32_t again_q8)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    qcom_cam_ae_set_manual(&s->ae, shutter_ns, again_q8);
    s->isp_cfg.ae_auto         = 0U;
    s->isp_cfg.digital_gain_q8 = s->ae.cur_isp_dgain_q8;
    s->isp_cfg.analog_gain_q8  = s->ae.cur_gain_q8;
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        (void)qcom_cam_sensor_set_exposure_gain(&p->ops, s->sensor_id,
                                                    qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id),
                                                    s->ae.cur_lines, s->ae.cur_gain_q8);
    }
    return 0;
}

int qcom_cam_pipeline_set_awb_lock(QcomCamPipeline *p, uint32_t idx, int lock)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_awb_set_lock(&p->streams[idx].awb, lock);
    return 0;
}

int qcom_cam_pipeline_set_manual_awb(QcomCamPipeline *p, uint32_t idx,
                                     uint32_t r_gain_q12, uint32_t g_gain_q12, uint32_t b_gain_q12)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    qcom_cam_awb_set_manual_gains(&s->awb, r_gain_q12, g_gain_q12, b_gain_q12);
    s->isp_cfg.wb_auto = 0U;
    return 0;
}

int qcom_cam_pipeline_set_frame_skip(QcomCamPipeline *p, uint32_t idx, uint32_t ratio)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    __atomic_store_n(&p->streams[idx].hw.frame_skip, ratio, __ATOMIC_RELEASE);
    return 0;
}

int qcom_cam_pipeline_set_fps_limit(QcomCamPipeline *p, uint32_t idx, uint32_t fps_q8)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    __atomic_store_n(&p->streams[idx].hw.fps_limit_q8, fps_q8, __ATOMIC_RELEASE); /* written after the next SOF */
    return 0;
}

int qcom_cam_pipeline_set_isp_quality(QcomCamPipeline *p, uint32_t idx, QcomCamIspQuality quality)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    p->streams[idx].isp_cfg.quality = quality;
    return 0;
}

int qcom_cam_pipeline_set_orientation_compensate(QcomCamPipeline *p, uint32_t idx,
                                                 int enable, int allow_front_mirror)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    s->isp_cfg.orientation_compensate = enable ? 1U : 0U;
    s->isp_cfg.front_mirror           = (allow_front_mirror && s->sensor_id == QCOM_CAM_FRONT) ? 1U : 0U;
    s->isp_cfg.transform              = enable ? qcom_cam_isp_mode_transform(m, allow_front_mirror)
                                               : QCOM_CAM_ISP_XFORM_NONE;
    return 0;
}

int qcom_cam_pipeline_set_antibanding(QcomCamPipeline *p, uint32_t idx, QcomCamAntibandingMode mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    qcom_cam_ae_set_antibanding(&p->streams[idx].ae, mode);
    return 0;
}

int qcom_cam_pipeline_step_ae(QcomCamPipeline *p, uint32_t idx, uint32_t avg_luma10)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!s->ae.auto_enabled || s->ae.locked || s->ae.manual_mode ||
        !__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        return 0;
    }

    uint32_t lines = s->ae.cur_lines;
    uint32_t gain_q8 = s->ae.cur_gain_q8;
    if (!qcom_cam_ae_step(&s->ae, avg_luma10, &lines, &gain_q8)) return 0;

    (void)qcom_cam_sensor_set_exposure_gain(&p->ops, s->sensor_id,
                                                    qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id),
                                                    lines, gain_q8);
    return 1;
}

int qcom_cam_pipeline_step_ae_unified(QcomCamPipeline *p, uint32_t idx,
                                      const QcomCamCompactStats *stats, uint32_t frame_seq)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !stats || !stats->valid) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return 0;

    QcomCamAeDecision dec;
    const int hw_changed = qcom_cam_ae_step_unified(&s->ae, stats->ae_luma8,
                                                    stats->p05_luma8, stats->p98_luma8,
                                                    stats->sat_ratio_q10, frame_seq, &dec);
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, frame_seq + 1U);
    if (hw_changed) {
        (void)qcom_cam_sensor_set_exposure_gain(&p->ops, s->sensor_id,
                                                    qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id),
                                                    dec.shutter_lines, dec.analog_gain_q8);
    }
    return hw_changed;
}

int qcom_cam_pipeline_get_3a_telemetry(const QcomCamPipeline *p, uint32_t idx,
                                       QcomCamera3ATelemetry *out)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out) return -1;
    pipe_zero(out, sizeof(*out));
    const QcomCamStreamState *s = &p->streams[idx];

    out->shutter_ns       = s->ae.applied_shutter_ns ? s->ae.applied_shutter_ns : s->ae.cur_shutter_ns;
    out->shutter_lines    = s->ae.applied_lines ? s->ae.applied_lines : s->ae.cur_lines;
    out->again_q8         = s->ae.applied_gain_q8 ? s->ae.applied_gain_q8 : s->ae.cur_gain_q8;
    out->sensor_dgain_q8  = s->ae.applied_sensor_dgain_q8 ? s->ae.applied_sensor_dgain_q8 : 256U;
    out->isp_dgain_q8     = s->ae.applied_isp_dgain_q8 ? s->ae.applied_isp_dgain_q8 : 256U;
    out->lux              = s->ae.est_lux;
    out->lux_idx          = s->ae.lux_idx;
    out->ae_bias_q8       = s->ae.ev_bias_q8;
    out->ae_locked        = s->ae.locked;
    out->ae_settled       = s->ae.settled;
    out->ae_manual        = s->ae.manual_mode;
    out->antibanding_mode = (uint8_t)s->ae.antiband;
    out->avg_luma10       = s->last_metrics.avg_luma10;
    if ((uint32_t)s->sensor_id < (uint32_t)QCOM_CAM_SENSOR_COUNT) {
        memcpy(out->noise_q16, p->noise_q16[s->sensor_id], sizeof(out->noise_q16));
    }
    out->target_luma8     = s->ae.target_luma8;

    out->cct_kelvin       = s->awb.cct_k ? s->awb.cct_k : s->last_metrics.est_cct_k;
    out->wb_gains_q12[0]  = s->awb.gain_r_q12 ? s->awb.gain_r_q12 : 4096U;
    out->wb_gains_q12[1]  = s->awb.gain_g_q12 ? s->awb.gain_g_q12 : 4096U;
    out->wb_gains_q12[2]  = s->awb.gain_b_q12 ? s->awb.gain_b_q12 : 4096U;
    const uint32_t gg     = out->wb_gains_q12[1] ? out->wb_gains_q12[1] : 4096U;
    out->rg_gain_q14      = (uint32_t)(((uint64_t)out->wb_gains_q12[0] << 14) / gg);
    out->bg_gain_q14      = (uint32_t)(((uint64_t)out->wb_gains_q12[2] << 14) / gg);
    for (uint32_t k = 0U; k < 9U; k++) {
        out->ccm_q12[k] = s->awb.ccm_q12[k];
    }
    out->awb_locked       = s->awb.locked;
    out->awb_manual       = (s->awb.manual_gains || !s->isp_cfg.wb_auto) ? 1U : 0U;
    out->isp_quality      = (uint8_t)s->isp_cfg.quality;
    out->orientation_comp = s->isp_cfg.orientation_compensate;
    out->sensor_temp_valid = s->sensor_temp_valid;
    out->sensor_temp_c     = s->sensor_temp_c;
    return 0;
}

int qcom_cam_pipeline_set_ois_mode(QcomCamPipeline *p, uint32_t idx, QcomCamOisMode mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_ois(s->sensor_id)) return -2;
    QcomCamOisInfo *oi = &p->ois[s->sensor_id];
    if (oi->chip == QCOM_CAM_OIS_NONE) return -3;
    const uint32_t err = qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id, oi, mode);
    if (err != 0U) return -4;
    return 0;
}

int qcom_cam_pipeline_set_ois_gyro_role(QcomCamPipeline *p, uint32_t idx, int is_master)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_ois(s->sensor_id)) return -2;
    QcomCamOisInfo *oi = &p->ois[s->sensor_id];
    if (oi->chip == QCOM_CAM_OIS_NONE) return -3;
    return (qcom_cam_ois_set_gyro_role(&p->ops, s->sensor_id, oi, is_master) == 0U) ? 0 : -4;
}

int qcom_cam_pipeline_read_motion(QcomCamPipeline *p, uint32_t idx, QcomCamMotionBatch *out)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    QcomCamStreamHwState *hw = &s->hw;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    pipe_zero(out, sizeof(*out));
    if (!m || (__atomic_load_n(&p->dbg_flags2, __ATOMIC_ACQUIRE) & QCOM_CAM_DBG2_NO_MOTION_META) != 0U) return -2;
    const QcomCamEisState *eis = &hw->eis;
    uint32_t first = 0U;
    while (first < eis->hist_cnt && eis->hist_ts[first] <= hw->motion_meta_ts_ns) first++;
    if (eis->hist_cnt - first > QCOM_CAM_MOTION_BATCH) first = eis->hist_cnt - QCOM_CAM_MOTION_BATCH;
    for (uint32_t i = first; i < eis->hist_cnt; i++) {
        QcomCamMotionSample *o = &out->samples[out->count++];
        o->timestamp_ns = eis->hist_ts[i];
        o->q = qcom_cam_eis_quat_to_device(m->mount_roll_deg, eis->hist_q[i]);
        for (uint32_t a = 0U; a < 3U; a++) o->w_q16[a] = eis->hist_w_q16[i][a];
    }
    if (out->count != 0U) hw->motion_meta_ts_ns = eis->hist_ts[eis->hist_cnt - 1U];
    return 0;
}

int qcom_cam_pipeline_read_ois_hall(QcomCamPipeline *p, uint32_t idx, QcomCamOisHallBatch *out_samples)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_samples) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_ois(s->sensor_id)) return -2;
    if (p->ois[s->sensor_id].chip == QCOM_CAM_OIS_NONE) return -3;
    pipeline_poll_hall(p, s);
    QcomCamStreamHwState *hw = &s->hw;
    pipe_zero(out_samples, sizeof(*out_samples));
    uint32_t first = 0U;
    while (first < hw->hall_cnt && hw->hall_hist[first].timestamp_ns <= hw->hall_meta_ts_ns) first++;
    if (hw->hall_cnt - first > FUXI_OIS_HALL_BATCH_CAP) first = hw->hall_cnt - FUXI_OIS_HALL_BATCH_CAP;
    for (uint32_t i = first; i < hw->hall_cnt; i++) out_samples->samples[out_samples->count++] = hw->hall_hist[i];
    if (out_samples->count != 0U) {
        hw->hall_meta_ts_ns       = hw->hall_hist[hw->hall_cnt - 1U].timestamp_ns;
        out_samples->latest_ts_ns = hw->hall_meta_ts_ns;
    }
    return 0;
}

QcomCamIspConfig *qcom_cam_pipeline_isp_config(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return NULL;
    return &p->streams[idx].isp_cfg;
}

int qcom_cam_pipeline_copy_pd(QcomCamPipeline *p, uint32_t idx,
                              uint8_t *dst, size_t dst_bytes, uint32_t *out_bytes)
{
    if (out_bytes) *out_bytes = 0U;
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    const uint8_t *pd_va = NULL;
    uint32_t pd_len = 0U;
    const int rc = qcom_cam_pipeline_acquire_pd_slot(p, idx, &pd_va, &pd_len);
    if (rc != 0) return rc;
    if (dst_bytes < (size_t)pd_len) return -4;
    memcpy(dst, pd_va, (size_t)pd_len);
    if (out_bytes) *out_bytes = pd_len;
    return 0;
}

int qcom_cam_pipeline_copy_raw10(const QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *dst, uint32_t dst_stride,
                                 uint32_t dst_h, size_t dst_bytes)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst || dst_stride == 0U || dst_h == 0U) return -1;
    const QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = stream_peek_raw_va(s);
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    const uint32_t rows = (dst_h < m->raw_height) ? dst_h : m->raw_height;
    const uint32_t copy_bytes = (dst_stride < m->raw_stride) ? dst_stride : m->raw_stride;
    if (rows == 0U || copy_bytes == 0U) return -1;
    const size_t need = (size_t)rows * (size_t)dst_stride;
    if (dst_bytes < need) return -4;
    for (uint32_t r = 0U; r < rows; ++r) {
        uint8_t *drow = dst + (size_t)r * (size_t)dst_stride;
        memcpy(drow, raw + (size_t)r * (size_t)m->raw_stride, copy_bytes);
        if (dst_stride > copy_bytes) {
            memset(drow + copy_bytes, 0, (size_t)(dst_stride - copy_bytes));
        }
    }
    return 0;
}
