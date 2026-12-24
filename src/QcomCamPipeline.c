/*
 * QcomCamPipeline.c - Pure-kernel SM8550 Titan 780 4-camera concurrent pipeline
 * with lock-free 3-slot RAW10 + PDAF DMA rings for Xiaomi 13 (fuxi).
 */
#include "QcomCamPipeline.h"
#include <string.h>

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

const QcomCamPdafCal *qcom_cam_pipeline_pdaf_cal(const QcomCamPipeline *p, QcomCamSensorId id)
{
    if (!p) return NULL;
    if (id == QCOM_CAM_REAR_MAIN) return &p->pdaf_cal[0];
    if (id == QCOM_CAM_REAR_TELE) return &p->pdaf_cal[1];
    return NULL;
}

static int pdaf_cal_usable(const QcomCamPdafCal *cal, const QcomCamPdModeInfo *pm)
{
    if (!cal || !pm || !pm->pd_enabled) return 0;
    if (pm->pd_use_otp_ext && cal->ext.valid) return 1;
    return cal->primary.valid ? 1 : 0;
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

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops)
{
    if (!p || !ops) return;
    for (size_t i = 0U; i < sizeof(*p); i++) ((uint8_t *)p)[i] = 0U;
    p->ops     = *ops;
    p->smmu_cb = 0xFFFFFFFFU;
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        qcom_cam_eeprom_defaults(&p->eeprom[s]);
    }
    /* Static 1:1 sensor assignment matching QcomCamSensorId (0=Wide, 1=Front, 2=Ultra, 3=Tele) */
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        const QcomCamSensorId sid = (QcomCamSensorId)i;
        p->streams[i].sensor_id = sid;
        p->streams[i].mode_id   = QCOM_CAM_MODE_VIDEO_16_9_30;
        qcom_cam_isp_default_config(&p->streams[i].isp_cfg, sid);
        qcom_cam_awb_init(&p->streams[i].awb, sid);
        p->streams[i].isp_cfg.awb_state = &p->streams[i].awb;
        qcom_cam_af_init(&p->streams[i].af, sid, &p->eeprom[sid]);
        qcom_cam_ae_init(&p->streams[i].ae, sid, p->streams[i].mode_id, QCOM_CAM_ANTIBAND_50HZ);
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
        /* Global CCI0 reset issued ONCE on cold bringup (never during concurrent streaming) */
        p->cci0_rst_ok = (uint32_t)qcom_cam_cci_reset_init(&p->ops, QCOM_CAM_REG_CCI0, is_37m5, QCOM_CAM_CCI_FAST);

        p->streams[0].probe_err = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_MAIN, &p->streams[0].chip_id);
        p->streams[0].probed    = (p->streams[0].probe_err == 0U) ? 1U : 0U;
        if (p->streams[0].probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_MAIN, &p->eeprom[QCOM_CAM_REAR_MAIN]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_MAIN].module_valid || p->eeprom[QCOM_CAM_REAR_MAIN].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_MAIN, &p->lsc[QCOM_CAM_REAR_MAIN]);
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
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_ULTRA, &p->lsc[QCOM_CAM_REAR_ULTRA]);
            }
        }
    }

    if (cci_bus_on && (p->bringup.cci1_cbcr & 0x80000001U) == 1U) {
        p->cci1_ver    = p->ops.rd32(p->ops.ctx, QCOM_CAM_REG_CCI1, CCI2_HW_VERSION);
        /* Global CCI1 reset issued ONCE on cold bringup */
        p->cci1_rst_ok = (uint32_t)qcom_cam_cci_reset_init(&p->ops, QCOM_CAM_REG_CCI1, is_37m5, QCOM_CAM_CCI_FAST);

        p->streams[1].probe_err = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_FRONT, &p->streams[1].chip_id);
        p->streams[1].probed    = (p->streams[1].probe_err == 0U) ? 1U : 0U;
        if (p->streams[1].probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_FRONT, &p->eeprom[QCOM_CAM_FRONT]) == 0U &&
                (p->eeprom[QCOM_CAM_FRONT].module_valid || p->eeprom[QCOM_CAM_FRONT].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_FRONT, &p->lsc[QCOM_CAM_FRONT]);
            }
        }

        p->tele_err             = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_TELE, &p->tele_chip_id);
        p->tele_probed          = (p->tele_err == 0U) ? 1U : 0U;
        p->streams[3].probe_err = p->tele_err;
        p->streams[3].chip_id   = p->tele_chip_id;
        p->streams[3].probed    = p->tele_probed;
        if (p->tele_probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_TELE, &p->eeprom[QCOM_CAM_REAR_TELE]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_TELE].module_valid || p->eeprom[QCOM_CAM_REAR_TELE].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_TELE, &p->lsc[QCOM_CAM_REAR_TELE]);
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
    (void)shared; /* Per-stream independent rings eliminate global shared_dma_owner completely */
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

    /* Refcounted per-sensor & shared-domain power/clock/GDSC enable (IFE0/1, CSID, IFE_LITE, MCLK) */
    if (qcom_cam_hw_sensor_power_get(&p->ops, &p->power, (uint32_t)s->sensor_id) != 0) {
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -7;
    }
    p->sensors_awake = 1U;

    /* Determine whether dual-RDI PDAF capture is active on this stream */
    const int has_pd = qcom_cam_sensor_mode_pd_info(s->sensor_id, m, &s->pd_mode);
    const int pd_active = (has_pd && s->pd_ring_count >= 2U &&
                           s->pd_pa[0] && s->pd_pa[1] && s->pd_bytes >= s->pd_mode.pd_bytes) ? 1 : 0;
    s->pd_active = (uint8_t)pd_active;

    /* Verify SMMU identity bypass range for ALL attached RAW and PD DMA ring slots */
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

    /* Initialize lock-free 3-slot (or 2-slot) RAW & PD mailboxes */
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

    /* Issue ONE combined atomic RUP_AUP across active RDI0 (| RDI1) */
    qcom_cam_csid_rup_aup_mask(&p->ops, d->csid_region, rdi_mask);

    /* Per-master CCI reset ONLY (M0=0x3F1 / M1=0x3F001): NEVER disrupts sibling master! */
    (void)qcom_cam_cci_reset_master(&p->ops, d->cci_region, d->cci_master,
                                    (int)p->bringup.cci_clk_37m5, QCOM_CAM_CCI_FAST);

    /* Upload IMX800 LRC/SPC (432B -> 0x7E00) & QSC (3456B -> 0x1000) once per power-up;
     * S5K3K1 strictly passes NULL/0 honoring SPCSettings.isAvailable = 0! */
    const uint8_t *lrc_ptr = NULL;
    const uint8_t *qsc_ptr = NULL;
    int lrc_ok = 0, qsc_ok = 0;
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && !p->power.imx800_sram_valid && p->pdaf_cal[0].spc_available) {
        if (p->pdaf_cal[0].lrc_valid) { lrc_ptr = p->pdaf_cal[0].lrc; lrc_ok = 1; }
        if (p->pdaf_cal[0].qsc_valid) { qsc_ptr = p->pdaf_cal[0].qsc; qsc_ok = 1; }
    }
    (void)qcom_cam_sensor_start_stream_mode_cal(&p->ops, s->sensor_id, s->mode_id,
                                                lrc_ptr, lrc_ok, qsc_ptr, qsc_ok,
                                                &s->sensor_wr_ok, &s->sensor_wr_err);
    if (s->sensor_id == QCOM_CAM_REAR_MAIN && s->sensor_wr_err == 0U && (lrc_ok || qsc_ok)) {
        p->power.imx800_sram_valid = 1U;
        if (lrc_ok) p->lrc_uploaded = 1U;
        if (qsc_ok) p->qsc_uploaded = 1U;
    }

    /* Full official OIS init + active stabilization + Wide/Tele shared-gyro role coordination */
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

    /* AK7314 VCM init (10b << 6 or Sunny II 12b << 4) + Hybrid PDAF trigger + AF-DAC OIS drift */
    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        if (qcom_cam_vcm_init(&p->ops, s->sensor_id) == 0U) {
            const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
            const int use_pdaf = (pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
            if (s->af.auto_enabled) {
                qcom_cam_af_trigger_hybrid(&s->af, use_pdaf);
            }
            if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac,
                                        s->af.vcm_data_bits) == 0U) {
                (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                                  &p->eeprom[s->sensor_id], s->af.cur_dac);
            }
        }
    }

    /* Reset unified AE & AWB state while preserving user antibanding/auto/lock/bias settings */
    const uint8_t  ae_auto   = s->ae.auto_enabled;
    const uint8_t  ae_locked = s->ae.locked;
    const int32_t  ae_bias   = s->ae.ev_bias_q8;
    const uint8_t  awb_lock  = s->awb.locked;
    const uint8_t  awb_man   = s->awb.manual_gains;
    const uint32_t awb_mr    = s->awb.manual_r_q12;
    const uint32_t awb_mg    = s->awb.manual_g_q12;
    const uint32_t awb_mb    = s->awb.manual_b_q12;
    qcom_cam_ae_init(&s->ae, s->sensor_id, s->mode_id, s->ae.antiband);
    s->ae.auto_enabled = ae_auto;
    s->ae.locked       = ae_locked;
    s->ae.ev_bias_q8   = ae_bias;
    qcom_cam_awb_init(&s->awb, s->sensor_id);
    s->awb.locked       = awb_lock;
    s->awb.manual_gains = awb_man;
    if (awb_man) {
        qcom_cam_awb_set_manual_gains(&s->awb, awb_mr, awb_mg, awb_mb);
    }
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
    if (__atomic_exchange_n(&s->streaming, 0, __ATOMIC_ACQ_REL) == 0) return;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    if (!d) return;

    /* Run official Xiaomi park-lens soft-landing curve BEFORE AK7314 standby */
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
        /* If Wide stopped while Tele is still streaming, auto-promote Tele to gyro Master */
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

    /* Refcounted teardown: ONLY gates this sensor's dedicated clocks/reset & 0-ref shared domains.
     * NEVER disables L14B (touch) or BOB1 (audio) or any active sibling camera's clocks/GDSCs! */
    qcom_cam_hw_sensor_power_put(&p->ops, &p->power, (uint32_t)s->sensor_id);
}

void qcom_cam_pipeline_idle(QcomCamPipeline *p)
{
    if (!p || !p->powered_up) return;
    for (uint32_t i = 0U; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        qcom_cam_pipeline_stop(p, i);
    }
    qcom_cam_hw_idle_collapse(&p->ops, &p->power);
    p->power.imx800_sram_valid = 0U;
    p->sensors_awake           = 0U;
}

void qcom_cam_pipeline_wake(QcomCamPipeline *p)
{
    if (!p || !p->powered_up || p->sensors_awake) return;
    (void)qcom_cam_hw_idle_resume(&p->ops, &p->power);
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

    /* RDI0 (Main RAW10) BUF_DONE: lock-free 3-slot (or 2-slot) atomic swap */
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

    /* RDI1 (PDAF) BUF_DONE: independent lock-free 3-slot (or 2-slot) atomic swap */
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

    /* Single combined RUP_AUP write across both RDIs prevents clobbering an in-flight update */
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

int qcom_cam_pipeline_set_focus_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    qcom_cam_af_set_auto(&s->af, auto_enable);
    if (auto_enable && __atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
        if (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) {
            qcom_cam_af_trigger_hybrid(&s->af, 1);
        }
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
        const uint32_t err = qcom_cam_vcm_step_to_ex(&p->ops, s->sensor_id, prev, clamped, s->af.vcm_data_bits);
        if (err != 0U) return -3;
        (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                          &p->eeprom[s->sensor_id], clamped);
    }
    return 0;
}

int qcom_cam_pipeline_set_af_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAfRoi *roi)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    return qcom_cam_af_set_roi(&s->af, roi);
}

int qcom_cam_pipeline_update_face_roi(QcomCamPipeline *p, uint32_t idx,
                                      const QcomCamAfRoi *face_roi, int face_present)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    return qcom_cam_af_update_face_roi(&s->af, face_roi, face_present);
}

int qcom_cam_pipeline_trigger_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    const QcomCamPdafCal *pcal = qcom_cam_pipeline_pdaf_cal(p, s->sensor_id);
    const int use_pdaf = (s->pd_active && pdaf_cal_usable(pcal, &s->pd_mode)) ? 1 : 0;
    qcom_cam_af_trigger_hybrid(&s->af, use_pdaf);
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        if (qcom_cam_vcm_set_dac_ex(&p->ops, s->sensor_id, s->af.cur_dac, s->af.vcm_data_bits) == 0U) {
            (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                              &p->eeprom[s->sensor_id], s->af.cur_dac);
        }
    }
    return 0;
}

int qcom_cam_pipeline_step_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id) || !s->af.auto_enabled) return 0;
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
                                              &s->af.roi, s->af.dcc_sign, &pd_res) == 0) {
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
    /* Single-master AE: NEVER enable competing software isp_cfg.ae_auto loop! */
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
        (void)qcom_cam_sensor_set_exposure(&p->ops, s->sensor_id, s->ae.cur_lines);
        (void)qcom_cam_sensor_set_gain(&p->ops, s->sensor_id,
                                       qcom_cam_sensor_gain_q8_to_reg(s->sensor_id, s->ae.cur_gain_q8));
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

    (void)qcom_cam_sensor_set_exposure(&p->ops, s->sensor_id, lines);
    (void)qcom_cam_sensor_set_gain(&p->ops, s->sensor_id,
                                   qcom_cam_sensor_gain_q8_to_reg(s->sensor_id, gain_q8));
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
    /* Synchronize next frame's ISP config with realized gain & lux_idx */
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, frame_seq + 1U);
    if (hw_changed) {
        (void)qcom_cam_sensor_set_exposure(&p->ops, s->sensor_id, dec.shutter_lines);
        (void)qcom_cam_sensor_set_gain(&p->ops, s->sensor_id,
                                       qcom_cam_sensor_gain_q8_to_reg(s->sensor_id, dec.analog_gain_q8));
    }
    return hw_changed;
}

int qcom_cam_pipeline_get_3a_telemetry(const QcomCamPipeline *p, uint32_t idx,
                                       QcomCamera3ATelemetry *out)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out) return -1;
    for (size_t i = 0U; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0U;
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

int qcom_cam_pipeline_read_ois_hall(QcomCamPipeline *p, uint32_t idx, uint64_t qtime_ns,
                                    QcomCamOisHallBatch *out_samples)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_samples) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_ois(s->sensor_id)) return -2;
    const QcomCamOisInfo *oi = &p->ois[s->sensor_id];
    if (oi->chip == QCOM_CAM_OIS_NONE) return -3;
    return (qcom_cam_ois_read_hall_samples(&p->ops, s->sensor_id, oi->chip,
                                           qtime_ns, out_samples) == 0U) ? 0 : -4;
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

int qcom_cam_pipeline_copy_nv12_strided_metrics(QcomCamPipeline *p, uint32_t idx,
                                                uint8_t *y_dst, uint32_t y_stride,
                                                uint8_t *uv_dst, uint32_t uv_stride,
                                                uint32_t dst_w, uint32_t dst_h,
                                                QcomCamIspMetrics *out_metrics)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !y_dst || !uv_dst) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = NULL;
    uint32_t raw_bytes = 0U;
    if (qcom_cam_pipeline_acquire_raw_slot(p, idx, &raw, &raw_bytes) != 0 ||
        !raw || raw_bytes < m->raw_bytes) {
        return -3;
    }
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, s->hw_frames);
    QcomCamIspJob job;
    const int rc = qcom_cam_isp_job_prepare(&job, raw, m->raw_width, m->raw_height, m->raw_stride,
                                            &s->isp_cfg, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                            y_dst, y_stride, uv_dst, uv_stride, dst_w, dst_h,
                                            1U, NULL, NULL, &s->last_stats);
    if (rc == 0) {
        QcomCamIspMetrics met;
        qcom_cam_isp_job_execute(&job, NULL, NULL, &met);
        s->last_metrics = met;
        if (out_metrics) *out_metrics = met;
    }
    return rc;
}

int qcom_cam_pipeline_copy_bgra_strided_metrics(QcomCamPipeline *p, uint32_t idx,
                                                uint8_t *bgra_dst, uint32_t bgra_stride,
                                                uint32_t dst_w, uint32_t dst_h,
                                                QcomCamIspMetrics *out_metrics)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !bgra_dst) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = NULL;
    uint32_t raw_bytes = 0U;
    if (qcom_cam_pipeline_acquire_raw_slot(p, idx, &raw, &raw_bytes) != 0 ||
        !raw || raw_bytes < m->raw_bytes) {
        return -3;
    }
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, s->hw_frames);
    QcomCamIspJob job;
    const int rc = qcom_cam_isp_job_prepare(&job, raw, m->raw_width, m->raw_height, m->raw_stride,
                                            &s->isp_cfg, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                                            bgra_dst, bgra_stride, NULL, 0U, dst_w, dst_h,
                                            1U, NULL, NULL, &s->last_stats);
    if (rc == 0) {
        QcomCamIspMetrics met;
        qcom_cam_isp_job_execute(&job, NULL, NULL, &met);
        s->last_metrics = met;
        if (out_metrics) *out_metrics = met;
    }
    return rc;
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

int qcom_cam_pipeline_copy_nv12_metrics(QcomCamPipeline *p, uint32_t idx,
                                        uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                        QcomCamIspMetrics *out_metrics)
{
    if (!nv12_dst || dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) return -1;
    return qcom_cam_pipeline_copy_nv12_strided_metrics(
        p, idx, nv12_dst, dst_w, nv12_dst + (size_t)dst_w * (size_t)dst_h, dst_w,
        dst_w, dst_h, out_metrics);
}

int qcom_cam_pipeline_copy_yuy2_metrics(QcomCamPipeline *p, uint32_t idx,
                                        uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                        QcomCamIspMetrics *out_metrics)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = NULL;
    uint32_t raw_bytes = 0U;
    if (qcom_cam_pipeline_acquire_raw_slot(p, idx, &raw, &raw_bytes) != 0 ||
        !raw || raw_bytes < m->raw_bytes) {
        return -3;
    }
    qcom_cam_pipeline_sync_frame_isp_cfg(p, idx, s->hw_frames);
    QcomCamIspJob job;
    const int rc = qcom_cam_isp_job_prepare(&job, raw, m->raw_width, m->raw_height, m->raw_stride,
                                            &s->isp_cfg, QCOM_CAM_ISP_FMT_YUY2,
                                            yuy2_dst, dst_w * 2U, NULL, 0U, dst_w, dst_h,
                                            1U, NULL, NULL, &s->last_stats);
    if (rc == 0) {
        QcomCamIspMetrics met;
        qcom_cam_isp_job_execute(&job, NULL, NULL, &met);
        s->last_metrics = met;
        if (out_metrics) *out_metrics = met;
    }
    return rc;
}

int qcom_cam_pipeline_copy_bgra_metrics(QcomCamPipeline *p, uint32_t idx,
                                        uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h,
                                        QcomCamIspMetrics *out_metrics)
{
    if (!bgra_dst || dst_w < 1U || dst_h < 1U || dst_w > (0xFFFFFFFFU / 4U)) return -1;
    return qcom_cam_pipeline_copy_bgra_strided_metrics(
        p, idx, bgra_dst, dst_w * 4U, dst_w, dst_h, out_metrics);
}

int qcom_cam_pipeline_copy_nv12(const QcomCamPipeline *p, uint32_t idx,
                                uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !nv12_dst) return -1;
    const QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = stream_peek_raw_va(s);
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    return qcom_cam_isp_process_raw10_to_nv12(raw, m->raw_width, m->raw_height, m->raw_stride,
                                              &s->isp_cfg, nv12_dst, dst_w, dst_h, NULL);
}

int qcom_cam_pipeline_copy_yuy2(const QcomCamPipeline *p, uint32_t idx,
                                uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst) return -1;
    const QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = stream_peek_raw_va(s);
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    return qcom_cam_isp_process_raw10_to_yuy2(raw, m->raw_width, m->raw_height, m->raw_stride,
                                              &s->isp_cfg, yuy2_dst, dst_w, dst_h, NULL);
}

int qcom_cam_pipeline_copy_bgra(const QcomCamPipeline *p, uint32_t idx,
                                uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !bgra_dst) return -1;
    const QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, s->mode_id);
    if (!m || s->hw_frames == 0U) return -2;
    const uint8_t *raw = stream_peek_raw_va(s);
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    return qcom_cam_isp_process_raw10_to_bgra(raw, m->raw_width, m->raw_height, m->raw_stride,
                                              &s->isp_cfg, bgra_dst, dst_w, dst_h, NULL);
}
