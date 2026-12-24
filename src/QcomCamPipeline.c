/*
 * QcomCamPipeline.c - Pure-kernel SM8550 Titan 780 camera pipeline for Xiaomi 13 (fuxi).
 */
#include "QcomCamPipeline.h"
#include <string.h>

static void sync_stream_isp_calibration(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorId sid = s->sensor_id;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(sid);
    if (!d) return;

    s->isp_cfg.sensor_id = sid;
    s->isp_cfg.bayer_fmt = d->bayer_fmt;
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

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops)
{
    if (!p || !ops) return;
    for (size_t i = 0U; i < sizeof(*p); i++) ((uint8_t *)p)[i] = 0U;
    p->ops = *ops;
    p->smmu_cb = 0xFFFFFFFFU;
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        qcom_cam_eeprom_defaults(&p->eeprom[s]);
    }
    p->streams[0].sensor_id = QCOM_CAM_REAR_MAIN;
    p->streams[0].mode_id   = QCOM_CAM_MODE_VIDEO_16_9_30;
    p->streams[1].sensor_id = QCOM_CAM_FRONT;
    p->streams[1].mode_id   = QCOM_CAM_MODE_VIDEO_16_9_30;
    qcom_cam_isp_default_config(&p->streams[0].isp_cfg, QCOM_CAM_REAR_MAIN);
    qcom_cam_isp_default_config(&p->streams[1].isp_cfg, QCOM_CAM_FRONT);
    qcom_cam_af_init(&p->streams[0].af, QCOM_CAM_REAR_MAIN, &p->eeprom[QCOM_CAM_REAR_MAIN]);
    qcom_cam_af_init(&p->streams[1].af, QCOM_CAM_FRONT, &p->eeprom[QCOM_CAM_FRONT]);
    qcom_cam_ae_init(&p->streams[0].ae, QCOM_CAM_REAR_MAIN, p->streams[0].mode_id, QCOM_CAM_ANTIBAND_50HZ);
    qcom_cam_ae_init(&p->streams[1].ae, QCOM_CAM_FRONT, p->streams[1].mode_id, QCOM_CAM_ANTIBAND_50HZ);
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
    p->streams[0].sensor_id = sensor_id;
    if (!qcom_cam_sensor_mode_desc(sensor_id, p->streams[0].mode_id)) {
        p->streams[0].mode_id = QCOM_CAM_MODE_VIDEO_16_9_30;
    }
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
    return 0;
}

int qcom_cam_pipeline_bringup(QcomCamPipeline *p, const uint8_t *cmd_db, uint32_t db_sz, uint32_t tcs_idx)
{
    if (!p || !cmd_db) return -1;
    if (qcom_cam_hw_power_up(&p->ops, cmd_db, db_sz, tcs_idx, &p->bringup) != 0) {
        return p->bringup.error ? p->bringup.error : -1;
    }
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
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_MAIN, &p->lsc[QCOM_CAM_REAR_MAIN]);
                (void)qcom_cam_eeprom_read_ois_cal(&p->ops, QCOM_CAM_REAR_MAIN,
                                                   p->eeprom[QCOM_CAM_REAR_MAIN].module_id,
                                                   &p->eeprom[QCOM_CAM_REAR_MAIN].ois_cal);
            }
        }

        p->ultra_err    = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_ULTRA, &p->ultra_chip_id);
        p->ultra_probed = (p->ultra_err == 0U) ? 1U : 0U;
        if (p->ultra_probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_ULTRA, &p->eeprom[QCOM_CAM_REAR_ULTRA]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_ULTRA].module_valid || p->eeprom[QCOM_CAM_REAR_ULTRA].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_ULTRA, &p->lsc[QCOM_CAM_REAR_ULTRA]);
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
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_FRONT, &p->lsc[QCOM_CAM_FRONT]);
            }
        }

        p->tele_err    = qcom_cam_sensor_probe(&p->ops, QCOM_CAM_REAR_TELE, &p->tele_chip_id);
        p->tele_probed = (p->tele_err == 0U) ? 1U : 0U;
        if (p->tele_probed) {
            if (qcom_cam_eeprom_read(&p->ops, QCOM_CAM_REAR_TELE, &p->eeprom[QCOM_CAM_REAR_TELE]) == 0U &&
                (p->eeprom[QCOM_CAM_REAR_TELE].module_valid || p->eeprom[QCOM_CAM_REAR_TELE].awb_valid)) {
                (void)qcom_cam_eeprom_read_lsc(&p->ops, QCOM_CAM_REAR_TELE, &p->lsc[QCOM_CAM_REAR_TELE]);
                (void)qcom_cam_eeprom_read_ois_cal(&p->ops, QCOM_CAM_REAR_TELE,
                                                   p->eeprom[QCOM_CAM_REAR_TELE].module_id,
                                                   &p->eeprom[QCOM_CAM_REAR_TELE].ois_cal);
            }
        }
    }

    sync_stream_isp_calibration(p, 0U);
    sync_stream_isp_calibration(p, 1U);
    qcom_cam_af_init(&p->streams[0].af, p->streams[0].sensor_id, &p->eeprom[p->streams[0].sensor_id]);
    qcom_cam_af_init(&p->streams[1].af, p->streams[1].sensor_id, &p->eeprom[p->streams[1].sensor_id]);
    return 0;
}

int qcom_cam_pipeline_attach_dma(QcomCamPipeline *p, uint32_t idx,
                                 uint8_t *va0, uint64_t pa0,
                                 uint8_t *va1, uint64_t pa1,
                                 uint32_t bytes, int shared)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !va0 || !va1) return -1;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(p->streams[idx].sensor_id,
                                                               p->streams[idx].mode_id);
    if (!m || bytes < m->raw_bytes) return -2;
    if (!pa0 || !pa1 || (pa0 & 0xFFULL) || (pa1 & 0xFFULL) ||
        pa0 + m->raw_bytes > VFE780_MAX_PA || pa1 + m->raw_bytes > VFE780_MAX_PA) {
        return -3;
    }
    if (shared && p->shared_dma_owner != 0U && p->shared_dma_owner != (idx + 1U)) {
        return -4;
    }
    p->streams[idx].dma_va[0]  = va0;
    p->streams[idx].dma_pa[0]  = pa0;
    p->streams[idx].dma_va[1]  = va1;
    p->streams[idx].dma_pa[1]  = pa1;
    p->streams[idx].dma_bytes  = bytes;
    p->streams[idx].dma_shared = shared ? 1U : 0U;
    if (shared) p->shared_dma_owner = idx + 1U;
    return 0;
}

int qcom_cam_pipeline_start_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS || !p->powered_up) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s->sensor_id, mode);
    if (!d || !m) return -2;
    if (!s->dma_pa[0] || !s->dma_pa[1] || s->dma_bytes < m->raw_bytes) return -3;
    if (__atomic_exchange_n(&s->streaming, 1, __ATOMIC_ACQ_REL) != 0) return 0;

    s->mode_id = mode;
    if (!p->sensors_awake) qcom_cam_pipeline_wake(p);

    if (p->smmu_cb == 0xFFFFFFFFU) {
        uint32_t cb = 0xFFFFFFFFU;
        if (qcom_cam_smmu_ensure_bypass_range(&p->ops, s->dma_pa[0], s->dma_bytes, &cb) != 0 ||
            qcom_cam_smmu_ensure_bypass_range(&p->ops, s->dma_pa[1], s->dma_bytes, NULL) != 0) {
            __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
            return -4;
        }
        p->smmu_cb = cb;
        p->bringup.smmu_cb = cb;
    }

    s->active_buf    = 0U;
    s->ready_buf     = 0U;
    s->hw_frames     = 0U;
    s->sensor_wr_ok  = 0U;
    s->sensor_wr_err = 0U;
    __atomic_store_n(&s->rst_done, 0, __ATOMIC_RELEASE);

    const uint8_t active_lanes = (m->csi_lanes != 0U) ? m->csi_lanes : d->csi_lanes;
    const uint8_t active_dt    = (m->raw_dt != 0U) ? m->raw_dt : CSID780_DT_RAW10;

    if (d->is_cphy) {
        qcom_cam_csiphy_enable_cphy(&p->ops, d->csiphy_region);
    } else if (m->settle_cnt != 0U) {
        qcom_cam_csiphy_enable_with_settle(&p->ops, d->csiphy_region, active_lanes,
                                           d->lane_pos, m->settle_cnt);
    } else {
        qcom_cam_csiphy_enable(&p->ops, d->csiphy_region, active_lanes, d->lane_pos,
                               m->link_freq_hz, CSIPHY_SM8550_DEFAULT_TIMER);
    }

    (void)qcom_cam_csid_reset(&p->ops, d->csid_region, 0U, &s->rst_done, &s->csid_ver);
    const QcomCamCsidConfig ccfg = {
        .csiphy_id   = d->csiphy_id,
        .lane_cnt    = active_lanes,
        .lane_assign = d->lane_assign,
        .rdi         = 0U,
        .vc          = 0U,
        .data_type   = active_dt,
        .is_cphy     = d->is_cphy,
    };
    qcom_cam_csid_configure_stream(&p->ops, d->csid_region, &ccfg, 1);

    if (qcom_cam_vfe_wm_start(&p->ops, d->vfe_region, 0U, s->dma_pa[0],
                              m->raw_stride, m->raw_height) != 0) {
        qcom_cam_csid_stop(&p->ops, d->csid_region, 0U);
        qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);
        __atomic_store_n(&s->streaming, 0, __ATOMIC_RELEASE);
        return -5;
    }
    qcom_cam_csid_rup_aup(&p->ops, d->csid_region, 0U);

    (void)qcom_cam_cci_reset_init(&p->ops, d->cci_region, (int)p->bringup.cci_clk_37m5, QCOM_CAM_CCI_FAST);
    (void)qcom_cam_sensor_start_stream_mode(&p->ops, s->sensor_id, s->mode_id,
                                            &s->sensor_wr_ok, &s->sensor_wr_err);

    /* Full official OIS init + active stabilization (MOVIE for video, STILL for still) */
    if (qcom_cam_sensor_has_ois(s->sensor_id)) {
        if (qcom_cam_ois_init(&p->ops, s->sensor_id, &p->eeprom[s->sensor_id],
                              &p->ois[s->sensor_id]) == 0U) {
            const QcomCamOisMode target_ois = qcom_cam_sensor_mode_is_still(s->mode_id)
                                                  ? QCOM_CAM_OIS_MODE_STILL
                                                  : QCOM_CAM_OIS_MODE_MOVIE;
            (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id, &p->ois[s->sensor_id], target_ois);
        }
    }
    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        if (qcom_cam_vcm_init(&p->ops, s->sensor_id) == 0U) {
            if (s->af.auto_enabled) {
                qcom_cam_af_trigger(&s->af);
            }
            if (qcom_cam_vcm_set_dac(&p->ops, s->sensor_id, s->af.cur_dac) == 0U) {
                (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                                  &p->eeprom[s->sensor_id], s->af.cur_dac);
            }
        }
    }
    /* Reset hardware AE state to match startup exposure/gain while preserving user antiband/auto */
    const uint8_t ae_auto = s->ae.auto_enabled;
    qcom_cam_ae_init(&s->ae, s->sensor_id, s->mode_id, s->ae.antiband);
    s->ae.auto_enabled = ae_auto;
    sync_stream_isp_calibration(p, idx);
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

    if (qcom_cam_sensor_has_vcm(s->sensor_id)) {
        (void)qcom_cam_vcm_standby(&p->ops, s->sensor_id);
    }
    if (qcom_cam_sensor_has_ois(s->sensor_id) && p->ois[s->sensor_id].chip != QCOM_CAM_OIS_NONE) {
        (void)qcom_cam_ois_set_mode_info(&p->ops, s->sensor_id,
                                         &p->ois[s->sensor_id], QCOM_CAM_OIS_MODE_OFF);
    }

    qcom_cam_sensor_stop_stream(&p->ops, s->sensor_id);
    qcom_cam_vfe_wm_stop(&p->ops, d->vfe_region, 0U);
    qcom_cam_csid_stop(&p->ops, d->csid_region, 0U);
    qcom_cam_csiphy_disable(&p->ops, d->csiphy_region);

    if (s->dma_shared) {
        if (p->ops.udelay) p->ops.udelay(p->ops.ctx, 200U);
        s->dma_va[0] = s->dma_va[1] = NULL;
        s->dma_pa[0] = s->dma_pa[1] = 0ULL;
        s->dma_bytes  = 0U;
        s->dma_shared = 0U;
        if (p->shared_dma_owner == idx + 1U) p->shared_dma_owner = 0U;
    }
}

void qcom_cam_pipeline_idle(QcomCamPipeline *p)
{
    if (!p || !p->powered_up) return;
    qcom_cam_pipeline_stop(p, 0U);
    qcom_cam_pipeline_stop(p, 1U);
    qcom_cam_hw_power_down_safe(&p->ops);
    p->sensors_awake = 0U;
}

void qcom_cam_pipeline_wake(QcomCamPipeline *p)
{
    if (!p || !p->powered_up || p->sensors_awake) return;
    qcom_cam_hw_wake_sensors(&p->ops);
    p->sensors_awake = 1U;
}

int qcom_cam_pipeline_isr(QcomCamPipeline *p, uint32_t idx, int *out_frame_ready)
{
    if (out_frame_ready) *out_frame_ready = 0;
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0;
    QcomCamStreamState *s = &p->streams[idx];
    if (!__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return 0;

    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(s->sensor_id);
    if (!d) return 0;

    QcomCamCsidIrqEvent ev;
    if (!qcom_cam_csid_handle_irq(&p->ops, d->csid_region, 0U, &ev)) return 0;

    s->isr_count++;
    if (ev.rx_status)  s->rx_irq_last  = ev.rx_status;
    if (ev.rdi_status) s->rdi_irq_last = ev.rdi_status;
    if (ev.reset_done) __atomic_store_n(&s->rst_done, 1, __ATOMIC_RELEASE);

    if (ev.buf_done) {
        const uint32_t done_idx = s->active_buf & 1U;
        const uint32_t next_idx = done_idx ^ 1U;
        s->ready_buf  = done_idx;
        s->active_buf = next_idx;
        if (s->dma_pa[next_idx]) {
            (void)qcom_cam_vfe_wm_update(&p->ops, d->vfe_region, 0U, s->dma_pa[next_idx]);
            qcom_cam_csid_rup_aup(&p->ops, d->csid_region, 0U);
        }
        s->hw_frames++;
        if (out_frame_ready) *out_frame_ready = 1;
    }
    return 1;
}

int qcom_cam_pipeline_set_focus_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    qcom_cam_af_set_auto(&s->af, auto_enable);
    if (auto_enable && __atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        if (qcom_cam_vcm_set_dac(&p->ops, s->sensor_id, s->af.cur_dac) == 0U) {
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
        const uint32_t err = qcom_cam_vcm_step_to(&p->ops, s->sensor_id, prev, clamped);
        if (err != 0U) return -3;
        (void)qcom_cam_ois_apply_af_drift(&p->ops, s->sensor_id, &p->ois[s->sensor_id],
                                          &p->eeprom[s->sensor_id], clamped);
    }
    return 0;
}

int qcom_cam_pipeline_trigger_af(QcomCamPipeline *p, uint32_t idx)
{
    if (!p || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    QcomCamStreamState *s = &p->streams[idx];
    if (!qcom_cam_sensor_has_vcm(s->sensor_id)) return -2;
    qcom_cam_af_trigger(&s->af);
    if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
        if (qcom_cam_vcm_set_dac(&p->ops, s->sensor_id, s->af.cur_dac) == 0U) {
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
    if (!raw || s->dma_bytes < m->raw_bytes) return 0;

    const uint64_t score = qcom_cam_cdaf_score_raw10(raw, m->raw_width, m->raw_height,
                                                     m->raw_stride, d->bayer_fmt);
    const uint16_t prev_dac = s->af.cur_dac;
    uint16_t next_dac = prev_dac;
    if (qcom_cam_af_step(&s->af, score, &next_dac)) {
        if (__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) {
            if (qcom_cam_vcm_step_to(&p->ops, s->sensor_id, prev_dac, next_dac) == 0U) {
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
    s->isp_cfg.ae_auto = auto_enable ? 1U : 0U;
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
    if (!s->ae.auto_enabled || !__atomic_load_n(&s->streaming, __ATOMIC_ACQUIRE)) return 0;

    uint32_t lines = s->ae.cur_lines;
    uint32_t gain_q8 = s->ae.cur_gain_q8;
    if (!qcom_cam_ae_step(&s->ae, avg_luma10, &lines, &gain_q8)) return 0;

    (void)qcom_cam_sensor_set_exposure(&p->ops, s->sensor_id, lines);
    (void)qcom_cam_sensor_set_gain(&p->ops, s->sensor_id,
                                   qcom_cam_sensor_gain_q8_to_reg(s->sensor_id, gain_q8));
    return 1;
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    QcomCamIspMetrics met;
    const int rc = qcom_cam_isp_process_raw10_to_nv12_strided(
        raw, m->raw_width, m->raw_height, m->raw_stride,
        &s->isp_cfg, y_dst, y_stride, uv_dst, uv_stride, dst_w, dst_h, &met);
    if (rc == 0) {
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    QcomCamIspMetrics met;
    const int rc = qcom_cam_isp_process_raw10_to_bgra_strided(
        raw, m->raw_width, m->raw_height, m->raw_stride,
        &s->isp_cfg, bgra_dst, bgra_stride, dst_w, dst_h, &met);
    if (rc == 0) {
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    QcomCamIspMetrics met;
    const int rc = qcom_cam_isp_process_raw10_to_yuy2(raw, m->raw_width, m->raw_height, m->raw_stride,
                                                      &s->isp_cfg, yuy2_dst, dst_w, dst_h, &met);
    if (rc == 0) {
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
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
    const uint8_t *raw = s->dma_va[s->ready_buf & 1U];
    if (!raw || s->dma_bytes < m->raw_bytes) return -3;
    return qcom_cam_isp_process_raw10_to_bgra(raw, m->raw_width, m->raw_height, m->raw_stride,
                                              &s->isp_cfg, bgra_dst, dst_w, dst_h, NULL);
}
