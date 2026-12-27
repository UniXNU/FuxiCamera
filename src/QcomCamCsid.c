/*
 * QcomCamCsid.c - SM8550 Titan 780 CSID0/1/2 (Full) & CSID_LITE0/1 (Gen3) CSI-2 decoder (D-PHY & C-PHY).
 */
#include "QcomCamCsid.h"

int qcom_cam_csid_reset_ex(const QcomCamOps *ops, uint32_t region, int is_lite,
                           int enable_ipp, int enable_ppp, uint32_t rdi_mask,
                           uint32_t buf_done_mask, volatile int32_t *external_rst_done,
                           uint32_t *out_version)
{
    if (!ops) return -1;
    if (!enable_ipp && !enable_ppp && (rdi_mask & 0x0FU) == 0U) return -1;
    if (is_lite && (enable_ipp || enable_ppp)) return -1;
    if (out_version) *out_version = ops->rd32(ops->ctx, region, CSID780_HW_VERSION);

    const uint32_t bd_offset = is_lite ? CSID780_LITE_BUF_DONE_SHIFT : CSID780_FULL_BUF_DONE_SHIFT;
    uint32_t bd_mask  = buf_done_mask;
    uint32_t top_mask = CSID780_TOP_IRQ_RESET_DONE | (is_lite ? 0U : CSID780_TOP_IRQ_EXTRA_FULL);
    if (enable_ipp) top_mask |= CSID780_TOP_IRQ_IPP | CSID780_TOP_IRQ_RX;
    if (enable_ppp) top_mask |= CSID780_TOP_IRQ_PPP | CSID780_TOP_IRQ_RX;
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            bd_mask  |= (1U << (bd_offset + r));
            top_mask |= CSID780_TOP_IRQ_RDI(r);
        }
    }
    if (bd_mask != 0U || !is_lite) {
        top_mask |= CSID780_TOP_IRQ_BUF_DONE;
    }

    const uint32_t pxl_irq_mask = CSID780_PATH_IRQ_MASTER_MASK;

    ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_CLEAR, top_mask);
    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_MASK, top_mask);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_CLEAR, bd_mask);
    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_MASK, bd_mask);
    if (enable_ipp) {
        ops->wr32(ops->ctx, region, CSID780_IPP_IRQ_CLEAR, 0xFFFFFFFFU);
        ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
        ops->wr32(ops->ctx, region, CSID780_IPP_IRQ_MASK, pxl_irq_mask);
    }
    if (enable_ppp) {
        ops->wr32(ops->ctx, region, CSID780_PPP_IRQ_CLEAR, 0xFFFFFFFFU);
        ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
        ops->wr32(ops->ctx, region, CSID780_PPP_IRQ_MASK, pxl_irq_mask);
    }
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_MASK(r), CSID780_RDI_IRQ_RUP_DONE);
        }
    }

    ops->wr32(ops->ctx, region, CSID780_RST_CFG, CSID780_RST_LOCATION | CSID780_RST_MODE);
    ops->wr32(ops->ctx, region, CSID780_RST_CMD,
              is_lite ? (CSID780_SELECT_HW_RST | CSID780_SELECT_IRQ_RST) : CSID780_SELECT_SW_RST);

    int ok = 0;
    for (uint32_t t = 0U; t < 200U; t++) {
        if (external_rst_done && __atomic_load_n(external_rst_done, __ATOMIC_ACQUIRE)) {
            ok = 1;
            break;
        }
        if (ops->rd32(ops->ctx, region, CSID780_TOP_IRQ_STATUS) & CSID780_TOP_IRQ_RESET_DONE) {
            ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_CLEAR, CSID780_TOP_IRQ_RESET_DONE);
            ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
            ok = 1;
            break;
        }
        if (ops->udelay) ops->udelay(ops->ctx, 50U);
    }

    ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_MASK, top_mask);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_CLEAR, bd_mask);
    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_MASK, bd_mask);
    if (enable_ipp) ops->wr32(ops->ctx, region, CSID780_IPP_IRQ_MASK, pxl_irq_mask);
    if (enable_ppp) ops->wr32(ops->ctx, region, CSID780_PPP_IRQ_MASK, pxl_irq_mask);
    return ok ? 0 : -1;
}

int qcom_cam_csid_reset_multi(const QcomCamOps *ops, uint32_t region, int is_lite, uint32_t rdi_mask,
                              volatile int32_t *external_rst_done, uint32_t *out_version)
{
    return qcom_cam_csid_reset_ex(ops, region, is_lite, 0, 0, rdi_mask, 0U, external_rst_done, out_version);
}

void qcom_cam_csid_set_wrapper_cfg(const QcomCamOps *ops, uint8_t csid_hw_idx,
                                   uint8_t dual_sync_mode, uint8_t dual_core_idx)
{
    if (!ops || csid_hw_idx >= 3U) return;
    uint32_t sync_val = 0U;
    if (dual_sync_mode == 1U || dual_sync_mode == 2U) {
        const uint8_t peer = (dual_core_idx < 3U && dual_core_idx != csid_hw_idx)
                                 ? dual_core_idx
                                 : ((csid_hw_idx == 0U) ? 1U : 0U);
        sync_val = CSID780_WRAPPER_DUAL_SYNC_CORE(peer) | CSID780_WRAPPER_DUAL_SYNC_EN;
        if (dual_sync_mode == 2U) {
            sync_val |= CSID780_WRAPPER_DUAL_SYNC_SLAVE;
        }
    }
    if (ops->hw_lock) ops->hw_lock(ops->ctx);
    ops->wr32(ops->ctx, QCOM_CAM_REG_CSID_WRAPPER,
              CSID780_WRAPPER_IO_PATH_CFG0(csid_hw_idx),
              CSID780_WRAPPER_OUTPUT_IFE_EN);
    ops->wr32(ops->ctx, QCOM_CAM_REG_CSID_WRAPPER,
              CSID780_WRAPPER_DUAL_SYNC_CFG(csid_hw_idx),
              sync_val);
    if (ops->hw_unlock) ops->hw_unlock(ops->ctx);
}

int qcom_cam_csid_configure_pxl(const QcomCamOps *ops, uint32_t region, uint8_t csid_hw_idx,
                                const QcomCamCsidPxlConfig *cfg, int configure_rx, int enable)
{
    if (!ops || !cfg || csid_hw_idx >= 3U) return -1;

    /* Full CSID0/1/2 MUST route internal CSID output to IFE0/1/2 via CSID_WRAPPER IO_PATH_CFG0 (0x101)
     * and program DUAL_SYNC_CFG (0x0201 Master / 0x0103 Slave / 0x0000 Single) per cam_ife_csid_ver2_init_hw! */
    qcom_cam_csid_set_wrapper_cfg(ops, csid_hw_idx, cfg->dual_sync_mode, cfg->dual_core_idx);

    const uint32_t base = cfg->is_ppp ? CSID780_PPP_BASE : CSID780_IPP_BASE;
    const uint32_t h_crop = ((uint32_t)cfg->last_pixel << 16) | (uint32_t)cfg->first_pixel;
    const uint32_t v_crop = ((uint32_t)cfg->last_line  << 16) | (uint32_t)cfg->first_line;
    const uint32_t width  = (cfg->last_pixel >= cfg->first_pixel)
                                ? (uint32_t)(cfg->last_pixel - cfg->first_pixel + 1U)
                                : 0U;
    const uint32_t height = (cfg->last_line >= cfg->first_line)
                                ? (uint32_t)(cfg->last_line - cfg->first_line + 1U)
                                : 0U;
    const uint32_t full_w = (cfg->full_width  != 0U) ? (uint32_t)cfg->full_width  : width;
    const uint32_t full_h = (cfg->full_height != 0U) ? (uint32_t)cfg->full_height : height;
    const uint32_t epoch0 = (cfg->epoch0_line != 0U)
                                ? (uint32_t)cfg->epoch0_line
                                : ((height > 1U) ? ((height / 2U) - 1U) : 0U);

    if (cfg->h_crop_en) {
        ops->wr32(ops->ctx, region, CSID780_PXL_H_CROP(base), h_crop);
    }
    if (cfg->v_crop_en) {
        ops->wr32(ops->ctx, region, CSID780_PXL_V_CROP(base), v_crop);
    }
    /* Exact SM8550 camera.ko cam_ife_csid_ver2_start & live Xiaomi 13 CSID sequence:
     *   1. CFG0 (without EN bit 31)
     *   2. CFG1 = PXL_EN (bit 14) | optional H/V crop + DROP_H_EN (bit 16 -> 0x17000!)
     *   3. CFG0 |= EN (bit 31)
     *   4. ERR_REC_CFG0 = 0x9, CAMIF_FRM_CFG = bayer_hw<<24, EPOCH_IRQ_CFG = epoch0<<16,
     *      IRQ_SUB_PAT = 1, IRQ_SUB_PER = 0, FMT_MEAS_CFG0 = 0x1F, FMT_MEAS_CFG1 = (full_h<<16)|full_w
     *   5. PXL_CTRL = 0 (single) / 0x08 (dual master) / 0x0C (dual slave)
     *   6. RUP_AUP_CMD = IPP/PPP RUP|AUP (for single & dual master; skipped on dual slave!)
     *   7. RX_CFG0, RX_CFG1 = MISR_EN | ECC_EN (0x41 on ALL cameras including C-PHY!), RX_IRQ_MASK
     *   8. PXL_CTRL |= RESUME_FRAME_BOUNDARY (0x1 single, 0x9 dual master; skipped on dual slave!) */
    uint32_t cfg0 = CSID780_PXL_CFG0_TS_EN |
                    (cfg->ts_stb_eof ? CSID780_PXL_CFG0_TS_STB_EOF : CSID780_PXL_CFG0_TS_STB_SOF) |
                    (((uint32_t)cfg->decode_format & 0xFU) << 12) |
                    (((uint32_t)cfg->data_type & 0x3FU) << 16) |
                    (((uint32_t)cfg->vc & 0x1FU) << 22);
    ops->wr32(ops->ctx, region, CSID780_PXL_CFG0(base), cfg0);

    const uint32_t cfg1 = CSID780_PXL_CFG1_PXL_EN |
                          (cfg->h_crop_en ? (CSID780_PXL_CFG1_H_CROP_EN | CSID780_PXL_CFG1_DROP_H_EN) : 0U) |
                          (cfg->v_crop_en ? CSID780_PXL_CFG1_V_CROP_EN : 0U);
    ops->wr32(ops->ctx, region, CSID780_PXL_CFG1(base), cfg1);

    if (enable) {
        cfg0 |= CSID780_PXL_CFG0_EN;
        ops->wr32(ops->ctx, region, CSID780_PXL_CFG0(base), cfg0);
    }
    ops->wr32(ops->ctx, region, CSID780_PXL_ERR_REC_CFG0(base), CSID780_PXL_ERR_REC_CFG0_DEF);
    /* Exact live Xiaomi 13 camera.ko & TWRP MMIO trace across all 4 sensors / 14 modes:
     *   CAMIF_FRAME_CFG = bayer_hw<<24, EPOCH_IRQ_CFG = epoch0<<16 (bits[31:16] = EPOCH0!),
     *   IRQ_SUB_PAT = 1, IRQ_SUB_PER = 0, FMT_MEAS_CFG0 = 0x1F, FMT_MEAS_CFG1 = (full_h<<16)|full_w.
     *   FRM_DROP_PAT (0x0374) & FRM_DROP_PER (0x0378) are never written via MMIO (reset = 0). */
    ops->wr32(ops->ctx, region, CSID780_PXL_CAMIF_FRM_CFG(base), ((uint32_t)(cfg->bayer_hw & 0x7U)) << 24);
    ops->wr32(ops->ctx, region, CSID780_PXL_EPOCH_IRQ_CFG(base), (epoch0 & 0xFFFFU) << 16);
    ops->wr32(ops->ctx, region, CSID780_PXL_IRQ_SUB_PAT(base), 1U);
    ops->wr32(ops->ctx, region, CSID780_PXL_IRQ_SUB_PER(base), 0U);
    if (full_w != 0U && full_h != 0U) {
        ops->wr32(ops->ctx, region, CSID780_PXL_FMT_MEAS_CFG0(base), CSID780_PXL_FMT_MEAS_CFG0_EN);
        ops->wr32(ops->ctx, region, CSID780_PXL_FMT_MEAS_CFG1(base),
                  ((full_h & 0xFFFFU) << 16) | (full_w & 0xFFFFU));
    }

    const uint32_t path_irq_mask = (cfg->dual_sync_mode == 2U)
                                       ? CSID780_PATH_IRQ_SLAVE_MASK
                                       : CSID780_PATH_IRQ_MASTER_MASK;
    ops->wr32(ops->ctx, region, cfg->is_ppp ? CSID780_PPP_IRQ_MASK : CSID780_IPP_IRQ_MASK, path_irq_mask);

    uint32_t ctrl_base = 0U;
    if (cfg->dual_sync_mode == 1U)      ctrl_base = CSID780_PXL_CTRL_SYNC_MASTER; /* 0x08 */
    else if (cfg->dual_sync_mode == 2U) ctrl_base = CSID780_PXL_CTRL_SYNC_SLAVE;  /* 0x0C */
    ops->wr32(ops->ctx, region, CSID780_PXL_CTRL(base), ctrl_base);

    if (enable) {
        ops->wr32(ops->ctx, region, CSID780_RUP_AUP_CMD,
                  (cfg->dual_sync_mode == 2U) ? 0U
                                              : (cfg->is_ppp ? CSID780_RUP_AUP_PPP : CSID780_RUP_AUP_IPP));
    }

    if (configure_rx) {
        const uint8_t lanes = (cfg->lane_cnt > 0U && cfg->lane_cnt <= 4U) ? cfg->lane_cnt : 4U;
        const uint32_t rx_cfg0 = (uint32_t)(lanes - 1U) |
                                 ((uint32_t)cfg->lane_assign << 4) |
                                 ((uint32_t)(cfg->csiphy_id + CSID780_PHY_SEL_BASE_IDX) << 20) |
                                 (cfg->is_cphy ? CSID780_RX_CFG0_PHY_MODE_CPHY : 0U);
        ops->wr32(ops->ctx, region, CSID780_RX_CFG0, rx_cfg0);
        uint32_t rx_cfg1 = CSID780_RX_CFG1_MISR_EN | CSID780_RX_CFG1_ECC_EN;
        if (cfg->vc > 3U) rx_cfg1 |= CSID780_RX_CFG1_VC_MODE;
        ops->wr32(ops->ctx, region, CSID780_RX_CFG1, rx_cfg1);
        ops->wr32(ops->ctx, region, CSID780_RX_IRQ_CLEAR, 0x0FFFFFFFU);
        ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
        ops->wr32(ops->ctx, region, CSID780_RX_IRQ_MASK, CSID780_RX_IRQ_ERR_MASK);
        /* Mandatory live Xiaomi 13 RX_CAPTURE_CTRL (+0x0208): 0x02B002B5 (C-PHY) / 0x000002B1 (D-PHY) */
        const uint32_t dt = (uint32_t)(cfg->data_type & 0x3FU);
        const uint32_t rx_cap = cfg->is_cphy ? ((dt << 20) | (dt << 4) | 0x5U) : ((dt << 4) | 0x1U);
        ops->wr32(ops->ctx, region, CSID780_RX_CAPTURE_CTRL, rx_cap);
    }

    if (enable && cfg->dual_sync_mode != 2U) {
        ops->wr32(ops->ctx, region, CSID780_PXL_CTRL(base), ctrl_base | CSID780_PXL_CTRL_RESUME_FRAME);
    }
    return 0;
}

void qcom_cam_csid_stop_pxl(const QcomCamOps *ops, uint32_t region, int is_ppp, int immediate)
{
    if (!ops) return;
    const uint32_t base = is_ppp ? CSID780_PPP_BASE : CSID780_IPP_BASE;
    ops->wr32(ops->ctx, region, CSID780_PXL_CTRL(base),
              immediate ? CSID780_PXL_CTRL_HALT_IMMED : CSID780_PXL_CTRL_HALT_FRAME);
    const uint32_t cfg0 = ops->rd32(ops->ctx, region, CSID780_PXL_CFG0(base));
    ops->wr32(ops->ctx, region, CSID780_PXL_CFG0(base), cfg0 & ~CSID780_PXL_CFG0_EN);
    ops->wr32(ops->ctx, region, CSID780_RUP_AUP_CMD,
              is_ppp ? CSID780_RUP_AUP_PPP : CSID780_RUP_AUP_IPP);
}

void qcom_cam_csid_rup_aup_ex(const QcomCamOps *ops, uint32_t region,
                              int include_ipp, int include_ppp, uint32_t rdi_mask)
{
    if (!ops) return;
    uint32_t cmd = 0U;
    if (include_ipp) cmd |= CSID780_RUP_AUP_IPP;
    if (include_ppp) cmd |= CSID780_RUP_AUP_PPP;
    for (uint8_t r = 0U; r < 5U; r++) {
        if (rdi_mask & (1U << r)) {
            cmd |= CSID780_RUP_AUP_RDI(r);
        }
    }
    if (cmd != 0U) {
        ops->wr32(ops->ctx, region, CSID780_RUP_AUP_CMD, cmd);
    }
}

void qcom_cam_csid_configure_multi(const QcomCamOps *ops, uint32_t region, uint8_t csid_hw_idx, int is_lite,
                                   const QcomCamCsidConfig *rdi_cfgs, uint32_t rdi_cnt, int enable)
{
    if (!ops || !rdi_cfgs || rdi_cnt == 0U || rdi_cnt > 4U) return;

    /* Full CSID0/1/2 MUST route internal CSID output to VFE via CSID_WRAPPER (0x101) & clear DUAL_SYNC_CFG */
    if (!is_lite) {
        qcom_cam_csid_set_wrapper_cfg(ops, csid_hw_idx, 0U, 0U);
    }

    int need_vc_mode = 0;
    for (uint32_t k = 0U; k < rdi_cnt; k++) {
        const QcomCamCsidConfig *cfg = &rdi_cfgs[k];
        const uint8_t rdi   = cfg->rdi;
        const uint8_t dt_id = (uint8_t)(rdi & 0x03U);
        if (cfg->vc > 3U) need_vc_mode = 1;

        uint32_t rdi_cfg0 = CSID780_RDI_CFG0_TS_EN |
                            CSID780_RDI_CFG0_TS_STB_SEL |
                            (CSID780_DECODE_PAYLOAD_ONLY << 12) |
                            ((uint32_t)cfg->data_type << 16) |
                            ((uint32_t)(cfg->vc & 0x1FU) << 22) |
                            ((uint32_t)dt_id << 27);
        ops->wr32(ops->ctx, region, CSID780_RDI_CFG0(rdi), rdi_cfg0);
        ops->wr32(ops->ctx, region, CSID780_RDI_CFG1(rdi),
                  (1U << 15) | (1U << 10) | (1U << 5) | (1U << 6) | (1U << 7) | (1U << 8));
        ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_SUB_PER(rdi), 0U);
        ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_SUB_PAT(rdi), 1U);
        ops->wr32(ops->ctx, region, CSID780_RDI_CTRL(rdi), 0U);
        if (enable) rdi_cfg0 |= CSID780_RDI_CFG0_EN;
        ops->wr32(ops->ctx, region, CSID780_RDI_CFG0(rdi), rdi_cfg0);
    }

    /* Shared RX_CFG0/RX_CFG1 written ONCE across all RDIs on this CSID */
    const QcomCamCsidConfig *rx = &rdi_cfgs[0];
    const uint8_t lanes = (rx->lane_cnt > 0U && rx->lane_cnt <= 4U) ? rx->lane_cnt : 4U;
    const uint32_t rx_cfg0 = (uint32_t)(lanes - 1U) |
                             ((uint32_t)rx->lane_assign << 4) |
                             ((uint32_t)(rx->csiphy_id + CSID780_PHY_SEL_BASE_IDX) << 20) |
                             (rx->is_cphy ? CSID780_RX_CFG0_PHY_MODE_CPHY : 0U);
    ops->wr32(ops->ctx, region, CSID780_RX_CFG0, rx_cfg0);
    uint32_t rx_cfg1 = CSID780_RX_CFG1_ECC_EN;
    if (need_vc_mode) rx_cfg1 |= CSID780_RX_CFG1_VC_MODE;
    ops->wr32(ops->ctx, region, CSID780_RX_CFG1, rx_cfg1);

    for (uint32_t k = 0U; k < rdi_cnt; k++) {
        ops->wr32(ops->ctx, region, CSID780_RDI_CTRL(rdi_cfgs[k].rdi),
                  enable ? CSID780_RDI_CTRL_START : 0U);
    }
}

void qcom_cam_csid_configure_rdi_aux(const QcomCamOps *ops, uint32_t region,
                                     const QcomCamCsidConfig *cfg, int enable)
{
    if (!ops || !cfg) return;
    const uint8_t rdi   = cfg->rdi;
    const uint8_t dt_id = (uint8_t)(rdi & 0x03U);
    uint32_t rdi_cfg0 = CSID780_RDI_CFG0_TS_EN |
                        CSID780_RDI_CFG0_TS_STB_SEL |
                        (CSID780_DECODE_PAYLOAD_ONLY << 12) |
                        ((uint32_t)cfg->data_type << 16) |
                        ((uint32_t)(cfg->vc & 0x1FU) << 22) |
                        ((uint32_t)dt_id << 27);
    ops->wr32(ops->ctx, region, CSID780_RDI_CFG0(rdi), rdi_cfg0);
    ops->wr32(ops->ctx, region, CSID780_RDI_CFG1(rdi),
              (1U << 15) | (1U << 10) | (1U << 5) | (1U << 6) | (1U << 7) | (1U << 8));
    ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_SUB_PER(rdi), 0U);
    ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_SUB_PAT(rdi), 1U);
    ops->wr32(ops->ctx, region, CSID780_RDI_CTRL(rdi), 0U);
    if (enable) rdi_cfg0 |= CSID780_RDI_CFG0_EN;
    ops->wr32(ops->ctx, region, CSID780_RDI_CFG0(rdi), rdi_cfg0);
    ops->wr32(ops->ctx, region, CSID780_RDI_CTRL(rdi), enable ? CSID780_RDI_CTRL_START : 0U);
}

void qcom_cam_csid_stop_multi(const QcomCamOps *ops, uint32_t region, uint32_t rdi_mask)
{
    if (!ops) return;
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            ops->wr32(ops->ctx, region, CSID780_RDI_CTRL(r), 0U);
            ops->wr32(ops->ctx, region, CSID780_RDI_CFG0(r), 0U);
        }
    }
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_MASK, 0U);
}

void qcom_cam_csid_rup_aup_mask(const QcomCamOps *ops, uint32_t region, uint32_t rdi_mask)
{
    if (!ops) return;
    uint32_t cmd = 0U;
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            cmd |= CSID780_RUP_AUP_RDI(r);
        }
    }
    if (cmd != 0U) {
        ops->wr32(ops->ctx, region, CSID780_RUP_AUP_CMD, cmd);
    }
}

int qcom_cam_csid_handle_irq_ex(const QcomCamOps *ops, uint32_t region, int is_lite,
                                int check_ipp, int check_ppp, uint32_t rdi_mask,
                                QcomCamCsidIrqEvent *ev)
{
    if (!ops || !ev) return 0;
    for (size_t i = 0; i < sizeof(*ev); i++) ((uint8_t *)ev)[i] = 0;

    ev->top_status = ops->rd32(ops->ctx, region, CSID780_TOP_IRQ_STATUS);
    if (ev->top_status) ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_CLEAR, ev->top_status);

    ev->rx_status = ops->rd32(ops->ctx, region, CSID780_RX_IRQ_STATUS);
    if (ev->rx_status) ops->wr32(ops->ctx, region, CSID780_RX_IRQ_CLEAR, ev->rx_status);

    ev->buf_done_status = ops->rd32(ops->ctx, region, CSID780_BUF_DONE_IRQ_STATUS);
    if (ev->buf_done_status) ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_CLEAR, ev->buf_done_status);

    if (check_ipp) {
        ev->ipp_status = ops->rd32(ops->ctx, region, CSID780_IPP_IRQ_STATUS);
        if (ev->ipp_status) ops->wr32(ops->ctx, region, CSID780_IPP_IRQ_CLEAR, ev->ipp_status);
    }
    if (check_ppp) {
        ev->ppp_status = ops->rd32(ops->ctx, region, CSID780_PPP_IRQ_STATUS);
        if (ev->ppp_status) ops->wr32(ops->ctx, region, CSID780_PPP_IRQ_CLEAR, ev->ppp_status);
    }

    uint32_t rdi_or = 0U;
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            const uint32_t st = ops->rd32(ops->ctx, region, CSID780_RDI_IRQ_STATUS(r));
            ev->rdi_statuses[r] = st;
            if (st) {
                ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_CLEAR(r), st);
                rdi_or |= st;
                if (st & CSID780_RDI_IRQ_RUP_DONE) ev->rup_done_rdi_mask |= (1U << r);
            }
        }
    }
    ev->rdi_status = rdi_or;

    if ((ev->top_status | ev->rx_status | ev->buf_done_status |
         ev->ipp_status | ev->ppp_status | rdi_or) == 0U) {
        return 0;
    }

    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ev->handled      = 1;
    ev->reset_done   = (ev->top_status & CSID780_TOP_IRQ_RESET_DONE) ? 1 : 0;
    ev->ipp_sof      = (ev->ipp_status & CSID780_PATH_IRQ_SOF) ? 1 : 0;
    ev->ipp_eof      = (ev->ipp_status & CSID780_PATH_IRQ_EOF) ? 1 : 0;
    ev->ipp_epoch0   = (ev->ipp_status & CSID780_PATH_IRQ_EPOCH0) ? 1 : 0;
    ev->ipp_rup_done = (ev->ipp_status & CSID780_PATH_IRQ_RUP_DONE) ? 1 : 0;
    ev->ppp_rup_done = (ev->ppp_status & CSID780_PATH_IRQ_RUP_DONE) ? 1 : 0;
    ev->rup_done     = (ev->rup_done_rdi_mask != 0U || ev->ipp_rup_done || ev->ppp_rup_done) ? 1 : 0;

    const uint32_t bd_offset = is_lite ? CSID780_LITE_BUF_DONE_SHIFT : CSID780_FULL_BUF_DONE_SHIFT;
    for (uint8_t r = 0U; r < 4U; r++) {
        if ((rdi_mask & (1U << r)) && (ev->buf_done_status & (1U << (bd_offset + r)))) {
            ev->buf_done_rdi_mask |= (1U << r);
        }
    }
    ev->buf_done = (ev->buf_done_rdi_mask != 0U ||
                    ((check_ipp || check_ppp) && (ev->buf_done_status & 0x3FFFU) != 0U)) ? 1 : 0;
    return 1;
}

int qcom_cam_csid_handle_irq_multi(const QcomCamOps *ops, uint32_t region, int is_lite,
                                   uint32_t rdi_mask, QcomCamCsidIrqEvent *ev)
{
    return qcom_cam_csid_handle_irq_ex(ops, region, is_lite, 0, 0, rdi_mask, ev);
}

static uint64_t csid_read_qtimer_pair(const QcomCamOps *ops, uint32_t region,
                                      uint32_t lo_off, uint32_t hi_off)
{
    /* Tear-free 64-bit QTimer latch readback: guard against hi/lo rollover across two 32-bit reads. */
    uint32_t hi1 = ops->rd32(ops->ctx, region, hi_off);
    uint32_t lo  = ops->rd32(ops->ctx, region, lo_off);
    for (uint32_t retry = 0U; retry < 4U; retry++) {
        const uint32_t hi2 = ops->rd32(ops->ctx, region, hi_off);
        if (hi1 == hi2) break;
        hi1 = hi2;
        lo  = ops->rd32(ops->ctx, region, lo_off);
    }
    return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

static int csid_ts_offsets(QcomCamCsidPath path, int is_eof,
                           uint32_t *curr_lo, uint32_t *curr_hi,
                           uint32_t *prev_lo, uint32_t *prev_hi)
{
    if (path == QCOM_CAM_CSID_PATH_IPP || path == QCOM_CAM_CSID_PATH_PPP) {
        const uint32_t b = (path == QCOM_CAM_CSID_PATH_PPP) ? CSID780_PPP_BASE : CSID780_IPP_BASE;
        *curr_lo = is_eof ? CSID780_PXL_TS_CURR0_EOF(b) : CSID780_PXL_TS_CURR0_SOF(b);
        *curr_hi = is_eof ? CSID780_PXL_TS_CURR1_EOF(b) : CSID780_PXL_TS_CURR1_SOF(b);
        *prev_lo = is_eof ? CSID780_PXL_TS_PREV0_EOF(b) : CSID780_PXL_TS_PREV0_SOF(b);
        *prev_hi = is_eof ? CSID780_PXL_TS_PREV1_EOF(b) : CSID780_PXL_TS_PREV1_SOF(b);
        return 0;
    }
    if (path >= QCOM_CAM_CSID_PATH_RDI0 && path <= QCOM_CAM_CSID_PATH_RDI4) {
        const uint32_t r = (uint32_t)(path - QCOM_CAM_CSID_PATH_RDI0);
        *curr_lo = is_eof ? CSID780_RDI_TS_CURR0_EOF(r) : CSID780_RDI_TS_CURR0_SOF(r);
        *curr_hi = is_eof ? CSID780_RDI_TS_CURR1_EOF(r) : CSID780_RDI_TS_CURR1_SOF(r);
        *prev_lo = is_eof ? CSID780_RDI_TS_PREV0_EOF(r) : CSID780_RDI_TS_PREV0_SOF(r);
        *prev_hi = is_eof ? CSID780_RDI_TS_PREV1_EOF(r) : CSID780_RDI_TS_PREV1_SOF(r);
        return 0;
    }
    return -1;
}

int qcom_cam_csid_read_sof_qtimer(const QcomCamOps *ops, uint32_t region, QcomCamCsidPath path,
                                  uint64_t *out_curr_ticks, uint64_t *out_prev_ticks)
{
    uint32_t curr_lo = 0U, curr_hi = 0U, prev_lo = 0U, prev_hi = 0U;
    if (!ops || csid_ts_offsets(path, 0, &curr_lo, &curr_hi, &prev_lo, &prev_hi) != 0) return -1;
    if (out_curr_ticks) *out_curr_ticks = csid_read_qtimer_pair(ops, region, curr_lo, curr_hi);
    if (out_prev_ticks) *out_prev_ticks = csid_read_qtimer_pair(ops, region, prev_lo, prev_hi);
    return 0;
}

int qcom_cam_csid_read_eof_qtimer(const QcomCamOps *ops, uint32_t region, QcomCamCsidPath path,
                                  uint64_t *out_curr_ticks, uint64_t *out_prev_ticks)
{
    uint32_t curr_lo = 0U, curr_hi = 0U, prev_lo = 0U, prev_hi = 0U;
    if (!ops || csid_ts_offsets(path, 1, &curr_lo, &curr_hi, &prev_lo, &prev_hi) != 0) return -1;
    if (out_curr_ticks) *out_curr_ticks = csid_read_qtimer_pair(ops, region, curr_lo, curr_hi);
    if (out_prev_ticks) *out_prev_ticks = csid_read_qtimer_pair(ops, region, prev_lo, prev_hi);
    return 0;
}

uint64_t qcom_cam_csid_qtimer_to_ns(uint64_t ticks)
{
    /* Exact 19.2 MHz QTimer -> ns conversion (camera.ko 0x87704..0x8773c, 0 ns rounding drift):
     * 10^9 / 19,200,000 = 10,000 / 192. */
    const uint64_t q = ticks / 192ULL;
    const uint64_t r = ticks % 192ULL;
    return q * 10000ULL + (r * 10000ULL) / 192ULL;
}

int qcom_cam_csid_reset(const QcomCamOps *ops, uint32_t region, uint8_t rdi,
                        volatile int32_t *external_rst_done, uint32_t *out_version)
{
    return qcom_cam_csid_reset_multi(ops, region, 1, (1U << (rdi & 3U)), external_rst_done, out_version);
}

void qcom_cam_csid_configure_stream(const QcomCamOps *ops, uint32_t region,
                                    const QcomCamCsidConfig *cfg, int enable)
{
    if (!cfg) return;
    qcom_cam_csid_configure_multi(ops, region, 0U, 1, cfg, 1U, enable);
}

void qcom_cam_csid_stop(const QcomCamOps *ops, uint32_t region, uint8_t rdi)
{
    qcom_cam_csid_stop_multi(ops, region, (1U << (rdi & 3U)));
}

void qcom_cam_csid_rup_aup(const QcomCamOps *ops, uint32_t region, uint8_t rdi)
{
    qcom_cam_csid_rup_aup_mask(ops, region, (1U << (rdi & 3U)));
}

int qcom_cam_csid_handle_irq(const QcomCamOps *ops, uint32_t region, uint8_t rdi,
                             QcomCamCsidIrqEvent *ev)
{
    return qcom_cam_csid_handle_irq_multi(ops, region, 1, (1U << (rdi & 3U)), ev);
}
