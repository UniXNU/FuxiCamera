/*
 * QcomCamCsid.c - SM8550 Titan 780 CSID0/1/2 (Full) & CSID_LITE0/1 (Gen3) CSI-2 decoder (D-PHY & C-PHY).
 */
#include "QcomCamCsid.h"

int qcom_cam_csid_reset_multi(const QcomCamOps *ops, uint32_t region, int is_lite, uint32_t rdi_mask,
                              volatile int32_t *external_rst_done, uint32_t *out_version)
{
    if (!ops || (rdi_mask & 0x0FU) == 0U) return -1;
    if (out_version) *out_version = ops->rd32(ops->ctx, region, CSID780_HW_VERSION);

    const uint32_t bd_offset = is_lite ? CSID780_LITE_BUF_DONE_SHIFT : CSID780_FULL_BUF_DONE_SHIFT;
    uint32_t bd_mask  = 0U;
    uint32_t top_mask = CSID780_TOP_IRQ_RESET_DONE;
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            bd_mask  |= (1U << (bd_offset + r));
            top_mask |= CSID780_TOP_IRQ_RDI(r);
        }
    }

    ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_CLEAR, top_mask);
    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_MASK, top_mask);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_CLEAR, bd_mask);
    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_MASK, bd_mask);
    for (uint8_t r = 0U; r < 4U; r++) {
        if (rdi_mask & (1U << r)) {
            ops->wr32(ops->ctx, region, CSID780_RDI_IRQ_MASK(r), CSID780_RDI_IRQ_RUP_DONE);
        }
    }

    ops->wr32(ops->ctx, region, CSID780_RST_CFG, CSID780_RST_LOCATION | CSID780_RST_MODE);
    ops->wr32(ops->ctx, region, CSID780_RST_CMD, CSID780_SELECT_HW_RST | CSID780_SELECT_IRQ_RST);

    int ok = 0;
    for (uint32_t t = 0; t < 200U; t++) {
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
    return ok ? 0 : -1;
}

void qcom_cam_csid_configure_multi(const QcomCamOps *ops, uint32_t region, uint8_t csid_hw_idx, int is_lite,
                                   const QcomCamCsidConfig *rdi_cfgs, uint32_t rdi_cnt, int enable)
{
    if (!ops || !rdi_cfgs || rdi_cnt == 0U || rdi_cnt > 4U) return;

    /* Full CSID0/1/2 MUST route internal CSID output to VFE via CSID_WRAPPER (0x0ACB6000 + 4*idx) = 0x101 */
    if (!is_lite) {
        if (ops->hw_lock) ops->hw_lock(ops->ctx);
        ops->wr32(ops->ctx, QCOM_CAM_REG_CSID_WRAPPER,
                  CSID780_WRAPPER_IO_PATH_CFG0(csid_hw_idx),
                  CSID780_WRAPPER_OUTPUT_IFE_EN);
        if (ops->hw_unlock) ops->hw_unlock(ops->ctx);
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

int qcom_cam_csid_handle_irq_multi(const QcomCamOps *ops, uint32_t region, int is_lite,
                                   uint32_t rdi_mask, QcomCamCsidIrqEvent *ev)
{
    if (!ops || !ev) return 0;
    for (size_t i = 0; i < sizeof(*ev); i++) ((uint8_t *)ev)[i] = 0;

    ev->top_status = ops->rd32(ops->ctx, region, CSID780_TOP_IRQ_STATUS);
    if (ev->top_status) ops->wr32(ops->ctx, region, CSID780_TOP_IRQ_CLEAR, ev->top_status);

    ev->rx_status = ops->rd32(ops->ctx, region, CSID780_RX_IRQ_STATUS);
    if (ev->rx_status) ops->wr32(ops->ctx, region, CSID780_RX_IRQ_CLEAR, ev->rx_status);

    ev->buf_done_status = ops->rd32(ops->ctx, region, CSID780_BUF_DONE_IRQ_STATUS);
    if (ev->buf_done_status) ops->wr32(ops->ctx, region, CSID780_BUF_DONE_IRQ_CLEAR, ev->buf_done_status);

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

    if ((ev->top_status | ev->rx_status | ev->buf_done_status | rdi_or) == 0U) {
        return 0;
    }

    ops->wr32(ops->ctx, region, CSID780_IRQ_CMD, CSID780_IRQ_CMD_CLEAR);
    ev->handled    = 1;
    ev->reset_done = (ev->top_status & CSID780_TOP_IRQ_RESET_DONE) ? 1 : 0;
    ev->rup_done   = (ev->rup_done_rdi_mask != 0U) ? 1 : 0;

    const uint32_t bd_offset = is_lite ? CSID780_LITE_BUF_DONE_SHIFT : CSID780_FULL_BUF_DONE_SHIFT;
    for (uint8_t r = 0U; r < 4U; r++) {
        if ((rdi_mask & (1U << r)) && (ev->buf_done_status & (1U << (bd_offset + r)))) {
            ev->buf_done_rdi_mask |= (1U << r);
        }
    }
    ev->buf_done = (ev->buf_done_rdi_mask != 0U) ? 1 : 0;
    return 1;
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
