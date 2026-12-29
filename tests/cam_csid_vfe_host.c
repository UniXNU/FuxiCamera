#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "QcomCamCsid.h"
#include "QcomCamVfe.h"

typedef struct {
    /* CSID_LITE0 + Full CSID0 + Full CSID1 */
    uint32_t csid_top_st[3], csid_top_mask[3], csid_rx_st[3], csid_bd_st[3], csid_bd_mask[3];
    uint32_t csid_rdi_st[3][4];
    uint32_t csid_rx_cfg0[3], csid_rx_cfg1[3], csid_rx_cfg0_writes[3];
    uint32_t csid_rdi_cfg0[3][4], csid_rdi_ctrl[3][4], csid_rup_aup[3];
    uint32_t wrapper_io_path[3];

    /* VFE_LITE0 WM0 + Full VFE0/VFE1 WM[23..24] */
    uint32_t vfe_lite_addr, vfe_lite_incr, vfe_lite_cfg;
    uint32_t vfe_full_cgc[2];
    uint32_t vfe_full_addr[2][26], vfe_full_incr[2][26], vfe_full_cfg[2][26];

    uint32_t smmu_scr0, smmu_idr0, smmu_idr1, smmu_idr2;
    uint32_t smmu_smr[128], smmu_s2cr[128];
    uint32_t smmu_cbar[128], smmu_cba2r[128], smmu_cb_sctlr[128];
    uint32_t smmu_smr_writes, smmu_s2cr_writes, smmu_cb_writes, smmu_tlbsync;
    uint32_t smmu_fail_smr_rb;
    int      lock_calls, unlock_calls;
} FakeCv;

static int csid_slot(uint32_t region)
{
    if (region == QCOM_CAM_REG_CSID_LITE0) return 0;
    if (region == QCOM_CAM_REG_CSID0)      return 1;
    if (region == QCOM_CAM_REG_CSID1)      return 2;
    return -1;
}

static uint32_t cv_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeCv *f = (FakeCv *)ctx;
    const int cs = csid_slot(region);
    if (cs >= 0) {
        if (off == CSID780_HW_VERSION) return 0x07080000U;
        if (off == CSID780_TOP_IRQ_STATUS) return f->csid_top_st[cs];
        if (off == CSID780_RX_IRQ_STATUS) return f->csid_rx_st[cs];
        if (off == CSID780_BUF_DONE_IRQ_STATUS) return f->csid_bd_st[cs];
        for (uint32_t r = 0U; r < 4U; r++) {
            if (off == CSID780_RDI_IRQ_STATUS(r)) return f->csid_rdi_st[cs][r];
        }
        return 0U;
    }
    if (region == QCOM_CAM_REG_CSID_WRAPPER) {
        if (off < 12U && (off & 3U) == 0U) return f->wrapper_io_path[off / 4U];
        return 0U;
    }
    if (region == QCOM_CAM_REG_APPS_SMMU) {
        if (off == 0x000U) return f->smmu_scr0;
        if (off == 0x020U) return f->smmu_idr0;
        if (off == 0x024U) return f->smmu_idr1;
        if (off == 0x028U) return f->smmu_idr2;
        if (off >= 0x0800U && off < 0x0A00U) {
            uint32_t idx = (off - 0x0800U) / 4U;
            return f->smmu_fail_smr_rb ? 0U : f->smmu_smr[idx];
        }
        if (off >= 0x0C00U && off < 0x0E00U) return f->smmu_s2cr[(off - 0x0C00U) / 4U];
        if (off >= 0x1000U && off < 0x1200U) return f->smmu_cbar[(off - 0x1000U) / 4U];
        if (off >= 0x1800U && off < 0x1A00U) return f->smmu_cba2r[(off - 0x1800U) / 4U];
        const uint32_t num_page = 1U << (((f->smmu_idr1 >> 28) & 7U) + 1U);
        const uint32_t cb_base  = num_page * 0x1000U;
        if (off >= cb_base && off < cb_base + 128U * 0x1000U && ((off - cb_base) & 0xFFFU) == 0U) {
            return f->smmu_cb_sctlr[(off - cb_base) / 0x1000U];
        }
    }
    return 0U;
}

static void cv_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeCv *f = (FakeCv *)ctx;
    const int cs = csid_slot(region);
    if (cs >= 0) {
        if (off == CSID780_RST_CMD)            f->csid_top_st[cs] = CSID780_TOP_IRQ_RESET_DONE;
        if (off == CSID780_TOP_IRQ_MASK)       f->csid_top_mask[cs] = val;
        if (off == CSID780_TOP_IRQ_CLEAR)      f->csid_top_st[cs] &= ~val;
        if (off == CSID780_RX_IRQ_CLEAR)       f->csid_rx_st[cs] &= ~val;
        if (off == CSID780_BUF_DONE_IRQ_MASK)  f->csid_bd_mask[cs] = val;
        if (off == CSID780_BUF_DONE_IRQ_CLEAR) f->csid_bd_st[cs] &= ~val;
        if (off == CSID780_RX_CFG0) { f->csid_rx_cfg0[cs] = val; f->csid_rx_cfg0_writes[cs]++; }
        if (off == CSID780_RX_CFG1)            f->csid_rx_cfg1[cs] = val;
        if (off == CSID780_RUP_AUP_CMD)        f->csid_rup_aup[cs] = val;
        for (uint32_t r = 0U; r < 4U; r++) {
            if (off == CSID780_RDI_IRQ_CLEAR(r)) f->csid_rdi_st[cs][r] &= ~val;
            if (off == CSID780_RDI_CFG0(r))      f->csid_rdi_cfg0[cs][r] = val;
            if (off == CSID780_RDI_CTRL(r))      f->csid_rdi_ctrl[cs][r] = val;
        }
        return;
    }
    if (region == QCOM_CAM_REG_CSID_WRAPPER) {
        if (off < 12U && (off & 3U) == 0U) f->wrapper_io_path[off / 4U] = val;
        return;
    }
    if (region == QCOM_CAM_REG_VFE_LITE0) {
        if (off == VFE780_BUS_WM_IMAGE_ADDR(0U)) f->vfe_lite_addr = val;
        if (off == VFE780_BUS_WM_FRAME_INCR(0U)) f->vfe_lite_incr = val;
        if (off == VFE780_BUS_WM_CFG(0U))        f->vfe_lite_cfg  = val;
        return;
    }
    if (region == QCOM_CAM_REG_VFE0 || region == QCOM_CAM_REG_VFE1) {
        const uint32_t vi = (region == QCOM_CAM_REG_VFE1) ? 1U : 0U;
        if (off == VFE780_BUS_WM_CGC_OVERRIDE_EX(0)) {
            f->vfe_full_cgc[vi] = val;
            return;
        }
        for (uint32_t wm = 23U; wm <= 25U; wm++) {
            if (off == VFE780_BUS_WM_IMAGE_ADDR_EX(0, wm)) f->vfe_full_addr[vi][wm] = val;
            if (off == VFE780_BUS_WM_FRAME_INCR_EX(0, wm)) f->vfe_full_incr[vi][wm] = val;
            if (off == VFE780_BUS_WM_CFG_EX(0, wm))        f->vfe_full_cfg[vi][wm]  = val;
        }
        return;
    }
    if (region == QCOM_CAM_REG_APPS_SMMU) {
        if (off >= 0x0800U && off < 0x0A00U) {
            f->smmu_smr[(off - 0x0800U) / 4U] = val;
            f->smmu_smr_writes++;
        } else if (off >= 0x0C00U && off < 0x0E00U) {
            f->smmu_s2cr[(off - 0x0C00U) / 4U] = val;
            f->smmu_s2cr_writes++;
        } else if (off >= 0x1000U && off < 0x1200U) {
            f->smmu_cbar[(off - 0x1000U) / 4U] = val;
            f->smmu_cb_writes++;
        } else if (off >= 0x1800U && off < 0x1A00U) {
            f->smmu_cba2r[(off - 0x1800U) / 4U] = val;
            f->smmu_cb_writes++;
        } else if (off == 0x070U) {
            f->smmu_tlbsync++;
        } else {
            const uint32_t num_page = 1U << (((f->smmu_idr1 >> 28) & 7U) + 1U);
            const uint32_t cb_base  = num_page * 0x1000U;
            if (off >= cb_base && off < cb_base + 128U * 0x1000U && ((off - cb_base) & 0xFFFU) == 0U) {
                f->smmu_cb_sctlr[(off - cb_base) / 0x1000U] = val;
                f->smmu_cb_writes++;
            }
        }
    }
}

static void reset_smmu_sm8550(FakeCv *f)
{
    memset(f->smmu_smr, 0, sizeof(f->smmu_smr));
    for (uint32_t i = 0; i < 128U; i++) f->smmu_s2cr[i] = 0x00020000U;
    memset(f->smmu_cbar, 0, sizeof(f->smmu_cbar));
    memset(f->smmu_cba2r, 0, sizeof(f->smmu_cba2r));
    memset(f->smmu_cb_sctlr, 0, sizeof(f->smmu_cb_sctlr));
    f->smmu_scr0 = 0x002F0406U; /* CLIENTPD=0 -> translation enabled */
    f->smmu_idr0 = 0x4C017E69U; /* AArch64 S1, num_smr=105 */
    f->smmu_idr1 = 0x60000046U; /* 4K pages, num_page=128, num_cb=70 */
    f->smmu_idr2 = 0x00005111U; /* IAS=OAS=UBS=36-bit, VA64=1 */
    f->smmu_smr_writes = f->smmu_s2cr_writes = f->smmu_cb_writes = f->smmu_tlbsync = 0U;
    f->smmu_fail_smr_rb = 0U;
    f->smmu_smr[103] = 0x80001401U; f->smmu_s2cr[103] = 69U;
    f->smmu_smr[104] = 0x80000060U; f->smmu_s2cr[104] = 69U;
    f->smmu_cb_sctlr[69] = 0U;
    f->smmu_cbar[69]     = 0x00010000U;
    f->smmu_cba2r[69]    = 1U;
}

static int fake_lock(void *ctx) { ((FakeCv *)ctx)->lock_calls++; return 1; }
static void fake_unlock(void *ctx) { ((FakeCv *)ctx)->unlock_calls++; }

int main(void)
{
    FakeCv f;
    memset(&f, 0, sizeof(f));
    const QcomCamOps ops = {
        &f, cv_rd, cv_wr, NULL, NULL, NULL, NULL, fake_lock, fake_unlock, NULL, NULL, NULL, NULL, NULL
    };

    /* 1. CSID_LITE0 reset, stream config, RUP/AUP, ISR (backward compatibility) */
    uint32_t ver = 0U;
    assert(qcom_cam_csid_reset(&ops, QCOM_CAM_REG_CSID_LITE0, 0U, NULL, &ver) == 0);
    assert(ver == 0x07080000U);
    assert(f.csid_bd_mask[0] == CSID780_LITE_BUF_DONE_RDI(0U));

    const QcomCamCsidConfig ccfg = { 0U, 4U, 0x3210U, 0U, 0U, CSID780_DT_RAW10, 0U };
    qcom_cam_csid_configure_stream(&ops, QCOM_CAM_REG_CSID_LITE0, &ccfg, 1);
    assert(f.csid_rx_cfg0[0] == (3U | (0x3210U << 4) | (1U << 20)));
    assert((f.csid_rdi_cfg0[0][0] & CSID780_RDI_CFG0_EN) != 0U);
    assert(((f.csid_rdi_cfg0[0][0] >> 16) & 0x3FU) == CSID780_DT_RAW10);
    assert(f.csid_rdi_ctrl[0][0] == CSID780_RDI_CTRL_START);

    const QcomCamCsidConfig cphy_cfg = { 2U, 3U, 0x0210U, 0U, 0U, CSID780_DT_RAW10, 1U };
    qcom_cam_csid_configure_stream(&ops, QCOM_CAM_REG_CSID_LITE0, &cphy_cfg, 1);
    assert(f.csid_rx_cfg0[0] == (2U | (0x0210U << 4) | (3U << 20) | CSID780_RX_CFG0_PHY_MODE_CPHY));

    qcom_cam_csid_rup_aup(&ops, QCOM_CAM_REG_CSID_LITE0, 0U);
    assert(f.csid_rup_aup[0] == ((1U << 4) | (1U << 20)));

    QcomCamCsidIrqEvent ev;
    assert(qcom_cam_csid_handle_irq(&ops, QCOM_CAM_REG_CSID_LITE0, 0U, &ev) == 0);
    f.csid_bd_st[0]     = CSID780_LITE_BUF_DONE_RDI(0U);
    f.csid_rdi_st[0][0] = CSID780_RDI_IRQ_RUP_DONE;
    assert(qcom_cam_csid_handle_irq(&ops, QCOM_CAM_REG_CSID_LITE0, 0U, &ev) == 1);
    assert(ev.buf_done == 1 && ev.rup_done == 1 && ev.reset_done == 0);

    /* 2. Full CSID0 + VFE0 Dual-RDI (Wide IMX800: RDI0 RAW10 VC=0 DT=0x2B + RDI1 PD VC=0 DT=0x30) */
    assert(qcom_cam_csid_reset_multi(&ops, QCOM_CAM_REG_CSID0, 0, 0x03U, NULL, &ver) == 0);
    assert(f.csid_bd_mask[1] == (CSID780_FULL_BUF_DONE_RDI(0U) | CSID780_FULL_BUF_DONE_RDI(1U)));
    assert(f.csid_bd_mask[1] == 0x0000C000U);
    assert(f.csid_top_mask[1] == (CSID780_TOP_IRQ_RESET_DONE | CSID780_TOP_IRQ_EXTRA_FULL | CSID780_TOP_IRQ_RDI(0U) | CSID780_TOP_IRQ_RDI(1U) | CSID780_TOP_IRQ_BUF_DONE));

    const QcomCamCsidConfig imx_cfgs[2] = {
        { 2U, 3U, 0x0210U, 0U, 0U, CSID780_DT_RAW10, 1U },
        { 2U, 3U, 0x0210U, 1U, 0U, CSID780_DT_PDAF,  1U },
    };
    f.csid_rx_cfg0_writes[1] = 0U;
    qcom_cam_csid_configure_multi(&ops, QCOM_CAM_REG_CSID0, 0U, 0, imx_cfgs, 2U, 1);
    assert(f.wrapper_io_path[0] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(f.csid_rx_cfg0_writes[1] == 1U); /* Shared RX_CFG0 written ONCE across both RDIs */
    assert((f.csid_rx_cfg0[1] & CSID780_RX_CFG0_PHY_MODE_CPHY) != 0U);
    assert(((f.csid_rdi_cfg0[1][0] >> 16) & 0x3FU) == CSID780_DT_RAW10);
    assert(((f.csid_rdi_cfg0[1][0] >> 22) & 0x1FU) == 0U); /* VC=0 */
    assert(((f.csid_rdi_cfg0[1][1] >> 16) & 0x3FU) == CSID780_DT_PDAF);
    assert(((f.csid_rdi_cfg0[1][1] >> 22) & 0x1FU) == 0U); /* VC=0 */
    assert(((f.csid_rdi_cfg0[1][1] >> 27) & 0x3U)  == 1U); /* DT_ID=1 */

    /* Combined atomic RUP_AUP for RDI0 + RDI1 = 0x00300030 */
    qcom_cam_csid_rup_aup_mask(&ops, QCOM_CAM_REG_CSID0, 0x03U);
    assert(f.csid_rup_aup[1] == 0x00300030U);

    /* Independent dual-RDI Full BUF_DONE IRQ demux (BIT(14)=RAW10, BIT(15)=PD) */
    f.csid_bd_st[1] = CSID780_FULL_BUF_DONE_RDI(1U);
    assert(qcom_cam_csid_handle_irq_multi(&ops, QCOM_CAM_REG_CSID0, 0, 0x03U, &ev) == 1);
    assert(ev.buf_done_rdi_mask == 0x02U && ev.buf_done == 1);
    f.csid_bd_st[1] = CSID780_FULL_BUF_DONE_RDI(0U) | CSID780_FULL_BUF_DONE_RDI(1U);
    assert(qcom_cam_csid_handle_irq_multi(&ops, QCOM_CAM_REG_CSID0, 0, 0x03U, &ev) == 1);
    assert(ev.buf_done_rdi_mask == 0x03U && ev.buf_done == 1);

    /* 3. Full CSID1 + VFE1 Dual-RDI (Tele S5K3K1: RDI0 VC=0 DT=0x2B + RDI1 PD VC=1 DT=0x2B) */
    assert(qcom_cam_csid_reset_multi(&ops, QCOM_CAM_REG_CSID1, 0, 0x03U, NULL, &ver) == 0);
    const QcomCamCsidConfig s5k_cfgs[2] = {
        { 1U, 4U, 0x3210U, 0U, 0U, CSID780_DT_RAW10, 0U },
        { 1U, 4U, 0x3210U, 1U, 1U, CSID780_DT_RAW10, 0U },
    };
    qcom_cam_csid_configure_multi(&ops, QCOM_CAM_REG_CSID1, 1U, 0, s5k_cfgs, 2U, 1);
    assert(f.wrapper_io_path[1] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(f.wrapper_io_path[0] == CSID780_WRAPPER_OUTPUT_IFE_EN); /* CSID0 wrapper undisturbed */
    assert(((f.csid_rdi_cfg0[2][0] >> 22) & 0x1FU) == 0U); /* VC=0 */
    assert(((f.csid_rdi_cfg0[2][1] >> 22) & 0x1FU) == 1U); /* VC=1 */
    assert(((f.csid_rdi_cfg0[2][1] >> 16) & 0x3FU) == CSID780_DT_RAW10);

    /* 4. Full VFE0/VFE1 WM[23] (+0x2500) RAW10 & WM[24] (+0x2600) PD vs VFE_LITE0 WM[0] (+0x0400) */
    assert(VFE780_BUS_WM_CFG_EX(0, VFE780_FULL_RDI0_WM) == 0x2500U);
    assert(VFE780_BUS_WM_CFG_EX(0, VFE780_FULL_RDI1_WM) == 0x2600U);
    assert(VFE780_BUS_WM_CFG_EX(1, VFE780_LITE_RDI0_WM) == 0x0400U);

    const uint64_t pa_raw = 0x0000000240000100ULL;
    const uint64_t pa_pd  = 0x0000000242000200ULL;
    assert(qcom_cam_vfe_wm_start_ex(&ops, QCOM_CAM_REG_VFE0, 0, VFE780_FULL_RDI0_WM, pa_raw, 5488U, 2464U) == 0);
    assert(qcom_cam_vfe_wm_start_ex(&ops, QCOM_CAM_REG_VFE0, 0, VFE780_FULL_RDI1_WM, pa_pd,  5488U,  616U) == 0);
    assert(f.vfe_full_cgc[0] == VFE780_WM_CGC_OVERRIDE_ALL);
    assert(f.vfe_full_addr[0][23] == (uint32_t)(pa_raw >> 8));
    assert(f.vfe_full_incr[0][23] == ((5488U * 2464U) >> 8));
    assert(f.vfe_full_cfg[0][23]  == (VFE780_WM_CFG_EN | VFE780_WM_CFG_MODE));
    assert(f.vfe_full_addr[0][24] == (uint32_t)(pa_pd >> 8));
    assert(f.vfe_full_incr[0][24] == ((5488U * 616U) >> 8));
    assert(f.vfe_full_cfg[0][24]  == (VFE780_WM_CFG_EN | VFE780_WM_CFG_MODE));

    assert(qcom_cam_vfe_wm_start_ex(&ops, QCOM_CAM_REG_VFE1, 0, VFE780_FULL_RDI0_WM, pa_raw, 4560U, 2052U) == 0);
    assert(qcom_cam_vfe_wm_start_ex(&ops, QCOM_CAM_REG_VFE1, 0, VFE780_FULL_RDI1_WM, pa_pd,   576U,  504U) == 0);
    assert(f.vfe_full_incr[1][24] == ((576U * 504U) >> 8));

    qcom_cam_vfe_wm_stop_ex(&ops, QCOM_CAM_REG_VFE0, 0, VFE780_FULL_RDI1_WM);
    assert(f.vfe_full_cfg[0][24] == 0U && f.vfe_full_cfg[0][23] != 0U);

    /* VFE_LITE0 WM0 with 40-bit PA > 4 GiB */
    assert(qcom_cam_vfe_wm_start(&ops, QCOM_CAM_REG_VFE_LITE0, 0U, pa_raw, 5104U, 2296U) == 0);
    assert(f.vfe_lite_addr == (uint32_t)(pa_raw >> 8));
    assert(f.vfe_lite_incr == ((5104U * 2296U) >> 8));
    assert(f.vfe_lite_cfg  == (VFE780_WM_CFG_EN | VFE780_WM_CFG_MODE));
    assert(qcom_cam_vfe_wm_start(&ops, QCOM_CAM_REG_VFE_LITE0, 0U, 0x101ULL, 5104U, 2296U) < 0);
    assert(qcom_cam_vfe_wm_start(&ops, QCOM_CAM_REG_VFE_LITE0, 0U, 0x0000020000000000ULL, 5104U, 2296U) < 0);

    /* 5. APPS SMMU SM8550-exact bypass scenarios */
    uint32_t cb = 0U;
    reset_smmu_sm8550(&f);
    f.smmu_scr0 = 1U;
    assert(qcom_cam_smmu_ensure_bypass(&ops, &cb) == 0 && cb == QCOM_CAM_SMMU_GLOBAL_BYPASS);
    assert(f.smmu_smr_writes == 0U && f.smmu_cb_writes == 0U);

    reset_smmu_sm8550(&f);
    assert(qcom_cam_smmu_ensure_bypass_range(&ops, 0x1000000000ULL, 0x1000U, &cb) == -3);

    reset_smmu_sm8550(&f);
    f.smmu_smr[0] = 0x80000000U | (0x0020U << 16) | 0x0800U;
    f.smmu_s2cr[0] = 0U;
    f.smmu_cb_sctlr[0] = 1U;
    assert(qcom_cam_smmu_ensure_bypass(&ops, &cb) == -4);

    f.smmu_cb_sctlr[0] = 0U;
    assert(qcom_cam_smmu_ensure_bypass(&ops, &cb) == 0 && cb == QCOM_CAM_SMMU_ALREADY_MAPPED);
    assert(f.smmu_smr_writes == 0U && f.smmu_cb_writes == 0U);

    reset_smmu_sm8550(&f);
    assert(qcom_cam_smmu_ensure_bypass_range(&ops, 0x8A3400000ULL, 0xB30000ULL, &cb) == 0 && cb == 69U);
    assert(f.smmu_cb_writes == 0U && f.smmu_tlbsync == 0U);
    assert(f.smmu_s2cr_writes == 2U && f.smmu_smr_writes == 2U);
    assert(f.smmu_s2cr[102] == 69U && f.smmu_smr[102] == 0x80000800U);
    assert(f.smmu_s2cr[101] == 69U && f.smmu_smr[101] == 0x80000820U);
    assert(f.smmu_smr[9] == 0U);

    reset_smmu_sm8550(&f);
    f.smmu_fail_smr_rb = 1U;
    assert(qcom_cam_smmu_ensure_bypass(&ops, &cb) == -9);

    assert(f.lock_calls == 6 && f.unlock_calls == 6);

    printf("PASS cam_csid_vfe_host\n");
    return 0;
}
