/*
 * QcomCamHw.c - SM8550 Camera Subsystem RPMh, GCC, CAMCC, PLL0, RCG2, GDSC, and TLMM for Xiaomi 13 (fuxi).
 */
#include "QcomCamHw.h"

static inline uint16_t cam_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t cam_le32(const uint8_t *p)
{
    return (uint32_t)cam_le16(p) | ((uint32_t)cam_le16(p + 2) << 16);
}

static inline uint32_t rd32(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    return ops->rd32(ops->ctx, region, off);
}

static inline void wr32(const QcomCamOps *ops, uint32_t region, uint32_t off, uint32_t val)
{
    ops->wr32(ops->ctx, region, off, val);
}

static inline void uwait(const QcomCamOps *ops, uint32_t us)
{
    if (ops->udelay) ops->udelay(ops->ctx, us);
}

static inline void mwait(const QcomCamOps *ops, uint32_t ms)
{
    if (ops->msleep) ops->msleep(ops->ctx, ms);
    else if (ops->udelay) ops->udelay(ops->ctx, ms * 1000U);
}

int qcom_cam_cmd_db_find(const uint8_t *db, uint32_t sz, const char *name, QcomCamRpmhRes *out)
{
    if (!db || sz < 144U || cam_le32(db + 4U) != 0x0C0330DBU || !name || !out) return 0;

    uint8_t key[8] = {0};
    for (uint32_t i = 0; i < 8U && name[i]; i++) key[i] = (uint8_t)name[i];

    for (uint32_t s = 0; s < 8U; s++) {
        const uint8_t *slv = db + 8U + 16U * s;
        if (!cam_le16(slv)) break;
        const uint32_t heads = 144U + cam_le16(slv + 2U);
        const uint32_t data  = 144U + cam_le16(slv + 4U);
        const uint32_t cnt   = cam_le16(slv + 6U);
        if (heads + cnt * 24U > sz) return 0;

        for (uint32_t e = 0; e < cnt; e++) {
            const uint8_t *ent = db + heads + 24U * e;
            int eq = 1;
            for (uint32_t k = 0; k < 8U; k++) {
                if (ent[k] != key[k]) { eq = 0; break; }
            }
            if (!eq) continue;

            for (size_t z = 0; z < sizeof(*out); z++) ((uint8_t *)out)[z] = 0;
            out->addr = cam_le32(ent + 16U);
            const uint32_t dlen = cam_le16(ent + 20U);
            const uint32_t at   = data + cam_le16(ent + 22U);
            if (!out->addr || at + dlen > sz) return 0;

            for (uint32_t l = 0; l + 1U < dlen && out->level_cnt < 16U; l += 2U) {
                const uint16_t lv = cam_le16(db + at + l);
                if (out->level_cnt && !lv) break;
                out->levels[out->level_cnt++] = lv;
            }
            return 1;
        }
    }
    return 0;
}

uint32_t qcom_cam_arc_hlvl(const QcomCamRpmhRes *res, uint16_t min_vlvl)
{
    if (!res || res->level_cnt == 0U) return 1U;
    uint32_t best = 0U;
    for (uint32_t i = 0; i < res->level_cnt; i++) {
        if (res->levels[i] == 0U && i > 0U) break;
        best = i;
        if (res->levels[i] >= min_vlvl) return i;
    }
    return best;
}

int qcom_cam_rpmh_send_tcs(const QcomCamOps *ops, uint32_t tcs_idx, uint32_t addr, uint32_t data)
{
    if (!ops) return 0;
    if (ops->rpmh_send) return ops->rpmh_send(ops->ctx, addr, data);

    int locked = 0;
    if (ops->smmu_lock) {
        if (!ops->smmu_lock(ops->ctx)) return 0;
        locked = 1;
    }

    int acked = 0;
    const uint32_t drv_major = (rd32(ops, QCOM_CAM_REG_APPS_RSC, 0U) >> 16) & 0xFFU;
    const uint32_t tcs_bit   = (1U << (tcs_idx & 31U));
    const uint32_t top       = 0x0D00U;
    const uint32_t base      = top + 672U * tcs_idx;
    const uint32_t irqst     = 0x04U;
    const uint32_t irqclr    = 0x08U;
    const uint32_t wait      = (drv_major >= 3U) ? 0x20U : 0x10U;
    const uint32_t ctrl      = (drv_major >= 3U) ? 0x24U : 0x14U;
    const uint32_t stat      = (drv_major >= 3U) ? 0x28U : 0x18U;
    const uint32_t cmden     = (drv_major >= 3U) ? 0x2CU : 0x1CU;
    const uint32_t msgid     = (drv_major >= 3U) ? 0x34U : 0x30U;
    const uint32_t caddr     = (drv_major >= 3U) ? 0x38U : 0x34U;
    const uint32_t cdata     = (drv_major >= 3U) ? 0x3CU : 0x38U;
    const uint32_t cstat     = cdata + 4U;

    for (uint32_t i = 0; i < 200U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_APPS_RSC, base + stat) & 1U) != 0U) break;
        uwait(ops, 50U);
    }
    if ((rd32(ops, QCOM_CAM_REG_APPS_RSC, base + stat) & 1U) == 0U) goto out;

    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, 0U);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, top + irqclr, tcs_bit);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + cmden, 0U);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + msgid, 8U | (1U << 8) | (1U << 16));
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + caddr, addr);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + cdata, data);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + wait, 1U);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + cmden, 1U);

    uint32_t c = rd32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl);
    c &= ~(1U << 24); wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, c); (void)rd32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl);
    c &= ~(1U << 16); wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, c); (void)rd32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl);
    c |=  (1U << 16); wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, c); (void)rd32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl);
    c |=  (1U << 24); wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, c); (void)rd32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl);

    for (uint32_t i = 0; i < 1000U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_APPS_RSC, top + irqst) & tcs_bit) != 0U) { acked = 1; break; }
        if ((rd32(ops, QCOM_CAM_REG_APPS_RSC, base + stat) & 1U) != 0U &&
            (rd32(ops, QCOM_CAM_REG_APPS_RSC, base + cstat) & (1U << 16)) != 0U) {
            acked = 1;
            break;
        }
        uwait(ops, 20U);
    }
    wr32(ops, QCOM_CAM_REG_APPS_RSC, top + irqclr, tcs_bit);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + ctrl, 0U);
    wr32(ops, QCOM_CAM_REG_APPS_RSC, base + cmden, 0U);

out:
    if (locked && ops->smmu_unlock) ops->smmu_unlock(ops->ctx);
    return acked;
}

int qcom_cam_vote_rails(const QcomCamOps *ops, const uint8_t *cmd_db, uint32_t db_sz,
                        uint32_t tcs_idx, QcomCamBringupState *st)
{
    if (!ops || !cmd_db || !st) return -1;

    static const struct { const char *name; uint32_t mv; uint32_t mode; } kFuxiRails[17] QCOM_CAM_RO_DATA = {
        { "bobb2",  3104U, 6U }, /* BOB2 AUTO */
        { "bobb1",  3600U, 6U }, /* BOB1 AUTO */
        { "smpg4",  1350U, 7U }, /* parent of ldom1 / ldom2 */
        { "smpg6",  1900U, 7U }, /* parent of ldom5 */
        { "ldoe1",   880U, 7U }, /* CSIPHY 0.88 V */
        { "ldoe3",  1200U, 7U }, /* CSIPLL 1.2 V */
        { "ldoc2",  1800U, 7U }, /* Rear Wide/Ultra/Tele VIO (1.8 V) */
        { "ldoc1",  1200U, 7U }, /* Rear Ultrawide OV13B10 VDIG (1.2 V) */
        { "ldob11", 1056U, 7U }, /* Rear Tele S5K3K1 VDIG (1.056 V) */
        { "ldob14", 3104U, 7U }, /* Rear Tele VAF */
        { "ldob16", 3104U, 7U }, /* Rear Tele OIS-VAF */
        { "ldom2",  1104U, 7U }, /* Rear Wide IMX800 VDIG (1.104 V) */
        { "ldom4",  3104U, 7U }, /* Rear Wide VAF */
        { "ldom7",  3104U, 7U }, /* Rear Wide OIS-VAF */
        { "ldom5",  1800U, 7U }, /* Front OV32C VIO (1.8 V) */
        { "ldom1",  1104U, 7U }, /* Front OV32C VDIG (1.104 V) */
        { "ldom3",  2800U, 7U }, /* Front OV32C VANA (2.8 V) */
    };
    static const struct { const char *name; uint32_t vote_x; uint32_t vote_y; } kBcms[3] QCOM_CAM_RO_DATA = {
        { "CN0", 0x0001U, 0x0001U },
        { "MM0", 0x0200U, 0x0200U },
        { "MM1", 0x0000U, 0x0001U },
    };

    QcomCamRpmhRes res;

    if (qcom_cam_cmd_db_find(cmd_db, db_sz, "xo.lvl", &res)) {
        const uint32_t hl = qcom_cam_arc_hlvl(&res, 0x80U);
        if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr, hl)) st->rpmh_mask |= (1U << 0);
    }
    if (qcom_cam_cmd_db_find(cmd_db, db_sz, "mxc.lvl", &res)) {
        const uint32_t hl = qcom_cam_arc_hlvl(&res, 256U);
        st->mxc_vlvl = hl;
        if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr, hl)) st->rpmh_mask |= (1U << 1);
    }
    if (qcom_cam_cmd_db_find(cmd_db, db_sz, "mmcx.lvl", &res)) {
        const uint32_t hl = qcom_cam_arc_hlvl(&res, 256U);
        st->mmcx_vlvl = hl;
        if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr, hl)) st->rpmh_mask |= (1U << 2);
    }

    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kFuxiRails) / sizeof(kFuxiRails[0])); i++) {
        if (!qcom_cam_cmd_db_find(cmd_db, db_sz, kFuxiRails[i].name, &res)) continue;
        (void)qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr + 8U, kFuxiRails[i].mode);
        (void)qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr,      kFuxiRails[i].mv);
        if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr + 4U, 1U)) {
            if (i < 13U) st->rpmh_mask    |= (1U << (3U + i));
            else         st->rpmh_mask_hi |= (1U << (i - 13U));
        }
    }

    for (uint32_t i = 0U; i < 3U; i++) {
        if (qcom_cam_cmd_db_find(cmd_db, db_sz, kBcms[i].name, &res)) {
            const uint32_t data = (1U << 30) | (1U << 29) |
                                  ((kBcms[i].vote_x & 0x3FFFU) << 14) |
                                  (kBcms[i].vote_y & 0x3FFFU);
            if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr, data)) {
                st->rpmh_mask |= (1U << (16U + i));
            }
        }
    }

    mwait(ops, 10U);
    return ((st->rpmh_mask & 0x06U) == 0x06U) ? 0 : -2;
}

uint32_t qcom_cam_enable_cbcr_hwcg(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    uint32_t v = rd32(ops, region, off);
    wr32(ops, region, off, v | 1U);
    if (v & 2U) return rd32(ops, region, off);
    for (uint32_t i = 0; i < 200U; i++) {
        v = rd32(ops, region, off);
        if ((v & 0x80000000U) == 0U) break;
        uwait(ops, 10U);
    }
    return v;
}

uint32_t qcom_cam_enable_cbcr(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    uint32_t v = rd32(ops, region, off);
    wr32(ops, region, off, v | 1U);
    for (uint32_t i = 0; i < 200U; i++) {
        v = rd32(ops, region, off);
        if ((v & 0x80000000U) == 0U) break;
        uwait(ops, 10U);
    }
    return v;
}

void qcom_cam_disable_cbcr(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    const uint32_t v = rd32(ops, region, off);
    wr32(ops, region, off, v & ~1U);
}

void qcom_cam_rcg2_set(const QcomCamOps *ops, uint32_t cmd_off, uint32_t src,
                       uint32_t hid, uint32_t m, uint32_t n)
{
    wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off, rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off) | 2U);
    for (uint32_t i = 0; i < 200U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off) & 0x80000000U) == 0U) break;
        uwait(ops, 5U);
    }
    uint32_t cfg = (src << 8) | (hid & 0x1FU);
    if (n != 0U) {
        cfg |= (2U << 12);
        wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x08U, m & 0xFFU);
        wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x0CU, (~(n - m)) & 0xFFU);
        wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x10U, (~n) & 0xFFU);
    }
    wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x04U, cfg);
    wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x00U, rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x00U) | 1U);
    for (uint32_t i = 0; i < 200U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 0x00U) & 1U) == 0U) break;
        uwait(ops, 5U);
    }
    wr32(ops, QCOM_CAM_REG_CAMCC, cmd_off, rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off) & ~2U);
}

uint32_t qcom_cam_enable_pll0_lucid_ole(const QcomCamOps *ops)
{
    const uint32_t b = CAMCC_PLL0_BASE;
    const uint32_t mode = rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE);
    if ((mode & (1U << 31)) != 0U && (mode & 1U) != 0U) return mode;

    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_OPMODE, 0U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE, mode & ~1U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_L_VAL,       0x3EU | (0x44U << 16) | (0x44U << 24));
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_ALPHA_VAL,   0x8000U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL,    0x00008400U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL_U,  0x00000005U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_CONFIG_CTL,  0x20485699U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_CONFIG_CTL_U, 0x00182261U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_CONFIG_CTL_U1, 0x82AA299CU);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_TEST_CTL_U,  0x00000003U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_TEST_CTL_U1, 0x00009000U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_TEST_CTL_U2, 0x00000034U);

    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE,
         rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE) | 0x04U);
    uwait(ops, 10U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_OPMODE, 1U);
    for (uint32_t i = 0; i < 1500U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE) & (1U << 31)) != 0U) break;
        uwait(ops, 1U);
    }
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL,
         rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL) | 0x07U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE,
         rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE) | 0x01U);
    return rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE);
}

void qcom_cam_tlmm_cfg(const QcomCamOps *ops, uint32_t gpio, uint32_t func, uint32_t drv_ma,
                       uint32_t pull, int is_out, int out_val, int i2c_pull)
{
    const uint32_t off = gpio * 0x1000U;
    const uint32_t old = rd32(ops, QCOM_CAM_REG_TLMM, off + 0U);
    const uint32_t drv = (drv_ma >= 16U) ? 7U : ((drv_ma >= 6U) ? 2U : ((drv_ma >= 4U) ? 1U : 0U));
    uint32_t ctl = (pull & 3U) | ((func & 0xFU) << 2) | ((drv & 7U) << 6) | (is_out ? (1U << 9) : 0U);
    if (i2c_pull) ctl |= (1U << 13);
    if (old & (1U << 11)) ctl |= (1U << 12);
    if (is_out) wr32(ops, QCOM_CAM_REG_TLMM, off + 4U, out_val ? 2U : 0U);
    wr32(ops, QCOM_CAM_REG_TLMM, off + 0U, ctl);
}

int qcom_cam_hw_power_up(const QcomCamOps *ops, const uint8_t *cmd_db, uint32_t db_sz,
                         uint32_t tcs_idx, QcomCamBringupState *st)
{
    if (!ops || !cmd_db || !st) return -1;
    for (size_t i = 0; i < sizeof(*st); i++) ((uint8_t *)st)[i] = 0;

    if (qcom_cam_vote_rails(ops, cmd_db, db_sz, tcs_idx, st) != 0) {
        st->error = -1;
        return -1;
    }

    st->gcc_bcr = rd32(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_BCR);
    if (st->gcc_bcr & 1U) {
        wr32(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_BCR, st->gcc_bcr & ~1U);
        uwait(ops, 10U);
        st->gcc_bcr = rd32(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_BCR);
    }
    st->gcc_ahb    = qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_AHB_CBCR);
    st->gcc_xo     = qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_XO_CBCR);
    (void)qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_NRT_AHB_CBCR);
    (void)qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_RT_AHB_CBCR);
    st->gcc_hf_axi = qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_HF_AXI_CBCR);
    (void)qcom_cam_enable_cbcr_hwcg(ops, QCOM_CAM_REG_GCC, SM8550_GCC_CAM_SF_AXI_CBCR);
    if ((st->gcc_ahb & 1U) == 0U) {
        st->error = -2;
        return -2;
    }

    wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_GDSC_CLK_CBCR,
         rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_GDSC_CLK_CBCR) | 1U);
    wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_SLEEP_CLK_CBCR,
         rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_SLEEP_CLK_CBCR) | 1U);

    uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR);
    const uint32_t wait_mask = (0xFU << 20) | (0xFU << 16) | (0xFU << 12);
    gd = (gd & ~(0x6U | wait_mask)) | (2U << 20) | (2U << 16) | (0xFU << 12);
    wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR, gd & ~1U);
    uint32_t gcfg = 0U;
    for (uint32_t i = 0U; i < 2000U; i++) {
        gcfg = rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR + 4U);
        if (gcfg & (1U << 16)) break;
        uwait(ops, 1U);
    }
    uwait(ops, 2U);
    wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR,
         rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR) | (1U << 11));
    st->titan_gdscr = rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_TITAN_TOP_GDSCR);
    st->titan_cfg   = gcfg;
    if ((gcfg & (1U << 16)) == 0U && (st->titan_gdscr & 0x80000000U) == 0U) {
        st->error = -3;
        return -3;
    }

    st->pll0_mode = qcom_cam_enable_pll0_lucid_ole(ops);
    const uint32_t pll0_ok = ((st->pll0_mode & (1U << 31)) != 0U) ? 1U : 0U;
    st->cci_clk_37m5 = pll0_ok;

    qcom_cam_rcg2_set(ops, CAMCC_XO_RCGR, 0U, 1U, 0U, 0U);
    if (pll0_ok) {
        qcom_cam_rcg2_set(ops, CAMCC_SLOW_AHB_RCGR,      2U, 14U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_FAST_AHB_RCGR,      2U,  3U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CAMNOC_AXI_RCGR,    2U,  3U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CCI0_RCGR,          2U, 31U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CCI1_RCGR,          2U, 31U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CPHY_RX_RCGR,       1U,  5U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSID_RCGR,          1U,  5U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_IFE_LITE_RCGR,      1U,  5U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_IFE_LITE_CSID_RCGR, 1U,  5U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSI0PHYTIMER_RCGR,  2U,  2U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSI1PHYTIMER_RCGR,  2U,  2U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSI2PHYTIMER_RCGR,  2U,  2U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSI4PHYTIMER_RCGR,  3U,  1U, 0U, 0U);
    } else {
        qcom_cam_rcg2_set(ops, CAMCC_SLOW_AHB_RCGR,      0U,  1U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_FAST_AHB_RCGR,      0U,  1U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CAMNOC_AXI_RCGR,    0U,  1U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CCI0_RCGR,          0U,  1U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CCI1_RCGR,          0U,  1U, 0U, 0U);
    }

    /* All 4 fuxi camera sensors run on 19.2 MHz XO MCLK1/2/3/4. */
    qcom_cam_rcg2_set(ops, CAMCC_MCLK1_RCGR, 0U, 1U, 0U, 0U);
    qcom_cam_rcg2_set(ops, CAMCC_MCLK2_RCGR, 0U, 1U, 0U, 0U);
    qcom_cam_rcg2_set(ops, CAMCC_MCLK3_RCGR, 0U, 1U, 0U, 0U);
    qcom_cam_rcg2_set(ops, CAMCC_MCLK4_RCGR, 0U, 1U, 0U, 0U);

    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CORE_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_XO_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_DCD_XO_CBCR);
    st->cpas_ahb      = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_FAST_AHB_CBCR);
    st->camnoc_axi    = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CAMNOC_AXI_CBCR);
    st->cci0_cbcr     = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CCI0_CBCR);
    st->cci1_cbcr     = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CCI1_CBCR);
    st->mclk1_cbcr    = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK1_CBCR);
    st->mclk2_cbcr    = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK2_CBCR);
    st->mclk3_cbcr    = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK3_CBCR);
    st->mclk4_cbcr    = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK4_CBCR);
    st->csid_cbcr     = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
    st->ife_lite_cbcr = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IFE_LITE_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CSID_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CPHY_RX_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSI0PHYTIMER_CBCR);
    st->csiphy0_cbcr  = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSIPHY0_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSI1PHYTIMER_CBCR);
    st->csiphy1_cbcr  = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSIPHY1_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSI2PHYTIMER_CBCR);
    st->csiphy2_cbcr  = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSIPHY2_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSI4PHYTIMER_CBCR);
    st->csiphy4_cbcr  = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSIPHY4_CBCR);

    /* Hold all 4 resets LOW, enable external AVDD/VANA GPIOs, mux MCLK1..4 & CCI0/1, release resets HIGH. */
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,   0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,   0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD1_WIDE, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD2_WIDE, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_ULTRA, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_TELE,  0U, 2U, 0U, 1, 1, 0);
    mwait(ops, 5U);

    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_MCLK1,      1U, 6U, 0U, 0, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_MCLK2,      1U, 4U, 0U, 0, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_MCLK3,      1U, 6U, 0U, 0, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_MCLK4,      1U, 4U, 0U, 0, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI0_0_SDA, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI0_0_SCL, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI0_1_SDA, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI0_1_SCL, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI1_0_SDA, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI1_0_SCL, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI1_1_SDA, 1U, 2U, 3U, 0, 0, 1);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_CCI1_1_SCL, 1U, 2U, 3U, 0, 0, 1);
    mwait(ops, 10U);

    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,   0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT,  0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA,  0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,   0U, 2U, 0U, 1, 1, 0);
    st->gpio208_ctl = rd32(ops, QCOM_CAM_REG_TLMM, FUXI_CAM_GPIO_CCI1_1_SDA * 0x1000U);
    st->gpio209_ctl = rd32(ops, QCOM_CAM_REG_TLMM, FUXI_CAM_GPIO_CCI1_1_SCL * 0x1000U);
    mwait(ops, 20U);
    return 0;
}

void qcom_cam_hw_power_down_safe(const QcomCamOps *ops)
{
    if (!ops) return;
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK1_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK2_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK3_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK4_CBCR);
}

void qcom_cam_hw_wake_sensors(const QcomCamOps *ops)
{
    if (!ops) return;
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK1_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK2_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK3_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK4_CBCR);
    mwait(ops, 10U);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,  0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,  0U, 2U, 0U, 1, 1, 0);
    mwait(ops, 20U);
}
