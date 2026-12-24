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

static inline void hw_lock(const QcomCamOps *ops)
{
    if (ops && ops->hw_lock) ops->hw_lock(ops->ctx);
}

static inline void hw_unlock(const QcomCamOps *ops)
{
    if (ops && ops->hw_unlock) ops->hw_unlock(ops->ctx);
}

static int rail_str_eq(const char *a, const char *b)
{
    if (!a || !b) return 0;
    while (*a && *b) {
        if (*a != *b) return 0;
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0') ? 1 : 0;
}

/* Official Xiaomi 13 (fuxi) RPMh regulator table with cross-subsystem NEVER_OFF safety flags.
 * CRITICAL: ldob14 (L14B = goodix-berlin touchscreen AVDD) and bobb1 (BOB1 = WCD938x mic bias)
 * MUST NEVER be disabled during camera stop/idle! */
static const QcomCamRailSpec kFuxiRails[QCOM_CAM_RAIL_COUNT] QCOM_CAM_RO_DATA = {
    { "bobb2",  3104U, 6U, QCOM_CAM_RAIL_FLAG_SHARED,    0x0DU }, /* BOB2 AUTO (Wide+Ultra+Tele) */
    { "bobb1",  3600U, 6U, QCOM_CAM_RAIL_FLAG_NEVER_OFF, 0x08U }, /* BOB1 AUTO (Tele + WCD938x mic bias!) */
    { "smpg4",  1350U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,    0x03U }, /* parent of ldom1 / ldom2 */
    { "smpg6",  1900U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,    0x02U }, /* parent of ldom5 */
    { "ldoe1",   880U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,    0x0FU }, /* CSIPHY 0.88 V (all 4) */
    { "ldoe3",  1200U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,    0x0FU }, /* CSIPLL 1.2 V (all 4) */
    { "ldoc2",  1800U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,    0x0DU }, /* Rear Wide/Ultra/Tele VIO (1.8 V) */
    { "ldoc1",  1200U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x04U }, /* Rear Ultrawide OV13B10 VDIG (1.2 V) */
    { "ldob11", 1056U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x08U }, /* Rear Tele S5K3K1 VDIG (1.056 V) */
    { "ldob14", 3104U, 7U, QCOM_CAM_RAIL_FLAG_NEVER_OFF, 0x08U }, /* Rear Tele VAF + Goodix touch AVDD! */
    { "ldob16", 3104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x08U }, /* Rear Tele OIS-VAF */
    { "ldom2",  1104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x01U }, /* Rear Wide IMX800 VDIG (1.104 V) */
    { "ldom4",  3104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x01U }, /* Rear Wide VAF */
    { "ldom7",  3104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x01U }, /* Rear Wide OIS-VAF */
    { "ldom5",  1800U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x02U }, /* Front OV32C VIO (1.8 V) */
    { "ldom1",  1104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x02U }, /* Front OV32C VDIG (1.104 V) */
    { "ldom3",  2800U, 7U, QCOM_CAM_RAIL_FLAG_NONE,      0x02U }, /* Front OV32C VANA (2.8 V) */
};

static const struct { const char *name; uint32_t vote_x; uint32_t vote_y; } kFuxiBcms[3] QCOM_CAM_RO_DATA = {
    { "CN0", 0x0001U,                       0x0001U },
    { "MM0", SM8550_CAM_BCM_MM0_MULTI_VOTE, SM8550_CAM_BCM_MM0_MULTI_VOTE }, /* 0x0800 (2,048 MB/s) */
    { "MM1", 0x0000U,                       SM8550_CAM_BCM_MM1_MULTI_VOTE }, /* 0x0002 */
};

const QcomCamRailSpec *qcom_cam_hw_rail_specs(uint32_t *out_count)
{
    if (out_count) *out_count = QCOM_CAM_RAIL_COUNT;
    return kFuxiRails;
}

static int find_rail_index(const char *name)
{
    if (!name) return -1;
    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        if (rail_str_eq(kFuxiRails[i].name, name)) return (int)i;
    }
    return -1;
}

int qcom_cam_hw_rail_can_disable(const char *name)
{
    const int idx = find_rail_index(name);
    if (idx < 0) return 0;
    return ((kFuxiRails[idx].flags & QCOM_CAM_RAIL_FLAG_NEVER_OFF) == 0U) ? 1 : 0;
}

int qcom_cam_hw_rail_set_enable(const QcomCamOps *ops, QcomCamPowerState *ps,
                                const char *name, int enable)
{
    const int idx = find_rail_index(name);
    if (!ops || idx < 0) return -1;

    /* Hard guard: NEVER turn off cross-subsystem rails L14B (touch AVDD) or BOB1 (audio mic bias)! */
    if (!enable && (kFuxiRails[idx].flags & QCOM_CAM_RAIL_FLAG_NEVER_OFF) != 0U) {
        if (ps) ps->never_off_blocked++;
        return -1;
    }
    if (!ps || ps->rail_addr[idx] == 0U) return 0;

    const uint32_t addr = ps->rail_addr[idx];
    if (enable) {
        (void)qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, addr + 8U, kFuxiRails[idx].mode);
        (void)qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, addr,      kFuxiRails[idx].mv);
        return qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, addr + 4U, 1U) ? 0 : -2;
    }
    return qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, addr + 4U, 0U) ? 0 : -2;
}

int qcom_cam_hw_vote_bandwidth(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t active_streams)
{
    if (!ops || !ps) return -1;
    const uint32_t mm0_v = (active_streams >= 2U)
                               ? SM8550_CAM_BCM_MM0_MULTI_VOTE
                               : SM8550_CAM_BCM_MM0_MULTI_VOTE; /* Keep 0x0800 floor for instant 4-cam ramp */
    const uint32_t mm1_v = (active_streams >= 2U)
                               ? SM8550_CAM_BCM_MM1_MULTI_VOTE
                               : SM8550_CAM_BCM_MM1_MULTI_VOTE;
    int rc = 0;
    if (ps->mm0_bcm_addr != 0U) {
        const uint32_t data = (1U << 30) | (1U << 29) |
                              ((mm0_v & 0x3FFFU) << 14) | (mm0_v & 0x3FFFU);
        if (qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, ps->mm0_bcm_addr, data)) {
            ps->mm0_bcm_vote = mm0_v;
        } else {
            rc = -2;
        }
    }
    if (ps->mm1_bcm_addr != 0U) {
        const uint32_t data = (1U << 30) | (1U << 29) | (mm1_v & 0x3FFFU);
        if (qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, ps->mm1_bcm_addr, data)) {
            ps->mm1_bcm_vote = mm1_v;
        } else {
            rc = -2;
        }
    }
    return rc;
}

int qcom_cam_vote_rails(const QcomCamOps *ops, const uint8_t *cmd_db, uint32_t db_sz,
                        uint32_t tcs_idx, QcomCamBringupState *st)
{
    if (!ops || !cmd_db || !st) return -1;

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

    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        if (!qcom_cam_cmd_db_find(cmd_db, db_sz, kFuxiRails[i].name, &res)) continue;
        st->rail_addr[i] = res.addr;
        (void)qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr + 8U, kFuxiRails[i].mode);
        (void)qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr,      kFuxiRails[i].mv);
        if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr + 4U, 1U)) {
            if (i < 13U) st->rpmh_mask    |= (1U << (3U + i));
            else         st->rpmh_mask_hi |= (1U << (i - 13U));
        }
    }

    for (uint32_t i = 0U; i < 3U; i++) {
        if (qcom_cam_cmd_db_find(cmd_db, db_sz, kFuxiBcms[i].name, &res)) {
            const uint32_t data = (1U << 30) | (1U << 29) |
                                  ((kFuxiBcms[i].vote_x & 0x3FFFU) << 14) |
                                  (kFuxiBcms[i].vote_y & 0x3FFFU);
            if (i == 1U) st->mm0_bcm_addr = res.addr;
            if (i == 2U) st->mm1_bcm_addr = res.addr;
            if (qcom_cam_rpmh_send_tcs(ops, tcs_idx, res.addr, data)) {
                st->rpmh_mask |= (1U << (16U + i));
                if (i == 1U) st->mm0_bcm_vote = kFuxiBcms[i].vote_x;
                if (i == 2U) st->mm1_bcm_vote = kFuxiBcms[i].vote_y;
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

uint32_t qcom_cam_enable_ife_pll_lucid_ole(const QcomCamOps *ops, uint32_t pll_base)
{
    if (!ops) return 0U;
    const uint32_t mode = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE);
    if ((mode & (1U << 31)) != 0U && (mode & 1U) != 0U) return mode;

    /* Exact camcc-sm8550.c cam_cc_pll3/4/5_config -> OUT_EVEN = 466 MHz */
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_OPMODE, 0U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE, mode & ~1U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_L_VAL,         0x30U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_ALPHA_VAL,     0x8AAAU);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL,      0x00000400U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL_U,    0x00000005U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_CONFIG_CTL,    0x20485699U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_CONFIG_CTL_U,  0x00182261U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_CONFIG_CTL_U1, 0x82AA299CU);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_TEST_CTL_U,    0x00000003U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_TEST_CTL_U1,   0x00009000U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_TEST_CTL_U2,   0x00000034U);

    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE,
         rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE) | 0x04U);
    uwait(ops, 10U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_OPMODE, 1U);
    for (uint32_t i = 0U; i < 1500U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE) & (1U << 31)) != 0U) break;
        uwait(ops, 1U);
    }
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL,
         rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL) | 0x07U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE,
         rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE) | 0x01U);
    return rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE);
}

typedef struct CamIfeClkRegs {
    uint32_t pll_base;
    uint32_t gdscr;
    uint32_t clk_src;
    uint32_t ife_cbcr;
    uint32_t cpas_cbcr;
    uint32_t fast_ahb_cbcr;
} CamIfeClkRegs;

static const CamIfeClkRegs kCamIfeRegs[3] QCOM_CAM_RO_DATA = {
    { CAMCC_PLL3_BASE, CAMCC_IFE_0_GDSCR, CAMCC_IFE_0_CLK_SRC, CAMCC_IFE_0_CBCR, CAMCC_CPAS_IFE_0_CBCR, CAMCC_IFE_0_FAST_AHB_CBCR },
    { CAMCC_PLL4_BASE, CAMCC_IFE_1_GDSCR, CAMCC_IFE_1_CLK_SRC, CAMCC_IFE_1_CBCR, CAMCC_CPAS_IFE_1_CBCR, CAMCC_IFE_1_FAST_AHB_CBCR },
    { CAMCC_PLL5_BASE, CAMCC_IFE_2_GDSCR, CAMCC_IFE_2_CLK_SRC, CAMCC_IFE_2_CBCR, CAMCC_CPAS_IFE_2_CBCR, CAMCC_IFE_2_FAST_AHB_CBCR },
};

int qcom_cam_hw_enable_ife(const QcomCamOps *ops, uint32_t ife_idx,
                           uint32_t *out_pll_mode, uint32_t *out_gdscr, uint32_t *out_cbcr)
{
    if (!ops || ife_idx >= 3U) return -1;
    const CamIfeClkRegs *r = &kCamIfeRegs[ife_idx];

    /* Child GDSC under cam_cc_titan_top_gdsc */
    uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, r->gdscr);
    const uint32_t wait_mask = (0xFU << 20) | (0xFU << 16) | (0xFU << 12);
    gd = (gd & ~(0x6U | wait_mask)) | (2U << 20) | (2U << 16) | (0xFU << 12);
    wr32(ops, QCOM_CAM_REG_CAMCC, r->gdscr, gd & ~1U);
    uint32_t gcfg = 0U;
    for (uint32_t i = 0U; i < 2000U; i++) {
        gcfg = rd32(ops, QCOM_CAM_REG_CAMCC, r->gdscr + 4U);
        if (gcfg & (1U << 16)) break;
        uwait(ops, 1U);
    }
    uwait(ops, 2U);
    wr32(ops, QCOM_CAM_REG_CAMCC, r->gdscr,
         rd32(ops, QCOM_CAM_REG_CAMCC, r->gdscr) | (1U << 11));
    const uint32_t gdscr_rd = rd32(ops, QCOM_CAM_REG_CAMCC, r->gdscr);
    if (out_gdscr) *out_gdscr = gdscr_rd;
    if ((gcfg & (1U << 16)) == 0U && (gdscr_rd & 0x80000000U) == 0U) {
        return -2;
    }

    const uint32_t pll_mode = qcom_cam_enable_ife_pll_lucid_ole(ops, r->pll_base);
    if (out_pll_mode) *out_pll_mode = pll_mode;
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 6U : 0U; /* 6 = PLL{3,4,5}_OUT_EVEN (466 MHz) */
    qcom_cam_rcg2_set(ops, r->clk_src, src, 1U, 0U, 0U);

    const uint32_t cbcr = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    if (out_cbcr) *out_cbcr = cbcr;
    return 0;
}

void qcom_cam_hw_disable_ife(const QcomCamOps *ops, uint32_t ife_idx)
{
    if (!ops || ife_idx >= 3U) return;
    const CamIfeClkRegs *r = &kCamIfeRegs[ife_idx];
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    /* Collapse ONLY child IFE_x GDSC; NEVER collapse TITAN_TOP_GDSCR! */
    const uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, r->gdscr);
    wr32(ops, QCOM_CAM_REG_CAMCC, r->gdscr, gd | 1U);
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

void qcom_cam_hw_power_state_init(QcomCamPowerState *ps, const QcomCamBringupState *st, uint32_t tcs_idx)
{
    if (!ps) return;
    for (size_t i = 0U; i < sizeof(*ps); i++) ((uint8_t *)ps)[i] = 0U;
    ps->tcs_idx = tcs_idx;
    if (st) {
        for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
            ps->rail_addr[i] = st->rail_addr[i];
        }
        ps->mm0_bcm_addr = st->mm0_bcm_addr;
        ps->mm1_bcm_addr = st->mm1_bcm_addr;
        ps->mm0_bcm_vote = st->mm0_bcm_vote;
        ps->mm1_bcm_vote = st->mm1_bcm_vote;
    }
}

static uint32_t popcount4(uint32_t mask)
{
    uint32_t c = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
        if (mask & (1U << i)) c++;
    }
    return c;
}

typedef struct SensorHwResources {
    uint32_t mclk_cbcr;
    uint32_t phyrx_timer_cbcr;
    uint32_t csiphy_cbcr;
    uint32_t rst_gpio;
    uint32_t avdd1_gpio;
    uint32_t avdd2_gpio;
    uint8_t  cci_idx;
    uint8_t  is_rear;
    uint8_t  uses_full_ife;
    uint8_t  ife_idx;
} SensorHwResources;

static const SensorHwResources kSensorHwRes[4] QCOM_CAM_RO_DATA = {
    /* 0: Wide IMX800 (CSIPHY2, CSID0, VFE0/IFE0, MCLK2, CCI0 M1) */
    { CAMCC_MCLK2_CBCR, CAMCC_CSI2PHYTIMER_CBCR, CAMCC_CSIPHY2_CBCR,
      FUXI_CAM_GPIO_RST_WIDE, FUXI_CAM_GPIO_AVDD1_WIDE, FUXI_CAM_GPIO_AVDD2_WIDE, 0U, 1U, 1U, 0U },
    /* 1: Front OV32C (CSIPHY4, CSID_LITE1, VFE_LITE1, MCLK4, CCI1 M1) */
    { CAMCC_MCLK4_CBCR, CAMCC_CSI4PHYTIMER_CBCR, CAMCC_CSIPHY4_CBCR,
      FUXI_CAM_GPIO_RST_FRONT, 0U, 0U, 1U, 0U, 0U, 0U },
    /* 2: Ultra OV13B10 (CSIPHY0, CSID_LITE0, VFE_LITE0, MCLK1, CCI0 M0) */
    { CAMCC_MCLK1_CBCR, CAMCC_CSI0PHYTIMER_CBCR, CAMCC_CSIPHY0_CBCR,
      FUXI_CAM_GPIO_RST_ULTRA, FUXI_CAM_GPIO_VANA_ULTRA, 0U, 0U, 1U, 0U, 0U },
    /* 3: Tele S5K3K1 (CSIPHY1, CSID1, VFE1/IFE1, MCLK3, CCI1 M0) */
    { CAMCC_MCLK3_CBCR, CAMCC_CSI1PHYTIMER_CBCR, CAMCC_CSIPHY1_CBCR,
      FUXI_CAM_GPIO_RST_TELE, FUXI_CAM_GPIO_VANA_TELE, 0U, 1U, 1U, 1U, 1U },
};

int qcom_cam_hw_sensor_power_get(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t sensor_id)
{
    if (!ops || !ps || sensor_id >= 4U) return -1;
    const SensorHwResources *sr = &kSensorHwRes[sensor_id];

    hw_lock(ops);
    if (ps->sensor_ref[sensor_id] > 0U) {
        ps->sensor_ref[sensor_id]++;
        hw_unlock(ops);
        return 0;
    }

    int rc = 0;
    /* Enable shared full-CSID or IFE_LITE clock domains on 0 -> 1 transitions */
    if (sr->uses_full_ife) {
        if (ps->ref_csid_clks == 0U) {
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
        }
        if (ps->ref_ife_gdsc[sr->ife_idx] == 0U) {
            rc = qcom_cam_hw_enable_ife(ops, sr->ife_idx, NULL, NULL, NULL);
            if (rc != 0) {
                if (ps->ref_csid_clks == 0U) {
                    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
                    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
                }
                hw_unlock(ops);
                return rc;
            }
        }
        ps->ref_csid_clks++;
        ps->ref_ife_gdsc[sr->ife_idx]++;
    } else {
        if (ps->ref_ife_lite_clks == 0U) {
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IFE_LITE_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CSID_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CPHY_RX_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_AHB_CBCR);
        }
        ps->ref_ife_lite_clks++;
    }

    /* Dedicated sensor clocks & GPIOs */
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->phyrx_timer_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->csiphy_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->mclk_cbcr);

    if (sr->avdd1_gpio != 0U) {
        qcom_cam_tlmm_cfg(ops, sr->avdd1_gpio, 0U, 2U, 0U, 1, 1, 0);
    }
    if (sr->avdd2_gpio != 0U) {
        qcom_cam_tlmm_cfg(ops, sr->avdd2_gpio, 0U, 2U, 0U, 1, 1, 0);
    }

    const uint32_t rst_io = rd32(ops, QCOM_CAM_REG_TLMM, sr->rst_gpio * 0x1000U + 4U);
    if ((rst_io & 2U) == 0U) {
        mwait(ops, 10U);
        qcom_cam_tlmm_cfg(ops, sr->rst_gpio, 0U, 2U, 0U, 1, 1, 0);
        mwait(ops, 20U);
        if (sensor_id == 0U) {
            /* IMX800 came out of reset -> SRAM LRC/QSC must be uploaded once */
            ps->imx800_sram_valid = 0U;
        }
    }

    ps->sensor_ref[sensor_id] = 1U;
    ps->active_sensor_mask   |= (1U << sensor_id);
    ps->ref_titan_top_gdsc++;
    ps->ref_csiphy_ldoe++;
    ps->ref_smmu++;
    ps->ref_cci_active[sr->cci_idx]++;
    if (sr->is_rear) {
        ps->ref_rear_vio_l2c++;
        ps->ref_rear_bob2++;
    }

    const uint32_t active_cnt = popcount4(ps->active_sensor_mask);
    if (active_cnt >= 2U && ps->mm0_bcm_vote < SM8550_CAM_BCM_MM0_MULTI_VOTE) {
        (void)qcom_cam_hw_vote_bandwidth(ops, ps, active_cnt);
    }
    hw_unlock(ops);
    return 0;
}

void qcom_cam_hw_sensor_power_put(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t sensor_id)
{
    if (!ops || !ps || sensor_id >= 4U) return;
    const SensorHwResources *sr = &kSensorHwRes[sensor_id];

    hw_lock(ops);
    if (ps->sensor_ref[sensor_id] == 0U) {
        hw_unlock(ops);
        return;
    }
    ps->sensor_ref[sensor_id]--;
    if (ps->sensor_ref[sensor_id] > 0U) {
        hw_unlock(ops);
        return;
    }

    ps->active_sensor_mask &= ~(1U << sensor_id);

    /* Gate ONLY this sensor's dedicated reset, MCLK, and CSIPHY branches */
    qcom_cam_tlmm_cfg(ops, sr->rst_gpio, 0U, 2U, 0U, 1, 0, 0);
    if (sensor_id == 0U) {
        ps->imx800_sram_valid = 0U;
    }
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->mclk_cbcr);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->csiphy_cbcr);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, sr->phyrx_timer_cbcr);

    /* Release IFE0/1 and shared CSID/IFE_LITE clock domains ONLY when their refcounts reach 0 */
    if (sr->uses_full_ife) {
        if (ps->ref_ife_gdsc[sr->ife_idx] > 0U) {
            ps->ref_ife_gdsc[sr->ife_idx]--;
            if (ps->ref_ife_gdsc[sr->ife_idx] == 0U) {
                qcom_cam_hw_disable_ife(ops, sr->ife_idx);
            }
        }
        if (ps->ref_csid_clks > 0U) {
            ps->ref_csid_clks--;
            if (ps->ref_csid_clks == 0U) {
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
            }
        }
    } else {
        if (ps->ref_ife_lite_clks > 0U) {
            ps->ref_ife_lite_clks--;
            if (ps->ref_ife_lite_clks == 0U) {
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IFE_LITE_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CSID_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CPHY_RX_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_AHB_CBCR);
            }
        }
    }

    if (ps->ref_titan_top_gdsc > 0U) ps->ref_titan_top_gdsc--;
    if (ps->ref_csiphy_ldoe > 0U)    ps->ref_csiphy_ldoe--;
    if (ps->ref_smmu > 0U)           ps->ref_smmu--;
    if (ps->ref_cci_active[sr->cci_idx] > 0U) ps->ref_cci_active[sr->cci_idx]--;
    if (sr->is_rear) {
        if (ps->ref_rear_vio_l2c > 0U) ps->ref_rear_vio_l2c--;
        if (ps->ref_rear_bob2 > 0U)    ps->ref_rear_bob2--;
    }

    /* CRITICAL SAFETY: NEVER collapse TITAN_TOP_GDSCR, NEVER disable GCC_CAM_HF_AXI or
     * CAMCC_CORE_AHB, and NEVER disable cross-subsystem rails L14B (touch) or BOB1 (audio)! */
    hw_unlock(ops);
}

void qcom_cam_hw_power_down_safe(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK1_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK2_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK3_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK4_CBCR);
    /* NEVER disable L14B (ldob14), BOB1 (bobb1), TITAN_TOP_GDSCR, HF_AXI, or CORE_AHB! */
    hw_unlock(ops);
}

void qcom_cam_hw_wake_sensors(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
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
    hw_unlock(ops);
}
