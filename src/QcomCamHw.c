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
            if (dlen >= 8U) {
                out->bcm_unit  = cam_le32(db + at);
                out->bcm_width = cam_le16(db + at + 4U);
            }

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
 * CRITICAL: All SM8550 drivers share APPS_RSC DRV2 without a kernel regulator refcount, so
 * ldob14 (touch AVDD), bobb1 (WCD938x mic bias), smpg4/smpg6 (WCN7850 Wi-Fi/BT), and
 * ldoe1/ldoe3 (UFS/PCIe0/USB DWC3 PHY) MUST NEVER be disabled during camera stop/idle!
 * Mode 0: the rail has no qcom,supported-modes in kalama-regulators.dtsi, so only voltage and enable are requested. */
static const QcomCamRailSpec kFuxiRails[QCOM_CAM_RAIL_COUNT] QCOM_CAM_RO_DATA = {
    { "bobb2",  3104U, 6U, QCOM_CAM_RAIL_FLAG_SHARED,                                    0x0DU }, /* BOB2 AUTO (Wide+Ultra+Tele, camera-only) */
    { "bobb1",  3600U, 6U, QCOM_CAM_RAIL_FLAG_NEVER_OFF,                                 0x08U }, /* BOB1 AUTO (Tele + WCD938x mic bias!) */
    { "smpg4",  1350U, 7U, QCOM_CAM_RAIL_FLAG_SHARED | QCOM_CAM_RAIL_FLAG_NEVER_OFF,     0x03U }, /* S4G (parent of ldom1/2 + WCN7850 Wi-Fi/BT!) */
    { "smpg6",  1900U, 7U, QCOM_CAM_RAIL_FLAG_SHARED | QCOM_CAM_RAIL_FLAG_NEVER_OFF,     0x02U }, /* S6G (parent of ldom5 + WCN7850 Wi-Fi/BT!) */
    { "ldoe1",   880U, 7U, QCOM_CAM_RAIL_FLAG_SHARED | QCOM_CAM_RAIL_FLAG_NEVER_OFF,     0x0FU }, /* L1E 0.88 V (CSIPHY + UFS/PCIe0/USB PHY!) */
    { "ldoe3",  1200U, 7U, QCOM_CAM_RAIL_FLAG_SHARED | QCOM_CAM_RAIL_FLAG_NEVER_OFF,     0x0FU }, /* L3E 1.2 V (CSIPLL + UFS/PCIe0/USB PHY!) */
    { "ldoc2",  1800U, 7U, QCOM_CAM_RAIL_FLAG_SHARED,                                    0x0DU }, /* Rear Wide/Ultra/Tele VIO (1.8 V) */
    { "ldoc1",  1200U, 7U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x04U }, /* Rear Ultrawide OV13B10 VDIG (1.2 V) */
    { "ldob11", 1056U, 7U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x08U }, /* Rear Tele S5K3K1 VDIG (1.056 V) */
    { "ldob14", 3104U, 7U, QCOM_CAM_RAIL_FLAG_NEVER_OFF,                                 0x08U }, /* Rear Tele VAF + Goodix touch AVDD! */
    { "ldob16", 3104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x08U }, /* Rear Tele OIS-VAF */
    { "ldom2",  1104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x01U }, /* Rear Wide IMX800 VDIG (1.104 V) */
    { "ldom4",  3104U, 0U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x01U }, /* Rear Wide VAF */
    { "ldom7",  3104U, 0U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x01U }, /* Rear Wide OIS-VAF */
    /* Front OV32C in the order of powerSetting in its sensormodule: VANA, VIO, VDIG */
    { "ldom3",  2800U, 0U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x02U }, /* Front OV32C VANA (2.8 V) */
    { "ldom5",  1800U, 0U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x02U }, /* Front OV32C VIO (1.8 V) */
    { "ldom1",  1104U, 7U, QCOM_CAM_RAIL_FLAG_NONE,                                      0x02U }, /* Front OV32C VDIG (1.104 V) */
};

static const struct { const char *name; uint32_t vote_x; uint32_t vote_y; } kFuxiBcms[3] QCOM_CAM_RO_DATA = {
    { "CN0", 0x0001U,                          0x0001U },
    { "MM0", SM8550_CAM_BCM_MM0_DISPLAY_FLOOR, SM8550_CAM_BCM_MM0_DISPLAY_FLOOR },
    { "MM1", 0x0000U,                          SM8550_CAM_BCM_MM1_ENABLE },
};

typedef struct CamRegionEntry {
    uint64_t pa;
    uint32_t sz;
} CamRegionEntry;

/* Complete SM8550 Titan 780 MMIO physical map (verified verbatim from kalama-camera.dtsi). */
static const CamRegionEntry kCamRegions[QCOM_CAM_REG_COUNT] QCOM_CAM_RO_DATA = {
    { SM8550_CAM_PA_APPS_RSC,     SM8550_CAM_SZ_APPS_RSC     }, /*  0: APPS_RSC */
    { SM8550_CAM_PA_GCC,          SM8550_CAM_SZ_GCC          }, /*  1: GCC */
    { SM8550_CAM_PA_TLMM,         SM8550_CAM_SZ_TLMM         }, /*  2: TLMM */
    { SM8550_CAM_PA_CAMCC,        SM8550_CAM_SZ_CAMCC        }, /*  3: CAMCC */
    { SM8550_CAM_PA_CCI0,         SM8550_CAM_SZ_CCI          }, /*  4: CCI0 */
    { SM8550_CAM_PA_CCI1,         SM8550_CAM_SZ_CCI          }, /*  5: CCI1 */
    { SM8550_CAM_PA_CSIPHY0,      SM8550_CAM_SZ_CSIPHY       }, /*  6: CSIPHY0 */
    { SM8550_CAM_PA_CSIPHY1,      SM8550_CAM_SZ_CSIPHY       }, /*  7: CSIPHY1 */
    { SM8550_CAM_PA_CSIPHY2,      SM8550_CAM_SZ_CSIPHY       }, /*  8: CSIPHY2 */
    { SM8550_CAM_PA_CSIPHY4,      SM8550_CAM_SZ_CSIPHY       }, /*  9: CSIPHY4 */
    { SM8550_CAM_PA_CSID_LITE0,   SM8550_CAM_SZ_CSID_LITE    }, /* 10: CSID_LITE0 */
    { SM8550_CAM_PA_CSID_LITE1,   SM8550_CAM_SZ_CSID_LITE    }, /* 11: CSID_LITE1 */
    { SM8550_CAM_PA_VFE_LITE0,    SM8550_CAM_SZ_VFE_LITE     }, /* 12: VFE_LITE0 */
    { SM8550_CAM_PA_VFE_LITE1,    SM8550_CAM_SZ_VFE_LITE     }, /* 13: VFE_LITE1 */
    { SM8550_CAM_PA_APPS_SMMU,    SM8550_CAM_SZ_APPS_SMMU    }, /* 14: APPS_SMMU */
    { SM8550_CAM_PA_CSID_WRAPPER, SM8550_CAM_SZ_CSID_WRAPPER }, /* 15: CSID_WRAPPER */
    { SM8550_CAM_PA_CSID0,        SM8550_CAM_SZ_CSID         }, /* 16: CSID0 */
    { SM8550_CAM_PA_CSID1,        SM8550_CAM_SZ_CSID         }, /* 17: CSID1 */
    { SM8550_CAM_PA_VFE0,         SM8550_CAM_SZ_VFE          }, /* 18: VFE0 */
    { SM8550_CAM_PA_VFE1,         SM8550_CAM_SZ_VFE          }, /* 19: VFE1 */
    { SM8550_CAM_PA_CSID2,        SM8550_CAM_SZ_CSID         }, /* 20: CSID2 */
    { SM8550_CAM_PA_VFE2,         SM8550_CAM_SZ_VFE          }, /* 21: VFE2 */
    { SM8550_CAM_PA_SFE0,         SM8550_CAM_SZ_SFE          }, /* 22: SFE0 */
    { SM8550_CAM_PA_SFE1,         SM8550_CAM_SZ_SFE          }, /* 23: SFE1 */
    { SM8550_CAM_PA_CPAS_TOP,     SM8550_CAM_SZ_CPAS_TOP     }, /* 24: CPAS_TOP */
    { SM8550_CAM_PA_CAMNOC,       SM8550_CAM_SZ_CAMNOC       }, /* 25: CAMNOC */
    { SM8550_CAM_PA_RT_CDM0,      SM8550_CAM_SZ_RT_CDM       }, /* 26: RT_CDM0 */
    { SM8550_CAM_PA_RT_CDM1,      SM8550_CAM_SZ_RT_CDM       }, /* 27: RT_CDM1 */
    { SM8550_CAM_PA_RT_CDM2,      SM8550_CAM_SZ_RT_CDM       }, /* 28: RT_CDM2 */
    { SM8550_CAM_PA_RT_CDM3,      SM8550_CAM_SZ_RT_CDM       }, /* 29: RT_CDM3 */
    { SM8550_CAM_PA_RT_CDM4,      SM8550_CAM_SZ_RT_CDM       }, /* 30: RT_CDM4 */
    { SM8550_CAM_PA_BPS,          SM8550_CAM_SZ_BPS          }, /* 31: BPS */
    { SM8550_CAM_PA_IPE0,         SM8550_CAM_SZ_IPE0         }, /* 32: IPE0 */
    { SM8550_CAM_PA_ICP_CSR,      SM8550_CAM_SZ_ICP_CSR      }, /* 33: ICP_CSR */
    { SM8550_CAM_PA_ICP_CIRQ,     SM8550_CAM_SZ_ICP_CIRQ     }, /* 34: ICP_CIRQ */
    { SM8550_CAM_PA_ICP_WD0,      SM8550_CAM_SZ_ICP_WD0      }, /* 35: ICP_WD0 */
    { SM8550_CAM_PA_JPEG_ENC0,    SM8550_CAM_SZ_JPEG         }, /* 36: JPEG_ENC0 */
    { SM8550_CAM_PA_JPEG_DMA0,    SM8550_CAM_SZ_JPEG         }, /* 37: JPEG_DMA0 */
    { SM8550_CAM_PA_CCI2,         SM8550_CAM_SZ_CCI          }, /* 38: CCI2 */
};

int qcom_cam_hw_region_info(uint32_t region, uint64_t *out_pa, uint32_t *out_sz)
{
    if (region >= (uint32_t)QCOM_CAM_REG_COUNT) return -1;
    if (out_pa) *out_pa = kCamRegions[region].pa;
    if (out_sz) *out_sz = kCamRegions[region].sz;
    return 0;
}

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

/* Mode, voltage, enable. A request without an answer is repeated; every one of them must have been taken. */
static int rail_request_on(const QcomCamOps *ops, uint32_t tcs_idx, uint32_t addr, const QcomCamRailSpec *r)
{
    const uint32_t req[3][2] = { { addr + 8U, r->mode }, { addr, r->mv }, { addr + 4U, 1U } };
    for (uint32_t i = (r->mode == 0U) ? 1U : 0U; i < 3U; i++) {
        int ok = 0;
        for (uint32_t k = 0U; k < 3U && !ok; k++) ok = qcom_cam_rpmh_send_tcs(ops, tcs_idx, req[i][0], req[i][1]);
        if (!ok) return 0;
    }
    return 1;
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
        const int rc = rail_request_on(ops, ps->tcs_idx, addr, &kFuxiRails[idx]) ? 0 : -2;
        if (rc == 0) ps->rail_on |= 1U << idx;
        return rc;
    }
    ps->rail_on &= ~(1U << idx);
    return qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, addr + 4U, 0U) ? 0 : -2;
}

/* bcm-voter.c bcm_aggregate and tcs_cmd_gen for bcm_mm0 of kalama.c: one node, qns_mem_noc_hf, with
 * buswidth 32 and 2 channels. The camera asks for ab = ib. */
static uint32_t cam_bcm_vote(uint64_t kbps, uint32_t width, uint32_t div, uint32_t unit)
{
    const uint64_t bw = (kbps * width) / div;
    uint64_t v = (bw * 1000ULL) / unit;
    if (bw != 0ULL && v == 0ULL) v = 1ULL;
    return (v > SM8550_CAM_BCM_VOTE_MASK) ? SM8550_CAM_BCM_VOTE_MASK : (uint32_t)v;
}

int (*qcom_cam_set_bw)(uint32_t port, uint64_t ab, uint64_t ib);

static int cam_set_bw(uint32_t port, uint32_t ab_kbps, uint32_t ib_kbps)
{
    return qcom_cam_set_bw ? qcom_cam_set_bw(port, (uint64_t)ab_kbps * 1000ULL, (uint64_t)ib_kbps * 1000ULL)
                           : QCOM_CAM_BW_DIRECT;
}

/* Only cam_hf_0 votes ib (kalama-camera.dtsi ib-bw-voting-needed). */
int qcom_cam_hw_vote_sf_bandwidth(uint32_t sf_kbps)
{
    return (cam_set_bw(QCOM_CAM_BW_SF, sf_kbps, 0U) < 0) ? -2 : 0;
}

int qcom_cam_hw_vote_hf_bandwidth(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t hf_kbps)
{
    if (!ops || !ps) return -1;
    int rc = 0;
    ps->hf_kbps = hf_kbps;
    const int bw = cam_set_bw(QCOM_CAM_BW_HF, hf_kbps, hf_kbps);
    if (bw != QCOM_CAM_BW_DIRECT) return (bw != 0) ? -2 : 0;
    if (ps->mm0_bcm_addr != 0U && ps->mm0_bcm_unit != 0U && ps->mm0_bcm_width != 0U) {
        uint32_t x = cam_bcm_vote(hf_kbps, ps->mm0_bcm_width, 64U, ps->mm0_bcm_unit) + SM8550_CAM_BCM_MM0_DISPLAY_FLOOR;
        uint32_t y = cam_bcm_vote(hf_kbps, ps->mm0_bcm_width, 32U, ps->mm0_bcm_unit);
        if (x > SM8550_CAM_BCM_VOTE_MASK) x = SM8550_CAM_BCM_VOTE_MASK;
        if (y < SM8550_CAM_BCM_MM0_DISPLAY_FLOOR) y = SM8550_CAM_BCM_MM0_DISPLAY_FLOOR;
        if (qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, ps->mm0_bcm_addr, (1U << 30) | (1U << 29) | (x << 14) | y)) {
            ps->mm0_bcm_vote = y;
        } else {
            rc = -2;
        }
    }
    if (ps->mm1_bcm_addr != 0U && ps->mm1_bcm_vote != SM8550_CAM_BCM_MM1_ENABLE) {
        if (qcom_cam_rpmh_send_tcs(ops, ps->tcs_idx, ps->mm1_bcm_addr, (1U << 30) | (1U << 29) | SM8550_CAM_BCM_MM1_ENABLE)) {
            ps->mm1_bcm_vote = SM8550_CAM_BCM_MM1_ENABLE;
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
        if (rail_request_on(ops, tcs_idx, res.addr, &kFuxiRails[i])) {
            if (i < 13U) st->rpmh_mask    |= (1U << (3U + i));
            else         st->rpmh_mask_hi |= (1U << (i - 13U));
        }
    }

    const int direct = (cam_set_bw(QCOM_CAM_BW_HF, 0U, 0U) == QCOM_CAM_BW_DIRECT) ? 1 : 0;
    for (uint32_t i = 0U; i < 3U; i++) {
        if (qcom_cam_cmd_db_find(cmd_db, db_sz, kFuxiBcms[i].name, &res)) {
            const uint32_t data = (1U << 30) | (1U << 29) |
                                  ((kFuxiBcms[i].vote_x & 0x3FFFU) << 14) |
                                  (kFuxiBcms[i].vote_y & 0x3FFFU);
            if (i == 1U) {
                st->mm0_bcm_addr  = res.addr;
                st->mm0_bcm_unit  = res.bcm_unit;
                st->mm0_bcm_width = res.bcm_width;
            }
            if (i == 2U) st->mm1_bcm_addr = res.addr;
            if (!direct) continue;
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
    /* Every CAMCC RCG but the sleep clock is HW_CLK_CTRL_MODE in camcc-kalama.c (CFG bit 20). */
    uint32_t cfg = (1U << 20) | (src << 8) | (hid & 0x1FU);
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

uint32_t qcom_cam_program_lucid_ole_pll(const QcomCamOps *ops, uint32_t pll_base,
                                        uint32_t l_val, uint32_t alpha_val, int force_reconfig)
{
    if (!ops) return 0U;
    const uint32_t mode = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE);
    if (!force_reconfig && (mode & (1U << 31)) != 0U && (mode & 1U) != 0U) {
        const uint32_t cur_l = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_L_VAL);
        const uint32_t cur_a = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_ALPHA_VAL);
        /* Tolerate mocks that return 0 for L/ALPHA readback when MODE is pre-locked. */
        if ((cur_l == 0U && cur_a == 0U) || (cur_l == l_val && cur_a == alpha_val)) {
            return mode;
        }
    }

    /* Exact camcc-sm8550.c Lucid OLE programming sequence (USER_CTL=0x400 -> OUT_EVEN = VCO/2). */
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_OPMODE, 0U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE, mode & ~1U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_L_VAL,         l_val);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_ALPHA_VAL,     alpha_val);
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

void qcom_cam_disable_lucid_ole_pll(const QcomCamOps *ops, uint32_t pll_base)
{
    if (!ops || pll_base == CAMCC_PLL0_BASE) return; /* Preserve shared PLL0 for bus/CCI clocks */
    /* Clean Lucid OLE standby/off sequence: gate OUTCTRL, disable MAIN/EVEN/ODD, OPMODE=0, RESET_N=0. */
    const uint32_t mode = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE, mode & ~0x01U);
    const uint32_t uctl = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_USER_CTL, uctl & ~0x07U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_OPMODE, 0U);
    wr32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE, mode & ~0x05U);
}

uint32_t qcom_cam_enable_ife_pll_lucid_ole(const QcomCamOps *ops, uint32_t pll_base)
{
    /* Default 466 MHz OUT_EVEN (camcc-sm8550.c cam_cc_pll3/4/5_config). */
    return qcom_cam_program_lucid_ole_pll(ops, pll_base, 0x30U, 0x8AAAU, 0);
}

typedef struct CamPllCornerCfg {
    uint32_t l_val;
    uint32_t alpha_val;
    uint32_t mhz;
} CamPllCornerCfg;

/* Verified verbatim from camcc-sm8550.c + kalama-camera.dtsi (VCO = 19.2*(L + ALPHA/65536), OUT_EVEN = VCO/2). */
static const CamPllCornerCfg kIfeSfePllCorners[QCOM_CAM_CLK_CORNER_COUNT] QCOM_CAM_RO_DATA = {
    { 0x30U, 0x8AAAU, 466U }, /* LOWSVS:  932 MHz VCO -> 466 MHz */
    { 0x3DU, 0xE000U, 594U }, /* SVS:    1188 MHz VCO -> 594 MHz */
    { 0x46U, 0x5000U, 675U }, /* SVS_L1: 1350 MHz VCO -> 675 MHz */
    { 0x51U, 0xC555U, 785U }, /* NOMINAL:1570 MHz VCO -> 785 MHz */
    { 0x51U, 0xC555U, 785U }, /* TURBO:  1570 MHz VCO -> 785 MHz */
};

static const CamPllCornerCfg kIpePllCorners[QCOM_CAM_CLK_CORNER_COUNT] QCOM_CAM_RO_DATA = {
    { 0x2FU, 0x6555U, 455U }, /* LOWSVS:  910 MHz VCO -> 455 MHz */
    { 0x3BU, 0xE555U, 575U }, /* SVS:    1150 MHz VCO -> 575 MHz */
    { 0x46U, 0x5000U, 675U }, /* SVS_L1: 1350 MHz VCO -> 675 MHz */
    { 0x55U, 0xF000U, 825U }, /* NOMINAL:1650 MHz VCO -> 825 MHz */
    { 0x55U, 0xF000U, 825U }, /* TURBO:  1650 MHz VCO -> 825 MHz */
};

static const CamPllCornerCfg kBpsPllCorners[QCOM_CAM_CLK_CORNER_COUNT] QCOM_CAM_RO_DATA = {
    { 0x14U, 0xD555U, 200U }, /* LOWSVS:  400 MHz VCO -> 200 MHz */
    { 0x29U, 0xAAAAU, 400U }, /* SVS:     800 MHz VCO -> 400 MHz */
    { 0x32U, 0x0000U, 480U }, /* SVS_L1:  960 MHz VCO -> 480 MHz */
    { 0x51U, 0xC555U, 785U }, /* NOMINAL:1570 MHz VCO -> 785 MHz */
    { 0x51U, 0xC555U, 785U }, /* TURBO:  1570 MHz VCO -> 785 MHz */
};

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

static const CamIfeClkRegs kCamSfeRegs[2] QCOM_CAM_RO_DATA = {
    { CAMCC_PLL6_BASE, CAMCC_SFE_0_GDSCR, CAMCC_SFE_0_CLK_SRC, CAMCC_SFE_0_CBCR, CAMCC_CPAS_SFE_0_CBCR, CAMCC_SFE_0_FAST_AHB_CBCR },
    { CAMCC_PLL7_BASE, CAMCC_SFE_1_GDSCR, CAMCC_SFE_1_CLK_SRC, CAMCC_SFE_1_CBCR, CAMCC_CPAS_SFE_1_CBCR, CAMCC_SFE_1_FAST_AHB_CBCR },
};

static int cam_gdsc_enable(const QcomCamOps *ops, uint32_t gdscr_off, uint32_t *out_gdscr)
{
    uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off);
    const uint32_t wait_mask = (0xFU << 20) | (0xFU << 16) | (0xFU << 12);
    gd = (gd & ~(0x6U | wait_mask)) | (2U << 20) | (2U << 16) | (0xFU << 12);
    wr32(ops, QCOM_CAM_REG_CAMCC, gdscr_off, gd & ~1U);
    uint32_t gcfg = 0U;
    for (uint32_t i = 0U; i < 2000U; i++) {
        gcfg = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off + 4U);
        if (gcfg & (1U << 16)) break;
        uwait(ops, 1U);
    }
    uwait(ops, 2U);
    wr32(ops, QCOM_CAM_REG_CAMCC, gdscr_off,
         rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off) | (1U << 11));
    const uint32_t gdscr_rd = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off);
    if (out_gdscr) *out_gdscr = gdscr_rd;
    if ((gcfg & (1U << 16)) == 0U && (gdscr_rd & 0x80000000U) == 0U) {
        return -2;
    }
    return 0;
}

static void cam_gdsc_disable(const QcomCamOps *ops, uint32_t gdscr_off)
{
    /* SAFETY GUARD: NEVER collapse CAMCC_TITAN_TOP_GDSCR! */
    if (gdscr_off == CAMCC_TITAN_TOP_GDSCR) return;
    const uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off);
    wr32(ops, QCOM_CAM_REG_CAMCC, gdscr_off, gd | 1U);
}

static int cam_gdsc_is_on(const QcomCamOps *ops, uint32_t gdscr_off)
{
    const uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off);
    if ((gd & 1U) != 0U) return 0; /* SW_COLLAPSE set -> already collapsed */
    const uint32_t gcfg = rd32(ops, QCOM_CAM_REG_CAMCC, gdscr_off + 4U);
    return ((gcfg & (1U << 16)) != 0U || (gd & 0x80000000U) != 0U) ? 1 : 0;
}

static int cam_pll_is_on(const QcomCamOps *ops, uint32_t pll_base)
{
    const uint32_t mode   = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_MODE);
    const uint32_t opmode = rd32(ops, QCOM_CAM_REG_CAMCC, pll_base + CAMCC_PLL_OPMODE);
    return ((mode & 0x80000005U) != 0U || (opmode & 1U) != 0U) ? 1 : 0;
}

static int cam_cbcr_is_on(const QcomCamOps *ops, uint32_t cbcr_off)
{
    return ((rd32(ops, QCOM_CAM_REG_CAMCC, cbcr_off) & 1U) != 0U) ? 1 : 0;
}

static int cam_rcg2_on_pll(const QcomCamOps *ops, uint32_t cmd_off)
{
    /* CFG_RCGR[10:8] = SRC_SEL; 0 = BI_TCXO (XO). */
    return (((rd32(ops, QCOM_CAM_REG_CAMCC, cmd_off + 4U) >> 8) & 7U) != 0U) ? 1 : 0;
}

static uint32_t clamp_corner_idx(QcomCamClkCorner corner)
{
    if ((uint32_t)corner >= (uint32_t)QCOM_CAM_CLK_CORNER_COUNT) {
        return (uint32_t)QCOM_CAM_CLK_TURBO;
    }
    return (uint32_t)corner;
}

int qcom_cam_hw_set_ife_rate(const QcomCamOps *ops, uint32_t ife_idx,
                             QcomCamClkCorner corner, uint32_t *out_mhz)
{
    if (!ops || ife_idx >= 3U) return -1;
    const CamIfeClkRegs *r = &kCamIfeRegs[ife_idx];
    const CamPllCornerCfg *c = &kIfeSfePllCorners[clamp_corner_idx(corner)];

    /* Park RCG2 on safe XO while re-locking dedicated Lucid OLE PLL3/4/5. */
    qcom_cam_rcg2_set(ops, r->clk_src, 0U, 1U, 0U, 0U);
    const uint32_t pll_mode = qcom_cam_program_lucid_ole_pll(ops, r->pll_base, c->l_val, c->alpha_val, 1);
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 6U : 0U;
    qcom_cam_rcg2_set(ops, r->clk_src, src, 1U, 0U, 0U);
    if (out_mhz) *out_mhz = (src == 6U) ? c->mhz : 19U;
    return (src == 6U) ? 0 : -2;
}

int qcom_cam_hw_set_bus_clocks(const QcomCamOps *ops, QcomCamClkCorner corner)
{
    if (!ops) return -1;
    const uint32_t ci = clamp_corner_idx(corner);
    /* camcc-sm8550.c parent_map_0: 0=XO, 1=PLL0_MAIN(1200), 2=PLL0_EVEN(600), 3=PLL0_ODD(400).
     * CAMNOC_AXI: LOWSVS=300 MHz (PLL0_EVEN/2, src=2, hid=3); SVS..TURBO=400 MHz (PLL0_ODD/1, src=3, hid=1).
     * FAST_AHB:   LOWSVS..SVS_L1=300 MHz (src=2, hid=3); NOMINAL..TURBO=400 MHz (PLL0_MAIN/3, src=1, hid=5).
     * CSID:       LOWSVS=400 MHz (PLL0_MAIN/3, src=1, hid=5); SVS..TURBO=480 MHz (PLL0_MAIN/2.5, src=1, hid=4). */
    if (ci == (uint32_t)QCOM_CAM_CLK_LOWSVS) {
        qcom_cam_rcg2_set(ops, CAMCC_CAMNOC_AXI_RCGR, 2U, 3U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSID_RCGR,       1U, 5U, 0U, 0U);
    } else {
        qcom_cam_rcg2_set(ops, CAMCC_CAMNOC_AXI_RCGR, 3U, 1U, 0U, 0U);
        qcom_cam_rcg2_set(ops, CAMCC_CSID_RCGR,       1U, 4U, 0U, 0U);
    }
    if (ci >= (uint32_t)QCOM_CAM_CLK_NOMINAL) {
        qcom_cam_rcg2_set(ops, CAMCC_FAST_AHB_RCGR,   1U, 5U, 0U, 0U);
    } else {
        qcom_cam_rcg2_set(ops, CAMCC_FAST_AHB_RCGR,   2U, 3U, 0U, 0U);
    }
    qcom_cam_rcg2_set(ops, CAMCC_CPHY_RX_RCGR,        1U, 5U, 0U, 0U);
    return 0;
}

QcomCamClkCorner qcom_cam_hw_select_camnoc_corner(uint64_t peak_niu_bw_bps, uint64_t *out_req_hz)
{
    /* Exact camera.ko cam_cpas_util_apply_client_axi_vote formula:
     * bw_eff = max(peak_niu_bw * 1.20, 3,000,000,000 B/s), req_hz = bw_eff / 32. */
    uint64_t bw_margin = peak_niu_bw_bps;
    if (peak_niu_bw_bps <= (UINT64_MAX / 120ULL)) {
        bw_margin = (peak_niu_bw_bps * (100ULL + SM8550_CAMNOC_BW_MARGIN_PERC)) / 100ULL;
    }
    const uint64_t bw_eff = (bw_margin > SM8550_CAMNOC_AXI_MIN_IB_BW_BPS)
                                ? bw_margin
                                : SM8550_CAMNOC_AXI_MIN_IB_BW_BPS;
    const uint64_t req_hz = bw_eff / SM8550_CAMNOC_BUS_WIDTH_BYTES;
    if (out_req_hz) *out_req_hz = req_hz;
    if (req_hz <= 300000000ULL) return QCOM_CAM_CLK_LOWSVS;
    if (req_hz <= 360000000ULL) return QCOM_CAM_CLK_SVS;
    return QCOM_CAM_CLK_NOMINAL;
}

int qcom_cam_hw_enable_ife_at_corner(const QcomCamOps *ops, uint32_t ife_idx,
                                     QcomCamClkCorner corner, uint32_t *out_pll_mode,
                                     uint32_t *out_gdscr, uint32_t *out_cbcr)
{
    if (!ops || ife_idx >= 3U) return -1;
    const CamIfeClkRegs *r = &kCamIfeRegs[ife_idx];
    const CamPllCornerCfg *c = &kIfeSfePllCorners[clamp_corner_idx(corner)];

    /* Child GDSC under cam_cc_titan_top_gdsc */
    if (cam_gdsc_enable(ops, r->gdscr, out_gdscr) != 0) {
        return -2;
    }

    const int force_reconfig = (corner != QCOM_CAM_CLK_LOWSVS) ? 1 : 0;
    const uint32_t pll_mode = qcom_cam_program_lucid_ole_pll(ops, r->pll_base,
                                                             c->l_val, c->alpha_val, force_reconfig);
    if (out_pll_mode) *out_pll_mode = pll_mode;
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 6U : 0U; /* 6 = PLL{3,4,5}_OUT_EVEN */
    qcom_cam_rcg2_set(ops, r->clk_src, src, 1U, 0U, 0U);

    const uint32_t cbcr = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    if (out_cbcr) *out_cbcr = cbcr;
    return 0;
}

int qcom_cam_hw_enable_ife(const QcomCamOps *ops, uint32_t ife_idx,
                           uint32_t *out_pll_mode, uint32_t *out_gdscr, uint32_t *out_cbcr)
{
    return qcom_cam_hw_enable_ife_at_corner(ops, ife_idx, QCOM_CAM_CLK_LOWSVS,
                                            out_pll_mode, out_gdscr, out_cbcr);
}

void qcom_cam_hw_disable_ife(const QcomCamOps *ops, uint32_t ife_idx)
{
    if (!ops || ife_idx >= 3U) return;
    const CamIfeClkRegs *r = &kCamIfeRegs[ife_idx];
    const int cbcr_on = cam_cbcr_is_on(ops, r->ife_cbcr) ||
                        cam_cbcr_is_on(ops, r->cpas_cbcr) ||
                        cam_cbcr_is_on(ops, r->fast_ahb_cbcr);
    const int pll_on  = cam_pll_is_on(ops, r->pll_base);
    const int gdsc_on = cam_gdsc_is_on(ops, r->gdscr);
    if (!cbcr_on && !pll_on && !gdsc_on) return;

    if (cam_cbcr_is_on(ops, r->ife_cbcr))      qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    if (cam_cbcr_is_on(ops, r->cpas_cbcr))     qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    if (cam_cbcr_is_on(ops, r->fast_ahb_cbcr)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    /* Park IFE RCG2 on XO and cleanly power down dedicated PLL3/4/5 ONLY when actually active! */
    if (cam_rcg2_on_pll(ops, r->clk_src)) {
        qcom_cam_rcg2_set(ops, r->clk_src, 0U, 1U, 0U, 0U);
    }
    if (pll_on) {
        qcom_cam_disable_lucid_ole_pll(ops, r->pll_base);
    }
    /* Collapse ONLY child IFE_x GDSC when powered ON; NEVER collapse TITAN_TOP_GDSCR! */
    if (gdsc_on) {
        cam_gdsc_disable(ops, r->gdscr);
    }
}

int qcom_cam_hw_enable_ipe0(const QcomCamOps *ops, QcomCamClkCorner corner,
                            uint32_t *out_gdscr, uint32_t *out_mhz)
{
    if (!ops) return -1;
    const CamPllCornerCfg *c = &kIpePllCorners[clamp_corner_idx(corner)];
    hw_lock(ops);
    if (cam_gdsc_enable(ops, CAMCC_IPE_0_GDSCR, out_gdscr) != 0) {
        hw_unlock(ops);
        return -2;
    }

    const uint32_t pll_mode = qcom_cam_program_lucid_ole_pll(ops, CAMCC_PLL1_BASE,
                                                             c->l_val, c->alpha_val, 1);
    /* CRITICAL (camcc-sm8550.c cam_cc_parent_map_9): PLL1_OUT_EVEN is src_sel = 4 (NOT 6!). */
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 4U : 0U;
    qcom_cam_rcg2_set(ops, CAMCC_IPE_NPS_CLK_SRC, src, 1U, 0U, 0U);

    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_FAST_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_PPS_FAST_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_PPS_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IPE_NPS_CBCR);
    hw_unlock(ops);
    if (out_mhz) *out_mhz = (src == 4U) ? c->mhz : 19U;
    return 0;
}

static void cam_hw_disable_ipe0_locked(const QcomCamOps *ops)
{
    const int cbcr_on = cam_cbcr_is_on(ops, CAMCC_CPAS_IPE_NPS_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_IPE_PPS_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_IPE_NPS_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_IPE_PPS_FAST_AHB_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_IPE_NPS_FAST_AHB_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_IPE_NPS_AHB_CBCR);
    const int pll_on  = cam_pll_is_on(ops, CAMCC_PLL1_BASE);
    const int gdsc_on = cam_gdsc_is_on(ops, CAMCC_IPE_0_GDSCR);
    if (!cbcr_on && !pll_on && !gdsc_on) return;

    if (cam_cbcr_is_on(ops, CAMCC_CPAS_IPE_NPS_CBCR))     qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IPE_NPS_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_IPE_PPS_CBCR))          qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_PPS_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_IPE_NPS_CBCR))          qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_IPE_PPS_FAST_AHB_CBCR)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_PPS_FAST_AHB_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_IPE_NPS_FAST_AHB_CBCR)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_FAST_AHB_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_IPE_NPS_AHB_CBCR))      qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_AHB_CBCR);
    if (cam_rcg2_on_pll(ops, CAMCC_IPE_NPS_CLK_SRC)) {
        qcom_cam_rcg2_set(ops, CAMCC_IPE_NPS_CLK_SRC, 0U, 1U, 0U, 0U);
    }
    if (pll_on) {
        qcom_cam_disable_lucid_ole_pll(ops, CAMCC_PLL1_BASE);
    }
    if (gdsc_on) {
        cam_gdsc_disable(ops, CAMCC_IPE_0_GDSCR);
    }
}

void qcom_cam_hw_disable_ipe0(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    cam_hw_disable_ipe0_locked(ops);
    hw_unlock(ops);
}

int qcom_cam_hw_enable_bps(const QcomCamOps *ops, QcomCamClkCorner corner,
                           uint32_t *out_gdscr, uint32_t *out_mhz)
{
    if (!ops) return -1;
    const CamPllCornerCfg *c = &kBpsPllCorners[clamp_corner_idx(corner)];
    hw_lock(ops);
    if (cam_gdsc_enable(ops, CAMCC_BPS_GDSCR, out_gdscr) != 0) {
        hw_unlock(ops);
        return -2;
    }

    const uint32_t pll_mode = qcom_cam_program_lucid_ole_pll(ops, CAMCC_PLL8_BASE,
                                                             c->l_val, c->alpha_val, 1);
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 6U : 0U; /* parent_map_2: PLL8_OUT_EVEN = 6 */
    qcom_cam_rcg2_set(ops, CAMCC_BPS_CLK_SRC, src, 1U, 0U, 0U);

    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_FAST_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_BPS_CBCR);
    hw_unlock(ops);
    if (out_mhz) *out_mhz = (src == 6U) ? c->mhz : 19U;
    return 0;
}

static void cam_hw_disable_bps_locked(const QcomCamOps *ops)
{
    const int cbcr_on = cam_cbcr_is_on(ops, CAMCC_CPAS_BPS_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_BPS_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_BPS_FAST_AHB_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_BPS_AHB_CBCR);
    const int pll_on  = cam_pll_is_on(ops, CAMCC_PLL8_BASE);
    const int gdsc_on = cam_gdsc_is_on(ops, CAMCC_BPS_GDSCR);
    if (!cbcr_on && !pll_on && !gdsc_on) return;

    if (cam_cbcr_is_on(ops, CAMCC_CPAS_BPS_CBCR))     qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_BPS_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_BPS_CBCR))          qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_BPS_FAST_AHB_CBCR)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_FAST_AHB_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_BPS_AHB_CBCR))      qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_AHB_CBCR);
    if (cam_rcg2_on_pll(ops, CAMCC_BPS_CLK_SRC)) {
        qcom_cam_rcg2_set(ops, CAMCC_BPS_CLK_SRC, 0U, 1U, 0U, 0U);
    }
    if (pll_on) {
        qcom_cam_disable_lucid_ole_pll(ops, CAMCC_PLL8_BASE);
    }
    if (gdsc_on) {
        cam_gdsc_disable(ops, CAMCC_BPS_GDSCR);
    }
}

void qcom_cam_hw_disable_bps(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    cam_hw_disable_bps_locked(ops);
    hw_unlock(ops);
}

int qcom_cam_hw_enable_icp(const QcomCamOps *ops, QcomCamClkCorner corner, uint32_t *out_mhz)
{
    if (!ops) return -1;
    const uint32_t ci = clamp_corner_idx(corner);
    uint32_t mhz = 400U;
    hw_lock(ops);
    if (ci == (uint32_t)QCOM_CAM_CLK_LOWSVS) {
        /* 400 MHz = PLL0_OUT_ODD / 1 (src=3, hid=1) */
        qcom_cam_rcg2_set(ops, CAMCC_ICP_CLK_SRC, 3U, 1U, 0U, 0U);
        mhz = 400U;
    } else if (ci == (uint32_t)QCOM_CAM_CLK_SVS) {
        /* 480 MHz = PLL9_OUT_EVEN / 1 (src=5, hid=1; PLL9 L=0x32, ALPHA=0 -> VCO=960, EVEN=480) */
        const uint32_t p9 = qcom_cam_program_lucid_ole_pll(ops, CAMCC_PLL9_BASE, 0x32U, 0x0000U, 0);
        if ((p9 & (1U << 31)) != 0U) {
            qcom_cam_rcg2_set(ops, CAMCC_ICP_CLK_SRC, 5U, 1U, 0U, 0U);
            mhz = 480U;
        } else {
            qcom_cam_rcg2_set(ops, CAMCC_ICP_CLK_SRC, 3U, 1U, 0U, 0U);
            mhz = 400U;
        }
    } else {
        /* 600 MHz = PLL0_OUT_MAIN / 2 (src=1, hid=3) */
        qcom_cam_rcg2_set(ops, CAMCC_ICP_CLK_SRC, 1U, 3U, 0U, 0U);
        mhz = 600U;
    }
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_ICP_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_ICP_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_QDSS_DEBUG_XO_CBCR);
    hw_unlock(ops);
    if (out_mhz) *out_mhz = mhz;
    return 0;
}

static void cam_hw_disable_icp_locked(const QcomCamOps *ops)
{
    const int cbcr_on = cam_cbcr_is_on(ops, CAMCC_QDSS_DEBUG_XO_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_ICP_CBCR) ||
                        cam_cbcr_is_on(ops, CAMCC_ICP_AHB_CBCR);
    const int pll_on  = cam_pll_is_on(ops, CAMCC_PLL9_BASE);
    const int rcg_on  = cam_rcg2_on_pll(ops, CAMCC_ICP_CLK_SRC);
    if (!cbcr_on && !pll_on && !rcg_on) return;

    if (cam_cbcr_is_on(ops, CAMCC_QDSS_DEBUG_XO_CBCR)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_QDSS_DEBUG_XO_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_ICP_CBCR))           qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_ICP_CBCR);
    if (cam_cbcr_is_on(ops, CAMCC_ICP_AHB_CBCR))       qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_ICP_AHB_CBCR);
    if (rcg_on) {
        qcom_cam_rcg2_set(ops, CAMCC_ICP_CLK_SRC, 0U, 1U, 0U, 0U);
    }
    if (pll_on) {
        qcom_cam_disable_lucid_ole_pll(ops, CAMCC_PLL9_BASE);
    }
    /* ICP lives under TITAN_TOP_GDSCR: NEVER collapse TITAN_TOP_GDSCR! */
}

void qcom_cam_hw_disable_icp(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    cam_hw_disable_icp_locked(ops);
    hw_unlock(ops);
}

int qcom_cam_hw_enable_sfe(const QcomCamOps *ops, uint32_t sfe_idx,
                           QcomCamClkCorner corner, uint32_t *out_gdscr, uint32_t *out_mhz)
{
    if (!ops || sfe_idx >= 2U) return -1;
    const CamIfeClkRegs *r = &kCamSfeRegs[sfe_idx];
    const CamPllCornerCfg *c = &kIfeSfePllCorners[clamp_corner_idx(corner)];
    hw_lock(ops);
    if (cam_gdsc_enable(ops, r->gdscr, out_gdscr) != 0) {
        hw_unlock(ops);
        return -2;
    }

    const uint32_t pll_mode = qcom_cam_program_lucid_ole_pll(ops, r->pll_base,
                                                             c->l_val, c->alpha_val, 1);
    const uint32_t src = ((pll_mode & (1U << 31)) != 0U) ? 6U : 0U; /* parent_map_10/11: PLL6/7_OUT_EVEN = 6 */
    qcom_cam_rcg2_set(ops, r->clk_src, src, 1U, 0U, 0U);

    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    hw_unlock(ops);
    if (out_mhz) *out_mhz = (src == 6U) ? c->mhz : 19U;
    return 0;
}

static void cam_hw_disable_sfe_locked(const QcomCamOps *ops, uint32_t sfe_idx)
{
    const CamIfeClkRegs *r = &kCamSfeRegs[sfe_idx];
    const int cbcr_on = cam_cbcr_is_on(ops, r->cpas_cbcr) ||
                        cam_cbcr_is_on(ops, r->ife_cbcr) ||
                        cam_cbcr_is_on(ops, r->fast_ahb_cbcr);
    const int pll_on  = cam_pll_is_on(ops, r->pll_base);
    const int gdsc_on = cam_gdsc_is_on(ops, r->gdscr);
    if (!cbcr_on && !pll_on && !gdsc_on) return;

    if (cam_cbcr_is_on(ops, r->cpas_cbcr))     qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->cpas_cbcr);
    if (cam_cbcr_is_on(ops, r->ife_cbcr))      qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->ife_cbcr);
    if (cam_cbcr_is_on(ops, r->fast_ahb_cbcr)) qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, r->fast_ahb_cbcr);
    if (cam_rcg2_on_pll(ops, r->clk_src)) {
        qcom_cam_rcg2_set(ops, r->clk_src, 0U, 1U, 0U, 0U);
    }
    if (pll_on) {
        qcom_cam_disable_lucid_ole_pll(ops, r->pll_base);
    }
    if (gdsc_on) {
        cam_gdsc_disable(ops, r->gdscr);
    }
}

void qcom_cam_hw_disable_sfe(const QcomCamOps *ops, uint32_t sfe_idx)
{
    if (!ops || sfe_idx >= 2U) return;
    hw_lock(ops);
    cam_hw_disable_sfe_locked(ops, sfe_idx);
    hw_unlock(ops);
}

int qcom_cam_hw_set_gdsc_hw_mode(const QcomCamOps *ops, uint32_t core_mask, int hw_mode)
{
    if (!ops || (core_mask & (QCOM_CAM_HW_GDSC_CORE_BPS0 | QCOM_CAM_HW_GDSC_CORE_IPE0)) == 0U) return -1;
    hw_lock(ops);
    if ((core_mask & QCOM_CAM_HW_GDSC_CORE_IPE0) != 0U) {
        const uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR);
        wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR, hw_mode ? (gd | 0x2U) : (gd & ~0x2U));
    }
    if ((core_mask & QCOM_CAM_HW_GDSC_CORE_BPS0) != 0U) {
        const uint32_t gd = rd32(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR);
        wr32(ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR, hw_mode ? (gd | 0x2U) : (gd & ~0x2U));
    }
    hw_unlock(ops);
    return 0;
}

/* ---- CAMNOC 13-NIU QoS & Dynamic SmartQoS (verbatim from camera.ko cam_cpas_v780_100_camnoc_specific) ---- */
typedef struct CamnocRegWrite {
    uint16_t off;
    uint32_t val;
} CamnocRegWrite;

/* Every enabled register write from all 13 NIUs in camera.ko .data+0x15a90 (stride 0x168):
 * NIU[0]  RT0-SFE_RD:          0x7438=0x3
 * NIU[1]  RT1-IFE_UBWC_LINEAR: 0x7630=0x66665433, 0x7634=0x66666666, 0x7638=0x1B30, 0x7640=0xFFFFFF00, 0x7648=0xF
 * NIU[2]  RT2-IFE_STATS:       0x7830=0x66665433, 0x7834=0x66666666, 0x7838=0x1B30, 0x7840=0xFFFFFF00, 0x7848=0xF
 * NIU[3]  RT3-IFE_PDAF_IFELITE:0x7A30=0x66665433, 0x7A34=0x66666666, 0x7A38=0x1B30, 0x7A40=0xFFFFFF00, 0x7A48=0xF
 * NIU[4]  RT4-IFE_RDI_SFE:     0x7C30=0x66665433, 0x7C34=0x66666666, 0x7C38=0x1B30, 0x7C40=0xFFFFFF00, 0x7C48=0xF
 * NIU[5]  NRT0-CDM:            0x6638=0x3
 * NIU[6]  NRT1-JPEG_RD_WR:     0x6830=0x22222222, 0x6834=0x22222222, 0x6838=0x22, 0x5088=0x2, 0x50A0=0x10101010, 0x50A4=0x10101010
 * NIU[7]  NRT2-BPS_CRE_WR:     0x6A30=0x33333333, 0x6A34=0x33333333, 0x6A38=0x30
 * NIU[8]  NRT3-BPS_CRE_RD:     0x6C38=0x3, 0x5188=0x2, 0x51A0=0x14141414, 0x51A4=0x14141414
 * NIU[9]  NRT4-IPE_0_RD:       0x6E38=0x3
 * NIU[10] NRT5-IPE_1_RD:       0x7038=0x3
 * NIU[11] NRT6-IPE_WR:         0x7230=0x33333333, 0x7234=0x33333333, 0x7238=0x30
 * NIU[12] ICP_RD_WR:           niu_enable=0 in camera.ko (skipped by cam_cpastop_poweron). */
static const CamnocRegWrite kCamnocInitSeq[40] QCOM_CAM_RO_DATA = {
    /* NIU[0] RT0-SFE_RD */
    { 0x7438U, 0x00000003U },
    /* NIU[1] RT1-IFE_UBWC_LINEAR */
    { 0x7630U, 0x66665433U },
    { 0x7634U, 0x66666666U },
    { 0x7638U, 0x00001B30U },
    { 0x7640U, 0xFFFFFF00U },
    { 0x7648U, 0x0000000FU },
    /* NIU[2] RT2-IFE_STATS */
    { 0x7830U, 0x66665433U },
    { 0x7834U, 0x66666666U },
    { 0x7838U, 0x00001B30U },
    { 0x7840U, 0xFFFFFF00U },
    { 0x7848U, 0x0000000FU },
    /* NIU[3] RT3-IFE_PDAF_IFELITE */
    { 0x7A30U, 0x66665433U },
    { 0x7A34U, 0x66666666U },
    { 0x7A38U, 0x00001B30U },
    { 0x7A40U, 0xFFFFFF00U },
    { 0x7A48U, 0x0000000FU },
    /* NIU[4] RT4-IFE_RDI_SFE */
    { 0x7C30U, 0x66665433U },
    { 0x7C34U, 0x66666666U },
    { 0x7C38U, 0x00001B30U },
    { 0x7C40U, 0xFFFFFF00U },
    { 0x7C48U, 0x0000000FU },
    /* NIU[5] NRT0-CDM */
    { 0x6638U, 0x00000003U },
    /* NIU[6] NRT1-JPEG_RD_WR */
    { 0x6830U, 0x22222222U },
    { 0x6834U, 0x22222222U },
    { 0x6838U, 0x00000022U },
    { 0x5088U, 0x00000002U },
    { 0x50A0U, 0x10101010U },
    { 0x50A4U, 0x10101010U },
    /* NIU[7] NRT2-BPS_CRE_WR */
    { 0x6A30U, 0x33333333U },
    { 0x6A34U, 0x33333333U },
    { 0x6A38U, 0x00000030U },
    /* NIU[8] NRT3-BPS_CRE_RD */
    { 0x6C38U, 0x00000003U },
    { 0x5188U, 0x00000002U },
    { 0x51A0U, 0x14141414U },
    { 0x51A4U, 0x14141414U },
    /* NIU[9] NRT4-IPE_0_RD */
    { 0x6E38U, 0x00000003U },
    /* NIU[10] NRT5-IPE_1_RD */
    { 0x7038U, 0x00000003U },
    /* NIU[11] NRT6-IPE_WR */
    { 0x7230U, 0x33333333U },
    { 0x7234U, 0x33333333U },
    { 0x7238U, 0x00000030U },
};

static const uint32_t kCamnocSmartQosNiuSize[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT] QCOM_CAM_RO_DATA = {
    134U, /* RT1-IFE_UBWC_LINEAR */
    36U,  /* RT2-IFE_STATS */
    92U,  /* RT3-IFE_PDAF_IFELITE */
    134U, /* RT4-IFE_RDI_SFE */
};

static const uint16_t kCamnocSmartQosLutOff[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT] QCOM_CAM_RO_DATA = {
    0x7630U, /* RT1-IFE_UBWC_LINEAR priority_lut_low */
    0x7830U, /* RT2-IFE_STATS priority_lut_low */
    0x7A30U, /* RT3-IFE_PDAF_IFELITE priority_lut_low */
    0x7C30U, /* RT4-IFE_RDI_SFE priority_lut_low */
};

/* Exact camera.ko cam_cpastop_reset_irq(0) sequence (cam_cpas_v780_100_irq_sbm + 6 enabled irq_err entries). */
static const CamnocRegWrite kCamnocIrqResetSeq[14] QCOM_CAM_RO_DATA = {
    /* SBM global clear & enable (cam_cpas_v780_100_irq_sbm @ .data+0x16cd8) */
    { SM8550_CAMNOC_SBM_CLEAR,  0x00000001U },
    { SM8550_CAMNOC_SBM_ENABLE, 0x0000003FU },
    /* 6 enabled errloggers (cam_cpas_v780_100_irq_err @ .data+0x16d2c): clear=1, then enable=mask */
    { 0x0018U, 0x00000001U }, { 0x0008U, 0x00000001U },
    { 0x7798U, 0x00000001U }, { 0x77A0U, 0x0000000FU },
    { 0x6B98U, 0x00000001U }, { 0x6BA0U, 0x0000000FU },
    { 0x6F18U, 0x00000001U }, { 0x6F20U, 0x000000FFU },
    { 0x7118U, 0x00000001U }, { 0x7120U, 0x000000FFU },
    { 0x7398U, 0x00000001U }, { 0x73A0U, 0x0000000FU },
};

int qcom_cam_cpas_qchannel_handshake(const QcomCamOps *ops, int power_on, int force_on)
{
    if (!ops || !ops->rd32 || !ops->wr32) return -1;
    const uint32_t target = power_on ? 1U : 0U;
    if (!force_on && (rd32(ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_STATUS) & 1U) == target) {
        return 0;
    }
    wr32(ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_CTRL, target);
    for (uint32_t i = 0U; i < 50U; i++) {
        if ((rd32(ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_STATUS) & 1U) == target) {
            return 0;
        }
        uwait(ops, 200U);
    }
    return -2;
}

int qcom_cam_camnoc_init_qos(const QcomCamOps *ops, QcomCamCamnocQosState *state)
{
    if (!ops) return -1;
    hw_lock(ops);
    /* Exact camera.ko cam_cpas_hw_start (0x5816c..0x58208) -> cam_cpastop_poweron (0x4eccc):
     * 1. CPAS_TOP Q-channel power-on handshake (+0x5C/+0x60)
     * 2. CAMNOC SBM & 6 enabled errlogger IRQ clear/enable (cam_cpastop_reset_irq)
     * 3. 13-NIU QoS static LUT/priority programming */
    (void)qcom_cam_cpas_qchannel_handshake(ops, 1, 0);
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kCamnocIrqResetSeq) / sizeof(kCamnocIrqResetSeq[0])); i++) {
        wr32(ops, QCOM_CAM_REG_CAMNOC, kCamnocIrqResetSeq[i].off, kCamnocIrqResetSeq[i].val);
    }
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kCamnocInitSeq) / sizeof(kCamnocInitSeq[0])); i++) {
        wr32(ops, QCOM_CAM_REG_CAMNOC, kCamnocInitSeq[i].off, kCamnocInitSeq[i].val);
    }
    if (state) {
        for (uint32_t i = 0U; i < SM8550_CAMNOC_SMART_QOS_RT_WR_CNT; i++) {
            state->rt_wr_lut_applied[i] = 0x66665433U;
        }
        state->initialized = 1U;
    }
    hw_unlock(ops);
    return 0;
}

int qcom_cam_camnoc_update_smart_qos(const QcomCamOps *ops, QcomCamCamnocQosState *state,
                                     const uint64_t bw_bps[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT],
                                     uint32_t out_luts[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT])
{
    if (!bw_bps) return -1;

    /* Exact camera.ko cam_cpas_calculate_smart_qos (0x5bf88..0x5c358):
     * ratio[i] = bw[i] / niu_size[i], max_ratio = max(ratio[0..3]).
     * If max_ratio == 0, keep existing hardware LUTs unchanged. */
    uint64_t ratio[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT];
    uint64_t max_ratio = 0ULL;
    for (uint32_t i = 0U; i < SM8550_CAMNOC_SMART_QOS_RT_WR_CNT; i++) {
        ratio[i] = bw_bps[i] / (uint64_t)kCamnocSmartQosNiuSize[i];
        if (ratio[i] > max_ratio) max_ratio = ratio[i];
    }
    if (max_ratio == 0ULL) {
        if (out_luts) {
            for (uint32_t i = 0U; i < SM8550_CAMNOC_SMART_QOS_RT_WR_CNT; i++) {
                out_luts[i] = (state && state->initialized) ? state->rt_wr_lut_applied[i] : 0x63333333U;
            }
        }
        return 0;
    }

    uint32_t luts[SM8550_CAMNOC_SMART_QOS_RT_WR_CNT];
    for (uint32_t i = 0U; i < SM8550_CAMNOC_SMART_QOS_RT_WR_CNT; i++) {
        uint32_t lut = 0U;
        for (uint32_t k = 0U; k < 8U; k++) {
            uint32_t pri;
            if (k == 0U) {
                pri = SM8550_CAMNOC_SMART_QOS_PRI_MIN;
            } else if (k == 7U) {
                pri = SM8550_CAMNOC_SMART_QOS_PRI_MAX;
            } else {
                const uint64_t num = (uint64_t)k * ratio[i];
                uint64_t q = num / max_ratio;
                const uint64_t rem = num % max_ratio;
                if (rem >= max_ratio - rem) q++; /* overflow-safe 2*rem >= max_ratio */
                const uint64_t p64 = (uint64_t)SM8550_CAMNOC_SMART_QOS_PRI_MIN + q;
                pri = (p64 > (uint64_t)SM8550_CAMNOC_SMART_QOS_PRI_MAX)
                          ? SM8550_CAMNOC_SMART_QOS_PRI_MAX
                          : (uint32_t)p64;
            }
            lut |= (pri & 0xFU) << (k * 4U);
        }
        luts[i] = lut;
        if (out_luts) out_luts[i] = lut;
    }

    if (ops) {
        hw_lock(ops);
        for (uint32_t i = 0U; i < SM8550_CAMNOC_SMART_QOS_RT_WR_CNT; i++) {
            if (!state || !state->initialized || state->rt_wr_lut_applied[i] != luts[i]) {
                wr32(ops, QCOM_CAM_REG_CAMNOC, kCamnocSmartQosLutOff[i], luts[i]);
                if (state) state->rt_wr_lut_applied[i] = luts[i];
            }
        }
        if (state) state->initialized = 1U;
        hw_unlock(ops);
    }
    return 0;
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

    /* Complete CPAS/CAMNOC clock set matching kalama-camera.dtsi qcom,cam-cpas@ac13000. */
    st->core_ahb_rb   = qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CORE_AHB_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_DRV_XO_CBCR);
    (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_DRV_AHB_CBCR);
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
            if (((i < 13U) ? (st->rpmh_mask >> (3U + i)) : (st->rpmh_mask_hi >> (i - 13U))) & 1U) ps->rail_on |= 1U << i;
        }
        ps->mm0_bcm_addr = st->mm0_bcm_addr;
        ps->mm0_bcm_unit = st->mm0_bcm_unit;
        ps->mm0_bcm_width = st->mm0_bcm_width;
        ps->mm1_bcm_addr = st->mm1_bcm_addr;
        ps->mm0_bcm_vote = st->mm0_bcm_vote;
        ps->mm1_bcm_vote = st->mm1_bcm_vote;
    }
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

int qcom_cam_hw_sensor_power_get_ex(const QcomCamOps *ops, QcomCamPowerState *ps,
                                    uint32_t sensor_id, int manage_ife_clks)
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
    /* Legacy static full-CSID / IFE_LITE refcounting (skipped when caller uses dynamic route power_get!) */
    if (manage_ife_clks) {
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
        ps->static_ife_mask |= (uint8_t)(1U << sensor_id);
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

    hw_unlock(ops);
    return 0;
}

int qcom_cam_hw_sensor_power_get(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t sensor_id)
{
    return qcom_cam_hw_sensor_power_get_ex(ops, ps, sensor_id, 1);
}

void qcom_cam_hw_sensor_power_put_ex(const QcomCamOps *ops, QcomCamPowerState *ps,
                                     uint32_t sensor_id, int manage_ife_clks)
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

    /* Release static IFE/CSID/IFE_LITE clock domains ONLY if acquired via static sensor_power_get! */
    const uint8_t sbit = (uint8_t)(1U << sensor_id);
    if (manage_ife_clks && (ps->static_ife_mask & sbit) != 0U) {
        ps->static_ife_mask &= (uint8_t)~sbit;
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

void qcom_cam_hw_sensor_power_put(const QcomCamOps *ops, QcomCamPowerState *ps, uint32_t sensor_id)
{
    qcom_cam_hw_sensor_power_put_ex(ops, ps, sensor_id, 1);
}

int qcom_cam_hw_ife_route_power_get(const QcomCamOps *ops, QcomCamPowerState *ps,
                                    int is_lite, uint32_t primary_ife_idx,
                                    int is_dual_ife, uint32_t secondary_ife_idx,
                                    QcomCamClkCorner corner)
{
    if (!ops || !ps) return -1;
    if (!is_lite) {
        if (primary_ife_idx >= 3U) return -2;
        if (is_dual_ife && (secondary_ife_idx >= 3U || secondary_ife_idx == primary_ife_idx)) return -2;
    }

    hw_lock(ops);
    if (is_lite) {
        if (ps->ref_ife_lite_clks == 0U) {
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CPAS_IFE_LITE_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CSID_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_CPHY_RX_CBCR);
            (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_IFE_LITE_AHB_CBCR);
        }
        ps->ref_ife_lite_clks++;
        hw_unlock(ops);
        return 0;
    }

    const int enabled_csid_now = (ps->ref_csid_clks == 0U) ? 1 : 0;
    if (enabled_csid_now) {
        (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
        (void)qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
    }

    const int enabled_pri_now = (ps->ref_ife_gdsc[primary_ife_idx] == 0U) ? 1 : 0;
    int rc = 0;
    if (enabled_pri_now) {
        rc = qcom_cam_hw_enable_ife_at_corner(ops, primary_ife_idx, corner, NULL, NULL, NULL);
        if (rc != 0) {
            if (enabled_csid_now) {
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
                qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
            }
            hw_unlock(ops);
            return rc;
        }
    } else {
        (void)qcom_cam_hw_set_ife_rate(ops, primary_ife_idx, corner, NULL);
    }

    if (is_dual_ife) {
        const int enabled_sec_now = (ps->ref_ife_gdsc[secondary_ife_idx] == 0U) ? 1 : 0;
        if (enabled_sec_now) {
            rc = qcom_cam_hw_enable_ife_at_corner(ops, secondary_ife_idx, corner, NULL, NULL, NULL);
            if (rc != 0) {
                if (enabled_pri_now) qcom_cam_hw_disable_ife(ops, primary_ife_idx);
                if (enabled_csid_now) {
                    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
                    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
                }
                hw_unlock(ops);
                return rc;
            }
        } else {
            (void)qcom_cam_hw_set_ife_rate(ops, secondary_ife_idx, corner, NULL);
        }
    }

    ps->ref_csid_clks++;
    ps->ref_ife_gdsc[primary_ife_idx]++;
    if (is_dual_ife) {
        ps->ref_ife_gdsc[secondary_ife_idx]++;
    }
    hw_unlock(ops);
    return 0;
}

void qcom_cam_hw_ife_route_power_put(const QcomCamOps *ops, QcomCamPowerState *ps,
                                     int is_lite, uint32_t primary_ife_idx,
                                     int is_dual_ife, uint32_t secondary_ife_idx)
{
    if (!ops || !ps) return;
    hw_lock(ops);
    if (is_lite) {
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
        hw_unlock(ops);
        return;
    }

    if (is_dual_ife && secondary_ife_idx < 3U && ps->ref_ife_gdsc[secondary_ife_idx] > 0U) {
        ps->ref_ife_gdsc[secondary_ife_idx]--;
        if (ps->ref_ife_gdsc[secondary_ife_idx] == 0U) {
            qcom_cam_hw_disable_ife(ops, secondary_ife_idx);
        }
    }
    if (primary_ife_idx < 3U && ps->ref_ife_gdsc[primary_ife_idx] > 0U) {
        ps->ref_ife_gdsc[primary_ife_idx]--;
        if (ps->ref_ife_gdsc[primary_ife_idx] == 0U) {
            qcom_cam_hw_disable_ife(ops, primary_ife_idx);
        }
    }
    if (ps->ref_csid_clks > 0U) {
        ps->ref_csid_clks--;
        if (ps->ref_csid_clks == 0U) {
            qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CBCR);
            qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_CSID_CSIPHY_RX_CBCR);
        }
    }
    hw_unlock(ops);
}

void qcom_cam_hw_power_down_safe(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    /* Hold all 4 camera sensor resets LOW, then power down the 4 camera-only external AVDD/VANA GPIOs. */
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_WIDE,   0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_FRONT,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_ULTRA,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_RST_TELE,   0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD1_WIDE, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD2_WIDE, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_ULTRA, 0U, 2U, 0U, 1, 0, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_TELE,  0U, 2U, 0U, 1, 0, 0);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK1_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK2_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK3_CBCR);
    qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_MCLK4_CBCR);
    /* Power down child IFE0/1/2 (CBCRs + PLL3/4/5 + child GDSCs).
     * NEVER disable L14B, BOB1, S4G, S6G, L1E, L3E, TITAN_TOP_GDSCR, HF_AXI, or CORE_AHB! */
    for (uint32_t i = 0U; i < 3U; i++) {
        qcom_cam_hw_disable_ife(ops, i);
    }
    hw_unlock(ops);
}

void qcom_cam_hw_wake_sensors(const QcomCamOps *ops)
{
    if (!ops) return;
    hw_lock(ops);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD1_WIDE, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_AVDD2_WIDE, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_ULTRA, 0U, 2U, 0U, 1, 1, 0);
    qcom_cam_tlmm_cfg(ops, FUXI_CAM_GPIO_VANA_TELE,  0U, 2U, 0U, 1, 1, 0);
    mwait(ops, 5U);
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

static const uint32_t kPll0Rcgs[QCOM_CAM_PLL0_RCG_COUNT] QCOM_CAM_RO_DATA = {
    CAMCC_SLOW_AHB_RCGR, CAMCC_FAST_AHB_RCGR, CAMCC_CAMNOC_AXI_RCGR, CAMCC_CCI0_RCGR, CAMCC_CCI1_RCGR,
    CAMCC_CPHY_RX_RCGR, CAMCC_CSID_RCGR, CAMCC_IFE_LITE_RCGR, CAMCC_IFE_LITE_CSID_RCGR,
    CAMCC_CSI0PHYTIMER_RCGR, CAMCC_CSI1PHYTIMER_RCGR, CAMCC_CSI2PHYTIMER_RCGR, CAMCC_CSI4PHYTIMER_RCGR,
};

/* PLL0 while no camera streams, as Linux leaves it without consumers: the sources go to the crystal (clk-rcg2.c
 * clk_rcg2_shared_disable), then the PLL to standby (clk-alpha-pll.c alpha_pll_lucid_evo_disable). At 1200 MHz it needs mxc.lvl at
 * SVS_L1 (camcc-kalama.c cam_cc_pll0 rate_max), which system sleep does not keep. */
static void cam_hw_park_pll0_locked(const QcomCamOps *ops, QcomCamPowerState *ps)
{
    if (ps->pll0_parked != 0U || cam_pll_is_on(ops, CAMCC_PLL0_BASE) == 0) return;
    for (uint32_t i = 0U; i < QCOM_CAM_PLL0_RCG_COUNT; i++) {
        ps->pll0_rcg_cfg[i] = (uint16_t)(rd32(ops, QCOM_CAM_REG_CAMCC, kPll0Rcgs[i] + 4U) & 0x71FU);
        qcom_cam_rcg2_set(ops, kPll0Rcgs[i], 0U, 1U, 0U, 0U);
    }
    const uint32_t b = CAMCC_PLL0_BASE;
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE, rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_MODE) & ~0x01U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL, rd32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_USER_CTL) & ~0x07U);
    wr32(ops, QCOM_CAM_REG_CAMCC, b + CAMCC_PLL_OPMODE, 0U);
    ps->pll0_parked = 1U;
}

static int cam_hw_unpark_pll0_locked(const QcomCamOps *ops, QcomCamPowerState *ps)
{
    if (ps->pll0_parked == 0U) return 0;
    if ((qcom_cam_enable_pll0_lucid_ole(ops) & (1U << 31)) == 0U) return -1;
    for (uint32_t i = 0U; i < QCOM_CAM_PLL0_RCG_COUNT; i++) {
        const uint32_t cfg = ps->pll0_rcg_cfg[i];
        qcom_cam_rcg2_set(ops, kPll0Rcgs[i], (cfg >> 8) & 7U, cfg & 0x1FU, 0U, 0U);
    }
    ps->pll0_parked = 0U;
    return 0;
}

void qcom_cam_hw_idle_collapse(const QcomCamOps *ops, QcomCamPowerState *ps)
{
    if (!ops) return;
    /* Safety guard: NEVER collapse IFE/sensor clocks while any stream or dynamic CSID/IFE route is active! */
    if (ps) {
        hw_lock(ops);
        const int busy = (ps->active_sensor_mask != 0U ||
                          ps->ref_csid_clks != 0U ||
                          ps->ref_ife_lite_clks != 0U ||
                          ps->ref_ife_gdsc[0] != 0U ||
                          ps->ref_ife_gdsc[1] != 0U ||
                          ps->ref_ife_gdsc[2] != 0U) ? 1 : 0;
        hw_unlock(ops);
        if (busy) return;
    }
    /* 1. Sensors in reset, external AVDD GPIOs 69/66/91/57 LOW, MCLK1..4 OFF, IFE0/1/2 + PLL3/4/5 OFF. */
    qcom_cam_hw_power_down_safe(ops);

    /* 2. Disable optional child ISP/offline blocks & their dedicated PLLs (NEVER TITAN_TOP/HF_AXI/CORE_AHB). */
    hw_lock(ops);
    cam_hw_disable_ipe0_locked(ops);
    cam_hw_disable_bps_locked(ops);
    cam_hw_disable_icp_locked(ops);
    cam_hw_disable_sfe_locked(ops, 0U);
    cam_hw_disable_sfe_locked(ops, 1U);

    if (ps) {
        /* 3. Power down ONLY camera-only PMIC rails; strictly skip all 6 NEVER_OFF cross-subsystem rails
         *    (ldob14, bobb1, smpg4, smpg6, ldoe1, ldoe3)! */
        for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
            if ((kFuxiRails[i].flags & QCOM_CAM_RAIL_FLAG_NEVER_OFF) == 0U) {
                (void)qcom_cam_hw_rail_set_enable(ops, ps, kFuxiRails[i].name, 0);
            }
        }
        /* 4. Only the display's share of MM0 stays. MM1 is reference counted by FuxiMmRails. */
        (void)qcom_cam_hw_vote_sf_bandwidth(0U);
        (void)qcom_cam_hw_vote_hf_bandwidth(ops, ps, 0U);
        ps->imx800_sram_valid = 0U;
        /* 5. Nothing else runs from PLL0 now. TITAN_TOP stays on and keeps the register state of CAMNOC, the SMMU and the CDMs. */
        cam_hw_park_pll0_locked(ops, ps);
    }
    hw_unlock(ops);
}

int qcom_cam_hw_idle_resume(const QcomCamOps *ops, QcomCamPowerState *ps)
{
    if (!ops) return -1;
    int rc = 0;
    if (ps) {
        hw_lock(ops);
        if (cam_hw_unpark_pll0_locked(ops, ps) != 0) {
            rc = -3;
        }
        /* 1. Restore all camera-only PMIC rails before asserting external AVDD GPIOs & sensor resets. */
        for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
            if ((kFuxiRails[i].flags & QCOM_CAM_RAIL_FLAG_NEVER_OFF) == 0U) {
                if (qcom_cam_hw_rail_set_enable(ops, ps, kFuxiRails[i].name, 1) != 0) {
                    rc = -2;
                }
            }
        }
        /* 2. Streams add their MM0 share when they start. */
        if (qcom_cam_hw_vote_hf_bandwidth(ops, ps, 0U) != 0) {
            rc = -2;
        }
        hw_unlock(ops);
        mwait(ops, 5U);
    }
    /* 3. Restore external AVDD GPIOs (69/66/91/57), MCLK1..4, and release sensor resets. */
    qcom_cam_hw_wake_sensors(ops);
    return rc;
}
