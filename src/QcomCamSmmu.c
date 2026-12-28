/*
 * QcomCamSmmu.c - Self-contained SM8550 Titan 780 4-CB Stage-1 AArch64 4 KiB SMMUv2 driver.
 */
#include "QcomCamSmmu.h"

typedef struct CamSmmuSidSpec {
    uint16_t sid;
    uint8_t  cb_id;
    uint8_t  pad;
} CamSmmuSidSpec;

/* All 9 exact unmasked non-secure SM8550 CAMSS SIDs (kalama-camera.dtsi:1237-1359). */
static const CamSmmuSidSpec kCamSmmuSids[QCOM_CAM_SMMU_SID_COUNT] QCOM_CAM_RO_DATA = {
    { QCOM_CAM_SMMU_SID_IFE0,     (uint8_t)QCOM_CAM_SMMU_CB_IFE,  0U },
    { QCOM_CAM_SMMU_SID_IFE1,     (uint8_t)QCOM_CAM_SMMU_CB_IFE,  0U },
    { QCOM_CAM_SMMU_SID_ICP0,     (uint8_t)QCOM_CAM_SMMU_CB_ICP,  0U },
    { QCOM_CAM_SMMU_SID_ICP_QDSS, (uint8_t)QCOM_CAM_SMMU_CB_ICP,  0U },
    { QCOM_CAM_SMMU_SID_ICP1,     (uint8_t)QCOM_CAM_SMMU_CB_ICP,  0U },
    { QCOM_CAM_SMMU_SID_ICP2,     (uint8_t)QCOM_CAM_SMMU_CB_ICP,  0U },
    { QCOM_CAM_SMMU_SID_ICP3,     (uint8_t)QCOM_CAM_SMMU_CB_ICP,  0U },
    { QCOM_CAM_SMMU_SID_CDM,      (uint8_t)QCOM_CAM_SMMU_CB_CDM,  0U },
    { QCOM_CAM_SMMU_SID_JPEG,     (uint8_t)QCOM_CAM_SMMU_CB_JPEG, 0U },
};

/* Match Linux arm-smmu-v2 on SM8550 apps_smmu: all 4 CAMSS Stage-1 CBs use 36-bit IAS
 * (T0SZ=28, 3-level L1->L2->L3); 32-bit CDM/JPEG IOVA bounds are enforced by IOVA pools. */
static const uint8_t kCamSmmuCbInputBits[QCOM_CAM_SMMU_CB_COUNT] QCOM_CAM_RO_DATA = {
    36U, /* CB_IFE:  T0SZ=28 */
    36U, /* CB_ICP:  T0SZ=28 */
    36U, /* CB_CDM:  T0SZ=28 */
    36U, /* CB_JPEG: T0SZ=28 */
};

static const uint8_t kSmmuAddrBits[6] QCOM_CAM_RO_DATA = {
    32U, 36U, 40U, 42U, 44U, 48U
};

static inline uint32_t smmu_rd32(const QcomCamOps *ops, uint32_t off)
{
    return ops->rd32(ops->ctx, QCOM_CAM_REG_APPS_SMMU, off);
}

static inline void smmu_wr32(const QcomCamOps *ops, uint32_t off, uint32_t val)
{
    ops->wr32(ops->ctx, QCOM_CAM_REG_APPS_SMMU, off, val);
}

static inline uint64_t smmu_rd64(const QcomCamOps *ops, uint32_t off)
{
    const uint64_t lo = (uint64_t)smmu_rd32(ops, off);
    const uint64_t hi = (uint64_t)smmu_rd32(ops, off + 4U);
    return lo | (hi << 32);
}

static inline void smmu_wr64(const QcomCamOps *ops, uint32_t off, uint64_t val)
{
    smmu_wr32(ops, off, (uint32_t)(val & 0xFFFFFFFFULL));
    smmu_wr32(ops, off + 4U, (uint32_t)(val >> 32));
}

static inline void smmu_udelay(const QcomCamOps *ops, uint32_t us)
{
    if (ops->udelay) ops->udelay(ops->ctx, us);
}

static int smmu_lock(const QcomCamOps *ops)
{
    if (ops->smmu_lock) return ops->smmu_lock(ops->ctx) ? 1 : 0;
    return 1;
}

static void smmu_unlock(const QcomCamOps *ops)
{
    if (ops->smmu_unlock) ops->smmu_unlock(ops->ctx);
}

static void zero_bytes(void *p, size_t n)
{
    uint8_t *b = (uint8_t *)p;
    for (size_t i = 0U; i < n; i++) b[i] = 0U;
}

/* ---- O(1) Page-Table PA -> VA Tracker (Zero-malloc, Canonical ARMv8 PTEs) ---- */
static uint32_t pt_hash_idx(uint64_t pa)
{
    const uint64_t pfn = pa >> 12;
    return (uint32_t)((pfn * 2654435761ULL) & (uint64_t)(QCOM_CAM_SMMU_PT_HASH_SIZE - 1U));
}

static int pt_track_insert(QcomCamSmmuDomain *dom, void *va, uint64_t pa)
{
    if (dom->pt_count >= QCOM_CAM_SMMU_MAX_PT_PAGES) return QCOM_CAM_SMMU_ERR_NOMEM;
    const uint16_t idx = dom->pt_count++;
    dom->pt_pages[idx].va = va;
    dom->pt_pages[idx].pa = pa;
    uint32_t slot = pt_hash_idx(pa);
    for (uint32_t probe = 0U; probe < QCOM_CAM_SMMU_PT_HASH_SIZE; probe++) {
        if (dom->pt_hash[slot] == 0U) {
            dom->pt_hash[slot] = (uint16_t)(idx + 1U);
            return QCOM_CAM_SMMU_OK;
        }
        slot = (slot + 1U) & (QCOM_CAM_SMMU_PT_HASH_SIZE - 1U);
    }
    return QCOM_CAM_SMMU_ERR_NOMEM;
}

static uint64_t *pt_track_lookup(const QcomCamSmmuDomain *dom, uint64_t pa)
{
    uint32_t slot = pt_hash_idx(pa);
    for (uint32_t probe = 0U; probe < QCOM_CAM_SMMU_PT_HASH_SIZE; probe++) {
        const uint16_t h = dom->pt_hash[slot];
        if (h == 0U) return NULL;
        const QcomCamSmmuPtPage *p = &dom->pt_pages[h - 1U];
        if (p->pa == pa) return (uint64_t *)p->va;
        slot = (slot + 1U) & (QCOM_CAM_SMMU_PT_HASH_SIZE - 1U);
    }
    return NULL;
}

static void pt_clean_page(const QcomCamSmmu *smmu, QcomCamSmmuDomain *dom, void *va, uint64_t pa)
{
    smmu->mem->clean_pt_page(smmu->mem->ctx, va, pa, (size_t)QCOM_CAM_SMMU_PAGE_SIZE);
    dom->clean_ops++;
}

static int pt_alloc_table_page(const QcomCamSmmu *smmu, QcomCamSmmuDomain *dom,
                               uint64_t **out_va, uint64_t *out_pa)
{
    if (dom->pt_count >= QCOM_CAM_SMMU_MAX_PT_PAGES) return QCOM_CAM_SMMU_ERR_NOMEM;
    void *va = NULL;
    uint64_t pa = 0ULL;
    if (smmu->mem->alloc_pt_page(smmu->mem->ctx, &va, &pa) != 0 || !va) {
        return QCOM_CAM_SMMU_ERR_NOMEM;
    }
    const uint64_t pa_limit = (smmu->oas_bits >= 64U) ? UINT64_MAX : (1ULL << smmu->oas_bits);
    if ((pa & QCOM_CAM_SMMU_PAGE_MASK) != 0ULL || pa >= pa_limit ||
        QCOM_CAM_SMMU_PAGE_SIZE > pa_limit - pa) {
        smmu->mem->free_pt_page(smmu->mem->ctx, va, pa);
        return QCOM_CAM_SMMU_ERR_RANGE;
    }
    zero_bytes(va, (size_t)QCOM_CAM_SMMU_PAGE_SIZE);
    pt_clean_page(smmu, dom, va, pa);
    if (pt_track_insert(dom, va, pa) != QCOM_CAM_SMMU_OK) {
        smmu->mem->free_pt_page(smmu->mem->ctx, va, pa);
        return QCOM_CAM_SMMU_ERR_NOMEM;
    }
    *out_va = (uint64_t *)va;
    *out_pa = pa;
    return QCOM_CAM_SMMU_OK;
}

/* ---- TLBSYNC Poll Helper ---- */
static int cb_tlbsync(const QcomCamOps *ops, QcomCamSmmuDomain *dom)
{
    smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBSYNC, 0U);
    dom->tlbsync_ops++;
    for (uint32_t i = 0U; i < 2000U; i++) {
        if ((smmu_rd32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBSTATUS) & 1U) == 0U) {
            return QCOM_CAM_SMMU_OK;
        }
        smmu_udelay(ops, 1U);
    }
    return QCOM_CAM_SMMU_ERR_TLBSYNC;
}

/* ---- Interval IOVA Pool Allocator ---- */
static void iova_pool_init(QcomCamSmmuIovaPool *pool, uint64_t base, uint64_t size, uint64_t min_gran)
{
    zero_bytes(pool, sizeof(*pool));
    pool->base = base;
    pool->size = size;
    pool->min_granularity = (min_gran >= QCOM_CAM_SMMU_PAGE_SIZE) ? min_gran : QCOM_CAM_SMMU_PAGE_SIZE;
    pool->free_count = 1U;
    pool->free_list[0].start = base;
    pool->free_list[0].len   = size;
}

static uint64_t align_up_u64(uint64_t val, uint64_t align)
{
    const uint64_t rem = val % align;
    if (rem == 0ULL) return val;
    if (val > UINT64_MAX - (align - rem)) return 0ULL;
    return val + (align - rem);
}

static int iova_pool_alloc(QcomCamSmmuIovaPool *pool, uint64_t bytes, uint64_t align, uint64_t *out_iova)
{
    if (!pool || !out_iova || bytes == 0ULL) return QCOM_CAM_SMMU_ERR_ARG;
    uint64_t eff_align = (align > pool->min_granularity) ? align : pool->min_granularity;
    if ((eff_align & (eff_align - 1ULL)) != 0ULL) return QCOM_CAM_SMMU_ERR_ARG;
    const uint64_t req_len = align_up_u64(bytes, pool->min_granularity);
    if (req_len == 0ULL) return QCOM_CAM_SMMU_ERR_RANGE;

    for (uint32_t i = 0U; i < pool->free_count; i++) {
        const uint64_t seg_start = pool->free_list[i].start;
        const uint64_t seg_len   = pool->free_list[i].len;
        const uint64_t seg_end   = seg_start + seg_len;
        const uint64_t aligned   = align_up_u64(seg_start, eff_align);
        if (aligned < seg_start || aligned >= seg_end) continue;
        if (req_len > seg_end - aligned) continue;

        const uint64_t prefix = aligned - seg_start;
        const uint64_t suffix = seg_end - (aligned + req_len);
        if (prefix == 0ULL && suffix == 0ULL) {
            for (uint32_t j = i; j + 1U < pool->free_count; j++) {
                pool->free_list[j] = pool->free_list[j + 1U];
            }
            pool->free_count--;
        } else if (prefix == 0ULL) {
            pool->free_list[i].start = aligned + req_len;
            pool->free_list[i].len   = suffix;
        } else if (suffix == 0ULL) {
            pool->free_list[i].len = prefix;
        } else {
            if (pool->free_count >= QCOM_CAM_SMMU_MAX_INTERVALS) {
                return QCOM_CAM_SMMU_ERR_NOMEM;
            }
            for (uint32_t j = pool->free_count; j > i + 1U; j--) {
                pool->free_list[j] = pool->free_list[j - 1U];
            }
            pool->free_list[i].len = prefix;
            pool->free_list[i + 1U].start = aligned + req_len;
            pool->free_list[i + 1U].len   = suffix;
            pool->free_count++;
        }
        *out_iova = aligned;
        return QCOM_CAM_SMMU_OK;
    }
    return QCOM_CAM_SMMU_ERR_NOMEM;
}

static int iova_pool_free(QcomCamSmmuIovaPool *pool, uint64_t iova, uint64_t bytes)
{
    if (!pool || bytes == 0ULL) return QCOM_CAM_SMMU_ERR_ARG;
    const uint64_t req_len = align_up_u64(bytes, pool->min_granularity);
    if (req_len == 0ULL || (iova % pool->min_granularity) != 0ULL) return QCOM_CAM_SMMU_ERR_ARG;
    if (iova < pool->base || req_len > pool->size || iova - pool->base > pool->size - req_len) {
        return QCOM_CAM_SMMU_ERR_RANGE;
    }
    const uint64_t end = iova + req_len;

    uint32_t pos = 0U;
    while (pos < pool->free_count && pool->free_list[pos].start < iova) {
        if (pool->free_list[pos].start + pool->free_list[pos].len > iova) {
            return QCOM_CAM_SMMU_ERR_OVERLAP;
        }
        pos++;
    }
    if (pos < pool->free_count && end > pool->free_list[pos].start) {
        return QCOM_CAM_SMMU_ERR_OVERLAP;
    }

    const int merge_prev = (pos > 0U &&
                            pool->free_list[pos - 1U].start + pool->free_list[pos - 1U].len == iova);
    const int merge_next = (pos < pool->free_count && end == pool->free_list[pos].start);

    if (merge_prev && merge_next) {
        pool->free_list[pos - 1U].len += req_len + pool->free_list[pos].len;
        for (uint32_t j = pos; j + 1U < pool->free_count; j++) {
            pool->free_list[j] = pool->free_list[j + 1U];
        }
        pool->free_count--;
    } else if (merge_prev) {
        pool->free_list[pos - 1U].len += req_len;
    } else if (merge_next) {
        pool->free_list[pos].start = iova;
        pool->free_list[pos].len  += req_len;
    } else {
        if (pool->free_count >= QCOM_CAM_SMMU_MAX_INTERVALS) return QCOM_CAM_SMMU_ERR_NOMEM;
        for (uint32_t j = pool->free_count; j > pos; j--) {
            pool->free_list[j] = pool->free_list[j - 1U];
        }
        pool->free_list[pos].start = iova;
        pool->free_list[pos].len   = req_len;
        pool->free_count++;
    }
    return QCOM_CAM_SMMU_OK;
}

static int resolve_pool_for_free(const QcomCamSmmu *smmu, uint32_t pool_id, uint64_t iova)
{
    if (pool_id < (uint32_t)QCOM_CAM_SMMU_POOL_COUNT) return (int)pool_id;
    if (pool_id == (uint32_t)QCOM_CAM_SMMU_POOL_SURFACE_AUTO) {
        if (iova >= smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO32].base &&
            iova < smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO32].base +
                       smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO32].size) {
            return (int)QCOM_CAM_SMMU_POOL_SURFACE_IO32;
        }
        if (iova >= smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP].base &&
            iova < smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP].base +
                       smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP].size) {
            return (int)QCOM_CAM_SMMU_POOL_SHARED_ICP;
        }
        if (iova >= smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO40].base &&
            iova < smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO40].base +
                       smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO40].size) {
            return (int)QCOM_CAM_SMMU_POOL_SURFACE_IO40;
        }
    }
    return -1;
}

/* ---- Public Helpers ---- */
uint64_t qcom_cam_smmu_leaf_pte(uint64_t pa, QcomCamSmmuMemAttr attr, uint32_t perms)
{
    uint64_t pte = (pa & QCOM_CAM_SMMU_PTE_ADDR_MASK) | QCOM_CAM_SMMU_PTE_LEAF_BASE;
    if (attr == QCOM_CAM_SMMU_MEM_WB_IS) {
        pte |= QCOM_CAM_SMMU_PTE_ATTR_WB_IS;
    } else {
        pte |= QCOM_CAM_SMMU_PTE_ATTR_NC_OS;
    }
    if ((perms & QCOM_CAM_SMMU_PERM_WRITE) != 0U) {
        pte |= QCOM_CAM_SMMU_PTE_AP_RW_UNPRIV;
    } else {
        pte |= QCOM_CAM_SMMU_PTE_AP_RO_UNPRIV;
    }
    if ((perms & QCOM_CAM_SMMU_PERM_EXEC) == 0U) {
        pte |= QCOM_CAM_SMMU_PTE_XN_BOTH;
    }
    return pte;
}

size_t qcom_cam_smmu_coalesce_sg(const QcomCamSmmuSgSeg *in_segs, size_t in_cnt,
                                 QcomCamSmmuSgSeg *out_segs, size_t max_out)
{
    if (!in_segs || in_cnt == 0U || !out_segs || max_out == 0U) return 0U;
    size_t out_n = 0U;
    for (size_t i = 0U; i < in_cnt; i++) {
        if (in_segs[i].len == 0ULL) continue;
        if (out_n > 0U &&
            out_segs[out_n - 1U].pa + out_segs[out_n - 1U].len == in_segs[i].pa &&
            out_segs[out_n - 1U].len <= UINT64_MAX - in_segs[i].len) {
            out_segs[out_n - 1U].len += in_segs[i].len;
        } else {
            if (out_n >= max_out) break;
            out_segs[out_n++] = in_segs[i];
        }
    }
    return out_n;
}

/* ---- Dynamic Discovery & 4-CB Hardware Activation ---- */
static int smr_overlaps_sid(uint32_t smr, uint16_t sid)
{
    if ((smr & QCOM_CAM_SMMU_SMR_VALID) == 0U) return 0;
    const uint32_t id   = smr & QCOM_CAM_SMMU_SMR_ID_MASK;
    const uint32_t mask = (smr >> QCOM_CAM_SMMU_SMR_MASK_SHIFT) & QCOM_CAM_SMMU_SMR_ID_MASK;
    return (((uint32_t)sid & ~mask) == (id & ~mask)) ? 1 : 0;
}

static void mark_asid_used(uint32_t used_bits[8], uint32_t asid)
{
    if (asid < 256U) {
        used_bits[asid >> 5] |= (1U << (asid & 31U));
    }
}

static uint16_t alloc_free_asid8(uint32_t used_bits[8])
{
    for (uint32_t cand = 1U; cand < 256U; cand++) {
        if ((used_bits[cand >> 5] & (1U << (cand & 31U))) == 0U) {
            used_bits[cand >> 5] |= (1U << (cand & 31U));
            return (uint16_t)cand;
        }
    }
    return 0U;
}

static void free_domain_pt_pages(const QcomCamSmmu *smmu, QcomCamSmmuDomain *dom)
{
    for (uint32_t i = 0U; i < dom->pt_count; i++) {
        if (dom->pt_pages[i].va) {
            smmu->mem->free_pt_page(smmu->mem->ctx, dom->pt_pages[i].va, dom->pt_pages[i].pa);
            dom->pt_pages[i].va = NULL;
            dom->pt_pages[i].pa = 0ULL;
        }
    }
    dom->pt_count = 0U;
    dom->root_va  = NULL;
    dom->root_pa  = 0ULL;
    dom->active   = 0U;
}

int qcom_cam_smmu_init(QcomCamSmmu *smmu, const QcomCamOps *ops, const QcomCamSmmuMemOps *mem)
{
    if (!smmu || !ops || !ops->rd32 || !ops->wr32 || !mem ||
        !mem->alloc_pt_page || !mem->free_pt_page || !mem->clean_pt_page) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    zero_bytes(smmu, sizeof(*smmu));
    smmu->ops = ops;
    smmu->mem = mem;

    /* Initialize interval IOVA pools matching kalama-camera.dtsi exact apertures. */
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_IFE_IO],
                   QCOM_CAM_SMMU_IFE_IO_BASE, QCOM_CAM_SMMU_IFE_IO_SIZE, QCOM_CAM_SMMU_PAGE_SIZE);
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP],
                   QCOM_CAM_SMMU_ICP_SHARED_BASE, QCOM_CAM_SMMU_ICP_SHARED_SIZE, QCOM_CAM_SMMU_ICP_SHARED_GRAN);
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO32],
                   QCOM_CAM_SMMU_ICP_IO32_BASE, QCOM_CAM_SMMU_ICP_IO32_SIZE, QCOM_CAM_SMMU_PAGE_SIZE);
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO40],
                   QCOM_CAM_SMMU_ICP_IO40_BASE, QCOM_CAM_SMMU_ICP_IO40_SIZE, QCOM_CAM_SMMU_PAGE_SIZE);
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_CDM_IO],
                   QCOM_CAM_SMMU_CDM_IO_BASE, QCOM_CAM_SMMU_CDM_IO_SIZE, QCOM_CAM_SMMU_PAGE_SIZE);
    iova_pool_init(&smmu->pools[QCOM_CAM_SMMU_POOL_JPEG_IO],
                   QCOM_CAM_SMMU_JPEG_IO_BASE, QCOM_CAM_SMMU_JPEG_IO_SIZE, QCOM_CAM_SMMU_PAGE_SIZE);

    if (!smmu_lock(ops)) return QCOM_CAM_SMMU_ERR_LOCK;

    int rc = QCOM_CAM_SMMU_OK;
    const uint32_t scr0 = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_SCR0);
    if ((scr0 & QCOM_CAM_SMMU_SCR0_CLIENTPD) != 0U) {
        rc = QCOM_CAM_SMMU_ERR_GLOBAL_BYPASS;
        goto fail_unlock;
    }
    if ((scr0 & QCOM_CAM_SMMU_SCR0_USFCFG) == 0U) {
        rc = QCOM_CAM_SMMU_ERR_CAPS;
        goto fail_unlock;
    }

    const uint32_t idr0 = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_IDR0);
    const uint32_t idr1 = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_IDR1);
    const uint32_t idr2 = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_IDR2);
    if ((idr0 & QCOM_CAM_SMMU_IDR0_S1TS) == 0U ||
        (idr0 & QCOM_CAM_SMMU_IDR0_SMS) == 0U ||
        (idr0 & QCOM_CAM_SMMU_IDR0_EXIDS) != 0U ||
        (idr1 & QCOM_CAM_SMMU_IDR1_PAGESIZE_64K) != 0U ||
        (idr2 & QCOM_CAM_SMMU_IDR2_PTFS_4KB) == 0U) {
        rc = QCOM_CAM_SMMU_ERR_CAPS;
        goto fail_unlock;
    }

    const uint32_t num_smr   = idr0 & 0xFFU;
    const uint32_t num_cb    = idr1 & 0xFFU;
    const uint32_t s2_banks  = (idr1 >> 16) & 0xFFU;
    const uint32_t page_size = 0x1000U;
    const uint32_t num_page  = 1U << (((idr1 >> 28) & 7U) + 1U);
    const uint32_t ias_code  = idr2 & 0x0FU;
    const uint32_t oas_code  = (idr2 >> 4) & 0x0FU;
    const uint32_t ubs_code  = (idr2 >> 8) & 0x0FU;
    if (num_smr > 128U || num_smr < QCOM_CAM_SMMU_SID_COUNT ||
        num_cb > 128U || num_cb < (QCOM_CAM_SMMU_CB_COUNT + 2U) ||
        num_cb > num_page || s2_banks >= num_cb ||
        (num_page + num_cb) * page_size > SM8550_CAM_SZ_APPS_SMMU ||
        ias_code >= 6U || oas_code >= 6U || ubs_code >= 6U ||
        kSmmuAddrBits[ias_code] < 36U || kSmmuAddrBits[ubs_code] < 36U) {
        rc = QCOM_CAM_SMMU_ERR_CAPS;
        goto fail_unlock;
    }

    smmu->page_size = page_size;
    smmu->num_page  = num_page;
    smmu->num_cb    = num_cb;
    smmu->num_smr   = num_smr;
    smmu->ias_bits  = kSmmuAddrBits[ias_code];
    smmu->oas_bits  = kSmmuAddrBits[oas_code];
    smmu->oas_code  = (uint8_t)oas_code;

    /* Match proven SM8550 apps_smmu discovery (QcomIpaSmmu.c / Sm8550AppsSmmu.c):
     *   1. Scan SMRs bottom-up (0 .. num_smr - 1), preserving every valid SMR and marking referenced CBs used.
     *   2. Scan Context Banks bottom-up (max(1, s2_banks) .. num_cb - 2), preserving CB 0, num_cb - 1,
     *      and skipping ANY bank with non-zero CBAR, CBA2R, SCTLR.M, or FSR fault bits (avoids TZ/HYP/USB banks!).
     *   3. Allocate 8-bit ASIDs (1..255) checking BOTH TTBR0_HI>>16 and TTBR1_HI>>16 on every active/used bank. */
    uint8_t s2cr_cb_used[128];
    uint8_t cb_used[128];
    zero_bytes(s2cr_cb_used, sizeof(s2cr_cb_used));
    zero_bytes(cb_used, sizeof(cb_used));
    cb_used[0] = 1U;
    for (uint32_t b = 0U; b < s2_banks && b < num_cb; b++) cb_used[b] = 1U;
    cb_used[num_cb - 1U] = 1U; /* Strictly preserve shared pass-through bank (num_cb - 1)! */

    uint16_t free_smrs[QCOM_CAM_SMMU_SID_COUNT];
    uint32_t free_smr_cnt = 0U;

    for (uint32_t s = 0U; s < num_smr; s++) {
        const uint32_t smr = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_SMR(s));
        if ((smr & QCOM_CAM_SMMU_SMR_VALID) == 0U) {
            if (free_smr_cnt < QCOM_CAM_SMMU_SID_COUNT) {
                free_smrs[free_smr_cnt++] = (uint16_t)s;
            }
            continue;
        }
        for (uint32_t k = 0U; k < QCOM_CAM_SMMU_SID_COUNT; k++) {
            if (smr_overlaps_sid(smr, kCamSmmuSids[k].sid)) {
                rc = QCOM_CAM_SMMU_ERR_SID_CONFLICT;
                goto fail_unlock;
            }
        }
        const uint32_t s2cr  = smmu_rd32(ops, QCOM_CAM_SMMU_GR0_S2CR(s));
        const uint32_t stype = (s2cr & QCOM_CAM_SMMU_S2CR_TYPE_MASK) >> QCOM_CAM_SMMU_S2CR_TYPE_SHIFT;
        const uint32_t cb_i  = s2cr & QCOM_CAM_SMMU_S2CR_CBNDX_MASK;
        if (stype == QCOM_CAM_SMMU_S2CR_TYPE_TRANS && cb_i < num_cb) {
            s2cr_cb_used[cb_i] = 1U;
            cb_used[cb_i]      = 1U;
        }
    }
    if (free_smr_cnt < QCOM_CAM_SMMU_SID_COUNT) {
        rc = QCOM_CAM_SMMU_ERR_NO_FREE_SMR;
        goto fail_unlock;
    }

    const uint32_t gr1_base = page_size;
    const uint32_t first_cb = (s2_banks > 1U) ? s2_banks : 1U;
    uint8_t picked_cbs[QCOM_CAM_SMMU_CB_COUNT];
    uint32_t picked_cnt = 0U;
    for (uint32_t cb = first_cb; cb + 1U < num_cb && picked_cnt < QCOM_CAM_SMMU_CB_COUNT; cb++) {
        if (cb_used[cb]) continue;
        const uint32_t cb_base = (num_page + cb) * page_size;
        if (smmu_rd32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBAR(cb)) != 0U ||
            smmu_rd32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBA2R(cb)) != 0U ||
            (smmu_rd32(ops, cb_base + QCOM_CAM_SMMU_CB_SCTLR) & QCOM_CAM_SMMU_SCTLR_M) != 0U ||
            (smmu_rd32(ops, cb_base + QCOM_CAM_SMMU_CB_FSR) & QCOM_CAM_SMMU_FSR_FAULT_MASK) != 0U) {
            continue;
        }
        picked_cbs[picked_cnt++] = (uint8_t)cb;
        cb_used[cb] = 1U;
    }
    if (picked_cnt < QCOM_CAM_SMMU_CB_COUNT) {
        rc = QCOM_CAM_SMMU_ERR_NO_FREE_CB;
        goto fail_unlock;
    }

    /* Collect all active 8-bit ASIDs (TTBR0_HI>>16 AND TTBR1_HI>>16) across active/used banks. */
    uint32_t used_asid_bits[8];
    zero_bytes(used_asid_bits, sizeof(used_asid_bits));
    mark_asid_used(used_asid_bits, 0U);
    for (uint32_t cb = 0U; cb < num_cb; cb++) {
        const uint32_t cb_base = (num_page + cb) * page_size;
        if (!s2cr_cb_used[cb] &&
            (smmu_rd32(ops, cb_base + QCOM_CAM_SMMU_CB_SCTLR) & QCOM_CAM_SMMU_SCTLR_M) == 0U) {
            continue;
        }
        const uint32_t a0 = smmu_rd32(ops, cb_base + QCOM_CAM_SMMU_CB_TTBR0_HI) >> 16;
        const uint32_t a1 = smmu_rd32(ops, cb_base + QCOM_CAM_SMMU_CB_TTBR1_HI) >> 16;
        mark_asid_used(used_asid_bits, a0);
        mark_asid_used(used_asid_bits, a1);
    }

    /* Allocate zeroed & PoC-cleaned root L1 table pages for all 4 CBs BEFORE enabling hardware! */
    uint32_t touched_domains = 0U;
    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        QcomCamSmmuDomain *dom = &smmu->domains[d];
        dom->cb_idx       = picked_cbs[d];
        dom->input_bits   = kCamSmmuCbInputBits[d];
        dom->cb_mmio_base = (num_page + (uint32_t)dom->cb_idx) * page_size;

        const uint16_t asid = alloc_free_asid8(used_asid_bits);
        if (asid == 0U) {
            rc = QCOM_CAM_SMMU_ERR_NO_FREE_CB;
            goto fail_cleanup_domains;
        }
        dom->asid = asid;

        rc = pt_alloc_table_page(smmu, dom, &dom->root_va, &dom->root_pa);
        if (rc != QCOM_CAM_SMMU_OK) goto fail_cleanup_domains;
    }

    /* Activate all 4 Context Banks while still detached from SMRs (verbatim ArmSmmu4KProgram order). */
    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        QcomCamSmmuDomain *dom = &smmu->domains[d];
        const uint32_t cb_i = (uint32_t)dom->cb_idx;
        const uint32_t cbb  = dom->cb_mmio_base;
        touched_domains = d + 1U;

        /* Ensure disabled during configuration. TCR2/TCR MUST precede TTBR0/TTBR1. */
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_SCTLR, 0U);
        smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBA2R(cb_i), QCOM_CAM_SMMU_CBA2R_VA64);
        smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBAR(cb_i),  QCOM_CAM_SMMU_CBAR_S1_DEFAULT);

        const uint32_t tcr2  = (7U << 15) | (3U << 5) | (1U << 4) | ((uint32_t)smmu->oas_code & 7U);
        const uint32_t tcr   = (dom->input_bits == 36U)
                                   ? QCOM_CAM_SMMU_TCR_36BIT_NC
                                   : QCOM_CAM_SMMU_TCR_32BIT_NC;
        const uint64_t ttbr1 = ((uint64_t)dom->asid << 48);
        const uint64_t ttbr0 = ttbr1 | (dom->root_pa & QCOM_CAM_SMMU_PTE_ADDR_MASK);

        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_TCR2,  tcr2);
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_TCR,   tcr);
        smmu_wr64(ops, cbb + QCOM_CAM_SMMU_CB_TTBR0_LO, ttbr0);
        smmu_wr64(ops, cbb + QCOM_CAM_SMMU_CB_TTBR1_LO, ttbr1);
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_MAIR0, QCOM_CAM_SMMU_MAIR0_VALUE);
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_MAIR1, QCOM_CAM_SMMU_MAIR1_VALUE);
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_FSR,   0xFFFFFFFFU);

        /* Invalidate stale TLB entries for this bank before verifying and enabling SCTLR.M. */
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_TLBIALL, 0U);
        rc = cb_tlbsync(ops, dom);
        if (rc != QCOM_CAM_SMMU_OK) goto fail_cleanup_domains;

        /* Pre-enable readback verification while M == 0 (tolerating TCR2.TBI0/1 0->1). */
        const uint32_t pre_cbar  = smmu_rd32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBAR(cb_i));
        const uint32_t pre_cba2r = smmu_rd32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBA2R(cb_i));
        const uint32_t pre_tcr2  = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_TCR2);
        const uint32_t pre_tcr   = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_TCR);
        const uint64_t pre_ttbr0 = smmu_rd64(ops, cbb + QCOM_CAM_SMMU_CB_TTBR0_LO);
        const uint64_t pre_ttbr1 = smmu_rd64(ops, cbb + QCOM_CAM_SMMU_CB_TTBR1_LO);
        const uint32_t pre_mair0 = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_MAIR0);
        const uint32_t pre_mair1 = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_MAIR1);
        const uint32_t pre_sctlr = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_SCTLR);
        const uint32_t tbi_set   = pre_tcr2 & ~tcr2 & QCOM_CAM_SMMU_TCR2_TBI_MASK;
        if (pre_cbar != QCOM_CAM_SMMU_CBAR_S1_DEFAULT || pre_cba2r != QCOM_CAM_SMMU_CBA2R_VA64 ||
            ((pre_tcr2 ^ tcr2) & ~tbi_set) != 0U || pre_tcr != tcr ||
            pre_ttbr0 != ttbr0 || pre_ttbr1 != ttbr1 ||
            pre_mair0 != QCOM_CAM_SMMU_MAIR0_VALUE || pre_mair1 != QCOM_CAM_SMMU_MAIR1_VALUE ||
            pre_sctlr != 0U) {
            rc = QCOM_CAM_SMMU_ERR_VERIFY;
            goto fail_cleanup_domains;
        }

        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_SCTLR, QCOM_CAM_SMMU_SCTLR_ENABLE);

        /* Post-enable verification (tolerating MMU-500 ASIDPNE 1->0 and verifying zero active faults). */
        const uint32_t rb_sctlr      = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_SCTLR);
        const uint32_t rb_fsr        = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_FSR);
        const uint32_t asidpne_clear = QCOM_CAM_SMMU_SCTLR_ENABLE & ~rb_sctlr & QCOM_CAM_SMMU_SCTLR_ASIDPNE;
        if (((rb_sctlr ^ QCOM_CAM_SMMU_SCTLR_ENABLE) & ~asidpne_clear) != 0U ||
            (rb_fsr & QCOM_CAM_SMMU_FSR_FAULT_MASK) != 0U) {
            rc = QCOM_CAM_SMMU_ERR_VERIFY;
            goto fail_cleanup_domains;
        }
        dom->active = 1U;
    }

    /* Route all 9 exact unmasked CAMSS SIDs: S2CR FIRST (readback verify), THEN SMR.VALID=1 (readback verify). */
    uint32_t programmed_smrs = 0U;
    for (uint32_t k = 0U; k < QCOM_CAM_SMMU_SID_COUNT; k++) {
        const uint32_t slot = (uint32_t)free_smrs[k];
        const uint32_t cb_i = (uint32_t)smmu->domains[kCamSmmuSids[k].cb_id].cb_idx;
        const uint32_t s2cr = (QCOM_CAM_SMMU_S2CR_TYPE_TRANS << QCOM_CAM_SMMU_S2CR_TYPE_SHIFT) |
                              QCOM_CAM_SMMU_S2CR_SHCFG_NSH | cb_i;
        const uint32_t smr  = QCOM_CAM_SMMU_SMR_VALID | ((uint32_t)kCamSmmuSids[k].sid & QCOM_CAM_SMMU_SMR_ID_MASK);

        smmu_wr32(ops, QCOM_CAM_SMMU_GR0_S2CR(slot), s2cr);
        if (smmu_rd32(ops, QCOM_CAM_SMMU_GR0_S2CR(slot)) != s2cr) {
            rc = QCOM_CAM_SMMU_ERR_VERIFY;
            goto fail_cleanup_smrs;
        }
        smmu_wr32(ops, QCOM_CAM_SMMU_GR0_SMR(slot), smr);
        if (smmu_rd32(ops, QCOM_CAM_SMMU_GR0_SMR(slot)) != smr) {
            smmu_wr32(ops, QCOM_CAM_SMMU_GR0_SMR(slot), 0U);
            smmu_wr32(ops, QCOM_CAM_SMMU_GR0_S2CR(slot),
                      QCOM_CAM_SMMU_S2CR_TYPE_FAULT << QCOM_CAM_SMMU_S2CR_TYPE_SHIFT);
            rc = QCOM_CAM_SMMU_ERR_VERIFY;
            goto fail_cleanup_smrs;
        }
        smmu->sid_smr_slot[k] = (uint16_t)slot;
        programmed_smrs++;
    }

    smmu->initialized = 1U;
    smmu_unlock(ops);
    return QCOM_CAM_SMMU_OK;

fail_cleanup_smrs:
    for (uint32_t k = 0U; k < programmed_smrs; k++) {
        const uint32_t slot = (uint32_t)smmu->sid_smr_slot[k];
        smmu_wr32(ops, QCOM_CAM_SMMU_GR0_SMR(slot), 0U);
        smmu_wr32(ops, QCOM_CAM_SMMU_GR0_S2CR(slot),
                  QCOM_CAM_SMMU_S2CR_TYPE_FAULT << QCOM_CAM_SMMU_S2CR_TYPE_SHIFT);
    }
fail_cleanup_domains:
    for (uint32_t d = 0U; d < touched_domains; d++) {
        QcomCamSmmuDomain *dom = &smmu->domains[d];
        const uint32_t cb_i = (uint32_t)dom->cb_idx;
        smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_SCTLR, 0U);
        smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_FSR, 0xFFFFFFFFU);
        smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBIALL, 0U);
        (void)cb_tlbsync(ops, dom);
        smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBAR(cb_i), 0U);
        smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBA2R(cb_i), 0U);
    }
    smmu_unlock(ops);
    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        free_domain_pt_pages(smmu, &smmu->domains[d]);
    }
    return rc;

fail_unlock:
    smmu_unlock(ops);
    return rc;
}

void qcom_cam_smmu_teardown(QcomCamSmmu *smmu)
{
    if (!smmu || !smmu->initialized || !smmu->ops || !smmu->mem) return;
    const QcomCamOps *ops = smmu->ops;
    const uint32_t gr1_base = smmu->page_size;

    if (smmu_lock(ops)) {
        for (uint32_t k = 0U; k < QCOM_CAM_SMMU_SID_COUNT; k++) {
            const uint32_t slot = (uint32_t)smmu->sid_smr_slot[k];
            smmu_wr32(ops, QCOM_CAM_SMMU_GR0_SMR(slot), 0U);
            smmu_wr32(ops, QCOM_CAM_SMMU_GR0_S2CR(slot),
                      QCOM_CAM_SMMU_S2CR_TYPE_FAULT << QCOM_CAM_SMMU_S2CR_TYPE_SHIFT);
        }
        for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
            QcomCamSmmuDomain *dom = &smmu->domains[d];
            if (dom->active) {
                const uint32_t cb_i = (uint32_t)dom->cb_idx;
                smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_SCTLR, 0U);
                smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_FSR, 0xFFFFFFFFU);
                smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBIALL, 0U);
                (void)cb_tlbsync(ops, dom);
                smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBAR(cb_i), 0U);
                smmu_wr32(ops, gr1_base + QCOM_CAM_SMMU_GR1_CBA2R(cb_i), 0U);
            }
        }
        smmu_unlock(ops);
    }

    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        free_domain_pt_pages(smmu, &smmu->domains[d]);
    }
    smmu->initialized = 0U;
}

/* ---- Interval Allocator Internal (Unlocked) & Public Wrappers ---- */
static int alloc_iova_unlocked(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t bytes,
                               uint64_t align, uint64_t *out_iova)
{
    if (pool_id == (uint32_t)QCOM_CAM_SMMU_POOL_SURFACE_AUTO) {
        int rc = iova_pool_alloc(&smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO32], bytes, align, out_iova);
        if (rc == QCOM_CAM_SMMU_OK) return rc;
        /* Keep CB_ICP/IPE output IOSurfaces strictly < 4 GiB by spilling into 900 MiB SHARED_ICP
         * (already mapped into CB_IFE|CB_ICP & verified on live silicon) before 40-bit IO40! */
        rc = iova_pool_alloc(&smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP], bytes, align, out_iova);
        if (rc == QCOM_CAM_SMMU_OK) return rc;
        return iova_pool_alloc(&smmu->pools[QCOM_CAM_SMMU_POOL_SURFACE_IO40], bytes, align, out_iova);
    }
    if (pool_id >= (uint32_t)QCOM_CAM_SMMU_POOL_COUNT) return QCOM_CAM_SMMU_ERR_ARG;
    return iova_pool_alloc(&smmu->pools[pool_id], bytes, align, out_iova);
}

static int free_iova_unlocked(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t iova, uint64_t bytes)
{
    const int resolved = resolve_pool_for_free(smmu, pool_id, iova);
    if (resolved < 0) return QCOM_CAM_SMMU_ERR_RANGE;
    return iova_pool_free(&smmu->pools[resolved], iova, bytes);
}

int qcom_cam_smmu_alloc_iova(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t bytes,
                             uint64_t align, uint64_t *out_iova)
{
    if (!smmu || !smmu->initialized || !out_iova) return QCOM_CAM_SMMU_ERR_ARG;
    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    const int rc = alloc_iova_unlocked(smmu, pool_id, bytes, align, out_iova);
    smmu_unlock(smmu->ops);
    return rc;
}

int qcom_cam_smmu_free_iova(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t iova, uint64_t bytes)
{
    if (!smmu || !smmu->initialized) return QCOM_CAM_SMMU_ERR_ARG;
    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    const int rc = free_iova_unlocked(smmu, pool_id, iova, bytes);
    smmu_unlock(smmu->ops);
    return rc;
}

/* ---- 3-Level (L1 -> L2 -> L3) Live Page-Table Map & Unmap Engine ---- */
static int validate_va_range(const QcomCamSmmuDomain *dom, uint64_t iova, uint64_t bytes)
{
    if (bytes == 0ULL || ((iova | bytes) & QCOM_CAM_SMMU_PAGE_MASK) != 0ULL) {
        return QCOM_CAM_SMMU_ERR_RANGE;
    }
    const uint64_t limit = 1ULL << dom->input_bits;
    if (iova >= limit || bytes > limit - iova) return QCOM_CAM_SMMU_ERR_RANGE;
    return QCOM_CAM_SMMU_OK;
}

static int validate_pa_range(const QcomCamSmmu *smmu, uint64_t pa, uint64_t bytes)
{
    if (bytes == 0ULL || ((pa | bytes) & QCOM_CAM_SMMU_PAGE_MASK) != 0ULL) {
        return QCOM_CAM_SMMU_ERR_RANGE;
    }
    const uint64_t limit = (smmu->oas_bits >= 64U) ? UINT64_MAX : (1ULL << smmu->oas_bits);
    if (pa >= limit || bytes > limit - pa) return QCOM_CAM_SMMU_ERR_RANGE;
    return QCOM_CAM_SMMU_OK;
}

/* Get or allocate L3 table page covering va, cleaning newly-linked L1/L2 parent pages immediately. */
static int ensure_l3_table(const QcomCamSmmu *smmu, QcomCamSmmuDomain *dom, uint64_t va,
                           uint64_t **out_l3_va, uint64_t *out_l3_pa)
{
    const uint32_t l1_mask = (1U << (dom->input_bits - 30U)) - 1U;
    const uint32_t l1_idx  = (uint32_t)((va >> 30) & (uint64_t)l1_mask);
    const uint32_t l2_idx  = (uint32_t)((va >> 21) & 0x1FFULL);

    uint64_t *l2_va = NULL;
    uint64_t  l2_pa = 0ULL;
    const uint64_t l1_ent = dom->root_va[l1_idx];
    if (l1_ent == 0ULL) {
        const int rc = pt_alloc_table_page(smmu, dom, &l2_va, &l2_pa);
        if (rc != QCOM_CAM_SMMU_OK) return rc;
        dom->root_va[l1_idx] = (l2_pa & QCOM_CAM_SMMU_PTE_ADDR_MASK) | QCOM_CAM_SMMU_PTE_TABLE;
        pt_clean_page(smmu, dom, dom->root_va, dom->root_pa);
    } else {
        l2_pa = l1_ent & QCOM_CAM_SMMU_PTE_ADDR_MASK;
        l2_va = pt_track_lookup(dom, l2_pa);
        if (!l2_va) return QCOM_CAM_SMMU_ERR_VERIFY;
    }

    uint64_t *l3_va = NULL;
    uint64_t  l3_pa = 0ULL;
    const uint64_t l2_ent = l2_va[l2_idx];
    if (l2_ent == 0ULL) {
        const int rc = pt_alloc_table_page(smmu, dom, &l3_va, &l3_pa);
        if (rc != QCOM_CAM_SMMU_OK) return rc;
        l2_va[l2_idx] = (l3_pa & QCOM_CAM_SMMU_PTE_ADDR_MASK) | QCOM_CAM_SMMU_PTE_TABLE;
        pt_clean_page(smmu, dom, l2_va, l2_pa);
    } else {
        l3_pa = l2_ent & QCOM_CAM_SMMU_PTE_ADDR_MASK;
        l3_va = pt_track_lookup(dom, l3_pa);
        if (!l3_va) return QCOM_CAM_SMMU_ERR_VERIFY;
    }

    *out_l3_va = l3_va;
    *out_l3_pa = l3_pa;
    return QCOM_CAM_SMMU_OK;
}

static uint64_t *lookup_l3_table(const QcomCamSmmuDomain *dom, uint64_t va, uint64_t *out_l3_pa)
{
    const uint32_t l1_mask = (1U << (dom->input_bits - 30U)) - 1U;
    const uint32_t l1_idx  = (uint32_t)((va >> 30) & (uint64_t)l1_mask);
    const uint64_t l1_ent  = dom->root_va[l1_idx];
    if ((l1_ent & 3ULL) != 3ULL) return NULL;

    const uint64_t *l2_va = pt_track_lookup(dom, l1_ent & QCOM_CAM_SMMU_PTE_ADDR_MASK);
    if (!l2_va) return NULL;
    const uint32_t l2_idx = (uint32_t)((va >> 21) & 0x1FFULL);
    const uint64_t l2_ent = l2_va[l2_idx];
    if ((l2_ent & 3ULL) != 3ULL) return NULL;

    const uint64_t l3_pa = l2_ent & QCOM_CAM_SMMU_PTE_ADDR_MASK;
    if (out_l3_pa) *out_l3_pa = l3_pa;
    return pt_track_lookup(dom, l3_pa);
}

static void clear_leaf_range_unlocked(const QcomCamSmmu *smmu, QcomCamSmmuDomain *dom,
                                      uint64_t iova, uint64_t bytes)
{
    uint64_t cur = iova;
    const uint64_t end = iova + bytes;
    while (cur < end) {
        uint64_t l3_pa = 0ULL;
        uint64_t *l3_va = lookup_l3_table(dom, cur, &l3_pa);
        const uint64_t next_l3_boundary = (cur & ~0x1FFFFFULL) + 0x200000ULL;
        const uint64_t chunk_end = (end < next_l3_boundary) ? end : next_l3_boundary;
        if (l3_va) {
            int dirty = 0;
            for (uint64_t va = cur; va < chunk_end; va += QCOM_CAM_SMMU_PAGE_SIZE) {
                const uint32_t l3_idx = (uint32_t)((va >> 12) & 0x1FFULL);
                if (l3_va[l3_idx] != 0ULL) {
                    l3_va[l3_idx] = 0ULL;
                    if (dom->mapped_pages > 0U) dom->mapped_pages--;
                    dirty = 1;
                }
            }
            if (dirty) pt_clean_page(smmu, dom, l3_va, l3_pa);
        }
        cur = chunk_end;
    }
}

static int map_sg_domain_unlocked(QcomCamSmmu *smmu, QcomCamSmmuDomain *dom, uint64_t iova,
                                  const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                                  QcomCamSmmuMemAttr attr, uint32_t perms)
{
    if ((perms & QCOM_CAM_SMMU_PERM_READ) == 0U ||
        (perms & ~(QCOM_CAM_SMMU_PERM_READ | QCOM_CAM_SMMU_PERM_WRITE | QCOM_CAM_SMMU_PERM_EXEC)) != 0U) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    if (!segs || seg_cnt == 0U) return QCOM_CAM_SMMU_ERR_ARG;

    /* Pre-validate all segments and compute total byte size. */
    uint64_t total_bytes = 0ULL;
    for (size_t i = 0U; i < seg_cnt; i++) {
        if (validate_pa_range(smmu, segs[i].pa, segs[i].len) != QCOM_CAM_SMMU_OK) {
            return QCOM_CAM_SMMU_ERR_RANGE;
        }
        if (segs[i].len > UINT64_MAX - total_bytes) return QCOM_CAM_SMMU_ERR_RANGE;
        total_bytes += segs[i].len;
    }
    if (validate_va_range(dom, iova, total_bytes) != QCOM_CAM_SMMU_OK) {
        return QCOM_CAM_SMMU_ERR_RANGE;
    }

    /* Map coalesced runs across L3 table pages, cleaning each modified L3 page once per chunk. */
    uint64_t cur_va = iova;
    uint64_t mapped_bytes = 0ULL;
    size_t   s = 0U;
    while (s < seg_cnt) {
        uint64_t run_pa  = segs[s].pa;
        uint64_t run_len = segs[s].len;
        s++;
        while (s < seg_cnt && run_pa + run_len == segs[s].pa && run_len <= UINT64_MAX - segs[s].len) {
            run_len += segs[s].len;
            s++;
        }

        uint64_t off = 0ULL;
        while (off < run_len) {
            uint64_t *l3_va = NULL;
            uint64_t  l3_pa = 0ULL;
            const int rc = ensure_l3_table(smmu, dom, cur_va, &l3_va, &l3_pa);
            if (rc != QCOM_CAM_SMMU_OK) {
                if (mapped_bytes > 0ULL) clear_leaf_range_unlocked(smmu, dom, iova, mapped_bytes);
                return rc;
            }
            const uint64_t next_l3 = (cur_va & ~0x1FFFFFULL) + 0x200000ULL;
            const uint64_t rem_run = run_len - off;
            const uint64_t rem_l3  = next_l3 - cur_va;
            const uint64_t chunk   = (rem_run < rem_l3) ? rem_run : rem_l3;

            for (uint64_t k = 0ULL; k < chunk; k += QCOM_CAM_SMMU_PAGE_SIZE) {
                const uint32_t l3_idx = (uint32_t)(((cur_va + k) >> 12) & 0x1FFULL);
                if (l3_va[l3_idx] != 0ULL) {
                    /* Roll back partial writes in this L3 page + all prior pages. */
                    if (k > 0ULL) {
                        for (uint64_t r = 0ULL; r < k; r += QCOM_CAM_SMMU_PAGE_SIZE) {
                            const uint32_t ridx = (uint32_t)(((cur_va + r) >> 12) & 0x1FFULL);
                            l3_va[ridx] = 0ULL;
                            if (dom->mapped_pages > 0U) dom->mapped_pages--;
                        }
                        pt_clean_page(smmu, dom, l3_va, l3_pa);
                    }
                    if (mapped_bytes > 0ULL) clear_leaf_range_unlocked(smmu, dom, iova, mapped_bytes);
                    return QCOM_CAM_SMMU_ERR_OVERLAP;
                }
                l3_va[l3_idx] = qcom_cam_smmu_leaf_pte(run_pa + off + k, attr, perms);
                dom->mapped_pages++;
            }
            /* Mandatory apps_smmu non-coherent table publication (dc civac + dsb sy). */
            pt_clean_page(smmu, dom, l3_va, l3_pa);

            cur_va       += chunk;
            off          += chunk;
            mapped_bytes += chunk;
        }
    }
    return QCOM_CAM_SMMU_OK;
}

int qcom_cam_smmu_map_sg_at(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova,
                            const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                            QcomCamSmmuMemAttr attr, uint32_t perms)
{
    if (!smmu || !smmu->initialized || (uint32_t)cb_id >= QCOM_CAM_SMMU_CB_COUNT) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    const int rc = map_sg_domain_unlocked(smmu, &smmu->domains[cb_id], iova, segs, seg_cnt, attr, perms);
    smmu_unlock(smmu->ops);
    return rc;
}

int qcom_cam_smmu_map_fixed(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova,
                            uint64_t pa, uint64_t bytes, QcomCamSmmuMemAttr attr, uint32_t perms)
{
    QcomCamSmmuSgSeg seg;
    seg.pa  = pa;
    seg.len = bytes;
    return qcom_cam_smmu_map_sg_at(smmu, cb_id, iova, &seg, 1U, attr, perms);
}

int qcom_cam_smmu_map_icp_qdss(QcomCamSmmu *smmu)
{
    return qcom_cam_smmu_map_fixed(smmu, QCOM_CAM_SMMU_CB_ICP,
                                   QCOM_CAM_SMMU_ICP_QDSS_BASE,
                                   QCOM_CAM_SMMU_ICP_QDSS_PA,
                                   QCOM_CAM_SMMU_ICP_QDSS_SIZE,
                                   QCOM_CAM_SMMU_MEM_NC_OS,
                                   QCOM_CAM_SMMU_PERM_RW);
}

int qcom_cam_smmu_map_icp_fw(QcomCamSmmu *smmu, uint64_t fw_pa, uint64_t fw_bytes)
{
    if (fw_bytes == 0ULL || fw_bytes > QCOM_CAM_SMMU_ICP_FW_SIZE) {
        return QCOM_CAM_SMMU_ERR_RANGE;
    }
    return qcom_cam_smmu_map_fixed(smmu, QCOM_CAM_SMMU_CB_ICP,
                                   QCOM_CAM_SMMU_ICP_FW_BASE,
                                   fw_pa, fw_bytes,
                                   QCOM_CAM_SMMU_MEM_NC_OS,
                                   QCOM_CAM_SMMU_PERM_RW | QCOM_CAM_SMMU_PERM_EXEC);
}

int qcom_cam_smmu_map_sg(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint32_t pool_id,
                         const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                         QcomCamSmmuMemAttr attr, uint32_t perms,
                         uint64_t *out_iova, uint64_t *out_bytes)
{
    if ((uint32_t)cb_id >= QCOM_CAM_SMMU_CB_COUNT) return QCOM_CAM_SMMU_ERR_ARG;
    return qcom_cam_smmu_map_sg_shared(smmu, (1U << (uint32_t)cb_id), pool_id,
                                       segs, seg_cnt, attr, perms, out_iova, out_bytes);
}

int qcom_cam_smmu_map_sg_shared(QcomCamSmmu *smmu, uint32_t cb_mask, uint32_t pool_id,
                                const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                                QcomCamSmmuMemAttr attr, uint32_t perms,
                                uint64_t *out_iova, uint64_t *out_bytes)
{
    if (!smmu || !smmu->initialized || !segs || seg_cnt == 0U || !out_iova ||
        (cb_mask & 0x0FU) == 0U || (cb_mask & ~0x0FU) != 0U) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }

    uint64_t total_bytes = 0ULL;
    for (size_t i = 0U; i < seg_cnt; i++) {
        if (segs[i].len == 0ULL || segs[i].len > UINT64_MAX - total_bytes) {
            return QCOM_CAM_SMMU_ERR_RANGE;
        }
        total_bytes += segs[i].len;
    }

    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;

    uint64_t iova = 0ULL;
    int rc = alloc_iova_unlocked(smmu, pool_id, total_bytes, QCOM_CAM_SMMU_PAGE_SIZE, &iova);
    if (rc != QCOM_CAM_SMMU_OK) {
        smmu_unlock(smmu->ops);
        return rc;
    }

    uint32_t mapped_mask = 0U;
    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        if ((cb_mask & (1U << d)) == 0U) continue;
        rc = map_sg_domain_unlocked(smmu, &smmu->domains[d], iova, segs, seg_cnt, attr, perms);
        if (rc != QCOM_CAM_SMMU_OK) {
            for (uint32_t u = 0U; u < QCOM_CAM_SMMU_CB_COUNT; u++) {
                if ((mapped_mask & (1U << u)) != 0U) {
                    clear_leaf_range_unlocked(smmu, &smmu->domains[u], iova, total_bytes);
                }
            }
            (void)free_iova_unlocked(smmu, pool_id, iova, total_bytes);
            smmu_unlock(smmu->ops);
            return rc;
        }
        mapped_mask |= (1U << d);
    }

    smmu_unlock(smmu->ops);
    *out_iova = iova;
    if (out_bytes) *out_bytes = total_bytes;
    return QCOM_CAM_SMMU_OK;
}

static int unmap_domain_unlocked(QcomCamSmmu *smmu, QcomCamSmmuDomain *dom,
                                 uint64_t iova, uint64_t bytes)
{
    const int vrc = validate_va_range(dom, iova, bytes);
    if (vrc != QCOM_CAM_SMMU_OK) return vrc;

    /* 1. Clear L3 leaves and clean every modified L3 page to PoC BEFORE issuing TLBI. */
    clear_leaf_range_unlocked(smmu, dom, iova, bytes);

    /* 2. Selective per-page TLBIVAL (<= 512 pages) vs TLBIASID (> 512 pages). */
    const QcomCamOps *ops = smmu->ops;
    const uint64_t pages = bytes >> 12;
    if (pages <= QCOM_CAM_SMMU_TLBIVAL_MAX_PAGES) {
        const uint64_t asid_hi = (uint64_t)dom->asid << 48;
        for (uint64_t p = 0ULL; p < pages; p++) {
            const uint64_t va = iova + (p << 12);
            const uint64_t val = ((va >> 12) & 0x00000FFFFFFFFFFFULL) | asid_hi;
            smmu_wr64(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBIVAL_LO, val);
            dom->tlbival_ops++;
        }
    } else {
        smmu_wr32(ops, dom->cb_mmio_base + QCOM_CAM_SMMU_CB_TLBIASID, (uint32_t)dom->asid);
        dom->tlbiasid_ops++;
    }

    /* 3. Bounded TLBSYNC / TLBSTATUS poll. */
    return cb_tlbsync(ops, dom);
}

int qcom_cam_smmu_unmap(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova, uint64_t bytes)
{
    if (!smmu || !smmu->initialized || (uint32_t)cb_id >= QCOM_CAM_SMMU_CB_COUNT) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    const int rc = unmap_domain_unlocked(smmu, &smmu->domains[cb_id], iova, bytes);
    smmu_unlock(smmu->ops);
    return rc;
}

int qcom_cam_smmu_unmap_and_free(QcomCamSmmu *smmu, uint32_t cb_mask, uint32_t pool_id,
                                 uint64_t iova, uint64_t bytes)
{
    if (!smmu || !smmu->initialized || (cb_mask & 0x0FU) == 0U || (cb_mask & ~0x0FU) != 0U) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    if (!smmu_lock(smmu->ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    int rc = QCOM_CAM_SMMU_OK;
    for (uint32_t d = 0U; d < QCOM_CAM_SMMU_CB_COUNT; d++) {
        if ((cb_mask & (1U << d)) == 0U) continue;
        const int r = unmap_domain_unlocked(smmu, &smmu->domains[d], iova, bytes);
        if (r != QCOM_CAM_SMMU_OK && rc == QCOM_CAM_SMMU_OK) rc = r;
    }
    /* Free IOVA ONLY AFTER TLBSYNC completes on every bank (under smmu_lock)! */
    if (rc == QCOM_CAM_SMMU_OK) {
        rc = free_iova_unlocked(smmu, pool_id, iova, bytes);
    }
    smmu_unlock(smmu->ops);
    return rc;
}

/* ---- Fault Inspection & Clear ---- */
int qcom_cam_smmu_read_fault(const QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id,
                             int clear_fault, QcomCamSmmuFaultInfo *out)
{
    if (!smmu || !smmu->initialized || !out || (uint32_t)cb_id >= QCOM_CAM_SMMU_CB_COUNT) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    zero_bytes(out, sizeof(*out));
    const QcomCamSmmuDomain *dom = &smmu->domains[cb_id];
    const QcomCamOps *ops = smmu->ops;
    const uint32_t cbb = dom->cb_mmio_base;

    if (!smmu_lock(ops)) return QCOM_CAM_SMMU_ERR_LOCK;
    out->fsr          = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_FSR);
    out->far          = smmu_rd64(ops, cbb + QCOM_CAM_SMMU_CB_FAR_LO);
    out->fsynr0       = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_FSYNR0);
    out->fsynr1       = smmu_rd32(ops, cbb + QCOM_CAM_SMMU_CB_FSYNR1);
    out->cb_idx       = dom->cb_idx;
    out->asid         = dom->asid;
    out->fault_active = (out->fsr != 0U) ? 1U : 0U;
    if (clear_fault && out->fsr != 0U) {
        smmu_wr32(ops, cbb + QCOM_CAM_SMMU_CB_FSR, out->fsr);
    }
    smmu_unlock(ops);
    return QCOM_CAM_SMMU_OK;
}

/* ---- Software Page-Table Walk (Audit & Verification) ---- */
int qcom_cam_smmu_walk_iova(const QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id,
                            uint64_t iova, uint64_t *out_pa, uint64_t *out_pte)
{
    if (!smmu || !smmu->initialized || (uint32_t)cb_id >= QCOM_CAM_SMMU_CB_COUNT) {
        return QCOM_CAM_SMMU_ERR_ARG;
    }
    const QcomCamSmmuDomain *dom = &smmu->domains[cb_id];
    const uint64_t limit = 1ULL << dom->input_bits;
    if (iova >= limit) return QCOM_CAM_SMMU_ERR_RANGE;

    const uint64_t *l3_va = lookup_l3_table(dom, iova, NULL);
    if (!l3_va) return QCOM_CAM_SMMU_ERR_RANGE;
    const uint32_t l3_idx = (uint32_t)((iova >> 12) & 0x1FFULL);
    const uint64_t pte = l3_va[l3_idx];
    if ((pte & 3ULL) != 3ULL) return QCOM_CAM_SMMU_ERR_RANGE;

    if (out_pa)  *out_pa  = (pte & QCOM_CAM_SMMU_PTE_ADDR_MASK) | (iova & QCOM_CAM_SMMU_PAGE_MASK);
    if (out_pte) *out_pte = pte;
    return QCOM_CAM_SMMU_OK;
}
