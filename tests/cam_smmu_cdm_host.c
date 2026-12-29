/*
 * cam_smmu_cdm_host.c - Host ASan+UBSan unit tests for PR #11 (Titan 780 Pure-Hardware Zero-Copy Foundation):
 *   1. QcomCamSmmu: 4-CB Stage-1 AArch64 4 KiB SMMUv2 (CB_IFE, CB_ICP, CB_CDM, CB_JPEG, 9 exact SIDs,
 *      dynamic top-down discovery preserving num_cb-1 & existing SMRs, non-coherent clean_pt_page,
 *      exact NC_OS/WB_IS PTEs, 16 KiB SG coalescing, shared IOVA, ICP FW/QDSS fixed maps,
 *      selective TLBIVAL <=512 vs TLBIASID >512 + TLBSYNC, fault inspect/clear, leak-free teardown).
 *   2. QcomCamCdm: RT-CDM 2.1 MMIO init/reset/BL_FIFO/IRQ/recovery + embedded BPS/IPE0 CDM reset +
 *      bit-exact verification of all binary CDM 2.1 opcodes, all 17 CHANGE_BASE words, CSID RUP, LUT ping-pong.
 *   3. QcomCamHw: 39 MMIO regions, 13-NIU CAMNOC QoS, exact camera.ko SmartQoS LUTs, MM0 >= 3.0 GB/s floor,
 *      dynamic IFE0/1/2 (PLL3/4/5), IPE0 (PLL1 src=4), BPS (PLL8), ICP (PLL9/PLL0), SFE0/1 (PLL6/7), CAMNOC AXI.
 *   4. QcomCamCsid: CSID2 wrapper + IPP/PPP RAW10/PDAF + atomic RUP_AUP + 64-bit QTimer SOF/EOF rollover guard.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamCdm.h"
#include "QcomCamCsid.h"
#include "QcomCamHw.h"
#include "QcomCamSmmu.h"

/* =========================================================================
 * Part 1: SMMU 4-CB Mock & Tests
 * ========================================================================= */
typedef struct FakeSmmuHw {
    uint32_t scr0;
    uint32_t idr0;
    uint32_t idr1;
    uint32_t idr2;
    uint32_t smr[128];
    uint32_t s2cr[128];
    uint32_t cbar[128];
    uint32_t cba2r[128];
    uint32_t cb_sctlr[128];
    uint32_t cb_tcr2[128];
    uint64_t cb_ttbr0[128];
    uint64_t cb_ttbr1[128];
    uint32_t cb_tcr[128];
    uint32_t cb_mair0[128];
    uint32_t cb_mair1[128];
    uint32_t cb_fsr[128];
    uint64_t cb_far[128];
    uint32_t cb_fsynr0[128];
    uint32_t cb_fsynr1[128];

    uint32_t tlbival_writes[128];
    uint32_t tlbiasid_writes[128];
    uint32_t tlbiasid_last[128];
    uint64_t tlbival_last[128];
    uint32_t tlbiall_writes[128];
    uint32_t tlbsync_writes[128];
    uint32_t tlbstatus_busy_polls;

    uint32_t lock_calls;
    uint32_t unlock_calls;
    uint32_t pt_allocs;
    uint32_t pt_frees;
    uint32_t pt_cleans;
    uint32_t pt_cleans_at_first_sctlr_enable;
    uint32_t pt_cleans_at_last_tlbi;
    uint64_t next_pt_pa;
    int      simulate_asidpne_zero;
    int      simulate_tbi_one;
} FakeSmmuHw;

static uint32_t smmu_mock_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeSmmuHw *f = (FakeSmmuHw *)ctx;
    assert(region == QCOM_CAM_REG_APPS_SMMU);
    if (off == QCOM_CAM_SMMU_GR0_SCR0) return f->scr0;
    if (off == QCOM_CAM_SMMU_GR0_IDR0) return f->idr0;
    if (off == QCOM_CAM_SMMU_GR0_IDR1) return f->idr1;
    if (off == QCOM_CAM_SMMU_GR0_IDR2) return f->idr2;
    if (off >= 0x0800U && off < 0x0A00U) return f->smr[(off - 0x0800U) / 4U];
    if (off >= 0x0C00U && off < 0x0E00U) return f->s2cr[(off - 0x0C00U) / 4U];
    if (off >= 0x1000U && off < 0x1200U) return f->cbar[(off - 0x1000U) / 4U];
    if (off >= 0x1800U && off < 0x1A00U) return f->cba2r[(off - 0x1800U) / 4U];

    const uint32_t num_page = 1U << (((f->idr1 >> 28) & 7U) + 1U);
    const uint32_t cb_start = num_page * 0x1000U;
    if (off >= cb_start && off < cb_start + 128U * 0x1000U) {
        const uint32_t cb  = (off - cb_start) / 0x1000U;
        const uint32_t reg = (off - cb_start) & 0xFFFU;
        switch (reg) {
        case QCOM_CAM_SMMU_CB_SCTLR:
            return f->simulate_asidpne_zero ? (f->cb_sctlr[cb] & ~QCOM_CAM_SMMU_SCTLR_ASIDPNE) : f->cb_sctlr[cb];
        case QCOM_CAM_SMMU_CB_TCR2:
            return f->simulate_tbi_one ? (f->cb_tcr2[cb] | QCOM_CAM_SMMU_TCR2_TBI_MASK) : f->cb_tcr2[cb];
        case QCOM_CAM_SMMU_CB_TTBR0_LO: return (uint32_t)(f->cb_ttbr0[cb] & 0xFFFFFFFFULL);
        case QCOM_CAM_SMMU_CB_TTBR0_HI: return (uint32_t)(f->cb_ttbr0[cb] >> 32);
        case QCOM_CAM_SMMU_CB_TTBR1_LO: return (uint32_t)(f->cb_ttbr1[cb] & 0xFFFFFFFFULL);
        case QCOM_CAM_SMMU_CB_TTBR1_HI: return (uint32_t)(f->cb_ttbr1[cb] >> 32);
        case QCOM_CAM_SMMU_CB_TCR:      return f->cb_tcr[cb];
        case QCOM_CAM_SMMU_CB_MAIR0:    return f->cb_mair0[cb];
        case QCOM_CAM_SMMU_CB_MAIR1:    return f->cb_mair1[cb];
        case QCOM_CAM_SMMU_CB_FSR:      return f->cb_fsr[cb];
        case QCOM_CAM_SMMU_CB_FAR_LO:   return (uint32_t)(f->cb_far[cb] & 0xFFFFFFFFULL);
        case QCOM_CAM_SMMU_CB_FAR_HI:   return (uint32_t)(f->cb_far[cb] >> 32);
        case QCOM_CAM_SMMU_CB_FSYNR0:   return f->cb_fsynr0[cb];
        case QCOM_CAM_SMMU_CB_FSYNR1:   return f->cb_fsynr1[cb];
        case QCOM_CAM_SMMU_CB_TLBSTATUS:
            if (f->tlbstatus_busy_polls > 0U) {
                f->tlbstatus_busy_polls--;
                return 1U;
            }
            return 0U;
        default:
            return 0U;
        }
    }
    return 0U;
}

static void smmu_mock_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeSmmuHw *f = (FakeSmmuHw *)ctx;
    assert(region == QCOM_CAM_REG_APPS_SMMU);
    if (off >= 0x0800U && off < 0x0A00U) { f->smr[(off - 0x0800U) / 4U] = val; return; }
    if (off >= 0x0C00U && off < 0x0E00U) { f->s2cr[(off - 0x0C00U) / 4U] = val; return; }
    if (off >= 0x1000U && off < 0x1200U) { f->cbar[(off - 0x1000U) / 4U] = val; return; }
    if (off >= 0x1800U && off < 0x1A00U) { f->cba2r[(off - 0x1800U) / 4U] = val; return; }

    const uint32_t num_page = 1U << (((f->idr1 >> 28) & 7U) + 1U);
    const uint32_t cb_start = num_page * 0x1000U;
    if (off >= cb_start && off < cb_start + 128U * 0x1000U) {
        const uint32_t cb  = (off - cb_start) / 0x1000U;
        const uint32_t reg = (off - cb_start) & 0xFFFU;
        switch (reg) {
        case QCOM_CAM_SMMU_CB_SCTLR:
            if ((val & QCOM_CAM_SMMU_SCTLR_M) != 0U && f->pt_cleans_at_first_sctlr_enable == 0U) {
                f->pt_cleans_at_first_sctlr_enable = f->pt_cleans;
            }
            f->cb_sctlr[cb] = val;
            break;
        case QCOM_CAM_SMMU_CB_TCR2:     f->cb_tcr2[cb] = val; break;
        case QCOM_CAM_SMMU_CB_TTBR0_LO: f->cb_ttbr0[cb] = (f->cb_ttbr0[cb] & 0xFFFFFFFF00000000ULL) | val; break;
        case QCOM_CAM_SMMU_CB_TTBR0_HI: f->cb_ttbr0[cb] = (f->cb_ttbr0[cb] & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32); break;
        case QCOM_CAM_SMMU_CB_TTBR1_LO: f->cb_ttbr1[cb] = (f->cb_ttbr1[cb] & 0xFFFFFFFF00000000ULL) | val; break;
        case QCOM_CAM_SMMU_CB_TTBR1_HI: f->cb_ttbr1[cb] = (f->cb_ttbr1[cb] & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32); break;
        case QCOM_CAM_SMMU_CB_TCR:      f->cb_tcr[cb] = val; break;
        case QCOM_CAM_SMMU_CB_MAIR0:    f->cb_mair0[cb] = val; break;
        case QCOM_CAM_SMMU_CB_MAIR1:    f->cb_mair1[cb] = val; break;
        case QCOM_CAM_SMMU_CB_FSR:      f->cb_fsr[cb] &= ~val; break;
        case QCOM_CAM_SMMU_CB_TLBIASID:
            f->tlbiasid_writes[cb]++;
            f->tlbiasid_last[cb] = val;
            f->pt_cleans_at_last_tlbi = f->pt_cleans;
            break;
        case QCOM_CAM_SMMU_CB_TLBIALL:
            f->tlbiall_writes[cb]++;
            break;
        case QCOM_CAM_SMMU_CB_TLBIVAL_LO:
            f->tlbival_last[cb] = (f->tlbival_last[cb] & 0xFFFFFFFF00000000ULL) | val;
            break;
        case QCOM_CAM_SMMU_CB_TLBIVAL_HI:
            f->tlbival_last[cb] = (f->tlbival_last[cb] & 0x00000000FFFFFFFFULL) | ((uint64_t)val << 32);
            f->tlbival_writes[cb]++;
            f->pt_cleans_at_last_tlbi = f->pt_cleans;
            break;
        case QCOM_CAM_SMMU_CB_TLBSYNC:
            f->tlbsync_writes[cb]++;
            break;
        default:
            break;
        }
    }
}

static int smmu_mock_lock(void *ctx) { ((FakeSmmuHw *)ctx)->lock_calls++; return 1; }
static void smmu_mock_unlock(void *ctx) { ((FakeSmmuHw *)ctx)->unlock_calls++; }
static void smmu_mock_udelay(void *ctx, uint32_t us) { (void)ctx; (void)us; }

static int smmu_mock_alloc_pt(void *ctx, void **out_va, uint64_t *out_pa)
{
    FakeSmmuHw *f = (FakeSmmuHw *)ctx;
    void *p = calloc(1U, 4096U);
    if (!p) return -1;
    *out_va = p;
    *out_pa = f->next_pt_pa;
    f->next_pt_pa += 4096ULL;
    f->pt_allocs++;
    return 0;
}

static void smmu_mock_free_pt(void *ctx, void *va, uint64_t pa)
{
    FakeSmmuHw *f = (FakeSmmuHw *)ctx;
    (void)pa;
    free(va);
    f->pt_frees++;
}

static void smmu_mock_clean_pt(void *ctx, void *va, uint64_t pa, size_t len)
{
    FakeSmmuHw *f = (FakeSmmuHw *)ctx;
    assert(va != NULL && (pa & 4095ULL) == 0ULL && len == 4096U);
    f->pt_cleans++;
}

static void reset_fake_smmu(FakeSmmuHw *f)
{
    memset(f, 0, sizeof(*f));
    for (uint32_t i = 0U; i < 128U; i++) f->s2cr[i] = 0x00020000U; /* FAULT */
    f->scr0 = 0x002F0406U; /* CLIENTPD=0, USFCFG=1 */
    f->idr0 = 0x4C017E69U; /* S1TS=1, SMS=1, EXIDS=0, num_smr=105 */
    f->idr1 = 0x60000046U; /* 4K pages, num_page=128, num_cb=70 */
    f->idr2 = 0x00005222U; /* PTFSv8_4K=1, UBS=40b(2), OAS=40b(2), IAS=40b(2) */
    f->next_pt_pa = 0x0000000880000000ULL;
    f->simulate_asidpne_zero = 1; /* Verify MMU-500 ASIDPNE 1->0 readback tolerance */
    f->simulate_tbi_one      = 1; /* Verify MMU-500 TCR2.TBI0/1 0->1 readback tolerance */

    /* Pre-existing board entries to preserve (realistic Xiaomi 13 SM8550 apps_smmu state):
     * - CB 0   = reserved
     * - CB 1   = TZ/UEFI bank with CBAR!=0 and SCTLR.M=0 (MUST skip!)
     * - CB 2   = firmware bank with CBA2R!=0 and SCTLR.M=0 (MUST skip!)
     * - CB 3   = faulted bank with FSR!=0 and SCTLR.M=0 (MUST skip!)
     * - CB 4   = active DPU CB referenced by SMR 0, ASID=1 in TTBR0_HI
     * - CB 5   = active Video CB referenced by SMR 2, ASID=2 in TTBR1_HI (tests BOTH TTBR0 & TTBR1 scan!)
     * - CB 66  = USB QcomDwc3 M=0 coherent override (CBAR=0x1F300, CBA2R=1, SCTLR=0x0A5F00E0)
     * - CB 67, 68 = high TZ/HYP banks (MUST NEVER be touched!)
     * - CB 69  = shared pass-through bank (num_cb - 1) referenced by SMR 104 & 103 */
    f->smr[0]   = 0x80002200U; f->s2cr[0]   = 4U;
    f->smr[2]   = 0x80001940U; f->s2cr[2]   = 5U;
    f->smr[104] = 0x80000060U; f->s2cr[104] = 69U;
    f->smr[103] = 0x80001401U; f->s2cr[103] = 69U;
    f->cbar[1] = 0x00010000U;
    f->cba2r[2] = 1U;
    f->cb_fsr[3] = 0x40000002U;
    f->cb_sctlr[4] = 1U; f->cbar[4] = 0x0001F300U; f->cba2r[4] = 1U;
    f->cb_ttbr0[4] = ((uint64_t)1U << 48) | 0x80000000ULL;
    f->cb_sctlr[5] = 1U; f->cbar[5] = 0x0001F300U; f->cba2r[5] = 1U;
    f->cb_ttbr1[5] = ((uint64_t)2U << 48);
    f->cb_sctlr[66] = 0x0A5F00E0U; f->cbar[66] = 0x0001F300U; f->cba2r[66] = 1U;
    f->cbar[67] = 0x00010000U; f->cba2r[67] = 1U;
    f->cbar[68] = 0x00010000U; f->cba2r[68] = 1U;
    f->cb_sctlr[69] = 0U; f->cbar[69] = 0x00010000U; f->cba2r[69] = 1U;
}

static void test_smmu_4cb_driver(void)
{
    FakeSmmuHw hw;
    const QcomCamOps ops = {
        &hw, smmu_mock_rd, smmu_mock_wr, smmu_mock_udelay, NULL, NULL, NULL,
        smmu_mock_lock, smmu_mock_unlock, NULL, NULL, NULL, NULL, NULL
    };
    const QcomCamSmmuMemOps mem = {
        &hw, smmu_mock_alloc_pt, smmu_mock_free_pt, smmu_mock_clean_pt
    };
    QcomCamSmmu *smmu = (QcomCamSmmu *)calloc(1U, sizeof(*smmu));
    assert(smmu != NULL);

    /* 1. Mandatory clean_pt_page check */
    reset_fake_smmu(&hw);
    const QcomCamSmmuMemOps bad_mem = { &hw, smmu_mock_alloc_pt, smmu_mock_free_pt, NULL };
    assert(qcom_cam_smmu_init(smmu, &ops, &bad_mem) == QCOM_CAM_SMMU_ERR_ARG);

    /* 2. Reject global bypass, missing USFCFG, & SID conflict */
    reset_fake_smmu(&hw);
    hw.scr0 = 1U;
    assert(qcom_cam_smmu_init(smmu, &ops, &mem) == QCOM_CAM_SMMU_ERR_GLOBAL_BYPASS);

    reset_fake_smmu(&hw);
    hw.scr0 = 0U; /* USFCFG=0 rejected (matches QcomIpaSmmu.c) */
    assert(qcom_cam_smmu_init(smmu, &ops, &mem) == QCOM_CAM_SMMU_ERR_CAPS);

    reset_fake_smmu(&hw);
    hw.smr[10] = 0x80001860U; /* Conflict on RT-CDM SID 0x1860 */
    assert(qcom_cam_smmu_init(smmu, &ops, &mem) == QCOM_CAM_SMMU_ERR_SID_CONFLICT);

    /* 3. Full 4-CB dynamic BOTTOM-UP discovery & activation (verbatim QcomIpaSmmu.c / ArmSmmu4KProgram.c) */
    reset_fake_smmu(&hw);
    hw.tlbstatus_busy_polls = 2U;
    assert(qcom_cam_smmu_init(smmu, &ops, &mem) == QCOM_CAM_SMMU_OK);
    assert(smmu->initialized == 1U);

    /* Skips CB 0 (reserved), CB 1 (CBAR!=0), CB 2 (CBA2R!=0), CB 3 (FSR!=0), CB 4/5 (S2CR/SCTLR.M=1)
     * -> picks virgin bottom-up CBs 6, 7, 8, 9 (NEVER touches USB CB 66 or TZ/HYP CB 67/68/69!) */
    assert(smmu->domains[QCOM_CAM_SMMU_CB_IFE].cb_idx  == 6U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_ICP].cb_idx  == 7U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_CDM].cb_idx  == 8U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_JPEG].cb_idx == 9U);

    /* 8-bit ASID collision avoidance: CB 4 holds ASID 1 (TTBR0_HI), CB 5 holds ASID 2 (TTBR1_HI) -> picks 3,4,5,6! */
    assert(smmu->domains[QCOM_CAM_SMMU_CB_IFE].asid  == 3U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_ICP].asid  == 4U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_CDM].asid  == 5U);
    assert(smmu->domains[QCOM_CAM_SMMU_CB_JPEG].asid == 6U);

    /* Preserves CB 1..5, USB CB 66, TZ CB 67/68, shared bypass CB 69, and pre-existing valid SMRs untouched! */
    assert(hw.cbar[1] == 0x00010000U && hw.cb_sctlr[1] == 0U);
    assert(hw.cba2r[2] == 1U && hw.cb_sctlr[2] == 0U);
    assert(hw.cb_fsr[3] == 0x40000002U && hw.cb_sctlr[3] == 0U);
    assert(hw.cb_sctlr[66] == 0x0A5F00E0U && hw.cbar[66] == 0x0001F300U);
    assert(hw.cbar[67] == 0x00010000U && hw.cba2r[67] == 1U);
    assert(hw.cbar[68] == 0x00010000U && hw.cba2r[68] == 1U);
    assert(hw.cb_sctlr[69] == 0U && hw.cbar[69] == 0x00010000U);
    assert(hw.smr[0] == 0x80002200U && hw.s2cr[0] == 4U);
    assert(hw.smr[2] == 0x80001940U && hw.s2cr[2] == 5U);
    assert(hw.smr[104] == 0x80000060U && hw.s2cr[104] == 69U);
    assert(hw.smr[103] == 0x80001401U && hw.s2cr[103] == 69U);

    /* All 9 exact unmasked SIDs placed in free BOTTOM-UP SMRs: 1, 3, 4, 5, 6, 7, 8, 9, 10 */
    const uint16_t exp_sids[9] = { 0x0800U, 0x0820U, 0x1800U, 0x1820U, 0x1840U, 0x1880U, 0x18C0U, 0x1860U, 0x18A0U };
    const uint8_t  exp_cbs[9]  = { 6U, 6U, 7U, 7U, 7U, 7U, 7U, 8U, 9U };
    const uint16_t exp_slots[9] = { 1U, 3U, 4U, 5U, 6U, 7U, 8U, 9U, 10U };
    for (uint32_t k = 0U; k < 9U; k++) {
        assert(smmu->sid_smr_slot[k] == exp_slots[k]);
        assert(hw.smr[exp_slots[k]] == (0x80000000U | exp_sids[k]));
        assert(hw.s2cr[exp_slots[k]] == (QCOM_CAM_SMMU_S2CR_SHCFG_NSH | exp_cbs[k]));
    }

    /* Non-coherent table walk clean_pt_page MUST occur BEFORE first SCTLR.M=1! */
    assert(hw.pt_cleans_at_first_sctlr_enable == 4U);
    assert(hw.pt_allocs == 4U);

    /* Exact register settings per CB (including TTBR1 = asid<<48 and SCTLR CFIE=0!) */
    for (uint32_t d = 0U; d < 4U; d++) {
        const uint32_t cb = smmu->domains[d].cb_idx;
        assert(hw.cba2r[cb] == 1U);
        assert(hw.cbar[cb] == 0x0001F300U);
        assert(hw.cb_mair0[cb] == 0xF404FF44U);
        assert(hw.cb_mair1[cb] == 0x0000EFE4U);
        assert(hw.cb_ttbr1[cb] == ((uint64_t)smmu->domains[d].asid << 48));
        assert(hw.cb_sctlr[cb] == QCOM_CAM_SMMU_SCTLR_ENABLE);
        assert(hw.cb_sctlr[cb] == 0x00001127U);
        assert((hw.cb_sctlr[cb] & QCOM_CAM_SMMU_SCTLR_CFIE) == 0U);  /* CFIE cleared (no CB fault SPIs) */
        assert((hw.cb_sctlr[cb] & QCOM_CAM_SMMU_SCTLR_CFCFG) == 0U); /* Non-stall */
        assert((hw.cb_sctlr[cb] & QCOM_CAM_SMMU_SCTLR_HUPCF) != 0U); /* Non-fatal */
        const uint32_t exp_tcr = QCOM_CAM_SMMU_TCR_36BIT_NC;
        assert(hw.cb_tcr[cb] == exp_tcr);
        assert((hw.cb_tcr[cb] & 0x00003F00U) == 0x00003500U); /* IRGN0=1, ORGN0=1, SH0=3 (live golden) */
        assert(hw.cb_tcr2[cb] == ((7U << 15) | (3U << 5) | (1U << 4) | 2U)); /* OAS=40b(2), TBI=3, AS=16b */
    }

    /* 4. Exact LPAE Leaf PTE bitfield verification */
    assert(qcom_cam_smmu_leaf_pte(0x200001000ULL, QCOM_CAM_SMMU_MEM_NC_OS, QCOM_CAM_SMMU_PERM_RW)
           == (0x200001000ULL | QCOM_CAM_SMMU_LEAF_RW_NC_OS));
    assert(qcom_cam_smmu_leaf_pte(0x200002000ULL, QCOM_CAM_SMMU_MEM_WB_IS, QCOM_CAM_SMMU_PERM_RW)
           == (0x200002000ULL | QCOM_CAM_SMMU_LEAF_RW_WB_IS));
    assert(qcom_cam_smmu_leaf_pte(0x200003000ULL, QCOM_CAM_SMMU_MEM_NC_OS, QCOM_CAM_SMMU_PERM_READ)
           == (0x200003000ULL | 0x0060000000000EC3ULL));
    assert(qcom_cam_smmu_leaf_pte(0x9B300000ULL, QCOM_CAM_SMMU_MEM_NC_OS,
                                  QCOM_CAM_SMMU_PERM_RW | QCOM_CAM_SMMU_PERM_EXEC)
           == (0x9B300000ULL | 0x0000000000000E43ULL));

    /* 5. Fixed CB_ICP FW (0xC000_0000, 7 MiB) & QDSS (0xC070_0000 -> PA 0x16790000, 1 MiB) */
    assert(qcom_cam_smmu_map_icp_fw(smmu, 0x9B300000ULL, 0x00100000ULL) == QCOM_CAM_SMMU_OK);
    assert(qcom_cam_smmu_map_icp_qdss(smmu) == QCOM_CAM_SMMU_OK);
    uint64_t walk_pa = 0ULL, walk_pte = 0ULL;
    assert(qcom_cam_smmu_walk_iova(smmu, QCOM_CAM_SMMU_CB_ICP, 0xC0000000ULL + 0x12345ULL, &walk_pa, &walk_pte) == 0);
    assert(walk_pa == 0x9B312345ULL);
    assert((walk_pte & ~QCOM_CAM_SMMU_PTE_ADDR_MASK) == 0x0000000000000E43ULL); /* Exec + RW + NC_OS */
    assert(qcom_cam_smmu_walk_iova(smmu, QCOM_CAM_SMMU_CB_ICP, 0xC0700000ULL + 0x5000ULL, &walk_pa, &walk_pte) == 0);
    assert(walk_pa == 0x16795000ULL);
    assert((walk_pte & ~QCOM_CAM_SMMU_PTE_ADDR_MASK) == QCOM_CAM_SMMU_LEAF_RW_NC_OS);

    /* 6. 16 KiB Scatter-Gather Run Coalescing + Shared CB_IFE/CB_ICP IOSurface Mapping */
    const QcomCamSmmuSgSeg raw_segs[5] = {
        { 0x810000000ULL, 16384ULL }, /* contiguous with seg 1 */
        { 0x810004000ULL, 16384ULL },
        { 0x820080000ULL, 16384ULL }, /* discontiguous */
        { 0x830010000ULL, 16384ULL }, /* contiguous with seg 4 */
        { 0x830014000ULL, 16384ULL },
    };
    QcomCamSmmuSgSeg coalesced[5];
    assert(qcom_cam_smmu_coalesce_sg(raw_segs, 5U, coalesced, 5U) == 3U);
    assert(coalesced[0].pa == 0x810000000ULL && coalesced[0].len == 32768ULL);
    assert(coalesced[1].pa == 0x820080000ULL && coalesced[1].len == 16384ULL);
    assert(coalesced[2].pa == 0x830010000ULL && coalesced[2].len == 32768ULL);

    const uint32_t cleans_before_map = hw.pt_cleans;
    uint64_t surf_iova = 0ULL, surf_bytes = 0ULL;
    assert(qcom_cam_smmu_map_sg_shared(smmu,
                                       QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                                       QCOM_CAM_SMMU_POOL_SURFACE_AUTO,
                                       raw_segs, 5U,
                                       QCOM_CAM_SMMU_MEM_NC_OS, QCOM_CAM_SMMU_PERM_RW,
                                       &surf_iova, &surf_bytes) == QCOM_CAM_SMMU_OK);
    assert(surf_iova == QCOM_CAM_SMMU_ICP_IO32_BASE); /* 0xE080_0000 fast-slot first */
    assert(surf_bytes == 81920ULL); /* 20 x 4 KiB pages */
    assert(hw.pt_cleans > cleans_before_map);

    /* Identical IOVA resolves identically in BOTH CB_IFE and CB_ICP! */
    for (uint32_t d = 0U; d < 2U; d++) {
        const QcomCamSmmuCbId cb_id = (QcomCamSmmuCbId)d;
        assert(qcom_cam_smmu_walk_iova(smmu, cb_id, surf_iova + 0x0000ULL, &walk_pa, &walk_pte) == 0);
        assert(walk_pa == 0x810000000ULL && (walk_pte & ~QCOM_CAM_SMMU_PTE_ADDR_MASK) == QCOM_CAM_SMMU_LEAF_RW_NC_OS);
        assert(qcom_cam_smmu_walk_iova(smmu, cb_id, surf_iova + 0x8000ULL, &walk_pa, &walk_pte) == 0);
        assert(walk_pa == 0x820080000ULL);
        assert(qcom_cam_smmu_walk_iova(smmu, cb_id, surf_iova + 0x10000ULL, &walk_pa, &walk_pte) == 0);
        assert(walk_pa == 0x830014000ULL);
    }

    /* 7. Shared 64 KiB granularity pool (0xC080_0000) for WB_IS TP10 ring + IO32 -> IO40 spill test */
    uint64_t sh_a = 0ULL, sh_b = 0ULL;
    assert(qcom_cam_smmu_alloc_iova(smmu, QCOM_CAM_SMMU_POOL_SHARED_ICP, 4096ULL, 4096ULL, &sh_a) == 0);
    assert(qcom_cam_smmu_alloc_iova(smmu, QCOM_CAM_SMMU_POOL_SHARED_ICP, 4096ULL, 4096ULL, &sh_b) == 0);
    assert(sh_a == QCOM_CAM_SMMU_ICP_SHARED_BASE);
    assert(sh_b == QCOM_CAM_SMMU_ICP_SHARED_BASE + 0x10000ULL); /* 64 KiB granularity enforced! */
    assert(qcom_cam_smmu_free_iova(smmu, QCOM_CAM_SMMU_POOL_SHARED_ICP, sh_a, 4096ULL) == 0);
    assert(qcom_cam_smmu_free_iova(smmu, QCOM_CAM_SMMU_POOL_SHARED_ICP, sh_b, 4096ULL) == 0);
    assert(smmu->pools[QCOM_CAM_SMMU_POOL_SHARED_ICP].free_count == 1U); /* Coalesced back to 1 interval */

    /* Verify exact live Xiaomi 13 golden 32-bit SMMU pools (900 MiB SHARED_ICP + 115 MiB SURFACE_IO32)
     * are page-aligned, non-overlapping, strictly < 4 GiB, and match ICP HFI CSR constants! */
    assert(QCOM_CAM_SMMU_ICP_SHARED_BASE == 0x0000C0800000ULL);
    assert(QCOM_CAM_SMMU_ICP_SHARED_SIZE == 0x000038400000ULL); /* 900 MiB */
    assert(QCOM_CAM_SMMU_ICP_IO32_BASE   == 0x0000F8C00000ULL);
    assert(QCOM_CAM_SMMU_ICP_IO32_SIZE   == 0x000007300000ULL); /* 115 MiB */
    assert((QCOM_CAM_SMMU_ICP_SHARED_BASE + QCOM_CAM_SMMU_ICP_SHARED_SIZE) == QCOM_CAM_SMMU_ICP_IO32_BASE);
    assert((QCOM_CAM_SMMU_ICP_IO32_BASE + QCOM_CAM_SMMU_ICP_IO32_SIZE) == 0x0000FFF00000ULL);
    assert((QCOM_CAM_SMMU_ICP_IO32_BASE + QCOM_CAM_SMMU_ICP_IO32_SIZE) < 0x000100000000ULL);
    assert((QCOM_CAM_SMMU_ICP_IO32_BASE & 0xFFFULL) == 0ULL && (QCOM_CAM_SMMU_ICP_IO32_SIZE & 0xFFFULL) == 0ULL);

    /* Spill into 32-bit SHARED_ICP (0xC080_0000) when requesting > remaining IO32 capacity (115 MiB),
     * keeping all CB_ICP/IPE output IOSurfaces strictly < 4 GiB; spill to 40-bit IO40 only when > 900 MiB! */
    uint64_t spill32_iova = 0ULL;
    assert(qcom_cam_smmu_alloc_iova(smmu, QCOM_CAM_SMMU_POOL_SURFACE_AUTO, 0x07400000ULL, 4096ULL, &spill32_iova) == 0);
    assert(spill32_iova == QCOM_CAM_SMMU_ICP_SHARED_BASE);
    assert(qcom_cam_smmu_free_iova(smmu, QCOM_CAM_SMMU_POOL_SURFACE_AUTO, spill32_iova, 0x07400000ULL) == 0);
    uint64_t spill40_iova = 0ULL;
    assert(qcom_cam_smmu_alloc_iova(smmu, QCOM_CAM_SMMU_POOL_SURFACE_AUTO, 0x39000000ULL, 4096ULL, &spill40_iova) == 0);
    assert(spill40_iova == QCOM_CAM_SMMU_ICP_IO40_BASE);
    assert(qcom_cam_smmu_free_iova(smmu, QCOM_CAM_SMMU_POOL_SURFACE_AUTO, spill40_iova, 0x39000000ULL) == 0);

    /* 8. Selective TLBIVAL (<= 512 pages: 20 pages) vs TLBIASID (> 512 pages: 513 pages) */
    const uint32_t cb_ife = smmu->domains[QCOM_CAM_SMMU_CB_IFE].cb_idx;
    const uint32_t cb_icp = smmu->domains[QCOM_CAM_SMMU_CB_ICP].cb_idx;
    const uint32_t sync_before_ife = hw.tlbsync_writes[cb_ife];
    const uint32_t cleans_before_unmap = hw.pt_cleans;
    assert(qcom_cam_smmu_unmap_and_free(smmu, QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                                        QCOM_CAM_SMMU_POOL_SURFACE_AUTO, surf_iova, surf_bytes) == QCOM_CAM_SMMU_OK);
    assert(hw.tlbival_writes[cb_ife] == 20U && hw.tlbiasid_writes[cb_ife] == 0U);
    assert(hw.tlbival_writes[cb_icp] == 20U && hw.tlbiasid_writes[cb_icp] == 0U);
    assert(hw.tlbsync_writes[cb_ife] == sync_before_ife + 1U);
    /* Verify clean_pt_page ran BEFORE TLBIVAL */
    assert(hw.pt_cleans_at_last_tlbi > cleans_before_unmap);
    /* Verify exact TLBIVAL encoding: ((last_va >> 12) | (asid << 48)) */
    const uint64_t last_va = surf_iova + surf_bytes - 4096ULL;
    assert(hw.tlbival_last[cb_ife] ==
           ((last_va >> 12) | ((uint64_t)smmu->domains[QCOM_CAM_SMMU_CB_IFE].asid << 48)));
    assert(qcom_cam_smmu_walk_iova(smmu, QCOM_CAM_SMMU_CB_IFE, surf_iova, &walk_pa, &walk_pte) == QCOM_CAM_SMMU_ERR_RANGE);

    /* > 512 pages (513 pages = 2,101,248 B) -> MUST use TLBIASID (0 TLBIVAL, 1 TLBIASID, 1 TLBSYNC) */
    QcomCamSmmuSgSeg big_seg = { 0x840000000ULL, 513ULL * 4096ULL };
    uint64_t big_iova = 0ULL, big_bytes = 0ULL;
    assert(qcom_cam_smmu_map_sg(smmu, QCOM_CAM_SMMU_CB_CDM, QCOM_CAM_SMMU_POOL_CDM_IO,
                                &big_seg, 1U, QCOM_CAM_SMMU_MEM_WB_IS, QCOM_CAM_SMMU_PERM_RW,
                                &big_iova, &big_bytes) == QCOM_CAM_SMMU_OK);
    const uint32_t cb_cdm = smmu->domains[QCOM_CAM_SMMU_CB_CDM].cb_idx;
    assert(qcom_cam_smmu_walk_iova(smmu, QCOM_CAM_SMMU_CB_CDM, big_iova + 512ULL * 4096ULL, &walk_pa, &walk_pte) == 0);
    assert(walk_pa == 0x840200000ULL && (walk_pte & ~QCOM_CAM_SMMU_PTE_ADDR_MASK) == QCOM_CAM_SMMU_LEAF_RW_WB_IS);
    assert(qcom_cam_smmu_unmap_and_free(smmu, QCOM_CAM_SMMU_CB_MASK_CDM, QCOM_CAM_SMMU_POOL_CDM_IO,
                                        big_iova, big_bytes) == QCOM_CAM_SMMU_OK);
    assert(hw.tlbival_writes[cb_cdm] == 0U && hw.tlbiasid_writes[cb_cdm] == 1U);
    assert(hw.tlbiasid_last[cb_cdm] == smmu->domains[QCOM_CAM_SMMU_CB_CDM].asid);

    /* 9. Fault inspect & clear */
    hw.cb_fsr[cb_ife]    = 0x40000002U; /* MULTI | TF */
    hw.cb_far[cb_ife]    = 0x00000000F9001234ULL;
    hw.cb_fsynr0[cb_ife] = 0x00000010U;
    hw.cb_fsynr1[cb_ife] = 0x00000800U;
    QcomCamSmmuFaultInfo fi;
    assert(qcom_cam_smmu_read_fault(smmu, QCOM_CAM_SMMU_CB_IFE, 1, &fi) == QCOM_CAM_SMMU_OK);
    assert(fi.fault_active == 1U && fi.fsr == 0x40000002U && fi.far == 0x00000000F9001234ULL);
    assert(fi.fsynr0 == 0x10U && fi.fsynr1 == 0x800U && fi.cb_idx == cb_ife);
    assert(hw.cb_fsr[cb_ife] == 0U); /* Cleared by W1C */

    /* 10. Clean teardown: 0 leaked PT pages, released CBAR/CBA2R zeroed, pre-existing SMRs & CBs intact! */
    qcom_cam_smmu_teardown(smmu);
    assert(smmu->initialized == 0U);
    assert(hw.pt_allocs == hw.pt_frees);
    assert(hw.lock_calls == hw.unlock_calls);
    assert(hw.cb_sctlr[cb_ife] == 0U && hw.cbar[cb_ife] == 0U && hw.cba2r[cb_ife] == 0U);
    assert(hw.cb_sctlr[cb_icp] == 0U && hw.cbar[cb_icp] == 0U && hw.cba2r[cb_icp] == 0U);
    assert(hw.smr[0] == 0x80002200U && hw.smr[2] == 0x80001940U);
    assert(hw.smr[104] == 0x80000060U && hw.smr[103] == 0x80001401U);
    assert(hw.cb_sctlr[66] == 0x0A5F00E0U && hw.cbar[67] == 0x00010000U && hw.cbar[69] == 0x00010000U);
    for (uint32_t k = 0U; k < 9U; k++) {
        assert(hw.smr[exp_slots[k]] == 0U);
        assert(hw.s2cr[exp_slots[k]] == (2U << 16));
    }

    free(smmu);
}

/* =========================================================================
 * Part 2: RT-CDM 2.1 Engine & Binary Builder Tests
 * ========================================================================= */
typedef struct FakeCdmHw {
    uint32_t hw_version;
    uint32_t regs[0x400U / 4U];
    uint32_t rst_writes;
    uint32_t last_rst;
    uint32_t store_count[4];
    uint32_t submitted_base[4][8];
    uint32_t submitted_len[4][8];
    uint32_t wmb_calls;
    uint32_t wmb_at_last_store;
    uint32_t bps_rst_writes;
    uint32_t ipe0_rst_writes;
} FakeCdmHw;

static uint32_t cdm_mock_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeCdmHw *f = (FakeCdmHw *)ctx;
    if (region == QCOM_CAM_REG_BPS || region == QCOM_CAM_REG_IPE0) {
        if (off == QCOM_CAM_CDM_IRQ_STATUS(0U)) return QCOM_CAM_CDM_IRQ_RST_DONE;
        return 0U;
    }
    if (off == QCOM_CAM_CDM_HW_VERSION) return f->hw_version;
    if (off == QCOM_CAM_CDM_CORE_EN && (f->regs[off / 4U] & QCOM_CAM_CDM_CORE_EN_PAUSE)) {
        return f->regs[off / 4U] | QCOM_CAM_CDM_CORE_EN_PAUSED_ST;
    }
    if (off < 0x400U) return f->regs[off / 4U];
    return 0U;
}

static void cdm_mock_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeCdmHw *f = (FakeCdmHw *)ctx;
    if (region == QCOM_CAM_REG_BPS) {
        if (off == QCOM_CAM_CDM_RST_CMD && val == QCOM_CAM_CDM_RST_ALL) f->bps_rst_writes++;
        return;
    }
    if (region == QCOM_CAM_REG_IPE0) {
        if (off == QCOM_CAM_CDM_RST_CMD && val == QCOM_CAM_CDM_RST_ALL) f->ipe0_rst_writes++;
        return;
    }
    if (off < 0x400U) f->regs[off / 4U] = val;
    if (off == QCOM_CAM_CDM_RST_CMD) {
        f->rst_writes++;
        f->last_rst = val;
        f->regs[QCOM_CAM_CDM_IRQ_STATUS(0U) / 4U] |= QCOM_CAM_CDM_IRQ_RST_DONE;
    }
    for (uint32_t k = 0U; k < 4U; k++) {
        if (off == QCOM_CAM_CDM_IRQ_CLEAR_CMD(k) && val == 1U) {
            const uint32_t clr = f->regs[QCOM_CAM_CDM_IRQ_CLEAR(k) / 4U];
            f->regs[QCOM_CAM_CDM_IRQ_STATUS(k) / 4U] &= ~clr;
            if (f->regs[QCOM_CAM_CDM_IRQ_STATUS(k) / 4U] == 0U) {
                f->regs[QCOM_CAM_CDM_IRQ_CONTEXT_STATUS / 4U] &= ~(1U << k);
            }
        }
        if (off == QCOM_CAM_CDM_BL_FIFO_STORE(k) && val == 1U) {
            const uint32_t idx = f->store_count[k];
            if (idx < 8U) {
                f->submitted_base[k][idx] = f->regs[QCOM_CAM_CDM_BL_FIFO_BASE(k) / 4U];
                f->submitted_len[k][idx]  = f->regs[QCOM_CAM_CDM_BL_FIFO_LEN(k) / 4U];
            }
            f->store_count[k]++;
            f->wmb_at_last_store = f->wmb_calls;
        }
    }
}

static void cdm_mock_wmb(void *ctx) { ((FakeCdmHw *)ctx)->wmb_calls++; }

static void test_cdm21_engine_and_builder(void)
{
    FakeCdmHw hw;
    memset(&hw, 0, sizeof(hw));
    const QcomCamOps ops = {
        &hw, cdm_mock_rd, cdm_mock_wr, smmu_mock_udelay, NULL, NULL, NULL,
        NULL, NULL, NULL, NULL, NULL, NULL, NULL
    };

    QcomCamCdmEngine eng;
    /* Reject wrong version */
    hw.hw_version = 0x10010000U;
    assert(qcom_cam_cdm_init(&eng, &ops, QCOM_CAM_REG_RT_CDM0, NULL, cdm_mock_wmb, &hw) == -3);

    /* Reject total fifo depth > 64 */
    hw.hw_version = QCOM_CAM_CDM_HW_VERSION_2_1;
    const uint8_t bad_depths[4] = { 32U, 16U, 16U, 8U };
    assert(qcom_cam_cdm_init(&eng, &ops, QCOM_CAM_REG_RT_CDM0, bad_depths, cdm_mock_wmb, &hw) == -1);

    /* Multi-FIFO priority partition: <32, 16, 8, 8> = 64 */
    const uint8_t depths[4] = { 32U, 16U, 8U, 8U };
    assert(qcom_cam_cdm_init(&eng, &ops, QCOM_CAM_REG_RT_CDM0, depths, cdm_mock_wmb, &hw) == 0);
    assert(hw.rst_writes == 1U && hw.last_rst == QCOM_CAM_CDM_RST_SW);
    assert(hw.regs[QCOM_CAM_CDM_CORE_CFG / 4U] == QCOM_CAM_CDM_CORE_CFG_RT_PRI);
    assert((hw.regs[QCOM_CAM_CDM_CORE_CFG / 4U] & QCOM_CAM_CDM_CORE_CFG_ARB_RR) == 0U); /* Strict PRI */
    /* camera.ko cam_cdm_2_1 NEVER writes CDM_FE_CFG (+0x20) or CDM_CGC_CFG (+0x14). */
    assert(hw.regs[QCOM_CAM_CDM_FE_CFG / 4U] == 0U);
    assert(hw.regs[QCOM_CAM_CDM_CGC_CFG / 4U] == 0U);
    assert(hw.regs[QCOM_CAM_CDM_CORE_EN / 4U] == 1U);
    assert(hw.regs[QCOM_CAM_CDM_BL_FIFO_CFG(0U) / 4U] == (32U << 16));
    assert(hw.regs[QCOM_CAM_CDM_BL_FIFO_CFG(1U) / 4U] == (16U << 16));
    assert(hw.regs[QCOM_CAM_CDM_BL_FIFO_CFG(2U) / 4U] == (8U << 16));
    assert(hw.regs[QCOM_CAM_CDM_BL_FIFO_CFG(3U) / 4U] == (8U << 16));
    assert(hw.regs[QCOM_CAM_CDM_IRQ_MASK(0U) / 4U] == QCOM_CAM_CDM_IRQ_MASK_RUNTIME);

    /* Embedded BPS / IPE0 CDM 0x7F reset */
    assert(qcom_cam_cdm_reset_embedded(&ops, QCOM_CAM_REG_BPS) == 0);
    assert(qcom_cam_cdm_reset_embedded(&ops, QCOM_CAM_REG_IPE0) == 0);
    assert(qcom_cam_cdm_reset_embedded(&ops, QCOM_CAM_REG_RT_CDM0) == -1);
    assert(hw.bps_rst_writes == 1U && hw.ipe0_rst_writes == 1U);

    /* Verify all 17 CHANGE_BASE 32-bit binary words verbatim against cdm21_spec.md Section 1.3 */
    const uint32_t all17_bases[17] = {
        QCOM_CAM_CDM_BASE_IFE0, QCOM_CAM_CDM_BASE_IFE1, QCOM_CAM_CDM_BASE_IFE2,
        QCOM_CAM_CDM_BASE_IFE_LITE0, QCOM_CAM_CDM_BASE_IFE_LITE1,
        QCOM_CAM_CDM_BASE_SFE0, QCOM_CAM_CDM_BASE_SFE1,
        QCOM_CAM_CDM_BASE_CSID_TOP, QCOM_CAM_CDM_BASE_CSID0, QCOM_CAM_CDM_BASE_CSID1, QCOM_CAM_CDM_BASE_CSID2,
        QCOM_CAM_CDM_BASE_CSID_LITE0, QCOM_CAM_CDM_BASE_CSID_LITE1,
        QCOM_CAM_CDM_BASE_BPS, QCOM_CAM_CDM_BASE_IPE0,
        QCOM_CAM_CDM_BASE_JPEG_ENC0, QCOM_CAM_CDM_BASE_JPEG_DMA0
    };
    const uint32_t all17_expected[17] = {
        0x08062000U, 0x08071000U, 0x08080000U, 0x080CA000U, 0x080CE000U,
        0x0809E000U, 0x080A6000U, 0x080B6000U, 0x080B7000U, 0x080B9000U, 0x080BB000U,
        0x080CA000U, 0x080CE000U, 0x0802C000U, 0x08042000U, 0x0802A000U, 0x0802B000U
    };
    uint32_t cb_words[32];
    QcomCamCdmBuf cbuf;
    qcom_cam_cdm_buf_init(&cbuf, cb_words, 32U);
    for (uint32_t i = 0U; i < 17U; i++) {
        assert(qcom_cam_cdm_emit_change_base(&cbuf, all17_bases[i]) == 0);
        assert(cb_words[i] == all17_expected[i]);
    }
    assert(qcom_cam_cdm_buf_bytes(&cbuf) == 17U * 4U);

    /* Verify RT-CDM rt-wrapper-base subtraction (camera.ko cam_vfe_top_ver4_mux_get_base / cam_ife_csid_get_base) */
    assert(QCOM_CAM_RT_CDM_BASE_IFE0       == 0x000000U);
    assert(QCOM_CAM_RT_CDM_BASE_IFE1       == 0x00F000U);
    assert(QCOM_CAM_RT_CDM_BASE_IFE2       == 0x01E000U);
    assert(QCOM_CAM_RT_CDM_BASE_SFE0       == 0x03C000U);
    assert(QCOM_CAM_RT_CDM_BASE_SFE1       == 0x044000U);
    assert(QCOM_CAM_RT_CDM_BASE_CSID0      == 0x055000U);
    assert(QCOM_CAM_RT_CDM_BASE_CSID1      == 0x057000U);
    assert(QCOM_CAM_RT_CDM_BASE_CSID2      == 0x059000U);
    assert(QCOM_CAM_RT_CDM_BASE_IFE_LITE0  == 0x000000U);
    assert(QCOM_CAM_RT_CDM_BASE_IFE_LITE1  == 0x004000U);
    assert(QCOM_CAM_RT_CDM_BASE_CSID_LITE0 == 0x000000U);
    assert(QCOM_CAM_RT_CDM_BASE_CSID_LITE1 == 0x004000U);

    /* Bit-exact verification of every CDM 2.1 opcode */
    uint32_t pkt[128];
    qcom_cam_cdm_buf_init(&cbuf, pkt, 128U);
    uint32_t pos = 0U;

    /* 1. DMI (0x01): LSC GR/R 884 B (0x374 -> len-1 = 0x0373), dmiOff=0x21, sel=1, DMI_CFG=0x4308 */
    assert(qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI, 0xC1000000U, 0x374U, 1U, 0x4308U) == 0);
    assert(pkt[pos + 0U] == 0x01210373U);
    assert(pkt[pos + 1U] == 0xC1000000U);
    assert(pkt[pos + 2U] == 0x01004308U);
    pos += 3U;

    /* 2. DMI_32 (0x0A) & DMI_64 (0x0B) */
    assert(qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI_32, 0xC1001000U, 256U, 2U, 0x5F08U) == 0);
    assert(pkt[pos + 0U] == 0x0A2100FFU && pkt[pos + 1U] == 0xC1001000U && pkt[pos + 2U] == 0x02005F08U);
    pos += 3U;
    assert(qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI_64, 0xC1002000U, 512U, 3U, 0x4008U) == 0);
    assert(pkt[pos + 0U] == 0x0B2101FFU && pkt[pos + 1U] == 0xC1002000U && pkt[pos + 2U] == 0x03004008U);
    pos += 3U;
    /* Reject non-8B-aligned DMI_64 */
    assert(qcom_cam_cdm_emit_dmi(&cbuf, QCOM_CAM_CDM_OP_DMI_64, 0xC1002000U, 12U, 1U, 0x4008U) == -1);

    /* 3. REG_CONT (0x03): exact count (NOT minus-1!) + ping-pong LUT header helper */
    assert(qcom_cam_cdm_next_lut_bank(0U) == 0U && qcom_cam_cdm_next_lut_bank(1U) == 1U && qcom_cam_cdm_next_lut_bank(2U) == 0U);
    assert(qcom_cam_cdm_emit_module_lut_header(&cbuf, 0x5F00U, 0x1U, 0x3U, qcom_cam_cdm_next_lut_bank(1U)) == 0);
    assert(pkt[pos + 0U] == 0x03000003U);
    assert(pkt[pos + 1U] == 0x00005F58U);
    assert(pkt[pos + 2U] == 0x00000001U && pkt[pos + 3U] == 0x00000003U && pkt[pos + 4U] == 0x00000001U);
    pos += 5U;

    /* 4. REG_RANDOM (0x04): exact pair count (NOT minus-1!) */
    const QcomCamCdmRegPair pairs[2] = { { 0x4B60U, 1U }, { 0x4B68U, 0x40U } };
    assert(qcom_cam_cdm_emit_reg_random(&cbuf, pairs, 2U) == 0);
    assert(pkt[pos + 0U] == 0x04000002U);
    assert(pkt[pos + 1U] == 0x00004B60U && pkt[pos + 2U] == 1U);
    assert(pkt[pos + 3U] == 0x00004B68U && pkt[pos + 4U] == 0x40U);
    pos += 5U;

    /* 5. BUFF_INDIRECT (0x05) */
    assert(qcom_cam_cdm_emit_buff_indirect(&cbuf, 0x00200000U, 128U) == 0);
    assert(pkt[pos + 0U] == 0x0500007FU && pkt[pos + 1U] == 0x00200000U);
    pos += 2U;

    /* 6. WAIT_EVENT (0x07), PERF_CTRL (0x09), WAIT/CLEAR_COMP_EVENT (0x0C/0x0D), WAIT_PREFETCH_DISABLE (0x0E) */
    assert(qcom_cam_cdm_emit_wait_event(&cbuf, 1, 0x12U, 0x34U, 0x0090U, 0x00000001U) == 0);
    assert(pkt[pos + 0U] == 0x07801234U && pkt[pos + 1U] == 0x00000090U && pkt[pos + 2U] == 1U);
    pos += 3U;
    assert(qcom_cam_cdm_emit_perf_ctrl(&cbuf, 0x00000003U) == 0);
    assert(pkt[pos + 0U] == 0x09000003U);
    pos += 1U;
    assert(qcom_cam_cdm_emit_clear_comp_event(&cbuf, 0U, 2U) == 0);
    assert(pkt[pos + 0U] == 0x0D000000U && pkt[pos + 1U] == 0U && pkt[pos + 2U] == 2U);
    pos += 3U;
    assert(qcom_cam_cdm_emit_wait_comp_event(&cbuf, 0U, 2U) == 0);
    assert(pkt[pos + 0U] == 0x0C000000U && pkt[pos + 1U] == 0U && pkt[pos + 2U] == 2U);
    pos += 3U;
    assert(qcom_cam_cdm_emit_wait_prefetch_disable(&cbuf, 0x05U, 0x11U, 0x22U) == 0);
    assert(pkt[pos + 0U] == 0x0E000500U && pkt[pos + 1U] == 0x11U && pkt[pos + 2U] == 0x22U);
    pos += 3U;

    /* 7. SWD_DMI_32 (0x73) & SWD_DMI_64 (0x74) */
    const uint32_t swd_data[2] = { 0x11223344U, 0x55667788U };
    assert(qcom_cam_cdm_emit_swd_dmi(&cbuf, 0, 1U, 0x4908U, swd_data, 2U) == 0);
    assert(pkt[pos + 0U] == 0x73000007U && pkt[pos + 1U] == 0U && pkt[pos + 2U] == 0x01004908U);
    assert(pkt[pos + 3U] == 0x11223344U && pkt[pos + 4U] == 0x55667788U);
    pos += 5U;
    assert(qcom_cam_cdm_emit_swd_dmi(&cbuf, 1, 2U, 0x5208U, swd_data, 2U) == 0);
    assert(pkt[pos + 0U] == 0x74000007U && pkt[pos + 1U] == 0U && pkt[pos + 2U] == 0x02005208U);
    assert(pkt[pos + 3U] == 0x11223344U && pkt[pos + 4U] == 0x55667788U);
    pos += 5U;

    /* 8. Atomic CSID RUP_AUP_CMD + GEN_IRQ (FIFO 0 & FIFO 2 with arb=1) */
    assert(qcom_cam_cdm_emit_csid_rup(&cbuf, QCOM_CAM_CDM_BASE_CSID0, CSID780_RUP_AUP_IPP | CSID780_RUP_AUP_PPP) == 0);
    assert(pkt[pos + 0U] == 0x080B7000U);
    assert(pkt[pos + 1U] == 0x03000001U);
    assert(pkt[pos + 2U] == 0x00000018U);
    assert(pkt[pos + 3U] == 0x00050005U);
    pos += 4U;

    assert(qcom_cam_cdm_emit_gen_irq(&cbuf, 0U, 0x5AU, 0) == 0);
    assert(pkt[pos + 0U] == 0x06000000U && pkt[pos + 1U] == 0x0000005AU);
    pos += 2U;
    assert(qcom_cam_cdm_emit_gen_irq(&cbuf, 2U, 0xA5U, 1) == 0);
    assert(pkt[pos + 0U] == 0x06000005U && pkt[pos + 1U] == 0x00A50000U);
    pos += 2U;
    assert(cbuf.len_words == pos && qcom_cam_cdm_buf_bytes(&cbuf) == pos * 4U);

    /* 9. BL_FIFO submission + monotonic tag + memory barrier + FIFO full BL_DONE unmask */
    const QcomCamCdmBlEntry bls[2] = {
        { 0x00100000U, 64U, 0U, { 0U, 0U, 0U } },
        { 0x00101000U, qcom_cam_cdm_buf_bytes(&cbuf), 1U, { 0U, 0U, 0U } },
    };
    const uint32_t pre_wmb = hw.wmb_calls;
    assert(qcom_cam_cdm_submit_bl(&eng, 0U, bls, 2U) == 0);
    assert(hw.store_count[0] == 2U);
    assert(hw.wmb_calls >= pre_wmb + 3U && hw.wmb_at_last_store == hw.wmb_calls);
    assert(hw.submitted_base[0][0] == 0x00100000U);
    assert(hw.submitted_len[0][0]  == (63U | (0U << 20) | (0U << 24)));
    assert(hw.submitted_base[0][1] == 0x00101000U);
    assert(hw.submitted_len[0][1]  == ((qcom_cam_cdm_buf_bytes(&cbuf) - 1U) | (1U << 20) | (1U << 24)));

    /* FIFO full condition -> returns -4 and unmasks BL_DONE */
    hw.regs[QCOM_CAM_CDM_BL_FIFO_PEND_RB0 / 4U] = 31U;
    assert(qcom_cam_cdm_submit_bl(&eng, 0U, bls, 2U) == -4);
    assert((hw.regs[QCOM_CAM_CDM_IRQ_MASK(0U) / 4U] & QCOM_CAM_CDM_IRQ_BL_DONE) != 0U);

    /* 10. IRQ handling (INLINE_IRQ cookie + BL_DONE re-mask + error recovery) */
    hw.regs[QCOM_CAM_CDM_IRQ_CONTEXT_STATUS / 4U] = (1U << 0) | (1U << 2);
    hw.regs[QCOM_CAM_CDM_IRQ_STATUS(0U) / 4U]     = QCOM_CAM_CDM_IRQ_INLINE_IRQ | QCOM_CAM_CDM_IRQ_BL_DONE;
    hw.regs[QCOM_CAM_CDM_IRQ_STATUS(2U) / 4U]     = QCOM_CAM_CDM_IRQ_AHB_BUS_ERR;
    hw.regs[QCOM_CAM_CDM_USR_DATA / 4U]           = 0x00A5005AU;
    QcomCamCdmIrqEvent ev;
    assert(qcom_cam_cdm_handle_irq(&eng, &ev) == 1);
    assert(ev.inline_mask == 0x01U && ev.inline_cookie[0] == 0x5AU);
    assert(ev.bl_done_mask == 0x01U && ev.err_mask == 0x04U);
    assert((hw.regs[QCOM_CAM_CDM_IRQ_MASK(0U) / 4U] & QCOM_CAM_CDM_IRQ_BL_DONE) == 0U); /* Re-masked! */
    assert(hw.regs[QCOM_CAM_CDM_IRQ_STATUS(0U) / 4U] == 0U && hw.regs[QCOM_CAM_CDM_IRQ_STATUS(2U) / 4U] == 0U);

    /* Pause & recover captures diagnostic snapshot and issues 0x7F reset */
    hw.regs[QCOM_CAM_CDM_LAST_BAD_AHB_ADDR / 4U] = 0x00062040U;
    hw.regs[QCOM_CAM_CDM_ICL_STATUS / 4U]        = 0x00000001U;
    QcomCamCdmDiag diag;
    assert(qcom_cam_cdm_pause_and_recover(&eng, &diag) == 0);
    assert(diag.last_bad_ahb_addr == 0x00062040U && diag.icl_status == 1U);
    assert(hw.last_rst == QCOM_CAM_CDM_RST_ALL);
    assert(hw.regs[QCOM_CAM_CDM_CORE_EN / 4U] == 1U);
}

/* =========================================================================
 * Part 3: CAMNOC 13-NIU QoS, SmartQoS, Clocks, and MM0 Floor Tests
 * ========================================================================= */
typedef struct FakeCamnocHw {
    uint32_t camnoc_regs[0xA080U / 4U];
    uint32_t camnoc_wr_cnt;
    uint32_t cpas_qchan_ctrl;
    uint32_t cpas_qchan_status;
    uint32_t camcc_regs[0x20000U / 4U];
    uint32_t tlmm_io[256];
    uint32_t rpmh_last_addr;
    uint32_t rpmh_last_data;
    uint32_t rpmh_mm0_last_data;
    uint32_t rpmh_rail_enabled[QCOM_CAM_RAIL_COUNT];
    uint32_t rpmh_rail_disable_cnt[QCOM_CAM_RAIL_COUNT];
    uint32_t rpmh_rail_addrs[QCOM_CAM_RAIL_COUNT];
    uint32_t titan_gdscr_writes;
    uint32_t core_ahb_disable_cnt;
    uint32_t gcc_hf_axi_disable_cnt;
    uint32_t camcc_wr_cnt;
} FakeCamnocHw;

static uint32_t camnoc_mock_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeCamnocHw *f = (FakeCamnocHw *)ctx;
    if (region == QCOM_CAM_REG_CPAS_TOP) {
        if (off == SM8550_CPAS_TOP_QCHANNEL_CTRL)   return f->cpas_qchan_ctrl;
        if (off == SM8550_CPAS_TOP_QCHANNEL_STATUS) return f->cpas_qchan_status;
        return 0U;
    }
    if (region == QCOM_CAM_REG_CAMNOC && off < 0xA080U) return f->camnoc_regs[off / 4U];
    if (region == QCOM_CAM_REG_CAMCC && off < 0x20000U) {
        if (off == CAMCC_TITAN_TOP_GDSCR + 4U) return (1U << 16);
        if (off == CAMCC_IFE_0_GDSCR + 4U || off == CAMCC_IFE_1_GDSCR + 4U || off == CAMCC_IFE_2_GDSCR + 4U ||
            off == CAMCC_IPE_0_GDSCR + 4U || off == CAMCC_BPS_GDSCR + 4U ||
            off == CAMCC_SFE_0_GDSCR + 4U || off == CAMCC_SFE_1_GDSCR + 4U) {
            const uint32_t gdscr = f->camcc_regs[(off - 4U) / 4U];
            return ((gdscr & 1U) == 0U) ? (1U << 16) : 0U;
        }
        if ((off & 0xFFFU) == CAMCC_PLL_MODE && off < 0x10000U) {
            /* Return locked only when OPMODE == 1 */
            const uint32_t opmode = f->camcc_regs[(off + CAMCC_PLL_OPMODE) / 4U];
            return f->camcc_regs[off / 4U] | ((opmode & 1U) ? (1U << 31) : 0U);
        }
        return f->camcc_regs[off / 4U];
    }
    if (region == QCOM_CAM_REG_GCC) return 1U;
    if (region == QCOM_CAM_REG_TLMM) {
        const uint32_t gpio = off / 0x1000U;
        if (gpio < 256U && (off & 0xFFFU) == 4U) return f->tlmm_io[gpio];
        return 0U;
    }
    return 0U;
}

static void camnoc_mock_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeCamnocHw *f = (FakeCamnocHw *)ctx;
    if (region == QCOM_CAM_REG_CPAS_TOP) {
        if (off == SM8550_CPAS_TOP_QCHANNEL_CTRL) {
            f->cpas_qchan_ctrl   = val;
            f->cpas_qchan_status = val & 1U;
        }
        return;
    }
    if (region == QCOM_CAM_REG_CAMNOC && off < 0xA080U) {
        f->camnoc_regs[off / 4U] = val;
        f->camnoc_wr_cnt++;
    } else if (region == QCOM_CAM_REG_GCC) {
        if (off == SM8550_GCC_CAM_HF_AXI_CBCR && (val & 1U) == 0U) f->gcc_hf_axi_disable_cnt++;
    } else if (region == QCOM_CAM_REG_TLMM) {
        const uint32_t gpio = off / 0x1000U;
        if (gpio < 256U && (off & 0xFFFU) == 4U) f->tlmm_io[gpio] = val;
    } else if (region == QCOM_CAM_REG_CAMCC && off < 0x20000U) {
        f->camcc_wr_cnt++;
        if (off == CAMCC_TITAN_TOP_GDSCR) f->titan_gdscr_writes++;
        if (off == CAMCC_CORE_AHB_CBCR && (val & 1U) == 0U) f->core_ahb_disable_cnt++;
        /* Auto-clear RCG2 UPDATE bit on write */
        if (off == CAMCC_CAMNOC_AXI_RCGR || off == CAMCC_FAST_AHB_RCGR || off == CAMCC_CSID_RCGR ||
            off == CAMCC_CPHY_RX_RCGR || off == CAMCC_IFE_0_CLK_SRC || off == CAMCC_IFE_1_CLK_SRC ||
            off == CAMCC_IFE_2_CLK_SRC || off == CAMCC_IPE_NPS_CLK_SRC || off == CAMCC_BPS_CLK_SRC ||
            off == CAMCC_ICP_CLK_SRC || off == CAMCC_SFE_0_CLK_SRC || off == CAMCC_SFE_1_CLK_SRC) {
            val &= ~1U;
        }
        f->camcc_regs[off / 4U] = val;
    }
}

static int camnoc_mock_rpmh(void *ctx, uint32_t addr, uint32_t data)
{
    FakeCamnocHw *f = (FakeCamnocHw *)ctx;
    f->rpmh_last_addr = addr;
    f->rpmh_last_data = data;
    if (addr == 0x50000U) {
        f->rpmh_mm0_last_data = data;
    }
    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        if (f->rpmh_rail_addrs[i] != 0U && addr == f->rpmh_rail_addrs[i] + 4U) {
            f->rpmh_rail_enabled[i] = data;
            if (data == 0U) f->rpmh_rail_disable_cnt[i]++;
        }
    }
    return 1;
}

static void test_camnoc_qos_clocks_and_mm0(void)
{
    FakeCamnocHw *hw = (FakeCamnocHw *)calloc(1U, sizeof(*hw));
    assert(hw != NULL);
    /* Realistic cold-boot reset state: child GDSCs collapsed (SW_COLLAPSE=1). */
    hw->camcc_regs[CAMCC_IFE_0_GDSCR / 4U] = 1U;
    hw->camcc_regs[CAMCC_IFE_1_GDSCR / 4U] = 1U;
    hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] = 1U;
    hw->camcc_regs[CAMCC_IPE_0_GDSCR / 4U] = 1U;
    hw->camcc_regs[CAMCC_BPS_GDSCR / 4U]   = 1U;
    hw->camcc_regs[CAMCC_SFE_0_GDSCR / 4U] = 1U;
    hw->camcc_regs[CAMCC_SFE_1_GDSCR / 4U] = 1U;
    const QcomCamOps ops = {
        hw, camnoc_mock_rd, camnoc_mock_wr, smmu_mock_udelay, NULL, NULL, camnoc_mock_rpmh,
        NULL, NULL, NULL, NULL, NULL, NULL, NULL
    };

    /* 0. Cold-block guard: disabling unenabled IFE/IPE0/BPS/ICP/SFE MUST perform ZERO CAMCC writes! */
    const uint32_t cold_wr_before = hw->camcc_wr_cnt;
    qcom_cam_hw_disable_ife(&ops, 0U);
    qcom_cam_hw_disable_ife(&ops, 1U);
    qcom_cam_hw_disable_ife(&ops, 2U);
    qcom_cam_hw_disable_ipe0(&ops);
    qcom_cam_hw_disable_bps(&ops);
    qcom_cam_hw_disable_icp(&ops);
    qcom_cam_hw_disable_sfe(&ops, 0U);
    qcom_cam_hw_disable_sfe(&ops, 1U);
    assert(hw->camcc_wr_cnt == cold_wr_before);

    /* 0b. qcom_cam_hw_power_up enables ALL kalama-camera.dtsi CPAS clocks including DRV_XO & DRV_AHB! */
    uint8_t fake_db[0x1000];
    memset(fake_db, 0, sizeof(fake_db));
    fake_db[4] = 0xDBU; fake_db[5] = 0x30U; fake_db[6] = 0x03U; fake_db[7] = 0x0CU;
    fake_db[8] = 1U; fake_db[12] = 0x00U; fake_db[13] = 0x04U; fake_db[14] = 3U;
    const char *min_names[3] = { "xo.lvl", "mxc.lvl", "mmcx.lvl" };
    for (uint32_t i = 0U; i < 3U; i++) {
        uint8_t *e = fake_db + 144U + 24U * i;
        memcpy(e, min_names[i], strlen(min_names[i]));
        e[16] = (uint8_t)(i + 1U); e[18] = 3U;
        e[20] = 6U; e[22] = (uint8_t)(8U * i);
        uint8_t *d = fake_db + 144U + 0x400U + 8U * i;
        d[0] = 0x40U; d[2] = 0x80U; d[5] = 1U;
    }
    QcomCamBringupState bst;
    assert(qcom_cam_hw_power_up(&ops, fake_db, sizeof(fake_db), 2U, &bst) == 0);
    assert((hw->camcc_regs[CAMCC_CORE_AHB_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_DRV_XO_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_DRV_AHB_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_CPAS_AHB_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_CPAS_FAST_AHB_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_CAMNOC_AXI_CBCR / 4U] & 1U) == 1U);
    hw->titan_gdscr_writes = 0U;

    /* 1. Region info lookup across all 39 regions */
    uint64_t pa = 0ULL;
    uint32_t sz = 0U;
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_CSID2, &pa, &sz) == 0 && pa == 0x0ACBB000ULL && sz == 0xD00U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_VFE2, &pa, &sz) == 0 && pa == 0x0AC80000ULL && sz == 0xF000U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_CAMNOC, &pa, &sz) == 0 && pa == 0x0AC19000ULL && sz == 0xA080U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_RT_CDM0, &pa, &sz) == 0 && pa == 0x0AC25000ULL && sz == 0x400U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_RT_CDM4, &pa, &sz) == 0 && pa == 0x0AC29000ULL && sz == 0x400U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_BPS, &pa, &sz) == 0 && pa == 0x0AC2C000ULL && sz == 0xB000U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_IPE0, &pa, &sz) == 0 && pa == 0x0AC42000ULL && sz == 0x18000U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_ICP_CSR, &pa, &sz) == 0 && pa == 0x0AC01000ULL && sz == 0x400U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_ICP_CIRQ, &pa, &sz) == 0 && pa == 0x0AC01800ULL && sz == 0x400U);
    assert(qcom_cam_hw_region_info(QCOM_CAM_REG_COUNT, &pa, &sz) == -1);

    /* 2. CPAS Q-channel handshake + CAMNOC SBM/ERR IRQ reset + 13-NIU QoS init (camera.ko verbatim) */
    QcomCamCamnocQosState qos;
    memset(&qos, 0, sizeof(qos));
    assert(qcom_cam_camnoc_init_qos(&ops, &qos) == 0);
    assert(hw->cpas_qchan_ctrl == 1U && hw->cpas_qchan_status == 1U);
    assert(hw->camnoc_regs[SM8550_CAMNOC_SBM_CLEAR / 4U] == 1U);
    assert(hw->camnoc_regs[SM8550_CAMNOC_SBM_ENABLE / 4U] == 0x3FU);
    assert(hw->camnoc_regs[0x0008U / 4U] == 0x1U && hw->camnoc_regs[0x77A0U / 4U] == 0xFU);
    assert(hw->camnoc_regs[0x6F20U / 4U] == 0xFFU && hw->camnoc_regs[0x73A0U / 4U] == 0xFU);
    assert(qos.initialized == 1U && hw->camnoc_wr_cnt == 54U);
    assert(hw->camnoc_regs[0x7438U / 4U] == 0x00000003U); /* NIU[0] RT0-SFE_RD */
    assert(hw->camnoc_regs[0x7630U / 4U] == 0x66665433U); /* NIU[1] RT1-IFE_UBWC_LINEAR */
    assert(hw->camnoc_regs[0x7634U / 4U] == 0x66666666U);
    assert(hw->camnoc_regs[0x7638U / 4U] == 0x00001B30U);
    assert(hw->camnoc_regs[0x7640U / 4U] == 0xFFFFFF00U);
    assert(hw->camnoc_regs[0x7648U / 4U] == 0x0000000FU);
    assert(hw->camnoc_regs[0x7C38U / 4U] == 0x00001B30U); /* NIU[4] RT4-IFE_RDI_SFE */
    assert(hw->camnoc_regs[0x6638U / 4U] == 0x00000003U); /* NIU[5] NRT0-CDM */
    assert(hw->camnoc_regs[0x6830U / 4U] == 0x22222222U && hw->camnoc_regs[0x50A0U / 4U] == 0x10101010U); /* NIU[6] JPEG */
    assert(hw->camnoc_regs[0x6A38U / 4U] == 0x00000030U); /* NIU[7] BPS_CRE_WR */
    assert(hw->camnoc_regs[0x6C38U / 4U] == 0x00000003U && hw->camnoc_regs[0x51A0U / 4U] == 0x14141414U); /* NIU[8] BPS_CRE_RD */
    assert(hw->camnoc_regs[0x6E38U / 4U] == 0x00000003U && hw->camnoc_regs[0x7038U / 4U] == 0x00000003U); /* NIU[9..10] IPE_RD */
    assert(hw->camnoc_regs[0x7230U / 4U] == 0x33333333U && hw->camnoc_regs[0x7238U / 4U] == 0x00000030U); /* NIU[11] IPE_WR */
    assert(hw->camnoc_regs[0x8408U / 4U] == 0U);          /* NIU[12] ICP_RD_WR has niu_enable=0 in camera.ko */

    /* 3. Dynamic SmartQoS exact camera.ko formula (4K@60 worked example) */
    const uint64_t bw_4k60[4] = { 1450000000ULL, 180000000ULL, 0ULL, 1050000000ULL };
    uint32_t luts[4] = { 0U, 0U, 0U, 0U };
    const uint32_t wr_before = hw->camnoc_wr_cnt;
    assert(qcom_cam_camnoc_update_smart_qos(&ops, &qos, bw_4k60, luts) == 0);
    /* Verified instruction-by-instruction against camera.ko cam_cpas_calculate_smart_qos (0x5bf88..0x5c358):
     * ratios = {10820895, 5000000, 0, 7835820}, max_ratio = 10820895 ->
     * RT1 (ratio=1.000): k=0->3, k=1->4, k=2->5, k=3..7->6 => 0x66666543
     * RT2 (ratio=0.462): k=0->3, k=1->3, k=2->4, k=3->4, k=4->5, k=5->5, k=6->6, k=7->6 => 0x66554433
     * RT3 (ratio=0.000): k=0..6->3, k=7->6 => 0x63333333
     * RT4 (ratio=0.724): k=0->3, k=1->4, k=2->4, k=3->5, k=4->6, k=5->6, k=6->6, k=7->6 => 0x66665443 */
    assert(luts[0] == 0x66666543U);
    assert(luts[1] == 0x66554433U);
    assert(luts[2] == 0x63333333U);
    assert(luts[3] == 0x66665443U);
    assert(hw->camnoc_regs[0x7630U / 4U] == 0x66666543U);
    assert(hw->camnoc_regs[0x7830U / 4U] == 0x66554433U);
    assert(hw->camnoc_regs[0x7A30U / 4U] == 0x63333333U);
    assert(hw->camnoc_regs[0x7C30U / 4U] == 0x66665443U);
    assert(hw->camnoc_wr_cnt == wr_before + 4U);

    /* Write-on-change caching: identical bandwidth triggers 0 MMIO writes! */
    assert(qcom_cam_camnoc_update_smart_qos(&ops, &qos, bw_4k60, luts) == 0);
    assert(hw->camnoc_wr_cnt == wr_before + 4U);

    /* Zero bandwidth keeps prior LUTs without writing hardware */
    const uint64_t bw_zero[4] = { 0ULL, 0ULL, 0ULL, 0ULL };
    assert(qcom_cam_camnoc_update_smart_qos(&ops, &qos, bw_zero, luts) == 0);
    assert(hw->camnoc_wr_cnt == wr_before + 4U);

    /* 4. MM0 >= 0x0C00 (3.0 GB/s) floor & scaling */
    QcomCamPowerState ps;
    memset(&ps, 0, sizeof(ps));
    ps.mm0_bcm_addr = 0x50000U;
    assert(qcom_cam_hw_vote_bandwidth(&ops, &ps, 1U) == 0);
    assert(ps.mm0_bcm_vote == 0x0C00U && (hw->rpmh_last_data & 0x3FFFU) == 0x0C00U);
    assert(qcom_cam_hw_vote_bandwidth_for_corner(&ops, &ps, QCOM_CAM_CLK_SVS, 1U) == 0);
    assert(ps.mm0_bcm_vote == 0x1200U);
    assert(qcom_cam_hw_vote_bandwidth(&ops, &ps, 3U) == 0);
    assert(ps.mm0_bcm_vote == 0x1400U);
    assert(qcom_cam_hw_vote_bandwidth(&ops, &ps, 4U) == 0);
    assert(ps.mm0_bcm_vote == 0x1800U);

    /* 5. Dynamic IFE0/1/2 (PLL3/4/5), IPE0 (PLL1 src=4!), BPS (PLL8), ICP (PLL9/0), SFE0/1, CAMNOC AXI */
    uint32_t mhz = 0U, gdscr = 0U;
    assert(qcom_cam_hw_enable_ife_at_corner(&ops, 2U, QCOM_CAM_CLK_NOMINAL, NULL, &gdscr, NULL) == 0);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x51U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_ALPHA_VAL) / 4U] == 0xC555U);
    assert(((hw->camcc_regs[(CAMCC_IFE_2_CLK_SRC + 4U) / 4U] >> 8) & 7U) == 6U); /* src=6 PLL5_OUT_EVEN */

    assert(qcom_cam_hw_set_ife_rate(&ops, 2U, QCOM_CAM_CLK_SVS, &mhz) == 0 && mhz == 594U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x3DU);
    assert(qcom_cam_hw_set_ife_rate(&ops, 2U, QCOM_CAM_CLK_SVS_L1, &mhz) == 0 && mhz == 675U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x46U);

    assert(qcom_cam_hw_enable_ipe0(&ops, QCOM_CAM_CLK_NOMINAL, &gdscr, &mhz) == 0 && mhz == 825U);
    assert(hw->camcc_regs[(CAMCC_PLL1_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x55U);
    assert(((hw->camcc_regs[(CAMCC_IPE_NPS_CLK_SRC + 4U) / 4U] >> 8) & 7U) == 4U); /* CRITICAL: parent_map_9 src=4! */

    assert(qcom_cam_hw_enable_bps(&ops, QCOM_CAM_CLK_NOMINAL, &gdscr, &mhz) == 0 && mhz == 785U);
    assert(hw->camcc_regs[(CAMCC_PLL8_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x51U);
    assert(((hw->camcc_regs[(CAMCC_BPS_CLK_SRC + 4U) / 4U] >> 8) & 7U) == 6U);

    assert(qcom_cam_hw_enable_icp(&ops, QCOM_CAM_CLK_SVS, &mhz) == 0 && mhz == 480U);
    assert(hw->camcc_regs[(CAMCC_PLL9_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x32U);
    assert(((hw->camcc_regs[(CAMCC_ICP_CLK_SRC + 4U) / 4U] >> 8) & 7U) == 5U);
    assert(qcom_cam_hw_enable_icp(&ops, QCOM_CAM_CLK_NOMINAL, &mhz) == 0 && mhz == 600U);
    assert(hw->camcc_regs[(CAMCC_ICP_CLK_SRC + 4U) / 4U] == ((1U << 20) | (1U << 8) | 3U));

    assert(qcom_cam_hw_enable_sfe(&ops, 0U, QCOM_CAM_CLK_SVS_L1, &gdscr, &mhz) == 0 && mhz == 675U);
    assert(hw->camcc_regs[(CAMCC_PLL6_BASE + CAMCC_PLL_L_VAL) / 4U] == 0x46U);

    /* CAMNOC AXI corner selector (32 B/cycle, +20% margin, 3.0 GB/s floor) */
    uint64_t req_hz = 0ULL;
    assert(qcom_cam_hw_select_camnoc_corner(1000000000ULL, &req_hz) == QCOM_CAM_CLK_LOWSVS);
    assert(req_hz == 93750000ULL); /* 3,000,000,000 / 32 = 93.75 MHz floor */
    assert(qcom_cam_hw_select_camnoc_corner(8000000000ULL, &req_hz) == QCOM_CAM_CLK_LOWSVS);
    assert(req_hz == 300000000ULL); /* 8 GB/s * 1.2 / 32 = 300 MHz exact boundary */
    assert(qcom_cam_hw_select_camnoc_corner(9000000000ULL, &req_hz) == QCOM_CAM_CLK_SVS);
    assert(req_hz == 337500000ULL);

    assert(qcom_cam_hw_set_bus_clocks(&ops, QCOM_CAM_CLK_LOWSVS) == 0);
    assert(hw->camcc_regs[(CAMCC_CAMNOC_AXI_RCGR + 4U) / 4U] == ((1U << 20) | (2U << 8) | 3U)); /* 300 MHz */
    assert(qcom_cam_hw_set_bus_clocks(&ops, QCOM_CAM_CLK_NOMINAL) == 0);
    assert(hw->camcc_regs[(CAMCC_CAMNOC_AXI_RCGR + 4U) / 4U] == ((1U << 20) | (3U << 8) | 1U)); /* 400 MHz */
    assert(hw->camcc_regs[(CAMCC_CSID_RCGR + 4U) / 4U]       == ((1U << 20) | (1U << 8) | 4U)); /* 480 MHz */
    assert(hw->camcc_regs[(CAMCC_FAST_AHB_RCGR + 4U) / 4U]   == ((1U << 20) | (1U << 8) | 5U)); /* 400 MHz */

    /* Teardown safety: disabling child blocks powers down PLLs & child GDSCs, NEVER touches TITAN_TOP_GDSCR! */
    qcom_cam_hw_disable_ife(&ops, 2U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert((hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_MODE) / 4U] & 0x05U) == 0U);
    assert((hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_USER_CTL) / 4U] & 0x07U) == 0U);
    assert(((hw->camcc_regs[(CAMCC_IFE_2_CLK_SRC + 4U) / 4U] >> 8) & 7U) == 0U); /* Parked on XO */
    assert((hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 1U);

    qcom_cam_hw_disable_ipe0(&ops);
    assert(hw->camcc_regs[(CAMCC_PLL1_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    qcom_cam_hw_disable_bps(&ops);
    assert(hw->camcc_regs[(CAMCC_PLL8_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    qcom_cam_hw_disable_icp(&ops);
    qcom_cam_hw_disable_sfe(&ops, 0U);
    assert(hw->camcc_regs[(CAMCC_PLL6_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert(hw->titan_gdscr_writes == 0U);

    /* 6. Cross-subsystem NEVER_OFF rail audit (6 shared rails: ldob14, bobb1, smpg4, smpg6, ldoe1, ldoe3) */
    assert(qcom_cam_hw_rail_can_disable("ldob14") == 0);
    assert(qcom_cam_hw_rail_can_disable("bobb1")  == 0);
    assert(qcom_cam_hw_rail_can_disable("smpg4")  == 0);
    assert(qcom_cam_hw_rail_can_disable("smpg6")  == 0);
    assert(qcom_cam_hw_rail_can_disable("ldoe1")  == 0);
    assert(qcom_cam_hw_rail_can_disable("ldoe3")  == 0);
    assert(qcom_cam_hw_rail_can_disable("bobb2")  == 1);
    assert(qcom_cam_hw_rail_can_disable("ldom2")  == 1);

    uint32_t rail_cnt = 0U;
    const QcomCamRailSpec *rails = qcom_cam_hw_rail_specs(&rail_cnt);
    assert(rails != NULL && rail_cnt == QCOM_CAM_RAIL_COUNT);
    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        ps.rail_addr[i] = 0x60000U + i * 0x100U;
        hw->rpmh_rail_addrs[i]   = ps.rail_addr[i];
        hw->rpmh_rail_enabled[i] = 1U;
    }
    ps.mm1_bcm_addr = 0x50100U;
    ps.mm0_bcm_vote = SM8550_CAM_BCM_MM0_MAX_VOTE;
    ps.mm1_bcm_vote = SM8550_CAM_BCM_MM1_MULTI_VOTE;

    /* Explicit disable attempts on all 6 NEVER_OFF rails MUST fail & increment never_off_blocked! */
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "ldob14", 0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "bobb1",  0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "smpg4",  0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "smpg6",  0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "ldoe1",  0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &ps, "ldoe3",  0) == -1);
    assert(ps.never_off_blocked == 6U);

    /* 7. Idle collapse & resume: powers down camera-only rails, external AVDD GPIOs, PLL3/4/5, IFE0/1/2,
     *    drops MM0 to the shared DPU9 MDSS display floor (0x0400), while NEVER touching the 6 NEVER_OFF
     *    rails, TITAN_TOP_GDSCR, HF_AXI, or CORE_AHB! */
    assert(qcom_cam_hw_enable_ife(&ops, 0U, NULL, NULL, NULL) == 0);
    assert(qcom_cam_hw_enable_ife(&ops, 1U, NULL, NULL, NULL) == 0);
    assert(qcom_cam_hw_enable_ife(&ops, 2U, NULL, NULL, NULL) == 0);
    hw->tlmm_io[FUXI_CAM_GPIO_AVDD1_WIDE] = 2U;
    hw->tlmm_io[FUXI_CAM_GPIO_AVDD2_WIDE] = 2U;
    hw->tlmm_io[FUXI_CAM_GPIO_VANA_ULTRA] = 2U;
    hw->tlmm_io[FUXI_CAM_GPIO_VANA_TELE]  = 2U;

    qcom_cam_hw_idle_collapse(&ops, &ps);
    /* MM0 drops to shared DPU9 display floor (0x61000400, never x=0/y=0); MM1 is preserved because
     * UniXNU-fuxi FuxiMmRails refcounts MM1 between Video and Camera! */
    assert(ps.mm0_bcm_vote == SM8550_CAM_BCM_MM0_DISPLAY_FLOOR);
    assert(hw->rpmh_mm0_last_data == 0x61000400U);
    assert(hw->rpmh_mm0_last_data != 0x60000000U);
    assert(ps.mm1_bcm_vote == SM8550_CAM_BCM_MM1_MULTI_VOTE);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_AVDD1_WIDE] == 0U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_AVDD2_WIDE] == 0U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_VANA_ULTRA] == 0U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_VANA_TELE]  == 0U);
    assert(hw->camcc_regs[(CAMCC_PLL3_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert(hw->camcc_regs[(CAMCC_PLL4_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert((hw->camcc_regs[CAMCC_IFE_0_GDSCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_IFE_1_GDSCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 1U);
    assert(hw->titan_gdscr_writes == 0U && hw->core_ahb_disable_cnt == 0U && hw->gcc_hf_axi_disable_cnt == 0U);

    uint32_t disabled_cam_rails = 0U, protected_rails = 0U;
    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        if ((rails[i].flags & QCOM_CAM_RAIL_FLAG_NEVER_OFF) != 0U) {
            assert(hw->rpmh_rail_disable_cnt[i] == 0U);
            assert(hw->rpmh_rail_enabled[i] == 1U);
            protected_rails++;
        } else {
            assert(hw->rpmh_rail_disable_cnt[i] == 1U);
            assert(hw->rpmh_rail_enabled[i] == 0U);
            disabled_cam_rails++;
        }
    }
    assert(protected_rails == 6U && disabled_cam_rails == 11U);

    /* Idle resume cleanly restores all 11 camera-only rails, MM0 >= 0x0C00, AVDD GPIOs HIGH, resets HIGH! */
    assert(qcom_cam_hw_idle_resume(&ops, &ps) == 0);
    assert(ps.mm0_bcm_vote == SM8550_CAM_BCM_MM0_MIN_FLOOR);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_AVDD1_WIDE] == 2U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_AVDD2_WIDE] == 2U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_VANA_ULTRA] == 2U);
    assert(hw->tlmm_io[FUXI_CAM_GPIO_VANA_TELE]  == 2U);
    for (uint32_t i = 0U; i < QCOM_CAM_RAIL_COUNT; i++) {
        assert(hw->rpmh_rail_enabled[i] == 1U);
    }

    /* 8. P0-4 Dynamic QcomCamIfe780Route Clock/GDSC Refcounting (Prevents unclocked CSID2 SError panic!):
     *    Start Wide (Full IFE0/CSID0) + Ultra (Full IFE2/CSID2), then stop Wide:
     *    CAMCC_CSID_CBCR & CAMCC_CSID_CSIPHY_RX_CBCR MUST stay ON for Ultra's CSID2, and stopping Ultra
     *    MUST cleanly disable IFE2 + PLL5 + CSID CBCRs with zero leaks! */
    hw->camcc_regs[CAMCC_CSID_CBCR / 4U]           = 0U;
    hw->camcc_regs[CAMCC_CSID_CSIPHY_RX_CBCR / 4U] = 0U;
    assert(qcom_cam_hw_sensor_power_get_ex(&ops, &ps, 0U, 0) == 0);
    assert(qcom_cam_hw_ife_route_power_get(&ops, &ps, 0, 0U, 0, 0U, QCOM_CAM_CLK_SVS) == 0);
    assert(ps.ref_csid_clks == 1U && ps.ref_ife_gdsc[0] == 1U);
    assert((hw->camcc_regs[CAMCC_CSID_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_CSID_CSIPHY_RX_CBCR / 4U] & 1U) == 1U);

    assert(qcom_cam_hw_sensor_power_get_ex(&ops, &ps, 2U, 0) == 0);
    assert(qcom_cam_hw_ife_route_power_get(&ops, &ps, 0, 2U, 0, 0U, QCOM_CAM_CLK_SVS) == 0);
    assert(ps.ref_csid_clks == 2U && ps.ref_ife_gdsc[0] == 1U && ps.ref_ife_gdsc[2] == 1U);
    assert((hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 0U); /* IFE2 ON */

    /* Stop Wide: IFE0 turns OFF, but CSID CBCRs & IFE2 STAY ON for active Ultra (CSID2)! */
    qcom_cam_hw_ife_route_power_put(&ops, &ps, 0, 0U, 0, 0U);
    qcom_cam_hw_sensor_power_put_ex(&ops, &ps, 0U, 0);
    assert(ps.ref_ife_gdsc[0] == 0U && (hw->camcc_regs[CAMCC_IFE_0_GDSCR / 4U] & 1U) == 1U);
    assert(ps.ref_ife_gdsc[2] == 1U && (hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 0U);
    assert(ps.ref_csid_clks == 1U);
    assert((hw->camcc_regs[CAMCC_CSID_CBCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_CSID_CSIPHY_RX_CBCR / 4U] & 1U) == 1U);

    /* idle_collapse MUST refuse to kill clocks while Ultra's CSID2/IFE2 route is active! */
    qcom_cam_hw_idle_collapse(&ops, &ps);
    assert((hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 0U);
    assert((hw->camcc_regs[CAMCC_CSID_CBCR / 4U] & 1U) == 1U);

    /* Stop Ultra: IFE2 + PLL5 + CSID CBCRs cleanly disable (zero leak!) */
    qcom_cam_hw_ife_route_power_put(&ops, &ps, 0, 2U, 0, 0U);
    qcom_cam_hw_sensor_power_put_ex(&ops, &ps, 2U, 0);
    assert(ps.ref_ife_gdsc[2] == 0U && (hw->camcc_regs[CAMCC_IFE_2_GDSCR / 4U] & 1U) == 1U);
    assert(hw->camcc_regs[(CAMCC_PLL5_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert(ps.ref_csid_clks == 0U);
    assert((hw->camcc_regs[CAMCC_CSID_CBCR / 4U] & 1U) == 0U);
    assert((hw->camcc_regs[CAMCC_CSID_CSIPHY_RX_CBCR / 4U] & 1U) == 0U);

    /* Dual-IFE (IFE0 + IFE1) route power get/put cleanly powers down BOTH IFE0/PLL3 & IFE1/PLL4! */
    assert(qcom_cam_hw_ife_route_power_get(&ops, &ps, 0, 0U, 1, 1U, QCOM_CAM_CLK_TURBO) == 0);
    assert(ps.ref_csid_clks == 1U && ps.ref_ife_gdsc[0] == 1U && ps.ref_ife_gdsc[1] == 1U);
    assert((hw->camcc_regs[CAMCC_IFE_0_GDSCR / 4U] & 1U) == 0U);
    assert((hw->camcc_regs[CAMCC_IFE_1_GDSCR / 4U] & 1U) == 0U);
    qcom_cam_hw_ife_route_power_put(&ops, &ps, 0, 0U, 1, 1U);
    assert(ps.ref_csid_clks == 0U && ps.ref_ife_gdsc[0] == 0U && ps.ref_ife_gdsc[1] == 0U);
    assert((hw->camcc_regs[CAMCC_IFE_0_GDSCR / 4U] & 1U) == 1U);
    assert((hw->camcc_regs[CAMCC_IFE_1_GDSCR / 4U] & 1U) == 1U);
    assert(hw->camcc_regs[(CAMCC_PLL3_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);
    assert(hw->camcc_regs[(CAMCC_PLL4_BASE + CAMCC_PLL_OPMODE) / 4U] == 0U);

    free(hw);
}

/* =========================================================================
 * Part 4: CSID2 + IPP/PPP + QTimer SOF Rollover Guard Tests
 * ========================================================================= */
typedef struct FakeCsid2Hw {
    uint32_t wrapper[6];
    uint32_t regs[0xD00U / 4U];
    int      inject_rollover;
    uint32_t hi_reads;
} FakeCsid2Hw;

static uint32_t csid2_mock_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeCsid2Hw *f = (FakeCsid2Hw *)ctx;
    if (region == QCOM_CAM_REG_CSID_WRAPPER) return (off < 24U) ? f->wrapper[off / 4U] : 0U;
    assert(region == QCOM_CAM_REG_CSID2);
    if (off == CSID780_HW_VERSION) return 0x07080000U;
    if (f->inject_rollover && off == CSID780_PXL_TS_CURR1_SOF(CSID780_IPP_BASE)) {
        f->hi_reads++;
        /* First HI read returns 5; then counter rolls over from 0x5_FFFFFFFF -> 0x6_00000002! */
        return (f->hi_reads == 1U) ? 0x00000005U : 0x00000006U;
    }
    if (f->inject_rollover && off == CSID780_PXL_TS_CURR0_SOF(CSID780_IPP_BASE)) {
        return (f->hi_reads <= 1U) ? 0xFFFFFFFFU : 0x00000002U;
    }
    if (off < 0xD00U) return f->regs[off / 4U];
    return 0U;
}

static void csid2_mock_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeCsid2Hw *f = (FakeCsid2Hw *)ctx;
    if (region == QCOM_CAM_REG_CSID_WRAPPER) {
        if (off < 24U) f->wrapper[off / 4U] = val;
        return;
    }
    assert(region == QCOM_CAM_REG_CSID2);
    if (off < 0xD00U) f->regs[off / 4U] = val;
    if (off == CSID780_RST_CMD) {
        f->regs[CSID780_TOP_IRQ_STATUS / 4U] |= CSID780_TOP_IRQ_RESET_DONE;
    }
    if (off == CSID780_TOP_IRQ_CLEAR)      f->regs[CSID780_TOP_IRQ_STATUS / 4U] &= ~val;
    if (off == CSID780_BUF_DONE_IRQ_CLEAR) f->regs[CSID780_BUF_DONE_IRQ_STATUS / 4U] &= ~val;
    if (off == CSID780_IPP_IRQ_CLEAR)      f->regs[CSID780_IPP_IRQ_STATUS / 4U] &= ~val;
    if (off == CSID780_PPP_IRQ_CLEAR)      f->regs[CSID780_PPP_IRQ_STATUS / 4U] &= ~val;
}

static void test_csid2_ipp_ppp_and_qtimer(void)
{
    FakeCsid2Hw hw;
    memset(&hw, 0, sizeof(hw));
    const QcomCamOps ops = {
        &hw, csid2_mock_rd, csid2_mock_wr, smmu_mock_udelay, NULL, NULL, NULL,
        NULL, NULL, NULL, NULL, NULL, NULL, NULL
    };

    uint32_t ver = 0U;
    assert(qcom_cam_csid_reset_ex(&ops, QCOM_CAM_REG_CSID2, 0, 1, 1, 0U, 0x00000003U, NULL, &ver) == 0);
    assert(ver == 0x07080000U);
    assert((hw.regs[CSID780_TOP_IRQ_MASK / 4U] & (CSID780_TOP_IRQ_IPP | CSID780_TOP_IRQ_PPP))
           == (CSID780_TOP_IRQ_IPP | CSID780_TOP_IRQ_PPP));
    assert(hw.regs[CSID780_BUF_DONE_IRQ_MASK / 4U] == 0x00000003U);

    /* Configure CSID2 IPP for IMX800 3-trio C-PHY RAW10 (decode_format=0x2, TS_EN=1, SOF latch) */
    QcomCamCsidPxlConfig ipp;
    memset(&ipp, 0, sizeof(ipp));
    ipp.csiphy_id     = 2U;
    ipp.lane_cnt      = 3U;
    ipp.lane_assign   = 0x0210U;
    ipp.vc            = 0U;
    ipp.data_type     = CSID780_DT_RAW10;
    ipp.decode_format = CSID780_DECODE_RAW10;
    ipp.is_cphy       = 1U;
    ipp.is_ppp        = 0U;
    ipp.h_crop_en     = 1U;
    ipp.v_crop_en     = 1U;
    ipp.first_pixel   = 0U;
    ipp.last_pixel    = 4383U;
    ipp.first_line    = 0U;
    ipp.last_line     = 2463U;
    assert(qcom_cam_csid_configure_pxl(&ops, QCOM_CAM_REG_CSID2, 2U, &ipp, 1, 1) == 0);
    assert(hw.wrapper[2] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(hw.wrapper[5] == 0U); /* Single-IFE clears DUAL_SYNC_CFG */

    /* Verify exact Xiaomi 13 Dual-IFE CSID_WRAPPER DUAL_SYNC_CFG (0x0201 Master, 0x0103 Slave) */
    qcom_cam_csid_set_wrapper_cfg(&ops, 0U, 1U, 1U);
    qcom_cam_csid_set_wrapper_cfg(&ops, 1U, 2U, 0U);
    assert(hw.wrapper[0] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(hw.wrapper[1] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(hw.wrapper[CSID780_WRAPPER_DUAL_SYNC_CFG(0U) / 4U] == 0x00000201U);
    assert(hw.wrapper[CSID780_WRAPPER_DUAL_SYNC_CFG(1U) / 4U] == 0x00000103U);
    qcom_cam_csid_set_wrapper_cfg(&ops, 0U, 0U, 0U);
    qcom_cam_csid_set_wrapper_cfg(&ops, 1U, 0U, 0U);
    assert(hw.wrapper[CSID780_WRAPPER_DUAL_SYNC_CFG(0U) / 4U] == 0U);
    assert(hw.wrapper[CSID780_WRAPPER_DUAL_SYNC_CFG(1U) / 4U] == 0U);
    assert(hw.regs[CSID780_RX_CFG0 / 4U] == 0x01302102U);
    assert(hw.regs[CSID780_RX_CFG1 / 4U] == (CSID780_RX_CFG1_MISR_EN | CSID780_RX_CFG1_ECC_EN));
    assert(hw.regs[CSID780_RX_IRQ_MASK / 4U] == CSID780_RX_IRQ_ERR_MASK);
    /* Verified exact IPP CFG0 word from camera.ko cam_ife_csid_ver2_init_config_pxl_path:
     *   EN(31) | DT=0x2B(21:16) | RAW10=0x2(15:12) | TS_STB_SOF=0x2(9:8) | TS_EN(6) = 0x802B2240 */
    assert(hw.regs[CSID780_PXL_CFG0(CSID780_IPP_BASE) / 4U] == 0x802B2240U);
    assert(hw.regs[CSID780_PXL_CFG1(CSID780_IPP_BASE) / 4U] ==
           (CSID780_PXL_CFG1_PXL_EN | CSID780_PXL_CFG1_H_CROP_EN | CSID780_PXL_CFG1_V_CROP_EN | CSID780_PXL_CFG1_DROP_H_EN));
    assert(hw.regs[CSID780_PXL_FMT_MEAS_CFG0(CSID780_IPP_BASE) / 4U] == CSID780_PXL_FMT_MEAS_CFG0_EN);
    assert(hw.regs[CSID780_PXL_FMT_MEAS_CFG1(CSID780_IPP_BASE) / 4U] == ((2464U << 16) | 4384U));
    assert(hw.regs[CSID780_PXL_CTRL(CSID780_IPP_BASE) / 4U] == CSID780_PXL_CTRL_RESUME_FRAME);
    assert(hw.regs[CSID780_RX_CAPTURE_CTRL / 4U] == 0x02B002B5U);
    assert(hw.regs[CSID780_PXL_EPOCH_IRQ_CFG(CSID780_IPP_BASE) / 4U] == (1231U << 16));
    assert(hw.regs[CSID780_PXL_CAMIF_FRM_CFG(CSID780_IPP_BASE) / 4U] == 0U);
    assert(hw.regs[CSID780_PXL_FRM_DROP_PAT(CSID780_IPP_BASE) / 4U] == 0U);
    assert(hw.regs[CSID780_RUP_AUP_CMD / 4U] == CSID780_RUP_AUP_IPP);

    /* Configure PPP (+0x0B00) for PDAF DT=0x30 without overwriting RX_CFG0 */
    QcomCamCsidPxlConfig ppp = ipp;
    ppp.is_ppp     = 1U;
    ppp.data_type  = CSID780_DT_PDAF;
    ppp.last_pixel = 1023U;
    ppp.last_line  = 615U;
    assert(qcom_cam_csid_configure_pxl(&ops, QCOM_CAM_REG_CSID2, 2U, &ppp, 0, 1) == 0);
    assert(hw.regs[CSID780_PXL_CFG0(CSID780_PPP_BASE) / 4U] == 0x80302240U);

    /* Combined atomic RUP_AUP_CMD for IPP + PPP + RDI0 */
    qcom_cam_csid_rup_aup_ex(&ops, QCOM_CAM_REG_CSID2, 1, 1, 0x01U);
    assert(hw.regs[CSID780_RUP_AUP_CMD / 4U] == (CSID780_RUP_AUP_IPP | CSID780_RUP_AUP_PPP | CSID780_RUP_AUP_RDI(0U)));
    assert(hw.regs[CSID780_RUP_AUP_CMD / 4U] == 0x00150015U);

    /* IPP/PPP IRQ demux */
    hw.regs[CSID780_TOP_IRQ_STATUS / 4U]      = CSID780_TOP_IRQ_IPP | CSID780_TOP_IRQ_PPP;
    hw.regs[CSID780_IPP_IRQ_STATUS / 4U]      = CSID780_PATH_IRQ_SOF | CSID780_PATH_IRQ_EPOCH0 | CSID780_PATH_IRQ_RUP_DONE;
    hw.regs[CSID780_PPP_IRQ_STATUS / 4U]      = CSID780_PATH_IRQ_RUP_DONE;
    hw.regs[CSID780_BUF_DONE_IRQ_STATUS / 4U] = 0x00000001U;
    QcomCamCsidIrqEvent cev;
    assert(qcom_cam_csid_handle_irq_ex(&ops, QCOM_CAM_REG_CSID2, 0, 1, 1, 0U, &cev) == 1);
    assert(cev.ipp_sof == 1 && cev.ipp_epoch0 == 1 && cev.ipp_rup_done == 1 && cev.ppp_rup_done == 1);
    assert(cev.rup_done == 1 && cev.buf_done == 1);

    /* 64-bit QTimer SOF readback WITH hi/lo 32-bit rollover guard! */
    hw.inject_rollover = 1;
    hw.hi_reads = 0U;
    hw.regs[CSID780_PXL_TS_PREV0_SOF(CSID780_IPP_BASE) / 4U] = 0xFFF63C00U;
    hw.regs[CSID780_PXL_TS_PREV1_SOF(CSID780_IPP_BASE) / 4U] = 0x00000005U;
    uint64_t curr_sof = 0ULL, prev_sof = 0ULL;
    assert(qcom_cam_csid_read_sof_qtimer(&ops, QCOM_CAM_REG_CSID2, QCOM_CAM_CSID_PATH_IPP,
                                         &curr_sof, &prev_sof) == 0);
    /* Must NOT tear into 0x5_00000002 or 0x6_FFFFFFFF — must read clean post-rollover 0x6_00000002! */
    assert(curr_sof == 0x0000000600000002ULL);
    assert(prev_sof == 0x00000005FFF63C00ULL);
    assert(curr_sof - prev_sof == 640002ULL);

    /* RDI0 EOF QTimer check */
    hw.inject_rollover = 0;
    hw.regs[CSID780_RDI_TS_CURR0_EOF(0U) / 4U] = 0x12345678U;
    hw.regs[CSID780_RDI_TS_CURR1_EOF(0U) / 4U] = 0x0000000AU;
    uint64_t rdi_eof = 0ULL;
    assert(qcom_cam_csid_read_eof_qtimer(&ops, QCOM_CAM_REG_CSID2, QCOM_CAM_CSID_PATH_RDI0,
                                         &rdi_eof, NULL) == 0);
    assert(rdi_eof == 0x0000000A12345678ULL);

    /* Exact 19.2 MHz QTimer -> ns conversion */
    assert(qcom_cam_csid_qtimer_to_ns(192ULL) == 10000ULL);
    assert(qcom_cam_csid_qtimer_to_ns(19200000ULL) == 1000000000ULL);
    assert(qcom_cam_csid_qtimer_to_ns(640000ULL) == 33333333ULL);
    assert(qcom_cam_csid_qtimer_to_ns(320000ULL) == 16666666ULL);
    assert(qcom_cam_csid_qtimer_to_ns(192000000000ULL) == 10000000000000ULL); /* No 64-bit overflow at >10,000 s */

    qcom_cam_csid_stop_pxl(&ops, QCOM_CAM_REG_CSID2, 0, 0);
    assert((hw.regs[CSID780_PXL_CFG0(CSID780_IPP_BASE) / 4U] & CSID780_PXL_CFG0_EN) == 0U);
    assert(hw.regs[CSID780_RUP_AUP_CMD / 4U] == CSID780_RUP_AUP_IPP);
}

int main(void)
{
    test_smmu_4cb_driver();
    test_cdm21_engine_and_builder();
    test_camnoc_qos_clocks_and_mm0();
    test_csid2_ipp_ppp_and_qtimer();
    printf("PASS cam_smmu_cdm_host\n");
    return 0;
}
