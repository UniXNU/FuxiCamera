/*
 * QcomCamSmmu.h - Self-contained SM8550 Titan 780 4-CB Stage-1 AArch64 4 KiB SMMUv2 driver.
 *
 * Implements the 4 dedicated HLOS CAMSS Context Banks on apps_smmu (0x15000000):
 *   - CB_IFE  (SIDs 0x0800, 0x0820)                  : 36-bit IAS (T0SZ=28), IFE0..2 / IFE_LITE0..1 / SFE0..1
 *   - CB_ICP  (SIDs 0x1800, 0x1820, 0x1840, 0x1880, 0x18C0) : 36-bit IAS (T0SZ=28), ICP / IPE0 / BPS / CRE / QDSS
 *   - CB_CDM  (SID  0x1860)                          : 32-bit IAS (T0SZ=32), RT-CDM0..4
 *   - CB_JPEG (SID  0x18A0)                          : 32-bit IAS (T0SZ=32), JPEG ENC0 / JPEG DMA0
 *
 * Verified verbatim from kalama-camera.dtsi, camera.ko, live Xiaomi 13 TWRP mmio_ro8.ko,
 * and UniXNU ArmSmmu4K* / IrisMmu.c.
 * Exact SM8550 CB_ICP/CAMSS Stage-1 table-walk encoding: IRGN0=1, ORGN0=1, SH0=3 (0x0080351C),
 * with explicit clean_pt_page (dc civac + dsb sy) retained on every modified page-table page.
 */
#ifndef QCOM_CAM_SMMU_H
#define QCOM_CAM_SMMU_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- SMMUv2 Global & Context-Bank Register Offsets (apps_smmu @ 0x15000000) ---- */
#define QCOM_CAM_SMMU_GR0_SCR0          0x0000U
#define QCOM_CAM_SMMU_GR0_IDR0          0x0020U
#define QCOM_CAM_SMMU_GR0_IDR1          0x0024U
#define QCOM_CAM_SMMU_GR0_IDR2          0x0028U
#define QCOM_CAM_SMMU_GR0_GFAR_LO       0x0040U
#define QCOM_CAM_SMMU_GR0_GFAR_HI       0x0044U
#define QCOM_CAM_SMMU_GR0_GFSR          0x0048U
#define QCOM_CAM_SMMU_GR0_GFSYNR0       0x0050U
#define QCOM_CAM_SMMU_GR0_SMR(n)        (0x0800U + 4U * (n))
#define QCOM_CAM_SMMU_GR0_S2CR(n)       (0x0C00U + 4U * (n))

#define QCOM_CAM_SMMU_SCR0_CLIENTPD     (1U << 0)
#define QCOM_CAM_SMMU_SCR0_USFCFG       (1U << 10)
#define QCOM_CAM_SMMU_IDR0_EXIDS        (1U << 8)
#define QCOM_CAM_SMMU_IDR0_SMS          (1U << 27)
#define QCOM_CAM_SMMU_IDR0_S1TS         (1U << 30)
#define QCOM_CAM_SMMU_IDR1_PAGESIZE_64K (1U << 31)
#define QCOM_CAM_SMMU_IDR2_PTFS_4KB     (1U << 12)
#define QCOM_CAM_SMMU_FSR_FAULT_MASK    0xC00001FEU
#define QCOM_CAM_SMMU_TCR2_TBI_MASK     0x00000060U

#define QCOM_CAM_SMMU_SMR_VALID         (1U << 31)
#define QCOM_CAM_SMMU_SMR_ID_MASK       0x00007FFFU
#define QCOM_CAM_SMMU_SMR_MASK_SHIFT    16U

#define QCOM_CAM_SMMU_S2CR_TYPE_SHIFT   16U
#define QCOM_CAM_SMMU_S2CR_TYPE_MASK    (3U << 16)
#define QCOM_CAM_SMMU_S2CR_TYPE_TRANS   0U
#define QCOM_CAM_SMMU_S2CR_TYPE_BYPASS  1U
#define QCOM_CAM_SMMU_S2CR_TYPE_FAULT   2U
#define QCOM_CAM_SMMU_S2CR_SHCFG_NSH    (3U << 8) /* 0x00000300: exact live Xiaomi 13 SM8550 S2CR */
#define QCOM_CAM_SMMU_S2CR_CBNDX_MASK   0x000000FFU

/* GR1 offsets (relative to gr1_base = page_size) */
#define QCOM_CAM_SMMU_GR1_CBAR(cb)      (0x0000U + 4U * (cb))
#define QCOM_CAM_SMMU_GR1_CBA2R(cb)     (0x0800U + 4U * (cb))
#define QCOM_CAM_SMMU_CBAR_S1_DEFAULT   0x0001F300U /* TYPE=1 (Stage-1), MEMATTR=0xF, BPSHCFG=3 */
#define QCOM_CAM_SMMU_CBA2R_VA64        0x00000001U

/* Context-Bank local offsets (relative to cb_base = (num_page + cb_idx) * page_size) */
#define QCOM_CAM_SMMU_CB_SCTLR          0x0000U
#define QCOM_CAM_SMMU_CB_TCR2           0x0010U
#define QCOM_CAM_SMMU_CB_TTBR0_LO       0x0020U
#define QCOM_CAM_SMMU_CB_TTBR0_HI       0x0024U
#define QCOM_CAM_SMMU_CB_TTBR1_LO       0x0028U
#define QCOM_CAM_SMMU_CB_TTBR1_HI       0x002CU
#define QCOM_CAM_SMMU_CB_TCR            0x0030U
#define QCOM_CAM_SMMU_CB_MAIR0          0x0038U
#define QCOM_CAM_SMMU_CB_MAIR1          0x003CU
#define QCOM_CAM_SMMU_CB_FSR            0x0058U
#define QCOM_CAM_SMMU_CB_FAR_LO         0x0060U
#define QCOM_CAM_SMMU_CB_FAR_HI         0x0064U
#define QCOM_CAM_SMMU_CB_FSYNR0         0x0068U
#define QCOM_CAM_SMMU_CB_FSYNR1         0x006CU
#define QCOM_CAM_SMMU_CB_TLBIASID       0x0610U
#define QCOM_CAM_SMMU_CB_TLBIALL        0x0618U
#define QCOM_CAM_SMMU_CB_TLBIVAL_LO     0x0620U
#define QCOM_CAM_SMMU_CB_TLBIVAL_HI     0x0624U
#define QCOM_CAM_SMMU_CB_TLBSYNC        0x07F0U
#define QCOM_CAM_SMMU_CB_TLBSTATUS      0x07F4U

/* Verified Stage-1 non-stall, non-fatal, non-coherent table-walk control encodings */
#define QCOM_CAM_SMMU_SCTLR_M           (1U << 0)
#define QCOM_CAM_SMMU_SCTLR_TRE         (1U << 1)
#define QCOM_CAM_SMMU_SCTLR_AFE         (1U << 2)
#define QCOM_CAM_SMMU_SCTLR_CFRE        (1U << 5)
#define QCOM_CAM_SMMU_SCTLR_CFIE        (1U << 6)
#define QCOM_CAM_SMMU_SCTLR_CFCFG       (1U << 7)  /* 0 = terminate (stall-disable) */
#define QCOM_CAM_SMMU_SCTLR_HUPCF       (1U << 8)  /* 1 = continue after fault (non-fatal) */
#define QCOM_CAM_SMMU_SCTLR_ASIDPNE     (1U << 12)
#define QCOM_CAM_SMMU_SCTLR_ENABLE      0x00001127U /* M|TRE|AFE|CFRE|HUPCF|ASIDPNE, CFIE=0 (no CB fault SPIs), CFCFG=0 */
#define QCOM_CAM_SMMU_SCTLR_VERIFY_MASK 0x000001E7U /* Tolerates MMU-500 ASIDPNE readback=0 */

#define QCOM_CAM_SMMU_MAIR0_VALUE       0xF404FF44U /* Exact Xiaomi 13 SM8550 CB_ICP MAIR0 (idx0=0x44 NC, idx1=0xFF WB-RWA) */
#define QCOM_CAM_SMMU_MAIR1_VALUE       0x0000EFE4U /* Exact Xiaomi 13 SM8550 CB_ICP MAIR1 */
#define QCOM_CAM_SMMU_TCR_36BIT_NC      0x0080351CU /* TG1=0, EPD1=1, TG0=0, SH0=3(IS), ORGN0=1, IRGN0=1, T0SZ=28 (live golden) */
#define QCOM_CAM_SMMU_TCR_32BIT_NC      0x00803520U /* TG1=0, EPD1=1, TG0=0, SH0=3(IS), ORGN0=1, IRGN0=1, T0SZ=32 (live golden) */

/* ARMv8 LPAE 4 KiB Descriptor Encodings */
#define QCOM_CAM_SMMU_PAGE_SIZE         4096ULL
#define QCOM_CAM_SMMU_PAGE_MASK         4095ULL
#define QCOM_CAM_SMMU_PTE_ADDR_MASK     0x0000FFFFFFFFF000ULL
#define QCOM_CAM_SMMU_PTE_TABLE         0x0000000000000003ULL
#define QCOM_CAM_SMMU_PTE_LEAF_BASE     0x0000000000000C03ULL /* nG(11)|AF(10)|ValidPage(1:0) */
#define QCOM_CAM_SMMU_PTE_ATTR_NC_OS    0x0000000000000200ULL /* AttrIndx=0(0x44), SH=2(OS) */
#define QCOM_CAM_SMMU_PTE_ATTR_WB_IS    0x0000000000000304ULL /* AttrIndx=1(0xFF), SH=3(IS) */
#define QCOM_CAM_SMMU_PTE_AP_RW_UNPRIV  0x0000000000000040ULL /* AP[2:1]=01 */
#define QCOM_CAM_SMMU_PTE_AP_RO_UNPRIV  0x00000000000000C0ULL /* AP[2:1]=11 */
#define QCOM_CAM_SMMU_PTE_XN_BOTH       0x0060000000000000ULL /* UXN(54)|PXN(53) */

/* Precomputed canonical RW non-exec leaf attribute masks (for audit & unit tests) */
#define QCOM_CAM_SMMU_LEAF_RW_NC_OS     0x0060000000000E43ULL
#define QCOM_CAM_SMMU_LEAF_RW_WB_IS     0x0060000000000F47ULL

/* ---- SM8550 CAMSS Non-Secure Stream-IDs (kalama-camera.dtsi:1237-1359) ---- */
#define QCOM_CAM_SMMU_SID_IFE0          0x0800U
#define QCOM_CAM_SMMU_SID_IFE1          0x0820U
#define QCOM_CAM_SMMU_SID_ICP0          0x1800U
#define QCOM_CAM_SMMU_SID_ICP_QDSS      0x1820U
#define QCOM_CAM_SMMU_SID_ICP1          0x1840U
#define QCOM_CAM_SMMU_SID_CDM           0x1860U
#define QCOM_CAM_SMMU_SID_ICP2          0x1880U
#define QCOM_CAM_SMMU_SID_JPEG          0x18A0U
#define QCOM_CAM_SMMU_SID_ICP3          0x18C0U
#define QCOM_CAM_SMMU_SID_COUNT         9U

/* ---- Exact CB_ICP / Shared IOVA Sub-Region Layout (kalama-camera.dtsi:1296-1337) ---- */
#define QCOM_CAM_SMMU_IFE_IO_BASE       0x000000100000ULL
#define QCOM_CAM_SMMU_IFE_IO_SIZE       0x0000BFF00000ULL /* Private IFE-only below ICP 0xC000_0000 */
#define QCOM_CAM_SMMU_ICP_FW_BASE       0x0000C0000000ULL
#define QCOM_CAM_SMMU_ICP_FW_SIZE       0x000000700000ULL /* 7 MiB fw_uncached */
#define QCOM_CAM_SMMU_ICP_QDSS_BASE     0x0000C0700000ULL
#define QCOM_CAM_SMMU_ICP_QDSS_SIZE     0x000000100000ULL /* 1 MiB qdss -> PA 0x16790000 */
#define QCOM_CAM_SMMU_ICP_QDSS_PA       0x000016790000ULL
#define QCOM_CAM_SMMU_ICP_SHARED_BASE   0x0000C0800000ULL
#define QCOM_CAM_SMMU_ICP_SHARED_SIZE   0x000038400000ULL /* 900 MiB shared (0xC080_0000..0xF8BF_FFFF), live Xiaomi 13 golden */
#define QCOM_CAM_SMMU_ICP_SHARED_GRAN   0x000000010000ULL /* 64 KiB (camera.ko cam_smmu_setup_cb) */
#define QCOM_CAM_SMMU_ICP_IO32_BASE     0x0000F8C00000ULL /* Exact Xiaomi 13 golden IO1 base */
#define QCOM_CAM_SMMU_ICP_IO32_SIZE     0x000007300000ULL /* 115 MiB 32-bit io fast-slot (0xF8C0_0000..0xFFEF_FFFF) */
#define QCOM_CAM_SMMU_ICP_IO40_BASE     0x000100000000ULL
#define QCOM_CAM_SMMU_ICP_IO40_SIZE     0x000100000000ULL /* 4 GiB 40-bit spill (0x1_0000_0000..0x1_FFFF_FFFF) */
#define QCOM_CAM_SMMU_ICP_VA_LIMIT      0x001000000000ULL /* 36 bits: TCR T0SZ=28 */
#define QCOM_CAM_SMMU_CDM_IO_BASE       0x000000100000ULL
#define QCOM_CAM_SMMU_CDM_IO_SIZE       0x0000FFE00000ULL /* 32-bit CDM aperture */
#define QCOM_CAM_SMMU_JPEG_IO_BASE      0x000000100000ULL
#define QCOM_CAM_SMMU_JPEG_IO_SIZE      0x0000FFE00000ULL /* 32-bit JPEG aperture */

/* Selective TLBIVAL vs TLBIASID page threshold */
#define QCOM_CAM_SMMU_TLBIVAL_MAX_PAGES 512ULL

/* Static capacities (freestanding zero-malloc kernel design) */
#define QCOM_CAM_SMMU_MAX_PT_PAGES      2048U /* 2 MiB each; 4 GiB of surfaces and buffers per context bank */
#define QCOM_CAM_SMMU_PT_HASH_SIZE      4096U /* power of 2 >= 2 * MAX_PT_PAGES */
#define QCOM_CAM_SMMU_MAX_INTERVALS     128U

/* Error codes */
#define QCOM_CAM_SMMU_OK                0
#define QCOM_CAM_SMMU_ERR_ARG          -1
#define QCOM_CAM_SMMU_ERR_GLOBAL_BYPASS -2
#define QCOM_CAM_SMMU_ERR_CAPS         -3
#define QCOM_CAM_SMMU_ERR_NO_FREE_CB   -4
#define QCOM_CAM_SMMU_ERR_NO_FREE_SMR  -5
#define QCOM_CAM_SMMU_ERR_SID_CONFLICT -6
#define QCOM_CAM_SMMU_ERR_LOCK         -7
#define QCOM_CAM_SMMU_ERR_NOMEM        -8
#define QCOM_CAM_SMMU_ERR_RANGE        -9
#define QCOM_CAM_SMMU_ERR_OVERLAP      -10
#define QCOM_CAM_SMMU_ERR_VERIFY       -11
#define QCOM_CAM_SMMU_ERR_TLBSYNC      -12

typedef enum QcomCamSmmuCbId {
    QCOM_CAM_SMMU_CB_IFE   = 0,
    QCOM_CAM_SMMU_CB_ICP   = 1,
    QCOM_CAM_SMMU_CB_CDM   = 2,
    QCOM_CAM_SMMU_CB_JPEG  = 3,
    QCOM_CAM_SMMU_CB_COUNT = 4
} QcomCamSmmuCbId;

#define QCOM_CAM_SMMU_CB_MASK_IFE       (1U << QCOM_CAM_SMMU_CB_IFE)
#define QCOM_CAM_SMMU_CB_MASK_ICP       (1U << QCOM_CAM_SMMU_CB_ICP)
#define QCOM_CAM_SMMU_CB_MASK_CDM       (1U << QCOM_CAM_SMMU_CB_CDM)
#define QCOM_CAM_SMMU_CB_MASK_JPEG      (1U << QCOM_CAM_SMMU_CB_JPEG)

typedef enum QcomCamSmmuMemAttr {
    QCOM_CAM_SMMU_MEM_NC_OS = 0, /* MAIR idx 0 (0x44), SH=2 (Outer-Shareable) - IOSurface / ICP FW / QDSS */
    QCOM_CAM_SMMU_MEM_WB_IS = 1  /* MAIR idx 1 (0xFF), SH=3 (Inner-Shareable) - HFI / CDM / Stats / TP10 Ring */
} QcomCamSmmuMemAttr;

#define QCOM_CAM_SMMU_PERM_READ         (1U << 0)
#define QCOM_CAM_SMMU_PERM_WRITE        (1U << 1)
#define QCOM_CAM_SMMU_PERM_EXEC         (1U << 2)
#define QCOM_CAM_SMMU_PERM_RW           (QCOM_CAM_SMMU_PERM_READ | QCOM_CAM_SMMU_PERM_WRITE)

typedef enum QcomCamSmmuPoolId {
    QCOM_CAM_SMMU_POOL_IFE_IO       = 0, /* 0x0010_0000 .. 0xBFFF_FFFF (IFE-only) */
    QCOM_CAM_SMMU_POOL_SHARED_ICP   = 1, /* 0xC080_0000 .. 0xE07F_FFFF (512 MiB, 64 KiB gran, IFE+ICP shared) */
    QCOM_CAM_SMMU_POOL_SURFACE_IO32 = 2, /* 0xE080_0000 .. 0xFFEF_FFFF (503 MiB 32-bit io fast-slot, IFE+ICP) */
    QCOM_CAM_SMMU_POOL_SURFACE_IO40 = 3, /* 0x1_0000_0000 .. 0x1_FFFF_FFFF (4 GiB 40-bit spill, IFE+ICP) */
    QCOM_CAM_SMMU_POOL_CDM_IO       = 4, /* 0x0010_0000 .. 0xFFEF_FFFF (32-bit CB_CDM) */
    QCOM_CAM_SMMU_POOL_JPEG_IO      = 5, /* 0x0010_0000 .. 0xFFEF_FFFF (32-bit CB_JPEG) */
    QCOM_CAM_SMMU_POOL_COUNT        = 6,
    QCOM_CAM_SMMU_POOL_SURFACE_AUTO = 0xFFU /* The official io region: SURFACE_IO32, then SURFACE_IO40 */
} QcomCamSmmuPoolId;

/* Platform page-table memory callbacks (clean_pt_page is MANDATORY for apps_smmu non-coherent walks). */
typedef struct QcomCamSmmuMemOps {
    void *ctx;
    int  (*alloc_pt_page)(void *ctx, void **out_va, uint64_t *out_pa);
    void (*free_pt_page)(void *ctx, void *va, uint64_t pa);
    void (*clean_pt_page)(void *ctx, void *va, uint64_t pa, size_t len);
} QcomCamSmmuMemOps;

typedef struct QcomCamSmmuSgSeg {
    uint64_t pa;
    uint64_t len;
} QcomCamSmmuSgSeg;

typedef struct QcomCamSmmuFaultInfo {
    uint32_t fsr;
    uint64_t far;
    uint32_t fsynr0;
    uint32_t fsynr1;
    uint32_t cb_idx;
    uint16_t asid;
    uint8_t  fault_active;
    uint8_t  pad;
} QcomCamSmmuFaultInfo;

typedef struct QcomCamSmmuPtPage {
    void    *va;
    uint64_t pa;
} QcomCamSmmuPtPage;

typedef struct QcomCamSmmuInterval {
    uint64_t start;
    uint64_t len;
} QcomCamSmmuInterval;

typedef struct QcomCamSmmuIovaPool {
    uint64_t            base;
    uint64_t            size;
    uint64_t            min_granularity;
    uint32_t            free_count;
    uint32_t            pad;
    QcomCamSmmuInterval free_list[QCOM_CAM_SMMU_MAX_INTERVALS];
} QcomCamSmmuIovaPool;

typedef struct QcomCamSmmuDomain {
    uint8_t          active;
    uint8_t          cb_idx;
    uint8_t          input_bits;
    uint8_t          pad0;
    uint16_t         asid;
    uint16_t         pt_count;
    uint32_t         cb_mmio_base;
    uint32_t         mapped_pages;
    uint64_t         root_pa;
    uint64_t        *root_va;
    uint64_t         tlbival_ops;
    uint64_t         tlbiasid_ops;
    uint64_t         tlbsync_ops;
    uint64_t         clean_ops;
    QcomCamSmmuPtPage pt_pages[QCOM_CAM_SMMU_MAX_PT_PAGES];
    uint16_t         pt_hash[QCOM_CAM_SMMU_PT_HASH_SIZE]; /* index + 1 (0 = empty) */
} QcomCamSmmuDomain;

typedef struct QcomCamSmmu {
    const QcomCamOps        *ops;
    const QcomCamSmmuMemOps *mem;
    uint32_t                 page_size;
    uint32_t                 num_page;
    uint32_t                 num_cb;
    uint32_t                 num_smr;
    uint8_t                  ias_bits;
    uint8_t                  oas_bits;
    uint8_t                  oas_code;
    uint8_t                  initialized;
    uint16_t                 sid_smr_slot[QCOM_CAM_SMMU_SID_COUNT];
    uint16_t                 pad0;
    QcomCamSmmuDomain        domains[QCOM_CAM_SMMU_CB_COUNT];
    QcomCamSmmuIovaPool      pools[QCOM_CAM_SMMU_POOL_COUNT];
} QcomCamSmmu;

/* Lifecycle */
int  qcom_cam_smmu_init(QcomCamSmmu *smmu, const QcomCamOps *ops, const QcomCamSmmuMemOps *mem);
void qcom_cam_smmu_teardown(QcomCamSmmu *smmu);

/* Scatter-gather coalescing & PTE encoding helpers */
size_t   qcom_cam_smmu_coalesce_sg(const QcomCamSmmuSgSeg *in_segs, size_t in_cnt,
                                   QcomCamSmmuSgSeg *out_segs, size_t max_out);
uint64_t qcom_cam_smmu_leaf_pte(uint64_t pa, QcomCamSmmuMemAttr attr, uint32_t perms);

/* Interval IOVA allocator */
int  qcom_cam_smmu_alloc_iova(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t bytes,
                              uint64_t align, uint64_t *out_iova);
int  qcom_cam_smmu_free_iova(QcomCamSmmu *smmu, uint32_t pool_id, uint64_t iova, uint64_t bytes);

/* Mapping & Unmapping APIs */
int  qcom_cam_smmu_map_fixed(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova,
                             uint64_t pa, uint64_t bytes, QcomCamSmmuMemAttr attr, uint32_t perms);
int  qcom_cam_smmu_map_icp_qdss(QcomCamSmmu *smmu);
int  qcom_cam_smmu_map_icp_fw(QcomCamSmmu *smmu, uint64_t fw_pa, uint64_t fw_bytes);
int  qcom_cam_smmu_map_sg_at(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova,
                             const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                             QcomCamSmmuMemAttr attr, uint32_t perms);
int  qcom_cam_smmu_map_sg(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint32_t pool_id,
                          const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                          QcomCamSmmuMemAttr attr, uint32_t perms,
                          uint64_t *out_iova, uint64_t *out_bytes);
int  qcom_cam_smmu_map_sg_shared(QcomCamSmmu *smmu, uint32_t cb_mask, uint32_t pool_id,
                                 const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                                 QcomCamSmmuMemAttr attr, uint32_t perms,
                                 uint64_t *out_iova, uint64_t *out_bytes);
int  qcom_cam_smmu_unmap(QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id, uint64_t iova, uint64_t bytes);
int  qcom_cam_smmu_unmap_and_free(QcomCamSmmu *smmu, uint32_t cb_mask, uint32_t pool_id,
                                  uint64_t iova, uint64_t bytes);

/* Fault inspection & page-table walk verification */
int  qcom_cam_smmu_read_fault(const QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id,
                              int clear_fault, QcomCamSmmuFaultInfo *out);
int  qcom_cam_smmu_walk_iova(const QcomCamSmmu *smmu, QcomCamSmmuCbId cb_id,
                             uint64_t iova, uint64_t *out_pa, uint64_t *out_pte);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_SMMU_H */
