/*
 * QcomCamVfe.h - Qualcomm SM8550 Titan 780 VFE_LITE (Gen3) write-master DMA engine.
 *
 * Aligns 1:1 with Linux drivers/media/platform/qcom/camss/camss-vfe-gen3.c.
 */
#ifndef QCOM_CAM_VFE_H
#define QCOM_CAM_VFE_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VFE780_LITE_BUS_BASE               0x0200U
#define VFE780_FULL_BUS_BASE               0x0C00U
#define VFE780_BUS_BASE(is_lite)           ((is_lite) ? VFE780_LITE_BUS_BASE : VFE780_FULL_BUS_BASE)

#define VFE780_LITE_RDI0_WM                0U  /* VFE_LITE_BASE + 0x0400 */
#define VFE780_LITE_RDI1_WM                1U  /* VFE_LITE_BASE + 0x0500 */
#define VFE780_FULL_RDI0_WM                23U /* VFE_BASE + 0x2500 (RAW10) */
#define VFE780_FULL_RDI1_WM                24U /* VFE_BASE + 0x2600 (PDAF) */
#define VFE780_FULL_RDI2_WM                25U /* VFE_BASE + 0x2700 */
#define VFE780_RDI_WM(is_lite, rdi)        ((uint8_t)(((is_lite) ? 0U : 23U) + (rdi)))

#define VFE780_BUS_WM_CGC_OVERRIDE_EX(l)   (VFE780_BUS_BASE(l) + 0x008U)
#define VFE780_WM_CGC_OVERRIDE_ALL         0x07FFFFFFU
#define VFE780_BUS_WM_TEST_BUS_CTRL_EX(l)  (VFE780_BUS_BASE(l) + 0x0DCU)

#define VFE780_BUS_WM_CFG_EX(l, n)         (VFE780_BUS_BASE(l) + 0x200U + 0x100U * (n))
#define VFE780_WM_CFG_EN                   (1U << 0)
#define VFE780_WM_CFG_MODE                 (1U << 16)
#define VFE780_BUS_WM_IMAGE_ADDR_EX(l, n)  (VFE780_BUS_BASE(l) + 0x204U + 0x100U * (n))
#define VFE780_BUS_WM_FRAME_INCR_EX(l, n)  (VFE780_BUS_BASE(l) + 0x208U + 0x100U * (n))
#define VFE780_BUS_WM_IMAGE_CFG_0_EX(l, n) (VFE780_BUS_BASE(l) + 0x20CU + 0x100U * (n))
#define VFE780_WM_IMAGE_CFG_DEFAULT        0xFFFFU
#define VFE780_BUS_WM_IMAGE_CFG_2_EX(l, n) (VFE780_BUS_BASE(l) + 0x214U + 0x100U * (n))
#define VFE780_BUS_WM_PACKER_CFG_EX(l, n)  (VFE780_BUS_BASE(l) + 0x218U + 0x100U * (n))
#define VFE780_BUS_WM_IRQ_SUB_PER_EX(l, n) (VFE780_BUS_BASE(l) + 0x230U + 0x100U * (n))
#define VFE780_BUS_WM_IRQ_SUB_PAT_EX(l, n) (VFE780_BUS_BASE(l) + 0x234U + 0x100U * (n))
#define VFE780_BUS_WM_FRAMEDROP_PER_EX(l, n) (VFE780_BUS_BASE(l) + 0x238U + 0x100U * (n))
#define VFE780_BUS_WM_FRAMEDROP_PAT_EX(l, n) (VFE780_BUS_BASE(l) + 0x23CU + 0x100U * (n))
#define VFE780_BUS_WM_MMU_PREF_CFG_EX(l, n)  (VFE780_BUS_BASE(l) + 0x260U + 0x100U * (n))
#define VFE780_BUS_WM_MMU_PREF_MAX_EX(l, n)  (VFE780_BUS_BASE(l) + 0x264U + 0x100U * (n))

/* Backward-compatible VFE_LITE macros */
#define VFE780_BUS_WM_CGC_OVERRIDE         VFE780_BUS_WM_CGC_OVERRIDE_EX(1)
#define VFE780_BUS_WM_TEST_BUS_CTRL        VFE780_BUS_WM_TEST_BUS_CTRL_EX(1)
#define VFE780_BUS_WM_CFG(n)               VFE780_BUS_WM_CFG_EX(1, (n))
#define VFE780_BUS_WM_IMAGE_ADDR(n)        VFE780_BUS_WM_IMAGE_ADDR_EX(1, (n))
#define VFE780_BUS_WM_FRAME_INCR(n)        VFE780_BUS_WM_FRAME_INCR_EX(1, (n))
#define VFE780_BUS_WM_IMAGE_CFG_0(n)       VFE780_BUS_WM_IMAGE_CFG_0_EX(1, (n))
#define VFE780_BUS_WM_IMAGE_CFG_2(n)       VFE780_BUS_WM_IMAGE_CFG_2_EX(1, (n))
#define VFE780_BUS_WM_PACKER_CFG(n)        VFE780_BUS_WM_PACKER_CFG_EX(1, (n))
#define VFE780_BUS_WM_IRQ_SUB_PER(n)       VFE780_BUS_WM_IRQ_SUB_PER_EX(1, (n))
#define VFE780_BUS_WM_IRQ_SUB_PAT(n)       VFE780_BUS_WM_IRQ_SUB_PAT_EX(1, (n))
#define VFE780_BUS_WM_FRAMEDROP_PER(n)     VFE780_BUS_WM_FRAMEDROP_PER_EX(1, (n))
#define VFE780_BUS_WM_FRAMEDROP_PAT(n)     VFE780_BUS_WM_FRAMEDROP_PAT_EX(1, (n))
#define VFE780_BUS_WM_MMU_PREF_CFG(n)      VFE780_BUS_WM_MMU_PREF_CFG_EX(1, (n))
#define VFE780_BUS_WM_MMU_PREF_MAX(n)      VFE780_BUS_WM_MMU_PREF_MAX_EX(1, (n))

#define VFE780_MAX_PA                      0x0000010000000000ULL /* 40-bit PA (pa >> 8 in 32-bit reg) */

/* Full-VFE (is_lite=0, WM[23]/WM[24]) and VFE_LITE (is_lite=1, WM[0]/WM[1]) write-master APIs */
int  qcom_cam_vfe_wm_start_ex(const QcomCamOps *ops, uint32_t vfe_region, int is_lite, uint8_t wm,
                              uint64_t initial_pa, uint32_t stride, uint32_t height);
int  qcom_cam_vfe_wm_update_ex(const QcomCamOps *ops, uint32_t vfe_region, int is_lite, uint8_t wm,
                               uint64_t pa);
void qcom_cam_vfe_wm_stop_ex(const QcomCamOps *ops, uint32_t vfe_region, int is_lite, uint8_t wm);

/* Return 0 on success, negative on invalid alignment/address (>40-bit or not 256B-aligned) */
int  qcom_cam_vfe_wm_start(const QcomCamOps *ops, uint32_t vfe_region, uint8_t wm,
                           uint64_t initial_pa, uint32_t stride, uint32_t height);
int  qcom_cam_vfe_wm_update(const QcomCamOps *ops, uint32_t vfe_region, uint8_t wm, uint64_t pa);
void qcom_cam_vfe_wm_stop(const QcomCamOps *ops, uint32_t vfe_region, uint8_t wm);

/* Ensure APPS SMMU (0x15000000) maps CAMSS SIDs 0x800 and 0x820 as unmasked
 * identity pass-through entries sharing the top reserved bypass context bank.
 * Returns 0 on success (with *out_cb set to context bank index or sentinel >= 0xFFFFFFFD),
 * < 0 on invalid geometry, address-width violation, readback mismatch, or conflict. */
#define QCOM_CAM_SMMU_GLOBAL_BYPASS   0xFFFFFFFEU
#define QCOM_CAM_SMMU_ALREADY_MAPPED  0xFFFFFFFDU
int  qcom_cam_smmu_ensure_bypass_range(const QcomCamOps *ops, uint64_t dma_pa,
                                       uint64_t dma_bytes, uint32_t *out_cb);
int  qcom_cam_smmu_ensure_bypass(const QcomCamOps *ops, uint32_t *out_cb);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_VFE_H */
