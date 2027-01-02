/*
 * QcomCamIfe780.h - Qualcomm SM8550 Titan 780 Full IFE 780 IPP, BUS_WR WM0..26,
 * Dual-IFE striping, RT-CDM 2.1 command compilation, and Hardware 3A/AFD/FD stats.
 *
 * 100% binary-grounded in official Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM firmware:
 *   - camera.ko (vfe780_bus_hw_info, vfe780_ubwc_regs_client_*, cam_ife_csid_780_*)
 *   - camera.qcom.so (IFEPipelineTitan780, CC13/CC14, BLS12, CST12, Gamma15, MNDS23, TitanStatsParser)
 *   - libisphwsetting.so (IFELSC421Titan780, BPSWB211Titan780, IFEBayerRSStats16Titan780, IFECAFStats10Titan780)
 *   - libcamxifestriping.so (DeriveFetchRange 4608px limit & overlap taps)
 *   - libcamximageformatutils.so (UBWCTileInfo, SetupUBWCPlanes, GetPlaneAlignment)
 *   - com.qti.stats.afd.so (50/60 Hz RS16 rolling-band DFT & verbatim 720-entry Q10 sine LUT)
 *   - fdconfigpreview.bin (640x480 Y8 @ 15 Hz FD cadence)
 *
 * Freestanding C11 (-mgeneral-regs-only, ZERO float/double/NEON, all static const in QCOM_CAM_RO_DATA).
 */
#ifndef QCOM_CAM_IFE780_H
#define QCOM_CAM_IFE780_H

#include "QcomCamHw.h"
#include "QcomCamCdm.h"
#include "QcomCamCsid.h"
#include "QcomCamSensor.h"
#include "QcomCamIsp.h"
#include "QcomCamFocus.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. Full IFE 780 Core Capacities, Limits & Dual-IFE Striping Constants
 * ========================================================================= */
#define IFE780_FULL_COUNT                  3U    /* Full IFE0, IFE1, IFE2 */
#define IFE780_LITE_COUNT                  2U    /* IFE_LITE0, IFE_LITE1 */
#define IFE780_WM_COUNT                    27U   /* BUS_WR WM[0..26] */
#define IFE780_COMP_GROUP_COUNT            5U    /* Composite groups 0..4 */
#define IFE780_DUAL_TRIGGER_MAX_W          4608U /* Live-proven Titan 780 single full-IFE line buffer = 4608 px: 4096x3072->4000x3000 @ 30fps, 0 ovf */
#define IFE780_SINGLE_LINE_BUF_MAX         4608U /* 0x1200 px per-stripe hardware line buffer limit (libcamxifestriping.so) */
#define IFE780_SINGLE_OUT_MAX_W            4608U /* Single-IFE handles <=4608 px; >4608 (50MP/8K/32MP) uses Dual-IFE */
#define IFE780_DUAL_OVERLAP_FULL           256U  /* Official dual-IFE stripe overlap >= 256 px/side (Demosaic+LSC+MNDS warm-up) */
#define IFE780_DUAL_OVERLAP_MIN            128U  /* Minimum dual-IFE overlap when BPCABF411 bypassed */
#define IFE780_MAX_CLK_HZ                  785000000ULL /* 785 MHz nominal/turbo single IFE */

/* =========================================================================
 * 2. Full IFE 780 TOP Registers (+0x0000 .. +0x0134, +0x6560)
 * ========================================================================= */
#define IFE780_HW_VERSION                  0x0000U
#define IFE780_HW_CAPABILITY               0x0004U
#define IFE780_LENS_FEATURE                0x0008U
#define IFE780_STATS_FEATURE               0x000CU
#define IFE780_COLOR_FEATURE               0x0010U
#define IFE780_ZOOM_FEATURE                0x0014U
#define IFE780_CORE_CGC_OVERRIDE_0         0x0018U /* vfe780_top_common_reg.core_cgc_ovd_0 */
#define IFE780_CORE_CGC_OVERRIDE_1         0x001CU /* vfe780_top_common_reg.core_cgc_ovd_1 */
#define IFE780_AHB_CGC_OVERRIDE            0x0020U /* vfe780_top_common_reg.ahb_cgc_ovd */
#define IFE780_CORE_CFG_0                  0x0024U
#define IFE780_CORE_CFG_1                  0x0028U
#define IFE780_THROTTLE_CFG                0x002CU
#define IFE780_GLOBAL_RESET_CMD            0x0030U /* vfe780_top_common_reg.global_reset_cmd */
#define IFE780_GLOBAL_RESET_ALL            0x3FFFFFFFU
#define IFE780_TOP_IRQ_CMD                 0x0030U /* global_clear_offset = 0x30 (vfe780_top_irq_reg_info) */
#define IFE780_TOP_IRQ_MASK_0              0x0034U
#define IFE780_TOP_IRQ_MASK_1              0x0038U
#define IFE780_TOP_IRQ_CLEAR_0             0x003CU
#define IFE780_TOP_IRQ_CLEAR_1             0x0040U
#define IFE780_TOP_IRQ_STATUS_0            0x0044U
#define IFE780_TOP_IRQ_STATUS_1            0x0048U
#define IFE780_TOP_IRQ_SET_0               0x004CU
#define IFE780_TOP_IRQ0_BUS_WR             (1U << 0) /* top_irq_shift = 0 (vfe780_bus_hw_info+0x1ab0) */
#define IFE780_TOP_IRQ0_ERR_MASK           0x0007F1D0U /* vfe780_pp_common_reg_data.error_irq_mask */
#define IFE780_TOP_IRQ1_PP_SOF             (1U << 0) /* vfe780_pp_common_reg_data.sof_irq_mask (STATUS_1) */
#define IFE780_TOP_IRQ1_PP_EOF             (1U << 1) /* vfe780_pp_common_reg_data.eof_irq_mask (STATUS_1) */
#define IFE780_DIAG_CONFIG                 0x0050U /* vfe780_top_common_reg.diag_config (1 = enable) */
#define IFE780_DIAG_FRM_CNT_STATUS_0       0x005CU /* vfe780_top_common_reg.diag_frm_cnt_status_0 */
#define IFE780_IPP_VIOLATION_STATUS        0x0064U /* vfe780_top_common_reg.ipp_violation_status */
#define IFE780_PERIOD_CFG                  0x008CU /* vfe780_top_common_reg.period_cfg (0 = every frame) */
#define IFE780_IRQ_SUB_PATTERN_CFG         0x0090U /* vfe780_top_common_reg.irq_sub_pattern_cfg (1 = every frame) */
#define IFE780_EPOCH_HEIGHT_CFG            0x009CU /* vfe780_top_common_reg.epoch_height_cfg */
#define IFE780_TOP_DEBUG(n)                (0x00A0U + 4U * (n)) /* n = 0..16 (vfe780_top_common_reg.top_debug) */
#define IFE780_TOP_DEBUG_CFG               0x00FCU /* vfe780_top_common_reg.top_debug_cfg (3 = enable) */
#define IFE780_TOP_BUS_OVERFLOW_STATUS     IFE780_DIAG_CONFIG
#define IFE780_TOP_VIOLATION_STATUS        IFE780_IPP_VIOLATION_STATUS
#define IFE780_WAIT_TRIGGER                IFE780_IRQ_SUB_PATTERN_CFG
#define IFE780_SFE_HDR_MUX_CFG             0x6560U /* 0x1 verified 14/14 golden modes & live VFE1/2 */

/* IFE_CORE_CFG_0/1 verified verbatim from live Xiaomi 13 SM8550 silicon across all 4 cameras & 14 modes:
 *   0x0024 CORE_CFG_0 = 0x00000000 (live CSID Bayer input)
 *   0x0028 CORE_CFG_1 = 0x00000011 */
#define IFE780_CORE_CFG0_OFFLINE_EN        (1U << 0)     /* 0=live CSID, 1=offline Fetch Engine */
#define IFE780_CORE_CFG0_INPUT_TYPE_SHIFT  2U            /* 0=BAYER, 1=YUV422 (NOT bayer_hw!) */
#define IFE780_CORE_CFG0_INPUT_BAYER       (0U << 2)
#define IFE780_CORE_CFG0_INPUT_YUV422      (1U << 2)
#define IFE780_CORE_CFG0_IHIST_SRC_POST    (1U << 4)     /* 0=pre-tonemap, 1=post */
#define IFE780_CORE_CFG0_DSP_EN_SHIFT      8U            /* 0=none, 1=one-way, 3=round-trip (NOT dual_ife) */
#define IFE780_CORE_CFG0_NON_R2PD_MASK     0x00000000U   /* Verified 0x00000000 on live Xiaomi 13 SM8550 */
#define IFE780_CORE_CFG1_LIVE_DEF          0x00000011U   /* Verified 0x00000011 on live Xiaomi 13 SM8550 */
#define IFE780_BAYER_HW_RGGB               0U
#define IFE780_BAYER_HW_GRBG               1U      /* S5K3K1 */
#define IFE780_BAYER_HW_BGGR               2U      /* IMX800, OV13B10, OV32C */
#define IFE780_BAYER_HW_GBRG               3U

/* =========================================================================
 * 3. Full IFE 780 BUS_WR (+0x0C00) & ALL 27 Write Masters (WM[0..26])
 *    Verified verbatim from camera.ko vfe780_bus_hw_info & ubwc_regs_client_*
 * ========================================================================= */
#define IFE780_BUS_HW_VERSION              0x0C00U
#define IFE780_BUS_CGC_OVERRIDE            0x0C08U
#define IFE780_BUS_CGC_OVERRIDE_ALL        0x07FFFFFFU
#define IFE780_BUS_IRQ_MASK_0              0x0C18U
#define IFE780_BUS_IRQ_MASK_1              0x0C1CU
#define IFE780_BUS_IRQ_CLEAR_0             0x0C20U
#define IFE780_BUS_IRQ_CLEAR_1             0x0C24U
#define IFE780_BUS_IRQ_STATUS_0            0x0C28U
#define IFE780_BUS_IRQ_STATUS_1            0x0C2CU
#define IFE780_BUS_IRQ_CMD                 0x0C30U
#define IFE780_BUS_COMP_GRP_CFG(g)         (0x0C34U + 4U * (g)) /* g = 0..4 (RO status/owrt on Titan 780) */
#define IFE780_BUS_UBWC_STATIC_CFG         0x0C58U /* vfe780_bus_hw_info+0x28: 0x1036 for fuxi LPDDR5X */
#define IFE780_BUS_VIOLATION_STATUS        0x0C60U /* overflow_status_clear */
#define IFE780_BUS_CCIF_VIOLATION_STATUS   0x0C64U /* vfe780_bus_hw_info.ccif_violation_status */
#define IFE780_BUS_OVERFLOW_STATUS         0x0C68U /* vfe780_bus_hw_info.overflow_status */
#define IFE780_BUS_IMAGE_SIZE_VIOLATION    0x0C70U /* vfe780_bus_hw_info.image_size_violation_status */
#define IFE780_BUS_CONS_VIOLATION_STATUS   IFE780_BUS_CCIF_VIOLATION_STATUS
#define IFE780_BUS_DEBUG_STATUS_TOP_CFG    0x0CD4U /* vfe780_bus_hw_info.common_reg.debug_status_top_cfg */
#define IFE780_BUS_DEBUG_STATUS_TOP        0x0CD8U /* vfe780_bus_hw_info.common_reg.debug_status_top */
#define IFE780_BUS_TEST_BUS_CTRL           0x0CDCU

/* Exact VFE780 BUS_IRQ_STATUS_0 bits (cam_vfe_bus_ver3.c:49 & cam_vfe_bus_ver3_err_irq_bottom_half):
 *   bit 0: IPP RUP_DONE (bit 1=PDAF, bits 2..4=RDI0..2)
 *   bit 28: CONS_VIOLATION, bit 30: CCIF_VIOLATION, bit 31: IMAGE_SIZE_VIOLATION
 *   NOTE: COMP_GRP 0..11 BUF_DONE IRQs on Titan 780 route through CSID780_BUF_DONE_IRQ_STATUS (0x008C)! */
#define IFE780_BUS_IRQ0_RUP_DONE           (1U << 0)
#define IFE780_BUS_IRQ0_COMP_GRP(g)        (1U << (1U + (g))) /* legacy mock-only bit layout */
#define IFE780_BUS_IRQ0_CONS_VIOLATION     (1U << 28)
#define IFE780_BUS_IRQ0_CCIF_VIOLATION     (1U << 30)
#define IFE780_BUS_IRQ0_OVERFLOW           IFE780_BUS_IRQ0_CCIF_VIOLATION
#define IFE780_BUS_IRQ0_IMG_SIZE_VIOLATION (1U << 31)
#define IFE780_BUS_IRQ0_ERR_MASK           0xD0000000U
#define IFE780_BUS_IRQ0_VIOLATION          IFE780_BUS_IRQ0_ERR_MASK

/* Hardwired Titan 780 BUS_WR composite-group IDs (verbatim from camera.ko vfe780_bus_hw_info WM[0..26].comp_grp) */
#define IFE780_COMP_GRP_VIDEO_FULL         0U /* WM0..3  -> CSID BUF_DONE bit 0 */
#define IFE780_COMP_GRP_DISPLAY_FULL       1U /* WM4..7  -> CSID BUF_DONE bit 1 */
#define IFE780_COMP_GRP_FD                 2U /* WM8..9  -> CSID BUF_DONE bit 2 */
#define IFE780_COMP_GRP_LTM_RAW            3U /* WM10,26 -> CSID BUF_DONE bit 3 */
#define IFE780_COMP_GRP_STATS_BE0          4U /* WM11..12-> CSID BUF_DONE bit 4 */
#define IFE780_COMP_GRP_STATS_3A           3U /* Legacy alias for tests */
#define IFE780_COMP_GRP_STATS_BG           6U /* WM14..15-> CSID BUF_DONE bit 6 */
#define IFE780_COMP_GRP_STATS_CAF          7U /* WM16    -> CSID BUF_DONE bit 7 */
#define IFE780_COMP_GRP_STATS_RS           9U /* WM18    -> CSID BUF_DONE bit 9 */
#define IFE780_COMP_GRP_STATS_IHIST        10U /* WM19   -> CSID BUF_DONE bit 10 */
#define IFE780_COMP_GRP_PDAF               11U /* WM20..22-> CSID BUF_DONE bit 11 */

/* Per-WM base & verified camera.ko offsets */
#define IFE780_WM_BASE(n)                  (0x0E00U + 0x100U * (n))
#define IFE780_WM_CFG                      0x00U
#define IFE780_WM_IMAGE_ADDR               0x04U /* (iova >> 8) */
#define IFE780_WM_FRAME_INCR               0x08U /* (frame_bytes >> 8) */
#define IFE780_WM_IMAGE_CFG_0              0x0CU /* (height << 16) | width */
#define IFE780_WM_IMAGE_CFG_1              0x10U /* h_init (stripe X offset in bytes) */
#define IFE780_WM_IMAGE_CFG_2              0x14U /* stride (16B-aligned linear, 128/256B UBWC) */
#define IFE780_WM_PACKER_CFG               0x18U
#define IFE780_WM_BW_LIMITER               0x1CU /* vfe780_bus_hw_info.bw_limiter_addr / ubwc_regs.bw_limit */
#define IFE780_WM_UBWC_FRAME_HDR           IFE780_WM_BW_LIMITER
#define IFE780_WM_FRAME_HDR_CFG            0x28U /* vfe780_bus_hw_info.frame_header_cfg */
#define IFE780_WM_FRAMEDROP_PER            0x30U
#define IFE780_WM_FRAMEDROP_PAT            0x34U
#define IFE780_WM_IRQ_SUB_PER              0x38U
#define IFE780_WM_IRQ_SUB_PAT              0x3CU
#define IFE780_WM_UBWC_META_ADDR           0x40U /* (meta_iova >> 8), 256B aligned */
#define IFE780_WM_UBWC_META_CFG            0x44U /* meta_stride ONLY (sb_cols * 1024 per SetupUBWCPlanes / cam_vfe_bus_ver3) */
#define IFE780_WM_UBWC_MODE_CFG            0x48U
#define IFE780_WM_UBWC_STATS_CTRL          0x4CU
#define IFE780_WM_UBWC_CTRL_2              0x50U /* GetUBWCModeConfig1 (0 for lossless; 0x1036 goes in 0x0C58!) */
#define IFE780_WM_UBWC_LOSSY_TH0           0x54U
#define IFE780_WM_UBWC_LOSSY_TH1           0x58U
#define IFE780_WM_UBWC_LOSSY_VAR           0x5CU
#define IFE780_WM_MMU_PREF_CFG             0x60U /* 1 = enable SMMU prefetch */
#define IFE780_WM_MMU_PREF_MAX             0x64U /* 0xFFFFFFFF */
#define IFE780_WM_SYSTEM_CACHE_CFG         0x68U /* vfe780_bus_hw_info.system_cache_cfg (LLCC SCID; leave 0!) */
#define IFE780_WM_BURST_LIMIT              IFE780_WM_SYSTEM_CACHE_CFG
#define IFE780_WM_ADDR_CFG                 0x70U /* low-byte (iova & 0xFF); NOTE WM[1] aliases 0x0E70! */
#define IFE780_WM_ADDR_STATUS_0            0x74U /* vfe780_bus_hw_info.addr_status_0 (consumed IOVA>>8) */
#define IFE780_WM_DEBUG_STATUS_CFG         0x84U /* vfe780_bus_hw_info WM[n].w[26] = +0x84 (0x0B00) */
#define IFE780_WM_DEBUG_STATUS_0           0x88U /* vfe780_bus_hw_info.debug_status_0 */
#define IFE780_WM_DEBUG_STATUS_1           0x8CU /* vfe780_bus_hw_info.debug_status_1 */

#define IFE780_WM_CFG_EN                   (1U << 0)
#define IFE780_WM_CFG_MODE_2D              (0U << 16)
#define IFE780_WM_CFG_MODE_1D              (1U << 16)

/* Exact cam_vfe_bus_ver3_packer_format (cam_vfe_bus_ver3.c lines 53..72 & 588..641) */
#define IFE780_PACKER_PLAIN_128            0x00U /* PACKER_FMT_VER3_PLAIN_128 (RDI / PDAF / META) */
#define IFE780_PACKER_PLAIN_8              0x01U /* PACKER_FMT_VER3_PLAIN_8 (1D stats BE/BG/CAF/RS/BHIST/IHIST) */
#define IFE780_PACKER_LINEAR_PLAIN8        0x03U /* PACKER_FMT_VER3_PLAIN_8_LSB_MSB_10 (NV12 / Y_ONLY / FD) */
#define IFE780_PACKER_UBWC_NV12            0x03U /* PACKER_FMT_VER3_PLAIN_8_LSB_MSB_10 */
#define IFE780_PACKER_PLAIN16_10           0x05U /* PACKER_FMT_VER3_PLAIN_16_10BPP */
#define IFE780_PACKER_PLAIN16_12           0x06U /* PACKER_FMT_VER3_PLAIN_16_12BPP */
#define IFE780_PACKER_PLAIN_16             0x08U /* PACKER_FMT_VER3_PLAIN_16 (STATS_IHIST WM19, golden pk_fmt=8) */
#define IFE780_PACKER_PLAIN_32             0x09U /* PACKER_FMT_VER3_PLAIN_32 (STATS_RS WM18 / LTM_STATS WM26) */
#define IFE780_PACKER_PLAIN_64             0x0AU /* PACKER_FMT_VER3_PLAIN_64 (AWB_BFW/ALSC/PD10) */
#define IFE780_PACKER_PLAIN32_TP10         0x0BU /* PACKER_FMT_VER3_TP_10 */
#define IFE780_PACKER_UBWC_TP10            0x0BU /* PACKER_FMT_VER3_TP_10 */

/* Exact Titan 780 BUS_WR UBWC_MODE_CFG (+0x48) from camera.qcom.so IFEPipelineTitan780::GetUBWCModeConfig
 * (0xd0a4b0..0xd0a620) & live-verified on Xiaomi 13 SM8550 silicon (0x0c70=0, 0x0e8c=0, 0x0f8c=0):
 *   bit[0]     = UBWC_EN (1)
 *   bit[1]     = COMP_EN (1 = lossless compression)
 *   bits[6:4]  = format/plane: NV12 Y=0x00, NV12 UV=0x10, TP10 Y=0x20, TP10 UV=0x30, 4R Y=0x40, 4R UV=0x50
 *   (HBB=16 / LPDDR5X DDR parameters live in BUS_UBWC_STATIC_CFG 0x0C58 = 0x1036, NOT per-WM mode_cfg!) */
#define IFE780_UBWC_MODE_LINEAR            0x0000U
#define IFE780_UBWC_MODE_NV12_Y            0x0003U
#define IFE780_UBWC_MODE_NV12_UV           0x0013U
#define IFE780_UBWC_MODE_TP10_Y            0x0023U
#define IFE780_UBWC_MODE_TP10_UV           0x0033U
#define IFE780_UBWC_MODE_NV12_4R_Y         0x0043U
#define IFE780_UBWC_MODE_NV12_4R_UV        0x0053U

/* fuxi LPDDR5X (ddr_device_type == 9 -> HBB = 16) mandatory UBWC 4.0 static cfg */
#define IFE780_UBWC_STATIC_CFG_HBB15       0x1026U
#define IFE780_UBWC_STATIC_CFG_HBB16       0x1036U

/* Exact Write Master IDs (camera.ko vfe780_wr_client_desc) */
typedef enum QcomCamIfe780WmId {
    IFE780_WM_VIDEO_FULL_Y       = 0,
    IFE780_WM_VIDEO_FULL_C       = 1,  /* WARNING: addr_cfg aliases 0x0E70 (use 4096B UBWC or matched low-byte!) */
    IFE780_WM_VIDEO_DS4          = 2,
    IFE780_WM_VIDEO_DS16         = 3,
    IFE780_WM_DISPLAY_FULL_Y     = 4,  /* Independent addr_cfg 0x1270 (direct IOSurface Path B!) */
    IFE780_WM_DISPLAY_FULL_C     = 5,  /* Independent addr_cfg 0x1370 (direct IOSurface Path B!) */
    IFE780_WM_DISPLAY_DS4        = 6,
    IFE780_WM_DISPLAY_DS16       = 7,
    IFE780_WM_FD_Y               = 8,  /* 640x480 Y8 @ 15 Hz */
    IFE780_WM_FD_C               = 9,
    IFE780_WM_PIXEL_RAW          = 10,
    IFE780_WM_STATS_AEC_BE       = 11,
    IFE780_WM_STATS_BHIST0       = 12,
    IFE780_WM_STATS_TINTLESS_BG  = 13,
    IFE780_WM_STATS_AWB_BG       = 14,
    IFE780_WM_STATS_AWB_BFW      = 15,
    IFE780_WM_STATS_CAF          = 16,
    IFE780_WM_STATS_BHIST        = 17,
    IFE780_WM_STATS_RS           = 18, /* Hardware 50/60 Hz AFD row-sum! */
    IFE780_WM_STATS_IHIST        = 19,
    IFE780_WM_PDAF_0             = 20,
    IFE780_WM_PDAF_1             = 21,
    IFE780_WM_PDAF_2             = 22,
    IFE780_WM_RDI0               = 23,
    IFE780_WM_RDI1               = 24,
    IFE780_WM_RDI2               = 25,
    IFE780_WM_LTM_STATS          = 26  /* 15x13 = 780 B LTM DC grid */
} QcomCamIfe780WmId;

/* =========================================================================
 * 4. Full IFE 780 67-Block IPP Module Base & Register Offsets
 * ========================================================================= */
#define IFE780_MOD_PDAF30_BASE             0x0400U /* DMI 0x0408, hdr 0x0458..0x0460 */
#define IFE780_MOD_DEMUX10_CFG             0x3960U /* +0x08 GAIN_0, +0x0C GAIN_1 */
#define IFE780_MOD_DEMUXBLS14_CFG          0x3B60U /* +0x08..+0x34 (12 regs) */
#define IFE780_MOD_PDPC311_BASE            0x3D00U /* DMI 0x3D08, hdr 0x3D58..0x3D60 */
#define IFE780_MOD_BC101_CFG               0x3F60U /* 3 regs */
#define IFE780_MOD_COMPDECOMP20_CFG        0x4160U
#define IFE780_MOD_LSC421_BASE             0x4300U /* DMI 0x4308, hdr 0x4358..0x4360, regs 0x4364..0x4398 */
#define IFE780_MOD_WB211_CFG               0x4560U /* 0x4568=G, 0x456C=B, 0x4570=R (G,B,R order!) */
#define IFE780_MOD_GIC311_BASE             0x4700U /* DMI 0x4708, hdr 0x4758..0x4760 */
#define IFE780_MOD_BPCABF411_BASE          0x4900U /* DMI 0x4908, hdr 0x4958..0x4960 */
#define IFE780_MOD_BLS121_CFG              0x4B60U /* 0x4B68..0x4B7C (6 regs) */
#define IFE780_MOD_BGTM101_BASE            0x4D00U /* DMI 0x4D08, hdr 0x4D58..0x4D60 */
#define IFE780_MOD_BLTM121_BASE            0x5200U /* DMI 0x5208, hdr 0x5258..0x5260, regs 0x5268..0x52C4 */
#define IFE780_MOD_LCAC111_BASE            0x5400U /* DMI 0x5408, hdr 0x5458..0x5460 */
#define IFE780_MOD_DEMOSAIC361_CFG         0x5660U /* 0x5668..0x5674 (4 regs) */
#define IFE780_MOD_CC141_CFG               0x5860U /* 0x5868..0x588C (10 regs, G,B,R + Q_FACTOR @ 0x588C) */
#define IFE780_MOD_GTM131_BASE             0x5A00U /* DMI 0x5A08, hdr 0x5A58..0x5A60 */
#define IFE780_MOD_GAMMA151_BASE           0x5F00U /* DMI 0x5F08 (tbls 1,2,3), hdr 0x5F58..0x5F60 */
#define IFE780_MOD_CST12_CFG               0x6160U /* 0x6168..0x61AC (18 regs: Y,Cb,Cr x 6) */
#define IFE780_MOD_UVGAMMA101_BASE         0x6300U /* DMI 0x6308, hdr 0x6358..0x6360 */
#define IFE780_MOD_CHROMAUP22_CFG          0x6760U
#define IFE780_MOD_SPARSEPD_CFG            0x6960U
#define IFE780_MOD_LCR10_CFG               0x6B60U
#define IFE780_MOD_OUTCOMP0_CFG            0x6D60U
#define IFE780_MOD_OUTCOMP1_CFG            0x6F60U

/* Scaler / Crop / RoundClamp / DS411 paths */
#define IFE780_PATH_FD_MNDS_Y              0x7860U
#define IFE780_PATH_FD_MNDS_C              0x7A60U
#define IFE780_PATH_FD_RNDCLAMP            0x7C60U
#define IFE780_PATH_FD_CROP                0x7C68U

#define IFE780_PATH_DISP_MNDS_Y            0x8060U
#define IFE780_PATH_DISP_MNDS_C            0x8260U
#define IFE780_PATH_DISP_RNDCLAMP          0x8460U
#define IFE780_PATH_DISP_CROP              0x8468U
#define IFE780_PATH_DISP_DS4               0x8860U
#define IFE780_PATH_DISP_DS16              0x8A60U
#define IFE780_PATH_DISP_DS_RNDCLAMP       0x8C60U
#define IFE780_PATH_DISP_DS_CROP           0x8C68U

#define IFE780_PATH_VID_DS4                0x9060U
#define IFE780_PATH_VID_DS16               0x9260U
#define IFE780_PATH_VID_DS_RNDCLAMP        0x9460U
#define IFE780_PATH_VID_DS_CROP            0x9468U
#define IFE780_PATH_VID_MNDS_Y             0x9860U
#define IFE780_PATH_VID_MNDS_C             0x9A60U
#define IFE780_PATH_VID_RNDCLAMP           0x9C60U
#define IFE780_PATH_VID_CROP               0x9C68U

#define IFE780_PATH_DSX0_BASE              0xA000U
#define IFE780_PATH_DSX1_BASE              0xA200U
#define IFE780_PATH_DSX_RNDCLAMP           0xA460U
#define IFE780_PATH_DS3_DS4                0xA860U
#define IFE780_PATH_DS3_DS16               0xAA60U
#define IFE780_PATH_DS3_RNDCLAMP           0xAC60U

/* Hardware 3A / AFD / AF Stats Engine Bases */
#define IFE780_STATS_AEC_BE_CFG            0xB060U /* -> WM[11] */
#define IFE780_STATS_BHIST0_BASE           0xB200U /* DMI 0xB208, hdr 0xB258..0xB260 -> WM[12] */
#define IFE780_STATS_BHIST_BASE            0xB400U /* DMI 0xB408, hdr 0xB458..0xB460 -> WM[17] */
#define IFE780_STATS_TINTLESS_BG_CFG       0xB660U /* -> WM[13] */
#define IFE780_STATS_AWB_BG_CFG            0xB860U /* -> WM[14] */
#define IFE780_STATS_AWB_BFW_BASE          0xBA00U /* DMI 0xBA08, hdr 0xBA58..0xBA60 -> WM[15] */
#define IFE780_STATS_BF25_BASE             0xBC00U /* DMI 0xBC08, hdr 0xBC58..0xBC60 */
#define IFE780_STATS_RS16_CFG              0xBE60U /* 27 regs 0xBE60..0xBECC -> WM[18] */
#define IFE780_STATS_IHIST_BASE            0xC000U /* DMI 0xC008, hdr 0xC058..0xC060 -> WM[19] */
#define IFE780_STATS_PDPC151_0_BASE        0xC200U
#define IFE780_STATS_PDPC151_1_BASE        0xC400U
#define IFE780_STATS_CAF10_BASE            0xC600U /* DMI 0xC608, hdr 0xC658..0xC660 -> WM[16] */

/* Standard Titan 780 DMI module sub-offsets (verified in IFEGamma151 & IFELSC421 disassembly!) */
#define IFE780_DMI_OFF_CFG                 0x08U
#define IFE780_DMI_OFF_LUT_BANK_SEL        0x58U /* bit[0] = active ping-pong SRAM bank (0/1) */
#define IFE780_DMI_OFF_CFG_BANK_SEL        0x5CU /* bit[0] = active config bank (0/1) */
#define IFE780_DMI_OFF_MODULE_CFG          0x60U /* bit[0] = MODULE_EN */

/* LSC421, Gamma151 & Stats buffer sizes */
#define IFE780_LSC_MESH_W                  17U
#define IFE780_LSC_MESH_H                  13U
#define IFE780_LSC_NODES                   221U
#define IFE780_LSC_RADIAL_DMI_BYTES        1024U /* 4 channels of 64 entries */
#define IFE780_LSC_DMI_BYTES               884U  /* 0x374 = 221 * 4 B */
#define IFE780_GAMMA151_ENTRIES            256U
#define IFE780_GAMMA151_DMI_BYTES          1024U /* 0x400 = 256 * 4 B */
#define IFE780_UVGAMMA101_ENTRIES          128U
#define IFE780_UVGAMMA101_DMI_BYTES        512U  /* 0x200 = 128 * 4 B */
#define IFE780_RS16_MAX_H_NUM              8U
#define IFE780_RS16_MAX_V_NUM              1024U
#define IFE780_BG_MAX_H_NUM                64U
#define IFE780_BG_MAX_V_NUM                48U
#define IFE780_CAF10_MAX_GRID              48U
#define IFE780_CAF10_GRID_LUT_BYTES        192U  /* One DMI table: 48 words, table 3 = column widths - 1, table 4 = row heights - 1 */
#define IFE780_CAF10_ROI_GRID              5U    /* Xiaomi 13 splits the focus region into 5x5 cells */
#define IFE780_CAF10_ROI_CELLS             (IFE780_CAF10_ROI_GRID * IFE780_CAF10_ROI_GRID)
#define IFE780_BHIST_BYTES                 4096U
#define IFE780_IHIST_BYTES                 2048U
#define IFE780_LTM_DC_W                    15U
#define IFE780_LTM_DC_H                    13U
#define IFE780_LTM_DC_BYTES                780U  /* 0x30C = 195 * 4 B */
#define IFE780_AFD_SIN_LUT_LEN             720U  /* 0.5 deg steps, Q10 signed [-1024..+1024] */
#define IFE780_AFD_MAX_V_BINS              512U
#define IFE780_FD_DEFAULT_W                640U
#define IFE780_FD_DEFAULT_H                480U
#define IFE780_FD_CADENCE_HZ               15U   /* fdconfigpreview.bin official 15 Hz */

/* =========================================================================
 * 5. Dynamic 4-Sensor -> Full IFE 780 / Dual-IFE / IFE_LITE Allocator
 * ========================================================================= */
typedef struct QcomCamIfe780CoreDesc {
    uint8_t  ife_idx;       /* 0..2 (Full) or 0..1 (Lite) */
    uint8_t  is_lite;       /* 0 = Full IFE0/1/2, 1 = IFE_LITE0/1 */
    uint8_t  vfe_region;    /* QCOM_CAM_REG_VFE0..2 / VFE_LITE0..1 */
    uint8_t  csid_region;   /* QCOM_CAM_REG_CSID0..2 / CSID_LITE0..1 */
    uint8_t  cdm_region;    /* QCOM_CAM_REG_RT_CDM0..4 */
    uint8_t  pad[3];
    uint32_t ife_cam_base;  /* CDM CHANGE_BASE 24-bit ID */
    uint32_t csid_cam_base; /* CDM CHANGE_BASE 24-bit ID */
} QcomCamIfe780CoreDesc;

typedef struct QcomCamIfe780Route {
    QcomCamSensorId      sensor_id;
    uint8_t              is_dual_ife;        /* 1 if width > 4608 or pixel_rate > 785 MHz */
    uint8_t              is_lite;            /* 1 if fallback to IFE_LITE0/1 RDI */
    uint8_t              phy_sel;            /* csiphy_id + 1 */
    uint8_t              bayer_hw_phase;     /* 0=RGGB, 1=GRBG, 2=BGGR, 3=GBRG */
    uint32_t             csid_rx_cfg0;       /* Exact CSID_CSI2_RX_CFG0 */
    uint32_t             csid_rx_cfg1;       /* Exact CSID_CSI2_RX_CFG1 */
    QcomCamClkCorner     recommended_corner; /* LOWSVS / SVS / SVS_L1 / NOMINAL */
    QcomCamIfe780CoreDesc primary;           /* Single-IFE or Dual-IFE Left Stripe */
    QcomCamIfe780CoreDesc secondary;         /* Dual-IFE Right Stripe (valid iff is_dual_ife) */
} QcomCamIfe780Route;

typedef struct QcomCamIfe780Router {
    uint8_t full_owner[IFE780_FULL_COUNT]; /* 0xFF = free, else sensor_id */
    uint8_t lite_owner[IFE780_LITE_COUNT]; /* 0xFF = free, else sensor_id */
    uint8_t pad[3];
} QcomCamIfe780Router;

/* =========================================================================
 * 6. Dual-IFE Striping, Color Space, UBWC 4.0 & Full IPP Frame Config
 * ========================================================================= */
typedef enum QcomCamIfe780ColorSpace {
    IFE780_CS_BT601_FULL       = 0, /* '420f' iOS default photo/preview */
    IFE780_CS_BT601_VIDEO      = 1, /* '420v' BT.601 limited */
    IFE780_CS_BT709_FULL       = 2, /* '420f' HD/4K full range */
    IFE780_CS_BT709_VIDEO      = 3, /* '420v' iOS HD/4K video recording */
    IFE780_CS_DISPLAY_P3_FULL  = 4, /* '420f' P3_D65 CCM + BT.709 Full CST12 */
    IFE780_CS_DISPLAY_P3_VIDEO = 5, /* '420v' P3_D65 CCM + BT.709 Video CST12 */
    IFE780_CS_COUNT            = 6
} QcomCamIfe780ColorSpace;

typedef enum QcomCamIfe780SurfaceFmt {
    IFE780_FMT_LINEAR_NV12     = 0,
    IFE780_FMT_LINEAR_Y8       = 1,
    IFE780_FMT_UBWC_NV12       = 2,
    IFE780_FMT_UBWC_NV12_4R    = 3,
    IFE780_FMT_UBWC_TP10       = 4,
    IFE780_FMT_STATS_PLAIN32   = 5,
    IFE780_FMT_STATS_PLAIN64   = 6,
    IFE780_FMT_STATS_PLAIN128  = 7,
    IFE780_FMT_STATS_PLAIN8    = 8,
    IFE780_FMT_STATS_PLAIN16   = 9
} QcomCamIfe780SurfaceFmt;

typedef struct QcomCamIfe780UbwcLayout {
    QcomCamIfe780SurfaceFmt fmt;
    uint32_t width;
    uint32_t height;
    uint32_t y_meta_stride;
    uint32_t y_meta_scanlines;
    uint32_t y_meta_size;      /* 4096 B aligned (0 for linear) */
    uint32_t y_data_stride;
    uint32_t y_data_scanlines;
    uint32_t y_data_size;      /* 4096 B aligned for UBWC */
    uint32_t uv_meta_stride;
    uint32_t uv_meta_scanlines;
    uint32_t uv_meta_size;     /* 4096 B aligned (0 for linear/Y8) */
    uint32_t uv_data_stride;
    uint32_t uv_data_scanlines;
    uint32_t uv_data_size;
    uint32_t total_bytes;
} QcomCamIfe780UbwcLayout;

typedef struct QcomCamIfe780StripeGeom {
    uint16_t csid_first_px;       /* CSID_IPP_H_CROP[15:0] (always even!) */
    uint16_t csid_last_px;        /* CSID_IPP_H_CROP[31:16] */
    uint16_t stripe_in_w;         /* csid_last_px - csid_first_px + 1 (<= 4000) */
    uint16_t out_w;               /* Output pixels written by this stripe */
    uint16_t wm_h_init_y;         /* BUS_WR WM_IMAGE_CFG_1 (pixels) for Y */
    uint16_t wm_h_init_uv;        /* BUS_WR WM_IMAGE_CFG_1 (pixels) for UV */
    uint16_t mnds_y_pixel_offset; /* MNDS_PRE_CROP_H first_x for Y */
    uint16_t mnds_c_pixel_offset; /* MNDS_PRE_CROP_H first_x for C */
    uint32_t mnds_y_phase_init;   /* Q21 signed phase init */
    uint32_t mnds_c_phase_init;
    uint16_t out_crop_first_y;    /* Post-MNDS CROP_H firstPixel for Y (strips right-stripe overlap) */
    uint16_t out_crop_last_y;     /* Post-MNDS CROP_H lastPixel for Y */
    uint16_t out_crop_first_c;    /* Post-MNDS CROP_H firstPixel for C */
    uint16_t out_crop_last_c;     /* Post-MNDS CROP_H lastPixel for C */
    uint16_t mnds_out_w;          /* Exact pre-crop MNDS23 output width (feeds DS4/DSX pre-crop!) */
    uint16_t mnds_pre_last_x;     /* Exact MNDS_PRE_CROP_H last_x (odd, guarantees Y==2*C & mod-4 for DS!) */
    uint16_t lsc_h_start_subgrid; /* IFELSC421 INIT_POS[10:0] */
    uint16_t lsc_grid_idx;        /* Initial 17x13 mesh column index */
    uint16_t stats_h_offset;      /* Non-overlapping global stats H start (local to stripe) */
    uint16_t stats_h_width;       /* Non-overlapping global stats H span */
} QcomCamIfe780StripeGeom;

typedef struct QcomCamIfe780StripePlan {
    uint8_t                 is_dual;
    uint8_t                 is_ubwc;
    uint16_t                overlap_px;
    uint16_t                in_w;
    uint16_t                in_h;
    uint16_t                out_w;
    uint16_t                out_h;
    uint16_t                split_in_x;
    uint16_t                split_out_x;
    QcomCamIfe780StripeGeom left;
    QcomCamIfe780StripeGeom right;
} QcomCamIfe780StripePlan;

/* Compiled CC 1.4.1 / CC 1.3.1 hardware register set (G, B, R channel order) */
typedef struct QcomCamIfe780CcCompiled {
    uint8_t  q_factor;       /* 0=Q7(128), 1=Q8(256), 2=Q9(512, OV32C!), 3=Q10(1024) */
    uint8_t  is_display_p3;
    uint8_t  pad[2];
    int16_t  gbr_coeff[9];   /* Row-major GBR: [GG, GB, GR, BG, BB, BR, RG, RB, RR] */
    uint32_t regs[10];       /* Exact 10 regs for IFE 0x5868..0x588C */
} QcomCamIfe780CcCompiled;

/* Compiled WB 2.1.1 hardware register set (G, B, R channel order) */
typedef struct QcomCamIfe780WbCompiled {
    uint16_t g_q10;
    uint16_t b_q10;
    uint16_t r_q10;
    uint16_t pad;
    uint32_t regs[12];       /* Exact 12 regs for IFE 0x4568..0x4594 */
} QcomCamIfe780WbCompiled;

/* Compiled BLS 1.2.1 and DemuxBLS 1.4.1 black level */
typedef struct QcomCamIfe780BlsCompiled {
    uint16_t bl14[4];        /* [R, Gr, Gb, B] in 14-bit units */
    uint32_t scale_q11;      /* 0x4B6C: 0x087F on the rear sensors, 0x0888 on OV32C */
    uint32_t regs[6];        /* Exact 6 regs for IFE 0x4B68..0x4B7C */
} QcomCamIfe780BlsCompiled;

/* Per-WM DMA programming descriptor */
typedef struct QcomCamIfe780WmCfg {
    uint8_t                 wm_id;             /* 0..26 */
    uint8_t                 is_1d_mode;        /* 0 = 2D image, 1 = 1D linear stats/RDI */
    uint8_t                 is_chroma_plane;   /* 0 = Y/mono, 1 = UV */
    uint8_t                 hbb_is_16;         /* 1 = fuxi LPDDR5X (0x1036), 0 = HBB15 (0x1026) */
    QcomCamIfe780SurfaceFmt fmt;
    uint64_t                image_iova;        /* 40-bit IOVA */
    uint64_t                meta_iova;         /* UBWC metadata IOVA (0 for linear) */
    uint32_t                width;             /* bytes/pixels */
    uint32_t                height;            /* lines (1 for 1D stats) */
    uint32_t                h_init;            /* stripe horizontal byte offset */
    uint32_t                stride;            /* bytes (16B aligned linear, 128/256B UBWC) */
    uint32_t                frame_bytes;       /* frame_incr = frame_bytes >> 8 */
    uint32_t                meta_stride;       /* UBWC metadata stride (sb_cols * 1024) */
    uint32_t                meta_scanlines;    /* UBWC metadata scanlines (meta_size / meta_stride) */
    uint32_t                ubwc_ctrl_2;       /* Optional UBWC_CTRL_2 override (0 = auto partial-tile) */
    uint32_t                framedrop_period;  /* 0 = keep all; 1 = 1/2 (15Hz@30fps); 3 = 1/4 (15Hz@60fps) */
    uint32_t                framedrop_pattern; /* 0xFFFFFFFF = all, 0x1 = 1-of-N */
    uint8_t                 paired_y_low_byte; /* For WM[1] quirk validation (image_iova & 0xFF of WM[0]) */
    uint8_t                 pad[3];
} QcomCamIfe780WmCfg;

/* BUS_WR IRQ demux event */
typedef struct QcomCamIfe780BusIrqEvent {
    uint32_t top_status0;
    uint32_t top_status1;
    uint32_t top_err;
    uint32_t status0;
    uint32_t status1;
    uint32_t ccif_status;     /* 0x0C64: CCIF_VIOLATION_STATUS */
    uint32_t ovf_status;      /* 0x0C68: OVERFLOW_STATUS */
    uint32_t isz_status;      /* 0x0C70: IMAGE_SIZE_VIOLATION_STATUS */
    uint32_t comp_group_mask; /* Bits [4:0] = Comp Groups 0..4 completed */
    uint32_t wm_done_mask;    /* Bits [26:0] = individual WM[0..26] completed */
    int      rup_done;
    int      overflow;
    int      violation;
    int      handled;
} QcomCamIfe780BusIrqEvent;

/* Complete per-frame Full IFE 780 IPP pipeline configuration */
typedef struct QcomCamIfe780PipeCfg {
    QcomCamSensorId         sensor_id;
    QcomCamBayerFmt         bayer_fmt;
    QcomCamIfe780ColorSpace color_space;
    uint32_t                in_w;
    uint32_t                in_h;
    uint32_t                analog_gain_q8;     /* For gain-adaptive BLS12/DemuxBLS14 */
    uint32_t                cct_k;              /* Illuminant CCT for Chromatix CCM interpolation */
    uint32_t                wb_r_q10;           /* 0 -> use sensor golden D50 */
    uint32_t                wb_g_q10;           /* 0 -> 1024 (1.0x) */
    uint32_t                wb_b_q10;           /* 0 -> use sensor golden D50 */
    uint32_t                frame_seq;          /* Drives ping-pong LUT bank (frame_seq & 1) */
    uint8_t                 emit_safe_bypass;   /* 1 on stream start to clear all unused 67-block modules */
    uint8_t                 enable_lsc;
    uint8_t                 enable_gamma;
    uint8_t                 enable_ltm_stats;
    uint8_t                 enable_disp_out;    /* Path B DISPLAY_FULL WM[4..5] */
    uint8_t                 enable_vid_out;     /* Path A VIDEO_FULL WM[0..1] */
    uint8_t                 enable_fd_out;      /* FD WM[8] 640x480 Y8 @ 15 Hz */
    uint8_t                 dual_ife_stripe;    /* 0=single, 1=dual-left, 2=dual-right */
    uint32_t                disp_out_w;
    uint32_t                disp_out_h;
    uint32_t                vid_out_w;
    uint32_t                vid_out_h;
    uint8_t                 vid_is_10bit;       /* 1 = TP10 (Path A), 0 = 8-bit NV12 */
    uint8_t                 fd_fps_src;         /* 30 or 60 (for 15 Hz framedrop) */
    uint8_t                 skip_dmi_luts;      /* 1 on per-frame updates: keep init LUT bank, skip DMI upload */
    uint8_t                 lsc_bank;           /* LSC DMI bank of a running stream (skip_dmi_luts == 1) */
    uint8_t                 lsc_dmi_update;     /* 1 = lsc_grr/gbb_iova hold a new mesh for lsc_bank */
    uint8_t                 minimal_passthrough;/* TMP_CAMDBG: bypass DemuxBLS/BLS/LSC/WB/CC/Gamma for HW bisect */
    uint32_t                fd_out_w;           /* 0 -> 640 */
    uint32_t                fd_out_h;           /* 0 -> 480 */
    /* 32-bit CDM SMMU IOVAs of packed DMI LUTs (non-zero triggers RT-CDM DMI load) */
    uint32_t                lsc_grr_iova;
    uint32_t                lsc_gbb_iova;
    uint32_t                lsc_grid_iova;
    uint32_t                lsc_zero_iova;
    uint32_t                lsc_radial_iova; /* LSC tables 4 and 5, IFE780_LSC_RADIAL_DMI_BYTES each */
    uint32_t                gamma_r_iova;
    uint32_t                gamma_g_iova;
    uint32_t                gamma_b_iova;
    uint32_t                uvgamma_iova;
    uint32_t                dsx_y_iova;
    uint32_t                dsx_c_iova;
    /* Optional custom CCM override (if custom_ccm_valid == 1) */
    uint8_t                 custom_ccm_valid;
    uint8_t                 cc141_identity_q7;  /* 1 = emit exact golden 14/14 IFE CC141 Q7 identity (when IPE applies CC14) */
    uint8_t                 enable_vid_ds;      /* 1 = emit VID DSX (0xA060) + DS16 (0xA860) matching official firmware */
    uint8_t                 enable_disp_ds;     /* 1 = emit DISP DS4 (0x8860) + DS16 (0x9060) matching official firmware */
    uint8_t                 enable_fd_chroma;   /* 1 = emit FD chroma MNDS/RNDCLAMP (0x7A60/0x7E60) matching official firmware */
    uint8_t                 enable_raw_out;     /* 1 = emit 0x7660 RAW_OUT ONLY when WM10 is active (else backpressures VFE!) */
    int16_t                 custom_ccm_q10[9];
    /* Optional stripe geometry overrides for Dual-IFE (primary/VID, DISP, FD sharing same CSID window) */
    const QcomCamIfe780StripeGeom *stripe_geom;
    const QcomCamIfe780StripeGeom *disp_stripe_geom;
    const QcomCamIfe780StripeGeom *fd_stripe_geom;
} QcomCamIfe780PipeCfg;

/* =========================================================================
 * 7. Hardware 3A / AFD / CAF / Hist / LTM Binary DMA Structs
 *    Proven verbatim from camera.qcom.so TitanStatsParser & libisphwsetting.so
 * ========================================================================= */
typedef struct __attribute__((packed)) QcomCamIfe780Rs16Word {
    uint16_t row_sum;     /* [15:0]  (0xcc83f8) */
    uint16_t pixel_count; /* [31:16] (0xcc8404) */
} QcomCamIfe780Rs16Word; /* sizeof == 4 B */

typedef struct __attribute__((packed)) QcomCamIfe780BgRegularCell {
    uint32_t r_sum;   /* [29:0] 30-bit unsigned R sum */
    uint32_t gr_sum;  /* [29:0] 30-bit unsigned Gr sum */
    uint32_t gb_sum;  /* [29:0] 30-bit unsigned Gb sum */
    uint32_t b_sum;   /* [29:0] 30-bit unsigned B sum */
    uint16_t r_cnt;
    uint16_t gr_cnt;
    uint16_t gb_cnt;
    uint16_t b_cnt;
} QcomCamIfe780BgRegularCell; /* sizeof == 24 B */

typedef struct __attribute__((packed)) QcomCamIfe780BgExtendedCell {
    /* R, Gr, Gb, B, Y: [33:0] = 34-bit sum, [63:48] = 16-bit count */
    uint64_t unsat[5];  /* pixels below the saturation threshold */
    uint64_t sat[5];    /* pixels above it */
} QcomCamIfe780BgExtendedCell; /* sizeof == 80 B */

typedef struct __attribute__((packed)) QcomCamIfe780CafRoiCell {
    uint64_t h1_meta_sum; /* [36:0]=H1 sum, [61:39]=23b count, [63]=sat */
    uint64_t h1_sum_sq;   /* [39:0]=H1 squared sharpness sum */
    uint64_t v_meta_sum;  /* [36:0]=V sum,  [61:39]=23b count, [63]=sat */
    uint64_t v_sum_sq;    /* [39:0]=V squared sharpness sum */
} QcomCamIfe780CafRoiCell; /* sizeof == 32 B */

typedef struct __attribute__((packed)) QcomCamIfe780IHistOutput {
    uint16_t ch[4][256]; /* 4 channels x 256 bins x uint16_t = 2048 B */
} QcomCamIfe780IHistOutput;

typedef struct __attribute__((packed)) QcomCamIfe780BHistOutput {
    uint32_t bins[1024]; /* 1024 x uint32_t = 4096 B */
} QcomCamIfe780BHistOutput;

typedef struct __attribute__((packed)) QcomCamIfe780LtmDcStats {
    uint32_t dc_grid[IFE780_LTM_DC_H][IFE780_LTM_DC_W]; /* 13 x 15 x 4 = 780 B */
} QcomCamIfe780LtmDcStats;

/* The BG statistics add up 18-bit pixels above the pedestal of 15360 (+0x04): 1023 << 8 in the raw data is 245504, and a
 * white field reads 262143 - 15360 = 246783, the threshold of the first request in the captured packets. The AEC
 * library takes them as 18 bits as well (aecxhwstatsconfig). */
#define IFE780_BG_SHIFT_10BIT          8U
#define IFE780_BG_SAT_FIRST            246783U
/* Thresholds of the captured packets from the second request on: AEC_BE 0.97656 and AWB_BG 0.94141 of the range above
 * the pedestal, 15360 on the rear cameras and 16352 on OV32C */
#define IFE780_AEC_SAT_REAR            240999U /* 0xEB59C000 >> 14 */
#define IFE780_AEC_SAT_FRONT           240030U /* 0xEA678000 >> 14 */
#define IFE780_AWB_SAT_REAR            232322U /* 0xE2E08000 >> 14 */
#define IFE780_AWB_SAT_FRONT           231388U /* 0xE1F70000 >> 14 */

typedef struct QcomCamIfe780BgCfg {
    uint32_t mod_base;      /* IFE780_STATS_AEC_BE_CFG / TINTLESS_BG_CFG / AWB_BG_CFG */
    uint8_t  wm_id;         /* WM11 / WM13 / WM14 */
    uint8_t  extended;      /* 0 = 24-byte regular cells, 1 = 80-byte unsaturated + saturated cells */
    uint16_t h_offset;
    uint16_t v_offset;
    uint16_t h_num;         /* 1..64 */
    uint16_t v_num;         /* 1..48 */
    uint16_t rgn_width;
    uint16_t rgn_height;
    uint32_t sat_thresh_18b;/* Pixels from here on count as saturated; 0 = the first request of the captured packets */
    uint64_t dma_iova;
} QcomCamIfe780BgCfg;

typedef struct QcomCamIfe780Rs16Cfg {
    uint16_t h_offset;
    uint16_t v_offset;
    uint16_t h_num;              /* 1..8 (recommended 8) */
    uint16_t v_num;              /* 1..1024 (recommended <= 512) */
    uint16_t rgn_width;          /* active_w / h_num */
    uint16_t rgn_height;         /* 1..32 lines per bin (typically 4, 8, or 16) */
    uint16_t first_rgn_width;    /* 0 -> rgn_width */
    uint16_t last_rgn_width;     /* 0 -> rgn_width */
    uint8_t  channel_sel;        /* 0 = Y-weighted BT.601 {19, 38, 7} */
    uint8_t  shift_bits;         /* 0..31 */
    uint8_t  frame_skip;         /* 0 or 1 = every frame; 3 = Chromatix 1-in-3 */
    uint8_t  pad;
    uint32_t bright_thr_18b;     /* 18-bit upper rejection threshold */
    uint32_t dark_thr_18b;       /* 18-bit lower rejection threshold */
    uint64_t dma_iova;
} QcomCamIfe780Rs16Cfg;

typedef struct QcomCamIfe780Caf10Cfg {
    uint16_t h_offset;     /* Grid left edge, raw pixels */
    uint16_t v_offset;     /* Grid top edge, raw lines */
    uint16_t h_num;        /* 1..48 */
    uint16_t v_num;        /* 1..48 */
    uint16_t rgn_width;    /* Cell width, 8..1024 */
    uint16_t rgn_height;   /* Cell height, 8..1024, even */
    uint16_t act_x_min;    /* Active window the filters run on; inclusive bounds */
    uint16_t act_y_min;
    uint16_t act_x_max;
    uint16_t act_y_max;
    uint32_t lut_bank;     /* Ping-pong bank 0/1 */
    uint32_t grid_dmi_iova;/* 2 x IFE780_CAF10_GRID_LUT_BYTES from qcom_cam_ife780_pack_caf10_grid() */
    uint32_t dma_bytes;    /* Output slot size; at least h_num * v_num * 32 */
    uint64_t dma_iova;
} QcomCamIfe780Caf10Cfg;

/* Parsed AEC_BE summary ready for qcom_cam_ae_step_from_hw_be() */
typedef struct QcomCamIfe780AecBeParsed {
    uint8_t  valid;
    uint8_t  pad[3];
    uint8_t  ae_grid_luma8[QCOM_CAM_AE_GRID_CELLS]; /* 16x16 linear luma */
    uint16_t ae_grid_luma16[QCOM_CAM_AE_GRID_CELLS]; /* The same with 256 per code */
    uint32_t avg_luma10;
    uint32_t p05_luma8;
    uint32_t p98_luma8;
    uint32_t sat_ratio_q10;
    uint32_t valid_cells;
} QcomCamIfe780AecBeParsed;

/* =========================================================================
 * 8. Hardware RS16 Anti-Flicker (AFD) Engine (com.qti.stats.afd.so Port)
 * ========================================================================= */
typedef enum QcomCamIfe780AfdState {
    IFE780_AFD_OFF         = 0,
    IFE780_AFD_DETECTING   = 1,
    IFE780_AFD_LOCKED_50HZ = 2,
    IFE780_AFD_LOCKED_60HZ = 3
} QcomCamIfe780AfdState;

typedef struct QcomCamIfe780AfdResult {
    QcomCamIfe780AfdState  state;
    QcomCamAntibandingMode antiband_mode;
    uint32_t               ratio_50_q16;   /* Normalized DFT energy ratio at 100 Hz (Q16) */
    uint32_t               ratio_60_q16;   /* Normalized DFT energy ratio at 120 Hz (Q16) */
    uint32_t               noise_ref_q16;  /* Max out-of-band reference ratio (80/140 Hz) */
    uint32_t               valid_cols;     /* Columns passing pixel_count validity gate */
    uint32_t               p_bins_50;      /* Spatial period in RS bins for 50 Hz (10.0 ms) */
    uint32_t               p_bins_60;      /* Spatial period in RS bins for 60 Hz (8.333 ms) */
    uint8_t                used_static_band;
    uint8_t                used_spectral;
    uint8_t                pad[2];
} QcomCamIfe780AfdResult;

typedef struct QcomCamIfe780AfdCtx {
    uint16_t prev_col_q8[IFE780_RS16_MAX_H_NUM][IFE780_AFD_MAX_V_BINS];
    uint32_t prev_col_mean_q8[IFE780_RS16_MAX_H_NUM];
    uint8_t  prev_col_valid[IFE780_RS16_MAX_H_NUM];
    uint16_t prev_v_num;
    uint8_t  prev_h_num;
    uint8_t  has_prev;
    uint64_t prev_sof_ns;
    uint32_t frame_cnt;
    uint8_t  confirm_50;
    uint8_t  confirm_60;
    uint8_t  confirm_clear;
    uint8_t  spectral_hz;  /* 0 = none, 50 or 60 = spectral sensor override */
    QcomCamIfe780AfdState state;
} QcomCamIfe780AfdCtx;

/* =========================================================================
 * 9. Public API Prototypes
 * ========================================================================= */

/* Dynamic 4-Sensor -> Full IFE 780 / Dual-IFE / IFE_LITE Routing */
uint32_t qcom_cam_ife780_bayer_hw_phase(QcomCamBayerFmt fmt);
void     qcom_cam_ife780_router_init(QcomCamIfe780Router *router);
int      qcom_cam_ife780_router_alloc(QcomCamIfe780Router *router, QcomCamSensorId sensor_id,
                                      const QcomCamSensorModeDesc *mode, int prefer_full_ife,
                                      QcomCamIfe780Route *out_route);
void     qcom_cam_ife780_router_free(QcomCamIfe780Router *router, const QcomCamIfe780Route *route);

/* Dual-IFE Striping & UBWC 4.0 Plane Geometry */
int      qcom_cam_ife780_compute_stripes(uint32_t in_w, uint32_t in_h,
                                         uint32_t out_w, uint32_t out_h,
                                         int is_ubwc, int enable_bpcabf,
                                         QcomCamIfe780StripePlan *out_plan);
int      qcom_cam_ife780_derive_sub_stripe(const QcomCamIfe780StripePlan *master_plan,
                                           uint32_t out_w, uint32_t out_h, int is_ubwc,
                                           QcomCamIfe780StripePlan *out_sub);
typedef struct QcomCamIfe780DsLayout {
    uint32_t ds4_w;
    uint32_t ds4_h;
    uint32_t ds4_stride;
    uint32_t ds4_scanlines;
    uint32_t ds16_w;
    uint32_t ds16_h;
    uint32_t ds16_stride;
    uint32_t ds16_scanlines;
} QcomCamIfe780DsLayout;

int      qcom_cam_ife780_calc_ubwc_planes(QcomCamIfe780SurfaceFmt fmt, uint32_t width, uint32_t height,
                                          uint32_t linear_stride_align, QcomCamIfe780UbwcLayout *out);
int      qcom_cam_ife780_calc_ds_layout(uint32_t full_w, uint32_t full_h, QcomCamIfe780DsLayout *out);

/* Chromatix -> Full IFE 780 Fixed-Point Compilers & LUT Packers */
void     qcom_cam_ife780_compile_bls12(QcomCamSensorId sensor_id, uint32_t analog_gain_q8,
                                       QcomCamIfe780BlsCompiled *out);
void     qcom_cam_ife780_compile_wb211(uint32_t g_q10, uint32_t b_q10, uint32_t r_q10,
                                       QcomCamIfe780WbCompiled *out);
void     qcom_cam_ife780_compile_wb211_d50(QcomCamSensorId sensor_id, QcomCamIfe780WbCompiled *out);
void     qcom_cam_ife780_compile_cc141(const int16_t ccm_rgb_q10[9], int is_display_p3,
                                       QcomCamIfe780CcCompiled *out);
void     qcom_cam_ife780_compile_cc141_sensor(QcomCamSensorId sensor_id, uint32_t cct_k,
                                              int is_display_p3, QcomCamIfe780CcCompiled *out);
void     qcom_cam_ife780_pack_lsc421_radial(uint32_t out[2U * IFE780_LSC_RADIAL_DMI_BYTES / 4U]);
void     qcom_cam_ife780_pack_lsc421_luts(const QcomCamLscTable *lsc,
                                          uint32_t out_grr[IFE780_LSC_NODES],
                                          uint32_t out_gbb[IFE780_LSC_NODES],
                                          uint32_t out_grid[IFE780_LSC_NODES]);

/* Window of the sensor field that a mode streams: scale = binning factor, window centred in the field. */
typedef struct QcomCamLscWindow {
    uint32_t full_w;
    uint32_t full_h;
    uint32_t stream_w;
    uint32_t stream_h;
    uint32_t scale;
} QcomCamLscWindow;

#define QCOM_CAM_LSC_EXT_W (FUXI_EEPROM_LSC_W + 2U)
#define QCOM_CAM_LSC_EXT_H (FUXI_EEPROM_LSC_H + 2U)

int      qcom_cam_ife780_lsc421_scale(const uint32_t mesh_q16[4][FUXI_EEPROM_LSC_NODES],
                                      const QcomCamLscWindow *win,
                                      int32_t ext[QCOM_CAM_LSC_EXT_H][QCOM_CAM_LSC_EXT_W],
                                      QcomCamLscTable *out);
/* Curve of the IFE GAMMA151 */
#define QCOM_CAM_IFE_GAMMA_DISPLAY    0U /* 8-bit gamma15_ipe_v2 */
#define QCOM_CAM_IFE_GAMMA_OFFICIAL   1U /* gamma15_ife_v2, which the reverse gamma of LTM201 undoes */
void     qcom_cam_ife780_pack_gamma151_lut(QcomCamSensorId sensor_id, uint32_t curve,
                                           uint32_t out_lut[IFE780_GAMMA151_ENTRIES]);
void     qcom_cam_ife780_pack_gamma151_linear_lut(uint32_t out_lut[IFE780_GAMMA151_ENTRIES]);
void     qcom_cam_ife780_pack_uvgamma101_lut(uint32_t out_lut[IFE780_UVGAMMA101_ENTRIES]);
#define IFE780_DSX_Y_WORDS            192U
#define IFE780_DSX_Y_DMI_BYTES        (IFE780_DSX_Y_WORDS * 4U)
#define IFE780_DSX_C_WORDS            96U
#define IFE780_DSX_C_DMI_BYTES        (IFE780_DSX_C_WORDS * 4U)
void     qcom_cam_ife780_pack_dsx_luts(uint32_t out_y[IFE780_DSX_Y_WORDS],
                                       uint32_t out_c[IFE780_DSX_C_WORDS]);
int      qcom_cam_ife780_cst12_regs(QcomCamIfe780ColorSpace cs, uint32_t out_regs[18]);

/* RT-CDM 2.1 Full IFE 780 IPP & BUS_WR Command Buffer Emitters */
#define IFE780_CDM_STAGE_TOP      (1U << 0) /* safe-bypass + CORE_CFG_0..2 + SFE_HDR_MUX */
#define IFE780_CDM_STAGE_IQ_REGS  (1U << 1) /* DEMUX10..CST12 + output paths + WAIT_TRIGGER */
#define IFE780_CDM_STAGE_DMI_LUTS (1U << 2) /* LSC421 + GAMMA151 DMI LUT uploads */
#define IFE780_CDM_STAGE_ALL      (IFE780_CDM_STAGE_TOP | IFE780_CDM_STAGE_IQ_REGS | IFE780_CDM_STAGE_DMI_LUTS)

uint32_t qcom_cam_ife780_wm_addr_cfg_off(uint8_t wm_id);
int      qcom_cam_ife780_emit_safe_bypass(QcomCamCdmBuf *buf);
int      qcom_cam_ife780_emit_mnds23(QcomCamCdmBuf *buf, uint32_t mnds_base,
                                     uint32_t in_w, uint32_t in_h,
                                     uint32_t out_w, uint32_t out_h,
                                     uint32_t h_pixel_offset, uint32_t h_phase_init_override,
                                     int use_phase_override, int is_chroma);
int      qcom_cam_ife780_emit_pipeline_cdm_stages(QcomCamCdmBuf *buf, const QcomCamIfe780Route *route,
                                                  const QcomCamIfe780PipeCfg *cfg,
                                                  uint32_t stage_mask,
                                                  int is_secondary_stripe, int emit_csid_rup,
                                                  int emit_gen_irq, uint8_t irq_cookie);
int      qcom_cam_ife780_emit_pipeline_cdm(QcomCamCdmBuf *buf, const QcomCamIfe780Route *route,
                                           const QcomCamIfe780PipeCfg *cfg,
                                           int is_secondary_stripe, int emit_csid_rup,
                                           int emit_gen_irq, uint8_t irq_cookie);
int      qcom_cam_ife780_emit_wm_config(QcomCamCdmBuf *buf, const QcomCamIfe780WmCfg *cfg);
int      qcom_cam_ife780_emit_display_full_iosurface(QcomCamCdmBuf *buf,
                                                     uint64_t y_iova, uint32_t y_stride,
                                                     uint64_t uv_iova, uint32_t uv_stride,
                                                     uint32_t width, uint32_t height,
                                                     const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_video_full_ubwc_tp10(QcomCamCdmBuf *buf,
                                                   uint64_t base_iova, uint32_t width, uint32_t height,
                                                   const QcomCamIfe780StripeGeom *opt_stripe,
                                                   QcomCamIfe780UbwcLayout *out_layout);
int      qcom_cam_ife780_emit_video_full_linear_nv12(QcomCamCdmBuf *buf,
                                                     uint64_t y_iova, uint32_t y_stride,
                                                     uint64_t uv_iova, uint32_t uv_stride,
                                                     uint32_t width, uint32_t height,
                                                     const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_vid_ds_wms(QcomCamCdmBuf *buf,
                                         uint64_t ds4_iova, uint64_t ds16_iova,
                                         uint32_t full_w, uint32_t full_h,
                                         const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_disp_ds_wms(QcomCamCdmBuf *buf,
                                          uint64_t ds4_iova, uint64_t ds16_iova,
                                          uint32_t full_w, uint32_t full_h,
                                          const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_fd_y8(QcomCamCdmBuf *buf, uint64_t y_iova,
                                    uint32_t width, uint32_t height, uint32_t src_fps);
int      qcom_cam_ife780_emit_fd_y8_ex(QcomCamCdmBuf *buf, uint64_t y_iova,
                                       uint32_t width, uint32_t height, uint32_t src_fps,
                                       const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_fd_nv12_ex(QcomCamCdmBuf *buf, uint64_t y_iova, uint64_t uv_iova,
                                         uint32_t width, uint32_t height, uint32_t src_fps,
                                         const QcomCamIfe780StripeGeom *opt_stripe);
int      qcom_cam_ife780_emit_comp_groups(QcomCamCdmBuf *buf,
                                          const uint32_t group_wm_masks[IFE780_COMP_GROUP_COUNT],
                                          uint32_t irq_mask0, uint32_t irq_mask1);

/* Direct MMIO Reset & BUS_WR Composite-Group IRQ Demux */
int      qcom_cam_ife780_reset(const QcomCamOps *ops, uint32_t vfe_region);
int      qcom_cam_ife780_handle_bus_irq(const QcomCamOps *ops, uint32_t vfe_region,
                                        QcomCamIfe780BusIrqEvent *out_ev);

/* Hardware 3A / AFD / CAF / Hist / LTM Stats CDM Emitters */
int      qcom_cam_ife780_emit_bg_stats(QcomCamCdmBuf *buf, const QcomCamIfe780BgCfg *cfg);
int      qcom_cam_ife780_emit_rs16_stats(QcomCamCdmBuf *buf, const QcomCamIfe780Rs16Cfg *cfg);
int      qcom_cam_ife780_caf10_layout(uint32_t raw_w, uint32_t raw_h, const QcomCamAfRoi *roi,
                                      QcomCamIfe780Caf10Cfg *out);
void     qcom_cam_ife780_pack_caf10_grid(const QcomCamIfe780Caf10Cfg *cfg, uint32_t *lut);
int      qcom_cam_ife780_emit_caf10_stats(QcomCamCdmBuf *buf, const QcomCamIfe780Caf10Cfg *cfg);
int      qcom_cam_ife780_emit_bhist_stats(QcomCamCdmBuf *buf, int is_bhist0, uint32_t in_w, uint32_t in_h,
                                          uint32_t lut_bank, uint64_t dma_iova);
int      qcom_cam_ife780_emit_ihist_stats(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                          uint32_t lut_bank, uint64_t dma_iova);
int      qcom_cam_ife780_emit_ihist_stats_ex(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                             uint32_t lut_bank, uint32_t dmi_zero_iova,
                                             uint64_t dma_iova);
int      qcom_cam_ife780_emit_ihist_stats_win(QcomCamCdmBuf *buf, uint32_t full_w, uint32_t in_h,
                                              uint32_t h_offset, uint32_t h_width,
                                              uint32_t lut_bank, uint32_t dmi_zero_iova,
                                              uint64_t dma_iova);
int      qcom_cam_ife780_emit_ltm_stats(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                        uint32_t lut_bank, uint64_t dma_iova);

/* Zero-Copy Hardware Stats Parsers (WM11..26) */
int      qcom_cam_ife780_parse_aec_be(const void *buf, uint32_t h_num, uint32_t v_num,
                                      int extended, uint32_t shift, QcomCamIfe780AecBeParsed *out);
/* Cells of an extended BG grid in a region with more than pct percent of saturated pixels */
uint32_t qcom_cam_ife780_saturated_cells(const void *buf, uint32_t h_num, uint32_t v_num, const QcomCamAfRoi *roi,
                                         uint32_t pct);
int      qcom_cam_ife780_parse_awb_bg(const void *buf, uint32_t h_num, uint32_t v_num,
                                      int extended, uint32_t shift, const QcomCamIspConfig *cfg, QcomCamCompactStats *out_stats);
uint64_t qcom_cam_ife780_parse_caf10(const QcomCamIfe780CafRoiCell *cells,
                                     uint32_t h_num, uint32_t v_num, const QcomCamAfRoi *opt_roi);
void     qcom_cam_ife780_merge_ihist(const QcomCamIfe780IHistOutput *left,
                                     const QcomCamIfe780IHistOutput *right,
                                     QcomCamIfe780IHistOutput *out);
uint32_t qcom_cam_ife780_parse_ltm_dc_mean(const QcomCamIfe780LtmDcStats *stats);

/* BPCABF411, PDPC311, GIC311 and LCAC111 with the settings of the official library for the full 4:3 mode.
 * mask uses QCOM_CAM_IQ_IFE_* >> 8. The LUTs do not depend on the gain: pass lut_iova (IFE780_IQ_LUT_BYTES,
 * filled by qcom_cam_ife780_pack_iq_luts) once at stream start and 0 for the later frames. */
#define IFE780_IQ_LUT_BYTES   0x0600U

/* GTM131 with a gain of 1.0; the table goes to bank 0 */
#define IFE780_GTM131_DMI_BYTES 2048U
/* unity: a gain of 1.0 at every level */
void qcom_cam_ife780_pack_gtm131(QcomCamSensorId id, uint32_t lux_idx, uint32_t adrc_q8, int unity,
                                 uint32_t out[IFE780_GTM131_DMI_BYTES / 4U]);
int  qcom_cam_ife780_emit_gtm131(QcomCamCdmBuf *buf, uint32_t lut_iova, uint32_t lut_bank);
void     qcom_cam_ife780_pack_iq_luts(QcomCamSensorId sensor_id, uint8_t *dst);
int      qcom_cam_ife780_emit_iq_modules(QcomCamCdmBuf *buf, QcomCamSensorId sensor_id,
                                         uint32_t in_w, uint32_t in_h, uint32_t mask, uint32_t gain_node,
                                         uint32_t wb_r_q10, uint32_t wb_g_q10, uint32_t wb_b_q10,
                                         uint32_t lut_iova);

/* Hardware RS16 Anti-Flicker (AFD) Engine & FLL-Invariant Band Step */
const int16_t *qcom_cam_ife780_afd_sin_q10_lut(void); /* Verbatim 720-entry com.qti.stats.afd.so LUT */
void     qcom_cam_ife780_band_steps(uint64_t pixel_clk_hz, uint32_t llp,
                                    uint32_t *out_50hz, uint32_t *out_60hz);
uint32_t qcom_cam_ife780_afd_correlate_q10(const int32_t *diff, uint32_t v_num, uint32_t p_bins,
                                           int64_t *out_sin, int64_t *out_cos);
void     qcom_cam_ife780_afd_init(QcomCamIfe780AfdCtx *ctx);
void     qcom_cam_ife780_afd_set_spectral_hz(QcomCamIfe780AfdCtx *ctx, uint8_t hz);
int      qcom_cam_ife780_afd_process_rs16(QcomCamIfe780AfdCtx *ctx,
                                          const QcomCamIfe780Rs16Word *rs_left, uint32_t h_left,
                                          const QcomCamIfe780Rs16Word *rs_right, uint32_t h_right,
                                          uint32_t v_num, uint32_t rgn_width, uint32_t rgn_height,
                                          uint64_t pixel_clk_hz, uint32_t llp, uint64_t sof_ns,
                                          QcomCamIfe780AfdResult *out_res);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_IFE780_H */
