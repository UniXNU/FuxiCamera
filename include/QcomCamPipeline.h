/*
 * QcomCamPipeline.h - Pure-hardware SM8550 Titan 780 4-camera zero-copy pipeline:
 *   - 4-CB Stage-1 4 KiB SMMU (CB_IFE, CB_ICP, CB_CDM, CB_JPEG)
 *   - 13-NIU CAMNOC + dynamic 4-NIU SmartQoS & Lucid Ole PLL clock/BW scaling
 *   - 5x RT-CDM 2.1 command-buffer submission + atomic CSID_RUP_AUP_CMD
 *   - Dynamic 4-sensor -> Full IFE0/1/2 / Dual-IFE (> 4608 px) / IFE_LITE router
 *   - Path A: CSID -> IFE 780 -> 4-slot UBWC 4.0 TP10 -> IPE 680 (ICA411 OIS+EIS+LDC+Rot/Mirror,
 *             ANR14, TF22, LTM20, ASF35) -> simultaneous Display+Video+App NC-OS IOSurface IOVAs
 *   - Path B: CSID -> IFE 780 DISPLAY_FULL (WM[4..5]) -> direct Linear NV12 NC-OS IOSurface
 *             (1080p@120/240 slow-mo OR direct-IFE mode when ICP PIL is unavailable)
 *   - Path C: BPS 680 offline Bayer -> IPE 680 STILL_OUT -> direct NC-OS still IOSurface
 *             (50MP/32MP/12MP ZSL stills & 4th concurrent camera)
 *   - Hardware 3A/AFD/CAF10/LTM/FD closed loop (AEC_BE, AWB_BG, CAF10, RS16 AFD, LTM_STATS, FD)
 *   - Zero CPU pixel computation!
 */
#ifndef QCOM_CAM_PIPELINE_H
#define QCOM_CAM_PIPELINE_H

#include "QcomCamHw.h"
#include "QcomCamSmmu.h"
#include "QcomCamCdm.h"
#include "QcomCamCci.h"
#include "QcomCamCsiphy.h"
#include "QcomCamCsid.h"
#include "QcomCamVfe.h"
#include "QcomCamIfe780.h"
#include "QcomCamIcpHfi.h"
#include "QcomCamIpeBps.h"
#include "QcomCamSensor.h"
#include "QcomCamFocus.h"
#include "QcomCamIsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_CAM_ACTIVE_STREAMS    4U
#define QCOM_CAM_RAW_RING_SLOTS    3U
#define QCOM_CAM_PD_RING_SLOTS     3U
#define QCOM_CAM_TP10_RING_SLOTS   4U
#define QCOM_CAM_CDM_PING_PONG     2U
#define QCOM_CAM_ZC_QUEUE_CAP      64U
#define QCOM_CAM_HW_DONE_RING_CAP  512U /* power of 2 (> 4 streams x 68 = 272 max flush completions) */
#define QCOM_CAM_SLOT_FRESH_BIT    0x80000000U
#define QCOM_CAM_SLOT_IDX_MASK     0x00000003U

/* ---- Fixed 4 KiB-aligned Hardware Slab Layouts (WB-IS, dma-coherent) ---- */
/* LUT slab (CB_CDM 32-bit IOVA) */
#define QCOM_CAM_LUT_OFF_LSC_GRR      0x0000U
#define QCOM_CAM_LUT_OFF_LSC_GBB      0x0400U
#define QCOM_CAM_LUT_OFF_LSC_GRID     0x0800U
#define QCOM_CAM_LUT_OFF_GAMMA_R      0x0C00U
#define QCOM_CAM_LUT_OFF_GAMMA_G      0x1000U
#define QCOM_CAM_LUT_OFF_GAMMA_B      0x1400U
#define QCOM_CAM_LUT_OFF_LTM_LA       0x1800U
#define QCOM_CAM_LUT_OFF_IHIST_ZERO   0x2000U /* 1 KiB zeroed DMI init buffer for IFEIHist (0xC008) */
#define QCOM_CAM_LUT_OFF_DSX_Y        0x2400U /* 768 B (192 words) DSX101 Y polyphase DMI LUT (0xA008) */
#define QCOM_CAM_LUT_OFF_DSX_C        0x2800U /* 384 B (96 words)  DSX101 C polyphase DMI LUT (0xA208) */
#define QCOM_CAM_LUT_OFF_CAF_GRID0    0x2A00U /* 384 B CAF10 grid tables for DMI bank 0 (0xC608, tables 3 and 4) */
#define QCOM_CAM_LUT_OFF_CAF_GRID1    0x2E00U /* 384 B CAF10 grid tables for DMI bank 1 */
#define QCOM_CAM_LUT_OFF_UVGAMMA      0x2C00U /* 512 B (128 words) UVGamma101 DMI LUT (0x6308) */
#define QCOM_CAM_LUT_OFF_ZERO_4K      0x3000U /* 4 KiB zeroed DMI slab (LSC banks 4..7 & aux DMI) */
#define QCOM_CAM_LUT_OFF_LSC_GRR1     0x4000U /* LSC mesh for DMI bank 1 of a running stream */
#define QCOM_CAM_LUT_OFF_LSC_GBB1     0x4400U
#define QCOM_CAM_LUT_OFF_IFE_IQ       0x4800U /* 1.5 KiB BPCABF411, PDPC311, GIC311 and LCAC111 DMI LUTs */
#define QCOM_CAM_LUT_OFF_GTM131       0x5000U /* 2 KiB GTM131 DMI LUT for bank 0, bank 1 behind it */
#define QCOM_CAM_LUT_SLAB_BYTES       0x6000U /* 24 KiB */

/* Hardware 3A / AFD / CAF10 / LTM / FD Stats slab (CB_IFE WB-IS) — non-overlapping 4 KiB-aligned regions */
#define QCOM_CAM_STATS_OFF_AEC_BE     0x00000U /* 16x16 x 24B = 6,144 B (32 KiB slot) */
#define QCOM_CAM_STATS_OFF_AWB_BG     0x08000U /* up to 64x48 x 64B (256 KiB slot: 0x08000..0x48000) */
#define QCOM_CAM_STATS_OFF_CAF10      0x48000U /* 5x5 x 32B = 800 B (32 KiB slot) */
#define QCOM_CAM_STATS_CAF10_SLOT     0x08000U
#define QCOM_CAM_STATS_OFF_RS16       0x50000U /* 8x256 up to 16B/cell = 32,768 B (0x50000..0x58000) */
#define QCOM_CAM_STATS_OFF_LTM_DC     0x58000U /* 15x13 x  4B =   780 B */
#define QCOM_CAM_STATS_OFF_BHIST      0x59000U /* 4,096 B */
#define QCOM_CAM_STATS_OFF_IHIST      0x5A000U /* 2,048 B */
#define QCOM_CAM_STATS_OFF_FD_Y8      0x05C000U /* 640x480 = 307,200 B (0x4B000 -> 0xA7000) */
#define QCOM_CAM_STATS_OFF_FD_C       0x0A8000U /* 640x240 = 153,600 B (0x25800 -> 0xCE000) */
#define QCOM_CAM_STATS_OFF_VID_DS4    0x0D0000U /* WM2 DS_4 up to 512*8*384 = 1.5 MiB (0x180000 -> 0x250000) */
#define QCOM_CAM_STATS_OFF_VID_DS16   0x250000U /* WM3 DS_16 up to 128*8*96 = 96 KiB (0x20000 -> 0x270000) */
#define QCOM_CAM_STATS_OFF_DISP_DS4   0x270000U /* WM6 DISP_DS_4 up to 512*8*384 = 1.5 MiB (0x180000 -> 0x3F0000) */
#define QCOM_CAM_STATS_OFF_DISP_DS16  0x3F0000U /* WM7 DISP_DS_16 up to 128*8*96 = 96 KiB (0x20000 -> 0x410000) */
#define QCOM_CAM_STATS_SLAB_BYTES     0x420000U /* 4.125 MiB (16 KiB aligned, covers 3A/AFD/FD/DS4/DS16) */

/* ICP IPE/BPS Indirect Command / Striping / ICA / IQ / Scratch slab (CB_ICP SHARED_ICP 32-bit WB-IS) */
#define QCOM_CAM_IPE_INFLIGHT_SLOTS     4U

#define QCOM_CAM_ICPW_OFF_IPE_CFG       0x00000U /* QcomCamIpeConfigIo (0x2E18 B -> 0x3000) */
#define QCOM_CAM_ICPW_OFF_BPS_CFG       0x03000U /* QcomCamBpsConfigIo (0x04E0 B -> 0x1000) */
#define QCOM_CAM_ICPW_OFF_BPS_FP        0x04000U /* QcomCamBpsFrameProcess (0x1350 B -> 0x2000) */
#define QCOM_CAM_ICPW_OFF_BPS_IQ        0x06000U /* QcomCamBpsIqSettingsBlob (0x04FC B -> 0x1000) */
#define QCOM_CAM_ICPW_OFF_BPS_STRIPE    0x0007000U /* BPS striping blob (0x20000 B = 128 KiB cap) */
#define QCOM_CAM_ICPW_CAP_BPS_STRIPE    0x0020000U
#define QCOM_CAM_ICPW_OFF_BPS_CDM       0x0027000U /* BPS embedded CDM BL (64 KiB) */
#define QCOM_CAM_ICPW_OFF_CDM_ARR_BPS   0x0037000U /* QcomCamIcpCdmProgramArray (BPS) */
#define QCOM_CAM_ICPW_OFF_IPE_STILL_CFG 0x003C000U /* QcomCamIpeConfigIo of the still handle (0x2E18 B -> 0x3000) */
#define QCOM_CAM_ICPW_OFF_BPS_SCRATCH   0x0040000U /* Dedicated BPS Slot 11 scratch (4 MiB for 4096x3072) */
#define QCOM_CAM_ICPW_CAP_BPS_SCRATCH   0x0400000U
#define QCOM_CAM_ICPW_OFF_BPS_FW_CDM    0x0440000U /* Dedicated BPS FW-compiled cdmBufferAddress (4 MiB) */
#define QCOM_CAM_ICPW_CAP_BPS_FW_CDM    0x0400000U
#define QCOM_CAM_ICPW_OFF_IPE_SCRATCH   0x0840000U /* Dedicated IPE Slot 16 scratch (24 MiB for 4096x3072 s2_off1=0x152D000) */
#define QCOM_CAM_ICPW_CAP_IPE_SCRATCH   0x1800000U
#define QCOM_CAM_ICPW_OFF_SCRATCH       QCOM_CAM_ICPW_OFF_IPE_SCRATCH
#define QCOM_CAM_ICPW_CAP_SCRATCH       QCOM_CAM_ICPW_CAP_IPE_SCRATCH

/* Dedicated 256 KiB IPE DMI table slab (Gamma15 3x1024 B + LTM20 + ICA1 + headroom) */
#define QCOM_CAM_ICPW_OFF_IPE_DMI       0x2040000U
#define QCOM_CAM_ICPW_CAP_IPE_DMI       0x0040000U
#define QCOM_CAM_ICPW_IPE_DMI_STRIDE    0x0008000U /* per in-flight slot */
#define QCOM_CAM_IPE_DMI_OFF_2DLUT      0x1000U    /* 0x0000: GAMMA15 G, B, R and UVGAMMA */
#define QCOM_CAM_IPE_DMI_OFF_ANR        0x2100U
#define QCOM_CAM_IPE_DMI_OFF_LTM        0x2800U
#define QCOM_CAM_IPE_DMI_OFF_ASF        0x4000U
#define QCOM_CAM_IPE_DMI_OFF_HNR        0x6200U

/* FW-compiled IPE cdmBufferAddress: the firmware writes each frame's hardware command lists here, so every
 * in-flight frame owns a separate buffer. Xiaomi 13 passes 0x80000 per frame at every resolution and keeps a
 * pool of 8 per session (golden_icp_dump M11/M14/M19/R21/R27/R31/R33). IpeConfigIoResult.cdmBufferSize
 * (0x1403190) is a worst case; a 4000x3000 -> 2304x1650 3-pass frame uses 0x38818. */
#define QCOM_CAM_ICPW_OFF_IPE_FW_CDM    0x2080000U
#define QCOM_CAM_ICPW_CAP_IPE_FW_CDM    0x0080000U
#define QCOM_CAM_ICPW_IPE_FW_CDM(s)     (QCOM_CAM_ICPW_OFF_IPE_FW_CDM + (uint32_t)(s) * QCOM_CAM_ICPW_CAP_IPE_FW_CDM)

/* Disjoint per-slot IPE descriptor slices (4 x 0x40000 = 0x100000) so frame N+1 never overwrites
 * frame N's live descriptors (FP, IQ, striping, ICA DMI, CDM arrays). */
#define QCOM_CAM_ICPW_IPE_SLOTS_BASE    0x2300000U /* One unused CDM slice after the four in use */
#define QCOM_CAM_ICPW_IPE_SLOT_STRIDE   0x40000U /* 256 KiB per in-flight slot (16 KiB aligned) */
#define QCOM_CAM_ICPW_SLOT_IPE_FP       0x00000U /* QcomCamIpeFrameProcess (0xA108 B -> 0xB000) */
#define QCOM_CAM_ICPW_SLOT_IPE_IQ       0x0B000U /* QcomCamIpeIqSettingsBlob (0x18DC B -> 0x2000) */
#define QCOM_CAM_ICPW_SLOT_IPE_STRIPE   0x0D000U /* IPE striping blob (0x24000 B cap) */
#define QCOM_CAM_ICPW_CAP_IPE_STRIPE    0x24000U
#define QCOM_CAM_ICPW_SLOT_ICA_EVEN     0x31000U /* ICA1 DMI Sel 2 even bank (0x3580 B -> 0x4000) */
#define QCOM_CAM_ICPW_SLOT_ICA_ODD      0x35000U /* ICA1 DMI Sel 3 odd bank  (0x3580 B -> 0x4000) */
#define QCOM_CAM_ICPW_SLOT_ICA_PERSP    0x39000U /* ICA1 DMI Sel 1 persp (0x0120 B) */
#define QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ   0x39400U /* Contiguous CDMProgramArray table base (0x1000 B: 0x000..0xF08) */
#define QCOM_CAM_ICPW_SLOT_CDM_ARR_EMPTY_OFF  0x0040U /* Relative offset to empty {0, 0} array */
#define QCOM_CAM_ICPW_SLOT_CDM_ARR_PRELTM_OFF 0x0100U /* Relative offset to Pre-LTM IQ array */
#define QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA  0x39730U /* QcomCamIcpCdmProgramArray (ICA1, rel +0x0330 per R21/R26) */
#define QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA_OFF (QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA - QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ)
#define QCOM_CAM_ICPW_SLOT_IPE_CDM_IQ   0x3A400U /* IPE embedded IQ/ANR/LTM CDM BLs (12 KiB -> 0x3D400) */
#define QCOM_CAM_ICPW_SLOT_IPE_CDM_ICA  0x3D400U /* IPE embedded ICA CDM BL (6 KiB -> 0x3EC00) */

#define QCOM_CAM_ICPW_SLOT_BASE(s)      (QCOM_CAM_ICPW_IPE_SLOTS_BASE + (uint32_t)(s) * QCOM_CAM_ICPW_IPE_SLOT_STRIDE)
#define QCOM_CAM_ICPW_OFF_IPE_FP        (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_FP)
#define QCOM_CAM_ICPW_OFF_IPE_IQ        (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_IQ)
#define QCOM_CAM_ICPW_OFF_IPE_STRIPE    (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_STRIPE)
#define QCOM_CAM_ICPW_OFF_ICA_EVEN      (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_ICA_EVEN)
#define QCOM_CAM_ICPW_OFF_ICA_ODD       (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_ICA_ODD)
#define QCOM_CAM_ICPW_OFF_ICA_PERSP     (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_ICA_PERSP)
#define QCOM_CAM_ICPW_OFF_CDM_ARR_IQ    (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ)
#define QCOM_CAM_ICPW_OFF_CDM_ARR_ICA   (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA)
#define QCOM_CAM_ICPW_OFF_IPE_CDM_IQ    (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_CDM_IQ)
#define QCOM_CAM_ICPW_OFF_IPE_CDM_ICA   (QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_CDM_ICA)

/* Dedicated 1 MiB OUT_VIDEO (slot 9) NV12 scratch target (covers 320x240 and 640x480 aux streams). */
#define QCOM_CAM_ICPW_OFF_IPE_AUX_VID   0x2400000U
#define QCOM_CAM_ICPW_CAP_IPE_AUX_VID   0x0100000U

#define QCOM_CAM_ICP_WORK_SLAB_BYTES    0x2500000U /* 37 MiB */

/* Hardware event bits posted by hard ISRs (lock-free atomic OR) for RT worker processing */
#define QCOM_CAM_HWEVT_CSID_SOF       (1U << 0)
#define QCOM_CAM_HWEVT_IFE_VIDEO      (1U << 1)
#define QCOM_CAM_HWEVT_IFE_DISP       (1U << 2)
#define QCOM_CAM_HWEVT_IFE_STATS      (1U << 3)
#define QCOM_CAM_HWEVT_IFE_FD         (1U << 4)
#define QCOM_CAM_HWEVT_IFE_PDAF       (1U << 5)
#define QCOM_CAM_HWEVT_BPS_DONE       (1U << 6)
#define QCOM_CAM_HWEVT_CDM_DONE       (1U << 7)
#define QCOM_CAM_HWEVT_CDM_ERR        (1U << 8)
#define QCOM_CAM_HWEVT_ICP_DONE       (1U << 9)
#define QCOM_CAM_HWEVT_STILL_REQ      (1U << 10)
#define QCOM_CAM_HWEVT_IFE_CAF        (1U << 11)
#define QCOM_CAM_HWEVT_CSID_RUP       (1U << 12) /* The IFE took the armed buffer, or half a frame passed */

/* TMP_CAMDBG live bisection flags (removed once camera bring-up is complete) */
#define QCOM_CAM_DBG_FORCE_PATH_B     (1U << 0) /* Force DISPLAY_FULL WM4/5 Linear NV12 */
#define QCOM_CAM_DBG_MINIMAL_IFE      (1U << 1) /* Bypass DemuxBLS/BLS/LSC/WB/CC/Gamma */
#define QCOM_CAM_DBG_ENABLE_WM10_RAW  (1U << 2) /* Also enable WM10 PIXEL_RAW (PLAIN16_10) */
#define QCOM_CAM_DBG_CPU_CSID_RUP     (1U << 3) /* Pulse CSID0 RUP_AUP via CPU MMIO on SOF */
#define QCOM_CAM_DBG_ENABLE_PERF      (1U << 4) /* Write dbg_perf0/1 to VFE0 0x100/0x118 on start */
#define QCOM_CAM_DBG_NO_STATS         (1U << 5) /* Skip BE/BG/RS/IHIST/FD WMs */
#define QCOM_CAM_DBG_SINGLE_BL        (1U << 6) /* Single un-staged init CDM BL */
#define QCOM_CAM_DBG_VID_1080P        (1U << 7) /* Downscale VIDEO_FULL to 1920x1080 via MNDS_Y */
#define QCOM_CAM_DBG_NO_DS            (1U << 8) /* Skip DSX/DS4/DS16 R2PD sub-paths & WM2/3/6/7 */
#define QCOM_CAM_DBG_FORCE_SINGLE_IFE (1U << 9) /* Force single-IFE even for >3264 px modes */
#define QCOM_CAM_DBG_GOLDEN_REPLAY    (1U << 10)/* Replay verbatim Xiaomi 13 imx800_photo_4096x3072 Dual-IFE regs */
#define QCOM_CAM_DBG_UNMASK_WM_DONE   (1U << 11)/* Unmask BUS_IRQ_MASK_1 (0x07FFFFFF) to capture per-WM done IRQs */
#define QCOM_CAM_DBG_NO_VID_WM        (1U << 12)/* TMP_CAMDBG: skip WM0/1 VIDEO_FULL so WM4/5 never shares scratch */
#define QCOM_CAM_DBG_NO_DISP_WM       (1U << 13)/* TMP_CAMDBG: skip WM4/5 DISPLAY_FULL */
#define QCOM_CAM_DBG_IPE_NO_TNR       (1U << 14)/* TMP_CAMDBG: disable TNR s4/s10 in IPE_CONFIG_IO/FP */
#define QCOM_CAM_DBG_IPE_GOLDEN_FMT   (1U << 15)/* TMP_CAMDBG: match hal3_dump mf->formats [20,20,..,10,10] */
#define QCOM_CAM_DBG_IPE_ICA_SKIP     (1U << 16)/* TMP_CAMDBG: arr_ica programType=0xFF SKIP */
#define QCOM_CAM_DBG_IPE_NO_ICA_EN    (1U << 17)/* TMP_CAMDBG: set IpeIQSettings ICA1.isGridEnable=0 */
#define QCOM_CAM_DBG_IPE_4PASS        (1U << 18)/* TMP_CAMDBG: build 4-pass IPE striping blob */
#define QCOM_CAM_DBG_IPE_EMPTY_PRELTM (1U << 19)/* TMP_CAMDBG: point PreLtm at empty {0,0} CDMProgramArray */
#define QCOM_CAM_DBG_IPE_EMPTY_ICA1   (1U << 20)/* TMP_CAMDBG: point ICA1 at empty {0,0} CDMProgramArray */
#define QCOM_CAM_DBG_IPE_NO_IQ_DMI    (1U << 21)/* TMP_CAMDBG: omit LTM/Gamma DMI uploads in PreLtm IQ CDM */
#define QCOM_CAM_DBG_IPE_MIN_IQ       (1U << 22)/* TMP_CAMDBG: disable ANR/LTM/ASF/TF in IpeIQSettings + PreLtm */
#define QCOM_CAM_DBG_IPE_RTL_STRIPES  (1U << 23)/* TMP_CAMDBG: right-to-left stripe order + rsc=1 + recalculate=1 */
#define QCOM_CAM_DBG_IPE_NO_PP_EMPTY  (1U << 24)/* TMP_CAMDBG: leave disabled cdmProgramArray*Addr=0 (not empty_off) */
#define QCOM_CAM_DBG_IPE_GOLD_CDM     (1U << 25)/* TMP_CAMDBG: exact golden hal3_dump PreLtm[0]+PostLtm[0]+ICA2 */
#define QCOM_CAM_DBG_IPE_ONE_SHOT     (1U << 26)/* TMP_CAMDBG: halt IPE resubmission after first done_err != 0 */
#define QCOM_CAM_DBG_IPE_NO_CROPPASS  (1U << 27)/* TMP_CAMDBG: zero cropPass[6..11,13] */
#define QCOM_CAM_DBG_IPE_EN_CROPSTRIPE (1U << 28)/* TMP_CAMDBG: re-enable cropStripe[0] */
#define QCOM_CAM_DBG_IPE_NO_EIS_MARG  (1U << 29)/* TMP_CAMDBG: zero eis_margin_x/y */
#define QCOM_CAM_DBG_IPE_SWAP_DV      (1U << 30)/* TMP_CAMDBG: swap DISP(20)/VIDEO(21) port indices matching golden p2 */
#define QCOM_CAM_DBG_IPE_OLD_MNDS     (1U << 31)/* TMP_CAMDBG: restore PR#88 chroma in_len>>1 + pw/pixel_offset MNDS */

/* TMP_CAMDBG second bank (camdbg cfg2 <hex>) for single-boot isolation of PR#91 vs PR#94 + M14/M15 fields */
#define QCOM_CAM_DBG2_NO_MOD1D        (1U << 0)  /* zero pass/stripe module1d */
#define QCOM_CAM_DBG2_RECALC_0        (1U << 1)  /* mf->recalculate = 0 */
#define QCOM_CAM_DBG2_NO_CS89         (1U << 2)  /* zero cropStripe[0..21] */
#define QCOM_CAM_DBG2_ALL_PORTS       (1U << 3)  /* fill lineRange/pixelRange for all 42 ports */
#define QCOM_CAM_DBG2_DISP_IN_M12     (1U << 4)  /* move DISP mnds[3,4]/crop[8,9] into [1,2]/[6,7] */
#define QCOM_CAM_DBG2_LTM_EN_1        (1U << 5)  /* LTMDCEnable=1, LTMIPEnable=1 */
#define QCOM_CAM_DBG2_MNDS_OUT_LAST   (1U << 6)  /* mnds.cropParams.lastOut = output_l - 1 */
#define QCOM_CAM_DBG2_NO_ICA_EN       (1U << 7)  /* zero IQ ICA1/2 flags (+0x34/44/b0/280/290) */
#define QCOM_CAM_DBG2_NO_ZOOMWIN      (1U << 8)  /* zero pass.zoomWindow */
#define QCOM_CAM_DBG2_BYPASS_IQ_CDM   (1U << 9)  /* empty PreLtm & PostLtm program arrays */
#define QCOM_CAM_DBG2_STRIPE1_COPY    (1U << 10) /* copy stripe[0] edge flags to stripe[1] */
#define QCOM_CAM_DBG2_M15_ISPCONFIG   (1U << 11) /* populate mf->ispConfig (+0x2fa4..+0x3254) from M15 */
#define QCOM_CAM_DBG2_M14_MOD1D_EXT   (1U << 12) /* populate dsx/ltmDc/ltmIp/anr/qos/ltm_rgb from M14 */
#define QCOM_CAM_DBG2_OLD_FMT         (1U << 13) /* mf->formats = [14,14,..,20,20] */
#define QCOM_CAM_DBG2_NO_POST_CDM     (1U << 14) /* zero PostLtm even with GOLD_CDM */
#define QCOM_CAM_DBG2_ZERO_STR_ALL    (1U << 15) /* zero pass.cropPass + stripe.cropStripe + mod1d */
#define QCOM_CAM_DBG2_STR_MAX_22      (1U << 16) /* mf->numStripesMax = 22 (matches M14/M18) */
#define QCOM_CAM_DBG2_IN_UBWC_M18     (1U << 17) /* set M18 lossless UBWC metadata fields on IN_FULL */
#define QCOM_CAM_DBG2_NO_MNDS_STRIPE  (1U << 18) /* zero stripe.mndsStripe[0..6] */
#define QCOM_CAM_DBG2_NO_SCALE_OUT    (1U << 19) /* keep disp_out y_scanline=height (old behavior) */
#define QCOM_CAM_DBG2_NO_PST          (1U << 20) /* TMP_CAMDBG: zero cdmProgramArrayPostLtmAddr */
#define QCOM_CAM_DBG2_NO_ANR          (1U << 21) /* TMP_CAMDBG: zero cdmProgramArrayAnr*Addr */
#define QCOM_CAM_DBG2_NO_LTM          (1U << 22) /* TMP_CAMDBG: zero cdmProgramArrayLtmMp*Addr */
#define QCOM_CAM_DBG2_NO_TF_DSX_MFH   (1U << 23) /* TMP_CAMDBG: zero Tf, Dsx, Mfhdr CDM array addrs */
#define QCOM_CAM_DBG2_SKIP_PST24      (1U << 24) /* TMP_CAMDBG: set PST[1](0x12)/PST[2](0x13) type=SKIP(0xFF) */
#define QCOM_CAM_DBG2_NO_IPE_SUBMIT   (1U << 25) /* TMP_CAMDBG: skip auto IPE submit for clean icpw/icpgo hot-inject */
#define QCOM_CAM_DBG2_NO_CAF          (1U << 26) /* next stream start: leave CAF10 (0xC600) bypassed */
#define QCOM_CAM_DBG2_NO_PD           (1U << 27) /* next stream start: leave the PDAF path (RDI1, WM24) off */
#define QCOM_CAM_DBG2_NO_MOTION_META  (1U << 28) /* publish no motion samples in the metadata */
#define QCOM_CAM_DBG2_STILL_SHARED    (1U << 29) /* stills go through the preview handle */

/* Image quality switches (camdbg iq <hex>). The IFE bits take effect at the next stream start. */
#define QCOM_CAM_IQ_ANR               (1U << 1)  /* ANR141 registers by gain, bypass flags and LUTs of the sensor */
#define QCOM_CAM_IQ_ASF               (1U << 2)  /* ASF351 registers by gain and LUTs of the sensor */
#define QCOM_CAM_IQ_LTM_LUT           (1U << 3)  /* upload the LTM201 LUTs */
#define QCOM_CAM_IQ_2DLUT             (1U << 4)  /* upload the 2DLUT111 LUTs */
#define QCOM_CAM_IQ_GAMMA10           (1U << 5)  /* 10-bit GAMMA151 curve by illumination */
#define QCOM_CAM_IQ_LNR_GEOMETRY      (1U << 6)  /* ANR radial start, step and range for the IPE input size */
#define QCOM_CAM_IQ_ASF_GEOMETRY      (1U << 7)  /* ASF centre, radius scale and anchors for the IPE input size */
#define QCOM_CAM_IQ_STILL_TONE_MAPPED (1U << 13) /* still frames tone mapped although iOS asks for a linear encoding */
#define QCOM_CAM_IQ_STILL_ANR         (1U << 14) /* noise reduction on in linear still frames that ask for none */
#define QCOM_CAM_IQ_LEVEL_16BIT       (1U << 15) /* next stream start, for comparison: statistics taken as 16 bits, which exposes
                                                  * a quarter, and gamma15_ipe_v2 in the IFE */
#define QCOM_CAM_IQ_HNR               (1U << 16) /* HNR111 on the ultra wide and the telephoto */
#define QCOM_CAM_IQ_STILL_NO_CURVE    (1U << 17) /* linear still frames without the tone curve of TMC141 in the metadata */
#define QCOM_CAM_IQ_IFE_GTM           (1U << 18) /* next stream start: GTM131 with its share of the tone curve, rear cameras */
#define QCOM_CAM_IQ_CS_MAIN_ONLY      (1U << 12) /* chroma suppression and skin enhancement on IMX800 only */
#define QCOM_CAM_IQ_IFE_BPCABF        (1U << 8)  /* BPCABF411: defect pixels, Bayer noise */
#define QCOM_CAM_IQ_IFE_PDPC          (1U << 9)  /* PDPC311: phase pixels */
#define QCOM_CAM_IQ_IFE_GIC           (1U << 10) /* GIC311: green imbalance */
#define QCOM_CAM_IQ_IFE_LCAC          (1U << 11) /* LCAC111: lateral colour */
#define QCOM_CAM_DBG_IFE_OV_MAX       16U
#define QCOM_CAM_IQ_IFE_MASK          0x00000F00U

/* Flash. LED currents and flux of the tuning module aecxflash (90 and 450 mA per LED, both LEDs alike). The LED controller
 * times out by itself after 1280 ms at most and after 200 ms by default (qcom,duration-ms, leds-qti-flash.c). */
#define QCOM_CAM_FLASH_PRE_MA         90U
#define QCOM_CAM_FLASH_MAIN_MA        450U
#define QCOM_CAM_FLASH_LEDS           2U
#define QCOM_CAM_FLASH_MAX_MS         1280U
#define QCOM_CAM_FLASH_DEFAULT_MS     200U
#define QCOM_CAM_FLASH_SEQ_IDLE       0U
#define QCOM_CAM_FLASH_SEQ_START      1U /* The pre-flash goes on with the next frame */
#define QCOM_CAM_FLASH_SEQ_METER      2U
#define QCOM_CAM_FLASH_SEQ_MAIN       3U /* still_plan is exposed with the main flash */

typedef enum QcomCamHwExecPath {
    QCOM_CAM_HW_PATH_NONE        = 0,
    QCOM_CAM_HW_PATH_A_IFE_IPE   = 1, /* CSID -> Full/Dual IFE -> 4-slot UBWC TP10 -> IPE 680 -> IOSurface(s) */
    QCOM_CAM_HW_PATH_B_IFE_DIR   = 2, /* CSID -> Full/Dual IFE DISPLAY_FULL WM[4..5] -> Direct Linear NV12 IOSurface */
    QCOM_CAM_HW_PATH_C_BPS_STILL = 3  /* RDI/IFE_LITE -> BPS 680 -> IPE 680 STILL_OUT -> Direct NC-OS IOSurface */
} QcomCamHwExecPath;

/* Pinned NC-OS IOSurface hardware DMA target descriptor (ZERO CPU pixel pointers!) */
typedef struct QcomCamZeroCopyTarget {
    uint64_t y_iova;
    uint64_t uv_iova;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;       /* '420f', '420v', 'bp10', etc. */
    uint8_t  is_still;
    uint8_t  use_flash;
    uint16_t warm_permille;
    uint8_t  on_capture;         /* Still surface: waits for the capture command */
    uint8_t  tone;               /* QCOM_CAM_STILL_TONE_*: asked for, after the submission what the IPE produces */
    uint8_t  gamut;              /* QcomCamGamut, illumination and light of the matrix left to the client (tone != 0) */
    uint8_t  tone_reason;        /* Still frame: QCOM_CAM_TONE_WHY_* */
    uint16_t lux_idx;
    uint16_t cct_k;
    uint16_t ipe_in_w;           /* Still frame: size of the IPE input */
    uint16_t ipe_in_h;
    uint8_t  still_idx;          /* 1 + index in still_plan, 0 for a frame outside the plan */
    uint8_t  still_gen;          /* Capture and attempt it belongs to */
    uint8_t  still_try;
    uint8_t  pair;               /* 0, or 1 + 2 * index in ipe_pair + part: the outputs of one frame in two IPE requests */
    uint16_t adrc_q8;            /* Gain of the tone curve left to the client with the matrix, 0 = no curve */
    uint16_t strobe_ma;          /* Current of all LEDs in this frame, 0 = no flash */
    uint64_t job_cookie;         /* Returned verbatim in completion callback */
    /* Optional simultaneous 2nd (Video) & 3rd (App/FD) outputs for Path A IPE 680 SIMO */
    uint64_t video_y_iova;
    uint64_t video_uv_iova;
    uint32_t video_y_stride;
    uint32_t video_uv_stride;
    uint32_t video_width;
    uint32_t video_height;
    uint32_t video_pixel_format;
    uint64_t video_job_cookie;
    uint64_t app_y_iova;
    uint64_t app_uv_iova;
    uint32_t app_y_stride;
    uint32_t app_uv_stride;
    uint32_t app_width;
    uint32_t app_height;
    uint64_t app_job_cookie;
    uint64_t sof_qtimer;         /* CSID SOF latch of the frame rendered into this target (19.2 MHz) */
} QcomCamZeroCopyTarget;

/* Live pure-hardware pipeline telemetry (exported via QcomCameraInfo & telemetry getters) */
typedef struct QcomCamHwTelemetry {
    uint32_t hw_mode;            /* Active QcomCamHwExecPath */
    uint32_t smmu_ready;         /* 1 when 4-CB Stage-1 SMMU initialized */
    uint32_t icp_ready;          /* 1 when ICP v2 TZ PIL + HFI initialized */
    uint32_t cdm_submits;        /* Total RT-CDM 2.1 BL submissions */
    uint32_t ife_frames;         /* Total Full IFE 780 frames */
    uint32_t ipe_frames;         /* Total IPE 680 HFI FRAME_PROCESS_DONE frames */
    uint32_t bps_frames;         /* Total BPS 680 HFI FRAME_PROCESS_DONE frames */
    uint32_t zero_copy_done;     /* Total zero-copy IOSurface completions */
    uint32_t scratch_drops;      /* Frames routed to scratch_sink on empty queue */
    uint32_t afd_hz;             /* Locked HW RS16 AFD frequency (0, 50, or 60 Hz) */
    uint32_t ois_mode;           /* Active primary rear QcomCamOisMode */
    uint32_t ipe_busy_drops;     /* Frames dropped because every TP10 slot was in use */
    uint32_t eis_samples;        /* Total 400 Hz gyro + 509 Hz Hall samples fused into ICA411 */
} QcomCamHwTelemetry;

/* Live Titan 780 bring-up & IRQ diagnostics (read-only snapshot for H16CamHw2 IORegistry) */
typedef struct QcomCamHwDebug {
    int32_t  icp_boot_rc;
    uint32_t icp_gp3_last;
    uint32_t icp_fw_ver;
    uint32_t icp_sys_init;
    uint32_t icp_tx_pkts;
    uint32_t icp_rx_pkts;
    uint32_t icp_sfr_len;
    uint32_t csid_sof_cnt;
    uint32_t ife_disp_cnt;
    uint32_t ife_vid_cnt;
    uint32_t vfe_ovf_cnt;
    uint32_t last_vfe_st0;
    uint32_t cdm_err_cnt;
    uint32_t cdm_done_cnt;
    uint32_t dual_mask;
    uint32_t mode_id[4];
    uint32_t exec_path[4];
    uint32_t csid_ver[4];
    uint32_t rst_done[4];
    uint32_t sensor_wr_ok[4];
    uint32_t sensor_wr_err[4];
} QcomCamHwDebug;

/* Live Titan 780 ICP/CDM/VFE/SMMU fault-register snapshot (read-only for H16CamHw3/4 IORegistry) */
typedef struct QcomCamHwFaultDiag {
    uint8_t  icp_snap_valid;
    uint8_t  cdm_snap_valid;
    uint8_t  vfe_snap_valid;
    uint8_t  smmu_snap_valid;
    uint32_t icp_ob_status;
    uint32_t icp_ob_mask;
    uint32_t icp_h2i_status;
    uint32_t icp_gp9;
    uint32_t icp_q_r[3];
    uint32_t icp_q_w[3];
    uint32_t cdm_pend_rb0;
    uint32_t cdm_irq_st0;
    uint32_t cdm_irq_mask0;
    uint32_t cdm_dbg_st;
    uint32_t cdm_cur_bl_base;
    uint32_t cdm_cur_bl_len;
    uint32_t cdm_last_ahb_addr;
    uint32_t cdm_bad_ahb_addr;
    uint32_t cdm_core_en;
    uint32_t cdm_wait_st;
    uint32_t cdm_ahb_base;
    uint32_t cdm_last_ahb_data;
    uint32_t cdm_bad_ahb_data;
    uint32_t cdm_icl_st;
    uint32_t cdm_icl_bl;
    uint32_t cdm_icl_d[4];
    uint32_t cdm_core_cfg;
    uint32_t cdm_fe_cfg;
    uint32_t cdm_fifo_cfg0;
    uint32_t cdm_cgc_cfg;
    uint32_t vfe_bus_st0;
    uint32_t vfe_bus_st1;
    uint32_t vfe_img_sz_viol;
    uint32_t vfe_bus_ovf;
    uint32_t vfe_cons_viol;
    uint32_t vfe_core_cfg0;
    uint32_t vfe_top_st0;
    uint32_t vfe_hw_ver;
    uint32_t vfe_top_st0_rst;
    uint32_t camcc_ife0_bcr;
    uint32_t camcc_ife0_gdscr;
    uint32_t camcc_ife0_cbcr;
    uint32_t camcc_ife0_cpas;
    uint32_t camcc_ife0_ahb;
    uint32_t camcc_pll3_mode;
    uint32_t cdm0_w[4];
    uint64_t cdm0_pa;
    int32_t  cdm0_walk_rc;
    uint64_t cdm0_walk_pa;
    int32_t  vfe_rst_rc;
    uint32_t icp_q2_recs;
    uint32_t icp_q2_raw[16];
    char     icp_q2_text[512];
    uint32_t smmu_fsr[4];
    uint32_t smmu_fsynr0[4];
    uint64_t smmu_far[4];
    uint32_t smmu_gfsr;
    uint32_t smmu_gfsynr0;
    uint64_t smmu_gfar;
    uint32_t cdm_cb_idx;
    uint32_t cdm_cb_sctlr;
    uint32_t cdm_cb_tcr;
    uint32_t cdm_cb_cbar;
    uint64_t cdm_cb_ttbr0;
    uint32_t cdm_sid_smr;
    uint32_t cdm_sid_s2cr;
    uint64_t cdm0_par;
    uint64_t icp_hfi_par;
    uint32_t icp_h2i_imm;
    uint32_t icp_c120;
    uint32_t icp_c40;
    uint32_t icp_c44;
    uint32_t icp_c80;
    uint32_t icp_c600;
    uint32_t icp_q0_hdr[6];
    uint32_t icp_q0_w[2];
    uint32_t smmu_scr0;
    uint32_t cdm_cb_cba2r;
    uint32_t cdm_cb_tcr2;
    uint32_t cdm_cb_mair0;
    uint64_t cdm0_walk_pte;
    uint32_t camcc_cpas_ahb;
    uint32_t camcc_cpas_fast_ahb;
    uint32_t camcc_camnoc_axi;
    uint32_t camcc_core_ahb;
    uint32_t camcc_camnoc_rcgr;
    uint32_t camcc_fast_ahb_rcgr;
    uint32_t cdm_titan_ver;
    uint32_t cdm_core_dbug;
    uint32_t cdm_comp_wait0;
    uint32_t cdm_comp_wait1;
    uint32_t cdm_fifo_base_rb;
    uint32_t cdm_fifo_len_rb;
    uint32_t icp_c50_imm;
    uint32_t icp_c54_imm;
    uint32_t icp_c80_imm;
    uint32_t icp_c50_end;
    uint32_t icp_c54_end;
    uint32_t icp_c124_end;
    uint32_t icp_gp[4];
    uint32_t icp_csr[8];
    uint32_t icp_c70;
    uint32_t icp_c74;
    uint32_t icp_c84;
    uint32_t icp_c88;
    uint32_t icp_c8c;
    uint32_t icp_c90;
    uint32_t icp_wd[4];
    uint32_t gcc_cam[7];
    uint32_t camcc_icp_rcgr;
    uint32_t camcc_icp_cbcr;
    uint32_t camcc_icp_ahb;
    uint32_t camcc_drv_ahb;
    uint32_t camcc_slow_rcgr;
    uint32_t camcc_slow_cfg;
    uint32_t camcc_fast_cfg;
    uint32_t camcc_camnoc_cfg;
    uint32_t camcc_core_ahb_rb;
    uint32_t csid_last_reg;
    uint32_t csid_last_top;
    uint32_t csid_last_rx;
    uint32_t csid_last_ipp;
    uint32_t csid_last_rdi;
    uint32_t csid_last_bd;
    uint32_t csid_nonsof_cnt;
    uint32_t cpas_qchan_ctrl;
    uint32_t cpas_qchan_status;
    uint32_t camnoc_sbm_st;
    /* H16CamHw14: Live CSID0 IPP & VFE0 BUS_WR WM readback */
    uint32_t csid0_cfg0;
    uint32_t csid0_ctrl;
    uint32_t csid0_cfg1;
    uint32_t csid0_dbg0;
    uint32_t csid0_dbg1;
    uint32_t csid0_halt;
    uint32_t csid0_fdrop;
    uint32_t csid0_rx_pkts;
    uint32_t csid_wrap0;
    uint32_t vfe0_top_mask0;
    uint32_t vfe0_bus_mask0;
    uint32_t vfe0_wm0_cfg;
    uint32_t vfe0_wm0_addr;
    uint32_t vfe0_wm0_img0;
    uint32_t vfe0_wm4_cfg;
    uint32_t vfe0_top_st0_seen;
    uint32_t vfe0_top_st1;
    uint32_t vfe0_ipp_viol;
    uint32_t vfe0_diag_fc;
    uint32_t vfe0_wm0_dbg0;
    uint32_t vfe0_wm0_dbg1;
    /* H16CamHw15: VFE0 BUS_WR & TOP_DEBUG[1,2,3,4,6,7,8,9,10] pipeline dataflow monitor */
    uint32_t vfe0_bus_st0_seen;
    uint32_t vfe0_bus_dbg_top;
    uint32_t csid0_ipp_seen;
    uint32_t vfe0_wm0_ubwc;
    uint32_t vfe0_top_dbg[9];
    /* H16CamHw16: Deep BUS_WR WM0/WM1/WM8/WM11 compare + UBWC/IRQ status */
    uint32_t vfe0_bus_ubwc_static;
    uint32_t vfe0_wm0_extra[5];  /* stride, packer, ubwc_mode, as1, dbg0 */
    uint32_t vfe0_wm1_extra[5];  /* cfg, img0, as0, as3, dbg0 */
    uint32_t vfe0_wm8_extra[6];  /* cfg, addr, img0, fdrop, as3, dbg0 */
    uint32_t vfe0_wm11_extra[4]; /* cfg, addr, as0, as3 */
    /* H16CamHw17: Post-BLS IFE module readback + DIAG_SENSOR_STATUS + stats_va words */
    uint32_t vfe0_mod_rb[6];     /* demosaic, cc, gamma, cst, sfe_mux, core_cfg1 */
    uint32_t vfe0_vid_rb[6];     /* mnds_y, mnds_c, rc_y, crop_v, crop_h, rc_c */
    uint32_t vfe0_fd_rb[4];      /* mnds_y, rc_y, crop_v, crop_h */
    uint32_t vfe0_diag_s[2];     /* diag_sensor_status_0 (0x54), _1 (0x58) */
    uint32_t vfe0_stats_w[4];    /* stats_va: aec[0], aec[1], awb[0], rs[0] */
    /* H16CamHw18: Post-CST IHIST (WM19) tap + pre-Demosaic & top/bus misc readbacks */
    uint32_t vfe0_wm19[4];       /* cfg, addr, as0, as3 */
    uint32_t vfe0_ihist_w[2];    /* ihist[0], ihist_sum */
    uint32_t vfe0_top_misc[7];   /* 0x18, 0x1C, 0x20, 0x80, 0x84, 0x88, 0xC5C */
    uint32_t vfe0_pre_mod[5];    /* 0x3960, 0x3B60, 0x4360, 0x4560, 0x4B60 */
    uint32_t vfe0_td_extra[4];   /* TOP_DEBUG[1, 2, 11, 12] */
    uint32_t vfe0_wm0_more[6];   /* WM0: frame_incr, h_init, fdrop_per, fdrop_pat, meta_addr, meta_cfg */
    /* H16CamHw19: CSID0 format-measure/RUP/CAMIF + VFE0 LSC/MNDS/stats WM14/WM18 readbacks */
    uint32_t csid0_rup_aup;      /* CSID0 0x0018 RUP_AUP_CMD */
    uint32_t csid0_fdrop_per;    /* CSID0 0x0378 FRM_DROP_PER */
    uint32_t csid0_fmt_meas[3];  /* CSID0 0x038C, 0x0390, 0x0394 FMT_MEAS0..2 */
    uint32_t vfe0_diag_fc1;      /* VFE0 0x0060 DIAG_FRM_CNT_STATUS_1 */
    uint32_t vfe0_wm14_18[2];    /* WM14 (AWB_BG) & WM18 (RS16) ADDR_STATUS_0 */
    uint32_t vfe0_lsc_rb[4];     /* VFE0 0x4358, 0x4368, 0x436C, 0x4370 */
    uint32_t vfe0_mnds_rb[4];    /* VFE0 0x9864, 0x9868, 0x9A64, 0x9A68 */
} QcomCamHwFaultDiag;

/* Per-stream internal WB-IS hardware DMA workspace attached before start_hw_zero_copy */
typedef struct QcomCamStreamHwBuffers {
    uint64_t  scratch_y_iova;
    uint64_t  scratch_uv_iova;
    uint32_t  scratch_stride;
    uint32_t  scratch_w;
    uint32_t  scratch_h;
    uint64_t  tp10_iova[QCOM_CAM_TP10_RING_SLOTS];
    uint32_t  tp10_slot_bytes;
    uint32_t  tp10_slots;
    uint64_t  tnr_iova[QCOM_CAM_IPE_TNR_RING_SLOTS]; /* [0]: scratch buffer of the still handle. Two slots enable the TNR ring */
    uint32_t  tnr_slots;
    uint32_t  tnr_slot_bytes;
    uint64_t  bps_tp10_iova;                         /* Dedicated Path C BPS -> IPE STILL_OUT TP10 buffer */
    uint32_t  bps_tp10_bytes;
    uint32_t  hw_buf_pad;
    uint32_t *cdm_va[QCOM_CAM_CDM_PING_PONG];
    uint32_t  cdm_iova[QCOM_CAM_CDM_PING_PONG];
    uint32_t  cdm_cap_words;
    uint32_t *cdm_sec_va[QCOM_CAM_CDM_PING_PONG];
    uint32_t  cdm_sec_iova[QCOM_CAM_CDM_PING_PONG];
    uint32_t *lut_va;
    uint32_t  lut_iova;
    uint32_t  lut_bytes;
    uint8_t  *stats_va;
    uint64_t  stats_iova;
    uint32_t  stats_bytes;
    uint8_t  *icp_work_va;
    uint32_t  icp_work_iova;
    uint32_t  icp_work_bytes;
} QcomCamStreamHwBuffers;

/* Platform callbacks into pure-C pipeline for 400 Hz QSH gyro readback & HW frame completions */
typedef uint32_t (*QcomCamGyroWindowFn)(void *ctx, uint64_t t_start_ticks, uint64_t t_end_ticks,
                                        QcomCamGyroSample *out_samples, uint32_t max_samples);
typedef void (*QcomCamHwDoneFn)(void *ctx, uint32_t stream_idx,
                                const QcomCamZeroCopyTarget *target, int status);

typedef struct QcomCamHwDoneItem {
    volatile uint32_t     ready;
    uint32_t              stream_idx;
    int32_t               status;
    uint32_t              pad;
    QcomCamZeroCopyTarget target;
} QcomCamHwDoneItem;

#define QCOM_CAM_TP10_SOF_SLOTS 16U
#define QCOM_CAM_TP10_NONE      0xFFFFFFFFU
#define QCOM_CAM_EXP_HIST       8U
#define QCOM_CAM_STILL_FRAMES   21U /* Frame records per channel in the capture command */
#define QCOM_CAM_STILL_QUEUE    32U
#define QCOM_CAM_STILL_TRIES    3U  /* Times the rest of a capture is taken again after an IPE error */
#define QCOM_CAM_IPE_SLOT_FREE  0U  /* inflight_ipe_valid */
#define QCOM_CAM_IPE_SLOT_BUSY  1U
#define QCOM_CAM_IPE_SLOT_DONE  2U  /* completion is being handled */
#define QCOM_CAM_IPE_SLOT_RETRY 3U  /* still frame to be taken again */

/* Why a still frame is not in the linear encoding iOS asked for */
#define QCOM_CAM_TONE_WHY_LINEAR  0U /* it is */
#define QCOM_CAM_TONE_WHY_NONE    1U /* no encoding asked for */
#define QCOM_CAM_TONE_WHY_BPS     2U /* frame from the BPS */
#define QCOM_CAM_TONE_WHY_MIN_IQ  3U /* cfg with MIN_IQ */
#define QCOM_CAM_TONE_WHY_FORMAT  4U /* pixel format */
#define QCOM_CAM_TONE_WHY_SECOND  5U /* second output surface */
#define QCOM_CAM_TONE_WHY_SWITCH  6U /* camdbg iq bit 13 */
#define QCOM_CAM_TONE_WHY_SIZE    7U /* no stripes for this input and output size */

/* CoreVideo formats the IPE writes directly: NV12, and P010 with the 10 bits in the high end */
#define QCOM_CAM_PX_420F 0x34323066U
#define QCOM_CAM_PX_420V 0x34323076U
#define QCOM_CAM_PX_XF20 0x78663230U /* full range */
#define QCOM_CAM_PX_X420 0x78343230U /* video range */
#define QCOM_CAM_PX_PF20 0x70663230U /* full range, three 10-bit samples in 32 bits: linear TP10; iOS stills */
#define QCOM_CAM_PX_P420 0x70343230U /* the same in video range */
static inline int qcom_cam_px_is_tp10(uint32_t f) { return f == QCOM_CAM_PX_PF20 || f == QCOM_CAM_PX_P420; }
static inline int qcom_cam_px_is_p010(uint32_t f) { return f == QCOM_CAM_PX_XF20 || f == QCOM_CAM_PX_X420; }
static inline int qcom_cam_px_is_nv12(uint32_t f) { return f == QCOM_CAM_PX_420F || f == QCOM_CAM_PX_420V; }
static inline uint32_t qcom_cam_px_min_stride(uint32_t f, uint32_t w)
{
    if (qcom_cam_px_is_tp10(f)) return ((w + 2U) / 3U) * 4U;
    return qcom_cam_px_is_p010(f) ? (w * 2U) : w;
}
/* 1 full range, 0 video range, or dflt for other formats */
static inline int qcom_cam_px_full_range(uint32_t f, int dflt)
{
    if (f == QCOM_CAM_PX_420F || f == QCOM_CAM_PX_XF20 || f == QCOM_CAM_PX_PF20) return 1;
    if (f == QCOM_CAM_PX_420V || f == QCOM_CAM_PX_X420 || f == QCOM_CAM_PX_P420) return 0;
    return dflt;
}
#define QCOM_CAM_HALL_HIST      64U

/* Geometry of one IPE handle */
typedef struct QcomCamIpeIoCfg {
    uint32_t w;
    uint32_t h;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint32_t full_range;
    uint32_t fmt;
    uint32_t vid_fmt;
    uint32_t eis_mx;
    uint32_t eis_my;
    uint8_t vid_en;
    uint8_t vid_full_range;
    uint8_t app_en;
    uint8_t tnr_en;
    uint32_t vid_w;
    uint32_t vid_h;
    uint32_t vid_y_stride;
    uint32_t vid_uv_stride;
    uint32_t app_w;
    uint32_t app_h;
    uint32_t app_y_stride;
    uint32_t app_uv_stride;
} QcomCamIpeIoCfg;

/* Per-stream Titan 780 zero-copy hardware runtime state */
#define QCOM_CAM_FRAME_SKIP_ALL 0xFFFFFFFFU

typedef struct QcomCamStreamHwState {
    QcomCamHwExecPath        exec_path;
    QcomCamIfe780Route       route;
    QcomCamIfe780StripePlan  stripe_plan;
    QcomCamIfe780UbwcLayout  tp10_layout;
    QcomCamStreamHwBuffers   bufs;
    QcomCamIfe780AfdCtx      afd;
    QcomCamEisState          eis;
    QcomCamIpeTnrRing        tnr_ring;
    QcomCamIcaRowPose        ica_poses[QCOM_CAM_ICA_GRID_67X51_H];

    uint8_t                  hw_active;
    uint8_t                  eis_enabled;
    uint8_t                  active_ife_is_scratch;
    uint8_t                  cdm_bank;
    uint8_t                  ipe_io_configured;
    uint8_t                  bps_io_configured;
    uint8_t                  pending_still_active;
    uint8_t                  tnr_active;
    uint32_t                 ife_iq_mask;  /* QCOM_CAM_IQ_IFE_* of the running stream */
    uint8_t                  gtm_on;       /* GTM131 runs in this stream */
    uint8_t                  gtm_bank;
    uint32_t                 gtm_key;      /* What the table in use was made from, 0 for a gain of 1.0 */
    uint32_t                 ife_gamma;    /* QCOM_CAM_IFE_GAMMA_* of the running stream */
    uint32_t                 bg_shift;     /* BG statistics to 10 bits, IFE780_BG_SHIFT_10BIT */
    QcomCamIpeIoCfg          ipe_cfg;           /* Outputs of the last IPE_CONFIG_IO */
    uint32_t                 icp_ipe_sess;      /* 0xFFFFFFFF = none */
    uint32_t                 icp_bps_sess;      /* 0xFFFFFFFF = none */
    uint32_t                 icp_ipe_still_sess;/* Offline handle of the still frames, 0xFFFFFFFF = none */
    QcomCamIpeIoCfg          ipe_still_cfg;
    uint8_t                  ipe_still_io_configured;
    uint8_t                  ipe_still_failed;  /* No offline handle: stills go through icp_ipe_sess */
    uint32_t                 still_linear;      /* Still frames given to the IPE for a linear encoding */
    uint8_t                  still_tone_req;    /* QCOM_CAM_STILL_TONE_* of the last still: asked for, produced */
    uint8_t                  still_tone_out;
    uint8_t                  still_tone_why;    /* QCOM_CAM_TONE_WHY_* */
    uint8_t                  pad_tone;
    uint32_t                 still_fmt;         /* CoreVideo format of the last still, IPE input and surface size */
    uint16_t                 still_in[2];
    uint16_t                 still_out[2];
    uint32_t                 still_ipe_ok;      /* Completed still frames, failed ones, last error and time */
    uint32_t                 still_ipe_bad;
    uint32_t                 still_ipe_err;
    uint32_t                 still_ipe_us;
    uint32_t                 ipe_fw_scratch_req;/* Reported by IPE_CONFIG_IO_ACK */
    uint32_t                 ipe_fw_cdm_req;
    uint32_t                 bps_fw_scratch_req;/* Reported by BPS_CONFIG_IO_ACK */
    uint32_t                 bps_fw_cdm_req;
    uint32_t                 tp10_hw_slot;      /* Slot of the current frame; set on RUP_DONE */
    uint32_t                 tp10_open_mask;    /* Slots given to the IFE whose BUF_DONE is outstanding */
    uint32_t                 tp10_ready_slot;
    uint32_t                 tp10_armed_slot;   /* Pre-armed on CSID_SOF for Frame N+1 */
    uint8_t                  tp10_next_armed;   /* 1 from the arm to its RUP_DONE */
    uint8_t                  ife_next_armed;    /* 1 when Path B next IOSurface/scratch is already armed */
    uint8_t                  armed_ife_is_scratch;
    uint8_t                  pad_arm;
    uint32_t                 next_req_id;
    uint32_t                 afd_hz;
    uint32_t                 cdm_seq;
    uint32_t                 cdm_submits;
    uint32_t                 ife_frames;
    uint32_t                 ipe_frames;
    uint32_t                 bps_frames;
    uint32_t                 zero_copy_done;
    uint32_t                 scratch_drops;
    uint32_t                 frame_skip;     /* One frame of this many goes to the IPE; 0 and 1 = every frame, QCOM_CAM_FRAME_SKIP_ALL = stills only */
    uint32_t                 skipped_frames;
    uint32_t                 fps_limit_q8;      /* Highest frame rate the client asks for, Q8; 0 = that of the mode */
    uint32_t                 fll_set;           /* Frame length written to the sensor, 0 = that of the mode */
    uint32_t                 ipe_busy_drops;    /* Finished frames not processed because all slots were in use */
    uint32_t                 tp10_submit_mask;  /* Slot being submitted to the IPE */
    uint32_t                 sof_steps;         /* Worker steps that handled a SOF */
    uint32_t                 arm_cnt;           /* Slots armed for the next frame */
    uint32_t                 arm_sof;           /* sof_steps at the last register update command */
    uint32_t                 arm_none;          /* SOFs with no free slot */
    uint32_t                 arm_pending;       /* SOFs with the previous arm not consumed yet */
    int32_t                  arm_rc;            /* Last register update submit */
    uint32_t                 done_unarmed;      /* Finished frames with no slot armed */
    uint32_t                 done_same;         /* Finished frames whose slot was the armed one */
    uint32_t                 done_slot;         /* Slot of the last finished frame */
    uint32_t                 eis_samples;
    uint32_t                 ltm_dc_mean;
    volatile uint32_t        pending_events;    /* Atomic QCOM_CAM_HWEVT_* mask */
    uint8_t                  caf_active;        /* CAF10 runs for this stream; decided at stream start */
    uint8_t                  caf_since_pd;      /* CAF10 frames since the last PD buffer (saturates at 3) */
    uint8_t                  hf_steady;         /* 1 once the first request has passed */
    uint8_t                  pad2;

    uint64_t                 last_sof_qtimer;
    uint64_t                 prev_sof_qtimer;
    uint64_t                 done_sof_qtimer;   /* SOF of the frame whose BUF_DONE is being handled */
    uint64_t                 tp10_sof[QCOM_CAM_TP10_SOF_SLOTS];

    /* Exposure bookkeeping by frame number, which is the count of SOFs. Registers written after SOF n
     * take effect in frame n + 2. */
    uint32_t                 sof_id;            /* Number of the current frame */
    uint32_t                 done_frame_id;     /* Frame whose BUF_DONE is being handled */
    uint32_t                 stats_be_frame;    /* Frame of the newest AEC_BE statistics */
    uint32_t                 stats_groups;      /* Finished statistics groups the worker has not used */
    uint32_t                 exp_hist_last;     /* Newest frame number in exp_hist */
    uint8_t                  exp_write_due;     /* The AE decided on new sensor registers */
    uint8_t                  pad_exp[3];
    QcomCamAePending         exp_hist[QCOM_CAM_EXP_HIST];
    uint64_t                 exp_sof[QCOM_CAM_EXP_HIST];   /* SOF time (qtimer) of the frame */
    uint8_t                  exp_still[QCOM_CAM_EXP_HIST]; /* 1 + still frame index, 0 for a streaming frame */

    /* Still capture: the surfaces wait in still_queue; each frame of still_plan gets its own exposure. */
    QcomCamStillFrame        still_plan[QCOM_CAM_STILL_FRAMES];
    uint32_t                 still_plan_cnt;
    uint32_t                 still_plan_next;   /* Next frame whose exposure is to be programmed */
    uint32_t                 still_expect;      /* 1 + index of the next still frame to give to the IPE */
    uint32_t                 still_done;        /* Still frames given to the IPE since stream start */
    uint32_t                 still_redo;        /* Still frames taken again */
    uint32_t                 still_retries;     /* IPE errors of still frames answered by taking them again */
    uint8_t                  still_gen;         /* Counts the capture commands */
    uint8_t                  still_try;         /* Attempt of the current capture, 0..QCOM_CAM_STILL_TRIES */
    /* Flash capture: pre-flash metering, then the frames of still_plan with the main flash */
    uint8_t                  flash_state;       /* QCOM_CAM_FLASH_SEQ_* */
    uint8_t                  flash_led;         /* 0 off, 1 pre-flash, 2 main flash */
    uint8_t                  flash_wait_af;     /* The client wants the focus settled in the pre-flash */
    uint8_t                  flash_swapped;     /* White balance and tone of the flash are in use */
    uint32_t                 flash_from;        /* First frame that the pre-flash lights whole */
    uint32_t                 flash_until;       /* Metering: its last frame. After the main flash: first frame without light */
    uint32_t                 flash_first;       /* First and last frame of the main flash that is or was on */
    uint32_t                 flash_fired;
    uint32_t                 flash_tries;       /* Main flashes of this capture, at most 1 + QCOM_CAM_STILL_TRIES */
    uint32_t                 flash_ma;          /* Main flash, per LED */
    uint32_t                 flash_lux_idx;
    int32_t                  flash_rc;          /* Last failure of the LED controller */
    uint32_t                 flash_shots;       /* Main flashes since stream start */
    QcomCamAeMeter           meter_last;        /* Newest frame without light */
    QcomCamAeMeter           meter_low;         /* Newest frame with the pre-flash */
    QcomCamAeState           flash_ae;          /* Exposure control as before the pre-flash */
    QcomCamAwbState          flash_awb;         /* Decision under the pre-flash */
    QcomCamAwbState          ambient_awb;
    QcomCamStillFrame        flash_frames[QCOM_CAM_STILL_FRAMES]; /* As asked for, when the flash fails */
    uint32_t                 flash_frame_cnt;
    uint32_t                 still_head;
    uint32_t                 still_count;
    QcomCamZeroCopyTarget    still_queue[QCOM_CAM_STILL_QUEUE];
    uint32_t                 tp10_frame[QCOM_CAM_TP10_SOF_SLOTS]; /* Frame number in each slot */

    /* OIS Hall samples, oldest first. The chip FIFO is read here only; EIS and metadata share the copy. */
    QcomCamOisHallSample     hall_hist[QCOM_CAM_HALL_HIST];
    uint32_t                 hall_cnt;
    uint32_t                 pad3;
    uint64_t                 hall_meta_ts_ns;   /* Newest sample already published in metadata */
    uint64_t                 motion_meta_ts_ns;
    uint64_t                 last_bps_raw_iova;
    uint32_t                 last_bps_raw_stride;
    uint32_t                 pad1;

    /* Pending zero-copy IOSurface target FIFO (protected by caller streamLock / irqLock) */
    QcomCamZeroCopyTarget    zc_queue[QCOM_CAM_ZC_QUEUE_CAP];
    uint32_t                 zc_head;
    uint32_t                 zc_tail;
    uint32_t                 zc_count;

    /* Currently in-flight DMA targets (Path B active+armed IFE targets, Path A in-flight IPE slots, Path C still) */
    QcomCamZeroCopyTarget    active_ife_target;
    QcomCamZeroCopyTarget    armed_ife_target;
    QcomCamZeroCopyTarget    inflight_ipe[4];
    uint8_t                  inflight_ipe_valid[4];
    uint64_t                 inflight_ipe_ticks[4]; /* qtimer at submission */
    uint8_t                  inflight_ipe_scratch[4];
    uint8_t                  inflight_ipe_tp10_slot[4];
    uint8_t                  inflight_ipe_is_bps_still[4];
    uint8_t                  inflight_ipe_offline[4];  /* Submitted to icp_ipe_still_sess */
    struct {
        uint32_t              left;                    /* Requests of the pair that have not ended */
        int32_t               status;
        QcomCamZeroCopyTarget first;                   /* Part 0 when it ended before part 1 */
    }                        ipe_pair[2];              /* Two requests of a frame take two of the four slots */
    uint32_t                 ipe_pair_next;
    QcomCamZeroCopyTarget    pending_still_target;
} QcomCamStreamHwState;

/* LSC mesh of a stream: tuned gains for the current lux index and CCT, corrected for this module and
 * resampled onto the hardware grid. */
typedef struct QcomCamLscState {
    QcomCamLscTable     table;
    uint32_t            lux_idx;
    uint32_t            cct_k;
    uint32_t            uploads;
    uint32_t            last_seq;     /* cdm_seq of the last mesh upload */
    uint8_t             bank;         /* bank the hardware reads */
    uint8_t             dirty;        /* table differs from the uploaded mesh */
    uint8_t             pad[2];
    uint32_t            mesh_q16[4][FUXI_EEPROM_LSC_NODES];              /* work buffer */
    int32_t             ext[QCOM_CAM_LSC_EXT_H][QCOM_CAM_LSC_EXT_W];     /* work buffer */
    QcomCamLscTable     next;                                            /* work buffer */
} QcomCamLscState;

/* The focus measurement of one frame, computed outside of the stream lock. */
#define QCOM_CAM_AF_JOB_NONE      0U
#define QCOM_CAM_AF_JOB_QUEUED    1U
#define QCOM_CAM_AF_JOB_COMPUTING 2U
#define QCOM_CAM_AF_JOB_DONE      3U
/* Focus windows of the last 0x841b or 0x841c for each stream as the client sent them, for camdbg af win. They are in
 * thousandths of the frame of their own camera: the client scales one area by zoom over base zoom of each camera
 * (CMCapture 0x1b044d918, 0x1b044dbb4), so the same area is 1.558 times as large on the main camera as on the ultra wide. */
typedef struct FuxiH16AfWindows {
    uint16_t channel;
    uint16_t count;
    uint16_t face;             /* Window that follows the largest face, 0xffff for none */
    uint16_t mask;
    uint16_t rect[16][4];      /* x, y, width, height in thousandths */
    uint8_t  weight[16];
} FuxiH16AfWindows;
extern FuxiH16AfWindows g_fuxi_h16_af_windows[QCOM_CAM_ACTIVE_STREAMS];

typedef struct QcomCamAfJob {
    uint32_t              state;
    QcomCamSensorId       sensor_id;
    const uint8_t        *pd_va;     /* CPU slot of the PD ring, untouched by the hardware until the next acquire */
    uint32_t              pd_bytes;
    uint32_t              luma10;
    uint64_t              caf_score;
    QcomCamPdModeInfo     pd_mode;
    const QcomCamPdafCal *cal;
    QcomCamAfRoi          roi;
    QcomCamAfPhase        phase;
    uint16_t              cur_dac;
    int8_t                dcc_sign;
    uint8_t               pd_valid;
    uint32_t              gain_q8;   /* total gain of the frame, as the AEC gain of the official tables */
    uint32_t              time_us;   /* duration of the last computation */
    QcomCamPdafResult     pd;
} QcomCamAfJob;

typedef struct QcomCamStreamState {
    QcomCamSensorId     sensor_id;
    QcomCamModeId       mode_id;

    /* Per-stream independent 3-slot (or 2-slot) RAW10 DMA ring (RDI / ZSL / BPS input) */
    uint8_t            *dma_va[QCOM_CAM_RAW_RING_SLOTS];
    uint64_t            dma_pa[QCOM_CAM_RAW_RING_SLOTS];
    uint32_t            dma_bytes;
    uint32_t            raw_ring_count;

    /* Per-stream independent 3-slot (or 2-slot) PDAF DMA ring (Wide & Tele) */
    uint8_t            *pd_va[QCOM_CAM_PD_RING_SLOTS];
    uint64_t            pd_pa[QCOM_CAM_PD_RING_SLOTS];
    uint32_t            pd_bytes;
    uint32_t            pd_ring_count;
    uint8_t             pd_active;
    uint8_t             pad[3];
    QcomCamPdModeInfo   pd_mode;

    /* Lock-free atomic mailbox indices */
    volatile int32_t    streaming;
    volatile int32_t    rst_done;
    uint32_t            raw_hw_slot;
    volatile uint32_t   raw_latest_slot;
    uint32_t            raw_cpu_slot;
    uint32_t            pd_hw_slot;
    volatile uint32_t   pd_latest_slot;
    uint32_t            pd_cpu_slot;

    uint32_t            active_buf;
    uint32_t            ready_buf;
    uint32_t            hw_frames;
    uint32_t            pd_frames;
    uint32_t            isr_count;
    uint32_t            rx_irq_last;
    uint32_t            rdi_irq_last;
    uint32_t            pd_rdi_irq_last;
    uint32_t            csid_ver;
    uint32_t            sensor_wr_ok;
    uint32_t            sensor_wr_err;
    uint32_t            probed;
    uint32_t            chip_id;
    uint32_t            probe_err;
    int32_t             sensor_temp_c;
    uint8_t             sensor_temp_valid;
    uint8_t             pad_temp[3];
    QcomCamAfState      af;
    QcomCamAeState      ae;
    QcomCamAwbState     awb;
    QcomCamIspConfig    isp_cfg;
    QcomCamIspMetrics   last_metrics;
    QcomCamCompactStats last_stats;
    QcomCamStreamHwState hw;
    QcomCamLscState     lsc;
} QcomCamStreamState;

/* Complete 3A telemetry snapshot (ready for V57AP 79-slot META) */
typedef struct QcomCamera3ATelemetry {
    uint64_t shutter_ns;
    uint32_t shutter_lines;
    uint32_t again_q8;
    uint32_t sensor_dgain_q8;
    uint32_t isp_dgain_q8;
    uint32_t lux;
    uint32_t lux_idx;
    int32_t  ae_bias_q8;
    uint8_t  ae_locked;
    uint8_t  ae_settled;
    uint8_t  ae_manual;
    uint8_t  antibanding_mode;
    uint32_t avg_luma10;
    uint32_t noise_q16[3];     /* noise_q16 of the pipeline for this sensor */
    uint32_t target_luma8;
    uint32_t cct_kelvin;
    uint32_t wb_gains_q12[3];
    uint32_t rg_gain_q14;
    uint32_t bg_gain_q14;
    int16_t  ccm_q12[9];
    uint8_t  awb_locked;
    uint8_t  awb_manual;
    uint8_t  isp_quality;
    uint8_t  orientation_comp;
    uint8_t  sensor_temp_valid;
    int32_t  sensor_temp_c;
} QcomCamera3ATelemetry;

typedef struct QcomCamPipeline {
    QcomCamOps             ops;
    QcomCamBringupState    bringup;
    QcomCamPowerState      power;
    QcomCamSmmu            smmu;
    QcomCamCdmEngine       cdm[5];
    QcomCamCamnocQosState  camnoc_qos;
    QcomCamIfe780Router    ife_router;
    QcomCamIcpCtx          icp;

    QcomCamAfJob           af_jobs[QCOM_CAM_ACTIVE_STREAMS];
    QcomCamPdafScratch     pdaf_scratch;    /* one focus thread computes all jobs */
    uint32_t               af_async;
    QcomCamGyroWindowFn    gyro_fn;
    void                  *gyro_ctx;
    QcomCamHwDoneFn        done_fn;
    void                  *done_ctx;

    uint32_t               powered_up;
    uint32_t               sensors_awake;
    uint32_t               smmu_cb;
    uint8_t                smmu_ready;
    uint8_t                cdm_ready;
    uint8_t                icp_ready;
    uint8_t                pad_hw;
    uint32_t               cci0_ver;
    uint32_t               cci1_ver;
    uint32_t               cci0_rst_ok;
    uint32_t               cci1_rst_ok;
    uint32_t               ultra_probed;
    uint32_t               ultra_chip_id;
    uint32_t               ultra_err;
    uint32_t               tele_probed;
    uint32_t               tele_chip_id;
    uint32_t               tele_err;
    uint8_t                lrc_uploaded;
    uint8_t                qsc_uploaded;
    uint8_t                pad[2];
    int32_t                icp_boot_rc;
    uint8_t                three_rear;    /* Three full IFE streams run at once: the IPE boots at its nominal clock */
    uint32_t               icp_gp3_last;
    uint32_t               csid_sof_cnt;
    uint32_t               ife_disp_cnt;
    uint32_t               ife_vid_cnt;
    uint32_t               vfe_ovf_cnt;
    uint32_t               last_vfe_st0;
    uint32_t               vfe0_top_st0_seen;
    uint32_t               vfe0_top_st1_seen;
    uint32_t               vfe0_bus_st0_seen;
    uint32_t               csid0_ipp_seen;
    uint32_t               cdm_err_cnt;
    uint32_t               cdm_done_cnt;
    QcomCamHwFaultDiag     hw_fault;

    /* ISR-safe wait-free MPSC completion ring drained by RT worker thread */
    QcomCamHwDoneItem      done_ring[QCOM_CAM_HW_DONE_RING_CAP];
    volatile uint32_t      done_head;
    volatile uint32_t      done_tail;

    QcomCamEepromCal       eeprom[QCOM_CAM_SENSOR_COUNT];
    uint8_t                front_qsc[FUXI_OV32C_QSC_BYTES];
    uint8_t                front_qsc_valid;
    QcomCamLscTable        lsc[QCOM_CAM_SENSOR_COUNT];
    QcomCamLscCal          lsc_cal[QCOM_CAM_SENSOR_COUNT];
    QcomCamOisInfo         ois[QCOM_CAM_SENSOR_COUNT];
    QcomCamPdafCal         pdaf_cal[2];
    QcomCamStreamState     streams[QCOM_CAM_ACTIVE_STREAMS];
    void (*trace_step)(void *ctx, uint32_t step, uint32_t a, uint32_t b);
    void  *trace_ctx;
    /* TMP_CAMDBG live online bisection knobs (removed after bring-up) */
    uint32_t               dbg_flags;
    uint32_t               dbg_flags2;
    uint32_t               dbg_iq;
    uint32_t               flash_limit_ma;    /* Main flash per LED at most, 0 = no flash */
    /* By QcomCamSensorId, Q16, 0 = not known: level (0..1023) per electron at gain 1, read noise in electrons at gain 1 and
     * at gain 8 */
    uint32_t               noise_q16[QCOM_CAM_SENSOR_COUNT][3];
    /* Rear LEDs at ma each for ms at most, a limit the LED controller keeps itself; ma 0 turns them off */
    int                  (*flash_led)(uint32_t stream, uint32_t ma, uint32_t ms);
    uint32_t               dbg_ife_ov_cnt;                         /* camdbg ifeov: pixel path registers of one stream */
    uint32_t               dbg_ife_ov_stream;
    uint32_t               dbg_ife_ov[QCOM_CAM_DBG_IFE_OV_MAX][2]; /* offset and value, written last in every frame */
    /* Submission to completion of IPE frames, 19.2 MHz ticks, since the last camdbg iq <hex> */
    uint32_t               dbg_ipe_time_cnt;
    uint32_t               dbg_ipe_time_max;
    uint64_t               dbg_ipe_time_sum;
    uint32_t               dbg_perf0;
    uint32_t               dbg_perf1;
    /* TMP_CAMDBG ISR-latched VFE0/VFE1 error & WM status (index 0=VFE0/VFE2, 1=VFE1) */
    uint32_t               vfe_top_st0_seen[2];
    uint32_t               vfe_top_st1_seen[2];
    uint32_t               vfe_top_err_seen[2];
    uint32_t               vfe_bus_st0_seen[2];
    uint32_t               vfe_bus_st1_seen[2];
    uint32_t               vfe_ccif_seen[2];
    uint32_t               vfe_ovf_seen[2];
    uint32_t               vfe_isz_seen[2];
    uint32_t               vfe_wm_err_dbg1[2][10];
    uint32_t               vfe_wm_as0_seen[2][10];
    uint32_t               vfe_wm_as3_seen[2][10];
    uint32_t               vfe_wm_stats_as0[2][4];
    uint32_t               vfe_latch_cnt[2];
    uint32_t               vfe_err_cnt[2];
    /* TMP_CAMDBG Path A IPE/ICP live telemetry */
    int32_t                dbg_ipe_cfg_rc;
    int32_t                dbg_ipe_sub_rc;
    uint32_t               dbg_ipe_cfg_err;
    uint32_t               dbg_ipe_done_err;
    uint32_t               dbg_ipe_cfg_cnt;
    uint32_t               dbg_ipe_sub_cnt;
    uint64_t               dbg_ipe_tgt_y;
    uint64_t               dbg_ipe_tgt_uv;
    uint32_t               dbg_ipe_tgt_wh;
    uint32_t               dbg_ipe_tgt_fmt;
    uint32_t               dbg_ipe_vid_wh;      /* Second output of the last frame, width << 16 | height */
    uint32_t               dbg_ipe_vid_fmt;
    uint32_t               dbg_ipe_scratch_req;
    uint32_t               dbg_ipe_cdm_req;
    uint32_t               dbg_ipe_tp10_iova;
    uint32_t               dbg_ipe_work_iova;
    uint32_t               dbg_ipe_work_bytes;
    uint32_t               dbg_ipe_is_scratch;
    uint32_t               dbg_ipe_done_cnt;
    uint32_t               dbg_bps_cfg_err;
    uint32_t               dbg_bps_scratch_req;
    uint32_t               dbg_bps_cdm_req;
    uint32_t               dbg_bps_done_cnt;
    uint32_t               dbg_bps_done_err;
    uint32_t               dbg_ipe_q2_txt_len;
    char                   dbg_ipe_q2_txt[160];
} QcomCamPipeline;

void qcom_cam_pipeline_init(QcomCamPipeline *p, const QcomCamOps *ops);
int  qcom_cam_pipeline_bringup(QcomCamPipeline *p, const uint8_t *cmd_db, uint32_t db_sz, uint32_t tcs_idx);
int  qcom_cam_pipeline_select_rear(QcomCamPipeline *p, QcomCamSensorId sensor_id);
int  qcom_cam_pipeline_set_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode);

/* ---- Pure-Hardware Titan 780 Zero-Copy Pipeline APIs ---- */
typedef void (*QcomCamHwInitStageFn)(void *ctx, int stage);

int  qcom_cam_pipeline_init_hw_zero_copy_ex(QcomCamPipeline *p,
                                            const QcomCamSmmuMemOps *smmu_mem,
                                            const QcomCamIcpPilOps *icp_pil,
                                            const QcomCamIcpMemMap *icp_mem,
                                            QcomCamGyroWindowFn gyro_fn, void *gyro_ctx,
                                            QcomCamHwDoneFn done_fn, void *done_ctx,
                                            QcomCamHwInitStageFn stage_fn, void *stage_ctx);
int  qcom_cam_pipeline_init_hw_zero_copy(QcomCamPipeline *p,
                                         const QcomCamSmmuMemOps *smmu_mem,
                                         const QcomCamIcpPilOps *icp_pil,
                                         const QcomCamIcpMemMap *icp_mem,
                                         QcomCamGyroWindowFn gyro_fn, void *gyro_ctx,
                                         QcomCamHwDoneFn done_fn, void *done_ctx);
int  qcom_cam_pipeline_boot_icp(QcomCamPipeline *p, const QcomCamIcpPilOps *icp_pil,
                                const QcomCamIcpMemMap *icp_mem, QcomCamClkCorner corner);
void qcom_cam_pipeline_idle_icp(QcomCamPipeline *p);
void qcom_cam_pipeline_teardown_hw_zero_copy(QcomCamPipeline *p);
int  qcom_cam_pipeline_attach_hw_workspace(QcomCamPipeline *p, uint32_t idx,
                                           const QcomCamStreamHwBuffers *bufs);
void qcom_cam_pipeline_detach_hw_workspace(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_start_hw_zero_copy(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode);
void qcom_cam_pipeline_stop_hw_zero_copy(QcomCamPipeline *p, uint32_t idx);

/* Zero-copy NC-OS IOSurface job queue & Path C BPS still submission */
int  qcom_cam_pipeline_queue_zc_target(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamZeroCopyTarget *target);
int  qcom_cam_pipeline_attach_zc_video(QcomCamPipeline *p, uint32_t idx, uint64_t primary_cookie,
                                       uint64_t video_y_iova, uint64_t video_uv_iova,
                                       uint32_t video_y_stride, uint32_t video_uv_stride,
                                       uint32_t video_width, uint32_t video_height,
                                       uint32_t video_pixel_format, uint64_t video_job_cookie);
void qcom_cam_pipeline_flush_zc_queue(QcomCamPipeline *p, uint32_t idx, int status);
int  qcom_cam_pipeline_submit_bps_still(QcomCamPipeline *p, uint32_t idx,
                                        const QcomCamZeroCopyTarget *target,
                                        uint64_t raw_iova, uint32_t raw_stride);

/* Hard-ISR handlers (100% lock-free / ZERO IOLock or SMMU lock!) */
int  qcom_cam_pipeline_hw_csid_isr(QcomCamPipeline *p, uint32_t csid_region, uint32_t *out_stream_mask);
int  qcom_cam_pipeline_hw_vfe_isr(QcomCamPipeline *p, uint32_t vfe_region, uint32_t *out_stream_idx);
int  qcom_cam_pipeline_hw_cdm_isr(QcomCamPipeline *p, uint32_t cdm_idx);
int  qcom_cam_pipeline_hw_icp_isr(QcomCamPipeline *p);

/* Non-ISR RT worker step (closed-loop HW 3A/AFD/CAF10/LTM + ICA411 OIS+EIS + IPE/BPS/CDM) */
int  qcom_cam_pipeline_hw_worker_step(QcomCamPipeline *p, uint32_t idx);
uint32_t qcom_cam_pipeline_hw_drain_done(QcomCamPipeline *p);

/* EIS control & live hardware telemetry */
int  qcom_cam_pipeline_set_eis_enable(QcomCamPipeline *p, uint32_t idx, int enable);
void qcom_cam_pipeline_get_hw_telemetry(const QcomCamPipeline *p, QcomCamHwTelemetry *out);
void qcom_cam_pipeline_get_hw_debug(const QcomCamPipeline *p, QcomCamHwDebug *out);
void qcom_cam_pipeline_snapshot_hw_fault(QcomCamPipeline *p, int include_vfe_cdm);
void qcom_cam_pipeline_get_hw_fault(const QcomCamPipeline *p, QcomCamHwFaultDiag *out);

/* Per-stream RAW10 & PD DMA ring attachment (RDI / ZSL / PDAF) */
int  qcom_cam_pipeline_attach_raw_ring(QcomCamPipeline *p, uint32_t idx,
                                       uint8_t *const *vas, const uint64_t *pas,
                                       uint32_t slot_count, uint32_t bytes);
int  qcom_cam_pipeline_attach_pd_ring(QcomCamPipeline *p, uint32_t idx,
                                      uint8_t *const *vas, const uint64_t *pas,
                                      uint32_t slot_count, uint32_t bytes);
void qcom_cam_pipeline_detach_rings(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_attach_dma(QcomCamPipeline *p, uint32_t idx,
                                  uint8_t *va0, uint64_t pa0,
                                  uint8_t *va1, uint64_t pa1,
                                  uint32_t bytes, int shared);

int  qcom_cam_pipeline_start(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_start_mode(QcomCamPipeline *p, uint32_t idx, QcomCamModeId mode);
void qcom_cam_pipeline_stop(QcomCamPipeline *p, uint32_t idx);
void qcom_cam_pipeline_idle(QcomCamPipeline *p);
void qcom_cam_pipeline_wake(QcomCamPipeline *p);

int  qcom_cam_pipeline_isr_ex(QcomCamPipeline *p, uint32_t idx, int *out_raw_ready, int *out_pd_ready);
int  qcom_cam_pipeline_isr(QcomCamPipeline *p, uint32_t idx, int *out_frame_ready);

int  qcom_cam_pipeline_acquire_raw_slot(QcomCamPipeline *p, uint32_t idx,
                                        const uint8_t **out_va, uint32_t *out_bytes);
int  qcom_cam_pipeline_acquire_pd_slot(QcomCamPipeline *p, uint32_t idx,
                                       const uint8_t **out_va, uint32_t *out_bytes);
const QcomCamPdafCal *qcom_cam_pipeline_pdaf_cal(const QcomCamPipeline *p, QcomCamSensorId id);

/* Focus (Hybrid PDAF + Touch/Face ROI + AK7314), AE/Anti-banding, OIS, and ISP control helpers */
int  qcom_cam_pipeline_set_focus_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable);
int  qcom_cam_pipeline_set_focus_dac(QcomCamPipeline *p, uint32_t idx, uint16_t dac);
int  qcom_cam_pipeline_set_af_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAfRoi *roi);
int  qcom_cam_pipeline_update_face_roi(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamAfRoi *face_roi, int face_present);
int  qcom_cam_pipeline_trigger_af(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_hint_af(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_step_af(QcomCamPipeline *p, uint32_t idx);
/* With af_async set the worker only queues the job of a frame. The focus thread moves it from QUEUED to
 * COMPUTING, calls af_compute without the stream lock, sets DONE and calls af_complete under the lock. The
 * PD buffer must stay allocated while the state is COMPUTING. */
void qcom_cam_pipeline_af_compute(QcomCamPipeline *p, QcomCamAfJob *job);
int  qcom_cam_pipeline_af_complete(QcomCamPipeline *p, uint32_t idx);
int  qcom_cam_pipeline_set_ae_auto(QcomCamPipeline *p, uint32_t idx, int auto_enable);
int  qcom_cam_pipeline_set_ae_lock(QcomCamPipeline *p, uint32_t idx, int lock);
int  qcom_cam_pipeline_set_ae_bias(QcomCamPipeline *p, uint32_t idx, int32_t bias_ev_q8);
int  qcom_cam_pipeline_set_ae_roi(QcomCamPipeline *p, uint32_t idx, const QcomCamAeRoi *roi);
int  qcom_cam_pipeline_set_ae_metering(QcomCamPipeline *p, uint32_t idx, QcomCamAeMeterMode mode);
int  qcom_cam_pipeline_set_ae_max_gain(QcomCamPipeline *p, uint32_t idx, uint32_t max_gain_q8);
int  qcom_cam_pipeline_set_manual_ae(QcomCamPipeline *p, uint32_t idx,
                                     uint64_t shutter_ns, uint32_t again_q8);
int  qcom_cam_pipeline_set_awb_lock(QcomCamPipeline *p, uint32_t idx, int lock);
int  qcom_cam_pipeline_set_manual_awb(QcomCamPipeline *p, uint32_t idx,
                                      uint32_t r_gain_q12, uint32_t g_gain_q12, uint32_t b_gain_q12);
int  qcom_cam_pipeline_set_frame_skip(QcomCamPipeline *p, uint32_t idx, uint32_t ratio);
int  qcom_cam_pipeline_set_fps_limit(QcomCamPipeline *p, uint32_t idx, uint32_t fps_q8);
int  qcom_cam_pipeline_set_isp_quality(QcomCamPipeline *p, uint32_t idx, QcomCamIspQuality quality);
int  qcom_cam_pipeline_set_orientation_compensate(QcomCamPipeline *p, uint32_t idx,
                                                  int enable, int allow_front_mirror);
int  qcom_cam_pipeline_set_antibanding(QcomCamPipeline *p, uint32_t idx, QcomCamAntibandingMode mode);
int  qcom_cam_pipeline_step_ae(QcomCamPipeline *p, uint32_t idx, uint32_t avg_luma10);
int  qcom_cam_pipeline_step_ae_unified(QcomCamPipeline *p, uint32_t idx,
                                       const QcomCamCompactStats *stats, uint32_t frame_seq);
/* Take the still frames of one capture command. The surfaces queued with on_capture receive them in order. */
/* flash: 0 none, 1 with flash, 3 with flash and the focus settled first */
int  qcom_cam_pipeline_capture_stills(QcomCamPipeline *p, uint32_t idx,
                                      const QcomCamStillFrame *frames, uint32_t count, uint32_t flash);
/* Exposure of the frame with this SOF time; -1 when it is no longer known. */
int  qcom_cam_pipeline_frame_exposure(const QcomCamPipeline *p, uint32_t idx, uint64_t sof_qtimer,
                                      QcomCamAePending *out);
int  qcom_cam_pipeline_get_3a_telemetry(const QcomCamPipeline *p, uint32_t idx,
                                        QcomCamera3ATelemetry *out);
void qcom_cam_pipeline_sync_frame_isp_cfg(QcomCamPipeline *p, uint32_t idx, uint32_t frame_seq);
int  qcom_cam_pipeline_set_ois_mode(QcomCamPipeline *p, uint32_t idx, QcomCamOisMode mode);
int  qcom_cam_pipeline_set_ois_gyro_role(QcomCamPipeline *p, uint32_t idx, int is_master);
/* Orientation samples newer than those returned by the previous call. */
int  qcom_cam_pipeline_read_motion(QcomCamPipeline *p, uint32_t idx, QcomCamMotionBatch *out);
/* Hall samples newer than those returned by the previous call. */
int  qcom_cam_pipeline_read_ois_hall(QcomCamPipeline *p, uint32_t idx, QcomCamOisHallBatch *out_samples);
QcomCamIspConfig *qcom_cam_pipeline_isp_config(QcomCamPipeline *p, uint32_t idx);

/* RAW10 / PD DMA buffer copy helpers (no CPU pixel debayering!) */
int  qcom_cam_pipeline_copy_pd(QcomCamPipeline *p, uint32_t idx,
                               uint8_t *dst, size_t dst_bytes, uint32_t *out_bytes);
int  qcom_cam_pipeline_copy_raw10(const QcomCamPipeline *p, uint32_t idx,
                                  uint8_t *dst, uint32_t dst_stride,
                                  uint32_t dst_h, size_t dst_bytes);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_PIPELINE_H */
