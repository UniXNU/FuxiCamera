/*
 * QcomCamIcpHfi.h - Qualcomm SM8550 Titan 780 ICP v2 TZ PIL PAS (PAS_ID=0x21),
 * icp_csr/icp_cirq/icp_wd0 MMIO, CPAS GDSC HW handover, HFI v2 Q0/Q1/Q2 ring
 * transport, multi-session IPE/BPS handle lifecycle, and byte-exact DWARF
 * CAMERA_ICP.elf ABI structures.
 *
 * Every register offset, PAS ID, GIC SPI, UBWC 4.0 LPDDR5X constant, HFI opcode,
 * and struct size/offset is verified verbatim from Xiaomi 13 (fuxi) OS3.0.310.0
 * CAMERA_ICP.elf DWARF, camera.ko, camera.qcom.so, and kalama-camera.dtsi.
 *
 * Freestanding C11 kernel-safe (-mgeneral-regs-only, zero float/NEON).
 */
#ifndef QCOM_CAM_ICP_HFI_H
#define QCOM_CAM_ICP_HFI_H

#include "QcomCamHw.h"
#include "QcomCamSmmu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- ICP v2 Subsystem Identity & Address Translation ---- */
#define QCOM_CAM_ICP_PIL_PAS_ID            0x21U       /* 33: TrustZone PIL PAS ID for CAMERA_ICP.mbn */
#define QCOM_CAM_ICP_GIC_SPI               463U        /* GIC_SPI 463 (INTID 495, edge-rising) */
#define QCOM_CAM_ICP_VERSION_2_0           0x0200U
#define QCOM_CAM_ICP_CAMSS_PA_BASE         0x0AC00000U
#define QCOM_CAM_ICP_LOCAL_VA_BASE         0x04000000U
#define QCOM_CAM_ICP_MAX_CONTEXTS          80U         /* camera.ko cam_icp_mgr_acquire_hw capacity */
#define QCOM_CAM_ICP_MAX_SESSIONS          16U         /* Active local kernel session table slots */
#define QCOM_CAM_ICP_FW_INIT_TIMEOUT_US    1500000U    /* 1.5 s (0x16e360 us in camera.ko cam_hfi_init) */
#define QCOM_CAM_ICP_POLL_STEP_US          10U

/* ---- icp_csr (0x0AC01000) GP_0..GP_18 Handshake Registers (icp_hfi_spec.md §1.3) ---- */
#define QCOM_CAM_ICP_CSR_IFACE_BASE        0x0020U
#define QCOM_CAM_ICP_CSR_GP(n)             (0x0020U + 4U * (n))
#define QCOM_CAM_ICP_CSR_GP0_RESERVED      0x0020U
#define QCOM_CAM_ICP_CSR_GP1_FW_VERSION    0x0024U
#define QCOM_CAM_ICP_CSR_GP2_HOST_INIT     0x0028U /* Host writes 1 AFTER GP_4..GP_18 + wmb */
#define QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE  0x002CU /* Host polls == 1 (timeout 1.5 s) */
#define QCOM_CAM_ICP_CSR_GP4_SHARED_ADDR   0x0030U /* 0xC0800000 */
#define QCOM_CAM_ICP_CSR_GP5_SHARED_SIZE   0x0034U /* 0x38400000 (900 MiB, live Xiaomi 13 golden) */
#define QCOM_CAM_ICP_CSR_GP6_QTBL_ADDR     0x0038U /* 0xC0100000 */
#define QCOM_CAM_ICP_CSR_GP7_SECHEAP_ADDR  0x003CU /* 0xC0000000 */
#define QCOM_CAM_ICP_CSR_GP8_SECHEAP_SIZE  0x0040U /* 0x00100000 (1 MiB) */
#define QCOM_CAM_ICP_CSR_GP9_API_VERSION   0x0044U /* Written by FW ICPHalSetAPIVersion */
#define QCOM_CAM_ICP_CSR_GP10_SFR_ADDR     0x0048U /* 0xC0500000 */
#define QCOM_CAM_ICP_CSR_GP11_QDSS_ADDR    0x004CU /* 0xC0700000 */
#define QCOM_CAM_ICP_CSR_GP12_QDSS_SIZE    0x0050U /* 0x00100000 (1 MiB) */
#define QCOM_CAM_ICP_CSR_GP13_IO1_ADDR     0x0054U /* 0xF8C00000 (live Xiaomi 13 golden) */
#define QCOM_CAM_ICP_CSR_GP14_IO1_SIZE     0x0058U
#define QCOM_CAM_ICP_CSR_GP15_IO2_ADDR     0x005CU
#define QCOM_CAM_ICP_CSR_GP16_IO2_SIZE     0x0060U
#define QCOM_CAM_ICP_CSR_GP17_FWUNC_ADDR   0x0064U /* 0xC0000000 */
#define QCOM_CAM_ICP_CSR_GP18_FWUNC_SIZE   0x0068U /* 0x00700000 (7 MiB) */

/* ---- icp_cirq (0x0AC01800) Interrupt & Doorbell Registers (camera.ko 0x11e44c..0x11e6d8) ---- */
#define QCOM_CAM_ICP_CIRQ_OB_IRQ_MASK      0x0000U
#define QCOM_CAM_ICP_CIRQ_OB_IRQ_CLEAR     0x0004U
#define QCOM_CAM_ICP_CIRQ_OB_IRQ_SET       0x0008U
#define QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS    0x000CU
#define QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD       0x0010U
#define QCOM_CAM_ICP_CIRQ_HOST2ICP_SET     0x0124U /* Write 0x1 after dma_wmb() */
#define QCOM_CAM_ICP_CIRQ_HOST2ICP_STATUS  0x0128U

#define QCOM_CAM_ICP_OB_IRQ_HFI_MSG        (1U << 2) /* 0x04: Q1 HFI IPC ready */
#define QCOM_CAM_ICP_OB_IRQ_WDOG0          (1U << 4) /* 0x10: WDOG0 bark/bite */
#define QCOM_CAM_ICP_OB_IRQ_ENABLE_MASK    (QCOM_CAM_ICP_OB_IRQ_HFI_MSG | QCOM_CAM_ICP_OB_IRQ_WDOG0) /* 0x14 */
#define QCOM_CAM_ICP_OB_IRQ_CMD_CLEAR      0x00000002U /* CRITICAL: latch OB_IRQ_CLEAR */
#define QCOM_CAM_ICP_DOORBELL_BIT          0x00000001U

/* ---- icp_wd0 (0x0AC04000) Watchdog Registers ---- */
#define QCOM_CAM_ICP_WD0_CTL               0x0008U
#define QCOM_CAM_ICP_WD0_CLR               0x000CU

/* ---- CAMCC GDSCR HW_CONTROL bit (bit 1 in SM8550 GDSCR) ---- */
#define QCOM_CAM_GDSCR_HW_CONTROL_BIT      (1U << 1)

/* ---- CB_ICP Fixed Sub-Region Layout (icp_hfi_spec.md §1.5, kalama-camera.dtsi) ---- */
#define QCOM_CAM_ICP_IOVA_SECHEAP          0xC0000000U
#define QCOM_CAM_ICP_SIZE_SECHEAP          0x00100000U /* 1 MiB */
#define QCOM_CAM_ICP_IOVA_QTBL             0xC0100000U
#define QCOM_CAM_ICP_SIZE_QTBL             0x00100000U /* 1 MiB */
#define QCOM_CAM_ICP_IOVA_Q0_CMD           0xC0200000U
#define QCOM_CAM_ICP_IOVA_Q1_MSG           0xC0300000U
#define QCOM_CAM_ICP_IOVA_Q2_DBG           0xC0400000U
#define QCOM_CAM_ICP_IOVA_SFR              0xC0500000U
#define QCOM_CAM_ICP_SIZE_SFR_TOTAL        0x00002000U /* 8 KiB */
#define QCOM_CAM_ICP_SIZE_SFR_BUF          0x00001000U /* 4 KiB written to *(u32*)0xC0500000 */
#define QCOM_CAM_ICP_IOVA_QDSS             0xC0700000U
#define QCOM_CAM_ICP_SIZE_QDSS             0x00100000U /* 1 MiB */
#define QCOM_CAM_ICP_IOVA_SHARED           0xC0800000U
#define QCOM_CAM_ICP_SIZE_SHARED           0x38400000U /* 900 MiB (matches QCOM_CAM_SMMU_ICP_SHARED_SIZE, live golden) */
#define QCOM_CAM_ICP_IOVA_IO1              0xF8C00000U /* Matches QCOM_CAM_SMMU_ICP_IO32_BASE (live golden) */
#define QCOM_CAM_ICP_SIZE_IO1_32BIT        0x07300000U /* 115 MiB 32-bit fast-slot (0xF8C0_0000..0xFFEF_FFFF) */
#define QCOM_CAM_ICP_IOVA_FWUNCACHED       0xC0000000U
#define QCOM_CAM_ICP_SIZE_FWUNCACHED       0x00700000U /* 7 MiB */

/* ---- HFI Queue Table & Ring Sizes (in 32-bit DWORDS!) ---- */
#define QCOM_CAM_HFI_QTBL_VERSION          0xFFFFFFFFU
#define QCOM_CAM_HFI_QTBL_SIZE_BYTES       0x00000F08U /* 24 + 4 * 956 (camera.ko 0x1254c4) */
#define QCOM_CAM_HFI_QTBL_QHDR0_OFF        0x00000018U
#define QCOM_CAM_HFI_QTBL_QHDR_SIZE        0x000003BCU /* 956 bytes */
#define QCOM_CAM_HFI_NUM_QUEUES            3U
#define QCOM_CAM_HFI_Q0_CMD_DWORDS         0x00000800U /* 8 KiB */
#define QCOM_CAM_HFI_Q1_MSG_DWORDS         0x00000800U /* 8 KiB */
#define QCOM_CAM_HFI_Q2_DBG_DWORDS         0x00006400U /* 100 KiB */
#define QCOM_CAM_HFI_Q_TYPE_CMD            0U
#define QCOM_CAM_HFI_Q_TYPE_MSG            1U
#define QCOM_CAM_HFI_Q_TYPE_DBG            2U

/* ---- Xiaomi 13 (fuxi) LPDDR5X (HBB=16) UBWC 4.0 Config Constants ---- */
#define QCOM_CAM_ICP_UBWC_LPDDR4_FETCH     0x0000707BU
#define QCOM_CAM_ICP_UBWC_LPDDR4_WRITE     0x000161EFU
#define QCOM_CAM_ICP_UBWC_LPDDR5_FETCH     0x00007083U /* Xiaomi 13 fuxi LPDDR5X (HBB=16) */
#define QCOM_CAM_ICP_UBWC_LPDDR5_WRITE     0x0001620FU /* Xiaomi 13 fuxi LPDDR5X (HBB=16) */

/* ---- HFI System & IPE/BPS Packet Opcodes (CAMERA_ICP.elf DWARF) ---- */
#define QCOM_CAM_HFI_CMD_SYS_INIT                   0x00010001U
#define QCOM_CAM_HFI_CMD_SYS_PC_PREP                0x00010002U
#define QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY           0x00010003U
#define QCOM_CAM_HFI_CMD_SYS_PING                   0x00010005U
#define QCOM_CAM_HFI_CMD_SYS_RESET                  0x00010006U

#define QCOM_CAM_HFI_MSG_SYS_INIT_DONE              0x00020001U
#define QCOM_CAM_HFI_MSG_SYS_PC_PREP_DONE           0x00020002U
#define QCOM_CAM_HFI_MSG_SYS_DEBUG                  0x00020003U
#define QCOM_CAM_HFI_MSG_SYS_PING_ACK               0x00020006U
#define QCOM_CAM_HFI_MSG_SYS_RESET_ACK              0x00020007U
#define QCOM_CAM_HFI_MSG_EVENT_NOTIFY               0x00020008U

#define QCOM_CAM_HFI_CMD_IPEBPS_CREATE_HANDLE       0x01010008U
#define QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_DIRECT        0x0101000AU
#define QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_INDIRECT      0x0101000EU

#define QCOM_CAM_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK   0x01020008U
#define QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK    0x0102000AU
#define QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK  0x0102000EU

/* ---- HFI_CMD_SYS_SET_PROPERTY IDs ---- */
#define QCOM_CAM_HFI_PROP_SYS_DEBUG_CONFIG          1U
#define QCOM_CAM_HFI_PROP_SYS_UBWC_CONFIG           2U
#define QCOM_CAM_HFI_PROP_SYS_IPEBPS_PC             5U
#define QCOM_CAM_HFI_PROP_SYS_FW_DUMP_LEVEL         8U
#define QCOM_CAM_HFI_PROP_SYS_UBWC_CONFIG_EX        9U
#define QCOM_CAM_HFI_PROP_SYS_ICP_HW_FREQUENCY      10U

/* HFI_PROPERTY_SYS_IPEBPS_PC coreinfo masks */
#define QCOM_CAM_HFI_PC_CORE_BPS0                   0x00000001U
#define QCOM_CAM_HFI_PC_CORE_IPE0                   0x00010000U

/* HFI_PROPERTY_SYS_DEBUG_CONFIG bitmasks (max 0x1100003F in camera.ko 0x124974) */
#define QCOM_CAM_HFI_DBG_LOW                        0x00000001U
#define QCOM_CAM_HFI_DBG_MEDIUM                     0x00000002U
#define QCOM_CAM_HFI_DBG_HIGH                       0x00000004U
#define QCOM_CAM_HFI_DBG_ERROR                      0x00000008U
#define QCOM_CAM_HFI_DBG_FATAL                      0x00000010U
#define QCOM_CAM_HFI_DBG_PERF                       0x00000020U
#define QCOM_CAM_HFI_DBG_FW_LOG_EN                  0x01000000U
#define QCOM_CAM_HFI_DBG_HLD_TRACE                  0x10000000U
#define QCOM_CAM_HFI_DBG_MAX_MASK                   0x1100003FU
#define QCOM_CAM_HFI_DBG_MODE_Q2_RING               1U
#define QCOM_CAM_HFI_DBG_MODE_QDSS_STM              2U

/* HFI Event Notify IDs */
#define QCOM_CAM_HFI_EVENT_SYS_ERROR                1U

/* HFI Error Codes */
#define QCOM_CAM_HFI_ERR_NONE                       0U

/* Driver-local return codes */
#define QCOM_CAM_ICP_OK                              0
#define QCOM_CAM_ICP_ERR_ARG                        -1
#define QCOM_CAM_ICP_ERR_STATE                      -2
#define QCOM_CAM_ICP_ERR_PIL                        -3
#define QCOM_CAM_ICP_ERR_TIMEOUT                    -4
#define QCOM_CAM_ICP_ERR_QFULL                      -5
#define QCOM_CAM_ICP_ERR_QEMPTY                     -6
#define QCOM_CAM_ICP_ERR_NOSLOT                     -7
#define QCOM_CAM_ICP_ERR_PROTO                      -8
#define QCOM_CAM_ICP_ERR_HW                         -9

/* ---- HFI IPE/BPS Handle Types (DIE 0x15b0df) ---- */
typedef enum QcomCamHfiHandleType {
    QCOM_CAM_HFI_HANDLE_BPS         = 1U, /* Offline BPS (NRT) */
    QCOM_CAM_HFI_HANDLE_IPE_RT      = 2U, /* Real-time IPE (Preview/Video) */
    QCOM_CAM_HFI_HANDLE_IPE_NRT     = 3U, /* Offline IPE (Still photo) */
    QCOM_CAM_HFI_HANDLE_IPE_SEMI_RT = 4U, /* Semi-RT IPE (Pre-warmed zoom / dual-cam) */
    QCOM_CAM_HFI_HANDLE_BPS_RT      = 5U, /* Real-time BPS (4th concurrent camera) */
    QCOM_CAM_HFI_HANDLE_BPS_SEMI_RT = 6U, /* Semi-RT BPS */
} QcomCamHfiHandleType;

/* ---- HFI IPE/BPS Async Command Opcodes (CAMERA_ICP.elf DWARF) ---- */
typedef enum QcomCamHfiIpeBpsOpcode {
    QCOM_CAM_HFI_OP_BPS_CONFIG_IO     = 1U,  /* INDIRECT -> BpsConfigIo (0x4E0 B) */
    QCOM_CAM_HFI_OP_BPS_FRAME_PROCESS = 2U,  /* INDIRECT -> BpsFrameProcess (0x1350 B) */
    QCOM_CAM_HFI_OP_BPS_ABORT         = 3U,  /* DIRECT   -> { numReqIds, reqIds[] } */
    QCOM_CAM_HFI_OP_BPS_DESTROY       = 4U,  /* DIRECT   -> empty payload (nSize = 36) */
    QCOM_CAM_HFI_OP_IPE_CONFIG_IO     = 5U,  /* INDIRECT -> IpeConfigIo (0x2E18 B) */
    QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS = 6U,  /* INDIRECT -> IpeFrameProcess (0xA108 B) */
    QCOM_CAM_HFI_OP_IPE_ABORT         = 7U,  /* DIRECT   -> { numReqIds, reqIds[] } */
    QCOM_CAM_HFI_OP_IPE_DESTROY       = 8U,  /* DIRECT   -> empty payload (nSize = 36) */
    QCOM_CAM_HFI_OP_MEM_MAP           = 14U, /* DIRECT   -> QcomCamHfiMemMap */
    QCOM_CAM_HFI_OP_MEM_UNMAP         = 15U, /* DIRECT   -> QcomCamHfiMemMap */
} QcomCamHfiIpeBpsOpcode;

/* ---- Image / Plane / UBWC / Topology / ProgramType Enums (CAMERA_ICP.elf DWARF) ---- */
typedef enum QcomCamIcpImageFormat {
    QCOM_CAM_ICP_FMT_INVALID        = 0U,
    QCOM_CAM_ICP_FMT_MIPI_8         = 1U,
    QCOM_CAM_ICP_FMT_MIPI_10        = 2U,
    QCOM_CAM_ICP_FMT_MIPI_12        = 3U,
    QCOM_CAM_ICP_FMT_MIPI_14        = 4U,
    QCOM_CAM_ICP_FMT_BAYER_8        = 5U,
    QCOM_CAM_ICP_FMT_BAYER_10       = 6U,
    QCOM_CAM_ICP_FMT_BAYER_12       = 7U,
    QCOM_CAM_ICP_FMT_BAYER_14       = 8U,
    QCOM_CAM_ICP_FMT_PDI_10         = 9U,
    QCOM_CAM_ICP_FMT_PD_10          = 10U,
    QCOM_CAM_ICP_FMT_LINEAR_PLAIN_8 = 11U,
    QCOM_CAM_ICP_FMT_INDICATIONS    = 12U,
    QCOM_CAM_ICP_FMT_REFINEMENT     = 13U,
    QCOM_CAM_ICP_FMT_UBWC_TP_10     = 14U, /* Internal IFE<->IPE & TNR ref loop */
    QCOM_CAM_ICP_FMT_UBWC_NV12      = 15U,
    QCOM_CAM_ICP_FMT_UBWC_NV12_4R   = 16U,
    QCOM_CAM_ICP_FMT_UBWC_P010      = 17U,
    QCOM_CAM_ICP_FMT_LINEAR_TP_10   = 18U,
    QCOM_CAM_ICP_FMT_LINEAR_P010    = 19U, /* Direct 10-bit HDR x420/xf20 IOSurface */
    QCOM_CAM_ICP_FMT_LINEAR_NV12    = 20U, /* Direct 8-bit 420f/420v IOSurface */
    QCOM_CAM_ICP_FMT_LINEAR_PLAIN16 = 21U,
    QCOM_CAM_ICP_FMT_YUV422_8       = 22U,
    QCOM_CAM_ICP_FMT_YUV422_10      = 23U,
    QCOM_CAM_ICP_FMT_STATS_BG       = 24U,
    QCOM_CAM_ICP_FMT_STATS_BHIST    = 25U,
    QCOM_CAM_ICP_FMT_ARGB_8888      = 26U,
    QCOM_CAM_ICP_FMT_LMC            = 29U,
    QCOM_CAM_ICP_FMT_STATS_HDR10P   = 33U,
    QCOM_CAM_ICP_FMT_STATS_IHIST    = 38U,
    QCOM_CAM_ICP_FMT_LTM_DC_STATS   = 39U,
    QCOM_CAM_ICP_FMT_STATS_GS       = 40U,
} QcomCamIcpImageFormat;

typedef enum QcomCamIcpUbwcVersion {
    QCOM_CAM_ICP_UBWC_V2   = 0U,
    QCOM_CAM_ICP_UBWC_V3   = 1U,
    QCOM_CAM_ICP_UBWC_V4   = 2U, /* SM8550 Titan 780 */
    QCOM_CAM_ICP_UBWC_V4_4 = 3U,
} QcomCamIcpUbwcVersion;

typedef enum QcomCamIpeTopologyType {
    QCOM_CAM_IPE_TOPO_DEFAULT        = 0U, /* Standard NPS+PPS preview/video/still */
    QCOM_CAM_IPE_TOPO_MFSR_PREFILTER = 1U,
    QCOM_CAM_IPE_TOPO_MFSR_BLEND     = 2U,
    QCOM_CAM_IPE_TOPO_NO_NPS_LTM     = 3U,
    QCOM_CAM_IPE_TOPO_MFHDR          = 4U,
    QCOM_CAM_IPE_TOPO_NPS_ONLY       = 5U,
    QCOM_CAM_IPE_TOPO_VSR            = 6U,
    QCOM_CAM_IPE_TOPO_MMF_NOISE_EQ   = 7U,
} QcomCamIpeTopologyType;

typedef enum QcomCamIpeFrameOpMode {
    QCOM_CAM_IPE_OP_RT      = 0U,
    QCOM_CAM_IPE_OP_NRT     = 1U,
    QCOM_CAM_IPE_OP_SEMI_RT = 2U,
} QcomCamIpeFrameOpMode;

/* Complete IPE 680 68-slot image map (enum IpeIoImage, DIE 0x935c3) */
typedef enum QcomCamIpeIoSlot {
    QCOM_CAM_IPE_IN_FULL          = 0U,
    QCOM_CAM_IPE_IN_DS4           = 1U,
    QCOM_CAM_IPE_IN_DS16          = 2U,
    QCOM_CAM_IPE_IN_DS64          = 3U,
    QCOM_CAM_IPE_IN_FULL_REF      = 4U,  /* TF22 TNR previous full reference */
    QCOM_CAM_IPE_IN_DS4_REF       = 5U,
    QCOM_CAM_IPE_IN_DS16_REF      = 6U,
    QCOM_CAM_IPE_IN_DS64_REF      = 7U,
    QCOM_CAM_IPE_OUT_DISPLAY      = 8U,  /* Viewfinder Linear NV12 IOSurface */
    QCOM_CAM_IPE_OUT_VIDEO        = 9U,  /* Video/Still Linear NV12/P010 IOSurface */
    QCOM_CAM_IPE_OUT_FULL_REF     = 10U, /* TF22 TNR next full reference */
    QCOM_CAM_IPE_OUT_DS4_REF      = 11U,
    QCOM_CAM_IPE_OUT_DS16_REF     = 12U,
    QCOM_CAM_IPE_OUT_DS64_REF     = 13U,
    QCOM_CAM_IPE_IN2_FULL         = 14U,
    QCOM_CAM_IPE_IN2_DSX          = 15U,
    QCOM_CAM_IPE_IO_SCRATCH       = 16U, /* Per-handle scratch (size from IpeConfigIoResult) */
    QCOM_CAM_IPE_IN_FULL_LMC1     = 35U,
    QCOM_CAM_IPE_IN_FULL_LMC2     = 39U,
    QCOM_CAM_IPE_OUT_APP          = 51U, /* 3rd simultaneous output (FD/CV/Thumbnail) */
    QCOM_CAM_IPE_OUT_HDR10_STATS  = 55U,
    QCOM_CAM_IPE_OUT_LTM_STATS    = 60U, /* LTM DC stats */
    QCOM_CAM_IPE_OUT_IHIST_STATS  = 61U,
    QCOM_CAM_IPE_OUT_TFI_FULL     = 64U,
    QCOM_CAM_IPE_OUT_TFI_DS4      = 65U,
    QCOM_CAM_IPE_OUT_TFI_DS16     = 66U,
    QCOM_CAM_IPE_OUT_TFI_DS64     = 67U,
    QCOM_CAM_IPE_IO_SLOT_COUNT    = 68U,
} QcomCamIpeIoSlot;

/* Complete BPS 680 12-slot image map (enum BpsIoImage, DIE 0x3bdf3) */
typedef enum QcomCamBpsIoSlot {
    QCOM_CAM_BPS_IN_RAW           = 0U,
    QCOM_CAM_BPS_OUT_FULL         = 1U,
    QCOM_CAM_BPS_OUT_DS4          = 2U,
    QCOM_CAM_BPS_OUT_DS16         = 3U,
    QCOM_CAM_BPS_OUT_DS64         = 4U,
    QCOM_CAM_BPS_OUT_STATS_BG     = 5U,
    QCOM_CAM_BPS_OUT_STATS_BHIST  = 6U,
    QCOM_CAM_BPS_OUT_REG1         = 7U,
    QCOM_CAM_BPS_OUT_REG2         = 8U,
    QCOM_CAM_BPS_IN_CADL1         = 9U,
    QCOM_CAM_BPS_IN_CADL2         = 10U,
    QCOM_CAM_BPS_IO_SCRATCH       = 11U, /* Per-handle scratch (size from BpsConfigIoResult) */
    QCOM_CAM_BPS_IO_SLOT_COUNT    = 12U,
} QcomCamBpsIoSlot;

/* Key enum ProgramType values (CAMERA_ICP.elf DIE 0x2c015) */
typedef enum QcomCamIcpCdmProgType {
    QCOM_CAM_ICP_PROG_BPS_PEDESTAL_LUT = 0U,
    QCOM_CAM_ICP_PROG_BPS_LSC_LUT      = 5U,
    QCOM_CAM_ICP_PROG_BPS_GLUT_LUT     = 7U,
    QCOM_CAM_ICP_PROG_IPE_ICA1_LUT     = 15U,
    QCOM_CAM_ICP_PROG_IPE_ICA2_LUT     = 16U,
    QCOM_CAM_ICP_PROG_IPE_LTM_LUT      = 17U,
    QCOM_CAM_ICP_PROG_IPE_GAMMA_LUT    = 18U,
    QCOM_CAM_ICP_PROG_IPE_ASF_LUT      = 20U,
    QCOM_CAM_ICP_PROG_IPE_HNR_LUT      = 22U,
    QCOM_CAM_ICP_PROG_IPE_ANR_LUT      = 36U,
    QCOM_CAM_ICP_PROG_IPE_TF_LUT       = 37U,
    QCOM_CAM_ICP_PROG_IPE_ICA1         = 64U,
    QCOM_CAM_ICP_PROG_IPE_ICA2         = 65U,
    QCOM_CAM_ICP_PROG_IPE_ANR          = 66U,
    QCOM_CAM_ICP_PROG_IPE_TF           = 67U,
    QCOM_CAM_ICP_PROG_IPE_DSX          = 68U,
    QCOM_CAM_ICP_PROG_IPE_LTM          = 70U,
    QCOM_CAM_ICP_PROG_GENERIC          = 72U,
    QCOM_CAM_ICP_PROG_SKIP             = 255U,
} QcomCamIcpCdmProgType;

/* CdmProgram word 1 length encoding (DIE 0x25888 & golden PKT #2 pat[1] 11/11):
 * bits [31:12] = (byte_len - 1), [11:0] = 0! (Passing byte_len reads 4 trailing zeros.) */
#define QCOM_CAM_ICP_CDM_PACK_LEN(byte_len) \
    ((byte_len) > 0U ? ((((uint32_t)(byte_len) - 1U) & 0xFFFFFU) << 12) : 0U)
#define QCOM_CAM_ICP_CDM_UNPACK_LEN(word1)  ((((uint32_t)(word1)) >> 12) + 1U)

/* ============================================================================
 * Byte-Exact DWARF Shared-Memory Queue Table & HFI Packet Structs
 * ============================================================================ */

/* DIE 0x14f742: 0x18 (24 bytes) placed at QTBL_ADDR (0xC0100000) */
typedef struct QcomCamHfiQtblHdr {
    uint32_t qtbl_version;      /* +0x00: 0xFFFFFFFF */
    uint32_t qtbl_size;         /* +0x04: 0x00000F08 */
    uint32_t qtbl_qhdr0_offset; /* +0x08: 0x00000018 */
    uint32_t qtbl_qhdr_size;    /* +0x0C: 0x000003BC */
    uint32_t qtbl_num_q;        /* +0x10: 3 */
    uint32_t qtbl_num_active_q; /* +0x14: 3 */
} QcomCamHfiQtblHdr;

/* DIE 0x14ecdc: 0x3BC (956 bytes), 64-byte cacheline-isolated fields */
typedef struct QcomCamHfiQHdr {
    uint32_t pad0[15];  uint32_t qhdr_status;        /* +0x03C */
    uint32_t pad1[15];  uint32_t qhdr_start_addr;    /* +0x07C */
    uint32_t pad2[15];  uint32_t qhdr_type;          /* +0x0BC */
    uint32_t pad3[15];  uint32_t qhdr_q_size;        /* +0x0FC (in 32-bit DWORDS) */
    uint32_t pad4[15];  uint32_t qhdr_pkt_size;      /* +0x13C (0 = variable) */
    uint32_t pad5[15];  uint32_t qhdr_pkt_drop_cnt;  /* +0x17C */
    uint32_t pad6[15];  uint32_t qhdr_rx_wm;         /* +0x1BC */
    uint32_t pad7[15];  uint32_t qhdr_tx_wm;         /* +0x1FC */
    uint32_t pad8[15];  uint32_t qhdr_rx_req;        /* +0x23C */
    uint32_t pad9[15];  uint32_t qhdr_tx_req;        /* +0x27C */
    uint32_t pad10[15]; uint32_t qhdr_rx_irq_status; /* +0x2BC */
    uint32_t pad11[15]; uint32_t qhdr_tx_irq_status; /* +0x2FC */
    uint32_t pad12[15]; uint32_t qhdr_read_idx;      /* +0x33C (DWORDS) */
    uint32_t pad13[15]; uint32_t qhdr_write_idx;     /* +0x37C (DWORDS) */
    uint32_t pad14[15];                              /* +0x380..0x3BB */
} QcomCamHfiQHdr;

/* Complete 3-queue table image (0x18 + 3 * 0x3BC = 0xB4C bytes inside 0xF08 capacity) */
typedef struct QcomCamHfiQueueTable {
    QcomCamHfiQtblHdr hdr;
    QcomCamHfiQHdr    qhdr[QCOM_CAM_HFI_NUM_QUEUES];
} QcomCamHfiQueueTable;

/* DIE 0x150b70: SFR buffer header at 0xC0500000 */
typedef struct QcomCamHfiSfrHdr {
    uint32_t buf_size; /* +0x00: initialized to 0x1000 */
    uint8_t  data[4];  /* +0x04: NUL-terminated ASCII crash log */
} QcomCamHfiSfrHdr;

/* Generic HFI packet header (8 B) */
typedef struct QcomCamHfiPktHdr {
    uint32_t nSize;       /* +0x00 */
    uint32_t ePacketType; /* +0x04 */
} QcomCamHfiPktHdr;

/* 0x00010001 HFI_CMD_SYS_INIT / 0x00010002 HFI_CMD_SYS_PC_PREP (8 B) */
typedef QcomCamHfiPktHdr QcomCamHfiCmdSysSimple;

/* DIE 0x15799d: 36 B HFI_SYSTEM_SUPPORTED_TYPE */
typedef struct QcomCamHfiSystemSupported {
    uint32_t apiVersion;          /* +0x00 */
    uint32_t deviceTitanVersion;  /* +0x04 */
    uint32_t numberICPHW;         /* +0x08 */
    uint32_t deviceHWVersion[4];  /* +0x0C */
    uint32_t bForce8BppIpe;       /* +0x1C */
    uint32_t reservedPlaceHolder; /* +0x20 */
} QcomCamHfiSystemSupported;

/* DIE 0x1578c7: 20 B base header (followed by property payload) */
typedef struct QcomCamHfiMsgSysInitDone {
    uint32_t nSize;          /* +0x00 */
    uint32_t ePacketType;    /* +0x04: 0x00020001 */
    uint32_t eErrorType;     /* +0x08 */
    uint32_t nNumProperties; /* +0x0C */
    uint32_t rgPropertyData; /* +0x10: first word (prop_id), followed by QcomCamHfiSystemSupported */
} QcomCamHfiMsgSysInitDone;

/* DIE 0x154a5e: 12 B */
typedef struct QcomCamHfiMsgSysPcPrepDone {
    uint32_t nSize;       /* +0x00: 12 */
    uint32_t ePacketType; /* +0x04: 0x00020002 */
    uint32_t eErrorType;  /* +0x08 */
} QcomCamHfiMsgSysPcPrepDone;

/* DIE 0x156bbb / 0x156c75 / 0x1569f3 / 0x156a8b: 16 B */
typedef struct QcomCamHfiCmdSysPingReset {
    uint32_t nSize;       /* +0x00: 16 */
    uint32_t ePacketType; /* +0x04 */
    uint64_t nClientData; /* +0x08 */
} QcomCamHfiCmdSysPingReset;

/* DIE 0x156d27: 16 B header */
typedef struct QcomCamHfiCmdSysSetPropHdr {
    uint32_t nSize;          /* +0x00 */
    uint32_t ePacketType;    /* +0x04: 0x00010003 */
    uint32_t nNumProperties; /* +0x08: 1 */
    uint32_t propId;         /* +0x0C */
} QcomCamHfiCmdSysSetPropHdr;

/* prop_id = 1: HFI_PROPERTY_SYS_DEBUG_CONFIG (24 B) */
typedef struct QcomCamHfiCmdSysDebugCfg {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t nDebugConfig; /* +0x10 */
    uint32_t nDebugMode;   /* +0x14: 1=Q2 DBG ring, 2=QDSS STM */
} QcomCamHfiCmdSysDebugCfg;

/* prop_id = 2: HFI_PROPERTY_SYS_UBWC_CONFIG (24 B) */
typedef struct QcomCamHfiCmdSysUbwcCfg {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t ubwcFetchModeCfg; /* +0x10 */
    uint32_t ubwcWriteModeCfg; /* +0x14 */
} QcomCamHfiCmdSysUbwcCfg;

/* prop_id = 5: HFI_PROPERTY_SYS_IPEBPS_PC (24 B) */
typedef struct QcomCamHfiCmdSysIpeBpsPc {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t bEnable;  /* +0x10: 1=enable PC, 0=disable */
    uint32_t coreinfo; /* +0x14: 0x10000=IPE0, 0x1=BPS0 */
} QcomCamHfiCmdSysIpeBpsPc;

/* prop_id = 8: HFI_PROPERTY_SYS_FW_DUMP_LEVEL (20 B) */
typedef struct QcomCamHfiCmdSysFwDumpLevel {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t dumpMode; /* +0x10: 0=DISABLED, 1=ON_FAILURE, 2=ALWAYS */
} QcomCamHfiCmdSysFwDumpLevel;

/* prop_id = 9: HFI_PROPERTY_SYS_UBWC_CONFIG_EX (32 B, DIE 0x15746b: bps @ +0x10, ipe @ +0x18) */
typedef struct QcomCamHfiCmdSysUbwcCfgEx {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t bpsFetchModeCfg; /* +0x10: 0x7083 (fuxi LPDDR5X) */
    uint32_t bpsWriteModeCfg; /* +0x14: 0x1620F (fuxi LPDDR5X) */
    uint32_t ipeFetchModeCfg; /* +0x18: 0x7083 (fuxi LPDDR5X) */
    uint32_t ipeWriteModeCfg; /* +0x1C: 0x1620F (fuxi LPDDR5X) */
} QcomCamHfiCmdSysUbwcCfgEx;

/* prop_id = 10: HFI_PROPERTY_SYS_ICP_HW_FREQUENCY (20 B) */
typedef struct QcomCamHfiCmdSysFreqInfo {
    QcomCamHfiCmdSysSetPropHdr hdr;
    uint32_t freqHz; /* +0x10 */
} QcomCamHfiCmdSysFreqInfo;

/* DIE 0x158939: 28 B */
typedef struct QcomCamHfiMsgEventNotify {
    uint32_t nSize;          /* +0x00 */
    uint32_t ePacketType;    /* +0x04: 0x00020008 */
    uint32_t nSessionID;     /* +0x08 */
    uint32_t nEventID;       /* +0x0C: 1 = SYS_ERROR */
    uint32_t eventData1;     /* +0x10 */
    uint32_t eventData2;     /* +0x14 */
    uint32_t rgExtEventData; /* +0x18 */
} QcomCamHfiMsgEventNotify;

/* DIE 0x2ea5e: 24 B header + ASCII payload at +0x18 */
typedef struct QcomCamHfiMsgSysDebugHdr {
    uint32_t nSize;        /* +0x00 */
    uint32_t ePacketType;  /* +0x04: 0x00020003 */
    uint32_t eMsgType;     /* +0x08 */
    uint32_t nMsgSize;     /* +0x0C */
    uint32_t nTimeStampHi; /* +0x10 */
    uint32_t nTimeStampLo; /* +0x14 */
} QcomCamHfiMsgSysDebugHdr;

/* DIE 0x15b0df: 28 B (0x1C). Split u64 args into u32 lo/hi for natural 4B arm64 alignment! */
typedef struct QcomCamHfiCmdCreateHandle {
    uint32_t nSize;       /* +0x00: 28 */
    uint32_t ePacketType; /* +0x04: 0x01010008 */
    uint32_t eHandleType; /* +0x08: QcomCamHfiHandleType */
    uint32_t userArg1Lo;  /* +0x0C */
    uint32_t userArg1Hi;  /* +0x10 */
    uint32_t userArg2Lo;  /* +0x14 */
    uint32_t userArg2Hi;  /* +0x18 */
} QcomCamHfiCmdCreateHandle;

/* DIE 0x16daf7: 32 B (0x20) */
typedef struct QcomCamHfiMsgCreateHandleAck {
    uint32_t nSize;       /* +0x00: 32 */
    uint32_t ePacketType; /* +0x04: 0x01020008 */
    uint32_t eErrorType;  /* +0x08 */
    uint32_t hHandle;     /* +0x0C */
    uint64_t nUserArg1;   /* +0x10 */
    uint64_t nUserArg2;   /* +0x18 */
} QcomCamHfiMsgCreateHandleAck;

/* DIE 0x15b1f4: 40 B (0x28) for INDIRECT; 36 + direct_bytes for DIRECT */
typedef struct QcomCamHfiCmdAsync {
    uint32_t nSize;       /* +0x00 */
    uint32_t ePacketType; /* +0x04: 0x0101000E (INDIRECT) or 0x0101000A (DIRECT) */
    uint32_t eCmdOpcode;  /* +0x08: QcomCamHfiIpeBpsOpcode */
    uint32_t userArg1Lo;  /* +0x0C */
    uint32_t userArg1Hi;  /* +0x10 */
    uint32_t userArg2Lo;  /* +0x14 */
    uint32_t userArg2Hi;  /* +0x18 */
    uint32_t nNumHandles; /* +0x1C: 1 */
    uint32_t hHandles[1]; /* +0x20 */
    union {
        uint32_t indirectAddr; /* +0x24: 32-bit CB_ICP shared IOVA */
        uint32_t direct[1];    /* +0x24: inline payload words */
    } payload;
} QcomCamHfiCmdAsync;

/* DIE 0x334c4: 36 B (0x24) base struct (+ optional result words starting at +0x20) */
typedef struct QcomCamHfiMsgAsyncAck {
    uint32_t nSize;         /* +0x00 */
    uint32_t ePacketType;   /* +0x04: 0x0102000E or 0x0102000A */
    uint32_t eCmdOpcode;    /* +0x08 */
    uint32_t userArg1Lo;    /* +0x0C */
    uint32_t userArg1Hi;    /* +0x10 */
    uint32_t userArg2Lo;    /* +0x14 */
    uint32_t userArg2Hi;    /* +0x18 */
    uint32_t eErrorType;    /* +0x1C */
    uint32_t cmdPayload[1]; /* +0x20 */
} QcomCamHfiMsgAsyncAck;

/* DIE 0x160ec8 / 0x16deaf: MEM_MAP / MEM_UNMAP region structs */
typedef struct QcomCamHfiMemMapRegion {
    uint32_t swBufferBaseAddr; /* +0x00 */
    uint32_t swBufferSize;     /* +0x04 */
} QcomCamHfiMemMapRegion;

typedef struct QcomCamHfiMemMapStatus {
    uint32_t memmapAddr;    /* +0x00 */
    uint32_t memmapSize;    /* +0x04 */
    uint32_t memmapErrCode; /* +0x08 */
} QcomCamHfiMemMapStatus;

/* ============================================================================
 * Byte-Exact DWARF IPE 680 & BPS 680 Indirect Payload Structs
 * ============================================================================ */

typedef struct QcomCamIcpImageDimensions {
    uint32_t widthPixels; /* +0x00 */
    uint32_t heightLines; /* +0x04 */
} QcomCamIcpImageDimensions;

typedef struct QcomCamIcpBufferLayout {
    uint32_t bufferStride; /* +0x00 */
    uint32_t bufferHeight; /* +0x04 */
} QcomCamIcpBufferLayout;

/* DIE 0x262c4: 0x40 (64 bytes) */
typedef struct QcomCamIcpImageInfo {
    uint32_t                  format;                /* +0x00: QcomCamIcpImageFormat */
    QcomCamIcpImageDimensions dimensions;            /* +0x04 */
    uint32_t                  bayerOrder;            /* +0x0C: 0=R, 1=GR, 2=B, 3=GB */
    uint32_t                  pixelPackingAlignment; /* +0x10: 0=LSB, 1=MSB */
    uint32_t                  yuv422Order;           /* +0x14 */
    uint32_t                  enableByteSwap;        /* +0x18 */
    uint32_t                  ubwcVersion;           /* +0x1C: 2 = UBWC_VERSION_4 */
    uint32_t                  ubwcLossyMode;         /* +0x20 */
    uint32_t                  ubwcBwLimit;           /* +0x24 */
    uint32_t                  ubwcThreshLossy0;      /* +0x28 */
    uint32_t                  ubwcThreshLossy1;      /* +0x2C */
    uint32_t                  argbAlpha;             /* +0x30 */
    uint32_t                  ubwcOffsetsVarLossy;   /* +0x34 */
    uint32_t                  fromDownscale;         /* +0x38 */
    uint32_t                  isHDRContent;          /* +0x3C */
} QcomCamIcpImageInfo;

/* DIE 0x2625d: 0x60 (96 bytes) */
typedef struct QcomCamIcpImageDescriptor {
    QcomCamIcpImageInfo    info;                    /* +0x00 (0x40 B) */
    QcomCamIcpBufferLayout bufferLayout[2];         /* +0x40 (0x10 B) */
    QcomCamIcpBufferLayout metadataBufferLayout[2]; /* +0x50 (0x10 B) */
} QcomCamIcpImageDescriptor;

/* Verified live in Xiaomi 13 TWRP (M11/M12): CAMERA_ICP.elf QcomCamIcpFrameBuffers
 * encodes 256-byte-aligned 40-bit SMMU IOVAs shifted right by 8 (iova >> 8). */
#define QCOM_CAM_ICP_IOVA_TO_BUF_PTR(iova) ((uint32_t)((uint64_t)(iova) >> 8))
#define QCOM_CAM_ICP_BUF_PTR_TO_IOVA(ptr)  (((uint64_t)(uint32_t)(ptr)) << 8)

/* DIE 0x25c4e: 0x10 (16 bytes) */
typedef struct QcomCamIcpFrameBuffers {
    uint32_t bufferPtr[2];         /* +0x00: SMMU IOVA >> 8 ([0]=Y/RAW, [1]=UV) */
    uint32_t metadataBufferPtr[2]; /* +0x08: SMMU IOVA >> 8 UBWC meta (0 for linear) */
} QcomCamIcpFrameBuffers;

/* DIE 0x286e1: 0x20 (32 bytes) */
typedef struct QcomCamIcpScratchIntermediate {
    uint32_t offset[4]; /* +0x00 */
    uint32_t size[4];   /* +0x10 */
} QcomCamIcpScratchIntermediate;

/* DIE 0x3d8f6: 0x180 (384 bytes) */
typedef struct QcomCamIcpUbwcStats {
    uint32_t compressed32B;
    uint32_t compressed64B;
    uint32_t compressed96B;
    uint32_t compressed128B;
    uint32_t compressed160B;
    uint32_t compressed192B;
    uint32_t compressed256B;
    uint32_t totalTiles;
} QcomCamIcpUbwcStats;

typedef struct QcomCamIcpUbwcStatsBuffer {
    uint32_t            padding0[16]; /* +0x000 */
    QcomCamIcpUbwcStats stats[8];     /* +0x040 */
    uint32_t            padding1[16]; /* +0x140 */
} QcomCamIcpUbwcStatsBuffer;

/* DIE 0x257c4: 0x18 (24 bytes) */
typedef struct QcomCamIcpCdmProgram {
    uint32_t base;                      /* +0x00: 32-bit SMMU IOVA */
    uint32_t lenAndReserved;            /* +0x04: (byte_len << 12) */
    uint32_t programType;               /* +0x08: QcomCamIcpCdmProgType */
    uint32_t uID;                       /* +0x0C: cache invalidation tag */
    uint32_t hasSingleReg;              /* +0x10 */
    uint32_t bufferAllocatedInternally; /* +0x14: 0 */
} QcomCamIcpCdmProgram;

/* DIE 0x25769: 8 + 24 * numPrograms bytes (size 0x20 for 1 entry) */
typedef struct QcomCamIcpCdmProgramArray {
    uint32_t            allocator;   /* +0x00: 0 */
    uint32_t            numPrograms; /* +0x04 */
    QcomCamIcpCdmProgram programs[1]; /* +0x08 */
} QcomCamIcpCdmProgramArray;

/* DIE 0x285fc: 0x2B4 (692 bytes) */
typedef struct QcomCamIpeExtraPassConfigIo {
    QcomCamIcpImageDescriptor images[7];            /* +0x000 (0x2A0 B) */
    QcomCamIcpImageDimensions stabilizationMargins; /* +0x2A0 (0x008 B) */
    uint32_t                  muxMode;              /* +0x2A8 */
    uint32_t                  icaMaxUpscalingQ16;   /* +0x2AC */
    uint32_t                  demoSrcSel;           /* +0x2B0 */
} QcomCamIpeExtraPassConfigIo;

/* DIE 0x2836f: 0x2E10 (11,792 bytes) */
typedef struct QcomCamIpeConfigIoData {
    QcomCamIcpImageDescriptor     images[68];                  /* +0x0000 (0x1980 B) */
    QcomCamIcpImageDimensions     stabilizationMargins;        /* +0x1980 (0x0008 B) */
    uint32_t                      secureMode;                  /* +0x1988 */
    uint32_t                      icaMaxUpscalingQ16;          /* +0x198C */
    uint32_t                      maxBatchSize;                /* +0x1990 */
    uint32_t                      muxMode;                     /* +0x1994 */
    uint32_t                      topologyType;                /* +0x1998 */
    uint32_t                      numExtraPasses;              /* +0x199C */
    QcomCamIpeExtraPassConfigIo   extraPassConfigIo[7];        /* +0x19A0 (0x12EC B) */
    QcomCamIcpScratchIntermediate scratchBufferOffsetSize[12]; /* +0x2C8C (0x0180 B) */
    uint32_t                      demoSrcSel;                  /* +0x2E0C */
} QcomCamIpeConfigIoData;

/* DIE 0x34a2f: 0x2E18 (11,800 bytes) */
typedef struct QcomCamIpeConfigIo {
    QcomCamIpeConfigIoData cmdData; /* +0x0000 */
    uint64_t               userArg; /* +0x2E10 */
} QcomCamIpeConfigIo;

/* DIE 0x35a26: 0x88 (136 bytes) — note order: scratchMemSize FIRST, cdmBufferSize SECOND */
typedef struct QcomCamIpeConfigIoResult {
    uint32_t                      scratchMemSize;   /* +0x00 */
    uint32_t                      cdmBufferSize;    /* +0x04 */
    QcomCamIcpScratchIntermediate reservedParam[4]; /* +0x08..0x87 */
} QcomCamIpeConfigIoResult;

/* DIE 0x28044: 0x4C (76 bytes) */
typedef struct QcomCamIcaPassParameters {
    uint32_t INPUT_FRAME_WIDTH_MINUS_1;       /* +0x00 */
    uint32_t INPUT_FRAME_HEIGHT_MINUS_1;      /* +0x04 */
    uint32_t OUTPUT_STRIP_HEIGHT_MINUS_1;     /* +0x08 */
    uint32_t CONTROLLER_VALID_WIDTH_MINUS_1;  /* +0x0C */
    uint32_t CONTROLLER_VALID_HEIGHT_MINUS_1; /* +0x10 */
    uint32_t CTC_HALF_OUTPUT_FRAME_WIDTH;     /* +0x14 */
    uint32_t CTC_HALF_OUTPUT_FRAME_HEIGHT;    /* +0x18 */
    uint32_t CTC_O2V_SCALE_FACTOR_X;          /* +0x1C */
    uint32_t CTC_O2V_SCALE_FACTOR_Y;          /* +0x20 */
    uint32_t CTC_O2V_OFFSET_X;                /* +0x24 */
    uint32_t CTC_O2V_OFFSET_Y;                /* +0x28 */
    uint32_t CTC_V2I_INV_SCALE_FACTOR_X;      /* +0x2C */
    uint32_t CTC_V2I_INV_SCALE_FACTOR_Y;      /* +0x30 */
    uint32_t CTC_V2I_OFFSET_X;                /* +0x34 */
    uint32_t CTC_V2I_OFFSET_Y;                /* +0x38 */
    uint32_t CTC_INPUT_COORD_PRECISION;       /* +0x3C */
    uint32_t outputWidthPixels;               /* +0x40 */
    uint32_t outputHeightPixels;              /* +0x44 */
    uint32_t forceWarpOn;                     /* +0x48 */
} QcomCamIcaPassParameters;

/* DIE 0x28003: 0x260 (608 bytes) */
typedef struct QcomCamGeoIcaParameters {
    QcomCamIcaPassParameters ica1[4]; /* +0x000 (0x130 B): Full, DS4, DS16, DS64 */
    QcomCamIcaPassParameters ica2[4]; /* +0x130 (0x130 B): TNR Ref Full, DS4, DS16, DS64 */
} QcomCamGeoIcaParameters;

/* DIE 0x27f5e: 0x6A8 (1,704 bytes) */
typedef struct QcomCamIpeFrameSet {
    QcomCamIcpFrameBuffers  buffers[68];             /* +0x000 (0x440 B) */
    uint32_t                cdmProgramArrayIca1Addr; /* +0x440 */
    uint32_t                cdmProgramArrayIca2Addr; /* +0x444 */
    QcomCamGeoIcaParameters icaGeoParameters;        /* +0x448 (0x260 B) */
} QcomCamIpeFrameSet;

/* DIE 0x2877c: 0x118 (280 bytes) */
typedef struct QcomCamIpeExtraPassParams {
    uint32_t                 isRunBefore;              /* +0x000 */
    uint32_t                 iqSettingsAddr;           /* +0x004 */
    uint32_t                 cdmProgramArrayAddr;      /* +0x008 */
    uint32_t                 targetCompletionTimeInNs; /* +0x00C */
    QcomCamIcpFrameBuffers   buffers[7];               /* +0x010 (0x70 B) */
    QcomCamIcaPassParameters ica1GeoParameters;        /* +0x080 (0x4C B) */
    QcomCamIcaPassParameters ica2GeoParameters;        /* +0x0CC (0x4C B) */
} QcomCamIpeExtraPassParams;

/* DIE 0x27761: 0xA100 (41,216 bytes) */
typedef struct QcomCamIpeFrameProcessData {
    uint32_t                 stripingLibOutAddr;              /* +0x0000 */
    uint32_t                 iqSettingsAddr;                  /* +0x0004 */
    uint32_t                 ubwcStatsBufferAddress;          /* +0x0008 */
    uint32_t                 ubwcStatsBufferSize;             /* +0x000C */
    uint32_t                 cdmBufferAddress;                /* +0x0010 */
    uint32_t                 cdmBufferSize;                   /* +0x0014 */
    uint32_t                 maxNumOfCoresToUse;              /* +0x0018 */
    uint32_t                 targetCompletionTimeInNs;        /* +0x001C */
    uint32_t                 cdmProgramArrayBase;             /* +0x0020 */
    uint32_t                 cdmProgramArrayPreLtmAddr;       /* +0x0024 */
    uint32_t                 cdmProgramArrayPostLtmAddr;      /* +0x0028 */
    uint32_t                 cdmProgramArrayAnrFullPassAddr;  /* +0x002C */
    uint32_t                 cdmProgramArrayAnrDc4Addr;       /* +0x0030 */
    uint32_t                 cdmProgramArrayAnrDc16Addr;      /* +0x0034 */
    uint32_t                 cdmProgramArrayAnrDc64Addr;      /* +0x0038 */
    uint32_t                 cdmProgramArrayTfFullPassAddr;   /* +0x003C */
    uint32_t                 cdmProgramArrayTfDc4Addr;        /* +0x0040 */
    uint32_t                 cdmProgramArrayTfDc16Addr;       /* +0x0044 */
    uint32_t                 cdmProgramArrayTfDc64Addr;       /* +0x0048 */
    uint32_t                 cdmProgramArrayDsxDc4Addr;       /* +0x004C */
    uint32_t                 cdmProgramArrayDsxDc16Addr;      /* +0x0050 */
    uint32_t                 cdmProgramArrayDsxDc64Addr;      /* +0x0054 */
    uint32_t                 cdmProgramArrayMfhdrPreLtmAddr;  /* +0x0058 */
    uint32_t                 cdmProgramArrayMfhdrPostLtmAddr; /* +0x005C */
    uint32_t                 cdmProgramArrayBlurFullAddr;     /* +0x0060 */
    uint32_t                 cdmProgramArrayBlurDc4Addr;      /* +0x0064 */
    uint32_t                 cdmProgramArrayBlurDc16Addr;     /* +0x0068 */
    uint32_t                 cdmProgramArrayLtmMpFullAddr;    /* +0x006C */
    uint32_t                 cdmProgramArrayLtmMpDc4Addr;     /* +0x0070 */
    uint32_t                 cdmProgramArrayLtmMpDc16Addr;    /* +0x0074 */
    uint32_t                 cdmProgramArrayLtmMpDc64Addr;    /* +0x0078 */
    uint32_t                 cdmProgramArraySblurFullAddr;    /* +0x007C */
    uint32_t                 cdmProgramArraySblurDc4Addr;     /* +0x0080 */
    uint32_t                 cdmProgramArrayAIFullAddr;       /* +0x0084 */
    uint32_t                 cdmProgramArrayAIDc4Addr;        /* +0x0088 */
    uint32_t                 cdmProgramArrayAIDc16Addr;       /* +0x008C */
    uint32_t                 cdmProgramArrayAIDc64Addr;       /* +0x0090 */
    uint32_t                 cdmProgramArrayMfhdrMACFullAddr; /* +0x0094 */
    uint32_t                 cdmProgramArrayMfhdrMACDc4Addr;  /* +0x0098 */
    uint32_t                 cdmProgramArrayMfhdrMACDc16Addr; /* +0x009C */
    uint32_t                 cdmProgramArrayMfhdrMACDc64Addr; /* +0x00A0 */
    uint32_t                 cdmProgramArrayBayerFullAddr;    /* +0x00A4 */
    uint32_t                 requestId;                       /* +0x00A8 */
    uint32_t                 timestampLo;                     /* +0x00AC (4B-aligned u64 in Xtensa DWARF) */
    uint32_t                 timestampHi;                     /* +0x00B0 */
    uint32_t                 frameOpMode;                     /* +0x00B4: 0=RT, 1=NRT, 2=SEMI_RT */
    uint32_t                 numFrameSetsInBatch;             /* +0x00B8: 1..16 */
    QcomCamIpeFrameSet       frameSets[16];                   /* +0x00BC (0x6A80 B) */
    uint32_t                 reConfigIoValid;                 /* +0x6B3C */
    QcomCamIpeConfigIoData   reConfigIoData;                  /* +0x6B40 (0x2E10 B) */
    uint32_t                 extraPassRunMask;                /* +0x9950 */
    uint32_t                 domainId;                        /* +0x9954 */
    QcomCamIpeExtraPassParams extraPassParams[7];             /* +0x9958 (0x7A8 B) */
} QcomCamIpeFrameProcessData;

/* DIE 0x36b7d: 0xA108 (41,224 bytes) */
typedef struct QcomCamIpeFrameProcess {
    QcomCamIpeFrameProcessData cmdData; /* +0x0000 */
    uint64_t                   userArg; /* +0xA100 */
} QcomCamIpeFrameProcess;

/* DIE 0x36c50: 0x88 (136 bytes) */
typedef struct QcomCamIpeFrameProcessResult {
    uint32_t                      hangDumpBufferSize; /* +0x00 */
    uint32_t                      hangDumpBufferAddr; /* +0x04 */
    QcomCamIcpScratchIntermediate reservedParam[4];   /* +0x08..0x87 */
} QcomCamIpeFrameProcessResult;

/* DIE 0x26cd8: 0x14 (20 bytes) */
typedef struct QcomCamBpsCadlMultiPass {
    QcomCamIcpImageDimensions dimensions;  /* +0x00 */
    uint32_t                  numChannels; /* +0x08 */
    uint32_t                  bpsIn;       /* +0x0C */
    uint32_t                  cadlIn1;     /* +0x10 */
} QcomCamBpsCadlMultiPass;

/* DIE 0x261e4: 0x4D8 (1,240 bytes) */
typedef struct QcomCamBpsConfigIoData {
    QcomCamIcpImageDescriptor images[12];       /* +0x000 (0x480 B) */
    uint32_t                  secureMode;       /* +0x480 */
    uint32_t                  cadlNumPasses;    /* +0x484 */
    QcomCamBpsCadlMultiPass   cadlMultiPass[4]; /* +0x488 (0x050 B) */
} QcomCamBpsConfigIoData;

/* DIE 0x3191b: 0x4E0 (1,248 bytes) */
typedef struct QcomCamBpsConfigIo {
    QcomCamBpsConfigIoData cmdData; /* +0x000 */
    uint64_t               userArg; /* +0x4D8 */
} QcomCamBpsConfigIo;

/* DIE 0x326ea: 8 bytes — NOTE reversed field order vs IpeConfigIoResult! */
typedef struct QcomCamBpsConfigIoResult {
    uint32_t cdmBufferSize;  /* +0x00 */
    uint32_t scratchMemSize; /* +0x04 */
} QcomCamBpsConfigIoResult;

/* DIE 0x25c1d: 0xC0 (192 bytes) */
typedef struct QcomCamBpsFrameSet {
    QcomCamIcpFrameBuffers frameBuffers[12]; /* +0x00..0xBF */
} QcomCamBpsFrameSet;

/* DIE 0x25d15: 0x8C (140 bytes) */
typedef struct QcomCamBpsFrameSetCadl {
    uint32_t                  cadlParameters[31];      /* +0x00 (0x7C B) */
    QcomCamIcpImageDimensions weightDimension;         /* +0x7C */
    uint32_t                  weightPtr;               /* +0x84 */
    uint32_t                  cdmProgramArrayCadlAddr; /* +0x88 */
} QcomCamBpsFrameSetCadl;

/* DIE 0x259d9: 0x1344 (4,932 bytes) */
typedef struct QcomCamBpsFrameProcessData {
    uint32_t               maxNumOfCoresToUse;       /* +0x0000 */
    uint32_t               targetCompletionTimeInNs; /* +0x0004 */
    uint32_t               ubwcStatsBufferAddress;   /* +0x0008 */
    uint32_t               ubwcStatsBufferSize;      /* +0x000C */
    uint32_t               cdmBufferAddress;         /* +0x0010 */
    uint32_t               cdmBufferSize;            /* +0x0014 */
    uint32_t               iqSettingsAddr;           /* +0x0018 */
    uint32_t               stripingLibOutAddr;       /* +0x001C */
    uint32_t               cdmProgramArrayAddr;      /* +0x0020 */
    uint32_t               requestId;                /* +0x0024 */
    uint32_t               timestampLo;              /* +0x0028 */
    uint32_t               timestampHi;              /* +0x002C */
    uint32_t               numFrameSetsInBatch;      /* +0x0030 */
    QcomCamBpsFrameSet     frameSets[16];            /* +0x0034 (0xC00 B) */
    QcomCamBpsFrameSetCadl frameSetsCadl[4];         /* +0x0C34 (0x230 B) */
    uint32_t               reConfigIoValid;          /* +0x0E64 */
    QcomCamBpsConfigIoData reConfigIoData;           /* +0x0E68 (0x4D8 B) */
    uint32_t               domainId;                 /* +0x1340 */
} QcomCamBpsFrameProcessData;

/* DIE 0x32a45: 0x1350 (4,944 bytes, explicit 4B pad before 8B-aligned userArg) */
typedef struct QcomCamBpsFrameProcess {
    QcomCamBpsFrameProcessData cmdData; /* +0x0000 */
    uint32_t                   pad0;    /* +0x1344 */
    uint64_t                   userArg; /* +0x1348 */
} QcomCamBpsFrameProcess;

/* DIE 0x332c1: 8 bytes */
typedef struct QcomCamBpsFrameProcessResult {
    uint32_t hangDumpBufferSize; /* +0x00 */
    uint32_t hangDumpBufferAddr; /* +0x04 */
} QcomCamBpsFrameProcessResult;

/* ---- Compile-Time DWARF ABI Verification (_Static_asserts) ---- */
#ifndef __cplusplus
_Static_assert(sizeof(QcomCamHfiQtblHdr) == 0x18U, "HFI_QUEUE_TABLE_HEADER_TYPE must be 0x18 B");
_Static_assert(sizeof(QcomCamHfiQHdr) == 0x3BCU, "HFI_QUEUE_HEADER_TYPE must be 0x3BC B");
_Static_assert(offsetof(QcomCamHfiQHdr, qhdr_status) == 0x03CU, "qhdr_status offset mismatch");
_Static_assert(offsetof(QcomCamHfiQHdr, qhdr_start_addr) == 0x07CU, "qhdr_start_addr offset mismatch");
_Static_assert(offsetof(QcomCamHfiQHdr, qhdr_q_size) == 0x0FCU, "qhdr_q_size offset mismatch");
_Static_assert(offsetof(QcomCamHfiQHdr, qhdr_read_idx) == 0x33CU, "qhdr_read_idx offset mismatch");
_Static_assert(offsetof(QcomCamHfiQHdr, qhdr_write_idx) == 0x37CU, "qhdr_write_idx offset mismatch");
_Static_assert(sizeof(QcomCamHfiSystemSupported) == 36U, "HFI_SYSTEM_SUPPORTED_TYPE must be 36 B");
_Static_assert(sizeof(QcomCamHfiCmdSysUbwcCfgEx) == 32U, "HFI_PROPERTY_SYS_UBWC_CONFIG_EX pkt must be 32 B");
_Static_assert(offsetof(QcomCamHfiCmdSysUbwcCfgEx, bpsFetchModeCfg) == 0x10U, "UBWC EX bps offset");
_Static_assert(offsetof(QcomCamHfiCmdSysUbwcCfgEx, ipeFetchModeCfg) == 0x18U, "UBWC EX ipe offset");
_Static_assert(sizeof(QcomCamHfiCmdSysIpeBpsPc) == 24U, "HFI_PROPERTY_SYS_IPEBPS_PC pkt must be 24 B");
_Static_assert(sizeof(QcomCamHfiCmdCreateHandle) == 0x1CU, "HFI_CMD_IPEBPS_CREATE_HANDLE must be 28 B");
_Static_assert(sizeof(QcomCamHfiMsgCreateHandleAck) == 0x20U, "HFI_MSG_IPEBPS_CREATE_HANDLE_ACK must be 32 B");
_Static_assert(sizeof(QcomCamHfiCmdAsync) == 0x28U, "HFI_CMD_IPEBPS_ASYNC must be 40 B");
_Static_assert(offsetof(QcomCamHfiCmdAsync, hHandles) == 0x20U, "HFI_CMD_IPEBPS_ASYNC hHandles offset");
_Static_assert(offsetof(QcomCamHfiCmdAsync, payload) == 0x24U, "HFI_CMD_IPEBPS_ASYNC payload offset");
_Static_assert(sizeof(QcomCamHfiMsgAsyncAck) == 0x24U, "HFI_MSG_IPEBPS_ASYNC_ACK must be 36 B");
_Static_assert(offsetof(QcomCamHfiMsgAsyncAck, eErrorType) == 0x1CU, "HFI_MSG_IPEBPS_ASYNC_ACK err offset");
_Static_assert(offsetof(QcomCamHfiMsgAsyncAck, cmdPayload) == 0x20U, "HFI_MSG_IPEBPS_ASYNC_ACK payload offset");
_Static_assert(sizeof(QcomCamIcpImageInfo) == 0x40U, "ImageInfo must be 0x40 B");
_Static_assert(sizeof(QcomCamIcpImageDescriptor) == 0x60U, "ImageDescriptor must be 0x60 B");
_Static_assert(sizeof(QcomCamIcpFrameBuffers) == 0x10U, "FrameBuffers must be 0x10 B");
_Static_assert(sizeof(QcomCamIcpScratchIntermediate) == 0x20U, "ScratchIntermediate must be 0x20 B");
_Static_assert(sizeof(QcomCamIcpUbwcStatsBuffer) == 0x180U, "UbwcStatsBuffer must be 0x180 B");
_Static_assert(sizeof(QcomCamIcpCdmProgram) == 0x18U, "CdmProgram must be 0x18 B");
_Static_assert(sizeof(QcomCamIcpCdmProgramArray) == 0x20U, "CDMProgramArray(1) must be 0x20 B");
_Static_assert(sizeof(QcomCamIpeExtraPassConfigIo) == 0x2B4U, "IpeExtraPassConfigIO must be 0x2B4 B");
_Static_assert(sizeof(QcomCamIpeConfigIoData) == 0x2E10U, "IpeConfigIoData must be 0x2E10 B");
_Static_assert(offsetof(QcomCamIpeConfigIoData, stabilizationMargins) == 0x1980U, "IpeConfigIoData margins");
_Static_assert(offsetof(QcomCamIpeConfigIoData, secureMode) == 0x1988U, "IpeConfigIoData secureMode");
_Static_assert(offsetof(QcomCamIpeConfigIoData, topologyType) == 0x1998U, "IpeConfigIoData topologyType");
_Static_assert(offsetof(QcomCamIpeConfigIoData, scratchBufferOffsetSize) == 0x2C8CU, "IpeConfigIoData scratch");
_Static_assert(sizeof(QcomCamIpeConfigIo) == 0x2E18U, "IpeConfigIo must be 0x2E18 B");
_Static_assert(offsetof(QcomCamIpeConfigIo, userArg) == 0x2E10U, "IpeConfigIo userArg");
_Static_assert(sizeof(QcomCamIpeConfigIoResult) == 0x88U, "IpeConfigIoResult must be 0x88 B");
_Static_assert(sizeof(QcomCamIcaPassParameters) == 0x4CU, "IcaPassParameters must be 0x4C B");
_Static_assert(sizeof(QcomCamGeoIcaParameters) == 0x260U, "GeoIcaParameters must be 0x260 B");
_Static_assert(sizeof(QcomCamIpeFrameSet) == 0x6A8U, "FrameSet must be 0x6A8 B");
_Static_assert(offsetof(QcomCamIpeFrameSet, cdmProgramArrayIca1Addr) == 0x440U, "FrameSet ICA1 CDM offset");
_Static_assert(offsetof(QcomCamIpeFrameSet, icaGeoParameters) == 0x448U, "FrameSet GeoIca offset");
_Static_assert(sizeof(QcomCamIpeExtraPassParams) == 0x118U, "IpeExtraPassParams must be 0x118 B");
_Static_assert(sizeof(QcomCamIpeFrameProcessData) == 0xA100U, "IpeFrameProcessData must be 0xA100 B");
_Static_assert(offsetof(QcomCamIpeFrameProcessData, requestId) == 0x00A8U, "IpeFrameProcessData requestId");
_Static_assert(offsetof(QcomCamIpeFrameProcessData, timestampLo) == 0x00ACU, "IpeFrameProcessData timestamp");
_Static_assert(offsetof(QcomCamIpeFrameProcessData, frameSets) == 0x00BCU, "IpeFrameProcessData frameSets");
_Static_assert(offsetof(QcomCamIpeFrameProcessData, reConfigIoData) == 0x6B40U, "IpeFrameProcessData reConfig");
_Static_assert(offsetof(QcomCamIpeFrameProcessData, extraPassParams) == 0x9958U, "IpeFrameProcessData extra");
_Static_assert(sizeof(QcomCamIpeFrameProcess) == 0xA108U, "IpeFrameProcess must be 0xA108 B");
_Static_assert(offsetof(QcomCamIpeFrameProcess, userArg) == 0xA100U, "IpeFrameProcess userArg");
_Static_assert(sizeof(QcomCamIpeFrameProcessResult) == 0x88U, "IpeFrameProcessResult must be 0x88 B");
_Static_assert(sizeof(QcomCamBpsConfigIoData) == 0x4D8U, "BpsConfigIoData must be 0x4D8 B");
_Static_assert(offsetof(QcomCamBpsConfigIoData, secureMode) == 0x480U, "BpsConfigIoData secureMode");
_Static_assert(sizeof(QcomCamBpsConfigIo) == 0x4E0U, "BpsConfigIo must be 0x4E0 B");
_Static_assert(offsetof(QcomCamBpsConfigIo, userArg) == 0x4D8U, "BpsConfigIo userArg");
_Static_assert(sizeof(QcomCamBpsConfigIoResult) == 0x08U, "BpsConfigIoResult must be 8 B");
_Static_assert(sizeof(QcomCamBpsFrameSet) == 0xC0U, "FrameSetBps must be 0xC0 B");
_Static_assert(sizeof(QcomCamBpsFrameSetCadl) == 0x8CU, "FrameSetCadl must be 0x8C B");
_Static_assert(sizeof(QcomCamBpsFrameProcessData) == 0x1344U, "BpsFrameProcessData must be 0x1344 B");
_Static_assert(offsetof(QcomCamBpsFrameProcessData, timestampLo) == 0x0028U, "BpsFrameProcessData timestamp");
_Static_assert(offsetof(QcomCamBpsFrameProcessData, frameSets) == 0x0034U, "BpsFrameProcessData frameSets");
_Static_assert(offsetof(QcomCamBpsFrameProcessData, reConfigIoData) == 0x0E68U, "BpsFrameProcessData reConfig");
_Static_assert(sizeof(QcomCamBpsFrameProcess) == 0x1350U, "BpsFrameProcess must be 0x1350 B");
_Static_assert(offsetof(QcomCamBpsFrameProcess, userArg) == 0x1348U, "BpsFrameProcess userArg");
_Static_assert(sizeof(QcomCamBpsFrameProcessResult) == 0x08U, "BpsFrameProcessResult must be 8 B");
#endif

/* ============================================================================
 * Platform TZ PIL Hooks, Shared Memory Binding & Driver Runtime Context
 * ============================================================================ */

typedef struct QcomCamIcpPilOps {
    void *ctx;
    /* Load CAMERA_ICP.mbn via TZ PIL PAS (PAS_ID = 0x21) at CB_ICP 0xC0000000 (7 MiB) & release reset */
    int  (*load_and_auth_pil)(void *ctx, uint32_t pas_id, uint64_t fw_iova_base, uint32_t fw_size_bytes);
    /* Shut down TZ PIL PAS (qcom_scm_pas_shutdown(0x21)) */
    int  (*shutdown_pil)(void *ctx, uint32_t pas_id);
    /* Optional suspend/resume (qcom_scm_set_remote_state(state, 0x21): 0=suspend, 1=resume) */
    int  (*set_remote_state)(void *ctx, uint32_t pas_id, uint32_t state);
    /* Optional GDSC HW_CONTROL mode switcher (core_mask: IPE0=0x10000, BPS0=0x1; hw_mode: 1=FAST/HW, 0=NORMAL/SW) */
    int  (*set_gdsc_hw_mode)(void *ctx, uint32_t core_mask, int hw_mode);
    void (*dma_wmb)(void *ctx);
    void (*dma_rmb)(void *ctx);
    /* Optional IRQ-safe spinlock serializing HFI Q0/Q1/Q2 & sessions[] across threads + GIC_SPI 463 ISR */
    uint64_t (*lock_irqsave)(void *ctx);
    void     (*unlock_irqrestore)(void *ctx, uint64_t flags);
} QcomCamIcpPilOps;

typedef struct QcomCamIcpMemMap {
    QcomCamHfiQueueTable *qtbl_va;   /* Mapped VA for 0xC0100000 */
    uint32_t             *q0_cmd_va; /* Mapped VA for 0xC0200000 (QCOM_CAM_HFI_Q0_CMD_DWORDS u32s) */
    uint32_t             *q1_msg_va; /* Mapped VA for 0xC0300000 (QCOM_CAM_HFI_Q1_MSG_DWORDS u32s) */
    uint32_t             *q2_dbg_va; /* Mapped VA for 0xC0400000 (QCOM_CAM_HFI_Q2_DBG_DWORDS u32s) */
    QcomCamHfiSfrHdr     *sfr_va;    /* Mapped VA for 0xC0500000 (8 KiB) */

    uint32_t qtbl_iova;        /* Default: 0xC0100000 */
    uint32_t q0_cmd_iova;      /* Default: 0xC0200000 */
    uint32_t q1_msg_iova;      /* Default: 0xC0300000 */
    uint32_t q2_dbg_iova;      /* Default: 0xC0400000 */
    uint32_t sfr_iova;         /* Default: 0xC0500000 */
    uint32_t secheap_iova;     /* Default: 0xC0000000 */
    uint32_t secheap_size;     /* Default: 0x00100000 */
    uint32_t fw_uncached_iova; /* Default: 0xC0000000 */
    uint32_t fw_uncached_size; /* Default: 0x00700000 */
    uint32_t qdss_iova;        /* Default: 0xC0700000 */
    uint32_t qdss_size;        /* Default: 0x00100000 */
    uint32_t shared_iova;      /* Default: 0xC0800000 */
    uint32_t shared_size;      /* Default: 0x38400000 */
    uint32_t io1_iova;         /* Default: 0xF8C00000 */
    uint32_t io1_size;         /* Default: 0x07300000 */
    uint32_t io2_iova;         /* Default: 0 */
    uint32_t io2_size;         /* Default: 0 */
} QcomCamIcpMemMap;

typedef enum QcomCamIcpSessionState {
    QCOM_CAM_ICP_SESS_FREE       = 0U,
    QCOM_CAM_ICP_SESS_CREATING   = 1U,
    QCOM_CAM_ICP_SESS_READY      = 2U,
    QCOM_CAM_ICP_SESS_CONFIGURED = 3U,
    QCOM_CAM_ICP_SESS_DESTROYING = 4U,
} QcomCamIcpSessionState;

typedef struct QcomCamIcpSession {
    QcomCamIcpSessionState state;
    QcomCamHfiHandleType   handle_type;
    uint32_t               fw_handle;
    uint32_t               scratch_mem_size;
    uint32_t               cdm_buf_size;
    uint32_t               in_flight_frames;
    uint32_t               completed_frames;
    uint32_t               last_error;
    uint32_t               last_req_id;
    uint32_t               last_hang_addr;
    uint32_t               last_hang_size;
    uint64_t               user_cookie;
} QcomCamIcpSession;

typedef struct QcomCamIcpEventCallbacks {
    void *ctx;
    void (*on_sys_init_done)(void *ctx, uint32_t err, const QcomCamHfiSystemSupported *caps);
    void (*on_create_handle_done)(void *ctx, uint32_t session_idx, uint32_t fw_handle, uint32_t err);
    void (*on_config_io_done)(void *ctx, uint32_t session_idx, uint32_t scratch_bytes,
                              uint32_t cdm_bytes, uint32_t err);
    void (*on_frame_done)(void *ctx, uint32_t session_idx, uint64_t frame_cookie,
                          uint32_t err, uint32_t hang_addr, uint32_t hang_size);
    void (*on_destroy_done)(void *ctx, uint32_t session_idx, uint32_t err);
    void (*on_error)(void *ctx, uint32_t session_id, uint32_t event_id,
                     uint32_t data1, uint32_t data2);
} QcomCamIcpEventCallbacks;

typedef struct QcomCamIcpIrqEvent {
    uint32_t ob_irq_status;
    uint32_t packets_processed;
    uint32_t frame_done_count;
    uint32_t create_done_count;
    uint32_t config_done_count;
    uint32_t destroy_done_count;
    uint32_t error_count;
    uint8_t  sys_init_done;
    uint8_t  pc_prep_done;
    uint8_t  ping_ack;
    uint8_t  reset_ack;
    uint8_t  wdog_bark;
    uint8_t  handled;
    uint8_t  pad[2];
} QcomCamIcpIrqEvent;

typedef struct QcomCamIcpDbgRecord {
    uint32_t msg_type;
    uint64_t qtimer_ticks;
    uint64_t qtimer_shifted_17; /* camera.ko cam_icp_mgr_process_dbg_buf >> 17 */
    uint32_t text_len;
    char     text[256];
} QcomCamIcpDbgRecord;

typedef struct QcomCamIcpCtx {
    const QcomCamOps        *ops;
    const QcomCamIcpPilOps  *pil;
    QcomCamIcpMemMap         mem;
    QcomCamIcpEventCallbacks cb;

    uint8_t                  booted;
    uint8_t                  sys_init_done;
    uint8_t                  pc_prep_done;
    uint8_t                  ipe_pc_active;
    uint8_t                  bps_pc_active;
    uint8_t                  wdog_tripped;
    uint8_t                  pad0[2];

    uint32_t                 fw_version;
    uint32_t                 api_version;
    uint32_t                 icp_clk_mhz;
    uint32_t                 last_sys_error;
    uint64_t                 last_pong_cookie;
    uint64_t                 last_reset_cookie;
    uint32_t                 tx_packets;
    uint32_t                 rx_packets;
    uint32_t                 sfr_last_len;
    char                     sfr_last_msg[128];

    QcomCamHfiSystemSupported caps;
    QcomCamIcpSession         sessions[QCOM_CAM_ICP_MAX_SESSIONS];
} QcomCamIcpCtx;

/* ---- Helper conversions for 4-byte-aligned u64 ABI pairs ---- */
static inline void qcom_cam_icp_u64_split(uint64_t v, uint32_t *lo, uint32_t *hi)
{
    *lo = (uint32_t)(v & 0xFFFFFFFFULL);
    *hi = (uint32_t)(v >> 32);
}

static inline uint64_t qcom_cam_icp_u64_join(uint32_t lo, uint32_t hi)
{
    return ((uint64_t)hi << 32) | (uint64_t)lo;
}

/* ---- Setup, Queue Initialization, TZ PIL Boot & Power Handover ---- */
void qcom_cam_icp_mem_map_defaults(QcomCamIcpMemMap *map,
                                   QcomCamHfiQueueTable *qtbl_va,
                                   uint32_t *q0_cmd_va, uint32_t *q1_msg_va,
                                   uint32_t *q2_dbg_va, QcomCamHfiSfrHdr *sfr_va);
int  qcom_cam_icp_init(QcomCamIcpCtx *ctx, const QcomCamOps *ops,
                       const QcomCamIcpPilOps *pil, const QcomCamIcpMemMap *mem,
                       const QcomCamIcpEventCallbacks *cb);
int  qcom_cam_icp_init_queues(QcomCamIcpCtx *ctx);
int  qcom_cam_icp_boot(QcomCamIcpCtx *ctx, QcomCamClkCorner corner);
int  qcom_cam_icp_shutdown(QcomCamIcpCtx *ctx, int send_pc_prep);

/* GDSC HW control handover & CPAS_PWR_CTRL (+0x40 IPE0 / +0x48 BPS0) + HFI_PROPERTY_SYS_IPEBPS_PC (5) */
/* Withdraw the collapse request left by qcom_cam_icp_core_reclaim_from_fw; both cores must be powered. */
void qcom_cam_icp_cancel_core_collapse(const QcomCamOps *ops);
int  qcom_cam_icp_core_handover_to_fw(QcomCamIcpCtx *ctx, uint32_t core_mask, int send_hfi_prop);
int  qcom_cam_icp_core_reclaim_from_fw(QcomCamIcpCtx *ctx, uint32_t core_mask, int send_hfi_prop);

/* ---- Low-Level HFI v2 Circular Ring Transport (Q0 TX / Q1-Q2 RX) ---- */
int  qcom_cam_icp_hfi_write_cmd(QcomCamIcpCtx *ctx, const void *pkt, uint32_t pkt_bytes);
int  qcom_cam_icp_hfi_read_queue(QcomCamIcpCtx *ctx, uint32_t q_idx,
                                 uint32_t *out_words, uint32_t max_words,
                                 uint32_t *out_read_words);
int  qcom_cam_icp_drain_debug_queue(QcomCamIcpCtx *ctx, QcomCamIcpDbgRecord *out_recs,
                                    uint32_t max_recs, uint32_t *out_count);

/* ---- HFI System Commands & Properties ---- */
int  qcom_cam_icp_sys_init(QcomCamIcpCtx *ctx);
int  qcom_cam_icp_sys_ping(QcomCamIcpCtx *ctx, uint64_t client_data);
int  qcom_cam_icp_sys_reset(QcomCamIcpCtx *ctx, uint64_t client_data);
int  qcom_cam_icp_sys_pc_prep(QcomCamIcpCtx *ctx);
int  qcom_cam_icp_set_ubwc_config_ex(QcomCamIcpCtx *ctx,
                                     uint32_t bps_fetch, uint32_t bps_write,
                                     uint32_t ipe_fetch, uint32_t ipe_write);
int  qcom_cam_icp_set_fuxi_lpddr5_ubwc(QcomCamIcpCtx *ctx);
int  qcom_cam_icp_set_ipebps_pc(QcomCamIcpCtx *ctx, int enable, uint32_t core_mask);
int  qcom_cam_icp_set_debug_config(QcomCamIcpCtx *ctx, uint32_t dbg_mask, uint32_t dbg_mode);
int  qcom_cam_icp_set_fw_dump_level(QcomCamIcpCtx *ctx, uint32_t dump_mode);

/* ---- Multi-Session Handle Lifecycle & Frame Processing (IPE_RT / IPE_NRT / BPS) ---- */
int  qcom_cam_icp_create_handle(QcomCamIcpCtx *ctx, QcomCamHfiHandleType handle_type,
                                uint64_t user_cookie, uint32_t *out_session_idx);
int  qcom_cam_icp_config_io(QcomCamIcpCtx *ctx, uint32_t session_idx,
                            uint32_t config_io_iova, uint64_t user_cookie);
int  qcom_cam_icp_submit_frame_indirect(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                        uint32_t frame_proc_iova, uint32_t req_id,
                                        uint64_t frame_cookie);
int  qcom_cam_icp_send_async_direct(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                    QcomCamHfiIpeBpsOpcode opcode,
                                    uint64_t user_arg1, uint64_t user_arg2,
                                    const uint32_t *direct_words, uint32_t word_cnt);
int  qcom_cam_icp_abort_requests(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                 const uint32_t *req_ids, uint32_t req_cnt,
                                 uint64_t user_cookie);
int  qcom_cam_icp_destroy_handle(QcomCamIcpCtx *ctx, uint32_t session_idx, uint64_t user_cookie);
int  qcom_cam_icp_mem_map(QcomCamIcpCtx *ctx, int is_unmap, uint64_t user_arg,
                          const QcomCamHfiMemMapRegion *regions, uint32_t count);

/* ---- GIC_SPI 463 Interrupt Handler & Message Demux ---- */
int  qcom_cam_icp_handle_irq(QcomCamIcpCtx *ctx, QcomCamIcpIrqEvent *ev);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_ICP_HFI_H */
