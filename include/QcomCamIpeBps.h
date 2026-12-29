/*
 * QcomCamIpeBps.h - Qualcomm SM8550 Titan 780 Hardware Post-Processing & Front-End:
 *   - IPE 680 (0x0AC42000): Single-pass ICA411 cooperative OIS+EIS+Rotation+Mirror+LDC
 *     hardware warp (0=35x27 / 1=67x51 even/odd DMI Sel 2/3), ANR14 spatial denoise,
 *     TF22 4-slot TNR ring, LTM20 local tone mapping, ASF35 sharpening (w/ Xiaomi 13
 *     0.45x Wide/Ultra override), CC14/Gamma15/CST12, and simultaneous parallel
 *     Display + Video + App zero-copy Linear NV12 IOSurface outputs from UBWC 4.0 TP10.
 *   - BPS 680 (0x0AC2C000): Offline Bayer RAW10/12/14 -> YUV (50MP/32MP/12MP/10MP ZSL
 *     stills & 4th concurrent camera from IFE_LITE RDI) + embedded BPS CDM BL builder.
 *   - SFE 780 (0x0AC9E000 / 0x0ACA6000): 2-exp / 3-exp staggered HDR & XCFA remosaic
 *     RT-CDM 2.1 command builder (CHANGE_BASE 0x09E000 / 0x0A6000).
 *   - Unified IPE 680 (336 px) / BPS 680 (448 px) pure-C multi-stripe generator matching
 *     libipebpsstriping.so & CAMERA_ICP.elf DWARF binary ABI.
 *
 * 100% pure-integer freestanding C11 (-mgeneral-regs-only, zero float/NEON).
 */
#ifndef QCOM_CAM_IPE_BPS_H
#define QCOM_CAM_IPE_BPS_H

#include "QcomCamCdm.h"
#include "QcomCamCsid.h"
#include "QcomCamFocus.h"
#include "QcomCamIcpHfi.h"
#include "QcomCamSensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Exact QcomQshSensors PR #4 Gyro ABI (24 B, zero-copy castable!)
 * ============================================================================ */
typedef struct QcomCamGyroSample {
    uint64_t timestamp_qtimer; /* Native 19.2 MHz QTimer ticks (same domain as CSID780 SOF!) */
    int32_t  gx_q16;           /* Device ENU angular velocity X in Q16.16 rad/s */
    int32_t  gy_q16;           /* Device ENU angular velocity Y in Q16.16 rad/s */
    int32_t  gz_q16;           /* Device ENU angular velocity Z in Q16.16 rad/s */
    uint32_t status;           /* Bias-calibrated accuracy (0..3) */
} QcomCamGyroSample;

#ifndef __cplusplus
_Static_assert(sizeof(QcomCamGyroSample) == 24U, "QcomCamGyroSample must match QcomQshGyroSample (24 B)");
_Static_assert(offsetof(QcomCamGyroSample, timestamp_qtimer) == 0U, "timestamp_qtimer offset");
_Static_assert(offsetof(QcomCamGyroSample, gx_q16) == 8U,  "gx_q16 offset");
_Static_assert(offsetof(QcomCamGyroSample, gy_q16) == 12U, "gy_q16 offset");
_Static_assert(offsetof(QcomCamGyroSample, gz_q16) == 16U, "gz_q16 offset");
_Static_assert(offsetof(QcomCamGyroSample, status) == 20U, "status offset");
#endif

/* ============================================================================
 * 2. IPE 680 Hardware Module Offsets (relative to IPE0 base 0x0AC42000)
 * ============================================================================ */
#define QCOM_CAM_IPE_ICA1_DMI_CFG          0x004008U
#define QCOM_CAM_IPE_ICA1_LUT_BANK0        0x004058U
#define QCOM_CAM_IPE_ICA1_LUT_BANK1        0x00405CU
#define QCOM_CAM_IPE_ICA1_BASE             0x004060U /* ICA0/ICA1 Main Warp */
#define QCOM_CAM_IPE_ICA2_DMI_CFG          0x004408U
#define QCOM_CAM_IPE_ICA2_LUT_BANK0        0x004458U
#define QCOM_CAM_IPE_ICA2_LUT_BANK1        0x00445CU
#define QCOM_CAM_IPE_ICA2_BASE             0x004460U /* ICA1/ICA2 TNR Ref Warp (+0x400 mirror) */
#define QCOM_CAM_IPE_ICA_STRIDE            0x000400U

/* ICA411 register offsets relative to ICA base (0x4060 or 0x4460) */
#define QCOM_CAM_ICA_OFF_MODULE_CFG        0x0000U /* 0x4060 / 0x4460 */
#define QCOM_CAM_ICA_OFF_MODE              0x001CU /* 0x407C / 0x447C */
#define QCOM_CAM_ICA_OFF_INPUT_FMT         0x0020U /* 0x4080 / 0x4480 */
#define QCOM_CAM_ICA_OFF_OUTPUT_FMT        0x0024U /* 0x4084 / 0x4484 */
#define QCOM_CAM_ICA_OFF_IN_W_M1           0x0028U /* 0x4088 / 0x4488 */
#define QCOM_CAM_ICA_OFF_IN_H_M1           0x002CU /* 0x408C / 0x448C */
#define QCOM_CAM_ICA_OFF_OUT_STRIP_W_M1    0x0030U /* 0x4090 / 0x4490 */
#define QCOM_CAM_ICA_OFF_OUT_STRIP_H_M1    0x0034U /* 0x4094 / 0x4494 */
#define QCOM_CAM_ICA_OFF_Y_INTERP_TYPE     0x0038U /* 0x4098 / 0x4498 */
#define QCOM_CAM_ICA_OFF_VALID_W_M1        0x0064U /* 0x40C4 / 0x44C4 */
#define QCOM_CAM_ICA_OFF_VALID_H_M1        0x0068U /* 0x40C8 / 0x44C8 */
#define QCOM_CAM_ICA_OFF_OUT_STRIP_START_X 0x0090U /* 0x40F0 / 0x44F0 */
#define QCOM_CAM_ICA_OFF_HALF_OUT_W        0x0094U /* 0x40F4 / 0x44F4 */
#define QCOM_CAM_ICA_OFF_HALF_OUT_H        0x0098U /* 0x40F8 / 0x44F8 */
#define QCOM_CAM_ICA_OFF_O2V_SCALE_X       0x009CU /* 0x40FC / 0x44FC */
#define QCOM_CAM_ICA_OFF_O2V_SCALE_Y       0x00A0U /* 0x4100 / 0x4500 */
#define QCOM_CAM_ICA_OFF_O2V_OFF_X         0x00A4U /* 0x4104 / 0x4504 */
#define QCOM_CAM_ICA_OFF_O2V_OFF_Y         0x00A8U /* 0x4108 / 0x4508 */
#define QCOM_CAM_ICA_OFF_CTC_TRANSFORM     0x00ACU /* 0x410C / 0x450C */
#define QCOM_CAM_ICA_OFF_PERSP_GEOM_M      0x00B0U /* 0x4110 / 0x4510 */
#define QCOM_CAM_ICA_OFF_PERSP_GEOM_N      0x00B4U /* 0x4114 / 0x4514 */
#define QCOM_CAM_ICA_OFF_X_TRANS           0x00B8U /* 0x4118 / 0x4518 */
#define QCOM_CAM_ICA_OFF_Y_TRANS           0x00BCU /* 0x411C / 0x451C */
#define QCOM_CAM_ICA_OFF_V2I_INV_SCALE_X   0x00C0U /* 0x4120 / 0x4520 */
#define QCOM_CAM_ICA_OFF_V2I_INV_SCALE_Y   0x00C4U /* 0x4124 / 0x4524 */
#define QCOM_CAM_ICA_OFF_V2I_OFF_X         0x00C8U /* 0x4128 / 0x4528 */
#define QCOM_CAM_ICA_OFF_V2I_OFF_Y         0x00CCU /* 0x412C / 0x452C */
#define QCOM_CAM_ICA_OFF_COORD_PRECISION   0x00D0U /* 0x4130 / 0x4530 */
#define QCOM_CAM_ICA_OFF_GRID_GEOMETRY     0x00D4U /* 0x4134 / 0x4534: 0=35x27, 1=67x51! */
#define QCOM_CAM_ICA_OFF_LMC_CFG           0x00D8U /* 0x4138 / 0x4538 */
#define QCOM_CAM_ICA_OFF_INVALID_TREATMENT 0x00F0U /* 0x4150 / 0x4550 */
#define QCOM_CAM_ICA_OFF_INTERP_LUT        0x0100U /* 0x4160 / 0x4560 (32 regs) */

/* ICA411 Hardware Register Enum (CAMERA_ICP.elf DWARF _GridTransformGeometry DIE 0xbdb9d):
 * CRITICAL: HW enum is 0 = 35x27 (945 pts), 1 = 67x51 (3,417 pts) — NOT userspace NcLib enum! */
#define QCOM_CAM_ICA_GRID_GEOM_35X27       0U
#define QCOM_CAM_ICA_GRID_GEOM_67X51       1U

#define QCOM_CAM_ICA_GRID_35X27_W          35U
#define QCOM_CAM_ICA_GRID_35X27_H          27U
#define QCOM_CAM_ICA_GRID_35X27_PTS        945U   /* 35 * 27 */
#define QCOM_CAM_ICA_GRID_35X27_EVEN_PTS   473U
#define QCOM_CAM_ICA_GRID_35X27_ODD_PTS    472U

#define QCOM_CAM_ICA_GRID_67X51_W          67U
#define QCOM_CAM_ICA_GRID_67X51_H          51U
#define QCOM_CAM_ICA_GRID_67X51_PTS        3417U  /* 67 * 51 */
#define QCOM_CAM_ICA_GRID_67X51_EVEN_PTS   1709U
#define QCOM_CAM_ICA_GRID_67X51_ODD_PTS    1708U
#define QCOM_CAM_ICA_DMI_BANK_WORDS_64     1712U  /* Padded bank size = 0x3580 bytes */
#define QCOM_CAM_ICA_DMI_BANK_BYTES        0x3580U /* 13,696 B per Sel 2 / Sel 3 bank */
#define QCOM_CAM_ICA_DMI_PERSP_BYTES       0x0120U /* 288 B = 9 * 8 u32s in DMI Sel 1 */

#define QCOM_CAM_ICA_DMI_SEL_PERSP         1U
#define QCOM_CAM_ICA_DMI_SEL_GRID_EVEN     2U
#define QCOM_CAM_ICA_DMI_SEL_GRID_ODD      3U

#define QCOM_CAM_ICA_VIRT_W                8192U
#define QCOM_CAM_ICA_VIRT_H                6144U
#define QCOM_CAM_ICA_COORD_PREC_S13_4      4U

/* ICA Input Format HW codes (DIE 0xf473e) */
#define QCOM_CAM_ICA_INFMT_UBWC_TP10       0U
#define QCOM_CAM_ICA_INFMT_UBWC_NV12_4R    1U
#define QCOM_CAM_ICA_INFMT_UBWC_P010_MA    2U
#define QCOM_CAM_ICA_INFMT_UBWC_P010_LA    3U
#define QCOM_CAM_ICA_INFMT_LIN_TP10        4U
#define QCOM_CAM_ICA_INFMT_LIN_PD10        5U
#define QCOM_CAM_ICA_INFMT_LIN_NV12        6U
#define QCOM_CAM_ICA_INFMT_LIN_P010_MA     7U
#define QCOM_CAM_ICA_INFMT_LIN_P010_LA     8U

/* Remaining IPE 680 IQ / Scaler / Bus Write Module Offsets (rel. 0x0AC42000) */
#define QCOM_CAM_IPE_ANR14_DMI             0x004808U
#define QCOM_CAM_IPE_ANR14_BASE            0x004860U
#define QCOM_CAM_IPE_TF22_DMI              0x005808U
#define QCOM_CAM_IPE_TF22_BASE             0x005860U
#define QCOM_CAM_IPE_UPSCALE_Y_BASE        0x008C60U
#define QCOM_CAM_IPE_UPSCALE_C_BASE        0x008C68U
#define QCOM_CAM_IPE_GRA10_BASE            0x008E60U
#define QCOM_CAM_IPE_MNDS_DISP_Y           0x009060U
#define QCOM_CAM_IPE_MNDS_DISP_C           0x009260U
#define QCOM_CAM_IPE_MNDS_VID_Y            0x009860U
#define QCOM_CAM_IPE_MNDS_VID_C            0x009A60U
#define QCOM_CAM_IPE_MNDS_APP_Y            0x00A060U
#define QCOM_CAM_IPE_MNDS_APP_C            0x00A260U
#define QCOM_CAM_IPE_WR_TF_Y               0x00C200U
#define QCOM_CAM_IPE_WR_TF_C               0x00C300U
#define QCOM_CAM_IPE_WR_VID_Y              0x00C700U
#define QCOM_CAM_IPE_WR_VID_C              0x00C800U
#define QCOM_CAM_IPE_WR_DISP_Y             0x00C900U
#define QCOM_CAM_IPE_WR_DISP_C             0x00CA00U
#define QCOM_CAM_IPE_WR_APP_Y              0x00CC00U
#define QCOM_CAM_IPE_WR_APP_C              0x00CD00U
#define QCOM_CAM_IPE_CAC23_BASE            0x010A60U
#define QCOM_CAM_IPE_CST12_0_BASE          0x011060U
#define QCOM_CAM_IPE_CV12_BASE             0x011660U
#define QCOM_CAM_IPE_CS20_BASE             0x011860U
#define QCOM_CAM_IPE_SCE11_BASE            0x011A60U
#define QCOM_CAM_IPE_ASF35_BASE            0x011C60U
#define QCOM_CAM_IPE_GAMMA15_DMI           0x014E08U
#define QCOM_CAM_IPE_GAMMA15_BASE          0x014E60U
#define QCOM_CAM_IPE_GTM13_BASE            0x015060U
#define QCOM_CAM_IPE_LTM20_DMI             0x015508U
#define QCOM_CAM_IPE_LTM20_BASE            0x015560U
#define QCOM_CAM_IPE_CC14_BASE             0x015760U

/* Xiaomi 13 official camxoverridesettings.txt ASF35 SharpnessCompensateRatio (0.45x Wide/Ultra) */
#define QCOM_CAM_FUXI_ASF_RATIO_WIDE_PCT   45U  /* 0.45x on IMX800 Wide */
#define QCOM_CAM_FUXI_ASF_RATIO_ULTRA_PCT  45U  /* 0.45x on OV13B10 Ultra */
#define QCOM_CAM_FUXI_ASF_RATIO_TELE_PCT   100U /* 1.00x on S5K3K1 Tele */
#define QCOM_CAM_FUXI_ASF_RATIO_FRONT_PCT  100U /* 1.00x on OV32C Front */

/* IPE 680 TF22 TNR 4-slot reference ring (concurrent IFE write + IPE read + prev ref + next ref) */
#define QCOM_CAM_IPE_TNR_RING_SLOTS        4U

/* ============================================================================
 * 3. BPS 680 Hardware Module Offsets (relative to BPS base 0x0AC2C000)
 * ============================================================================ */
#define QCOM_CAM_BPS_RD0_BASE              0x000A50U
#define QCOM_CAM_BPS_WR_FULL_Y             0x001000U
#define QCOM_CAM_BPS_WR_FULL_C             0x001100U
#define QCOM_CAM_BPS_WR_DS4                0x001400U
#define QCOM_CAM_BPS_WR_STATS_BG           0x001500U
#define QCOM_CAM_BPS_WR_STATS_BHIST        0x001600U
#define QCOM_CAM_BPS_CH_GAINS_BASE         0x002E60U
#define QCOM_CAM_BPS_PDPC_BASE             0x003060U
#define QCOM_CAM_BPS_LSC42_DMI             0x003608U
#define QCOM_CAM_BPS_LSC42_BASE            0x003660U
#define QCOM_CAM_BPS_WB21_BASE             0x003860U
#define QCOM_CAM_BPS_GIC31_BASE            0x003A60U
#define QCOM_CAM_BPS_ABF41_BASE            0x003C60U
#define QCOM_CAM_BPS_BLS12_BASE            0x003E60U
#define QCOM_CAM_BPS_DEMOSAIC36_BASE       0x004960U
#define QCOM_CAM_BPS_CC14_BASE             0x004B60U
#define QCOM_CAM_BPS_GTM13_BASE            0x004D60U
#define QCOM_CAM_BPS_GLUT_DMI              0x005208U
#define QCOM_CAM_BPS_GLUT_BASE             0x005260U
#define QCOM_CAM_BPS_CST12_BASE            0x005460U
#define QCOM_CAM_BPS_BG_STATS_BASE         0x007460U
#define QCOM_CAM_BPS_BHIST17_BASE          0x007660U

/* ============================================================================
 * 4. SFE 780 Hardware Module Offsets (relative to SFE0 0x0AC9E000 / SFE1 0x0ACA6000)
 * ============================================================================ */
#define QCOM_CAM_SFE_BUS_RD_TOP            0x000400U
#define QCOM_CAM_SFE_BUS_RM0               0x000450U /* Exposure 0 (Long / Main) */
#define QCOM_CAM_SFE_BUS_RM1               0x0004F0U /* Exposure 1 (Short) */
#define QCOM_CAM_SFE_BUS_RM2               0x000590U /* Exposure 2 (Medium) */
#define QCOM_CAM_SFE_BUS_WR_TOP            0x000800U
#define QCOM_CAM_SFE_XCFADEMUX_DMI         0x003008U
#define QCOM_CAM_SFE_XCFADEMUX_BASE        0x003058U
#define QCOM_CAM_SFE_XCFACHAINGAIN_BASE    0x004860U
#define QCOM_CAM_SFE_XCFAPDPC_DMI          0x005408U
#define QCOM_CAM_SFE_XCFAPDPC_BASE         0x005460U
#define QCOM_CAM_SFE_HDR511_DMI            0x005808U /* Sel 1..4 HDR511, Sel 5..25 Remosaic */
#define QCOM_CAM_SFE_HDR511_BASE           0x005860U /* Muxed w/ SFEXCFARemosaicBin201 */
#define QCOM_CAM_SFE_CROP0_BASE            0x005C60U
#define QCOM_CAM_SFE_CROP1_BASE            0x006060U
#define QCOM_CAM_SFE_RS2_BASE              0x006260U /* Short exposure RS16 */
#define QCOM_CAM_SFE_RS1_BASE              0x006460U /* Medium exposure RS16 */
#define QCOM_CAM_SFE_RS0_BASE              0x006660U /* Long exposure RS16 */
#define QCOM_CAM_SFE_CROP2_BASE            0x006E60U

typedef enum QcomCamSfeMode {
    QCOM_CAM_SFE_MODE_XCFA_REMOSAIC = 0U, /* Quad-Bayer 2x2 remosaic (IMX800 50MP/8K, OV32C 32MP) */
    QCOM_CAM_SFE_MODE_SHDR_1EXP     = 1U, /* 1-exposure inline sHDR */
    QCOM_CAM_SFE_MODE_SHDR_2EXP     = 2U, /* 2-exposure sHDR (IMX800 M08/M09) */
    QCOM_CAM_SFE_MODE_SHDR_3EXP     = 3U, /* 3-exposure sHDR (IMX800 M10/M11) */
    QCOM_CAM_SFE_MODE_BAYER_OFFLINE = 4U, /* Offline SFE fetch via RM0..2 */
    QCOM_CAM_SFE_MODE_BAYER_FS      = 5U, /* Frame-sync Bayer */
} QcomCamSfeMode;

/* ============================================================================
 * 5. Exact Titan 780 Striping Line-Buffer Constraints & DWARF Blob Structs
 * ============================================================================ */
#define QCOM_CAM_TITAN780_CHIP_ID          0x00070800U
#define QCOM_CAM_IPE680_LINE_BUF_PX        336U /* CAMERA_ICP.elf ipeCoreInfo780v1 @ 0xE9950 */
#define QCOM_CAM_BPS680_LINE_BUF_PX        448U /* CAMERA_ICP.elf bpsCoreInfo780v1 @ 0xE9920 */
#define QCOM_CAM_IPE680_OVERLAP_FULL_PX    48U  /* Interior halo/side -> max 240 px net */
#define QCOM_CAM_IPE680_OVERLAP_LIGHT_PX   32U  /* Lightweight halo/side -> max 272 px net */
#define QCOM_CAM_BPS680_OVERLAP_PX         32U  /* Interior halo/side -> max 384 px net */
#define QCOM_CAM_IPE680_MAX_STRIPES        64U
#define QCOM_CAM_BPS680_MAX_STRIPES        48U

/* Authentic IPE 680 Striping Coordinate Indices (CAMERA_ICP.elf DIE 0x0cb6be,
 * enum _IpeStripingLibraryOutputStripeCoordinates, ipestripingmanagerwrapper.h:200). */
#define QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH  0U
#define QCOM_CAM_IPE_STRIPE_PORT_REF_FETCH   1U
#define QCOM_CAM_IPE_STRIPE_PORT_FIRST_WRITE 20U
#define QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT    20U /* 0x14 = IPE_DISP_OUT */
#define QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT   21U /* 0x15 = IPE_VIDEO_OUT */
#define QCOM_CAM_IPE_STRIPE_PORT_TF_DS4_OUT  22U /* 0x16 = IPE_TF_DS_4_OUT */
#define QCOM_CAM_IPE_STRIPE_PORT_TF_FULL_Y   23U /* 0x17 = IPE_TF_FULL_OUT_Y */
#define QCOM_CAM_IPE_STRIPE_PORT_TF_FULL_C   24U /* 0x18 = IPE_TF_FULL_OUT_C */
#define QCOM_CAM_IPE_STRIPE_PORT_APP_OUT     30U /* 0x1E = IPE_APP_OUT */
#define QCOM_CAM_IPE_STRIPE_PORT_COUNT       42U

/* Authentic IPE 680 MNDS Instance Indices (CAMERA_ICP.elf .data mndsInstMapping_52 @ 0x0ebb30 = {1..6},
 * instBaseAddrs_Mnds_55 @ 0x0ea750 = {0x9060, 0x9260, 0x9860, 0x9a60, 0xa060, 0xa260}; [0] is unused!).
 * Confirmed against _WrClientId (VID=5/6, DISP=7/8, APP=10/11), PPS_OUT_VIDEO=0/DISP=1,
 * crcInst2CropperMapping_50 + instBaseAddrs_Crc_50 (crop 6/7=0x9460/0x9660, 8/9=0x9c60/0x9e60, 10/11=0xa460/0xa660),
 * and live golden PKT#2 p2 (DISP=1920x1440 at mnds[3,4]/crop[8,9], VIDEO=320x240 at mnds[1,2]/crop[6,7]). */
#define QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y        1U  /* 0x9060 Video Luma (crop 6 = 0x9460) */
#define QCOM_CAM_IPE_MNDS_IDX_VIDEO_C        2U  /* 0x9260 Video Chroma (crop 7 = 0x9660) */
#define QCOM_CAM_IPE_MNDS_IDX_DISP_Y         3U  /* 0x9860 Display Luma (crop 8 = 0x9c60) */
#define QCOM_CAM_IPE_MNDS_IDX_DISP_C         4U  /* 0x9a60 Display Chroma (crop 9 = 0x9e60) */
#define QCOM_CAM_IPE_MNDS_IDX_APP_Y          5U  /* 0xa060 App Luma (crop 10 = 0xa460) */
#define QCOM_CAM_IPE_MNDS_IDX_APP_C          6U  /* 0xa260 App Chroma (crop 11 = 0xa660) */

/* Authentic BPS 680 Striping Coordinate Indices (CAMERA_ICP.elf DIE 0x039955). */
#define QCOM_CAM_BPS_STRIPE_PORT_MAIN_FETCH  0U
#define QCOM_CAM_BPS_STRIPE_PORT_COUNT       7U

/* DIE 0x27246 + _CRCv10SLibParams: 0x0C (12 bytes) */
typedef struct QcomCamStripingCrc1d {
    int32_t enable;       /* +0x00 */
    int16_t firstOut;     /* +0x04 */
    int16_t lastOut;      /* +0x06 */
    int16_t firstLineOut; /* +0x08 */
    int16_t lastLineOut;  /* +0x0A */
} QcomCamStripingCrc1d;

/* DIE 0x2734a + _MNDSv21SLibParams: 0x30 (48 bytes) */
typedef struct QcomCamStripingMnds1d {
    QcomCamStripingCrc1d cropParams;         /* +0x00 (0x0C B) */
    int32_t              phase_init;         /* +0x0C */
    uint32_t             phase_step;         /* +0x10 */
    uint16_t             en;                 /* +0x14 */
    uint16_t             input_l;            /* +0x16 */
    uint16_t             output_l;           /* +0x18 */
    uint16_t             pixel_offset;       /* +0x1A */
    uint16_t             interp_reso;        /* +0x1C */
    uint16_t             rounding_option_v;  /* +0x1E */
    uint16_t             rounding_option_h;  /* +0x20 */
    uint16_t             pad0;               /* +0x22 */
    int32_t              drop_first_output;  /* +0x24 */
    uint16_t             dummy_pad;          /* +0x28 */
    uint16_t             early_termination_h;/* +0x2A */
    uint16_t             overlap;            /* +0x2C */
    uint16_t             pad1;               /* +0x2E */
} QcomCamStripingMnds1d;

/* DIE 0x28a64: 0x584 (1,412 bytes) */
typedef struct QcomCamIpeStripingOutPass {
    uint8_t               module1d[0x1DC];       /* +0x000 */
    uint8_t               zoomWindow[0x20];      /* +0x1DC (30B + 2B align) */
    uint8_t               anrPassParams[0x18];   /* +0x1FC */
    uint8_t               tfPassParams[0x18];    /* +0x214 */
    uint16_t              lineRange[42][2];      /* +0x22C (DIE 0x29afe: [port][0]=firstLine, [port][1]=lastLine) */
    int16_t               LTMDCEnable;           /* +0x2D4 */
    int16_t               LTMIPEnable;           /* +0x2D6 */
    uint32_t              hdrMode;               /* +0x2D8 */
    uint32_t              hdrSelect[3];          /* +0x2DC */
    uint16_t              isExposureOn[3];       /* +0x2E8 */
    uint16_t              padHdr;                /* +0x2EE */
    QcomCamStripingCrc1d  cropPass[22];          /* +0x2F0 (0x108 B) */
    QcomCamStripingMnds1d mndsPass[8];           /* +0x3F8 (0x180 B) */
    uint32_t              formatsArrayOffset;    /* +0x578 */
    uint16_t              numStripes;            /* +0x57C */
    int16_t               right_stripe_count;    /* +0x57E */
    uint32_t              stripesArrayOffset;    /* +0x580 */
} QcomCamIpeStripingOutPass;

/* DIE 0x28a13: 0x26A0 (9,888 bytes) */
typedef struct QcomCamIpeStripingOutFrame {
    uint32_t                  numPassesUsed; /* +0x0000 */
    QcomCamIpeStripingOutPass passes[7];     /* +0x0004 */
} QcomCamIpeStripingOutFrame;

/* DIE 0x288bd: 0x3264 (12,900 bytes), followed immediately by QcomCamIpeStripingOutStripe[] */
typedef struct QcomCamIpeStripingOutMultiFrame {
    uint8_t                    recalculate;                 /* +0x0000 */
    uint8_t                    pad0;                        /* +0x0001 */
    int16_t                    formats[26];                 /* +0x0002 */
    uint16_t                   numStripesUsed;              /* +0x0036 */
    uint16_t                   numStripesMax;               /* +0x0038 */
    uint16_t                   pad1;                        /* +0x003A */
    uint32_t                   totalSize;                   /* +0x003C */
    QcomCamIpeStripingOutFrame frame;                       /* +0x0040 (0x26A0 B) */
    uint8_t                    metaData[0x8C4];             /* +0x26E0 */
    uint8_t                    ispConfig[0x2A8];            /* +0x2FA4 */
    uint32_t                   stripingOutMultiFrameOffset; /* +0x324C */
    uint32_t                   stripingOutSize;             /* +0x3250 */
    uint32_t                   stripingOutOffset[4];        /* +0x3254 */
} QcomCamIpeStripingOutMultiFrame;

/* DIE 0x8064e: 0x8F8 (2,296 bytes) */
typedef struct QcomCamIpeStripingOutStripe {
    uint16_t              pixelRange[42][2];   /* +0x000 (DIE 0x801a8: [port][0]=firstPixel, [port][1]=lastPixel) */
    uint8_t               stripe[2][2];        /* +0x0A8 (left/right edge flags) */
    uint8_t               module1d[0x1DC];     /* +0x0AC */
    uint8_t               anrStripeParams[0x4C]; /* +0x288 */
    uint8_t               tf[0x8C];            /* +0x2D4 */
    uint8_t               lenr[0x40];          /* +0x360 */
    uint32_t              gra;                 /* +0x3A0 */
    uint8_t               asf[0x20];           /* +0x3A4 */
    uint8_t               hnr[0x20];           /* +0x3C4 */
    uint8_t               midModules[0x14C];   /* +0x3E4..0x52F */
    uint32_t              qosIPEcounter;       /* +0x530 */
    uint32_t              ltmDsFrc;            /* +0x534 */
    uint16_t              tfWorkWindowInStart; /* +0x538 */
    uint16_t              padTf;               /* +0x53A */
    QcomCamStripingCrc1d  cropStripe[22];      /* +0x53C (0x108 B) */
    QcomCamStripingMnds1d mndsStripe[8];       /* +0x644 (0x180 B) */
    uint8_t               tailMid[0xAC];       /* +0x7C4..0x86F */
    uint32_t              ltm_rgb_in_width;    /* +0x870 */
    uint32_t              mfhdr_ltm_rgb_in_width; /* +0x874 */
    uint8_t               tailEnd[0x80];       /* +0x878..0x8F7 */
} QcomCamIpeStripingOutStripe;

/* DIE 0x26f68: 0x1BC (444 bytes) */
typedef struct QcomCamBpsStripingOutPass {
    uint16_t              lineRange[7][2];             /* +0x000 (DIE 0x2707e: [port][0]=firstLine, [port][1]=lastLine) */
    uint8_t               module1d[0x10];              /* +0x01C (14B + 2B align) */
    QcomCamStripingCrc1d  cropPass[16];                /* +0x02C (0xC0 B) */
    QcomCamStripingMnds1d mndsPass[3];                 /* +0x0EC (0x90 B) */
    uint8_t               bgStatsWriteEnginePass[0x10];/* +0x17C */
    uint32_t              isCadl;                      /* +0x18C */
    uint16_t              numStripes;                  /* +0x190 */
    uint16_t              padS;                        /* +0x192 */
    uint32_t              stripesArrayOffset;          /* +0x194 */
    uint8_t               bayerDS4SLibParams[0x24];    /* +0x198 */
} QcomCamBpsStripingOutPass;

/* DIE 0x26f1a: 0x115C (4,444 bytes) */
typedef struct QcomCamBpsStripingOutFrame {
    uint32_t                  numPassesUsed; /* +0x0000 */
    QcomCamBpsStripingOutPass passes[10];    /* +0x0004 */
} QcomCamBpsStripingOutFrame;

/* DIE 0x26e5a: 0x1280 (4,736 bytes), followed immediately by QcomCamBpsStripingOutStripe[] */
typedef struct QcomCamBpsStripingOutMultiFrame {
    uint16_t                   numStripesUsed; /* +0x0000 */
    uint16_t                   numStripesMax;  /* +0x0002 */
    QcomCamBpsStripingOutFrame frame;          /* +0x0004 (0x115C B) */
    uint8_t                    metaData[0x11C];/* +0x1160 */
    uint8_t                    recalculate;    /* +0x127C */
    uint8_t                    padEnd[3];      /* +0x127D */
} QcomCamBpsStripingOutMultiFrame;

/* DIE 0x38290: 0x350 (848 bytes) */
typedef struct QcomCamBpsStripingOutStripe {
    uint16_t              pixelRange[7][2];    /* +0x000 (DIE 0x384d1: [port][0]=firstPixel, [port][1]=lastPixel) */
    uint8_t               stripe[2];           /* +0x01C */
    uint8_t               module1d[0x0E];      /* +0x01E */
    QcomCamStripingCrc1d  cropStripe[16];      /* +0x02C (0xC0 B) */
    QcomCamStripingMnds1d mndsStripe[3];       /* +0x0EC (0x90 B) */
    uint8_t               pedestal[0x14];      /* +0x17C */
    uint8_t               rolloff[0x20];       /* +0x190 */
    uint8_t               midModules[0x138];   /* +0x1B0..0x2E7 */
    uint32_t              qosBPScounter;       /* +0x2E8 */
    uint8_t               tailEnd[0x64];       /* +0x2EC..0x34F */
} QcomCamBpsStripingOutStripe;

/* DWARF-sized IQ Settings blobs (DIE 0xbcf46 = 0x18DC B, DIE 0x3daf1 = 0x4FC B) */
#define QCOM_CAM_IPE_IQ_SETTINGS_BYTES     0x18DCU
#define QCOM_CAM_BPS_IQ_SETTINGS_BYTES     0x04FCU

typedef struct QcomCamIpeIqSettingsBlob {
    uint32_t words[QCOM_CAM_IPE_IQ_SETTINGS_BYTES / 4U];
} QcomCamIpeIqSettingsBlob;

typedef struct QcomCamBpsIqSettingsBlob {
    uint32_t words[QCOM_CAM_BPS_IQ_SETTINGS_BYTES / 4U];
} QcomCamBpsIqSettingsBlob;

#ifndef __cplusplus
_Static_assert(sizeof(QcomCamStripingCrc1d) == 0x0CU, "CRCv10SLibParams must be 12 B");
_Static_assert(sizeof(QcomCamStripingMnds1d) == 0x30U, "MNDSv21SLibParams must be 48 B");
_Static_assert(offsetof(QcomCamStripingMnds1d, drop_first_output) == 0x24U, "MNDS drop_first_output offset");
_Static_assert(sizeof(QcomCamIpeStripingOutPass) == 0x584U, "IpeStripingLibOutPass must be 0x584 B");
_Static_assert(offsetof(QcomCamIpeStripingOutPass, lineRange) == 0x22CU, "IpePass lineRange");
_Static_assert(offsetof(QcomCamIpeStripingOutPass, numStripes) == 0x57CU, "IpePass numStripes");
_Static_assert(offsetof(QcomCamIpeStripingOutPass, stripesArrayOffset) == 0x580U, "IpePass stripesOff");
_Static_assert(sizeof(QcomCamIpeStripingOutFrame) == 0x26A0U, "IpeStripingLibOutFrame must be 0x26A0 B");
_Static_assert(sizeof(QcomCamIpeStripingOutMultiFrame) == 0x3264U, "IpeStripingLibOutMultiFrame must be 0x3264 B");
_Static_assert(offsetof(QcomCamIpeStripingOutMultiFrame, frame) == 0x40U, "IpeMultiFrame frame offset");
_Static_assert(sizeof(QcomCamIpeStripingOutStripe) == 0x8F8U, "IpeStripingLibOutStripe must be 0x8F8 B");
_Static_assert(offsetof(QcomCamIpeStripingOutStripe, cropStripe) == 0x53CU, "IpeStripe cropStripe");
_Static_assert(offsetof(QcomCamIpeStripingOutStripe, mndsStripe) == 0x644U, "IpeStripe mndsStripe");
_Static_assert(sizeof(QcomCamBpsStripingOutPass) == 0x1BCU, "BpsStripingLibOutPass must be 0x1BC B");
_Static_assert(offsetof(QcomCamBpsStripingOutPass, numStripes) == 0x190U, "BpsPass numStripes");
_Static_assert(offsetof(QcomCamBpsStripingOutPass, stripesArrayOffset) == 0x194U, "BpsPass stripesOff");
_Static_assert(sizeof(QcomCamBpsStripingOutFrame) == 0x115CU, "BpsStripingLibOutFrame must be 0x115C B");
_Static_assert(sizeof(QcomCamBpsStripingOutMultiFrame) == 0x1280U, "BpsStripingLibOutMultiFrame must be 0x1280 B");
_Static_assert(sizeof(QcomCamBpsStripingOutStripe) == 0x350U, "BpsStripingLibOutStripe must be 0x350 B");
_Static_assert(sizeof(QcomCamIpeIqSettingsBlob) == 0x18DCU, "IpeIQSettings must be 0x18DC B");
_Static_assert(sizeof(QcomCamBpsIqSettingsBlob) == 0x04FCU, "BpsIQSettings must be 0x4FC B");
#endif

/* ============================================================================
 * 6. Cooperative OIS + EIS + ICA411 Pure-Integer Warp Structures
 * ============================================================================ */

typedef struct QcomCamIcaWarpCfg {
    uint16_t in_w;            /* Input buffer width (e.g., 4384) */
    uint16_t in_h;            /* Input buffer height (e.g., 2464) */
    uint16_t out_w;           /* Stabilized output width */
    uint16_t out_h;           /* Stabilized output height */
    uint16_t roll_deg;        /* 0, 90, 180, or 270 (sensor mounting roll) */
    uint8_t  h_mirror;        /* 1 = Front OV32C horizontal mirror, 0 = Rear */
    uint8_t  grid_geometry;   /* HW enum 0x4134: 0 = 35x27 (945 pts), 1 = 67x51 (3417 pts) */
    uint32_t f_vpx_q16;       /* Focal length in virtual px (f_px * 8192 / in_w), Q16 */
    uint32_t inv_f_vpx_q24;   /* Reciprocal (1 / f_vpx) in Q24 */
    uint32_t fy_vpx_q16;      /* Vertical focal length in virtual px, Q16; 0 = f_vpx_q16 (4:3 input) */
    uint32_t eis_scale_q16;   /* Crop zoom factor: (1 - margin) in Q16 (65536 = 1.0x) */
    uint32_t crop_x_q16;      /* Used part of the output frame width and height, Q16; 0 = all. Keeps the */
    uint32_t crop_y_q16;      /* scale equal in both directions when input and output differ in shape */
    int32_t  ldc_k1_q20;      /* Brown-Conrady radial k1 (Q20) */
    int32_t  ldc_k2_q20;      /* Brown-Conrady radial k2 (Q20) */
    int32_t  ldc_p1_q20;      /* Brown-Conrady tangential p1 (Q20) */
    int32_t  ldc_p2_q20;      /* Brown-Conrady tangential p2 (Q20) */
} QcomCamIcaWarpCfg;

typedef struct QcomCamIcaRowPose {
    int32_t r_q15[9];         /* 3x3 rotation matrix R_corr(row) in Q15 (32768 = 1.0) */
    int32_t ois_du_vpx_q4;    /* OIS Hall optical shift X in virtual px S13.4 of the image */
    int32_t ois_dv_vpx_q4;    /* OIS Hall optical shift Y in virtual px S13.4 of the image */
} QcomCamIcaRowPose;

typedef struct QcomCamEisQueryWindow {
    uint64_t gyro_start_ns;
    uint64_t gyro_end_ns;
    uint64_t ois_start_ns;
    uint64_t ois_end_ns;
} QcomCamEisQueryWindow;

/* Pure-integer Q30 quaternion [w, x, y, z] (1<<30 = 1.0) */
typedef struct QcomCamQuatQ30 {
    int32_t w;
    int32_t x;
    int32_t y;
    int32_t z;
} QcomCamQuatQ30;

#define QCOM_CAM_EIS_HIST 64U /* 160 ms of 400 Hz samples */

typedef struct QcomCamEisState {
    QcomCamSensorId sensor_id;
    uint8_t         initialized;
    uint8_t         ois_coop_enabled;    /* 1 on IMX800 Wide & S5K3K1 Tele */
    uint8_t         pad[2];
    uint32_t        smooth_alpha_q16;    /* Virtual gimbal low-pass alpha (Q16, e.g. 6554 = 0.10) */
    uint64_t        ois_disable_exp_ns;  /* Freeze OIS subtraction above long low-light shutter */
    uint64_t        last_gyro_ts_ns;
    int32_t         last_w_q16[3];       /* Camera-frame rate of the latest sample (rad/s) */
    uint32_t        hist_cnt;            /* Integrated samples, oldest first */
    uint64_t        hist_ts[QCOM_CAM_EIS_HIST];
    QcomCamQuatQ30  hist_q[QCOM_CAM_EIS_HIST];
    int32_t         hist_w_q16[QCOM_CAM_EIS_HIST][3]; /* Device-frame rate */
    QcomCamQuatQ30  q_curr;              /* Camera-to-world orientation at the latest gyro sample */
    QcomCamQuatQ30  q_smooth;            /* Low-pass virtual-gimbal target orientation */
} QcomCamEisState;

typedef struct QcomCamEisFrameInput {
    uint64_t                    sof_qtimer_ticks; /* CSID 780 19.2 MHz QTimer SOF latch */
    uint64_t                    exposure_ns;      /* Realized sensor exposure duration (ns) */
    uint32_t                    line_time_ns;     /* Mode line time = LLP * 1e9 / op_pclk (ns) */
    uint16_t                    mount_roll_deg;   /* Sensor mounting roll, maps the gyro axes to the sensor */
    uint16_t                    pad0;
    const QcomCamGyroSample    *gyro_samples;     /* 400 Hz QcomQshSensors QTimer gyro window */
    uint32_t                    gyro_count;
    const QcomCamOisHallSample *ois_samples;      /* 509.89 Hz BU24721/BU24618 Hall FIFO window */
    uint32_t                    ois_count;
} QcomCamEisFrameInput;

/* ============================================================================
 * 7. IPE 680 Pipeline Config, IQ, TNR Ring, Multi-Output & Striping Descriptors
 * ============================================================================ */

typedef enum QcomCamColorStd {
    QCOM_CAM_CST_BT601_FULL  = 0U, /* 420f Legacy JPEG/SD */
    QCOM_CAM_CST_BT601_VIDEO = 1U, /* 420v */
    QCOM_CAM_CST_BT709_FULL  = 2U, /* 420f iOS Preview + Display P3 */
    QCOM_CAM_CST_BT709_VIDEO = 3U, /* 420v iOS Video / QcomIris */
    QCOM_CAM_CST_BT2020_VID  = 4U, /* P010 / 420v HDR10/HLG */
} QcomCamColorStd;

typedef struct QcomCamIpeOutPortCfg {
    uint8_t  enabled;
    uint8_t  full_range;    /* 1 = 420f [0..255], 0 = 420v Y[16..235] UV[16..240] */
    uint8_t  pad[2];
    uint32_t format;        /* QcomCamIcpImageFormat (20=LINEAR_NV12, 19=LINEAR_P010, 15=UBWC_NV12) */
    uint32_t width;
    uint32_t height;
    uint32_t y_stride;      /* 64 B (Display) or 128 B (Video/QcomIris) aligned */
    uint32_t y_scanline;
    uint32_t uv_stride;
    uint32_t uv_scanline;
    uint64_t y_iova;        /* Plane 0 (Y), 256-byte aligned: the frame buffers carry address >> 8 */
    uint64_t uv_iova;       /* Plane 1 (UV) */
} QcomCamIpeOutPortCfg;

typedef struct QcomCamIpeUbwcInCfg {
    uint32_t format;        /* Default: QCOM_CAM_ICP_FMT_UBWC_TP_10 (14) */
    uint32_t width;
    uint32_t height;
    uint32_t y_stride;
    uint32_t y_scanline;
    uint32_t uv_stride;
    uint32_t uv_scanline;
    uint32_t y_meta_stride;
    uint32_t y_meta_scanline;
    uint32_t uv_meta_stride;
    uint32_t uv_meta_scanline;
    uint32_t y_data_iova;
    uint32_t uv_data_iova;
    uint32_t y_meta_iova;
    uint32_t uv_meta_iova;
} QcomCamIpeUbwcInCfg;

/* 4-slot TF22 Temporal Noise Reduction (TNR) Reference Ring */
typedef struct QcomCamIpeTnrRing {
    QcomCamIcpFrameBuffers slots[QCOM_CAM_IPE_TNR_RING_SLOTS];
    uint32_t               write_idx;   /* Next output ref slot (10..13) */
    uint32_t               valid_count; /* 0 on frame 0 -> invalidMctfpImage = 1! */
} QcomCamIpeTnrRing;

typedef struct QcomCamIpeIqParams {
    QcomCamSensorId sensor_id;
    QcomCamColorStd color_std;
    uint32_t        analog_gain_q8;  /* Q8 gain (256 = 1.0x) */
    uint32_t        lux_idx;         /* Chromatix Lux Index (0..1000; >460 disables LTM20) */
    uint8_t         anr_enable;
    uint8_t         tf_enable;
    uint8_t         tf_invalid_ref;  /* 1 on first frame / scene cut */
    uint8_t         ltm_enable;
    uint8_t         asf_enable;
    uint8_t         ica_enable;
    uint8_t         ica_rotation_en; /* 1 when roll_deg == 90 or 270 */
    uint8_t         ica_grid_geom;   /* HW enum 0=35x27, 1=67x51 */
    uint8_t         linear;          /* Still frame for a client that does colour and tone itself: no 2D LUT, CS, SCE */
    uint16_t        asf_raw_l1_gain_q8; /* Raw Chromatix L1 gain before 0.45x Wide/Ultra override */
    uint16_t        asf_coring_thr;
    int16_t         asf_clamp_pos;
    int16_t         asf_clamp_neg;
    int16_t         ccm_rgb_q10[9];  /* 3x3 RGB CCM in Q10 (auto-permuted to GBR + dynamic Q_FACTOR!) */
    const uint16_t *ltm_stats_16x12; /* Optional 192-cell IFE 780 LTM_STATS (WM[26]) input */
} QcomCamIpeIqParams;

typedef struct QcomCamIpeCompiledIq {
    /* Compiled ANR14 */
    uint16_t anr_y_thr;
    uint16_t anr_c_thr;
    uint16_t anr_y_bil;
    uint16_t anr_c_bil;
    uint16_t anr_pyr_edge[4];
    /* Compiled TF22 */
    uint16_t tf_blend_y_max;
    uint16_t tf_blend_y_min;
    uint8_t  tf_lightweight;
    uint8_t  tf_invalid_ref;
    /* Compiled LTM20 */
    uint16_t ltm_master_q8;
    uint16_t ltm_dark_boost_q8;
    uint16_t ltm_bright_sup_q8;
    uint16_t ltm_shift_scale_q8;
    uint32_t ltm_la_curve[64];
    /* Compiled ASF35 (with Xiaomi 13 0.45x Wide/Ultra override!) */
    uint16_t asf_comp_pct;        /* 45 for Wide/Ultra, 100 for Tele/Front */
    uint16_t asf_eff_l1_gain_q10; /* Clamped [0, 1023] per camera.qcom.so 0x100b7e0 */
    uint16_t asf_ratio_q4;        /* Clamped [0, 16] per camera.qcom.so 0x100b7d4 */
    /* Compiled CC14 (GBR order + dynamic Q_FACTOR) */
    uint32_t cc14_q_factor;       /* 0..3 (OV32C selects 2 = Q9!) */
    uint32_t cc14_regs[5];
} QcomCamIpeCompiledIq;

typedef struct QcomCamIpeDsInCfg {
    uint32_t width;     /* e.g. w/4 for DS4, w/16 for DS16 */
    uint32_t height;    /* e.g. h/4 for DS4, h/16 for DS16 */
    uint32_t stride;    /* byte stride (PD_10 2x2 packed 64-bit) */
    uint32_t scanline;  /* bufferHeight in PD_10 packed rows */
    uint32_t iova;      /* 256-byte aligned IOVA */
} QcomCamIpeDsInCfg;

typedef struct QcomCamIpeMultiOutCfg {
    QcomCamIpeUbwcInCfg  input_full;     /* Primary UBWC 4.0 TP10 input (slot 0) */
    QcomCamIpeDsInCfg    input_ds4;      /* Official 3-pass DS4 PD_10 input (slot 1) */
    QcomCamIpeDsInCfg    input_ds16;     /* Official 3-pass DS16 PD_10 input (slot 2) */
    QcomCamIpeOutPortCfg disp_out;       /* Slot 8: Viewfinder Linear NV12 IOSurface */
    QcomCamIpeOutPortCfg video_out;      /* Slot 9: Video/QcomIris Linear NV12/P010 IOSurface */
    QcomCamIpeOutPortCfg app_out;        /* Slot 51: FD/CV Linear NV12 */
    uint32_t             scratch_iova;   /* Slot 16 */
    uint32_t             scratch_bytes;
    uint32_t             ltm_stats_iova; /* Slot 60 (optional) */
    uint32_t             ltm_stats_bytes;
    uint32_t             eis_margin_x;
    uint32_t             eis_margin_y;
    uint32_t             max_batch_size; /* 1 normal; 4..8 for 120/240fps HFR */
    QcomCamIpeTopologyType topology;
    uint8_t              tnr_enable;     /* 1 = enable TF22 TNR slots 4 & 10 in IPE_CONFIG_IO; 0 = omit */
    uint8_t              pad_mo[3];
} QcomCamIpeMultiOutCfg;

/* ============================================================================
 * 8. BPS 680 Offline Bayer Processor & SFE 780 sHDR Config Structures
 * ============================================================================ */

typedef struct QcomCamBpsJobCfg {
    QcomCamSensorId sensor_id;
    QcomCamColorStd color_std;
    uint32_t        raw_format;      /* MIPI_10 (2), MIPI_12 (3), MIPI_14 (4) */
    uint32_t        bayer_order;     /* 0=R, 1=GR, 2=B, 3=GB */
    uint32_t        raw_width;
    uint32_t        raw_height;
    uint32_t        raw_stride;
    uint32_t        raw_iova;
    uint32_t        out_format;      /* UBWC_TP_10 (14) or LINEAR_NV12 (20) */
    uint32_t        out_y_stride;
    uint32_t        out_y_scanline;
    uint32_t        out_uv_stride;
    uint32_t        out_uv_scanline;
    uint32_t        out_y_iova;
    uint32_t        out_uv_iova;
    uint32_t        out_y_meta_iova;
    uint32_t        out_uv_meta_iova;
    uint32_t        out_ds4_iova;    /* Optional pyramid DS4 (slot 2) */
    uint32_t        out_ds16_iova;   /* Optional pyramid DS16 (slot 3) */
    uint32_t        out_ds64_iova;   /* Optional pyramid DS64 (slot 4) */
    uint32_t        stats_bg_iova;   /* Optional slot 5 */
    uint32_t        stats_bhist_iova;/* Optional slot 6 */
    uint32_t        scratch_iova;    /* Slot 11 */
    uint32_t        scratch_bytes;
    uint16_t        bls_10b[4];      /* [R, Gr, Gb, B] 10-bit black levels (OV32C = 2!) */
    uint32_t        wb_gain_q10[3];  /* [G, B, R] Q10 gains (1024 = 1.0x) */
    int16_t         ccm_rgb_q10[9];  /* 3x3 RGB CCM in Q10 */
    uint32_t        is_realtime;     /* 1 = 4th concurrent camera (BPS_RT), 0 = ZSL still */
} QcomCamBpsJobCfg;

typedef struct QcomCamSfeShdrCfg {
    uint8_t        sfe_idx;          /* 0 = SFE0 (0x09E000), 1 = SFE1 (0x0A6000) */
    QcomCamSfeMode mode;             /* SHDR_2EXP (2), SHDR_3EXP (3), XCFA_REMOSAIC (0), ... */
    uint16_t       width;
    uint16_t       height;
    uint16_t       bls_10b[4];       /* Per-channel black level */
    uint32_t       exp_ratio_ls_q8;  /* Long / Short exposure ratio in Q8 (e.g. 1024 = 4.0x) */
    uint32_t       exp_ratio_lm_q8;  /* Long / Medium exposure ratio in Q8 (for 3-exp) */
    uint32_t       hdr_lut_iova[4];  /* Optional 4x 0x100B DMI Sel 1..4 LUT IOVAs */
    uint32_t       rm_iova[3];       /* Optional offline fetch RM0..RM2 IOVAs */
    uint32_t       rm_stride[3];
    uint8_t        enable_rs_stats;  /* 1 = configure SFE RS0/RS1/RS2 row-sum anti-flicker */
    uint8_t        lut_bank;         /* 0 or 1 ping-pong bank */
    uint8_t        pad[2];
} QcomCamSfeShdrCfg;

/* Striping input configuration & summary */
typedef struct QcomCamStripingCfg {
    uint32_t in_width;
    uint32_t in_height;
    uint32_t out_width;
    uint32_t out_height;
    uint32_t disp_width;
    uint32_t disp_height;
    uint32_t video_width;
    uint32_t video_height;
    uint32_t app_width;
    uint32_t app_height;
    uint32_t out_format;      /* ICP image format of the display output; 0 = NV12 */
    uint32_t video_format;    /* and of the video output; 0 = as the display output */
    uint8_t  num_passes;      /* 1 = Full only; 4 = Full+DS4+DS16+DS64 */
    uint8_t  ica_rotation_en; /* 1 = 90/270 deg portrait output (stripes along rotated W_out!) */
    uint8_t  lightweight_ipe; /* 0 = 48px full halo (240px net), 1 = 32px halo (272px net) */
    uint8_t  ubwc_output;     /* 1 = align bus boundaries to 16 px (UBWC tile safety) */
    uint32_t lnr_scale[2];    /* ANR radial scale x, y (IPE table QCOM_CAM_IPE_IQ_LNR); 0 = the 1920x1440 capture */
    uint8_t  radius_by_size;  /* ASF radius scale: 1 = from the output size, 0 = the 1920x1440 capture */
    uint8_t  linear;          /* Stripes with LTM and ASF off (QcomCamIpeLinearStripes.h) */
    uint8_t  anr_off;         /* with linear: noise reduction off as well */
    uint8_t  hnr;             /* HNR111 on: three passes only */
} QcomCamStripingCfg;

/* ============================================================================
 * 8b. IQ settings of the official library, by gain / illumination node
 * ============================================================================ */

/* A table holds the words of node 0 and, for the words that differ between nodes, one row per distinct setting. */
typedef struct QcomCamIqTable {
    const uint32_t *base;
    const uint16_t *var;   /* index of every varying word */
    const uint8_t  *node;  /* node -> row */
    const uint32_t *rows;  /* rows x vars */
    uint16_t        words;
    uint16_t        vars;
} QcomCamIqTable;

typedef enum QcomCamIpeIqTableId {
    QCOM_CAM_IPE_IQ_ANR_REGS  = 0, /* gain; 3 x 375 CDM words, Full, DS4, DS16 */
    QCOM_CAM_IPE_IQ_ANR_LUT   = 1, /* gain; 3 x (3 x {32, 8}) words */
    QCOM_CAM_IPE_IQ_ASF_REGS  = 2, /* gain; 112 CDM words, 0x11c68..0x11de7 */
    QCOM_CAM_IPE_IQ_ASF_LUT   = 3, /* gain; 13 LUTs */
    QCOM_CAM_IPE_IQ_LNR       = 4, /* gain; radial scale x, y */
    QCOM_CAM_IPE_IQ_2DLUT     = 5, /* illumination and colour temperature; 22 LUTs */
    QCOM_CAM_IPE_IQ_LTM_LUT   = 6, /* illumination; 3 x 7 LUTs, Full, DS4, DS16 */
    QCOM_CAM_IPE_IQ_HNR_REGS  = 7, /* gain; 70 CDM words, 0x10268..0x1038f */
    QCOM_CAM_IPE_IQ_HNR_LUT   = 8, /* gain; 10 LUTs */
    QCOM_CAM_IPE_IQ_TABLE_COUNT
} QcomCamIpeIqTableId;

#define QCOM_CAM_IPE_ANR_REGS_WORDS   375U
#define QCOM_CAM_IPE_ANR_LUT_BYTES    480U
#define QCOM_CAM_IPE_ASF_REGS_WORDS   112U
#define QCOM_CAM_IPE_HNR_REGS_WORDS   70U
#define QCOM_CAM_IPE_HNR_LUT_BYTES    792U
#define QCOM_CAM_IPE_ASF_LUT_BYTES    8580U
#define QCOM_CAM_IPE_2DLUT_BYTES      4224U
#define QCOM_CAM_IPE_LTM_LUT_BYTES    1504U

typedef struct QcomCamIpeLnrEllipse {
    int32_t  start_x, start_y; /* at the first pixel */
    int32_t  step_x, step_y;   /* twice the change per pixel */
    uint32_t range;
    int32_t  center_x, center_y;
} QcomCamIpeLnrEllipse;

typedef struct QcomCamStripeSpan {
    uint16_t in_first;
    uint16_t in_last;
    uint16_t out_first;
    uint16_t out_last;
    uint16_t left_overlap;
    uint16_t right_overlap;
    uint8_t  is_first;
    uint8_t  is_last;
    uint8_t  pad[2];
} QcomCamStripeSpan;

/* ============================================================================
 * 9. Public API Declarations
 * ============================================================================ */

/* ---- Pure-Integer ICA411 Packing, Cooperative OIS+EIS Fusion & Grid Generation ---- */
static inline uint64_t qcom_cam_ica411_pack_vertex(int32_t grid_x_s13_4, int32_t grid_y_s13_4)
{
    const uint64_t x18 = (uint64_t)((uint32_t)grid_x_s13_4 & 0x3FFFFU);
    const uint64_t y18 = (uint64_t)((uint32_t)grid_y_s13_4 & 0x3FFFFU);
    return (x18 << 18) | y18; /* [35:18] = grid_x, [17:0] = grid_y */
}

static inline void qcom_cam_ica411_unpack_vertex(uint64_t packed, int32_t *out_x, int32_t *out_y)
{
    int32_t y = (int32_t)(packed & 0x3FFFFULL);
    int32_t x = (int32_t)((packed >> 18) & 0x3FFFFULL);
    if ((y & 0x20000) != 0) y |= ~0x3FFFF;
    if ((x & 0x20000) != 0) x |= ~0x3FFFF;
    if (out_x) *out_x = x;
    if (out_y) *out_y = y;
}

uint32_t qcom_cam_ica411_pack_fp18_6(int32_t value_q16);
void     qcom_cam_ica411_identity_pose(QcomCamIcaRowPose *pose);
void     qcom_cam_eis_init(QcomCamEisState *eis, QcomCamSensorId sensor_id,
                           uint32_t smooth_alpha_q16, uint64_t ois_disable_exp_ns);
void     qcom_cam_eis_compute_query_windows(QcomCamSensorId sensor_id,
                                            uint64_t sof_ns, uint64_t exposure_ns,
                                            uint64_t readout_ns, uint64_t frame_period_ns,
                                            QcomCamEisQueryWindow *out_win);
/* Motion samples for the client, oldest first: orientation in the device frame (x right, y up, z to the user). */
#define QCOM_CAM_MOTION_BATCH 40U
typedef struct QcomCamMotionSample {
    uint64_t       timestamp_ns; /* QTimer */
    QcomCamQuatQ30 q;
    int32_t        w_q16[3];     /* Device-frame rate, rad/s */
} QcomCamMotionSample;
typedef struct QcomCamMotionBatch {
    uint32_t            count;
    QcomCamMotionSample samples[QCOM_CAM_MOTION_BATCH];
} QcomCamMotionBatch;

QcomCamQuatQ30 qcom_cam_eis_quat_to_device(uint16_t mount_roll_deg, QcomCamQuatQ30 q);

/* Integrate gyro samples newer than the last one seen; samples may repeat between calls. */
void qcom_cam_eis_feed_gyro(QcomCamEisState *eis, uint16_t mount_roll_deg,
                            const QcomCamGyroSample *samples, uint32_t count);
/* Measured camera-to-world orientation at a QTimer time (ns), from the integrated history. */
QcomCamQuatQ30 qcom_cam_eis_orientation_at(const QcomCamEisState *eis, uint64_t t_ns);

int      qcom_cam_eis_solve_row_poses(QcomCamEisState *eis,
                                      const QcomCamIcaWarpCfg *warp_cfg,
                                      const QcomCamEisFrameInput *frame_in,
                                      QcomCamIcaRowPose *out_poses, uint32_t num_rows);
int      qcom_cam_ica411_build_grid(const QcomCamIcaWarpCfg *cfg,
                                    const QcomCamIcaRowPose *row_poses, uint32_t num_poses,
                                    uint64_t *dmi_even, uint32_t max_even,
                                    uint64_t *dmi_odd, uint32_t max_odd,
                                    uint32_t *out_even_cnt, uint32_t *out_odd_cnt);
int      qcom_cam_ipe_emit_ica_cdm(QcomCamCdmBuf *buf, int is_ica2,
                                   const QcomCamIcaWarpCfg *cfg, uint32_t input_fmt_hw,
                                   uint32_t dmi_even_iova, uint32_t dmi_odd_iova,
                                   uint32_t persp_iova, uint8_t lut_bank);

/* ---- IPE 680 IQ Compilation, TNR Ring, Embedded CDM & Multi-Output Config ---- */
uint16_t qcom_cam_ipe_asf_comp_pct(QcomCamSensorId sensor_id);
void     qcom_cam_ipe_compile_iq(const QcomCamIpeIqParams *in, QcomCamIpeCompiledIq *out);
void     qcom_cam_ipe_pack_cc141_q7(const int16_t ccm_q13[9], uint32_t out_regs[10]);
void     qcom_cam_ipe_compile_cc14(const int16_t ccm_rgb_q10[9], uint32_t *out_q_factor, uint32_t out_regs[5]);
void     qcom_cam_ipe_pack_gamma15(const uint16_t knots_257[257], uint32_t bit_depth, uint32_t out_256[256]);
void     qcom_cam_ipe_pack_uvgamma101_lut(uint32_t out_128[128]);
int      qcom_cam_ipe_emit_pps_bypass_cdm(QcomCamCdmBuf *buf, uint32_t keep_mask);
int      qcom_cam_ipe_emit_iq_cdm(QcomCamCdmBuf *buf, const QcomCamIpeIqParams *params,
                                  const QcomCamIpeCompiledIq *iq, uint8_t lut_bank,
                                  uint32_t ltm_la_iova, uint32_t gamma_r_iova,
                                  uint32_t gamma_g_iova, uint32_t gamma_b_iova);

/* Official IQ settings. Nodes: gain in Q8, illumination index, colour temperature in K. */
uint32_t qcom_cam_iq_gain_node(uint32_t gain_q8);
uint32_t qcom_cam_ipe_iq_lux_node(uint32_t lux_idx);
uint32_t qcom_cam_ipe_iq_2dlut_node(uint32_t lux_idx, uint32_t cct_k);
uint32_t qcom_cam_iq_table_copy(const QcomCamIqTable *t, uint32_t node, uint32_t *dst, uint32_t cap_words);
uint32_t qcom_cam_ipe_iq_copy(QcomCamSensorId sensor_id, QcomCamIpeIqTableId id, uint32_t node,
                              uint32_t *dst, uint32_t cap_words);
void     qcom_cam_ipe_radius_scale(uint32_t w, uint32_t h, uint32_t *out_scale, uint32_t *out_shift);
void     qcom_cam_ipe_asf_geometry(QcomCamSensorId sensor_id, uint32_t w, uint32_t h, uint32_t *asf_regs);
void     qcom_cam_ipe_lnr_ellipse(uint32_t w, uint32_t h, uint32_t scale_x, uint32_t scale_y,
                                  QcomCamIpeLnrEllipse *out);
/* Registers and IQ settings of HNR111 for an input of w x h; hnr_regs is the block of QCOM_CAM_IPE_IQ_HNR_REGS */
void     qcom_cam_ipe_hnr_setup(uint32_t w, uint32_t h, uint32_t *hnr_regs, QcomCamIpeIqSettingsBlob *blob);
void     qcom_cam_ipe_iq_blob_lnr(uint32_t w, uint32_t h, uint32_t lnr_scale_x, uint32_t lnr_scale_y,
                                  QcomCamIpeIqSettingsBlob *blob);
void     qcom_cam_ipe_iq_blob_anr_bypass(QcomCamSensorId sensor_id, QcomCamIpeIqSettingsBlob *blob);

void     qcom_cam_ipe_tnr_ring_init(QcomCamIpeTnrRing *ring, const QcomCamIcpFrameBuffers slots[QCOM_CAM_IPE_TNR_RING_SLOTS]);
void     qcom_cam_ipe_tnr_ring_bind(const QcomCamIpeTnrRing *ring, QcomCamIpeFrameSet *fs, int *out_invalid_ref);
void     qcom_cam_ipe_tnr_ring_advance(QcomCamIpeTnrRing *ring);

int      qcom_cam_ipe_build_config_io(const QcomCamIpeMultiOutCfg *cfg, QcomCamIpeConfigIo *out_cfg);
/* 1 when the IPE can fill an out_w x out_h surface from an in_w x in_h input. Reduction always works; a larger
 * surface needs the stripes of the official library (QcomCamIpeStillStripes.h). */
int      qcom_cam_ipe_output_supported(uint32_t in_w, uint32_t in_h, uint32_t out_w, uint32_t out_h, uint32_t format);
/* 1 when the same surface can be filled with LTM and ASF off, which linear still frames need */
int      qcom_cam_ipe_linear_supported(uint32_t in_w, uint32_t in_h, uint32_t out_w, uint32_t out_h, uint32_t format);
/* GAMMA151 knots from the curve of the IFE (QCOM_CAM_IFE_GAMMA_*) to QCOM_CAM_STILL_TONE_* of the light */
void     qcom_cam_ipe_tone_knots(QcomCamSensorId sensor_id, uint32_t ife_gamma, uint32_t curve, uint16_t out_knots[257]);
/* Changes the captured CV12 block (BT.601, full range) to the matrix of the encoding */
void     qcom_cam_ipe_tone_cv12(uint32_t curve, uint32_t regs[9]);
int      qcom_cam_ipe_build_iq_blob(const QcomCamIpeIqParams *params, const QcomCamIpeMultiOutCfg *mo,
                                    QcomCamIpeIqSettingsBlob *out_blob);
int      qcom_cam_ipe_build_frame_process(const QcomCamIpeMultiOutCfg *mo,
                                          const QcomCamIpeTnrRing *tnr_ring,
                                          uint32_t req_id, uint64_t timestamp_ns,
                                          QcomCamIpeFrameOpMode op_mode,
                                          uint32_t target_ns,
                                          uint32_t striping_iova, uint32_t iq_iova,
                                          uint32_t cdm_scratch_iova, uint32_t cdm_scratch_bytes,
                                          uint32_t cdm_prog_base_iova, uint32_t cdm_ica1_off,
                                          uint32_t cdm_ica2_off,
                                          const QcomCamIcaWarpCfg *ica1_cfg,
                                          QcomCamIpeFrameProcess *out_fp);

/* ---- BPS 680 Offline Bayer Processor ---- */
void     qcom_cam_bps_calc_bls12(uint16_t bl_10b, uint32_t *out_off18, uint32_t *out_scale_q11);
uint32_t qcom_cam_bps_pack_wb21_gain(uint32_t gain_q10);
int      qcom_cam_bps_emit_cdm(QcomCamCdmBuf *buf, const QcomCamBpsJobCfg *cfg,
                               uint32_t lsc_sel1_iova, uint32_t lsc_sel2_iova,
                               uint32_t gamma_iova, uint8_t lut_bank);
int      qcom_cam_bps_build_config_io(const QcomCamBpsJobCfg *cfg, QcomCamBpsConfigIo *out_cfg);
int      qcom_cam_bps_build_frame_process(const QcomCamBpsJobCfg *cfg,
                                          uint32_t req_id, uint64_t timestamp_ns,
                                          uint32_t target_ns,
                                          uint32_t striping_iova, uint32_t iq_iova,
                                          uint32_t cdm_scratch_iova, uint32_t cdm_scratch_bytes,
                                          uint32_t cdm_prog_iova,
                                          QcomCamBpsFrameProcess *out_fp);

/* ---- SFE 780 Inline 2-Exp / 3-Exp sHDR & XCFA RT-CDM 2.1 Builder ---- */
int      qcom_cam_sfe_emit_shdr_cdm(QcomCamCdmBuf *buf, const QcomCamSfeShdrCfg *cfg);

/* ---- Unified IPE 680 / BPS 680 Multi-Stripe Generator (libipebpsstriping.so ABI) ---- */
uint32_t qcom_cam_ipe_compute_stripes(uint32_t width, uint32_t overlap_px,
                                      int align16, QcomCamStripeSpan *out_spans, uint32_t max_spans);
uint32_t qcom_cam_bps_compute_stripes(uint32_t width, uint32_t overlap_px,
                                      int align16, QcomCamStripeSpan *out_spans, uint32_t max_spans);
int      qcom_cam_ipe_build_striping_blob(const QcomCamStripingCfg *cfg,
                                          uint8_t *out_buf, uint32_t cap_bytes,
                                          uint32_t *out_total_bytes, uint32_t *out_full_stripes);
int      qcom_cam_bps_build_striping_blob(const QcomCamStripingCfg *cfg,
                                          uint8_t *out_buf, uint32_t cap_bytes,
                                          uint32_t *out_total_bytes, uint32_t *out_full_stripes);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_IPE_BPS_H */
