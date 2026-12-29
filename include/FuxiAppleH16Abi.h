/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FuxiAppleH16Abi.h - Pure-C V57AP iOS 27.0.1 (24A446) AppleH16CamIn /
 * AppleH16CamInUserClient binary ABI, 79-slot META writer, calibration NVM /
 * Q7.56 LSC polynomial builders, and full CISP protocol controller.
 *
 * Every selector count, struct size, field offset, Apple sensor_id, SphereMode
 * enum, and CISP_CMD_* opcode matches the disassembly-proven V57AP 24A446
 * kernelcache and userspace H16ISP.mediacapture / H16ISPServices contract.
 *
 * 100% pure-integer freestanding C11 (-mgeneral-regs-only safe; zero float/NEON).
 */
#ifndef FUXI_APPLE_H16_ABI_H
#define FUXI_APPLE_H16_ABI_H

#include <stddef.h>
#include <stdint.h>
#include "QcomCamHw.h"
#include "QcomCamSensor.h"
#include "QcomCamFocus.h"
#include "QcomCamPipeline.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FUXI_H16_SELECTOR_COUNT        117U
#define FUXI_H16_MAX_CHANNELS          6U
#define FUXI_H16_VAR_STRUCT            0xFFFFFFFFU
#define FUXI_H16_DIAG_RING_SIZE        64U
#define FUXI_H16_OPCODE_HIST_SIZE      64U
#define FUXI_H16_RECENT_OPS_SIZE       16U
#define FUXI_H16_ERR_LIST_SIZE         8U
#define FUXI_H16_MAX_PROPS_PER_CH      32U

/* Platform IDs from V57AP AppleH16CamIn platform table (overridable via h16-plat= boot-arg). */
#define FUXI_H16_PLATFORM_V57          0x0063U /* V57AP DeviceTree /arm-io/isp sensor-type (ch1 absent) */
#define FUXI_H16_PLATFORM_V57_PRO      0x0061U /* V57 Pro 6-ch platform */
#define FUXI_H16_PLATFORM_V57_PM       0x0062U /* V57 Pro Max 6-ch platform */
#define FUXI_H16_PLATFORM_16PRO        0x0045U /* 6-channel legacy non-Exclave Pro platform */
#define FUXI_H16_PLATFORM_15PRO        0x0042U /* 15 Pro platform */

/* Authentic V57AP CMCapture.framework/V57/ & appleh16camerad Apple sensor_id values. */
#define FUXI_H16_APPLE_SID_V57_WIDE       0x0904U /* 2308: PortTypeBack ('rear', ch0), the only wide sensor of the V57 tuning files */
#define FUXI_H16_APPLE_SID_V57_TELE       0x0973U /* 2419: PortTypeBackTele ('retl', ch1) on 0x61/0x62 */
#define FUXI_H16_APPLE_SID_V57_FRONT      0x0914U /* 2324: PortTypeFrontSuperWide ('frsw', ch2) */
#define FUXI_H16_APPLE_SID_V57_FIRC       0x5068U /* 20584: PortTypeFrontInfrared ('firc', ch3) */
#define FUXI_H16_APPLE_SID_V57_ULTRAWIDE  0x0972U /* 2418: PortTypeBackSuperWide ('resw', ch4) */

/* Standard Apple H16 ISP channel indices -> Xiaomi 13 (fuxi) independent 1:1 streams. */
#define FUXI_H16_CH_REAR_WIDE          0U /* 'rear' -> Sony IMX800 (stream 0, CSIPHY2) */
#define FUXI_H16_CH_REAR_TELE          1U /* 'retl' -> Samsung S5K3K1 (stream 3, CSIPHY1) */
#define FUXI_H16_CH_FRONT              2U /* 'frsw' -> OmniVision OV32C (stream 1, CSIPHY4) */
#define FUXI_H16_CH_FIRC               3U /* 'firc' -> Front IR / FaceID (absent on fuxi) */
#define FUXI_H16_CH_REAR_ULTRAWIDE     4U /* 'resw' -> OmniVision OV13B10 (stream 2, CSIPHY0) */
#define FUXI_H16_CH_LIDAR              5U /* 'jspr' -> Jasper / LiDAR (absent on fuxi) */

/* Selector flags */
#define FUXI_H16_SEL_FLAG_NONE         0U
#define FUXI_H16_SEL_FLAG_ASYNC        (1U << 0)
#define FUXI_H16_SEL_FLAG_UNSUPPORTED  (1U << 1)

/* Exact XNU IOReturn codes used by AppleH16CamIn (pure integer for host + kernel parity). */
#define FUXI_H16_RC_SUCCESS            ((int32_t)0)
#define FUXI_H16_RC_ERROR              ((int32_t)0xE00002BCU)
#define FUXI_H16_RC_NO_RESOURCES       ((int32_t)0xE00002BEU)
#define FUXI_H16_RC_NO_DEVICE          ((int32_t)0xE00002C0U)
#define FUXI_H16_RC_BAD_ARGUMENT       ((int32_t)0xE00002C2U)
#define FUXI_H16_RC_UNSUPPORTED        ((int32_t)0xE00002C7U)
#define FUXI_H16_RC_NOT_READY          ((int32_t)0xE00002D8U)
#define FUXI_H16_RC_NOT_PERMITTED      ((int32_t)0xE00002E2U)
#define FUXI_H16_RC_NO_POWER           ((int32_t)0xE00002E3U)
#define FUXI_H16_RC_NO_MEDIA           ((int32_t)0xE00002E4U)

/* CISP_CMD reply status field (+0x06) */
#define FUXI_H16_CISP_STATUS_OK          0U
#define FUXI_H16_CISP_STATUS_ERROR       1U
#define FUXI_H16_CISP_STATUS_UNSUPPORTED 2U

/* Flash modes matching QcomCamFlashMode (0=OFF, 1=AUTO, 2=ON, 3=TORCH) */
#define FUXI_H16_FLASH_OFF               0U
#define FUXI_H16_FLASH_AUTO              1U
#define FUXI_H16_FLASH_ON                2U
#define FUXI_H16_FLASH_TORCH             3U

/* Authentic V57AP 0x0743 SphereMode enum (H16ISP.mediacapture 0x24eb9a520..0x24eb9aab0) */
#define FUXI_H16_SPHERE_INACTIVE         0U
#define FUXI_H16_SPHERE_ACTIVE           1U
#define FUXI_H16_SPHERE_LOCK             2U
#define FUXI_H16_SPHERE_CENTER_LOCK      3U
#define FUXI_H16_SPHERE_OFF              4U
#define FUXI_H16_SPHERE_VIDEO            5U
#define FUXI_H16_SPHERE_CENTER_SAG_LOCK  7U
#define FUXI_H16_SPHERE_STILL_PREVIEW    9U
#define FUXI_H16_SPHERE_VIDEO_HIGH_RANGE 10U

/* ch0 zoom in Q8 (256 = 1.0x) */
#define FUXI_H16_ZOOM_1X_Q8              256U
#define FUXI_H16_ZOOM_2X_ISZ_Q8          512U /* 2.0x -> IMX800 M06 2x ISZ remosaic */

/* SensorConfig (+0x6c) ISOBase: plain unsigned integer (H16ISP converts via ucvtf s0, s0). ISO at gain 1: 100 over
 * ISO100Gain (aecxarbitration +0x160), which is 2.0 in the tuning of all four sensors. */
#define FUXI_H16_ISO_BASE                50U

/* SensorConfig (+0x08/+0x0a) log2 binning enum (0=1x unbinned, 1=2x binned, 2=4x binned). */
#define FUXI_H16_BIN_1X                  0U
#define FUXI_H16_BIN_2X                  1U
#define FUXI_H16_BIN_4X                  2U

/* SensorConfig (+0x48) VideoRawBitDepth enum (0=8-bit, 1=10-bit, 2=12-bit, 3=14-bit, 15=16-bit). */
#define FUXI_H16_RAW_BIT_DEPTH_8         0U
#define FUXI_H16_RAW_BIT_DEPTH_10        1U

/* Exact IEEE-754 float32 bit patterns for SEL 14 (+0x8c..+0x9b) / 0x010d (+0x168..+0x177) optics. */
#define FUXI_H16_F32_1_0                 0x3F800000U /* 1.0f */
#define FUXI_H16_F32_1_8                 0x3FE66666U /* 1.8f */
#define FUXI_H16_F32_2_0                 0x40000000U /* 2.0f */
#define FUXI_H16_F32_2_2                 0x400CCCCDU /* 2.2f */
#define FUXI_H16_F32_5_43                0x40ADC28FU /* 5.43f  Wide focal length, mm */
#define FUXI_H16_F32_2_83                0x40351EB8U /* 2.83f  Front focal length, mm */
#define FUXI_H16_F32_1_906               0x3FF3F7CFU /* 1.906f Ultrawide focal length, mm */
#define FUXI_H16_F32_7_06                0x40E1EB85U /* 7.06f  Tele focal length, mm */
#define FUXI_H16_F32_PIXEL_WIDE          0x3FF83E10U /* 8192 pixels of 1.0 um on 4224 */
#define FUXI_H16_F32_PIXEL_ULTRA         0x3F87C1F0U /* 4000 pixels of 1.12 um on 4224 */
#define FUXI_H16_F32_PIXEL_TELE          0x3F5D1746U /* 3648 pixels of 1.0 um on 4224 */
#define FUXI_H16_F32_0_702               0x3F33B646U /* 0.702f OV32C pixel pitch, um */

/* Exact V57AP ANST / SemanticMask version word at 0x010d +0x13c:
 * H16ISP 0x24eb974d8 computes (major = (v>>16)&0xff) + (minor = (v>>8)&0xff) / 10.0f;
 * 0x24eb9442c sets [ch+0xbf1] = (ver >= 2.1f) for ANSTFeatureAnnounceSupport (4 semantic masks, pools 0x23..0x26). */
#define FUXI_H16_ANST_VERSION_2_1        0x00020100U
/* Default thumbnail max dimensions returned by 0x200f / 0x2011 (matches pools 0x2a / 0x2d). */
#define FUXI_H16_THUMB_MAX_W             320U
#define FUXI_H16_THUMB_MAX_H             240U

/* Nominal unity values for fixed-point color calibration & scale replies. */
#define FUXI_H16_Q14_UNITY               0x4000U /* 1.0 in Q14 (0x0807/0x0808/0x0817 color cal) */
#define FUXI_H16_Q12_UNITY               0x1000  /* 1.0 in Q12 (0x831b CCM calibration matrices) */
#define FUXI_H16_UQ10_UNITY              0x0400U /* 1.0 in UQ6.10 (0x080f/0x0814 scale factor) */

/* V57AP APSMode default & upper bound:
 *   - Default 8U: live V57/AVCaptureSession.plist AVCaptureDevices[0].autoFocusPositionSensorMode = 8
 *   - Bounds < 9: H16ISP.mediacapture 0x24ec84f60 (GetAPSMode rejects >= 9) */
#define FUXI_H16_APS_MODE_DEFAULT        8U
#define FUXI_H16_APS_MODE_MAX            8U

/* Exact IEEE-754 float32/float64 bit patterns for CISP 0x7005 & 0x7002 (ZERO float instructions). */
#define FUXI_H16_F64_ONE                 0x3FF0000000000000ULL /* 1.0 */
#define FUXI_H16_GDC_VERSION_TAG         0x0000C306U           /* 0x7002 +0x10 format tag */
#define FUXI_H16_GDC_VALID_RAD_REAR_F64  0x40A44A0000000000ULL /* 2597.0 (4224x3024 half-diag) */
#define FUXI_H16_GDC_VALID_RAD_FRONT_F64 0x40AB0C0000000000ULL /* 3462.0 (4896x4896 half-diag) */
#define FUXI_H16_GDC_CX_REAR_F32         0x45040000U           /* 2112.0f */
#define FUXI_H16_GDC_CY_REAR_F32         0x44BD0000U           /* 1512.0f */
#define FUXI_H16_GDC_CXY_FRONT_F32       0x45190000U           /* 2448.0f */

/* Xiaomi 13 (fuxi) physical sensor minimum object distances in signed Q24.8 cm
 * (CISP 0x07ae GetAFMinimumObjectDistance / sCIspChLCAFMOD, H16ISP 0x24eb9a240..0x24eb9a330,
 * 0x24eba1060..0x24eba10dc: reply +0x0c FacingDown & +0x10 FacingUp scaled by 1/256.0f):
 *   - IMX800  (ch0 Wide):      0.100 m = 10.0 cm -> 2560  (0x0A00)
 *   - OV32C   (ch2 Front):     0.311 m = 31.1 cm -> 7962  (0x1F1A)
 *   - OV13B10 (ch4 UltraWide): 0.405 m = 40.5 cm -> 10368 (0x2880)
 *   - S5K3K1  (ch1 Tele):      0.500 m = 50.0 cm -> 12800 (0x3200) */
#define FUXI_H16_MIN_FOCUS_DIST_WIDE_Q8  2560
#define FUXI_H16_MIN_FOCUS_DIST_FRONT_Q8 7962
#define FUXI_H16_MIN_FOCUS_DIST_ULTRA_Q8 10368
#define FUXI_H16_MIN_FOCUS_DIST_TELE_Q8  12800

/* Exact SEL 95 (GetChannelCalibrationNVM) and SEL 102 (GetChannelLSCPolyCoeffs) constants */
#define FUXI_H16_CAL_NVM_BYTES           8476U       /* 0x211c */
#define FUXI_H16_CAL_NVM_TYPE_CIC        0U
#define FUXI_H16_CAL_NVM_TYPE_LSC        1U
#define FUXI_H16_CAL_NVM_TYPE_LUMA       2U
#define FUXI_H16_CAL_NVM_TYPE_GIC        3U
#define FUXI_H16_LSC_POLY_BYTES          72U         /* 0x48 */
#define FUXI_H16_LSC_Q56_ONE             ((int64_t)(1ULL << 56))

/* Verified host -> ISP CISP_CMD_* opcodes (V57AP kernel.macho + H16ISP.mediacapture) */
enum FuxiH16CispOpcode {
    FUXI_CISP_CMD_START                     = 0x0000U,
    FUXI_CISP_CMD_STOP                      = 0x0001U,
    FUXI_CISP_CMD_SYS_INFO_GET              = 0x0003U,
    FUXI_CISP_CMD_PRINT_ENABLE              = 0x0004U,
    FUXI_CISP_CMD_SHMEM_POOL_REGISTER       = 0x0005U,
    FUXI_CISP_CMD_FW_VERSION_GET            = 0x0006U,
    FUXI_CISP_CMD_POOL_INIT                 = 0x0009U,
    FUXI_CISP_CMD_SIDEBAND_TIME_SYNC        = 0x000CU,
    FUXI_CISP_CMD_POWER_DOWN                = 0x0010U,
    FUXI_CISP_CMD_RPC_ENABLE                = 0x0013U,
    FUXI_CISP_CMD_SHMEM_CONFIG              = 0x001EU,
    FUXI_CISP_CMD_SUSPEND                   = 0x0021U,
    FUXI_CISP_CMD_FLICKER_SENSOR_SET        = 0x0024U,
    FUXI_CISP_CMD_TUNABLE_APPLY             = 0x0025U,
    FUXI_CISP_CMD_CED_DISABLE               = 0x0026U,
    FUXI_CISP_CMD_ALS_SENSOR_POWER_SET      = 0x0027U,

    /* Channel lifecycle, config, pools & properties (0x01xx) */
    FUXI_CISP_CMD_CH_START                  = 0x0100U,
    FUXI_CISP_CMD_CH_STOP                   = 0x0101U,
    FUXI_CISP_CMD_CH_BUFFER_RETURN          = 0x0104U,
    FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET      = 0x0106U,
    FUXI_CISP_CMD_CH_SET_CONFIG             = 0x0107U,
    FUXI_CISP_CMD_CH_INFO_GET               = 0x010DU,
    FUXI_CISP_CMD_CH_CFG_010E               = 0x010EU, /* 16 B: +0x08 u32 ch, +0x0c u32 en */
    FUXI_CISP_CMD_CH_CFG_010F               = 0x010FU, /* 12 B: +0x08 u32 ch */
    FUXI_CISP_CMD_CH_SET_FILE_LOAD          = 0x0111U,
    FUXI_CISP_CMD_PROCESS_RAW_RELEASE       = 0x0113U,
    FUXI_CISP_CMD_CH_STREAM_PARAM           = 0x0115U,
    FUXI_CISP_CMD_CH_BUFFER_POOL_IDS_GET    = 0x0116U,
    FUXI_CISP_CMD_CH_BUFFER_POOL_CONFIG     = 0x0117U,
    FUXI_CISP_CMD_CH_DATA_FILE_LOAD         = 0x0118U,
    FUXI_CISP_CMD_PAIRED_QUERY_011E         = 0x011EU, /* 16 B GET: +0x08 u32 ch -> +0x0c u32 0 */
    FUXI_CISP_CMD_PAIRED_QUERY_011F         = 0x011FU, /* 20 B GET: +0x08 u32 ch, +0x0c u32 arg -> +0x10 u32 0 */
    FUXI_CISP_CMD_CH_PROPERTY_READ          = 0x0121U,
    FUXI_CISP_CMD_CH_PROPERTY_WRITE         = 0x0122U,
    FUXI_CISP_CMD_CH_META_SECTION_SET       = 0x0126U, /* 20 B: +0x0c u16 sec, +0x0e u16 en -> +0x10 u32 mask */
    FUXI_CISP_CMD_CH_STILL_AUX_0132         = 0x0132U,
    FUXI_CISP_CMD_CH_STILL_AUX_0135         = 0x0135U,
    FUXI_CISP_CMD_CH_OIS_EXTENDED_STROKE    = 0x0137U,
    FUXI_CISP_CMD_SYNC_PRIMARY_013A         = 0x013AU, /* 16 B: +0x08 u32 primary_ch, +0x0c u32 primary_ch */
    FUXI_CISP_CMD_CH_ENABLE_SBS             = 0x013BU, /* 16 B: +0x0c u8 enable */
    FUXI_CISP_CMD_CH_FRAME_SKIP_RATIO       = 0x013CU, /* 16 B: +0x0c u32 ratio, 1 = every frame (H16ISP 0x24ed14aa0) */
    FUXI_CISP_CMD_CH_CAPTURE_CONFIG         = 0x0140U,
    FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET    = 0x0142U,
    FUXI_CISP_CMD_CH_SYSCFG_KEY_SET         = 0x014AU,
    FUXI_CISP_CMD_CH_STILL_AUX_014F         = 0x014FU,
    FUXI_CISP_CMD_CH_DATA_FILE_MULTI_LOAD   = 0x0153U,
    FUXI_CISP_CMD_CH_STREAM_PREPARE_0157    = 0x0157U, /* 16 B: +0x08 u32 ch, +0x0c u32 arg */
    FUXI_CISP_CMD_CH_MANUAL_AWB_GAINS       = 0x0158U,
    FUXI_CISP_CMD_CH_FLASH_AUX_AWB_GAINS    = 0x0159U,
    FUXI_CISP_CMD_CH_PFL_STATE_SAVE         = 0x0165U, /* PFLEstimatorState save */
    FUXI_CISP_CMD_CH_PFL_STATE_LOAD         = 0x0166U, /* PFLEstimatorState load (0x202c B) */
    FUXI_CISP_CMD_CH_CFG_0167               = 0x0167U, /* 16 B: +0x08 u16 ch, +0x0c u32 val */
    FUXI_CISP_CMD_ROMEO_STATUS_GET          = 0x0168U,
    FUXI_CISP_CMD_PRIMARY_FRAME_SKIP_SET    = 0x016FU, /* 16 B SET: SetPrimaryFrameSkip (+0x08 u32 ch, +0x0c u32 skip) */

    /* AE, Frame Rate, Flash AE & Bracket Capture (0x02xx / 0x82xx) */
    FUXI_CISP_CMD_AE_ENABLE                 = 0x0200U,
    FUXI_CISP_CMD_AE_DISABLE                = 0x0201U,
    FUXI_CISP_CMD_AE_EXPOSURE_BIAS          = 0x0204U,
    FUXI_CISP_CMD_SET_MAX_FRAMERATE         = 0x0208U,
    FUXI_CISP_CMD_GET_MAX_FRAMERATE         = 0x0209U,
    FUXI_CISP_CMD_SET_MIN_FRAMERATE         = 0x020AU,
    FUXI_CISP_CMD_GET_MIN_FRAMERATE         = 0x020BU,
    FUXI_CISP_CMD_AE_MAX_GAIN               = 0x020CU,
    FUXI_CISP_CMD_AE_MAX_INTEGRATION_GET    = 0x020DU,
    FUXI_CISP_CMD_AE_MAX_INTEGRATION_SET    = 0x020EU,
    FUXI_CISP_CMD_AE_LOCK_NOW               = 0x0226U,
    FUXI_CISP_CMD_AE_UNLOCK_NOW             = 0x0227U,
    FUXI_CISP_CMD_FLASH_PREFLASH_CONFIG     = 0x0234U,
    FUXI_CISP_CMD_AE_LIMIT_RANGE_LO         = 0x0235U,
    FUXI_CISP_CMD_AE_LIMIT_RANGE_HI         = 0x0237U,
    FUXI_CISP_CMD_AE_MANUAL_NOW             = 0x023CU,
    FUXI_CISP_CMD_STILL_BRACKET_TRIGGER     = 0x023DU,
    FUXI_CISP_CMD_FLASH_AE_METERING         = 0x024AU,
    FUXI_CISP_CMD_STILL_BRACKET_TRIGGER_EXT = 0x024DU,
    FUXI_CISP_CMD_GROUP_STILL_UNIFIED       = 0x025DU, /* 4628 B: per-channel frame records */
    FUXI_CISP_CMD_GROUP_STILL_BRACKET       = 0x021CU, /* 48 B: +0x0c u16 frame count */
    FUXI_CISP_CMD_GROUP_STILL               = 0x012AU, /* 48 B: +0x0e u16 frame count */
    FUXI_CISP_CMD_AE_WINDOW_PARAMS          = 0x8200U,
    FUXI_CISP_CMD_AE_METERING_MODE          = 0x8206U,
    FUXI_CISP_CMD_AE_MATRIX_META_SET        = 0x820BU,

    /* AWB & Color Lock (0x03xx / 0x0Axx) */
    FUXI_CISP_CMD_AWB_LOCK_NOW              = 0x030FU,
    FUXI_CISP_CMD_AWB_UNLOCK_NOW            = 0x0310U,
    FUXI_CISP_CMD_AWB_1ST_GAIN_MANUAL       = 0x0311U,
    FUXI_CISP_CMD_AWB_MANUAL_GAIN           = 0x0312U,
    FUXI_CISP_CMD_COLOR_LOCK_A2B            = 0x0A2BU,
    FUXI_CISP_CMD_COLOR_UNLOCK_A2C          = 0x0A2CU,
    FUXI_CISP_CMD_COLOR_LSC_LOCK_A32        = 0x0A32U,
    FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B     = 0x0A3BU, /* 32 B: +0x08 u16 ch, +0x0c u32 tag */
    FUXI_CISP_CMD_STILL_CAPTURE_PARAMS      = 0x0A3FU,
    FUXI_CISP_CMD_GDC_MAX_STRENGTH_GET      = 0x0A46U, /* 84 B (0x54) GET: GetGDCMaxStrength (+0x50 f32, +0x08 unused) */
    FUXI_CISP_CMD_BT2020_OUTPUTS_SET        = 0x0A48U, /* 16 B: +0x0c u8, 1 for the HLG BT.2020 colour space */
    FUXI_CISP_CMD_LSC_IDEAL_PCT_SET         = 0x0A4EU,
    FUXI_CISP_CMD_DESK_VIEW_ENABLED_SET     = 0x0A50U, /* 16 B SET: SetDeskViewEnabled (+0x08 u32 ch, +0x0c u8 en) */

    /* Autofocus (0x04xx / 0x84xx) */
    FUXI_CISP_CMD_AF_ASSIST_ENABLE          = 0x0400U,
    FUXI_CISP_CMD_AF_EARLY_OUT              = 0x0403U,
    FUXI_CISP_CMD_AF_NOW                    = 0x8408U,
    FUXI_CISP_CMD_AF_MODE_SET               = 0x8409U,
    FUXI_CISP_CMD_AF_CONTINUOUS_OR_LOCK     = 0x840FU,
    FUXI_CISP_CMD_AF_HINT_NOW               = 0x8413U,
    FUXI_CISP_CMD_FOCUS_NOW                 = 0x8415U, /* 44 B SET: SetFocusNow (H16ISP 0x24ec1c8ec) */
    FUXI_CISP_CMD_AF_WINDOW_PARAMS          = 0x841BU,
    FUXI_CISP_CMD_AF_GROUP_WINDOW_PARAMS    = 0x841CU,

    /* NVM / Sensor Boot (0x05xx) */
    FUXI_CISP_CMD_CH_NVM_READ               = 0x0501U,
    FUXI_CISP_CMD_CAL_FLOAT_INFO_GET        = 0x051DU, /* 120 B (0x78) GET: versioned float cal (+0x0c ver, +0x10 valid) */
    FUXI_CISP_CMD_CH_SENSOR_BOOT            = 0x0523U,

    /* Torch / Strobe / Pearl / ISP Version (0x06xx) */
    FUXI_CISP_CMD_TORCH_OFF                 = 0x0602U,
    FUXI_CISP_CMD_TORCH_LEVEL               = 0x0603U,
    FUXI_CISP_CMD_TORCH_COLOR_SET           = 0x0606U,
    FUXI_CISP_CMD_TORCH_CURRENTS_GET        = 0x0607U,
    FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE      = 0x0612U,
    FUXI_CISP_CMD_PEARL_AUTH_061D           = 0x061DU,
    FUXI_CISP_CMD_STROBE_STATE_SET          = 0x0629U,
    FUXI_CISP_CMD_STROBE_STATE_GET          = 0x062AU,
    FUXI_CISP_CMD_ISP_VERSION_REV_GET       = 0x0632U,

    /* Focus Actuator & OIS / Sphere (0x07xx) */
    FUXI_CISP_CMD_CH_EXTRA_INFO_GET         = 0x0701U,
    FUXI_CISP_CMD_MANUAL_FOCUS_NOW          = 0x0702U,
    FUXI_CISP_CMD_CH_FOCUS_STATE_0703_GET   = 0x0703U, /* 16 B (0x10) GET: +0x0c u8 */
    FUXI_CISP_CMD_CH_PARAM_0709_GET         = 0x0709U, /* 16 B (0x10) GET: +0x0c u16 */
    FUXI_CISP_CMD_OIS_POSITION_SET          = 0x0740U,
    FUXI_CISP_CMD_SPHERE_MODE_SET           = 0x0743U,
    FUXI_CISP_CMD_OIS_ACTUATOR_SET          = 0x074AU,
    FUXI_CISP_CMD_APS_MODE_SET              = 0x0784U, /* 16 B (0x10) SET: SetAPSMode (+0x0c u32 < 9) */
    FUXI_CISP_CMD_APS_MODE_GET              = 0x0785U, /* 16 B (0x10) GET: GetAPSMode (+0x0c u32 < 9) */
    FUXI_CISP_CMD_CH_PARAM_0792_GET         = 0x0792U, /* 16 B (0x10) GET: +0x0c u32 */
    FUXI_CISP_CMD_APS_STARTUP_CAL_STATS_GET = 0x07A6U, /* 88 B (0x58) GET: CopyAPSOffsetEstimatorInfo (+0x0e u8 valid) */
    FUXI_CISP_CMD_AF_MIN_OBJECT_DIST_GET    = 0x07AEU, /* 20 B (0x14) GET: GetAFMinimumObjectDistance (+0x0c/+0x10 Q24.8 cm) */
    FUXI_CISP_CMD_DEVICE_IMPACTS            = 0x07B3U,

    /* Crop, Color Biases & Zoom (0x08xx) */
    FUXI_CISP_CMD_CH_CROP_SET               = 0x0801U,
    FUXI_CISP_CMD_COLOR_CAL_BIAS_HI         = 0x0805U,
    FUXI_CISP_CMD_ABS_COLOR_CAL_0807_GET    = 0x0807U, /* 24 B (0x18) GET: twin of 0x0808 */
    FUXI_CISP_CMD_ABS_COLOR_CAL_GET         = 0x0808U, /* 24 B (0x18) GET: CopyAbsoluteColorCalibrations */
    FUXI_CISP_CMD_CH_SCALE_080F_GET         = 0x080FU, /* 16 B (0x10) GET: +0x0c u16 UQ6.10, +0x0e u16 */
    FUXI_CISP_CMD_ZOOM_FACTOR_SET           = 0x0810U,
    FUXI_CISP_CMD_CH_SCALE_0814             = 0x0814U,
    FUXI_CISP_CMD_CH_RECT_SET_0815          = 0x0815U, /* 20 B SET: +0x08 ch|(flag<<31), +0x0c..+0x12 4x u16 */
    FUXI_CISP_CMD_ABS_COLOR_CAL_0817_GET    = 0x0817U, /* 24 B (0x18) GET: twin of 0x0808 */

    /* Face Detection & Metadata (0x09xx / 0x81xx / 0x83xx) */
    FUXI_CISP_CMD_FD_PARAMS_0900            = 0x0900U, /* 28 B: +0x08 u32 ch, +0x0c..+0x1b u32[4] */
    FUXI_CISP_CMD_FD_PARAMS_0901            = 0x0901U, /* 20 B: +0x08 u32 ch, +0x0c u32, +0x10 u32 */
    FUXI_CISP_CMD_FD_COORD_SPACE_SET        = 0x0903U, /* 16 B: +0x08 u16 ch, +0x0c u8 coord_space */
    FUXI_CISP_CMD_CH_CFG_0904               = 0x0904U, /* 44 B SET: SetCameraConfig sub-cmd */
    FUXI_CISP_CMD_CH_META_CFG_8102          = 0x8102U, /* 20 B: +0x08 u32 ch, +0x0c u32, +0x10 u32 */
    FUXI_CISP_CMD_AWB_SCHEME_GET            = 0x8306U, /* 16 B (0x10) GET: GetAWBScheme (+0x0c u8) */
    FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET      = 0x831BU, /* 92 B (0x5c) GET: 2x Q12 3x3 CCM calibration */
    FUXI_CISP_CMD_COLOR_PRIMARIES_SET       = 0x831DU, /* 16 B: +0x0c u8 FuxiH16Primaries */

    /* Output Config & Still Pools (0x0Bxx) */
    FUXI_CISP_CMD_OUTPUT_CONFIG_SET         = 0x0B01U,
    FUXI_CISP_CMD_STILL_RAW_POOL_ACTIVATE   = 0x0B07U,
    FUXI_CISP_CMD_STILL_META_POOL_ACTIVATE  = 0x0B0AU,
    FUXI_CISP_CMD_STILL_POOL_ACTIVATE       = 0x0B0BU,
    FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT = 0x0B15U, /* 84 B (0x54) GET: ISP_GetGDCBesOutputValidRect (+0x44..+0x53 sCIspRect) */

    /* Face / Scalar / Still Trigger / MultiCam / Geometry (0x0Dxx / 0x20xx / 0x30xx / 0x34xx / 0x70xx) */
    FUXI_CISP_CMD_CH_BUFFER_LIMIT_0D02      = 0x0D02U,
    FUXI_CISP_CMD_CH_FACE_EXTRINSICS        = 0x0D0EU,
    FUXI_CISP_CMD_CH_PARAM_1005             = 0x1005U, /* 20 B: +0x08 u32 ch, +0x0c..+0x13 u32[2] */
    FUXI_CISP_CMD_CH_PARAM_2004             = 0x2004U, /* 16 B: +0x0c u16, 0 for Apple Log and 1 otherwise */
    FUXI_CISP_CMD_TRANSFER_FUNCTION_SET     = 0x200AU, /* 16 B: +0x0c u32 FuxiH16Transfer */
    FUXI_CISP_CMD_AMBIENT_VIEWING_LEVEL_GET = 0x200BU,
    FUXI_CISP_CMD_SCALAR_200D               = 0x200DU,
    FUXI_CISP_CMD_PREPOST_LTM_CFG_SET       = 0x200EU, /* 20 B: PrePostLTMThumbnail config */
    FUXI_CISP_CMD_PREPOST_LTM_MAX_DIMS_GET  = 0x200FU, /* 16 B: +0x08 u32 ch -> +0x0c u16 max_w, +0x0e u16 max_h */
    FUXI_CISP_CMD_WSEG_THUMB_CFG_SET        = 0x2010U, /* 24 B: WSegThumbnail config */
    FUXI_CISP_CMD_WSEG_THUMB_MAX_DIMS_GET   = 0x2011U, /* 16 B: +0x08 u32 ch -> +0x0c u16 max_w, +0x0e u16 max_h */
    FUXI_CISP_CMD_STILL_FLASH_TRIGGER       = 0x3003U,
    FUXI_CISP_CMD_IPC_ENDPOINT_SET2         = 0x300CU,
    FUXI_CISP_CMD_MULTICAM_SESSION_CREATE   = 0x3400U,
    FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY  = 0x3401U, /* Exact V57AP SEL 69 opcode! */
    /* 88 B: SetGroupMasterConfiguration (H16ISP 0x24ec0a504): +0x0c u8 primary_ch, +0x14 u8 count of secondary cameras,
     * +0x18 records of 16 B: +0x00 u8 ch, +0x04 u32 outputs off, +0x08 u32 frame rate ratio, +0x0c u8 time machine */
    FUXI_CISP_CMD_MULTICAM_GROUP_MASTER_CFG = 0x3406U,
    FUXI_CISP_CMD_MULTICAM_POOL_CFG_3408    = 0x3408U, /* 20 B: +0x08 u16 grp, +0x0a u16 mask */
    FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET  = 0x3409U, /* 52 B (0x34): GetSharedRawBufferPoolInfo */
    FUXI_CISP_CMD_GDC_CALIBRATION_GET       = 0x7002U, /* GetGeometricDistortionCalibration (0x1118 B) */
    FUXI_CISP_CMD_CAMERA_VIEW_MATRIX_GET    = 0x7005U, /* GetCameraViewMatrix (0x70 B) */
};

/* Authentic V57AP H16ISP.mediacapture 0x0116 poolType enum (0x269339dd0) & FrameReceiver pools */
#define FUXI_H16_POOL_TYPE_META              0x00U /* META (0x010d +0x64, size +0x68) */
#define FUXI_H16_POOL_TYPE_PRIMARY           0x01U /* RENDERED / PrimaryScaler (0x0106 +0x14) */
#define FUXI_H16_POOL_TYPE_FD                0x02U /* FD */
#define FUXI_H16_POOL_TYPE_RAW               0x03U /* RAW (0x0106 +0x3c) */
#define FUXI_H16_POOL_TYPE_INTERMEDIATE      0x06U /* INTERMEDIATE / IntermediateTap (0x0106 +0x54) */
#define FUXI_H16_POOL_TYPE_STILL             0x07U /* CAPTURE_FULL_RES / StillImage (0x0106 +0x58) */
#define FUXI_H16_POOL_TYPE_STILL_META        0x08U /* META_CAPTURE_FULL_RES / StillMeta (0x010d +0xc4) */
#define FUXI_H16_POOL_TYPE_SECONDARY         0x09U /* RENDERED_SCL1 / SecondaryScaler (0x0106 +0x60) */
#define FUXI_H16_POOL_TYPE_STILL_YCC         0x13U /* CAPTURE_FULL_RES_YCC / StillYCC (0x0106 +0x78) */
#define FUXI_H16_POOL_TYPE_PDE_META          0x19U /* PDE_META (0x010d +0x108, size +0x10c = 0x4000) */
#define FUXI_H16_POOL_TYPE_1A                0x1AU
#define FUXI_H16_POOL_TYPE_SIFR_AUX          0x1DU /* SIFR/Aux (0x0106 +0xa0) */
#define FUXI_H16_POOL_TYPE_20                0x20U
#define FUXI_H16_POOL_TYPE_21                0x21U
#define FUXI_H16_POOL_TYPE_DEGHOST_A         0x22U
#define FUXI_H16_POOL_TYPE_23                0x23U
#define FUXI_H16_POOL_TYPE_24                0x24U
#define FUXI_H16_POOL_TYPE_25                0x25U
#define FUXI_H16_POOL_TYPE_AUX_META          0x26U /* Aux Meta (0x010d +0x140, size +0x144 = 0x4000) */
#define FUXI_H16_POOL_TYPE_DEGHOST_B         0x27U
#define FUXI_H16_POOL_TYPE_29                0x29U
#define FUXI_H16_POOL_TYPE_PREPOST_LTM_THUMB 0x2AU
#define FUXI_H16_POOL_TYPE_2C                0x2CU
#define FUXI_H16_POOL_TYPE_WSEG_THUMB        0x2DU

/* Proven 0x010d metadata pool buffer sizes (H16ISP 0x24ebc46f8..0x24ebc478c):
 *   - META/StillMeta: 'yuvf'/'yuvs' of (size / 16 + 1) x 8 with rows of whole 64 bytes. Streaming frames use
 *     FUXI_H16_META_STREAM_BYTES, still frames in a linear encoding the slots with the tone curves on top (LTM slot:
 *     0x121d0 B). The size is one for both pools (H16ISP 0x24ebb5920).
 *   - PDE/Aux Meta:   0x4000 B (16,384 B). */
#define FUXI_H16_META_BUF_SIZE               0x29000U
#define FUXI_H16_META_STREAM_BYTES           0x16000U
#define FUXI_H16_META_POOL_W                 (FUXI_H16_META_BUF_SIZE / 16U + 1U)
#define FUXI_H16_META_POOL_H                 8U
#define FUXI_H16_META_POOL_STRIDE            ((FUXI_H16_META_POOL_W * 2U + 63U) & ~63U)
#define FUXI_H16_AUX_META_BUF_SIZE           0x04000U

/* Stable pool IDs assigned per channel ((ch << 8) | ptype) so pool_type 0x00..0xFF never collides */
#define FUXI_H16_MAKE_POOL_ID(ch, ptype)    ((uint16_t)(((uint32_t)(ch) << 8) | ((uint32_t)(ptype) & 0xFFU)))
#define FUXI_H16_POOL_CH(pool_id)           (((uint32_t)(pool_id) >> 8) & 0xFFU)
#define FUXI_H16_POOL_TYPE(pool_id)         ((uint32_t)(pool_id) & 0xFFU)

/* Output colour space. The property ColorSpace (H16ISP 0x24ebb7bf4) sets four commands:
 *   value  831d 200a 2004 0a48   buffer attachments written by 0x24ebbcfa0
 *     0     0    0    1    0     BT.709
 *     1     1    0    1    0     Display P3, transfer BT.709
 *     2     2    0    1    0     BT.2020, transfer BT.709
 *     3     1    1    1    0     Display P3, HLG
 *     4     1    1    1    1     BT.2020, HLG, YCbCr BT.2020; the still image outputs keep Display P3
 *     5     2    3    0    0     BT.2020, Apple Log
 *     6     3    3    0    0     Apple Log, no primaries attachment
 * CMCapture (0x1b047cdac, 0x1b04810dc) selects 4 for the 10-bit formats of an HLG BT.2020 session. */
typedef enum FuxiH16Primaries {
    FUXI_H16_PRIMARIES_BT709     = 0,
    FUXI_H16_PRIMARIES_P3        = 1,
    FUXI_H16_PRIMARIES_BT2020    = 2,
    FUXI_H16_PRIMARIES_APPLE_LOG = 3,
} FuxiH16Primaries;

typedef enum FuxiH16Transfer {
    FUXI_H16_TRANSFER_BT709     = 0,
    FUXI_H16_TRANSFER_HLG       = 1,
    FUXI_H16_TRANSFER_APPLE_LOG = 3,
} FuxiH16Transfer;

/* YCbCr conversion of an output, +0x14 of 0x0b01 (H16ISP 0x24ebcdfec) */
typedef enum FuxiH16Ycc {
    FUXI_H16_YCC_BT601_FULL   = 0,
    FUXI_H16_YCC_BT601_VIDEO  = 1,
    FUXI_H16_YCC_BT709_VIDEO  = 2,
    FUXI_H16_YCC_BT2020_VIDEO = 4,
} FuxiH16Ycc;

/* Capture paths separating PREVIEW, VIDEO, and STILL behavior */
typedef enum FuxiH16CapturePath {
    FUXI_H16_PATH_PREVIEW = 0,
    FUXI_H16_PATH_VIDEO   = 1,
    FUXI_H16_PATH_STILL   = 2,
} FuxiH16CapturePath;

/* Selector specification entry (exact V57AP dispatch dimensions) */
typedef struct FuxiH16SelectorSpec {
    uint32_t in_scalars;
    uint32_t in_struct_size;
    uint32_t out_scalars;
    uint32_t out_struct_size;
    uint32_t flags;
} FuxiH16SelectorSpec;

/* SEL 13: GetClockInfo (16 bytes; H16ISP 0x24eb97098 / 0x24ebfe39c..0x24ebfe454:
 * {mach_absolute_time(), mach_continuous_time()} in 24 MHz Mach ticks). */
typedef struct FuxiH16ClockInfo {
    uint64_t mach_absolute;
    uint64_t mach_continuous;
} FuxiH16ClockInfo;

/* SEL 14: GetChannelInfo (156 bytes, exact V57AP layout at pChannels[ch] + 0x13ac) */
typedef struct __attribute__((packed)) FuxiH16ChannelInfo {
    uint32_t reserved0;         /* +0x00 */
    uint8_t  valid;             /* +0x04: MUST be 1 or SEL 14 returns 0xe00002e4 */
    uint8_t  pad5;              /* +0x05 */
    uint16_t sensor_id;         /* +0x06: authentic Apple V57AP sensor_id from 0x010d +0x20 */
    uint16_t field08;           /* +0x08: from 0x010d +0x14 */
    uint16_t field0a;           /* +0x0a: from 0x010d +0x18 */
    uint8_t  pad0c[8];          /* +0x0c..0x13 */
    uint8_t  nvm_prefix[16];    /* +0x14..0x23: first 16B of sensor EEPROM NVM */
    uint8_t  sensor_sn[8];      /* +0x24..0x2b: from 0x010d +0x84 */
    char     module_sn[32];     /* +0x2c..0x4b: from 0x010d +0x9e */
    char     camera_snum[19];   /* +0x4c..0x5e: from 0x010d +0x150 */
    uint8_t  field5f;           /* +0x5f: from 0x010d +0x1a (ModuleInfo Scheme-v1 gate #1) */
    uint32_t field60;           /* +0x60: from 0x010d +0x34 */
    uint8_t  focus_actuator_id; /* +0x64: from 0x010d +0x1b (ModuleInfo IntegratorID, H16ISP 0x24ec7d380) */
    uint8_t  pad65;             /* +0x65 */
    uint32_t field66;           /* +0x66: from 0x0701 +0x0c (unaligned in wire format) */
    uint16_t pad6a;             /* +0x6a */
    uint32_t has_focus_actuator;/* +0x6c: from 0x010d +0x30 & 1 */
    uint32_t field70;           /* +0x70: (uint32_t)(uint8_t)0x010d +0x3c */
    uint16_t field74;           /* +0x74: from 0x010d +0xd0 */
    uint16_t pad76;             /* +0x76 */
    uint32_t field78;           /* +0x78: from 0x010d +0xd4 */
    uint32_t field7c;           /* +0x7c: from 0x010d +0x2c */
    int32_t  field80;           /* +0x80: (int32_t)(int8_t)0x010d +0xfc */
    uint16_t field84;           /* +0x84: from 0x010d +0x9c */
    uint16_t field86;           /* +0x86: from 0x010d +0x118 */
    uint8_t  field88;           /* +0x88: from 0x010d +0x163 */
    uint8_t  pad89[3];          /* +0x89..0x8b */
    uint32_t field8c[4];        /* +0x8c..0x9b: 0x010d +0x168..+0x177 interleaved [w0,w2,w1,w3] */
} FuxiH16ChannelInfo;

/* SEL 15: GetISPInfo (24 bytes) */
typedef struct FuxiH16IspInfo {
    uint32_t total_buffers_sent;
    uint32_t total_buffers_returned;
    uint16_t reserved8;
    uint8_t  pearl_cam_present;
    uint8_t  reserved_b;
    uint32_t shmem_region1_size;
    uint32_t shmem_region0_size;
    uint8_t  flag18f;
    uint8_t  pad[3];
} FuxiH16IspInfo;

/* SEL 28 / 0x0106: SensorConfig (212 bytes = 53 words, exact H16ISP.mediacapture consumer layout) */
typedef struct FuxiH16SensorConfig {
    uint32_t words[53];
} FuxiH16SensorConfig;

/* SEL 6: ISP_SendBuffers_gated item (56 bytes, array of 1..128 items) */
typedef struct FuxiH16SendBufferItem {
    uint64_t callback;          /* +0x00: userspace IOAsyncCallback64 */
    uint64_t refcon;            /* +0x08: userspace callback context */
    uint32_t surface_id;        /* +0x10: IOSurfaceID */
    uint32_t field14;           /* +0x14 */
    uint32_t field18;           /* +0x18 */
    uint32_t field1c;           /* +0x1c */
    uint32_t pool_id;           /* +0x20: buffer pool ID */
    uint32_t pad24;             /* +0x24 */
    uint64_t kernel_surface_ptr;/* +0x28: 0 from userspace */
    uint32_t flags;             /* +0x30 */
    uint32_t pad34;             /* +0x34 */
} FuxiH16SendBufferItem;

/* SEL 10: CISP_CMD header (8 bytes, bidirectional in-place) */
typedef struct FuxiH16CispCmdHeader {
    uint32_t reserved0;         /* +0x00 */
    uint16_t opcode;            /* +0x04 */
    uint16_t status;            /* +0x06 */
} FuxiH16CispCmdHeader;

/* CISP_CMD 0x0116 pool ID descriptor (32 bytes each, starting at reply +0x10) */
typedef struct FuxiH16PoolEntry {
    uint16_t pool_type;         /* +0x00: authentic 0x269339dd0 enum (0=META, 1=PRIMARY, 2=FD, 3=RAW, 7=STILL, 8=STILL_META, 9=SECONDARY, ...) */
    uint16_t pool_id;           /* +0x02 */
    uint32_t words[7];          /* +0x04..0x1f */
} FuxiH16PoolEntry;

/* SEL 95 type=1: GetChannelCalibrationNVM LSC layout (8,476 bytes = 0x211c).
 * Proven from H16ISP.mediacapture 0x24eb8ce18 (ldrb w9,[x8]; ldrb w8,[x8,#1]) and 0x24ed226f0:
 * +0x0000 is uint8_t num_x and +0x0001 is uint8_t num_y (NOT uint16_t!). */
typedef struct __attribute__((packed)) FuxiH16CalNvmLsc {
    uint8_t  num_x;             /* +0x0000: horizontal grid nodes (1..27; Xiaomi 13 = 17) */
    uint8_t  num_y;             /* +0x0001: vertical grid nodes   (1..38; Xiaomi 13 = 13) */
    uint16_t reserved0;         /* +0x0002: 0 */
    uint32_t x_nodes[27];       /* +0x0004..+0x006f: X node sensor pixel positions */
    uint32_t y_nodes[38];       /* +0x0070..+0x0107: Y node sensor pixel positions */
    uint8_t  lsc_table[0x2010]; /* +0x0108..+0x2117: 8,208 B packed 4-ch LSC gains */
    uint16_t data_len;          /* +0x2118: active byte length inside lsc_table (<= 0x2010) */
    uint8_t  bit_depth;         /* +0x211a: gain bit depth (>= 9 for 16b/packed, <9 for 8b) */
    uint8_t  valid;             /* +0x211b: 1 = valid, else SEL 95 returns kIOReturnNoMedia */
} FuxiH16CalNvmLsc;

/* SEL 102 / CISP 0x0142: GetChannelLSCPolyCoeffs (72 bytes = 0x48, 7 x int64_t Q7.56!) */
typedef struct __attribute__((packed)) FuxiH16LscPolyCoeffs {
    uint32_t status;            /* +0x00 */
    uint16_t opcode;            /* +0x04 = 0x0142 */
    uint16_t flags;             /* +0x06 */
    uint32_t channel;           /* +0x08 */
    uint32_t config_idx;        /* +0x0c */
    int64_t  coeffs[7];         /* +0x10..+0x47: 7 x signed Q7.56 fixed-point! */
} FuxiH16LscPolyCoeffs;

/* SEL 68: CreateMultiCameraSession input (52 bytes) */
typedef struct __attribute__((packed)) FuxiH16MultiCamSessionIn {
    uint16_t num_groups;        /* +0x00: 1..3 */
    uint16_t pad02;             /* +0x02 */
    uint32_t chan_params[6];    /* +0x04..+0x1b */
    struct __attribute__((packed)) {
        uint16_t ch_mask;       /* +0x00 */
        uint16_t field2;        /* +0x02 */
        uint32_t field4;        /* +0x04 */
    } groups[3];                /* +0x1c..+0x33 */
} FuxiH16MultiCamSessionIn;

/* CISP_CMD 0x3400: MultiCam Session Create (76 bytes = 0x4c) */
typedef struct __attribute__((packed)) FuxiH16CispMultiCamCreate {
    FuxiH16CispCmdHeader hdr;   /* +0x00..+0x07: opcode = 0x3400 */
    uint16_t total_channels;    /* +0x08: popcount(union_mask) */
    uint16_t union_mask;        /* +0x0a: OR of all group masks */
    uint32_t chan_params[6];    /* +0x0c..+0x23 */
    uint16_t num_groups;        /* +0x24 */
    uint16_t pad26;             /* +0x26 */
    struct __attribute__((packed)) {
        uint16_t popcount;      /* +0x00 */
        uint16_t mask;          /* +0x02 */
        uint32_t field4;        /* +0x04 */
        uint16_t field2;        /* +0x08 */
        uint16_t pad0a;         /* +0x0a */
    } groups[3];                /* +0x28..+0x4b */
} FuxiH16CispMultiCamCreate;

/* 0x0a3f: 0x40-byte records from +0x10 up to the word at +0x790 (H16ISP 0x24ec22384) */
#define FUXI_H16_STILL_PARAM_RECS          30U

/* Encoding of a still surface and what its colour metadata depends on, from the QcomCamZeroCopyTarget */
typedef struct FuxiH16StillColor {
    uint8_t  tone;              /* QCOM_CAM_STILL_TONE_CURVE_MASK part; 0 = tone mapped */
    uint8_t  gamut;             /* QcomCamGamut */
    uint16_t lux_idx;
    uint16_t cct_k;
    uint16_t adrc_q8;           /* Gain of the tone curve, 0 = no curve */
} FuxiH16StillColor;

/* Authentic V57AP 79-slot META / STILL_META header (336 bytes = 0x150) */
#define FUXI_H16_META_MAX_SLOTS            79U
#define FUXI_H16_META_SLOT_INPUT           0U
#define FUXI_H16_META_SLOT_OUTPUT          1U
#define FUXI_H16_META_SLOT_AE              2U
#define FUXI_H16_META_SLOT_AF              3U
#define FUXI_H16_META_SLOT_AWB             4U
#define FUXI_H16_META_SLOT_ISP             7U
#define FUXI_H16_META_SLOT_TONE            8U
#define FUXI_H16_META_SLOT_OIS             13U
#define FUXI_H16_META_SLOT_LTM             19U
#define FUXI_H16_META_SLOT_MOTION_INFO     21U
#define FUXI_H16_META_SLOT_GDC             30U

/* Proven section sizes inside META / STILL_META (V57AP H16ISP.mediacapture disassembly):
 *   - Slot 0 (Shared Input):  reads through +0x3b0 (0x24ebe8088) -> 0x0400 B
 *   - Slot 1 (Shared Output): 4x1024 B RGBY histograms at +0x00c..+0x100b (0x24ebee53c..0x24ebee6b0),
 *     plus lux/rects/laKnobStatus through +0x1304 (0x24ebe19e8..0x24ebe2b54) -> 0x1320 B
 * Total active layout: 0x150 + 0x400 + 0x1320 + 0x1710 + 0xec0 + 0x550 + 0x2b00 + 0xee70 = 0x15d00 <= 0x16000.
 * The ISP, tone and LTM slots follow in still frames with a linear encoding. */
#define FUXI_H16_META_SZ_INPUT             0x0400U /* 1,024 B (through +0x3b4) */
#define FUXI_H16_META_SZ_OUTPUT            0x1320U /* 4,896 B (4 KiB hist + output meta through +0x1308) */
#define FUXI_H16_META_SZ_AE                0x1704U /* 5,892 B (ispDGain at +0x1484) */
#define FUXI_H16_META_SZ_AF                0x0EB8U /* 3,768 B */
#define FUXI_H16_META_SZ_AWB               0x054CU /* 1,356 B */
#define FUXI_H16_META_SZ_OIS               0xEE70U /* 61,040 B (510 x 0x5c Hall samples at +0x08) */
#define FUXI_H16_META_SZ_MOTION            0x2B00U /* 11,008 B */
#define FUXI_H16_META_MOTION_STRIDE        100U
#define FUXI_H16_META_SZ_ISP               0x0260U /* tone curve, black level; read through +0x258 (0x24ebdf2c8) */
#define FUXI_H16_META_SZ_TONE              0x0304U /* global tone curve, average LTM through +0x303 (0x24ebe0288) */
#define FUXI_H16_META_SZ_LTM               0x121D0U /* local curves, global LTM, sizes, read through +0x121cf (0x24ebe33d4) */
/* LTM slot: u16 valid, columns, lines, then the curves at +0x0a (bins, columns, lines); the rest behind +0x11f8a */
#define FUXI_H16_META_LTM_TAIL             0x11F8AU
#define FUXI_H16_META_LTM_COLS             12U     /* cells of LTM201 over a pass (libipebpsstriping.so) */
#define FUXI_H16_META_LTM_ROWS             9U
#define FUXI_H16_META_LTM_BINS             65U     /* as AverageLTM (0x24ebe0214); NRFV4 0x7a380 takes 33, 65 or 129 */
#define FUXI_H16_META_SZ_GDC               0x00A0U /* 160 B (optical centers through +0x97) */
#define FUXI_H16_META_OIS_SAMPLE_STRIDE    0x5CU   /* 92 B */
#define FUXI_H16_META_OIS_MAX_SAMPLES      510U
#define FUXI_H16_META_OIS_MOTION_OFF       0xB750U /* 141 motion samples behind the Hall samples */

/* Slot 1 (Shared Output) internal offsets (verified against H16ISP.mediacapture 0x24ebe19e8 / 0x24ebee504) */
#define FUXI_H16_META_OUT_OFF_WIDTH        0x0004U
#define FUXI_H16_META_OUT_OFF_HEIGHT       0x0006U
#define FUXI_H16_META_OUT_OFF_HIST_EN      0x0008U /* bHistEnabled (0=disabled; 1 requires bHistSelSrcRGBY=1) */
#define FUXI_H16_META_OUT_OFF_HIST_RGBY    0x0009U /* bHistSelSrcRGBY (0 skips G/Y -> CMCapture NULL crash!) */
#define FUXI_H16_META_OUT_OFF_HIST_BIN     0x000AU
#define FUXI_H16_META_OUT_OFF_LUX_U32      0x100CU /* V57AP Slot 1 lux value (0x24ebe1ed0) */
/* Exact V57AP Slot 1 CGRect {i32 x, i32 y, u32 w, u32 h} offsets:
 *   +0x102c/+0x104c (tag 0x55 = ValidBufferRect, 0x24ebe20f8/2aa4, unconditional fallback to +0x102c!),
 *   +0x103c (tag 0xEE = SecondaryScalerValidBufferRect, 0x24ebe2770, unconditional!),
 *   +0x1060 (tag 0xF9 = SensorRawValidBufferRect, 0x24ebe1c24),
 *   +0x1070 (tag 0xFA = SecondaryScalerSensorRawValidBufferRect, 0x24ebe264c),
 *   +0x1080 (tag 0xFB = IntermediateTapSensorRawValidBufferRect, 0x24ebe1d84) */
#define FUXI_H16_META_OUT_OFF_RECT_55_FB   0x102CU /* ValidBufferRect fallback (0x24ebe2aa4: x,y,w,h u32) */
#define FUXI_H16_META_OUT_OFF_RECT_EE      0x103CU /* SecondaryScalerValidBufferRect (0x24ebe2770) */
#define FUXI_H16_META_OUT_OFF_RECT_55_PRI  0x104CU /* ValidBufferRect primary (0x24ebe20f8: x,y,w,h u32) */
#define FUXI_H16_META_OUT_OFF_RECT_F9      0x1060U /* SensorRawValidBufferRect (0x24ebe1c24) */
#define FUXI_H16_META_OUT_OFF_RECT_FA      0x1070U /* SecondaryScalerSensorRawValidBufferRect (0x24ebe264c) */
#define FUXI_H16_META_OUT_OFF_RECT_FB      0x1080U /* IntermediateTapSensorRawValidBufferRect (0x24ebe1d84) */
#define FUXI_H16_META_OUT_OFF_RECT_16CD_EN 0x12E4U /* Gate byte for +0x12E8 (0x16C) & +0x12F8 (0x16D) */
#define FUXI_H16_META_OUT_OFF_RECT_16C     0x12E8U
#define FUXI_H16_META_OUT_OFF_RECT_16D     0x12F8U

typedef struct __attribute__((packed)) FuxiH16MetaHeader {
    uint32_t meta_version;              /* +0x00 */
    uint64_t capture_timestamp;         /* +0x04 (unaligned Mach/ISP ticks) */
    uint32_t frame_counter;             /* +0x0c */
    uint32_t total_descriptors;         /* +0x10 (<= 79) */
    uint32_t section_offsets[FUXI_H16_META_MAX_SLOTS]; /* +0x14..+0x14f */
} FuxiH16MetaHeader;

/* 64-entry hardware diagnostic ring */
typedef struct FuxiH16DiagEntry {
    uint32_t seq;
    uint16_t sel_or_op;
    uint8_t  channel;
    uint8_t  is_cisp;
    int32_t  rc;
} FuxiH16DiagEntry;

typedef struct FuxiH16DiagRing {
    uint32_t         write_idx;
    uint32_t         total_events;
    FuxiH16DiagEntry entries[FUXI_H16_DIAG_RING_SIZE];
} FuxiH16DiagRing;

/* Bounded per-opcode statistic entry (tracks unique CISP opcodes seen since boot). */
typedef struct FuxiH16OpcodeStat {
    uint16_t opcode;
    uint8_t  unhandled;
    uint8_t  last_ch;
    uint32_t count;
    uint32_t err_count;
    int32_t  last_rc;
} FuxiH16OpcodeStat;

/* Bounded recent-opcode entry (last FUXI_H16_RECENT_OPS_SIZE dispatched CISP opcodes). */
typedef struct FuxiH16RecentOp {
    uint16_t opcode;
    uint8_t  unhandled;
    uint8_t  channel;
    int32_t  rc;
} FuxiH16RecentOp;

/* Bounded unique CISP command error entry (exported via IORegistry H16CmdErrs). */
typedef struct FuxiH16CmdErrEntry {
    uint16_t opcode;
    uint16_t size;
    int32_t  rc;
    uint32_t count;
} FuxiH16CmdErrEntry;

/* Bounded unique IOConnect selector error entry (exported via IORegistry H16SelErrs). */
typedef struct FuxiH16SelErrEntry {
    uint16_t selector;
    uint16_t pad;
    int32_t  rc;
    uint32_t count;
} FuxiH16SelErrEntry;

/* Input snapshot used to synthesize an authentic 79-slot V57AP META / STILL_META buffer */
typedef struct FuxiH16MetaSnapshot {
    uint32_t              channel;
    uint32_t              isp_version;      /* As reported to H16ISP; it decides where some fields are */
    uint16_t              apple_sensor_id;
    uint8_t               cfg_idx;
    uint8_t               is_still;
    uint8_t               capture_path;     /* FuxiH16CapturePath */
    uint8_t               bayer_phase;      /* 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR */
    uint8_t               has_vcm;
    uint8_t               has_ois;
    uint8_t               flash_available;
    uint8_t               flash_fired;
    uint8_t               lsc_from_eeprom;
    uint8_t               pdaf_active;
    uint16_t              raw_width;
    uint16_t              raw_height;
    uint16_t              raw_stride;
    uint16_t              full_width;
    uint16_t              full_height;
    uint16_t              bin_h;
    uint16_t              bin_v;
    uint16_t              out_width;
    uint16_t              out_height;
    uint16_t              frame_width;      /* sensor output size of the selected format; 0 = raw_width x raw_height */
    uint16_t              frame_height;
    uint32_t              frame_w_q16;      /* part of the raw image that is the frame of the format, centred */
    uint32_t              frame_h_q16;
    int32_t               pinhole_f_q16;    /* focal length of this readout in mm Q16.16 at the reported pixel size */
    uint16_t              crop[4];          /* part of the frame in the output: x, y, w, h */
    uint16_t              sec_width;        /* second scaler output, 0 = none */
    uint16_t              sec_height;
    uint16_t              sec_crop[4];
    uint16_t              zoom_q8;
    uint16_t              strobe_current_ma;
    uint16_t              strobe_cct_k;
    uint16_t              af_mode;
    uint16_t              ae_metering_mode;
    uint16_t              color_bias[4];    /* hiRg, hiBg, loRg, loBg */
    uint32_t              frame_seq;
    uint32_t              fps_q8;
    uint32_t              readout_time_us;
    uint32_t              black_level10;
    uint32_t              sphere_mode;
    uint32_t              sphere_status;
    uint32_t              exp_bias_tag;
    uint32_t              manual_ae_tag;
    uint32_t              manual_focus_tag;
    uint32_t              af_now_tag;
    uint16_t              af_win[16][4];
    uint16_t              af_win_cnt;
    uint32_t              manual_awb_tag;
    uint8_t               bracketing_active;
    uint8_t               bracketing_count;
    uint8_t               bracketing_last;
    uint8_t               bracketing_pre;
    uint8_t               sync_is_primary;  /* Slot 0 +0x153: SynchronizedStreamsIsPrimaryStream */
    uint32_t              sync_word;        /* Slot 0 +0x1F8: bit31=valid | [27:24]=cnt | [23:0]=CaptureID */
    uint8_t               sync_primary_ch;  /* Sync group primary channel index */
    uint8_t               sync_af_ch;       /* Channel of the group the autofocus recommends */
    FuxiH16StillColor     color;            /* Encoding of a still frame */
    uint8_t               pad_sync[3];
    uint64_t              capture_ts;
    uint64_t              torch_on_ts;
    uint64_t              torch_off_ts;
    uint64_t              preflash_on_ts;
    uint64_t              preflash_off_ts;
    QcomCamSensorId       phys_sensor;
    QcomCamera3ATelemetry t3a;
    QcomCamAfState        af;
    QcomCamEepromCal      eeprom;
    QcomCamOisHallBatch   hall;       /* timestamp_ns holds mach absolute ticks */
    QcomCamMotionBatch    motion;     /* timestamp_ns holds mach absolute ticks */
} FuxiH16MetaSnapshot;

/* Backend callback table bridging pure-C FuxiH16Controller to QcomCameraDarwin / host mocks. */
typedef struct FuxiH16Ops {
    void *ctx;
    int      (*channel_probed)(void *ctx, uint32_t ch, uint32_t *out_chip_id);
    int      (*get_eeprom)(void *ctx, QcomCamSensorId sid, QcomCamEepromCal *out);
    int      (*get_lsc)(void *ctx, QcomCamSensorId sid, QcomCamLscTable *out);

    int      (*start_stream)(void *ctx, uint32_t stream_idx, QcomCamModeId mode);
    void     (*stop_stream)(void *ctx, uint32_t stream_idx);
    int      (*set_mode)(void *ctx, uint32_t stream_idx, QcomCamModeId mode);

    int      (*set_focus_auto)(void *ctx, uint32_t stream_idx, int auto_enable);
    int      (*set_focus_dac)(void *ctx, uint32_t stream_idx, uint16_t dac);
    int      (*set_af_roi)(void *ctx, uint32_t stream_idx, const QcomCamAfRoi *roi);
    int      (*update_face_roi)(void *ctx, uint32_t stream_idx, const QcomCamAfRoi *roi, int present);
    int      (*trigger_af)(void *ctx, uint32_t stream_idx);
    int      (*hint_af)(void *ctx, uint32_t stream_idx);
    int      (*capture_stills)(void *ctx, uint32_t stream_idx, const QcomCamStillFrame *frames, uint32_t count);
    int      (*frame_exposure)(void *ctx, uint32_t stream_idx, uint64_t sof_qtimer, QcomCamAePending *out);

    int      (*set_ae_auto)(void *ctx, uint32_t stream_idx, int auto_enable);
    int      (*set_ae_lock)(void *ctx, uint32_t stream_idx, int lock);
    int      (*set_ae_bias)(void *ctx, uint32_t stream_idx, int32_t bias_ev_q8);
    int      (*set_ae_roi)(void *ctx, uint32_t stream_idx, const QcomCamAeRoi *roi);
    int      (*set_ae_metering)(void *ctx, uint32_t stream_idx, QcomCamAeMeterMode mode);
    int      (*set_ae_max_gain)(void *ctx, uint32_t stream_idx, uint32_t max_gain_q8);
    int      (*set_manual_ae)(void *ctx, uint32_t stream_idx, uint64_t shutter_ns, uint32_t again_q8);

    int      (*set_awb_lock)(void *ctx, uint32_t stream_idx, int lock);
    int      (*set_wb_auto)(void *ctx, uint32_t stream_idx, int auto_enable);
    int      (*set_manual_awb)(void *ctx, uint32_t stream_idx, uint32_t r_q12, uint32_t g_q12, uint32_t b_q12);

    int      (*set_ois_mode)(void *ctx, uint32_t stream_idx, QcomCamOisMode mode);
    int      (*set_ois_gyro_role)(void *ctx, uint32_t stream_idx, int is_master);
    int      (*read_ois_hall)(void *ctx, uint32_t stream_idx, QcomCamOisHallBatch *out);
    int      (*read_motion)(void *ctx, uint32_t stream_idx, QcomCamMotionBatch *out);
    int      (*set_eis_enable)(void *ctx, uint32_t stream_idx, int enable);

    int      (*set_frame_skip)(void *ctx, uint32_t stream_idx, uint32_t ratio);
    int      (*set_rate_ratio)(void *ctx, uint32_t stream_idx, uint32_t ratio);
    int      (*set_isp_quality)(void *ctx, uint32_t stream_idx, QcomCamIspQuality quality);

    int      (*flash_available)(void *ctx);
    int      (*set_flash_mode)(void *ctx, uint32_t stream_idx, uint32_t flash_mode);
    int      (*set_torch_cct)(void *ctx, uint32_t level_milli, uint32_t warm_permille);
    void     (*notify_strobe_prop)(void *ctx, int enabled);

    int      (*get_3a_telemetry)(void *ctx, uint32_t stream_idx, QcomCamera3ATelemetry *out);
    int      (*get_focus_state)(void *ctx, uint32_t stream_idx, QcomCamAfState *out);
    int      (*get_pdaf_telemetry)(void *ctx, uint32_t stream_idx, uint8_t *out_pd_active);

    uint64_t (*now_abs_ns)(void *ctx);
    uint64_t (*now_cont_ns)(void *ctx);
    uint64_t (*qtimer_ns_to_abs)(void *ctx, uint64_t qtimer_ns); /* mach absolute ticks */
} FuxiH16Ops;

typedef struct FuxiH16PropEntry {
    uint32_t prop_id;
    uint32_t value;
    uint8_t  valid;
    uint8_t  pad[3];
} FuxiH16PropEntry;

/* Complete per-channel runtime state (heap-allocated inside FuxiH16Controller). */
typedef struct FuxiH16ChState {
    uint32_t         selected_cfg;
    uint32_t         setfile_size;
    uint32_t         backing_stream;     /* Stream index (0..3) */
    QcomCamModeId    base_mode;          /* User/FPS selected mode before zoom override */
    QcomCamModeId    active_mode;        /* Currently programmed hardware sensor mode */
    uint8_t          capture_path;       /* FuxiH16CapturePath */
    uint16_t         zoom_q8;            /* Current zoom factor in Q8 (256 = 1.0x) */
    uint16_t         crop[4];            /* Active 0x0801 crop {x, y, w, h} */
    uint32_t         out_w;              /* Last 0x0b01 output width */
    uint32_t         out_h;              /* Last 0x0b01 output height */
    uint32_t         out_fmt;            /* Last 0x0b01 pixelFormatId */
    uint32_t         out_ycc;            /* Last 0x0b01 FuxiH16Ycc */
    uint32_t         max_fps_q8;         /* Last 0x0208 max FPS (Q24.8) */
    uint32_t         min_fps_q8;         /* Last 0x020a min FPS (Q24.8) */
    uint32_t         frame_skip;         /* Last 0x013c ratio */
    uint32_t         secondary_ratio;    /* 0x3406 PrimaryToSecondaryFrameRateRatio; 0 for the primary camera */
    uint8_t          outputs_off;        /* 0x3406 StreamingOutputsEnabled = false: statistics only */

    /* AF state */
    uint16_t         af_mode;            /* 0x8409: 0=WeightedSum, 1=Matrix */
    uint8_t          af_continuous;      /* 0x840f */
    uint8_t          af_assist;          /* 0x0400 */
    uint32_t         af_now_tag;         /* 0x8408, 0x8415 */
    uint16_t         af_win[16][4];      /* 0x841b, 0x841c: x, y, width, height in thousandths */
    uint16_t         af_win_cnt;
    uint32_t         manual_focus_tag;   /* 0x0702 */
    uint16_t         manual_focus_dac;   /* 0x0702 */
    uint16_t         pad_af;
    uint32_t         aps_mode;           /* 0x0784/0x0785 APSMode (0..8) */

    /* AE state */
    uint8_t          ae_enabled;         /* 0x0200/0x0201 */
    uint8_t          ae_locked;          /* 0x0226/0x0227 */
    uint8_t          ae_metering_mode;   /* 0x8206 */
    uint8_t          wait_for_ae_still;  /* 0x0122 prop 0x053f */
    uint8_t          ae_matrix_meta_en;  /* 0x820b: 0=disable, 1=enable */
    uint8_t          pad_ae_meta;
    uint16_t         lsc_ideal_pct;      /* 0x0a4e: LSC idealPct (e.g. 100) */
    int16_t          exp_bias_q8;        /* EV in Q7.8, from 0x0204 */
    uint16_t         ae_range_lo;        /* 0x0235 */
    uint16_t         ae_range_hi;        /* 0x0237 */
    uint16_t         pad_ae;
    uint32_t         ae_max_gain_q8;     /* 0x020c */
    uint32_t         ae_max_integ_us;    /* 0x020e, 0 = not set */
    uint32_t         exp_bias_tag;       /* 0x0204 */
    uint32_t         manual_ae_tag;      /* 0x023c */

    /* AWB / Color state */
    uint8_t          awb_locked;         /* 0x030f/0x0310 */
    uint8_t          lsc_color_locked;   /* 0x0a2b/0x0a2c/0x0a32 */
    uint16_t         color_bias[4];      /* 0x0805/0x0808 */
    uint32_t         manual_awb_tag;     /* 0x0312 */
    uint32_t         transfer;           /* 0x200a FuxiH16Transfer */
    uint8_t          primaries;          /* 0x831d FuxiH16Primaries */
    uint8_t          bt2020_outputs;     /* 0x0a48 */
    uint16_t         param_2004;         /* 0x2004 */

    /* OIS / Sphere / EIS state */
    uint32_t         sphere_mode;        /* 0x0743 enum */
    QcomCamOisMode   ois_mode;           /* Mapped QcomCamOisMode */
    uint8_t          ois_extended_stroke;/* 0x0137 */
    uint8_t          eis_enabled;        /* 0x0122 prop 0x090a / 0x0809 */
    uint8_t          pad_ois[2];
    int16_t          ois_actuator[2];    /* 0x074a */
    int32_t          ois_pos[2];         /* 0x0740 */

    /* Flash / Strobe / Torch state */
    uint8_t          strobe_flags[2];    /* 0x0629 / 0x062a */
    uint8_t          strobe_armed;       /* 0x0629 */
    uint8_t          flash_armed;        /* 0x0234 / 0x024a */
    uint32_t         torch_level_milli;  /* 0x0603 / 0x0612 */
    uint32_t         torch_warm_permille;/* 0x0606 (default 500) */
    uint16_t         torch_cool_current; /* 0x0607 reply +0x0c */
    uint16_t         torch_warm_current; /* 0x0607 reply +0x0e */
    uint64_t         torch_on_ts;
    uint64_t         torch_off_ts;
    uint64_t         preflash_on_ts;
    uint64_t         preflash_off_ts;

    /* Still / Bracket state */
    uint16_t         still_pending_frames;
    uint16_t         still_capture_tag;
    uint8_t          still_use_flash;
    uint8_t          still_pools_active;
    uint8_t          still_params_loaded;
    uint8_t          bracketing_total;
    uint8_t          bracketing_idx;
    uint8_t          prebracket;         /* 0x0a3f lists an EV0 frame that precedes the bracket */
    uint8_t          still_rec_cnt;      /* Records of 0x0a3f, index of the first bracketed frame in them */
    uint8_t          still_rec_first;
    uint8_t          still_rec_tone[FUXI_H16_STILL_PARAM_RECS]; /* QCOM_CAM_STILL_TONE_* of every record */
    uint8_t          last_flash_fired;
    uint16_t         last_strobe_ma;
    uint16_t         last_strobe_cct;
    uint16_t         pad_still;

    /* Per-channel timing, handshake state & 0x0122 property store */
    uint32_t         meta_section_mask;  /* 0x0126: bitmask of enabled metadata sections */
    uint32_t         stream_prep_0157;   /* 0x0157: per-channel stream prepare arg */
    uint32_t         param_1005[2];      /* 0x1005: per-channel parameters */
    uint32_t         primary_frame_skip; /* 0x016f: SetPrimaryFrameSkip ratio */
    uint16_t         rect_0815[4];       /* 0x0815: rect/window SET */
    uint8_t          desk_view_en;       /* 0x0a50: SetDeskViewEnabled */
    uint8_t          rect_0815_flag;     /* 0x0815: bit 31 flag of +0x08 */
    uint8_t          sbs_enabled;        /* 0x013b: EnableSBS */
    uint8_t          pfl_saved;          /* 0x0165 / 0x0166 */
    uint64_t         stream_start_abs;
    uint64_t         stream_total_abs;
    uint32_t         motion_rate_hz;     /* 0x0122 prop 0x090a */
    uint32_t         last_sync_seq;      /* Last SynchronizedStreamsCaptureID emitted for ch */
    FuxiH16PropEntry props[FUXI_H16_MAX_PROPS_PER_CH];
} FuxiH16ChState;

/* Position of a rear camera in the wide camera and its focal length, from the factory calibration of this phone. The file is
 * written by scripts/stage-cmcapture-v57.py --driver-calibration of UniXNU-fuxi: four words (magic, version 1, length and
 * sum of the words that follow) and one record each for the wide, the ultra wide and the telephoto camera. */
#define FUXI_H16_CALIBRATION_MAGIC   0x434C5846U /* "FXLC" */
#define FUXI_H16_CALIBRATION_LENSES  3U
#define FUXI_H16_CALIBRATION_HEADER  16U
typedef struct FuxiH16LensCalibration {
    int32_t  focal_q16;     /* mm Q16.16 */
    uint32_t pad;
    uint64_t pose[12];      /* 3x4 [R | t] row by row, IEEE-754 float64, mm */
} FuxiH16LensCalibration;
#define FUXI_H16_CALIBRATION_BYTES \
    (FUXI_H16_CALIBRATION_HEADER + FUXI_H16_CALIBRATION_LENSES * (uint32_t)sizeof(FuxiH16LensCalibration))

typedef struct FuxiH16Controller {
    FuxiH16Ops       ops;
    uint32_t         platform_id;
    uint32_t         isp_version;
    uint32_t         isp_revision;
    uint32_t         num_channels;
    uint8_t          tele_enabled;       /* Default 0 on plat=0x63, 1 on 0x61/0x62/0x45/0x42 */
    uint8_t          tele_too_close;     /* The subject is nearer than the telephoto can focus */
    uint8_t          tele_too_dark;      /* The scene is too dark for the telephoto */
    uint8_t          has_calibration;    /* calibration[] is valid */
    FuxiH16LensCalibration calibration[FUXI_H16_CALIBRATION_LENSES];
    uint8_t          front_af_dt;        /* SEL 83 DT /product/camera/front-auto-focus */
    uint8_t          preloaded_dt;       /* SEL 15 +0x14 DT /arm-io/isp/pre-loaded */
    uint8_t          powered_on;
    uint8_t          firmware_loaded;
    uint8_t          strobe_state;
    uint8_t          lidar_state;
    uint8_t          multicam_active;
    uint32_t         power_ref_count;
    uint32_t         power_up_count;
    uint64_t         power_on_time_ns;
    uint32_t         active_sensor_mask;
    uint32_t         streaming_mask;
    uint32_t         reserved_mask;
    uint16_t         multicam_union_mask;
    uint16_t         multicam_num_groups;
    uint16_t         multicam_group_masks[3];
    uint8_t          multicam_group_primary[3]; /* Primary channel per sync group (0x3406 / 0x013a) */
    uint8_t          pad_mc_pri;
    uint32_t         multicam_group_sync_seq[3];/* Shared 24-bit SynchronizedStreamsCaptureID per group */
    uint8_t          last_cmd_unhandled; /* 1 if last send_command hit default: */
    uint8_t          last_cmd_ch;        /* diag_ch (0..5 or 0xFF) for last send_command */
    uint32_t         face_extrinsics[3];
    uint8_t          work_proc_desc[24]; /* SEL 40 stored descriptor */
    uint32_t         stream_owner_ch[QCOM_CAM_ACTIVE_STREAMS]; /* 0xFF = free */
    FuxiH16ChState   ch[FUXI_H16_MAX_CHANNELS];
    FuxiH16DiagRing  diag;
    uint32_t         opcode_hist_count;
    uint32_t         opcode_hist_overflow;
    uint32_t         recent_op_write_idx;
    uint32_t         recent_op_total;
    uint32_t         cmd_fail_count;
    uint32_t         ext_fail_count;
    FuxiH16OpcodeStat  opcode_hist[FUXI_H16_OPCODE_HIST_SIZE];
    FuxiH16RecentOp    recent_ops[FUXI_H16_RECENT_OPS_SIZE];
    uint32_t           cmd_err_count;
    uint32_t           sel_err_count;
    FuxiH16CmdErrEntry cmd_errs[FUXI_H16_ERR_LIST_SIZE];
    FuxiH16SelErrEntry sel_errs[FUXI_H16_ERR_LIST_SIZE];
} FuxiH16Controller;

#ifdef __cplusplus
#define FUXI_H16_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#else
#define FUXI_H16_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16ClockInfo) == 16U, "FuxiH16ClockInfo must be 16 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16ChannelInfo) == 156U, "FuxiH16ChannelInfo must be 156 bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, valid) == 0x04U, "ChannelInfo.valid offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, sensor_id) == 0x06U, "ChannelInfo.sensor_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, nvm_prefix) == 0x14U, "ChannelInfo.nvm_prefix offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, sensor_sn) == 0x24U, "ChannelInfo.sensor_sn offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, module_sn) == 0x2CU, "ChannelInfo.module_sn offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, camera_snum) == 0x4CU, "ChannelInfo.camera_snum offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field5f) == 0x5FU, "ChannelInfo.field5f offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field60) == 0x60U, "ChannelInfo.field60 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, focus_actuator_id) == 0x64U, "ChannelInfo.focus_actuator_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field66) == 0x66U, "ChannelInfo.field66 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, has_focus_actuator) == 0x6CU, "ChannelInfo.has_focus_actuator offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field70) == 0x70U, "ChannelInfo.field70 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field74) == 0x74U, "ChannelInfo.field74 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field78) == 0x78U, "ChannelInfo.field78 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field7c) == 0x7CU, "ChannelInfo.field7c offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field80) == 0x80U, "ChannelInfo.field80 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field84) == 0x84U, "ChannelInfo.field84 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field86) == 0x86U, "ChannelInfo.field86 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field88) == 0x88U, "ChannelInfo.field88 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field8c) == 0x8CU, "ChannelInfo.field8c offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16IspInfo) == 24U, "FuxiH16IspInfo must be 24 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16SensorConfig) == 212U, "FuxiH16SensorConfig must be 212 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16SendBufferItem) == 56U, "FuxiH16SendBufferItem must be 56 bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, surface_id) == 0x10U, "SendBufferItem.surface_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, pool_id) == 0x20U, "SendBufferItem.pool_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, flags) == 0x30U, "SendBufferItem.flags offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16CispCmdHeader) == 8U, "FuxiH16CispCmdHeader must be 8 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16PoolEntry) == 32U, "FuxiH16PoolEntry must be 32 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16CalNvmLsc) == 8476U, "FuxiH16CalNvmLsc must be 8476 (0x211c) bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, x_nodes) == 0x0004U, "CalNvmLsc.x_nodes offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, y_nodes) == 0x0070U, "CalNvmLsc.y_nodes offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, lsc_table) == 0x0108U, "CalNvmLsc.lsc_table offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, data_len) == 0x2118U, "CalNvmLsc.data_len offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, bit_depth) == 0x211AU, "CalNvmLsc.bit_depth offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16CalNvmLsc, valid) == 0x211BU, "CalNvmLsc.valid offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16LscPolyCoeffs) == 72U, "FuxiH16LscPolyCoeffs must be 72 bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16LscPolyCoeffs, coeffs) == 0x10U, "LscPolyCoeffs.coeffs offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16MultiCamSessionIn) == 52U, "FuxiH16MultiCamSessionIn must be 52 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16CispMultiCamCreate) == 76U, "FuxiH16CispMultiCamCreate must be 76 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16MetaHeader) == 0x150U, "FuxiH16MetaHeader must be 336 (0x150) bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16MetaHeader, capture_timestamp) == 0x04U, "MetaHeader.capture_timestamp offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16MetaHeader, frame_counter) == 0x0CU, "MetaHeader.frame_counter offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16MetaHeader, total_descriptors) == 0x10U, "MetaHeader.total_descriptors offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16MetaHeader, section_offsets) == 0x14U, "MetaHeader.section_offsets offset");

/* ---- Pure-C ABI & Mapping Helpers ---- */
const FuxiH16SelectorSpec *fuxi_h16_selector_spec(uint32_t selector);

/* Map H16 channel (0..5) -> physical sensor & dedicated 1:1 hardware stream (0..3, ZERO rear eviction). */
int      fuxi_h16_channel_to_sensor(uint32_t ch, QcomCamSensorId *out_sensor, uint32_t *out_stream_idx);

/* Authentic V57AP / Pro Apple sensor_id lookup for channel ch under platform plat_id. */
uint16_t fuxi_h16_apple_sensor_id(uint32_t ch);

/* Default h16-tele enablement for platform (0 on V57AP 0x63, 1 on 0x61/0x62/0x45/0x42). */
uint32_t fuxi_h16_platform_default_tele(uint32_t plat_id);

/* Map Apple H16 platform ID to verified V57AP ISP (version, revision) pair. */
void     fuxi_h16_platform_isp_ver_rev(uint32_t plat_id, uint32_t *out_ver, uint32_t *out_rev);

/* Map dense H16 config index (0..numConfigs-1) -> valid QcomCamModeId for channel ch. */
uint32_t fuxi_h16_channel_num_configs(uint32_t ch, uint32_t probed);
int      fuxi_h16_config_to_mode(uint32_t ch, uint32_t cfg_idx, QcomCamModeId *out_mode);

/* Select best official mode from PR #5's 27-mode matrix for requested FPS/dims/still flag. */
QcomCamModeId fuxi_h16_select_mode_for_fps(QcomCamSensorId sid, uint32_t fps, int is_still,
                                           uint32_t out_w, uint32_t out_h);

/* Map V57AP 0x0743 SphereMode enum -> QcomCamOisMode. */
QcomCamOisMode fuxi_h16_sphere_mode_to_ois(uint32_t sphere_mode);

/* ---- SEL 14 / 0x010d / SEL 28 / 0x0106 / SEL 95 / SEL 102 / 0x0116 Builders ---- */
int      fuxi_h16_fill_channel_info(uint32_t ch, uint32_t probed, uint32_t chip_id,
                                    const QcomCamEepromCal *eeprom, FuxiH16ChannelInfo *out);

uint16_t fuxi_h16_fill_ch_info_cmd(uint32_t ch, uint32_t probed, uint32_t chip_id,
                                   const QcomCamEepromCal *eeprom, uint8_t *buf, uint32_t size);

int      fuxi_h16_fill_sensor_config(uint32_t ch, uint32_t cfg_idx, FuxiH16SensorConfig *out);
uint16_t fuxi_h16_fill_sensor_config_cmd(uint32_t ch, uint32_t cfg_idx, uint32_t probed,
                                         uint8_t *buf, uint32_t size);

uint32_t fuxi_h16_build_pool_reply(uint32_t ch, FuxiH16PoolEntry *entries, uint32_t max_entries);

/* SEL 95 type=1: Build 8,476-byte LSC calibration NVM payload from 17x13 factory EEPROM mesh. */
int      fuxi_h16_fill_cal_nvm_lsc(uint32_t ch, uint32_t probed, const QcomCamLscTable *lsc,
                                   FuxiH16CalNvmLsc *out);

/* SEL 102 / 0x0142: Build 72-byte LSC polynomial reply (7 x int64_t Q7.56, pure integer). */
int      fuxi_h16_fill_lsc_poly_from_lsc(uint32_t ch, uint32_t cfg_idx, uint32_t probed,
                                         const QcomCamLscTable *lsc, uint8_t out_72[72]);
int      fuxi_h16_fill_lsc_poly(uint32_t ch, uint32_t cfg_idx, uint32_t probed, uint8_t out_72[72]);

/* SEL 68 -> 0x3400 converter (pure integer popcount & validation). */
int      fuxi_h16_build_multicam_create(const FuxiH16MultiCamSessionIn *in,
                                        FuxiH16CispMultiCamCreate *out);

/* ---- Authentic 79-Slot V57AP META / STILL_META Writer (strictly bounds-checked) ---- */
size_t   fuxi_h16_write_meta_buffer(uint8_t *buf, size_t buf_len, const FuxiH16MetaSnapshot *snap);

/* ---- 64-Entry Diagnostic Ring ---- */
void     fuxi_h16_diag_record(FuxiH16DiagRing *ring, uint16_t sel_or_op, uint8_t channel,
                              uint8_t is_cisp, int32_t rc);
uint32_t fuxi_h16_diag_snapshot(const FuxiH16DiagRing *ring, FuxiH16DiagEntry *out_entries,
                                uint32_t max_entries);
uint32_t fuxi_h16_format_diag_summary(const FuxiH16Controller *ctrl, char *out, size_t out_len);
uint32_t fuxi_h16_format_ops_chunk(const FuxiH16Controller *ctrl, uint32_t start_idx,
                                   uint32_t *out_next_idx, char *out, size_t out_len);
void     fuxi_h16_record_cmd_err(FuxiH16Controller *ctrl, uint16_t opcode, uint32_t size, int32_t rc);
void     fuxi_h16_record_sel_err(FuxiH16Controller *ctrl, uint16_t selector, int32_t rc);
uint32_t fuxi_h16_format_cmd_errs(const FuxiH16Controller *ctrl, char *out, size_t out_len);
uint32_t fuxi_h16_format_sel_errs(const FuxiH16Controller *ctrl, char *out, size_t out_len);
uint16_t fuxi_h16_fill_shared_raw_pool_info(const FuxiH16Controller *ctrl, uint8_t *buf, uint32_t size);

/* ---- Pure-C V57AP Protocol Controller (tested end-to-end on host + used in kernel) ---- */
/* Takes the content of a calibration file. Returns 0, or -1 for a file that is not one. */
int      fuxi_h16_ctrl_set_calibration(FuxiH16Controller *ctrl, const uint8_t *data, size_t len);
void     fuxi_h16_ctrl_init(FuxiH16Controller *ctrl, uint32_t plat_id, int tele_override,
                            const FuxiH16Ops *ops);
int32_t  fuxi_h16_ctrl_power_on(FuxiH16Controller *ctrl, uint32_t *out_epoch);
int32_t  fuxi_h16_ctrl_power_off(FuxiH16Controller *ctrl);
int32_t  fuxi_h16_ctrl_start_camera(FuxiH16Controller *ctrl, uint32_t ch_mask);
int32_t  fuxi_h16_ctrl_stop_camera(FuxiH16Controller *ctrl, uint32_t ch_mask);
int32_t  fuxi_h16_ctrl_create_multicam(FuxiH16Controller *ctrl, const FuxiH16MultiCamSessionIn *in);
int32_t  fuxi_h16_ctrl_destroy_multicam(FuxiH16Controller *ctrl);
int32_t  fuxi_h16_ctrl_send_command(FuxiH16Controller *ctrl, uint32_t client_type,
                                    uint32_t client_sync_epoch, uint8_t *buf, uint32_t size,
                                    uint16_t *out_cisp_status);
uint32_t fuxi_h16_ctrl_active_stream(const FuxiH16Controller *ctrl, uint32_t ch);
int      fuxi_h16_ctrl_ch_wants_still(const FuxiH16Controller *ctrl, uint32_t ch,
                                      uint32_t pool_type, int *out_use_flash,
                                      uint32_t *out_warm_permille);
/* Colour space of a buffer of the channel, as the attachments of H16ISP 0x24ebbcfa0 describe it */
void     fuxi_h16_ctrl_color_space(const FuxiH16Controller *ctrl, uint32_t ch, uint32_t pixel_fmt, uint32_t width,
                                   int is_still, QcomCamColorSpace *out);
void     fuxi_h16_ctrl_record_still_result(FuxiH16Controller *ctrl, uint32_t ch,
                                           uint32_t flash_fired, uint32_t strobe_ma,
                                           uint32_t strobe_cct);
size_t   fuxi_h16_ctrl_fill_meta(FuxiH16Controller *ctrl, uint32_t ch, uint32_t frame_seq,
                                 uint8_t is_still, uint16_t out_w, uint16_t out_h, uint16_t sec_w, uint16_t sec_h,
                                 uint64_t sof_qtimer, const FuxiH16StillColor *color,
                                 uint8_t *meta_buf, size_t meta_len);

#ifdef __cplusplus
}
#endif

#endif /* FUXI_APPLE_H16_ABI_H */
