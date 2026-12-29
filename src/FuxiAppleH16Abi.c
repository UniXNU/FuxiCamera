/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FuxiAppleH16Abi.c - Pure-C V57AP iOS 27.0.1 (24A446) AppleH16CamIn binary ABI,
 * 212 B SensorConfig, 16-field 0x010d/SEL 14, 8,476 B SEL 95 LSC NVM, 7x int64
 * Q7.56 SEL 102 LSC polynomial fit, authentic 79-slot META/STILL_META writer,
 * 64-entry diag ring, and full CISP control + seamless 3.2x Tele zoom engine.
 *
 * Strictly pure freestanding C11 (-Oz -Wall -Wextra -Werror -mgeneral-regs-only):
 * ZERO float, double, or NEON instructions; every static const table uses
 * QCOM_CAM_RO_DATA (__DATA,__firmware) so __TEXT,__const == 0 B.
 */
#include "FuxiAppleH16Abi.h"
#include "QcomCamIsp.h"
#include <string.h>

/* ---- Unaligned little-endian wire helpers (pure integer, UBSan safe) ---- */
static inline void wr_u8(uint8_t *base, size_t off, uint8_t v)
{
    base[off] = v;
}

static inline void wr_u16(uint8_t *base, size_t off, uint16_t v)
{
    memcpy(base + off, &v, sizeof(v));
}

static inline void wr_i16(uint8_t *base, size_t off, int16_t v)
{
    memcpy(base + off, &v, sizeof(v));
}

static inline void wr_u32(uint8_t *base, size_t off, uint32_t v)
{
    memcpy(base + off, &v, sizeof(v));
}

static inline void wr_i32(uint8_t *base, size_t off, int32_t v)
{
    memcpy(base + off, &v, sizeof(v));
}

static inline void wr_u64(uint8_t *base, size_t off, uint64_t v)
{
    memcpy(base + off, &v, sizeof(v));
}

static inline uint16_t rd_u16(const uint8_t *base, size_t off)
{
    uint16_t v = 0U;
    memcpy(&v, base + off, sizeof(v));
    return v;
}

static inline int16_t rd_i16(const uint8_t *base, size_t off)
{
    int16_t v = 0;
    memcpy(&v, base + off, sizeof(v));
    return v;
}

static inline uint32_t rd_u32(const uint8_t *base, size_t off)
{
    uint32_t v = 0U;
    memcpy(&v, base + off, sizeof(v));
    return v;
}

static inline int32_t rd_i32(const uint8_t *base, size_t off)
{
    int32_t v = 0;
    memcpy(&v, base + off, sizeof(v));
    return v;
}

static uint16_t popcount16(uint16_t x)
{
    uint16_t n = 0U;
    while (x != 0U) {
        n = (uint16_t)(n + (x & 1U));
        x >>= 1;
    }
    return n;
}

/* Exact 117-entry V57AP (24A446) AppleH16CamInUserClient dispatch dimensions. */
static const FuxiH16SelectorSpec kFuxiH16Selectors[FUXI_H16_SELECTOR_COUNT] QCOM_CAM_RO_DATA = {
    /*   0 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*   1 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*   2 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*   3 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* Open */
    /*   4 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* Close */
    /*   5 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetPoweredOnAndSyncEpoch */
    /*   6 */ { 0U, FUXI_H16_VAR_STRUCT, 0U, 0U,                  FUXI_H16_SEL_FLAG_ASYNC },/* SendBuffers */
    /*   7 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* LoadFirmware */
    /*   8 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* LoadSetfile */
    /*   9 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* ForgetFirmware */
    /*  10 */ { 4U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SendCommand */
    /*  11 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PowerOnCamera */
    /*  12 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PowerOffCamera */
    /*  13 */ { 0U, 0U,                  0U, 16U,                 FUXI_H16_SEL_FLAG_NONE }, /* GetClockInfo */
    /*  14 */ { 1U, 0U,                  0U, 156U,                FUXI_H16_SEL_FLAG_NONE }, /* GetChannelInfo */
    /*  15 */ { 0U, 0U,                  0U, 24U,                 FUXI_H16_SEL_FLAG_NONE }, /* GetISPInfo */
    /*  16 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  17 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  18 */ { 0U, 52U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  19 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  20 */ { 1U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetSetfileSize */
    /*  21 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* Enable/DisableSensor */
    /*  22 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  23 */ { 0U, 16U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  24 */ { 1U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SelectBestMIPIFreq */
    /*  25 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  26 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  27 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  28 */ { 2U, 0U,                  0U, 212U,                FUXI_H16_SEL_FLAG_NONE }, /* GetChannelSensorConfig */
    /*  29 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetBestMIPIFreq */
    /*  30 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  31 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  32 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  33 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* FlushInactiveDART */
    /*  34 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetISPVersion */
    /*  35 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetISPRevision */
    /*  36 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetNumChannels */
    /*  37 */ { 4U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* LoadDataFile */
    /*  38 */ { 0U, 968U,                0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  39 */ { 0U, 1144U,               0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  40 */ { 0U, 24U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* RegisterFWWorkProcessor */
    /*  41 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  42 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  43 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  44 */ { 1U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  45 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  46 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  47 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  48 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* ReserveChannel */
    /*  49 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* ReleaseChannel */
    /*  50 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  51 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  52 */ { 3U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PPMAdmissionCheck */
    /*  53 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PPMActivityStopped */
    /*  54 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* StartCamera */
    /*  55 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* StopCamera */
    /*  56 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* CopySetfile */
    /*  57 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetFlagCCD */
    /*  58 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  59 */ { 1U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  60 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  61 */ { 0U, 0U,                  0U, 3028U,               FUXI_H16_SEL_FLAG_NONE },
    /*  62 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  63 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  64 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  65 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  66 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* EnableS2R */
    /*  67 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  68 */ { 0U, 52U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* CreateMultiCamSession */
    /*  69 */ { 0U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* DestroyMultiCamSession */
    /*  70 */ { 1U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  71 */ { 1U, 0U,                  0U, 132U,                FUXI_H16_SEL_FLAG_NONE },
    /*  72 */ { 1U, 132U,                0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  73 */ { 2U, 0U,                  0U, 24U,                 FUXI_H16_SEL_FLAG_NONE },
    /*  74 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  75 */ { 3U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  76 */ { 0U, 0U,                  0U, 40U,                 FUXI_H16_SEL_FLAG_NONE },
    /*  77 */ { 1U, 0U,                  0U, 584U,                FUXI_H16_SEL_FLAG_NONE },
    /*  78 */ { 0U, 0U,                  0U, 100U,                FUXI_H16_SEL_FLAG_NONE },
    /*  79 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetDriverProperty */
    /*  80 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  81 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PreMapClientSurface */
    /*  82 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* ReleasePreMappedSurface */
    /*  83 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetFrontAutoFocus */
    /*  84 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  85 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /*  86 */ { 0U, 12U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetFaceExtrinsics */
    /*  87 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* CILManager */
    /*  88 */ { 0U, 20U,                 0U, 60U,                 FUXI_H16_SEL_FLAG_UNSUPPORTED }, /* SecureStreamConfig (off) */
    /*  89 */ { 0U, 32U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_ASYNC }, /* RegisterExclaveChannelNotif */
    /*  90 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  91 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetExclaveEnablementStatus = 0 */
    /*  92 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetExclaveEnabledPlatform = 0 */
    /*  93 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetExclaveFinalCleanupDone */
    /*  94 */ { 1U, 0U,                  0U, FUXI_H16_VAR_STRUCT, FUXI_H16_SEL_FLAG_NONE }, /* GetFrontIRPDPConfig */
    /*  95 */ { 2U, 0U,                  0U, 8476U,               FUXI_H16_SEL_FLAG_NONE }, /* GetChannelCalibrationNVM */
    /*  96 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetStrobeState */
    /*  97 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetLidarState */
    /*  98 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  99 */ { 1U, 0U,                  0U, 8U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetChannelStreamStats */
    /* 100 */ { 0U, 0U,                  0U, 16U,                 FUXI_H16_SEL_FLAG_NONE }, /* GetPowerTimeStats */
    /* 101 */ { 4U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* PublishInfoToRegistry */
    /* 102 */ { 2U, 0U,                  0U, 72U,                 FUXI_H16_SEL_FLAG_NONE }, /* GetChannelLSCPolyCoeffs */
    /* 103 */ { 2U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /* 104 */ { 0U, 0U,                  2U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetISPVersionRev */
    /* 105 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* IsPoweredOffAndIdle */
    /* 106 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SetLowMemoryMode */
    /* 107 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /* 108 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /* 109 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* SensorBoot */
    /* 110 */ { 1U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /* 111 */ { 0U, 0U,                  0U, 8U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /* 112 */ { 0U, 0U,                  0U, 75U,                 FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /* 113 */ { 0U, 1576U,               0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /* 114 */ { 1U, 0U,                  0U, 5008U,               FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /* 115 */ { 0U, 0U,                  0U, 8U,                  FUXI_H16_SEL_FLAG_UNSUPPORTED },
    /* 116 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* ExclaveCapBit = 0 */
};

/* Independent 1:1 sensor & hardware stream mapping (ZERO rear-channel eviction!). */
static const uint8_t kChSensorMap[FUXI_H16_MAX_CHANNELS] QCOM_CAM_RO_DATA = {
    (uint8_t)QCOM_CAM_REAR_MAIN,  /* ch0: Rear Wide (IMX800)      -> stream 0 */
    (uint8_t)QCOM_CAM_REAR_TELE,  /* ch1: Rear Tele (S5K3K1)      -> stream 3 */
    (uint8_t)QCOM_CAM_FRONT,      /* ch2: Front (OV32C)           -> stream 1 */
    0xFFU,                        /* ch3: Front IR (absent) */
    (uint8_t)QCOM_CAM_REAR_ULTRA, /* ch4: Rear Ultra-Wide(OV13B10)-> stream 2 */
    0xFFU,                        /* ch5: LiDAR (absent) */
};

static const uint8_t kChStreamMap[FUXI_H16_MAX_CHANNELS] QCOM_CAM_RO_DATA = {
    0U, /* ch0 -> Wide stream 0 */
    3U, /* ch1 -> Tele stream 3 */
    1U, /* ch2 -> Front stream 1 */
    0U, /* ch3 -> absent */
    2U, /* ch4 -> Ultra stream 2 */
    0U, /* ch5 -> absent */
};

/* Virtual V57AP SensorConfig descriptors decoupled from physical SM8550 QcomCamModeId (0x0107).
 * Exact dimensions, log2 binning enum (0=1x, 1=2x, 2=4x), FPS, SIFR, and Quadra fields proven
 * to resolve 81/81 primary + 33/33 companions = 114/114 (100%) in V57/AVCaptureSession.plist. */
typedef struct FuxiH16V57CfgSpec {
    uint16_t width;        /* Virtual V57 SensorWidth (+0x00, +0x88) */
    uint16_t height;       /* Virtual V57 SensorHeight (+0x02, +0x8c) */
    uint16_t full_width;   /* Virtual V57 fullResWidth (+0x04) */
    uint16_t full_height;  /* Virtual V57 fullResHeight (+0x06) */
    uint16_t max_fps;      /* VideoMaxFrameRate (+0x0c = max_fps << 8) */
    uint8_t  bin_enum;     /* Log2 binning enum (+0x08/+0x0a: 0=1x, 1=2x, 2=4x) */
    uint8_t  sifr_en;      /* SIFREnabled (+0x90) */
    uint8_t  sifr_bin;     /* SIFRBinningFactor (+0x92) */
    uint8_t  quadra_bin;   /* QuadraBinningFactor (+0xa4: 2 on 48MP cfg[2], else 0) */
    uint8_t  phys_mode;    /* Physical Xiaomi 13 QcomCamModeId (0x0107) */
    uint8_t  pad;
} FuxiH16V57CfgSpec;

/* ch0 — BackWide (0x0904, ncfg = 16, Apple table 0x24ed7fc10 48 entries) */
static const FuxiH16V57CfgSpec kV57WideCfgs[16] QCOM_CAM_RO_DATA = {
    /*  0 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  1 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  2 */ { 8448U, 6048U, 8448U, 6048U,  30U, 0U, 0U, 0U, 2U, (uint8_t)QCOM_CAM_MODE_STILL_FULL_RES,   0U },
    /*  3 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  4 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4_3_BIN_30, 0U },
    /*  5 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4_3_BIN_30, 0U },
    /*  6 */ { 2112U, 1192U, 4224U, 2384U, 240U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_1080P_240,  0U },
    /*  7 */ { 2112U, 1192U, 4224U, 2384U, 120U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_1080P_120,  0U },
    /*  8 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  9 */ { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /* 10 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
    /* 11 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30,    0U },
    /* 12 */ { 4224U, 2376U, 4224U, 2376U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4K_30,      0U },
    /* 13 */ { 4224U, 2376U, 4224U, 2376U, 120U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_1080P_120,  0U },
    /* 14 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4_3_BIN_30, 0U },
    /* 15 */ { 2112U, 1188U, 4224U, 2376U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
};

/* ch2 — FrontSuperWide (0x0914, ncfg = 13, Apple table 0x24ed81f38 53 entries) */
static const FuxiH16V57CfgSpec kV57FrontCfgs[13] QCOM_CAM_RO_DATA = {
    /*  0 */ { 4896U, 4896U, 4896U, 4896U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,   0U },
    /*  1 */ { 4896U, 4896U, 4896U, 4896U,  30U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,   0U },
    /*  2 */ { 4896U, 4896U, 4896U, 4896U,  30U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,   0U },
    /*  3 */ { 2448U, 2448U, 4896U, 4896U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,  0U },
    /*  4 */ { 3680U, 4896U, 3680U, 4896U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,   0U },
    /*  5 */ { 3680U, 4896U, 3680U, 4896U,  30U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,   0U },
    /*  6 */ { 3072U, 4896U, 3072U, 4896U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,  0U },
    /*  7 */ { 1392U, 2448U, 2784U, 4896U, 120U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_720P_120, 0U },
    /*  8 */ { 1392U, 2448U, 2784U, 4896U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,  0U },
    /*  9 */ { 1840U, 2448U, 3680U, 4896U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,  0U },
    /* 10 */ { 2400U, 4224U, 2400U, 4224U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4K_30,    0U },
    /* 11 */ { 2448U, 2448U, 4896U, 4896U,  30U, 1U, 1U, 4U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30,  0U },
    /* 12 */ { 2448U, 1392U, 4896U, 2784U, 120U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_720P_120, 0U },
};

/* ch4 — BackSuperWide (0x0972, ncfg = 18, Apple table 0x24ed86d80 46 entries) */
static const FuxiH16V57CfgSpec kV57UltraCfgs[18] QCOM_CAM_RO_DATA = {
    /*  0 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  1 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  2 */ { 8448U, 6048U, 8448U, 6048U,  30U, 0U, 0U, 0U, 2U, (uint8_t)QCOM_CAM_MODE_STILL_FULL_RES,   0U },
    /*  3 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  4 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4_3_BIN_30, 0U },
    /*  5 */ { 2112U, 1188U, 4224U, 2376U, 240U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
    /*  6 */ { 4224U, 2376U, 4224U, 2376U, 120U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
    /*  7 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  8 */ { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /*  9 */ { 4224U, 2640U, 4224U, 2640U,  30U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30,    0U },
    /* 10 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
    /* 11 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4_3_BIN_30, 0U },
    /* 12 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /* 13 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_4K_30,      0U },
    /* 14 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30,    0U },
    /* 15 */ { 4224U, 2640U, 4224U, 2640U,  30U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30,    0U },
    /* 16 */ { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,     0U },
    /* 17 */ { 2112U, 1188U, 4224U, 2376U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60,    0U },
};

/* ch1 — BackTelephoto (0x0973, ncfg = 16, Apple table 0x24ed88310 50 entries). S5K3K1 reads 4:3 at 30 fps and 16:9 at 60 fps. */
static const FuxiH16V57CfgSpec kV57TeleCfgs[16] QCOM_CAM_RO_DATA = {
    /*  0 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  1 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  2 */ { 8448U, 6048U, 8448U, 6048U,  30U, 0U, 0U, 0U, 2U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  3 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  4 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  5 */ { 2112U, 1188U, 4224U, 2376U, 240U, 1U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
    /*  6 */ { 4224U, 2376U, 4224U, 2376U, 120U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
    /*  7 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  8 */ { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 1U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /*  9 */ { 4224U, 2640U, 4224U, 2640U,  30U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_30, 0U },
    /* 10 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
    /* 11 */ { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
    /* 12 */ { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /* 13 */ { 4224U, 2376U, 4224U, 2376U,  60U, 0U, 0U, 0U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
    /* 14 */ { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_STILL_4_3_30,  0U },
    /* 15 */ { 2112U, 1188U, 4224U, 2376U,  60U, 1U, 1U, 2U, 0U, (uint8_t)QCOM_CAM_MODE_VIDEO_16_9_60, 0U },
};

/* Lens data of the official sensor modules (com.qti.sensormodule.fuxi_*: focalLength, fNumber, pixelSize) as IEEE-754
 * float32 for SEL 14 (+0x8c..+0x9b): {LensFNumber, FocalLength_mm, PixelSize_um, aux}. PixelSize is the pitch on the grid of
 * SensorDimensions, which iOS counts all frames and rectangles in: the width that the 4:3 readout covers on the sensor,
 * divided by kV57SensorDimW. CMCapture divides the focal length by it to get pixels. */
static const uint32_t kV57OpticsF32[QCOM_CAM_SENSOR_COUNT][4] QCOM_CAM_RO_DATA = {
    { FUXI_H16_F32_1_8, FUXI_H16_F32_5_43,  FUXI_H16_F32_PIXEL_WIDE,  0U }, /* QCOM_CAM_REAR_MAIN  (ch0) */
    { FUXI_H16_F32_2_0, FUXI_H16_F32_2_83,  FUXI_H16_F32_0_702,       0U }, /* QCOM_CAM_FRONT      (ch2) */
    { FUXI_H16_F32_2_2, FUXI_H16_F32_1_906, FUXI_H16_F32_PIXEL_ULTRA, 0U }, /* QCOM_CAM_REAR_ULTRA (ch4) */
    { FUXI_H16_F32_2_0, FUXI_H16_F32_7_06,  FUXI_H16_F32_PIXEL_TELE,  0U }, /* QCOM_CAM_REAR_TELE  (ch1) */
};

/* The same focal lengths in mm Q16.16 for the per-frame metadata. */
static const int32_t kV57FocalMmQ16[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    355860, /* QCOM_CAM_REAR_MAIN  5.43 */
    185467, /* QCOM_CAM_FRONT      2.83 */
    124912, /* QCOM_CAM_REAR_ULTRA 1.906 */
    462684, /* QCOM_CAM_REAR_TELE  7.06 */
};

/* Sensor pixels that make up kV57SensorDimW, the width of the 4:3 readout. */
static const uint16_t kV57DimSensorPixels[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    8192U,                           /* QCOM_CAM_REAR_MAIN  */
    4896U,                           /* QCOM_CAM_FRONT      */
    4000U,                           /* QCOM_CAM_REAR_ULTRA */
    3648U,                           /* QCOM_CAM_REAR_TELE  */
};

/* Virtual V57 SensorDimensions written to 0x010d +0x132/+0x134 (u16 w, u16 h). */
static const uint16_t kV57SensorDimW[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    4224U,                           /* QCOM_CAM_REAR_MAIN  (ch0, 0x0904) */
    4896U,                           /* QCOM_CAM_FRONT      (ch2, 0x0914) */
    4224U,                           /* QCOM_CAM_REAR_ULTRA (ch4, 0x0972) */
    4224U,                           /* QCOM_CAM_REAR_TELE  (ch1, 0x0973) */
};

static const uint16_t kV57SensorDimH[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    3024U,                           /* QCOM_CAM_REAR_MAIN  (ch0, 0x0904) */
    4896U,                           /* QCOM_CAM_FRONT      (ch2, 0x0914) */
    3024U,                           /* QCOM_CAM_REAR_ULTRA (ch4, 0x0972) */
    3024U,                           /* QCOM_CAM_REAR_TELE  (ch1, 0x0973) */
};

/* iOS focus positions run from 0 (infinity) to 255 (closest): CMCapture 0x1b0528944 publishes
 * LensPosition = 1 - position / 255, and command 0x0702 carries the position in one byte. */
static uint16_t h16_dac_to_focus_position(const QcomCamAfState *af, uint16_t dac)
{
    if (af->macro_dac <= af->inf_dac || dac <= af->inf_dac) return 0U;
    if (dac >= af->macro_dac) return 255U;
    const uint32_t span = (uint32_t)(af->macro_dac - af->inf_dac);
    return (uint16_t)(((uint32_t)(dac - af->inf_dac) * 255U + span / 2U) / span);
}

static uint16_t h16_focus_position_to_dac(const QcomCamAfState *af, uint8_t position)
{
    if (af->macro_dac <= af->inf_dac) return af->inf_dac;
    const uint32_t span = (uint32_t)(af->macro_dac - af->inf_dac);
    return (uint16_t)(af->inf_dac + ((uint32_t)position * span + 127U) / 255U);
}

/* Physical Xiaomi 13 sensor minimum object distance in signed Q24.8 cm (0x07ae GetAFMinimumObjectDistance). */
static const int32_t kSensorMinFocusDistCmQ8[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    FUXI_H16_MIN_FOCUS_DIST_WIDE_Q8,  /* QCOM_CAM_REAR_MAIN  (ch0, IMX800  = 10.0 cm) */
    FUXI_H16_MIN_FOCUS_DIST_FRONT_Q8, /* QCOM_CAM_FRONT      (ch2, OV32C   = 31.1 cm) */
    FUXI_H16_MIN_FOCUS_DIST_ULTRA_Q8, /* QCOM_CAM_REAR_ULTRA (ch4, OV13B10 = 40.5 cm) */
    FUXI_H16_MIN_FOCUS_DIST_TELE_Q8,  /* QCOM_CAM_REAR_TELE  (ch1, S5K3K1  = 50.0 cm) */
};

/* Authentic V57AP H16ISP 0x0116 poolType enum (0x269339dd0) */
static const uint16_t kPoolTypes[24] QCOM_CAM_RO_DATA = {
    FUXI_H16_POOL_TYPE_META,
    FUXI_H16_POOL_TYPE_PRIMARY,
    FUXI_H16_POOL_TYPE_FD,
    FUXI_H16_POOL_TYPE_RAW,
    FUXI_H16_POOL_TYPE_INTERMEDIATE,
    FUXI_H16_POOL_TYPE_STILL,
    FUXI_H16_POOL_TYPE_STILL_META,
    FUXI_H16_POOL_TYPE_SECONDARY,
    FUXI_H16_POOL_TYPE_STILL_YCC,
    FUXI_H16_POOL_TYPE_PDE_META,
    FUXI_H16_POOL_TYPE_1A,
    FUXI_H16_POOL_TYPE_SIFR_AUX,
    FUXI_H16_POOL_TYPE_20,
    FUXI_H16_POOL_TYPE_21,
    FUXI_H16_POOL_TYPE_DEGHOST_A,
    FUXI_H16_POOL_TYPE_23,
    FUXI_H16_POOL_TYPE_24,
    FUXI_H16_POOL_TYPE_25,
    FUXI_H16_POOL_TYPE_AUX_META,
    FUXI_H16_POOL_TYPE_DEGHOST_B,
    FUXI_H16_POOL_TYPE_29,
    FUXI_H16_POOL_TYPE_PREPOST_LTM_THUMB,
    FUXI_H16_POOL_TYPE_2C,
    FUXI_H16_POOL_TYPE_WSEG_THUMB,
};

static const uint16_t kSensorFullW[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    (uint16_t)IMX800_50M_RAW_WIDTH,
    (uint16_t)OV32C_32M_RAW_WIDTH,
    (uint16_t)OV13B10_12M_RAW_WIDTH,
    (uint16_t)S5K3K1_4X3_RAW_WIDTH,
};

static const uint16_t kSensorFullH[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    (uint16_t)IMX800_50M_RAW_HEIGHT,
    (uint16_t)OV32C_32M_RAW_HEIGHT,
    (uint16_t)OV13B10_12M_RAW_HEIGHT,
    (uint16_t)S5K3K1_4X3_RAW_HEIGHT,
};

/* Apple META Bayer phase enum (0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR) per QcomCamBayerFmt. */
static const uint8_t kQcomToAppleBayer[4] QCOM_CAM_RO_DATA = {
    1U, /* QCOM_CAM_BAYER_GRBG -> 1 */
    3U, /* QCOM_CAM_BAYER_BGGR -> 3 */
    0U, /* QCOM_CAM_BAYER_RGGB -> 0 */
    2U, /* QCOM_CAM_BAYER_GBRG -> 2 */
};

static char hex_nibble(uint32_t v)
{
    v &= 0xFU;
    return (char)(v < 10U ? ('0' + v) : ('A' + (v - 10U)));
}

static void write_hex_u16(char *dst, uint16_t v)
{
    dst[0] = hex_nibble((uint32_t)(v >> 12));
    dst[1] = hex_nibble((uint32_t)(v >> 8));
    dst[2] = hex_nibble((uint32_t)(v >> 4));
    dst[3] = hex_nibble((uint32_t)v);
}

const FuxiH16SelectorSpec *fuxi_h16_selector_spec(uint32_t selector)
{
    if (selector >= FUXI_H16_SELECTOR_COUNT) {
        return NULL;
    }
    return &kFuxiH16Selectors[selector];
}

int fuxi_h16_channel_to_sensor(uint32_t ch, QcomCamSensorId *out_sensor, uint32_t *out_stream_idx)
{
    if (ch >= FUXI_H16_MAX_CHANNELS) {
        return 0;
    }
    const uint8_t raw = kChSensorMap[ch];
    if (raw == 0xFFU) {
        return 0;
    }
    if (out_sensor != NULL) {
        *out_sensor = (QcomCamSensorId)raw;
    }
    if (out_stream_idx != NULL) {
        *out_stream_idx = (uint32_t)kChStreamMap[ch];
    }
    return 1;
}

uint16_t fuxi_h16_apple_sensor_id(uint32_t ch)
{
    static const uint16_t kIds[FUXI_H16_MAX_CHANNELS] QCOM_CAM_RO_DATA = {
        [FUXI_H16_CH_REAR_WIDE]      = (uint16_t)FUXI_H16_APPLE_SID_V57_WIDE,
        [FUXI_H16_CH_REAR_TELE]      = (uint16_t)FUXI_H16_APPLE_SID_V57_TELE,
        [FUXI_H16_CH_FRONT]          = (uint16_t)FUXI_H16_APPLE_SID_V57_FRONT,
        [FUXI_H16_CH_REAR_ULTRAWIDE] = (uint16_t)FUXI_H16_APPLE_SID_V57_ULTRAWIDE,
    };
    return (ch < FUXI_H16_MAX_CHANNELS) ? kIds[ch] : 0U;
}

uint32_t fuxi_h16_platform_default_tele(uint32_t plat_id)
{
    if (plat_id == FUXI_H16_PLATFORM_V57 || plat_id == 0x0064U) {
        return 0U;
    }
    if (plat_id == FUXI_H16_PLATFORM_V57_PRO || plat_id == FUXI_H16_PLATFORM_V57_PM ||
        plat_id == FUXI_H16_PLATFORM_16PRO || plat_id == 0x0046U ||
        plat_id == FUXI_H16_PLATFORM_15PRO || plat_id == 0x0043U) {
        return 1U;
    }
    return 0U;
}

void fuxi_h16_platform_isp_ver_rev(uint32_t plat_id, uint32_t *out_ver, uint32_t *out_rev)
{
    uint32_t ver = 0x12U;
    uint32_t rev = 0x18AU;
    if (plat_id == 0x45U || plat_id == 0x46U) {
        ver = 0x11U;
        rev = 0x17AU;
    } else if (plat_id == 0x42U || plat_id == 0x43U) {
        ver = 0x10U;
        rev = 0x16AU;
    } else if (plat_id == 0x61U || plat_id == 0x62U || plat_id == 0x63U) {
        ver = 0x12U;
        rev = 0x18AU;
    }
    if (out_ver != NULL) {
        *out_ver = ver;
    }
    if (out_rev != NULL) {
        *out_rev = rev;
    }
}

static const FuxiH16V57CfgSpec *v57_cfg_table(QcomCamSensorId sid, uint32_t *out_count)
{
    if (sid == QCOM_CAM_REAR_MAIN) {
        if (out_count != NULL) *out_count = (uint32_t)(sizeof(kV57WideCfgs) / sizeof(kV57WideCfgs[0]));
        return kV57WideCfgs;
    }
    if (sid == QCOM_CAM_FRONT) {
        if (out_count != NULL) *out_count = (uint32_t)(sizeof(kV57FrontCfgs) / sizeof(kV57FrontCfgs[0]));
        return kV57FrontCfgs;
    }
    if (sid == QCOM_CAM_REAR_ULTRA) {
        if (out_count != NULL) *out_count = (uint32_t)(sizeof(kV57UltraCfgs) / sizeof(kV57UltraCfgs[0]));
        return kV57UltraCfgs;
    }
    if (sid == QCOM_CAM_REAR_TELE) {
        if (out_count != NULL) *out_count = (uint32_t)(sizeof(kV57TeleCfgs) / sizeof(kV57TeleCfgs[0]));
        return kV57TeleCfgs;
    }
    if (out_count != NULL) *out_count = 0U;
    return NULL;
}

uint32_t fuxi_h16_channel_num_configs(uint32_t ch, uint32_t probed)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (probed == 0U || !fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0U;
    }
    uint32_t cnt = 0U;
    (void)v57_cfg_table(sid, &cnt);
    return cnt;
}

int fuxi_h16_config_to_mode(uint32_t ch, uint32_t cfg_idx, QcomCamModeId *out_mode)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (!fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0;
    }
    uint32_t cnt = 0U;
    const FuxiH16V57CfgSpec *tbl = v57_cfg_table(sid, &cnt);
    if (tbl == NULL || cfg_idx >= cnt) {
        return 0;
    }
    if (out_mode != NULL) {
        *out_mode = (QcomCamModeId)tbl[cfg_idx].phys_mode;
    }
    return 1;
}

QcomCamModeId fuxi_h16_select_mode_for_fps(QcomCamSensorId sid, uint32_t fps, int is_still,
                                           uint32_t out_w, uint32_t out_h)
{
    if (sid == QCOM_CAM_REAR_MAIN) {
        if (fps >= 900U) return QCOM_CAM_MODE_VIDEO_720P_960;
        if (fps >= 400U) return QCOM_CAM_MODE_VIDEO_1080P_480;
        if (fps >= 200U) return QCOM_CAM_MODE_VIDEO_1080P_240;
        if (fps >= 100U) return QCOM_CAM_MODE_VIDEO_1080P_120;
        if (fps >= 50U)  return QCOM_CAM_MODE_VIDEO_16_9_60;
        if (out_w >= 7680U && out_h >= 4320U) {
            return (fps <= 25U && fps > 0U) ? QCOM_CAM_MODE_VIDEO_8K_24 : QCOM_CAM_MODE_VIDEO_8K_30;
        }
        if (is_still && out_w >= 8000U) return QCOM_CAM_MODE_STILL_FULL_RES;
        if (is_still) return QCOM_CAM_MODE_STILL_4_3_30;
        return QCOM_CAM_MODE_VIDEO_16_9_30;
    }
    if (sid == QCOM_CAM_FRONT) {
        if (fps >= 100U) return QCOM_CAM_MODE_VIDEO_720P_120;
        if (fps >= 50U)  return QCOM_CAM_MODE_VIDEO_16_9_60;
        if (fps > 0U && fps <= 16U && out_w > 0U && out_w <= 816U) return QCOM_CAM_MODE_VIDEO_AON_15;
        if (is_still && out_w >= 6000U) return QCOM_CAM_MODE_STILL_FULL_RES;
        if (is_still) return QCOM_CAM_MODE_STILL_4_3_30;
        return QCOM_CAM_MODE_VIDEO_16_9_30;
    }
    if (sid == QCOM_CAM_REAR_ULTRA) {
        if (fps >= 50U) return QCOM_CAM_MODE_VIDEO_16_9_60;
        if (is_still)   return QCOM_CAM_MODE_STILL_4_3_30;
        if (out_w >= 3840U) return QCOM_CAM_MODE_VIDEO_4K_30;
        return QCOM_CAM_MODE_VIDEO_16_9_30;
    }
    if (sid == QCOM_CAM_REAR_TELE) {
        if (fps >= 50U) return QCOM_CAM_MODE_VIDEO_16_9_60;
        if (is_still)   return QCOM_CAM_MODE_STILL_4_3_30;
        return QCOM_CAM_MODE_VIDEO_16_9_30;
    }
    return QCOM_CAM_MODE_VIDEO_16_9_30;
}

QcomCamOisMode fuxi_h16_sphere_mode_to_ois(uint32_t sphere_mode)
{
    if (sphere_mode == FUXI_H16_SPHERE_INACTIVE || sphere_mode == FUXI_H16_SPHERE_OFF) {
        return QCOM_CAM_OIS_MODE_OFF;
    }
    if (sphere_mode == FUXI_H16_SPHERE_ACTIVE || sphere_mode == FUXI_H16_SPHERE_STILL_PREVIEW) {
        return QCOM_CAM_OIS_MODE_STILL;
    }
    if (sphere_mode == FUXI_H16_SPHERE_LOCK ||
        sphere_mode == FUXI_H16_SPHERE_CENTER_LOCK ||
        sphere_mode == FUXI_H16_SPHERE_CENTER_SAG_LOCK) {
        return QCOM_CAM_OIS_MODE_CENTER;
    }
    if (sphere_mode == FUXI_H16_SPHERE_VIDEO ||
        sphere_mode == FUXI_H16_SPHERE_VIDEO_HIGH_RANGE) {
        return QCOM_CAM_OIS_MODE_MOVIE;
    }
    return QCOM_CAM_OIS_MODE_CENTER;
}

static uint32_t channel_extra_info_word(QcomCamSensorId sid)
{
    const uint32_t has_ois = (qcom_cam_sensor_has_ois(sid) != 0) ? 1U : 0U;
    return (has_ois << 16) | 1U;
}

int fuxi_h16_fill_channel_info(uint32_t ch, uint32_t probed, uint32_t chip_id,
                               const QcomCamEepromCal *eeprom, FuxiH16ChannelInfo *out)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (out == NULL) {
        return 0;
    }
    memset(out, 0, sizeof(*out));
    if (probed == 0U || !fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0;
    }

    const QcomCamSensorDesc *sd = qcom_cam_sensor_desc(sid);
    const uint16_t apple_sid = fuxi_h16_apple_sensor_id(ch);
    const uint16_t hw_id16   = (uint16_t)(chip_id & 0xFFFFU);
    const uint16_t sn_id16   = hw_id16 ? hw_id16 : apple_sid;

    out->valid     = 1U;
    out->sensor_id = apple_sid;
    out->field08   = 1U;
    out->field0a   = 1U;

    const uint16_t rg  = (eeprom != NULL && eeprom->awb_valid) ? eeprom->awb_rg_q10 : (uint16_t)(0x0200U + ch);
    const uint16_t bg  = (eeprom != NULL && eeprom->awb_valid) ? eeprom->awb_bg_q10 : (uint16_t)(0x0240U + ch);
    const uint16_t inf = (eeprom != NULL && eeprom->af_valid) ? eeprom->af_inf_dac : FUXI_VCM_DEFAULT_INF_DAC;
    const uint16_t mac = (eeprom != NULL && eeprom->af_valid) ? eeprom->af_macro_dac : FUXI_VCM_DEFAULT_MACRO_DAC;

    out->nvm_prefix[0] = (uint8_t)(sn_id16 >> 8);
    out->nvm_prefix[1] = (uint8_t)(sn_id16 & 0xFFU);
    out->nvm_prefix[2] = (uint8_t)(rg >> 8);
    out->nvm_prefix[3] = (uint8_t)(rg & 0xFFU);
    out->nvm_prefix[4] = (uint8_t)(bg >> 8);
    out->nvm_prefix[5] = (uint8_t)(bg & 0xFFU);
    out->nvm_prefix[6] = (uint8_t)(inf >> 8);
    out->nvm_prefix[7] = (uint8_t)(inf & 0xFFU);
    out->nvm_prefix[8] = (uint8_t)(mac >> 8);
    out->nvm_prefix[9] = (uint8_t)(mac & 0xFFU);

    out->sensor_sn[0] = (uint8_t)'F';
    out->sensor_sn[1] = (uint8_t)'X';
    out->sensor_sn[2] = (uint8_t)('0' + ch);
    out->sensor_sn[3] = (uint8_t)(sn_id16 >> 8);
    out->sensor_sn[4] = (uint8_t)(sn_id16 & 0xFFU);
    out->sensor_sn[5] = (uint8_t)(rg & 0xFFU);
    out->sensor_sn[6] = (uint8_t)(bg & 0xFFU);
    out->sensor_sn[7] = (uint8_t)(inf & 0xFFU);

    out->module_sn[0]  = 'F'; out->module_sn[1]  = 'U'; out->module_sn[2]  = 'X';
    out->module_sn[3]  = 'I'; out->module_sn[4]  = '-'; out->module_sn[5]  = 'C';
    out->module_sn[6]  = 'H'; out->module_sn[7]  = (char)('0' + ch);
    out->module_sn[8]  = '-';
    write_hex_u16(&out->module_sn[9], apple_sid);
    out->module_sn[13] = '-';
    write_hex_u16(&out->module_sn[14], rg);
    out->module_sn[18] = '\0';

    out->camera_snum[0] = 'F'; out->camera_snum[1] = 'X'; out->camera_snum[2] = 'C';
    out->camera_snum[3] = 'A'; out->camera_snum[4] = 'M';
    out->camera_snum[5] = (char)('0' + ch);
    write_hex_u16(&out->camera_snum[6], apple_sid);
    write_hex_u16(&out->camera_snum[10], rg);
    write_hex_u16(&out->camera_snum[14], bg);
    out->camera_snum[18] = '\0';

    /* Populate ALL 16 kernel-copied fields proven in ISP_InitialSensorDetection (08db6590..08db6730). */
    const uint32_t has_vcm  = (qcom_cam_sensor_has_vcm(sid) != 0) ? 1U : 0U;
    const uint32_t has_ois  = (qcom_cam_sensor_has_ois(sid) != 0) ? 1U : 0U;
    const uint32_t has_pdaf = (sid == QCOM_CAM_REAR_MAIN || sid == QCOM_CAM_REAR_TELE) ? 1U : 0U;
    const uint16_t full_w   = kSensorFullW[sid];
    const uint16_t full_h   = kSensorFullH[sid];

    /* ModuleInfo Scheme-v1 keys (H16ISP CopyModuleInfo 0x24ec7d20c + CMCapture FigMotionProcessingUtilities
     * 0x1b046db68..0x1b046dc18 & 0x1b0444eb4): both 0x010d +0x1a and +0x1b (IntegratorID) must be non-zero
     * on all probed modules so V57 FocalLengthCharacterization (ModuleIDSchemeVersion=1) matches. */
    const uint8_t vendor_id = (eeprom != NULL && eeprom->vendor_id != 0U) ? eeprom->vendor_id : 1U;
    out->field5f            = vendor_id;
    out->field60            = 1U | (has_pdaf << 1) | (has_ois << 2);
    out->focus_actuator_id  = vendor_id;
    out->field66            = channel_extra_info_word(sid);
    out->has_focus_actuator = has_vcm;
    out->field70            = sd ? (uint32_t)kQcomToAppleBayer[(uint32_t)sd->bayer_fmt & 3U] : 3U;
    out->field74            = full_w;
    out->field78            = (uint32_t)full_h;
    out->field7c            = (eeprom != NULL && eeprom->present)
                                  ? (1U | ((uint32_t)eeprom->af_valid << 1) |
                                     ((uint32_t)eeprom->awb_valid << 2) |
                                     ((uint32_t)eeprom->ois_cal.valid << 3))
                                  : 1U;
    out->field80            = (sid == QCOM_CAM_FRONT) ? -1 : 1; /* Signed mount orientation code */
    out->field84            = 10U; /* RAW10 bit depth */
    out->field86            = sd ? (uint16_t)sd->csi_lanes : 4U;
    out->field88            = (uint8_t)has_ois;
    /* Exact IEEE-754 float32 optics: {LensFNumber, FocalLength_mm, PixelSize_um, aux}
     * Matches AppleH16CamIn.kext st2.2s interleave with 0x010d +0x168..+0x177. */
    out->field8c[0]         = kV57OpticsF32[sid][0]; /* +0x8c = 0x010d +0x168: LensFNumber */
    out->field8c[1]         = kV57OpticsF32[sid][1]; /* +0x90 = 0x010d +0x170: FocalLength_mm */
    out->field8c[2]         = kV57OpticsF32[sid][2]; /* +0x94 = 0x010d +0x16c: PixelSize_um */
    out->field8c[3]         = kV57OpticsF32[sid][3]; /* +0x98 = 0x010d +0x174: aux (0.0f) */
    return 1;
}

uint16_t fuxi_h16_fill_ch_info_cmd(uint32_t ch, uint32_t probed, uint32_t chip_id,
                                   const QcomCamEepromCal *eeprom, uint8_t *buf, uint32_t size)
{
    if (buf == NULL || size < 12U) {
        return FUXI_H16_CISP_STATUS_ERROR;
    }
    if (size > 12U) {
        memset(buf + 12U, 0, (size_t)(size - 12U));
    }
    if (size < 400U) {
        return FUXI_H16_CISP_STATUS_OK;
    }
    FuxiH16ChannelInfo ci;
    if (!fuxi_h16_fill_channel_info(ch, probed, chip_id, eeprom, &ci)) {
        wr_u32(buf, 0x60U, 0U);
        return FUXI_H16_CISP_STATUS_OK;
    }
    const uint32_t ncfg   = fuxi_h16_channel_num_configs(ch, 1U);
    const uint32_t nvm_sz = (uint32_t)sizeof(ci.nvm_prefix);

    /* Write EVERY source offset copied by ISP_InitialSensorDetection (08db6590..08db6730). */
    wr_u16(buf, 0x14U, ci.field08);
    wr_u16(buf, 0x18U, ci.field0a);
    wr_u8(buf,  0x1AU, ci.field5f);
    wr_u8(buf,  0x1BU, ci.focus_actuator_id);
    wr_u16(buf, 0x20U, ci.sensor_id);
    wr_u32(buf, 0x28U, nvm_sz);
    wr_u32(buf, 0x2CU, ci.field7c);
    /* 0x010d +0x30 (H16ISP 0x24eb94158..0x24eb9418c, shift {-1,-2} at 0x24ed72d90):
     *   bit 0 -> [capstream+0x2a0] (has_focus_actuator, also copied to SEL 14 +0x6c)
     *   bit 2 -> [capstream+0x2b0] (APSSupported 0x24ec84ce0 & APSMode bit 17 0x24eb9924c) */
    wr_u32(buf, 0x30U, ci.has_focus_actuator ? (ci.has_focus_actuator | 0x04U) : 0U);
    wr_u32(buf, 0x34U, ci.field60);
    wr_u8(buf,  0x3CU, (uint8_t)(ci.field70 & 0xFFU));
    wr_u32(buf, 0x60U, ncfg);
    /* Authentic 0x010d ChannelInfo metadata pool IDs & sizes (H16ISP 0x24ebc9108..0x24ebc9138,
     * 0x24ebfda64..0x24ebfda68, 0x24ebfcae4, 0x24ec07bcc, 0x24ebc46f8..0x24ebc478c):
     *   +0x064: META poolID (pt = 0x00), +0x068: size in bytes
     *   +0x074: 0xFFFFFFFFU (cleanly skips unused poolType=3 at 0x24ebc4788: cmn w2, #1; b.eq skip)
     *   +0x0c4: StillMeta poolID (pt = 0x08) */
    wr_u32(buf, 0x64U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_META));
    wr_u32(buf, 0x68U, FUXI_H16_META_BUF_SIZE);
    wr_u32(buf, 0x74U, 0xFFFFFFFFU);
    memcpy(buf + 0x84U, ci.sensor_sn, sizeof(ci.sensor_sn));
    wr_u16(buf, 0x9CU, ci.field84);
    memcpy(buf + 0x9EU, ci.module_sn, sizeof(ci.module_sn));
    wr_u32(buf, 0xC4U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_STILL_META));
    wr_u16(buf, 0xD0U, ci.field74);
    wr_u32(buf, 0xD4U, ci.field78);
    wr_u8(buf,  0xFCU, (uint8_t)(int8_t)ci.field80);
    wr_u16(buf, 0x118U, ci.field86);
    /* V57 scaler, GDC/OpticalCenter, SensorDimensions (+0x132/+0x134) & ANST v2.1 (+0x13c). */
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        uint32_t cfg_cnt = 0U;
        const FuxiH16V57CfgSpec *cfg_tbl = v57_cfg_table(sid, &cfg_cnt);
        uint32_t max_cfg_w = kV57SensorDimW[sid];
        for (uint32_t i = 0U; cfg_tbl != NULL && i < cfg_cnt; ++i) {
            if ((uint32_t)cfg_tbl[i].width > max_cfg_w) {
                max_cfg_w = (uint32_t)cfg_tbl[i].width;
            }
        }
        /* +0x100 SecondaryScalerMaxWidth (H16ISP 0x24ec73e0c: MaxScalingFactor = min(+0x100/sensorOutW, 1.0f)). */
        wr_u32(buf, 0x100U, max_cfg_w);
        /* +0x108/+0x10c PDE_META poolID (pt = 0x19) & size (0x4000 B) (H16ISP 0x24ebc46f8..0x24ebc478c). */
        wr_u32(buf, 0x108U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_PDE_META));
        wr_u32(buf, 0x10CU, FUXI_H16_AUX_META_BUF_SIZE);
        /* +0x110 PrimaryScaler crop width alignment & +0x114 output width alignment (H16ISP 0x24eba9a88/0x24ebaaf84).
         * Linear 4:2:0 NV12 on Titan 780 requires even (multiple-of-2) width. */
        wr_u32(buf, 0x110U, 2U);
        wr_u32(buf, 0x114U, 2U);
        /* +0x11b GDC / OpticalCenter capability bit 0 (H16ISP 0x24eb992d4..0x24eb99318 -> CISP 0x7002). */
        wr_u16(buf, 0x11BU, 0x0001U);
        wr_u16(buf, 0x132U, kV57SensorDimW[sid]);
        wr_u16(buf, 0x134U, kV57SensorDimH[sid]);
        /* +0x138 PrimaryScalerSupported (H16ISP 0x24ec73ca8, 0x24eba89b0, 0x24ec0bfbc). */
        wr_u8(buf,  0x138U, 1U);
        /* V57 ANST / SemanticMask version (0x24eb974d8): major=2, minor=1 -> 2.1f >= 2.1f ([ch+0xbf1]=1). */
        wr_u32(buf, 0x13CU, FUXI_H16_ANST_VERSION_2_1);
        /* +0x140/+0x144 Aux Meta poolID (pt = 0x26) & size (0x4000 B) (H16ISP 0x24ebc46f8..0x24ebc478c). */
        wr_u32(buf, 0x140U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_AUX_META));
        wr_u32(buf, 0x144U, FUXI_H16_AUX_META_BUF_SIZE);
        /* +0x179 intentionally 0: linear uncompressed pixel formats (420f/420v/xf20/x420). */
    }
    memcpy(buf + 0x150U, ci.camera_snum, sizeof(ci.camera_snum));
    wr_u8(buf,  0x163U, ci.field88);
    /* Inverse of st2.2s interleave: 0x010d +0x168 = [fnum, pixel, focal, aux] -> SEL 14 +0x8c = [fnum, focal, pixel, aux] */
    wr_u32(buf, 0x168U, ci.field8c[0]); /* w0: LensFNumber */
    wr_u32(buf, 0x16CU, ci.field8c[2]); /* w1: PixelSize_um */
    wr_u32(buf, 0x170U, ci.field8c[1]); /* w2: FocalLength_mm */
    wr_u32(buf, 0x174U, ci.field8c[3]); /* w3: aux (0.0f) */
    return FUXI_H16_CISP_STATUS_OK;
}

int fuxi_h16_fill_sensor_config(uint32_t ch, uint32_t cfg_idx, FuxiH16SensorConfig *out)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (out == NULL || !fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0;
    }
    uint32_t cnt = 0U;
    const FuxiH16V57CfgSpec *tbl = v57_cfg_table(sid, &cnt);
    if (tbl == NULL || cfg_idx >= cnt) {
        return 0;
    }
    const FuxiH16V57CfgSpec *spec = &tbl[cfg_idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(sid, (QcomCamModeId)spec->phys_mode);
    const QcomCamSensorDesc *sd = qcom_cam_sensor_desc(sid);
    if (m == NULL || sd == NULL) {
        return 0;
    }

    memset(out, 0, sizeof(*out));
    uint8_t *b = (uint8_t *)out->words;

    const uint32_t max_fps      = (uint32_t)spec->max_fps;
    const uint32_t min_fps      = 1U;
    const uint32_t max_integ_us = 1000000U / min_fps;

    QcomCamSensorAeLimits lim;
    qcom_cam_sensor_ae_limits(sid, m, &lim);
    uint32_t min_integ_us = 10U;
    if (m->pixel_clk_hz > 0ULL && m->line_length_pclk > 0U) {
        const uint64_t line_ns = ((uint64_t)m->line_length_pclk * 1000000000ULL) / m->pixel_clk_hz;
        const uint64_t min_us  = ((uint64_t)lim.min_lines * line_ns) / 1000ULL;
        if (min_us > 10ULL && min_us < max_integ_us) {
            min_integ_us = (uint32_t)min_us;
        }
    }

    const uint16_t max_gain_q8  = (uint16_t)lim.max_gain_q8;
    const uint32_t bit_depth    = (m->raw_dt == 0x2AU)
                                      ? FUXI_H16_RAW_BIT_DEPTH_8
                                      : FUXI_H16_RAW_BIT_DEPTH_10;

    /* Exact H16ISP.mediacapture InitSupportedFormatsForCaptureStream (0x24ec726a4) & poolID offsets:
     *   +0x14 (wire +0x24): PrimaryScaler   (0x24ec05528, 0x24ebc978c) -> pt = 0x01
     *   +0x3c (wire +0x4c): RAW             (0x24ebc9044->0x24ebc9a68) -> pt = 0x03
     *   +0x54 (wire +0x64): IntermediateTap (0x24ec5f5dc)              -> pt = 0x06
     *   +0x58 (wire +0x68): StillImage      (0x24ebfd868, 0x24ebfeee4) -> pt = 0x07
     *   +0x60 (wire +0x70): SecondaryScaler (0x24ec1b774)              -> pt = 0x09
     *   +0x78 (wire +0x88): StillYCC        (0x24ec610e8)              -> pt = 0x13
     *   +0xa0 (wire +0xb0): SIFR/Aux        (0x24ebc9a78)              -> pt = 0x1d */
    wr_u16(b, 0x00U, spec->width);                 /* sensorOutWidth */
    wr_u16(b, 0x02U, spec->height);                /* sensorOutHeight */
    wr_u16(b, 0x04U, spec->full_width);            /* fullResWidth (STRICTLY non-zero!) */
    wr_u16(b, 0x06U, spec->full_height);           /* fullResHeight */
    wr_u16(b, 0x08U, (uint16_t)spec->bin_enum);    /* VideoBinningFactorHorizontal (log2: 0=1x, 1=2x, 2=4x) */
    wr_u16(b, 0x0AU, (uint16_t)spec->bin_enum);    /* VideoBinningFactorVertical   (log2: 0=1x, 1=2x, 2=4x) */
    wr_u32(b, 0x0CU, max_fps << 8);                /* VideoMaxFrameRate (Q24.8; bit-7 clean) */
    wr_u32(b, 0x10U, min_fps << 8);                /* VideoMinFrameRate (Q24.8) */
    wr_u32(b, 0x14U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_PRIMARY));
    wr_u32(b, 0x3CU, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_RAW));
    /* NondisruptiveSwitchingConfigMask (H16ISP 0x24eb9f958): configurations a running stream can change to with command
     * 0x8106. A change of configuration restarts the stream here, so there are none. */
    wr_u32(b, 0x40U, 0U);
    wr_u32(b, 0x48U, bit_depth);                   /* VideoRawBitDepth enum (1 = 10-bit) */
    wr_u32(b, 0x54U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_INTERMEDIATE));
    wr_u32(b, 0x58U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_STILL));
    wr_u8(b,  0x5CU, 0U);                          /* SensorHDRMode (0 = standard; V57 requires SensorHDR==False) */
    wr_u32(b, 0x60U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_SECONDARY));
    wr_u32(b, 0x64U, max_integ_us);                /* VideoMaxIntegrationTime (us) */
    wr_u32(b, 0x68U, min_integ_us);                /* VideoMinIntegrationTime (us) */
    wr_u32(b, 0x6CU, FUXI_H16_ISO_BASE);           /* ISOBase (plain unsigned int) */
    wr_u16(b, 0x70U, max_gain_q8);                 /* DefaultAEMaxGain (Q8.8) */
    wr_u32(b, 0x78U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_STILL_YCC));
    wr_u8(b,  0x7CU, 0U);                          /* 2x horizontal width doubling disabled */
    wr_u32(b, 0x88U, (uint32_t)spec->width);       /* SensorWidth / VideoMaxWidth */
    wr_u32(b, 0x8CU, (uint32_t)spec->height);      /* SensorHeight / VideoMaxHeight */
    wr_u16(b, 0x90U, (uint16_t)spec->sifr_en);     /* SIFREnabled */
    wr_u16(b, 0x92U, (uint16_t)spec->sifr_bin);    /* SIFRBinningFactor */
    wr_u32(b, 0xA0U, (uint32_t)FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_SIFR_AUX));
    wr_u8(b,  0xA4U, spec->quadra_bin);            /* QuadraBinningFactor (2 on 48MP cfg[2], else 0) */
    /* SensorCropRect {i32 x, y, u32 w, h} (H16ISP 0x24ec73848): the area the configuration reads, on the grid of
     * SensorDimensions (0x010d +0x132). CMCapture 0x1b0a0bd08 divides the widths of these rectangles by each other. */
    const uint32_t dim_w = kV57SensorDimW[sid], dim_h = kV57SensorDimH[sid];
    const uint32_t div    = (spec->full_width > dim_w) ? 2U : 1U;
    const uint32_t area_w = spec->full_width / div, area_h = spec->full_height / div;
    wr_u32(b, 0xA8U, (dim_w - area_w) / 2U);
    wr_u32(b, 0xACU, (dim_h - area_h) / 2U);
    wr_u32(b, 0xB0U, area_w);
    wr_u32(b, 0xB4U, area_h);
    /* +0xd0 (w52) intentionally 0: linear uncompressed 420f/420v/BGRA (no Apple tile compression). */
    return 1;
}

uint16_t fuxi_h16_fill_sensor_config_cmd(uint32_t ch, uint32_t cfg_idx, uint32_t probed,
                                         uint8_t *buf, uint32_t size)
{
    if (buf == NULL || size < (0x10U + sizeof(FuxiH16SensorConfig))) {
        return FUXI_H16_CISP_STATUS_ERROR;
    }
    /* Zero 212 B SensorConfig (+0x10..+0xe3) AND 60 B ExclaveConfig (+0xe4..+0x11f when SEL 91 == 0). */
    memset(buf + 0x10U, 0, (size_t)(size - 0x10U));
    if (probed == 0U) {
        return FUXI_H16_CISP_STATUS_UNSUPPORTED;
    }
    FuxiH16SensorConfig sc;
    if (!fuxi_h16_fill_sensor_config(ch, cfg_idx, &sc)) {
        return FUXI_H16_CISP_STATUS_UNSUPPORTED;
    }
    memcpy(buf + 0x10U, &sc, sizeof(sc));
    return FUXI_H16_CISP_STATUS_OK;
}

uint32_t fuxi_h16_build_pool_reply(uint32_t ch, FuxiH16PoolEntry *entries, uint32_t max_entries)
{
    if (entries == NULL || max_entries == 0U || ch >= FUXI_H16_MAX_CHANNELS) {
        return 0U;
    }
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    (void)fuxi_h16_channel_to_sensor(ch, &sid, NULL);
    /* Default binned sensor dimensions for active channel pools (non-zero, 16x4 aligned). */
    const uint32_t base_w = ((uint32_t)kSensorFullW[sid] >> 1) & ~15U;
    const uint32_t base_h = ((uint32_t)kSensorFullH[sid] >> 1) & ~3U;

    const uint32_t num_pools = (uint32_t)(sizeof(kPoolTypes) / sizeof(kPoolTypes[0]));
    const uint32_t count = max_entries < num_pools ? max_entries : num_pools;
    for (uint32_t i = 0U; i < count; ++i) {
        const uint16_t pt = kPoolTypes[i];
        uint32_t w = base_w ? base_w : 1280U;
        uint32_t h = base_h ? base_h : 960U;
        uint32_t stride = w;
        uint32_t flags_18 = 4U;

        if (pt == FUXI_H16_POOL_TYPE_META || pt == FUXI_H16_POOL_TYPE_STILL_META) {
            /* Matches the size of 0x010d +0x068 */
            w = FUXI_H16_META_POOL_W;
            h = FUXI_H16_META_POOL_H;
            stride = FUXI_H16_META_POOL_STRIDE;
        } else if (pt == FUXI_H16_POOL_TYPE_PDE_META || pt == FUXI_H16_POOL_TYPE_AUX_META) {
            /* Matches 0x010d +0x10c/+0x144 = 0x4000 B (16,384 B). */
            w = 1024U;
            h = 8U;
            stride = 2048U;
        } else if (pt == FUXI_H16_POOL_TYPE_PREPOST_LTM_THUMB ||
                   pt == FUXI_H16_POOL_TYPE_2C ||
                   pt == FUXI_H16_POOL_TYPE_WSEG_THUMB) {
            w = 320U;
            h = 240U;
            stride = (pt == FUXI_H16_POOL_TYPE_2C) ? (w * 4U) : w;
        } else if (pt >= FUXI_H16_POOL_TYPE_DEGHOST_A && pt <= FUXI_H16_POOL_TYPE_DEGHOST_B) {
            w = 1008U;
            h = 756U;
            stride = w;
        } else if (pt == FUXI_H16_POOL_TYPE_21) {
            /* H16ISP 0x24ebfdc2c validates entry+0x18 == 0x23. */
            w = 640U;
            h = 480U;
            stride = w;
            flags_18 = 0x23U;
        } else if (pt == FUXI_H16_POOL_TYPE_RAW) {
            stride = ((w * 10U) + 7U) / 8U;
        }

        uint8_t *e = (uint8_t *)&entries[i];
        memset(e, 0, sizeof(entries[i]));
        wr_u16(e, 0x00U, pt);                               /* +0x00: pool_type */
        wr_u16(e, 0x02U, FUXI_H16_MAKE_POOL_ID(ch, pt));    /* +0x02: pool_id */
        wr_u16(e, 0x04U, (uint16_t)h);                      /* +0x04: height */
        wr_u16(e, 0x06U, (uint16_t)w);                      /* +0x06: width */
        wr_u32(e, 0x08U, stride);                           /* +0x08: stride / bytesPerRow */
        wr_u16(e, 0x0CU, 3U);                               /* +0x0c: max_buf_idx (H16ISP adds +1 => 4) */
        wr_u16(e, 0x0EU, (uint16_t)((stride > 0xFFFFU) ? 0xFFFFU : stride)); /* +0x0e: plane_stride */
        wr_u32(e, 0x10U, (pt >= FUXI_H16_POOL_TYPE_DEGHOST_A && pt <= FUXI_H16_POOL_TYPE_DEGHOST_B)
                             ? (w >> 3) : w);               /* +0x10: width (or w/8 for 0x22..0x27) */
        wr_u32(e, 0x14U, h);                                /* +0x14: height */
        wr_u32(e, 0x18U, flags_18);                         /* +0x18: pool class / flags */
    }
    return count;
}

uint16_t fuxi_h16_fill_shared_raw_pool_info(const FuxiH16Controller *ctrl, uint8_t *buf, uint32_t size)
{
    if (ctrl == NULL || buf == NULL || size < 0x34U) {
        return FUXI_H16_CISP_STATUS_ERROR;
    }
    const uint16_t group_id  = rd_u16(buf, 0x08U);
    const uint16_t ch_mask   = rd_u16(buf, 0x0AU);
    const uint16_t pool_type = rd_u16(buf, 0x0CU);

    uint32_t max_w = 0U;
    uint32_t max_h = 0U;
    uint32_t max_stride = 0U;
    uint32_t primary_ch = 0U;
    uint32_t found = 0U;

    const uint32_t mask = (ch_mask != 0U) ? (uint32_t)ch_mask : 1U;
    for (uint32_t ch = 0U; ch < ctrl->num_channels && ch < FUXI_H16_MAX_CHANNELS; ++ch) {
        if ((mask & (1U << ch)) == 0U) continue;
        QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
        if (!fuxi_h16_channel_to_sensor(ch, &sid, NULL)) continue;
        const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc(sid, ctrl->ch[ch].active_mode);
        const uint32_t w = (md && md->raw_width)  ? md->raw_width  : ((uint32_t)kSensorFullW[sid] >> 1);
        const uint32_t h = (md && md->raw_height) ? md->raw_height : ((uint32_t)kSensorFullH[sid] >> 1);
        const uint32_t st = (md && md->raw_stride) ? md->raw_stride : (((w * 10U) + 7U) / 8U);
        if (!found) {
            primary_ch = ch;
            found = 1U;
        }
        if (w > max_w) max_w = w;
        if (h > max_h) max_h = h;
        if (st > max_stride) max_stride = st;
    }

    if (max_w == 0U || max_h == 0U) {
        max_w = 4032U;
        max_h = 3024U;
        max_stride = ((max_w * 10U) + 7U) / 8U;
    }

    /* Exact V57AP 0x3409 reply payload at msg+0x10..+0x33 (36 B; verified in H16ISP 0x24ebb6dbc / 0x24ebb715c). */
    memset(buf + 0x10U, 0, 0x24U);
    wr_u32(buf, 0x10U, (uint32_t)FUXI_H16_MAKE_POOL_ID(primary_ch, pool_type)); /* +0x10: pool_id */
    wr_u16(buf, 0x16U, (uint16_t)(group_id + 1U));  /* +0x16: groupID (1-based) */
    wr_u16(buf, 0x18U, pool_type);                  /* +0x18: pool_type (1/7/8) */
    wr_u16(buf, 0x20U, (uint16_t)((max_stride > 0xFFFFU) ? 0xFFFFU : max_stride)); /* +0x20: stride */
    wr_u32(buf, 0x24U, max_w);                      /* +0x24: width (MUST be non-zero!) */
    wr_u32(buf, 0x28U, max_h);                      /* +0x28: height (MUST be non-zero!) */
    wr_u16(buf, 0x2EU, 0U);                         /* +0x2e: companding_mode = 0 (uncompressed linear) */
    wr_u16(buf, 0x30U, 0U);                         /* +0x30: raw_fmt = 0 (Bayer RAW) */
    wr_u8(buf,  0x32U, 1U);                         /* +0x32: bit_depth_enum = 1 (10-bit -> 'qb28') */
    return FUXI_H16_CISP_STATUS_OK;
}

int fuxi_h16_fill_cal_nvm_lsc(uint32_t ch, uint32_t probed, const QcomCamLscTable *lsc,
                              FuxiH16CalNvmLsc *out)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (out == NULL) {
        return 0;
    }
    memset(out, 0, sizeof(*out));
    if (probed == 0U || !fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0;
    }

    const uint32_t full_w = (uint32_t)kSensorFullW[sid];
    const uint32_t full_h = (uint32_t)kSensorFullH[sid];
    out->num_x     = (uint8_t)FUXI_EEPROM_LSC_W; /* 17 */
    out->num_y     = (uint8_t)FUXI_EEPROM_LSC_H; /* 13 */
    out->reserved0 = 0U;

    for (uint32_t x = 0U; x < FUXI_EEPROM_LSC_W; ++x) {
        out->x_nodes[x] = (x * (full_w - 1U)) / (FUXI_EEPROM_LSC_W - 1U);
    }
    for (uint32_t y = 0U; y < FUXI_EEPROM_LSC_H; ++y) {
        out->y_nodes[y] = (y * (full_h - 1U)) / (FUXI_EEPROM_LSC_H - 1U);
    }

    const int use_cal = (lsc != NULL && lsc->valid != 0U) ? 1 : 0;
    size_t dst_off = 0U;
    for (uint32_t node = 0U; node < FUXI_EEPROM_LSC_NODES; ++node) {
        for (uint32_t c = 0U; c < 4U; ++c) {
            const uint16_t g = use_cal ? lsc->gain_q10[c][node] : 1024U;
            wr_u16(out->lsc_table, dst_off, g);
            dst_off += 2U;
        }
    }
    out->data_len  = (uint16_t)dst_off; /* 17 * 13 * 4 * 2 = 1768 B */
    out->bit_depth = 10U;
    out->valid     = 1U;
    return 1;
}

int fuxi_h16_fill_lsc_poly_from_lsc(uint32_t ch, uint32_t cfg_idx, uint32_t probed,
                                    const QcomCamLscTable *lsc, uint8_t out_72[72])
{
    if (out_72 == NULL) {
        return 0;
    }
    memset(out_72, 0, FUXI_H16_LSC_POLY_BYTES);
    const uint32_t ncfg = fuxi_h16_channel_num_configs(ch, probed);
    if (probed == 0U || ncfg == 0U || cfg_idx >= ncfg) {
        return 0;
    }

    FuxiH16LscPolyCoeffs poly;
    memset(&poly, 0, sizeof(poly));
    poly.status     = 0U;
    poly.opcode     = (uint16_t)FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET;
    poly.flags      = 0U;
    poly.channel    = ch;
    poly.config_idx = cfg_idx;
    poly.coeffs[0]  = FUXI_H16_LSC_Q56_ONE; /* Flat unity identity by default: 1.0 in Q7.56 */

    /* Pure-integer 3-ring radial quadratic fit g(r^2) = c0 + c1*r^2 + c2*r^4 in Q7.56. */
    if (lsc != NULL && lsc->valid != 0U) {
        uint64_t sum0 = 0ULL, sum1 = 0ULL, sum2 = 0ULL;
        uint32_t cnt0 = 0U,   cnt1 = 0U,   cnt2 = 0U;
        for (uint32_t y = 0U; y < FUXI_EEPROM_LSC_H; ++y) {
            const int32_t dy = (int32_t)y - 6;
            const uint32_t dy2_q10 = ((uint32_t)(dy * dy) * 1024U) / 36U;
            for (uint32_t x = 0U; x < FUXI_EEPROM_LSC_W; ++x) {
                const int32_t dx = (int32_t)x - 8;
                const uint32_t dx2_q10 = ((uint32_t)(dx * dx) * 1024U) / 64U;
                const uint32_t r2_q10  = (dx2_q10 + dy2_q10) >> 1;
                const uint32_t idx     = y * FUXI_EEPROM_LSC_W + x;
                const uint32_t g_avg   = ((uint32_t)lsc->gain_q10[1][idx] +
                                          (uint32_t)lsc->gain_q10[2][idx] + 1U) >> 1;
                if (r2_q10 <= 64U) {
                    sum0 += g_avg;
                    cnt0++;
                } else if (r2_q10 >= 384U && r2_q10 <= 640U) {
                    sum1 += g_avg;
                    cnt1++;
                } else if (r2_q10 >= 768U) {
                    sum2 += g_avg;
                    cnt2++;
                }
            }
        }
        if (cnt0 > 0U && cnt1 > 0U && cnt2 > 0U) {
            const uint64_t g0 = sum0 / cnt0;
            if (g0 > 0ULL) {
                const int64_t y0 = 1024LL;
                const int64_t y1 = (int64_t)(((sum1 / cnt1) * 1024ULL + (g0 >> 1)) / g0);
                const int64_t y2 = (int64_t)(((sum2 / cnt2) * 1024ULL + (g0 >> 1)) / g0);
                int64_t c0_q10 = y0;
                int64_t c1_q10 = -3LL * y0 + 4LL * y1 - y2;
                int64_t c2_q10 =  2LL * y0 - 4LL * y1 + 2LL * y2;
                /* Clamp to [-8.0, +8.0] in Q10 so shifting << 46 to Q7.56 never overflows int64_t. */
                if (c1_q10 < -8192LL) c1_q10 = -8192LL;
                if (c1_q10 >  8192LL) c1_q10 =  8192LL;
                if (c2_q10 < -8192LL) c2_q10 = -8192LL;
                if (c2_q10 >  8192LL) c2_q10 =  8192LL;
                poly.coeffs[0] = (int64_t)((uint64_t)c0_q10 << 46);
                poly.coeffs[1] = (c1_q10 >= 0LL)
                                     ? (int64_t)((uint64_t)c1_q10 << 46)
                                     : -(int64_t)((uint64_t)(-c1_q10) << 46);
                poly.coeffs[2] = (c2_q10 >= 0LL)
                                     ? (int64_t)((uint64_t)c2_q10 << 46)
                                     : -(int64_t)((uint64_t)(-c2_q10) << 46);
            }
        }
    }

    memcpy(out_72, &poly, sizeof(poly));
    return 1;
}

int fuxi_h16_fill_lsc_poly(uint32_t ch, uint32_t cfg_idx, uint32_t probed, uint8_t out_72[72])
{
    return fuxi_h16_fill_lsc_poly_from_lsc(ch, cfg_idx, probed, NULL, out_72);
}

int fuxi_h16_build_multicam_create(const FuxiH16MultiCamSessionIn *in,
                                   FuxiH16CispMultiCamCreate *out)
{
    if (in == NULL || out == NULL || in->num_groups == 0U || in->num_groups >= 4U) {
        return 0;
    }
    memset(out, 0, sizeof(*out));
    out->hdr.opcode = (uint16_t)FUXI_CISP_CMD_MULTICAM_SESSION_CREATE;
    out->hdr.status = FUXI_H16_CISP_STATUS_OK;
    out->num_groups = in->num_groups;

    uint16_t union_mask = 0U;
    for (uint32_t i = 0U; i < 6U; ++i) {
        out->chan_params[i] = in->chan_params[i];
    }
    for (uint32_t g = 0U; g < (uint32_t)in->num_groups; ++g) {
        const uint16_t m = (uint16_t)(in->groups[g].ch_mask & 0x3FU);
        union_mask = (uint16_t)(union_mask | m);
        out->groups[g].popcount = popcount16(m);
        out->groups[g].mask     = m;
        out->groups[g].field4   = in->groups[g].field4;
        out->groups[g].field2   = in->groups[g].field2;
    }
    if (union_mask == 0U) {
        return 0;
    }
    out->union_mask     = union_mask;
    out->total_channels = popcount16(union_mask);
    return 1;
}

/* ---- Authentic 79-Slot V57AP META / STILL_META Writer ---- */
static size_t align16_sz(size_t n)
{
    return (n + 15U) & ~(size_t)15U;
}

/* 100-byte motion samples. Layout from the H16ISP dump at 0x24eccbc24: +0x00 Tisp, +0x08 Tmot, +0x10 type,
 * +0x16 convergence, +0x18 Wq Xq Yq Zq (Q30), +0x28 gravity, +0x34 Wp Xp Yp Zp (Q30), +0x44 acceleration,
 * +0x54 gyro bias, +0x58 yaw, pitch and roll rate (Q16). H16ISP publishes the time, convergence, Wq..Zq and
 * gravity (0x24ebedb70..0x24ebedbc0). Gravity has no source yet. Tisp is in 24 MHz ticks and Tmot in
 * microseconds: H16ISP multiplies Tmot by the ticks per microsecond (0x24ebd5fe8..0x24ebd6020). */
#define FUXI_H16_TICKS_PER_US 24U
static uint16_t write_motion_samples(uint8_t *dst, size_t bytes, const QcomCamMotionBatch *motion)
{
    uint32_t cnt = motion->count;
    if (cnt > bytes / FUXI_H16_META_MOTION_STRIDE) cnt = (uint32_t)(bytes / FUXI_H16_META_MOTION_STRIDE);
    for (uint32_t i = 0U; i < cnt; ++i) {
        const QcomCamMotionSample *ms = &motion->samples[i];
        uint8_t *ent = dst + (size_t)i * FUXI_H16_META_MOTION_STRIDE;
        wr_u64(ent, 0x00U, ms->timestamp_ns);
        wr_u64(ent, 0x08U, (ms->timestamp_ns + FUXI_H16_TICKS_PER_US / 2U) / FUXI_H16_TICKS_PER_US);
        wr_i32(ent, 0x18U, ms->q.w);
        wr_i32(ent, 0x1CU, ms->q.x);
        wr_i32(ent, 0x20U, ms->q.y);
        wr_i32(ent, 0x24U, ms->q.z);
        wr_i32(ent, 0x58U, ms->w_q16[1]);
        wr_i32(ent, 0x5CU, ms->w_q16[0]);
        wr_i32(ent, 0x60U, ms->w_q16[2]);
    }
    return (uint16_t)cnt;
}

/* Position (or, with size set, length) on the raw image as a position on the frame of the format, in pixels. */
static uint16_t raw_q16_to_frame(uint32_t v_q16, uint32_t part_q16, uint16_t frame, int size)
{
    const uint32_t part = part_q16 ? part_q16 : 65536U;
    const uint32_t off  = size ? 0U : ((65536U - part) / 2U);
    const uint64_t v    = (v_q16 > off) ? (((uint64_t)(v_q16 - off) * frame) / part) : 0ULL;
    return (uint16_t)((v < frame) ? v : frame);
}

/* Sharpness sum of a client window: the cells of the focus region, by the share of each inside the window. */
static uint64_t af_window_sum(const FuxiH16MetaSnapshot *snap, uint32_t win)
{
    const uint32_t n  = QCOM_CAM_AF_CELL_GRID;
    const uint32_t gx = snap->af.grid_w_q16 ? snap->af.grid_x_q16 : snap->af.roi.x_q16;
    const uint32_t cw = (snap->af.grid_w_q16 ? snap->af.grid_w_q16 : snap->af.roi.w_q16) / n, ch = snap->af.roi.h_q16 / n;
    if (cw == 0U || ch == 0U) return 0ULL;
    const uint32_t fw = snap->frame_w_q16 ? snap->frame_w_q16 : 65536U, fh = snap->frame_h_q16 ? snap->frame_h_q16 : 65536U;
    const uint32_t x0 = (65536U - fw) / 2U + (uint32_t)((uint64_t)snap->af_win[win][0] * fw / 1000U);
    const uint32_t y0 = (65536U - fh) / 2U + (uint32_t)((uint64_t)snap->af_win[win][1] * fh / 1000U);
    const uint32_t x1 = x0 + (uint32_t)((uint64_t)snap->af_win[win][2] * fw / 1000U);
    const uint32_t y1 = y0 + (uint32_t)((uint64_t)snap->af_win[win][3] * fh / 1000U);
    uint64_t sum = 0ULL;
    for (uint32_t r = 0U; r < n; r++) {
        const uint32_t cy0 = snap->af.roi.y_q16 + r * ch, cy1 = cy0 + ch;
        const uint32_t top = (cy0 > y0) ? cy0 : y0, bottom = (cy1 < y1) ? cy1 : y1;
        if (bottom <= top) continue;
        for (uint32_t c = 0U; c < n; c++) {
            const uint32_t cx0 = gx + c * cw, cx1 = cx0 + cw;
            const uint32_t left = (cx0 > x0) ? cx0 : x0, right = (cx1 < x1) ? cx1 : x1;
            if (right <= left) continue;
            sum += snap->af.cell_sum[r * n + c] * (((uint64_t)(right - left) << 8) / cw) * (((uint64_t)(bottom - top) << 8) / ch) >> 16;
        }
    }
    return sum;
}

/* Slots 7, 8 and 19 of a still frame in a linear encoding. NRFV4 undoes the encoding (0x79590), fuses, and then takes
 * the tone curves from here (LocalToneMapping::LTM): local curve by position, global LTM curve as a gain, global tone
 * curve for each of R, G and B. The first is the curve of TMC141, which the official pipeline applies in GTM131 and
 * LTM201, the same in every cell; the second is the identity and the third the official GAMMA151 curve of the sensor. */
static size_t write_linear_slots(uint8_t *buf, size_t cursor, const FuxiH16MetaSnapshot *snap, uint32_t tone)
{
    uint8_t *s7 = buf + cursor;
    wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_ISP * 4U, (uint32_t)cursor);
    for (uint32_t k = 0U; k < 3U; ++k) {
        /* AWBRGain, AWBGGain, AWBBGain (0x24ebdf548, 0x24ebdf5cc, 0x24ebdf124) */
        wr_u16(s7, 0x0058U + k * 2U, snap->t3a.wb_gains_q12[k] ? (uint16_t)snap->t3a.wb_gains_q12[k] : 4096U);
    }
    wr_u8(s7, 0x0082U, 1U);            /* ToneCurve and BlackLevel are valid (0x24ebdf010, 0x24ebdf910) */
    wr_u8(s7, 0x0083U, (uint8_t)tone); /* ToneCurve */
    /* BlackLevel of 65535 in the encoded picture. The IFE subtracts the pedestal of the sensor; the sRGB encoding has
     * one of its own. */
    wr_u16(s7, 0x00A8U, (tone == QCOM_CAM_STILL_TONE_SRGB) ? (uint16_t)(QCOM_CAM_STILL_SRGB_PEDESTAL10 * 64U) : 0U);
    cursor += align16_sz(FUXI_H16_META_SZ_ISP);

    uint8_t *s8 = buf + cursor;
    wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_TONE * 4U, (uint32_t)cursor);
    uint16_t knots[257];
    qcom_cam_isp_gamma_knots(snap->phys_sensor, QCOM_CAM_TRANSFER_SDR, snap->color.lux_idx, knots);
    for (uint32_t k = 0U; k < 257U; ++k) {
        wr_u16(s8, 0x0024U + k * 2U, (uint16_t)(((uint32_t)knots[k] * 65535U + 511U) / 1023U)); /* GlobalToneCurveLookUpTable */
    }
    uint16_t curve[FUXI_H16_META_LTM_BINS];
    if (snap->color.adrc_q8 != 0U) {
        qcom_cam_isp_tone_curve(snap->phys_sensor, snap->color.lux_idx, snap->color.adrc_q8, curve);
    } else {
        for (uint32_t b = 0U; b < FUXI_H16_META_LTM_BINS; ++b) curve[b] = (uint16_t)((b * 65535U + 32U) / 64U);
    }
    wr_u8(s8, 0x0228U, 1U);            /* LTMEnabled */
    for (uint32_t b = 0U; b < FUXI_H16_META_LTM_BINS; ++b) {
        wr_u16(s8, 0x0282U + b * 2U, curve[b]); /* AverageLTM (0x24ebe0248) */
    }
    cursor += align16_sz(FUXI_H16_META_SZ_TONE);

    uint8_t *s19 = buf + cursor;
    uint8_t *t19 = s19 + FUXI_H16_META_LTM_TAIL;
    wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_LTM * 4U, (uint32_t)cursor);
    /* Cells of whole pixel pairs that cover the picture; NRFV4 0x76390 centres the grid on it. */
    const uint16_t cell_w = (uint16_t)(((snap->out_width + 2U * FUXI_H16_META_LTM_COLS - 1U) /
                                        (2U * FUXI_H16_META_LTM_COLS)) * 2U);
    const uint16_t cell_h = (uint16_t)(((snap->out_height + 2U * FUXI_H16_META_LTM_ROWS - 1U) /
                                        (2U * FUXI_H16_META_LTM_ROWS)) * 2U);
    wr_u16(s19, 0x0000U, 1U);          /* valid (0x24ebe2fc8) */
    wr_u16(s19, 0x0002U, FUXI_H16_META_LTM_COLS);
    wr_u16(s19, 0x0004U, FUXI_H16_META_LTM_ROWS);
    for (uint32_t c = 0U; c < FUXI_H16_META_LTM_COLS * FUXI_H16_META_LTM_ROWS; ++c) {
        for (uint32_t b = 0U; b < FUXI_H16_META_LTM_BINS; ++b) {
            wr_u16(s19, 0x000AU + (c * FUXI_H16_META_LTM_BINS + b) * 2U, curve[b]);
        }
    }
    wr_u16(t19, 0x000AU, FUXI_H16_META_LTM_BINS); /* bins of a line (0x24ebe34c8) */
    for (uint32_t k = 0U; k < 257U; ++k) {
        wr_u16(t19, 0x0016U + k * 2U, (uint16_t)((k * 65535U + 128U) / 256U)); /* GlobalLTMLookUpTable (0x24ebe3168) */
    }
    wr_u16(t19, 0x0218U, FUXI_H16_META_LTM_BINS); /* bins (0x24ebe34e8) */
    wr_u32(t19, 0x0222U, 256U);        /* ispSoftDGain, Q8 (0x24ebe3000) */
    wr_u16(t19, 0x0226U, cell_w);      /* cell size of the table in version 4 (0x24ebe353c) */
    wr_u16(t19, 0x0228U, cell_h);
    wr_u16(t19, 0x0242U, cell_w);      /* and in version 5, taken from ISP version 18 on (0x24ebe3344, 0x24ebe33c4) */
    wr_u16(t19, 0x0244U, cell_h);
    return cursor + FUXI_H16_META_SZ_LTM;
}

size_t fuxi_h16_write_meta_buffer(uint8_t *buf, size_t buf_len, const FuxiH16MetaSnapshot *snap)
{
    if (buf == NULL || snap == NULL || buf_len < sizeof(FuxiH16MetaHeader)) {
        return 0U;
    }

    /* Zero header + reachable metadata footprint (capped at buf_len). */
    const uint32_t tone = snap->color.tone & QCOM_CAM_STILL_TONE_CURVE_MASK;
    const size_t max_used_est = (tone != 0U) ? FUXI_H16_META_BUF_SIZE : FUXI_H16_META_STREAM_BYTES;
    const size_t zero_len = (buf_len < max_used_est) ? buf_len : max_used_est;
    memset(buf, 0, zero_len);

    /* Base 79-slot header (+0x00..+0x14f) */
    wr_u32(buf, 0x00U, 1U);                      /* metaVersion */
    wr_u64(buf, 0x04U, snap->capture_ts);        /* captureTimestamp (unaligned u64) */
    wr_u32(buf, 0x0CU, snap->frame_seq);         /* frameCounter */
    wr_u32(buf, 0x10U, FUXI_H16_META_MAX_SLOTS); /* totalNumberOfDescriptors = 79 */

    size_t cursor = align16_sz(sizeof(FuxiH16MetaHeader)); /* 0x150 (336 B, 16 B aligned) */

    const uint16_t raw_w  = snap->raw_width ? snap->raw_width : 1920U;
    const uint16_t raw_h  = snap->raw_height ? snap->raw_height : 1080U;
    /* Rectangles on the sensor count in the pixels of the selected format: CMCapture 0x1b04e8178 divides
     * SensorRawValidBufferRect or TotalSensorCropRect by RawSensorWidth x RawSensorHeight. */
    const uint16_t frame_w = snap->frame_width ? snap->frame_width : raw_w;
    const uint16_t frame_h = snap->frame_height ? snap->frame_height : raw_h;
    const uint16_t cx = snap->crop[2] ? snap->crop[0] : 0U;
    const uint16_t cy = snap->crop[3] ? snap->crop[1] : 0U;
    const uint16_t cw = snap->crop[2] ? snap->crop[2] : frame_w;
    const uint16_t ch = snap->crop[3] ? snap->crop[3] : frame_h;
    const uint16_t out_w  = snap->out_width ? snap->out_width : raw_w;
    const uint16_t out_h  = snap->out_height ? snap->out_height : raw_h;
    const uint16_t full_w = snap->full_width ? snap->full_width : raw_w;
    const uint16_t full_h = snap->full_height ? snap->full_height : raw_h;
    const uint32_t shutter_us = (uint32_t)(snap->t3a.shutter_ns / 1000ULL);
    const uint16_t again_q8   = snap->t3a.again_q8 ? (uint16_t)snap->t3a.again_q8 : 256U;
    const uint16_t sdgain_q8  = snap->t3a.sensor_dgain_q8 ? (uint16_t)snap->t3a.sensor_dgain_q8 : 256U;
    const uint32_t idgain_q8  = snap->t3a.isp_dgain_q8 ? snap->t3a.isp_dgain_q8 : 256U;

    /* Mean lens shift in um Q8 */
    int32_t mean_ois_x_q8 = 0;
    int32_t mean_ois_y_q8 = 0;
    if (snap->hall.count > 0U) {
        int64_t sx = 0LL, sy = 0LL;
        for (uint32_t i = 0U; i < snap->hall.count; ++i) {
            int32_t dx = 0, dy = 0;
            qcom_cam_ois_hall_to_um_q8(snap->phys_sensor, snap->hall.samples[i].hall_x,
                                       snap->hall.samples[i].hall_y, &dx, &dy);
            sx += dx;
            sy += dy;
        }
        mean_ois_x_q8 = (int32_t)(sx / (int64_t)snap->hall.count);
        mean_ois_y_q8 = (int32_t)(sy / (int64_t)snap->hall.count);
    }

    /* Slot 0: Shared Input (0x0300 B) */
    if (cursor + FUXI_H16_META_SZ_INPUT <= buf_len) {
        uint8_t *s0 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_INPUT * 4U, (uint32_t)cursor);

        wr_u32(s0, 0x0000U, (uint32_t)snap->apple_sensor_id);
        wr_u32(s0, 0x0004U, snap->has_vcm ? (uint32_t)FUXI_VCM_AK7314_ADDR7 : 0U);
        wr_u32(s0, 0x0008U, snap->flash_available ? 1U : 0U);
        wr_u32(s0, 0x000CU, snap->flash_available ? 1U : 0U);
        wr_u32(s0, 0x0010U, (uint32_t)snap->bayer_phase);
        wr_u32(s0, 0x0014U, snap->readout_time_us ? snap->readout_time_us : 16000U);
        wr_u16(s0, 0x0018U, frame_w);
        wr_u16(s0, 0x001AU, frame_h);
        wr_u16(s0, 0x001CU, (snap->bin_h > 1U) ? 1U : 0U);
        wr_u16(s0, 0x001EU, (snap->bin_v > 1U) ? 1U : 0U);

        wr_u16(s0, 0x0020U, cx);
        wr_u16(s0, 0x0022U, cy);
        wr_u16(s0, 0x0024U, cw);
        wr_u16(s0, 0x0026U, ch);

        wr_u16(s0, 0x0028U, snap->flash_fired ? 1U : 0U);
        wr_u8(s0,  0x002AU, snap->flash_fired ? 1U : 0U);
        wr_u8(s0,  0x002BU, snap->is_still ? (uint8_t)FUXI_H16_PATH_STILL : snap->capture_path);
        wr_u8(s0,  0x002CU, 10U);
        wr_u8(s0,  0x002DU, 10U);
        wr_u8(s0,  0x002EU, snap->cfg_idx);
        wr_u8(s0,  0x002FU, snap->lsc_from_eeprom ? 1U : 0U);
        wr_u32(s0, 0x0030U, snap->fps_q8 ? snap->fps_q8 : (30U << 8));
        wr_u16(s0, 0x0034U, cx);
        wr_u16(s0, 0x0036U, cy);
        wr_u16(s0, 0x0038U, cw);
        wr_u16(s0, 0x003AU, ch);
        wr_u16(s0, 0x0040U, 256U);
        wr_u16(s0, 0x0042U, (snap->bin_h > 1U) ? 1U : 0U);
        wr_u16(s0, 0x0044U, 0U);
        wr_u16(s0, 0x0046U, 0U);
        wr_u8(s0,  0x0048U, snap->flash_fired ? 2U : 0U);
        wr_u16(s0, 0x0052U, snap->eeprom.af_valid ? snap->eeprom.af_inf_dac : FUXI_VCM_DEFAULT_INF_DAC);
        wr_u16(s0, 0x0054U, snap->eeprom.af_valid ? snap->eeprom.af_macro_dac : FUXI_VCM_DEFAULT_MACRO_DAC);
        wr_u16(s0, 0x0056U, snap->color_bias[0]);
        wr_u16(s0, 0x0058U, snap->color_bias[1]);
        wr_u16(s0, 0x005AU, snap->color_bias[2]);
        wr_u16(s0, 0x005CU, snap->color_bias[3]);
        wr_u16(s0, 0x005EU, snap->raw_stride);
        memcpy(s0 + 0x0060U, "Fuxi-SM8550-Titan780-1.0", 25U);
        memcpy(s0 + 0x0080U, "2026-12-24", 11U);
        /* sensorTemperature (C); H16ISP 0x24ebd9684 skips the attachment for 0 and 0xFFFF */
        wr_i16(s0, 0x0150U, snap->t3a.sensor_temp_valid ? (int16_t)snap->t3a.sensor_temp_c : (int16_t)-1);
        /* V57AP H16ISP.mediacapture (0x24ebda110, 0x24ebda3ac, 0x24ebdbb3c, 0x24ecc1cac):
         *   Slot 0 +0x153 = SynchronizedStreamsIsPrimaryStream (BOOL)
         *   Slot 0 +0x1F8 = bit31 valid | [27:24] synced_ch_count | [23:0] SynchronizedStreamsCaptureID */
        wr_u8(s0,  0x0153U, snap->sync_is_primary ? 1U : 0U);
        /* ISOBase (0x24ebd91ac). ISOSpeedRating is this times AGC, sensorDGain and ispDGain (0x24ebd5de4, 0x24ebffe6c). */
        wr_u32(s0, 0x0168U, FUXI_H16_ISO_BASE);
        wr_u32(s0, 0x0178U, snap->black_level10);
        wr_u16(s0, 0x017CU, 800U); /* strobeCurrentMax (mA) */
        wr_u16(s0, 0x017EU, snap->flash_fired ? snap->strobe_current_ma : 0U);
        wr_u16(s0, 0x0180U, snap->flash_fired ? snap->strobe_cct_k : 0U);
        /* ispDGainRangeExpansionFactor (Q8.8). BWFrameStatistics divides AGC * sensorDGain * ispDGain by
         * it and returns NaN for 0, which aborts cameracaptured on still capture. ispDGain below is
         * the complete ISP gain, so the factor is 1.0. */
        wr_u16(s0, 0x0184U, 256U);
        wr_u32(s0, 0x0188U, 24000000U); /* timeStampFrequency */
        wr_u32(s0, 0x01A4U, snap->has_ois ? 1U : 0U);
        wr_u32(s0, 0x01A8U, snap->sphere_status);
        wr_u32(s0, 0x01ACU, snap->sphere_mode);
        wr_u16(s0, 0x01B0U, full_w);
        wr_u16(s0, 0x01B2U, full_h);
        /* zoomFactorScaler0/1 are UQ6.10 (1.0x = 1024): CMCapture scales FinalCropRect by this value. */
        const uint32_t zoom_q8  = snap->zoom_q8 ? snap->zoom_q8 : FUXI_H16_ZOOM_1X_Q8;
        const uint32_t zoom_q10 = (zoom_q8 > (0xFFFFU >> 2)) ? 0xFFFFU : (zoom_q8 << 2);
        wr_u16(s0, 0x01BCU, (uint16_t)zoom_q10);
        wr_u16(s0, 0x01BEU, (uint16_t)zoom_q10);
        wr_u16(s0, 0x01CAU, (uint16_t)snap->channel);
        wr_u64(s0, 0x01D4U, snap->torch_on_ts);
        wr_u64(s0, 0x01DCU, snap->torch_off_ts);
        wr_u32(s0, 0x01F8U, snap->sync_word);
        wr_i32(s0, 0x0204U, (int32_t)snap->af.cur_dac);
        if ((uint32_t)snap->phys_sensor < (uint32_t)QCOM_CAM_SENSOR_COUNT) {
            /* H16ISP 0x24ebda14c, 0x24ebd87bc: mm Q16.16, published in um.
             * EffectiveFocalLength at +0x20C; PinholeCameraFocalLength at +0x260 when +0x2F4 is set. */
            wr_i32(s0, 0x020CU, kV57FocalMmQ16[snap->phys_sensor]);
            wr_i32(s0, 0x0260U, snap->pinhole_f_q16 ? snap->pinhole_f_q16 : kV57FocalMmQ16[snap->phys_sensor]);
            wr_u8(s0, 0x02F4U, 1U);
        }
        wr_u64(s0, 0x0224U, snap->preflash_on_ts);
        wr_u64(s0, 0x022CU, snap->preflash_off_ts);
        wr_u32(s0, 0x0250U, snap->af.auto_enabled ? 1U : 0U);
        wr_i32(s0, 0x0264U, mean_ois_x_q8);
        wr_i32(s0, 0x0268U, mean_ois_y_q8);
        wr_u16(s0, 0x027AU, 0U); /* HardwareEvents */
        wr_u16(s0, 0x028CU, cx);
        wr_u16(s0, 0x028EU, cy);
        wr_u16(s0, 0x0290U, cw);
        wr_u16(s0, 0x0292U, ch);
        if (snap->sec_width != 0U && snap->sec_height != 0U) { /* SecondaryScalerTotalSensorCropRect, 0x24ebd8efc */
            for (uint32_t i = 0U; i < 4U; i++) wr_u16(s0, 0x02A4U + i * 2U, snap->sec_crop[i]);
        }
        wr_u16(s0, 0x02B8U, 0U);
        wr_u16(s0, 0x02BAU, 0U);
        wr_u16(s0, 0x02BCU, frame_w); /* RawSensorWidth, 0x24ebd9430 */
        wr_u16(s0, 0x02BEU, frame_h); /* RawSensorHeight, 0x24ebd93ac */
        if ((snap->sync_word & 0x80000000U) != 0U) {
            /* Synchronized group primary PortType fields gated by Slot 0 +0x1F8 bit 31 */
            wr_u8(s0,  0x0390U, 1U); /* AutoFocusRecommendedPrimaryPortType, 0x24ebda61c */
            wr_u16(s0, 0x0392U, (uint16_t)snap->sync_af_ch);
            wr_u8(s0,  0x03ECU, 1U);
            wr_u16(s0, 0x03EEU, (uint16_t)snap->sync_primary_ch);
        }

        cursor += align16_sz(FUXI_H16_META_SZ_INPUT);
    }

    /* Slot 1: Shared Output (0x1320 B; +0x00c..+0x100b is 4x1024 B RGBY histogram array).
     * Keep bHistEnabled=0 until all 4 RGBY 256-bin histograms are populated: in V57AP
     * H16ISP.mediacapture (0x24ebee510..0x24ebee6d0), bHistEnabled=1 with bHistSelSrcRGBY=0
     * emits Histogram_RChannel without Histogram_GChannel, crashing CMCapture's autofocus
     * processBuffer+0x11f4 (CFDataGetBytePtr(NULL) SIGSEGV in cameracaptured). */
    if (cursor + FUXI_H16_META_SZ_OUTPUT <= buf_len) {
        uint8_t *s1 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_OUTPUT * 4U, (uint32_t)cursor);

        wr_u16(s1, FUXI_H16_META_OUT_OFF_WIDTH, out_w);
        wr_u16(s1, FUXI_H16_META_OUT_OFF_HEIGHT, out_h);
        wr_u8(s1,  FUXI_H16_META_OUT_OFF_HIST_EN, 0U);
        wr_u8(s1,  FUXI_H16_META_OUT_OFF_HIST_RGBY, 0U);
        wr_u16(s1, FUXI_H16_META_OUT_OFF_HIST_BIN, 0U);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_LUX_U32, snap->t3a.lux);
        /* V57AP Slot 1 output/crop CGRects ({i32 x, i32 y, u32 w, u32 h}):
         * tag 0x55 (+0x104c primary / +0x102c unconditional fallback) emits ValidBufferRect;
         * tag 0xEE (+0x103c) emits SecondaryScalerValidBufferRect. Zero w/h breaks VTRotationCeleste (-12914)! */
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_55_FB + 8U,  (uint32_t)out_w);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_55_FB + 12U, (uint32_t)out_h);
        const int has_sec = (snap->sec_width != 0U && snap->sec_height != 0U) ? 1 : 0;
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_EE + 8U,     has_sec ? snap->sec_width : (uint32_t)out_w);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_EE + 12U,    has_sec ? snap->sec_height : (uint32_t)out_h);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_55_PRI + 8U,  (uint32_t)out_w);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_55_PRI + 12U, (uint32_t)out_h);
        /* The part of the sensor frame inside the valid rectangles above */
        const uint16_t pri[4] = { cx, cy, cw, ch };
        for (uint32_t i = 0U; i < 4U; i++) {
            wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_F9 + i * 4U, pri[i]);
            wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_FA + i * 4U, has_sec ? snap->sec_crop[i] : pri[i]);
            wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_FB + i * 4U, pri[i]);
        }
        wr_u8(s1,  FUXI_H16_META_OUT_OFF_RECT_16CD_EN, 0U);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_16C + 8U,  (uint32_t)out_w);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_16C + 12U, (uint32_t)out_h);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_16D + 8U,  (uint32_t)out_w);
        wr_u32(s1, FUXI_H16_META_OUT_OFF_RECT_16D + 12U, (uint32_t)out_h);

        cursor += align16_sz(FUXI_H16_META_SZ_OUTPUT);
    }

    /* Slot 2: Shared Auto Exposure (0x1704 B, ispDGain at +0x1484!) */
    if (cursor + FUXI_H16_META_SZ_AE <= buf_len) {
        uint8_t *s2 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_AE * 4U, (uint32_t)cursor);

        wr_u32(s2, 0x0000U, shutter_us);
        wr_u16(s2, 0x0004U, again_q8);
        wr_u16(s2, 0x0008U, sdgain_q8);
        wr_u16(s2, 0x000AU, 1U); /* AEStatsUpdated */
        wr_u8(s2,  0x000CU, snap->bracketing_active);
        wr_u8(s2,  0x000DU, snap->bracketing_count);
        wr_u8(s2,  0x000EU, snap->bracketing_last);
        wr_u8(s2,  0x000FU, snap->bracketing_pre); /* H16ISP 0x24ebc04b4: PreBracketFrameCaptureParams frame */
        wr_u32(s2, 0x0010U, snap->t3a.ae_settled ? 1U : 0U);
        const uint32_t flicker_q16 = (snap->t3a.antibanding_mode == (uint8_t)QCOM_CAM_ANTIBAND_50HZ)
                                         ? (50U << 16)
                                         : ((snap->t3a.antibanding_mode == (uint8_t)QCOM_CAM_ANTIBAND_60HZ)
                                                ? (60U << 16) : 0U);
        wr_u32(s2, 0x0014U, flicker_q16);
        wr_u32(s2, 0x001CU, snap->t3a.avg_luma10);
        wr_u32(s2, 0x0020U, snap->t3a.target_luma8 << 2);
        wr_u32(s2, 0x0024U, snap->t3a.lux);
        if ((snap->sync_word & 0x80000000U) != 0U) {
            wr_u8(s2, 0x00ADU, snap->sync_primary_ch);
        }
        wr_u32(s2, 0x023CU, snap->t3a.ae_manual ? 1U : 0U);
        wr_u32(s2, 0x0244U, snap->t3a.ae_settled ? 1U : 0U);
        /* Exposure compensation as a Q8 ratio, 256 at 0 EV: H16ISP adds its log2 to ExposureBias (0x24ebdd97c) */
        wr_u16(s2, 0x024CU, (uint16_t)(qcom_cam_chromatix_ev_bias_mult_q10(snap->t3a.ae_bias_q8) >> 2));
        wr_u16(s2, 0x024EU, snap->ae_metering_mode);
        const uint64_t eit = ((uint64_t)shutter_us * (uint64_t)again_q8) >> 8;
        wr_u64(s2, 0x0684U, eit);
        wr_u32(s2, 0x0690U, snap->t3a.ae_locked ? 1U : 0U);
        wr_u16(s2, 0x0694U, snap->t3a.ae_manual ? 1U : 0U);
        wr_u32(s2, 0x06ACU, snap->exp_bias_tag);
        wr_u32(s2, 0x06B0U, snap->manual_ae_tag);
        wr_u32(s2, 0x06C8U, shutter_us);
        wr_u16(s2, 0x06CCU, again_q8);
        wr_u16(s2, 0x06CEU, (uint16_t)(idgain_q8 & 0xFFFFU));
        wr_u16(s2, 0x06D0U, sdgain_q8);
        wr_u32(s2, 0x1484U, idgain_q8); /* Exact V57AP ispDGain offset */

        cursor += align16_sz(FUXI_H16_META_SZ_AE);
    }

    /* Slot 3: Shared Auto Focus (0x0eb8 B) */
    if (cursor + FUXI_H16_META_SZ_AF <= buf_len) {
        uint8_t *s3 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_AF * 4U, (uint32_t)cursor);

        const uint16_t af_moving = (uint16_t)qcom_cam_af_searching(&snap->af);
        /* focusingState. H16ISP 0x24ebde70c maps 2 -> status 2, 1 -> status 3 and anything else -> status 4.
         * CMCapture treats status 2 as a scan in progress (0x1b08c0404) and starts and completes the focus
         * indicator on its edges (0x1b04df51c, 0x1b04df5f0); status 4 is stable focus (0x1b04bfbf8). */
        const int contrast_scan = (snap->af.phase == QCOM_CAM_AF_COARSE_SWEEP ||
                                   snap->af.phase == QCOM_CAM_AF_FINE_SWEEP);
        int32_t focus_state = 0;
        if (af_moving) focus_state = (contrast_scan || snap->af.now_active) ? 2 : 1;

        /* focusingMethod, the method of the focus operation in progress: 0 NONE, 1 PDAF, 2 CBAF_ONESHOT,
         * 3 CBAF_PEAKTRACKING (H16ISP table 0x269344588). CMCapture reads it without the focus state: a movie
         * recording that starts on a PDAF frame waits until the method is another one (0x1b0673058, limit 10000 s
         * at 0x1b0c090c8), and a frame with a contrast method (CMCaptureCore 0x256d84e0c) belongs to a running scan,
         * so 0x1b04eba4c keeps it out of the metadata history and 0x1b062bcb8 rejects it as a reference. In the first
         * phase of the phase search the lens has not moved yet. */
        int32_t focus_method = 0;
        if (af_moving && snap->af.phase != QCOM_CAM_AF_PDAF_JUMP_1) focus_method = (contrast_scan || !snap->pdaf_active) ? 2 : 1;

        /* FocusPeakSumArray (H16ISP 0x24ebd5be4). CMCapture 0x1b04df95c..0x1b04df9dc keeps limits around each sum
         * after a focus operation and 0x1b04e07f4..0x1b04e0908 asks for a new one (0x8413) when the sums leave
         * them, or when all are 0. */
        for (uint32_t i = 0U; i < 16U; i++) wr_u64(s3, 0x001CU + i * 8U, (i < snap->af_win_cnt) ? af_window_sum(snap, i) : 0ULL);
        wr_i32(s3, 0x009CU, (int32_t)snap->af.roi.face_id);
        wr_u16(s3, 0x00A0U, raw_q16_to_frame(snap->af.roi.x_q16, snap->frame_w_q16, frame_w, 0));
        wr_u16(s3, 0x00A2U, raw_q16_to_frame(snap->af.roi.y_q16, snap->frame_h_q16, frame_h, 0));
        wr_u16(s3, 0x00A4U, raw_q16_to_frame(snap->af.roi.w_q16, snap->frame_w_q16, frame_w, 1));
        wr_u16(s3, 0x00A6U, raw_q16_to_frame(snap->af.roi.h_q16, snap->frame_h_q16, frame_h, 1));
        wr_u16(s3, 0x01A8U, af_moving);
        wr_u16(s3, 0x01ACU, snap->af_mode);
        wr_u16(s3, 0x0AA0U, snap->pdaf_active ? 1U : 0U);
        wr_u16(s3, 0x0AA2U, 1U); /* AFStatsUpdated */
        wr_u32(s3, 0x0AA4U, snap->manual_focus_tag);
        wr_i32(s3, 0x0AA8U, focus_state);
        wr_u8(s3,  0x0AACU, snap->af.continuous ? 1U : 0U);
        wr_u8(s3,  0x0AADU, snap->pdaf_active ? 1U : 0U);
        wr_i32(s3, 0x0AB0U, focus_method);
        wr_i32(s3, 0x0AB4U, snap->af.last_pdaf.valid ? 1 : 0);
        wr_i16(s3, 0x0AB8U, (int16_t)snap->af.last_pdaf.delta_dac);
        wr_u16(s3, 0x0ABAU, (uint16_t)snap->af.last_pdaf.conf_q10);
        wr_u64(s3, 0x0AC0U, snap->af.last_score);
        wr_u16(s3, 0x0ACAU, h16_dac_to_focus_position(&snap->af, snap->af.best_dac));
        wr_u64(s3, 0x0ACCU, snap->af.best_score);
        wr_u32(s3, 0x0AD8U, snap->af_now_tag);
        wr_u16(s3, 0x0D3CU, 1U); /* valid */
        wr_u16(s3, 0x0D3EU, h16_dac_to_focus_position(&snap->af, snap->af.cur_dac)); /* logicalOLPosFromCurrentDAC */

        cursor += align16_sz(FUXI_H16_META_SZ_AF);
    }

    /* Slot 4: Shared Auto White Balance (0x054c B) */
    if (cursor + FUXI_H16_META_SZ_AWB <= buf_len) {
        uint8_t *s4 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_AWB * 4U, (uint32_t)cursor);

        const uint16_t wb_r = snap->t3a.wb_gains_q12[0] ? (uint16_t)snap->t3a.wb_gains_q12[0] : 4096U;
        const uint16_t wb_g = snap->t3a.wb_gains_q12[1] ? (uint16_t)snap->t3a.wb_gains_q12[1] : 4096U;
        const uint16_t wb_b = snap->t3a.wb_gains_q12[2] ? (uint16_t)snap->t3a.wb_gains_q12[2] : 4096U;
        const uint16_t rg14 = snap->t3a.rg_gain_q14 ? (uint16_t)snap->t3a.rg_gain_q14 : 16384U;
        const uint16_t bg14 = snap->t3a.bg_gain_q14 ? (uint16_t)snap->t3a.bg_gain_q14 : 16384U;

        wr_u16(s4, 0x0000U, 1U); /* secondGainBlockDisable */
        wr_u16(s4, 0x0002U, 1U); /* useTileStats */
        wr_u16(s4, 0x0004U, 1U); /* stable */
        wr_u32(s4, 0x0008U, snap->t3a.cct_kelvin ? snap->t3a.cct_kelvin : 5000U);
        wr_u16(s4, 0x000CU, wb_r);
        wr_u16(s4, 0x000EU, wb_g);
        wr_u16(s4, 0x0010U, wb_b);
        wr_u16(s4, 0x0012U, 4096U);
        wr_u16(s4, 0x0014U, 4096U);
        wr_u16(s4, 0x0016U, 4096U);

        /* Check if CCM is populated; fall back to Q3.12 identity matrix if all-zero. */
        int ccm_nonzero = 0;
        for (uint32_t k = 0U; k < 9U; ++k) {
            if (snap->t3a.ccm_q12[k] != 0) {
                ccm_nonzero = 1;
                break;
            }
        }
        for (uint32_t k = 0U; k < 9U; ++k) {
            const int16_t v = ccm_nonzero ? snap->t3a.ccm_q12[k]
                                          : ((k == 0U || k == 4U || k == 8U) ? (int16_t)4096 : (int16_t)0);
            wr_i16(s4, 0x0018U + k * 2U, v);
        }

        wr_u16(s4, 0x002AU, rg14);
        wr_u16(s4, 0x002CU, bg14);
        wr_u32(s4, 0x0038U, snap->t3a.lux);
        wr_u32(s4, 0x0048U, snap->t3a.awb_locked ? 1U : 0U);
        wr_u32(s4, 0x005CU, snap->t3a.lux);
        if (tone != 0U) {
            /* ColorCorrectionMatrix, Q12, rows R, G, B: +0x506 from ISP version 18 on (H16ISP 0x24ebdfae0), +0x5E
             * before (0x24ebdfde8), behind the lux value because it starts in the upper half of that word. NRFV4 applies
             * it to the linear light after the fusion. */
            const uint32_t ccm_off = (snap->isp_version >= 0x12U) ? 0x0506U : 0x005EU;
            int16_t m13[9];
            qcom_cam_isp_ccm_q13(snap->phys_sensor, (QcomCamGamut)snap->color.gamut, snap->color.lux_idx,
                                 snap->color.cct_k, m13);
            for (uint32_t k = 0U; k < 9U; ++k) {
                wr_i16(s4, ccm_off + k * 2U, (int16_t)(((int32_t)m13[k] + ((m13[k] >= 0) ? 1 : -1)) / 2));
            }
        }
        wr_u16(s4, 0x008CU, wb_r);
        wr_u16(s4, 0x008EU, wb_g);
        wr_u16(s4, 0x0090U, wb_b);
        wr_u16(s4, 0x0092U, 1U); /* AWBStatsUpdated */
        wr_u32(s4, 0x0094U, snap->manual_awb_tag);
        if ((snap->sync_word & 0x80000000U) != 0U) {
            wr_u8(s4, 0x0504U, snap->sync_primary_ch);
        }

        cursor += align16_sz(FUXI_H16_META_SZ_AWB);
    }

    /* Slot 30: Shared GDC. Points are raw pixels x 1e6 (H16ISP 0x24ebe3794, 0x24ebe3a0c, 0x24ebe3bbc,
     * 0x24ebe3c58, 0x24ebe3e2c); the rect at +0x0C is in raw pixels (0x24ebe3d70). Raw pixels are those of the
     * selected format: CMCapture 0x1b04e7a54 compares the point with the center of TotalSensorCropRect. The center is
     * the raw frame center, as in the static calibration (CISP 0x7002), with zero distortion. */
    if (cursor + FUXI_H16_META_SZ_GDC <= buf_len) {
        uint8_t *s30 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_GDC * 4U, (uint32_t)cursor);
        const uint32_t ocx_e6 = (uint32_t)(frame_w - 1U) * 500000U;
        const uint32_t ocy_e6 = (uint32_t)(frame_h - 1U) * 500000U;
        wr_u16(s30, 0x0010U, frame_w);
        wr_u16(s30, 0x0012U, frame_h);
        static const uint8_t kCenterOff[] QCOM_CAM_RO_DATA = { 0x20U, 0x28U, 0x54U, 0x5CU, 0x64U, 0x90U };
        for (uint32_t i = 0U; i < sizeof(kCenterOff); ++i) {
            wr_u32(s30, kCenterOff[i], ocx_e6);
            wr_u32(s30, (uint32_t)kCenterOff[i] + 4U, ocy_e6);
        }
        cursor += align16_sz(FUXI_H16_META_SZ_GDC);
    }

    /* Slot 21: Shared Motion Info (0x2b00 B) */
    if (cursor + FUXI_H16_META_SZ_MOTION <= buf_len) {
        uint8_t *s21 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_MOTION_INFO * 4U, (uint32_t)cursor);
        wr_u16(s21, 0x0000U, 0U); /* motionMetaVersion = 0 */
        wr_u16(s21, 0x0002U, write_motion_samples(s21 + 0x0008U, FUXI_H16_META_SZ_MOTION - 8U, &snap->motion));
        cursor += align16_sz(FUXI_H16_META_SZ_MOTION);
    }

    /* Slot 13: Shared OIS (0xee70 B, 509.89 Hz Hall FIFO samples at +0x08, stride 0x5c) */
    if (cursor + FUXI_H16_META_SZ_OIS <= buf_len) {
        uint8_t *s13 = buf + cursor;
        wr_u32(buf, 0x14U + FUXI_H16_META_SLOT_OIS * 4U, (uint32_t)cursor);

        uint32_t cnt = snap->hall.count;
        if (cnt > FUXI_H16_META_OIS_MAX_SAMPLES) cnt = FUXI_H16_META_OIS_MAX_SAMPLES;

        wr_u16(s13, 0x0000U, 1U);            /* oisMetaVersion = 1 */
        wr_u16(s13, 0x0002U, (uint16_t)cnt); /* oisSampleCount */
        /* With this section present H16ISP takes the motion samples from it and not from slot 21
         * (0x24ebed604..0x24ebedb60). */
        wr_u16(s13, 0x0004U, write_motion_samples(s13 + FUXI_H16_META_OIS_MOTION_OFF,
                                                  FUXI_H16_META_SZ_OIS - FUXI_H16_META_OIS_MOTION_OFF, &snap->motion));
        for (uint32_t i = 0U; i < cnt; ++i) {
            uint8_t *ent = s13 + 0x0008U + (size_t)i * FUXI_H16_META_OIS_SAMPLE_STRIDE;
            int32_t xe_q8 = 0, ye_q8 = 0;
            qcom_cam_ois_hall_to_um_q8(snap->phys_sensor, snap->hall.samples[i].hall_x,
                                       snap->hall.samples[i].hall_y, &xe_q8, &ye_q8);
            wr_u64(ent, 0x00U, snap->hall.samples[i].timestamp_ns);
            wr_i32(ent, 0x18U, xe_q8);
            wr_i32(ent, 0x1CU, ye_q8);
            wr_i32(ent, 0x50U, xe_q8);
            wr_i32(ent, 0x54U, ye_q8);
        }
        cursor += align16_sz(FUXI_H16_META_SZ_OIS);
    }

    if (tone != 0U && cursor + align16_sz(FUXI_H16_META_SZ_ISP) + align16_sz(FUXI_H16_META_SZ_TONE) +
                      FUXI_H16_META_SZ_LTM <= buf_len) {
        cursor = write_linear_slots(buf, cursor, snap, tone);
    }

    return (cursor <= buf_len) ? cursor : buf_len;
}

/* ---- 64-Entry Diagnostic Ring ---- */
void fuxi_h16_diag_record(FuxiH16DiagRing *ring, uint16_t sel_or_op, uint8_t channel,
                          uint8_t is_cisp, int32_t rc)
{
    if (ring == NULL) {
        return;
    }
    const uint32_t slot = ring->write_idx & (FUXI_H16_DIAG_RING_SIZE - 1U);
    ring->total_events++;
    ring->entries[slot].seq       = ring->total_events;
    ring->entries[slot].sel_or_op = sel_or_op;
    ring->entries[slot].channel   = channel;
    ring->entries[slot].is_cisp   = is_cisp;
    ring->entries[slot].rc        = rc;
    ring->write_idx = (slot + 1U) & (FUXI_H16_DIAG_RING_SIZE - 1U);
}

uint32_t fuxi_h16_diag_snapshot(const FuxiH16DiagRing *ring, FuxiH16DiagEntry *out_entries,
                                uint32_t max_entries)
{
    if (ring == NULL || out_entries == NULL || max_entries == 0U || ring->total_events == 0U) {
        return 0U;
    }
    const uint32_t avail = (ring->total_events < FUXI_H16_DIAG_RING_SIZE)
                               ? ring->total_events : FUXI_H16_DIAG_RING_SIZE;
    const uint32_t count = (avail < max_entries) ? avail : max_entries;
    const uint32_t oldest = (ring->total_events < FUXI_H16_DIAG_RING_SIZE)
                                ? 0U : (ring->write_idx & (FUXI_H16_DIAG_RING_SIZE - 1U));
    const uint32_t skip = avail - count;
    for (uint32_t i = 0U; i < count; ++i) {
        const uint32_t idx = (oldest + skip + i) & (FUXI_H16_DIAG_RING_SIZE - 1U);
        out_entries[i] = ring->entries[idx];
    }
    return count;
}

/* ---- Pure-C V57AP Protocol Controller ---- */
static uint64_t ctrl_now_abs(const FuxiH16Controller *ctrl)
{
    return (ctrl->ops.now_abs_ns != NULL) ? ctrl->ops.now_abs_ns(ctrl->ops.ctx) : 0ULL;
}

static uint64_t ctrl_now_cont(const FuxiH16Controller *ctrl)
{
    if (ctrl->ops.now_cont_ns != NULL) return ctrl->ops.now_cont_ns(ctrl->ops.ctx);
    return ctrl_now_abs(ctrl);
}

static int ctrl_ch_probed(const FuxiH16Controller *ctrl, uint32_t ch, uint32_t *out_chip_id)
{
    if (out_chip_id != NULL) *out_chip_id = 0U;
    if (ch >= ctrl->num_channels) return 0;
    if (ch == FUXI_H16_CH_REAR_TELE && ctrl->tele_enabled == 0U) return 0;
    if (ctrl->ops.channel_probed != NULL) {
        return ctrl->ops.channel_probed(ctrl->ops.ctx, ch, out_chip_id);
    }
    return 0;
}

static void ctrl_store_prop(FuxiH16ChState *cs, uint32_t prop_id, uint32_t val)
{
    int free_idx = -1;
    for (uint32_t i = 0U; i < FUXI_H16_MAX_PROPS_PER_CH; ++i) {
        if (cs->props[i].valid && cs->props[i].prop_id == prop_id) {
            cs->props[i].value = val;
            return;
        }
        if (!cs->props[i].valid && free_idx < 0) {
            free_idx = (int)i;
        }
    }
    const uint32_t idx = (free_idx >= 0) ? (uint32_t)free_idx : (prop_id & (FUXI_H16_MAX_PROPS_PER_CH - 1U));
    cs->props[idx].prop_id = prop_id;
    cs->props[idx].value   = val;
    cs->props[idx].valid   = 1U;
}

/* Frames of the channel that are delivered. In a group with the telephoto CMCapture pairs the primary camera with the first
 * other camera that has the same capture ID (0x1b04da780), so a camera whose outputs iOS turned off must stay silent. */
static void ctrl_apply_frame_skip(FuxiH16Controller *ctrl, uint32_t ch, uint32_t stream_idx)
{
    const FuxiH16ChState *cs = &ctrl->ch[ch];
    uint32_t skip = cs->frame_skip;
    if (cs->secondary_ratio > skip) skip = cs->secondary_ratio;
    if (cs->outputs_off != 0U) skip = QCOM_CAM_FRAME_SKIP_ALL;
    if (ctrl->ops.set_frame_skip != NULL) (void)ctrl->ops.set_frame_skip(ctrl->ops.ctx, stream_idx, skip);
    /* PrimaryToSecondaryFrameRateRatio is the rate of the primary camera over that of the secondary one: the frame rate over the
     * least rate a hidden camera needs, rounded up, and 1 as soon as streaming is required (CMCapture 0x1b0450b30..0x1b0450c78). A
     * hidden camera then runs its sensor that much slower; the statistics continue at that rate. */
    const uint32_t rate = (cs->outputs_off != 0U && cs->secondary_ratio > 1U) ? cs->secondary_ratio : 1U;
    if (ctrl->ops.set_rate_ratio != NULL) (void)ctrl->ops.set_rate_ratio(ctrl->ops.ctx, stream_idx, rate);
}

static void ctrl_clear_secondary_config(FuxiH16Controller *ctrl, uint32_t ch_mask)
{
    for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
        if ((ch_mask & (1U << c)) == 0U) continue;
        ctrl->ch[c].secondary_ratio = 0U;
        ctrl->ch[c].outputs_off     = 0U;
    }
}

/* 0x3406: SynchronizedStreamsSecondaryStreamConfiguration of the cameras beside the primary one */
static void ctrl_apply_group_config(FuxiH16Controller *ctrl, uint32_t gmask, uint32_t pri_ch, const uint8_t *buf, uint32_t size)
{
    if ((gmask & (1U << FUXI_H16_CH_REAR_TELE)) == 0U || size < 0x18U) return;
    ctrl_clear_secondary_config(ctrl, gmask);
    for (uint32_t i = 0U; i < (uint32_t)buf[0x14U] && 0x18U + (i + 1U) * 16U <= size; ++i) {
        const uint8_t *rec = buf + 0x18U + i * 16U;
        const uint32_t c   = rec[0];
        if (c >= FUXI_H16_MAX_CHANNELS || c == pri_ch || (gmask & (1U << c)) == 0U) continue;
        ctrl->ch[c].outputs_off     = (rd_u32(rec, 0x04U) != 0U) ? 1U : 0U;
        ctrl->ch[c].secondary_ratio = rd_u32(rec, 0x08U);
    }
    for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
        if ((gmask & (1U << c)) != 0U) ctrl_apply_frame_skip(ctrl, c, ctrl->ch[c].backing_stream);
    }
}

static void ctrl_sync_state_to_stream(FuxiH16Controller *ctrl, uint32_t ch, uint32_t stream_idx)
{
    const FuxiH16ChState *cs = &ctrl->ch[ch];
    if (ctrl->ops.set_ois_mode != NULL) {
        (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, stream_idx, cs->ois_mode);
    }
    if (ctrl->ops.set_eis_enable != NULL) {
        (void)ctrl->ops.set_eis_enable(ctrl->ops.ctx, stream_idx, cs->eis_enabled ? 1 : 0);
    }
    ctrl_apply_frame_skip(ctrl, ch, stream_idx);
    if (ctrl->ops.set_ae_auto != NULL) {
        (void)ctrl->ops.set_ae_auto(ctrl->ops.ctx, stream_idx, cs->ae_enabled ? 1 : 0);
    }
    if (ctrl->ops.set_ae_lock != NULL) {
        (void)ctrl->ops.set_ae_lock(ctrl->ops.ctx, stream_idx, cs->ae_locked ? 1 : 0);
    }
    if (ctrl->ops.set_ae_bias != NULL) {
        (void)ctrl->ops.set_ae_bias(ctrl->ops.ctx, stream_idx, (int32_t)cs->exp_bias_q8);
    }
    if (ctrl->ops.set_awb_lock != NULL) {
        (void)ctrl->ops.set_awb_lock(ctrl->ops.ctx, stream_idx, cs->awb_locked ? 1 : 0);
    }
    if (ctrl->ops.set_focus_auto != NULL) {
        (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, stream_idx, cs->af_continuous ? 1 : 0);
    }
}

static void ctrl_apply_capture_path_tuning(FuxiH16Controller *ctrl, uint32_t ch)
{
    FuxiH16ChState *cs = &ctrl->ch[ch];
    const uint32_t st = cs->backing_stream;
    if (st >= QCOM_CAM_ACTIVE_STREAMS) return;

    if (cs->capture_path == (uint8_t)FUXI_H16_PATH_VIDEO) {
        cs->ois_mode = QCOM_CAM_OIS_MODE_MOVIE;
        if (ctrl->ops.set_ois_mode != NULL) {
            (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, QCOM_CAM_OIS_MODE_MOVIE);
        }
        if (ctrl->ops.set_isp_quality != NULL) {
            const uint32_t fps = (cs->max_fps_q8 + 128U) >> 8;
            (void)ctrl->ops.set_isp_quality(ctrl->ops.ctx, st,
                                            (fps >= 60U) ? QCOM_CAM_ISP_QUALITY_FAST_2X2
                                                         : QCOM_CAM_ISP_QUALITY_AUTO);
        }
    } else if (cs->capture_path == (uint8_t)FUXI_H16_PATH_STILL) {
        cs->ois_mode = QCOM_CAM_OIS_MODE_STILL;
        if (ctrl->ops.set_ois_mode != NULL) {
            (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, QCOM_CAM_OIS_MODE_STILL);
        }
        if (ctrl->ops.set_isp_quality != NULL) {
            (void)ctrl->ops.set_isp_quality(ctrl->ops.ctx, st, QCOM_CAM_ISP_QUALITY_HQ_5X5);
        }
    } else {
        if (ctrl->ops.set_isp_quality != NULL) {
            (void)ctrl->ops.set_isp_quality(ctrl->ops.ctx, st, QCOM_CAM_ISP_QUALITY_AUTO);
        }
    }
}

static int ctrl_reconfigure_stream_mode(FuxiH16Controller *ctrl, uint32_t ch,
                                        uint32_t stream_idx, QcomCamModeId mode)
{
    const int is_streaming = ((ctrl->streaming_mask & (1U << ch)) != 0U &&
                              ctrl->stream_owner_ch[stream_idx] == ch) ? 1 : 0;
    if (!is_streaming) {
        if (ctrl->ops.set_mode != NULL) {
            return ctrl->ops.set_mode(ctrl->ops.ctx, stream_idx, mode);
        }
        return 0;
    }
    if (ctrl->ops.stop_stream != NULL) {
        ctrl->ops.stop_stream(ctrl->ops.ctx, stream_idx);
    }
    int rc = 0;
    if (ctrl->ops.start_stream != NULL) {
        rc = ctrl->ops.start_stream(ctrl->ops.ctx, stream_idx, mode);
    }
    if (rc == 0) {
        ctrl_sync_state_to_stream(ctrl, ch, stream_idx);
    }
    return rc;
}

/* Zoom requested from the ISP on the rear wide channel: the sensor reads its centre from 2.0x on (official mode M06). */
static void ctrl_apply_wide_zoom(FuxiH16Controller *ctrl, uint16_t zoom_q8)
{
    FuxiH16ChState *cs = &ctrl->ch[FUXI_H16_CH_REAR_WIDE];
    cs->zoom_q8 = zoom_q8;
    const uint32_t fps       = (cs->max_fps_q8 + 128U) >> 8;
    const QcomCamModeId mode = (zoom_q8 >= FUXI_H16_ZOOM_2X_ISZ_Q8 && fps <= 30U) ? QCOM_CAM_MODE_STILL_2X_ISZ
                                                                                 : cs->base_mode;
    if (cs->active_mode != mode &&
        ctrl_reconfigure_stream_mode(ctrl, FUXI_H16_CH_REAR_WIDE, cs->backing_stream, mode) == 0) {
        cs->active_mode = mode;
    }
}

static const FuxiH16LensCalibration *ctrl_calibration(const FuxiH16Controller *ctrl, QcomCamSensorId phys)
{
    if (ctrl->has_calibration == 0U) return NULL;
    switch (phys) {
    case QCOM_CAM_REAR_MAIN:  return &ctrl->calibration[0];
    case QCOM_CAM_REAR_ULTRA: return &ctrl->calibration[1];
    case QCOM_CAM_REAR_TELE:  return &ctrl->calibration[2];
    default:                  return NULL;
    }
}

int fuxi_h16_ctrl_set_calibration(FuxiH16Controller *ctrl, const uint8_t *data, size_t len)
{
    const size_t body = FUXI_H16_CALIBRATION_BYTES - FUXI_H16_CALIBRATION_HEADER;
    if (ctrl == NULL || data == NULL || len != FUXI_H16_CALIBRATION_BYTES) return -1;
    if (rd_u32(data, 0U) != FUXI_H16_CALIBRATION_MAGIC || rd_u32(data, 4U) != 1U || rd_u32(data, 8U) != body) return -1;
    uint32_t sum = 0U;
    for (size_t i = 0U; i < body; i += 4U) sum += rd_u32(data, FUXI_H16_CALIBRATION_HEADER + i);
    if (sum != rd_u32(data, 12U)) return -1;
    memcpy(ctrl->calibration, data + FUXI_H16_CALIBRATION_HEADER, body);
    ctrl->has_calibration = 1U;
    return 0;
}

/* 3x4 matrix of float64 at off: the position of the camera in the wide camera, or the identity without a calibration. */
static void ctrl_write_pose(const FuxiH16Controller *ctrl, uint32_t ch, uint8_t *buf, size_t off)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    const FuxiH16LensCalibration *cal = fuxi_h16_channel_to_sensor(ch, &sid, NULL) ? ctrl_calibration(ctrl, sid) : NULL;
    for (uint32_t i = 0U; i < 12U; ++i) {
        wr_u64(buf, off + i * 8U, (cal != NULL) ? cal->pose[i] : ((i % 5U == 0U) ? FUXI_H16_F64_ONE : 0ULL));
    }
}

void fuxi_h16_ctrl_init(FuxiH16Controller *ctrl, uint32_t plat_id, int tele_override,
                        const FuxiH16Ops *ops)
{
    if (ctrl == NULL) {
        return;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    if (ops != NULL) {
        ctrl->ops = *ops;
    }
    ctrl->platform_id     = plat_id ? plat_id : FUXI_H16_PLATFORM_V57;
    ctrl->num_channels    = FUXI_H16_MAX_CHANNELS;
    ctrl->firmware_loaded = 1U;
    fuxi_h16_platform_isp_ver_rev(ctrl->platform_id, &ctrl->isp_version, &ctrl->isp_revision);
    if (tele_override >= 0) {
        ctrl->tele_enabled = (tele_override != 0) ? 1U : 0U;
    } else {
        ctrl->tele_enabled = (uint8_t)fuxi_h16_platform_default_tele(ctrl->platform_id);
    }

    for (uint32_t g = 0U; g < 3U; ++g) {
        ctrl->multicam_group_primary[g] = 0xFFU;
    }
    for (uint32_t s = 0U; s < QCOM_CAM_ACTIVE_STREAMS; ++s) {
        ctrl->stream_owner_ch[s] = 0xFFU;
    }
    for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
        FuxiH16ChState *cs = &ctrl->ch[ch];
        QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
        uint32_t st = 0U;
        const int mapped = fuxi_h16_channel_to_sensor(ch, &sid, &st);
        cs->backing_stream      = st;
        cs->base_mode           = QCOM_CAM_MODE_VIDEO_16_9_30;
        cs->active_mode         = QCOM_CAM_MODE_VIDEO_16_9_30;
        cs->capture_path        = (uint8_t)FUXI_H16_PATH_PREVIEW;
        cs->zoom_q8             = (uint16_t)FUXI_H16_ZOOM_1X_Q8;
        cs->max_fps_q8          = 30U << 8;
        cs->min_fps_q8          = 1U << 8;
        cs->ae_enabled          = 1U;
        cs->af_continuous       = 1U;
        cs->aps_mode            = (mapped && qcom_cam_sensor_has_vcm(sid)) ? FUXI_H16_APS_MODE_DEFAULT : 0U;
        cs->sphere_mode         = FUXI_H16_SPHERE_STILL_PREVIEW;
        cs->ois_mode            = QCOM_CAM_OIS_MODE_STILL;
        cs->eis_enabled         = 1U;
        cs->torch_warm_permille = 500U;
        cs->motion_rate_hz      = 509U;
    }
}

int32_t fuxi_h16_ctrl_power_on(FuxiH16Controller *ctrl, uint32_t *out_epoch)
{
    if (ctrl == NULL) return FUXI_H16_RC_BAD_ARGUMENT;
    if (ctrl->power_ref_count == 0U) {
        ctrl->powered_on = 1U;
        ctrl->power_up_count++;
        ctrl->power_on_time_ns = ctrl_now_abs(ctrl);
    }
    ctrl->power_ref_count++;
    if (out_epoch != NULL) {
        *out_epoch = ctrl->power_up_count;
    }
    return FUXI_H16_RC_SUCCESS;
}

int32_t fuxi_h16_ctrl_power_off(FuxiH16Controller *ctrl)
{
    if (ctrl == NULL) return FUXI_H16_RC_BAD_ARGUMENT;
    int stop_all = 0;
    if (ctrl->power_ref_count > 0U) {
        ctrl->power_ref_count--;
        if (ctrl->power_ref_count == 0U) {
            ctrl->powered_on = 0U;
            stop_all = 1;
            if (ctrl->strobe_state) {
                ctrl->strobe_state = 0U;
                if (ctrl->ops.notify_strobe_prop != NULL) {
                    ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, 0);
                }
            }
        }
    }
    if (stop_all) {
        if (ctrl->streaming_mask != 0U) {
            (void)fuxi_h16_ctrl_stop_camera(ctrl, ctrl->streaming_mask);
        }
        if (ctrl->ops.set_torch_cct != NULL) {
            (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, 0U, 500U);
        }
        ctrl->multicam_active = 0U;
    }
    return FUXI_H16_RC_SUCCESS;
}

int32_t fuxi_h16_ctrl_start_camera(FuxiH16Controller *ctrl, uint32_t ch_mask)
{
    if (ctrl == NULL || ch_mask == 0U || (ch_mask & ~0x3FU) != 0U) {
        return FUXI_H16_RC_BAD_ARGUMENT;
    }

    /* Validate all requested channels before starting any stream. */
    for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
        if ((ch_mask & (1U << ch)) == 0U) continue;
        if (ch >= ctrl->num_channels) return FUXI_H16_RC_NO_RESOURCES;
        if (!fuxi_h16_channel_to_sensor(ch, NULL, NULL) || !ctrl_ch_probed(ctrl, ch, NULL)) {
            return FUXI_H16_RC_UNSUPPORTED;
        }
    }

    uint32_t newly_started_mask = 0U;
    const uint64_t now = ctrl_now_abs(ctrl);

    for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
        if ((ch_mask & (1U << ch)) == 0U) continue;
        FuxiH16ChState *cs = &ctrl->ch[ch];
        if ((ctrl->streaming_mask & (1U << ch)) != 0U) {
            continue;
        }

        const uint32_t target_stream = cs->backing_stream;
        QcomCamModeId mode = cs->active_mode;
        if (!qcom_cam_sensor_mode_desc((QcomCamSensorId)kChSensorMap[ch], mode)) {
            mode = QCOM_CAM_MODE_VIDEO_16_9_30;
            cs->active_mode = mode;
        }

        int rc = 0;
        if (ctrl->ops.start_stream != NULL) {
            rc = ctrl->ops.start_stream(ctrl->ops.ctx, target_stream, mode);
        }
        /* The other cameras of the session keep working when only the telephoto does not start. */
        if (rc != 0 && ch == FUXI_H16_CH_REAR_TELE && ch_mask != (1U << ch)) {
            ctrl->streaming_mask |= (1U << ch);
            newly_started_mask   |= (1U << ch);
            continue;
        }
        if (rc != 0) {
            if (newly_started_mask != 0U) {
                (void)fuxi_h16_ctrl_stop_camera(ctrl, newly_started_mask);
            }
            return FUXI_H16_RC_ERROR;
        }
        cs->stream_start_abs = now;
        ctrl->stream_owner_ch[target_stream] = ch;
        ctrl->streaming_mask |= (1U << ch);
        newly_started_mask   |= (1U << ch);
        ctrl_sync_state_to_stream(ctrl, ch, target_stream);
        ctrl_apply_capture_path_tuning(ctrl, ch);
    }

    return FUXI_H16_RC_SUCCESS;
}

int32_t fuxi_h16_ctrl_stop_camera(FuxiH16Controller *ctrl, uint32_t ch_mask)
{
    if (ctrl == NULL || ch_mask == 0U || (ch_mask & ~0x3FU) != 0U) {
        return FUXI_H16_RC_BAD_ARGUMENT;
    }
    const uint64_t now = ctrl_now_abs(ctrl);

    for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
        if ((ch_mask & (1U << ch)) == 0U) continue;
        FuxiH16ChState *cs = &ctrl->ch[ch];
        const int was_streaming = ((ctrl->streaming_mask & (1U << ch)) != 0U) ? 1 : 0;
        if (was_streaming) {
            ctrl->streaming_mask &= ~(1U << ch);
            if (now >= cs->stream_start_abs) {
                cs->stream_total_abs += (now - cs->stream_start_abs);
            }
        }

        cs->frame_skip = 0U;
        /* Stop the hardware stream of this channel. */
        for (uint32_t st = 0U; st < QCOM_CAM_ACTIVE_STREAMS; ++st) {
            if (ctrl->stream_owner_ch[st] == ch) {
                if (ctrl->ops.stop_stream != NULL) {
                    ctrl->ops.stop_stream(ctrl->ops.ctx, st);
                }
                ctrl->stream_owner_ch[st] = 0xFFU;
            }
        }
        if (ch != FUXI_H16_CH_FRONT && ctrl->strobe_state && (ctrl->streaming_mask & ~0x04U) == 0U) {
            ctrl->strobe_state = 0U;
            if (ctrl->ops.notify_strobe_prop != NULL) {
                ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, 0);
            }
            if (ctrl->ops.set_torch_cct != NULL) {
                (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, 0U, 500U);
            }
        }
    }
    return FUXI_H16_RC_SUCCESS;
}

int32_t fuxi_h16_ctrl_create_multicam(FuxiH16Controller *ctrl, const FuxiH16MultiCamSessionIn *in)
{
    if (ctrl == NULL || in == NULL) return FUXI_H16_RC_BAD_ARGUMENT;
    if (!ctrl->powered_on) return FUXI_H16_RC_NO_POWER;

    FuxiH16CispMultiCamCreate cmd;
    if (!fuxi_h16_build_multicam_create(in, &cmd)) {
        return FUXI_H16_RC_BAD_ARGUMENT;
    }
    ctrl_clear_secondary_config(ctrl, 0xFFFFFFFFU);
    ctrl->multicam_active     = 1U;
    ctrl->multicam_union_mask = cmd.union_mask;
    ctrl->multicam_num_groups = cmd.num_groups;
    for (uint32_t g = 0U; g < 3U; ++g) {
        const uint16_t gm = cmd.groups[g].mask;
        ctrl->multicam_group_masks[g]    = gm;
        ctrl->multicam_group_sync_seq[g] = 0U;
        uint8_t def_pri = 0xFFU;
        for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
            if ((gm & (1U << c)) != 0U) {
                def_pri = (uint8_t)c;
                break;
            }
        }
        ctrl->multicam_group_primary[g] = def_pri;
    }
    for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
        ctrl->ch[c].last_sync_seq = 0U;
    }
    /* Coordinate Wide+Tele shared gyro role when both are part of the multi-cam session. */
    if ((cmd.union_mask & ((1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_TELE))) ==
        ((1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_TELE))) {
        if (ctrl->ops.set_ois_gyro_role != NULL) {
            (void)ctrl->ops.set_ois_gyro_role(ctrl->ops.ctx, 0U, 1);
            (void)ctrl->ops.set_ois_gyro_role(ctrl->ops.ctx, 3U, 0);
        }
    }
    return FUXI_H16_RC_SUCCESS;
}

int32_t fuxi_h16_ctrl_destroy_multicam(FuxiH16Controller *ctrl)
{
    if (ctrl == NULL) return FUXI_H16_RC_BAD_ARGUMENT;
    if (!ctrl->powered_on) return FUXI_H16_RC_NO_POWER;
    if (ctrl->streaming_mask != 0U) return FUXI_H16_RC_NO_RESOURCES;
    ctrl_clear_secondary_config(ctrl, 0xFFFFFFFFU);
    ctrl->multicam_active     = 0U;
    ctrl->multicam_union_mask = 0U;
    ctrl->multicam_num_groups = 0U;
    for (uint32_t g = 0U; g < 3U; ++g) {
        ctrl->multicam_group_masks[g]    = 0U;
        ctrl->multicam_group_primary[g]  = 0xFFU;
        ctrl->multicam_group_sync_seq[g] = 0U;
    }
    for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
        ctrl->ch[c].last_sync_seq = 0U;
    }
    return FUXI_H16_RC_SUCCESS;
}

/* AF and AE windows arrive in thousandths of the image: CMCapture 0x1b05193a4..0x1b05193d8 and
 * 0x1b051957c multiply the normalized rectangle by 1000, H16ISP 0x24ec04e60 does the same for 0x841c. */
/* The limit iOS set, or the frame period of the sensor mode, which the AE does not exceed. */
static uint32_t ctrl_max_integration_us(const FuxiH16ChState *cs)
{
    const QcomCamSensorId phys = (cs->backing_stream < QCOM_CAM_ACTIVE_STREAMS) ? (QcomCamSensorId)cs->backing_stream
                                                                                : QCOM_CAM_REAR_MAIN;
    const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc(phys, cs->active_mode);
    const uint32_t frame_us = 1000000U / ((md != NULL && md->max_fps != 0U) ? md->max_fps : 30U);
    return (cs->ae_max_integ_us != 0U && cs->ae_max_integ_us < frame_us) ? cs->ae_max_integ_us : frame_us;
}

static uint32_t permille_to_q16(uint16_t val)
{
    return (val >= 1000U) ? 65536U : (((uint32_t)val << 16) / 1000U);
}

/* The frame of the selected format is the centred part of the raw image with its aspect ratio: iOS chooses scaler
 * outputs of the shape of the format, and the IPE cuts every output out of the middle of its input. */
static void ctrl_frame_part_q16(const FuxiH16ChState *cs, uint32_t ch, uint16_t frame[2], uint32_t part_q16[2])
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    uint32_t cnt = 0U;
    const QcomCamSensorId phys = (cs->backing_stream < QCOM_CAM_ACTIVE_STREAMS) ? (QcomCamSensorId)cs->backing_stream
                                                                                : QCOM_CAM_REAR_MAIN;
    const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc(phys, cs->active_mode);
    const FuxiH16V57CfgSpec *tbl = fuxi_h16_channel_to_sensor(ch, &sid, NULL) ? v57_cfg_table(sid, &cnt) : NULL;
    frame[0] = 0U; frame[1] = 0U;
    part_q16[0] = 65536U; part_q16[1] = 65536U;
    if (tbl == NULL || cs->selected_cfg >= cnt || md == NULL || md->raw_width == 0U || md->raw_height == 0U) return;
    frame[0] = tbl[cs->selected_cfg].width;
    frame[1] = tbl[cs->selected_cfg].height;
    const uint64_t a = (uint64_t)md->raw_height * frame[0], b = (uint64_t)md->raw_width * frame[1];
    if (a < b) part_q16[0] = (uint32_t)((a << 16) / b);
    if (a > b) part_q16[1] = (uint32_t)((b << 16) / a);
}

/* Focal length in mm Q16.16 that gives the focal length of this readout in pixels when divided by the reported PixelSize.
 * The 16:9 readouts of the wide camera cover more or less of the sensor than the 4:3 one in the same frame width. The
 * enlargement of the 2x readout is reported as zoom, so it does not count here. */
static int32_t ctrl_pinhole_q16(const FuxiH16Controller *ctrl, uint32_t ch, QcomCamSensorId phys,
                                const QcomCamSensorModeDesc *md, uint32_t part_q16)
{
    const FuxiH16ChState *cs = &ctrl->ch[ch];
    const FuxiH16LensCalibration *cal = ctrl_calibration(ctrl, phys);
    const int32_t f = (cal != NULL) ? cal->focal_q16 : kV57FocalMmQ16[phys];
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    uint32_t cnt = 0U;
    const FuxiH16V57CfgSpec *tbl = fuxi_h16_channel_to_sensor(ch, &sid, NULL) ? v57_cfg_table(sid, &cnt) : NULL;
    if (tbl == NULL || cs->selected_cfg >= cnt || md == NULL) return f;
    const uint32_t dim = kV57SensorDimW[phys];
    uint32_t grid = tbl[cs->selected_cfg].full_width;
    if (grid > dim) grid /= 2U; /* full resolution, two pixels to one of SensorDimensions */
    const uint32_t mag  = (cs->active_mode == QCOM_CAM_MODE_STILL_2X_ISZ) ? 2U : 1U;
    const uint64_t span = (((uint64_t)md->raw_width * (md->binning_h ? md->binning_h : 1U) * part_q16) >> 16) * mag;
    if (span == 0ULL) return f;
    return (int32_t)(((uint64_t)f * kV57DimSensorPixels[phys] * grid) / (span * dim));
}

static uint32_t frame_q16_to_raw(uint32_t v_q16, uint32_t part_q16, int size)
{
    const uint32_t v = (uint32_t)(((uint64_t)v_q16 * part_q16) >> 16);
    return size ? v : (v + (65536U - part_q16) / 2U);
}

/* The part of the frame inside an output: the centred part of the raw image with the aspect ratio of the output. */
static void ctrl_output_rect(const uint16_t frame[2], const uint32_t part_q16[2], uint32_t out_w, uint32_t out_h,
                             uint16_t rect[4])
{
    /* raw image in pixels of the frame, Q8 */
    const uint64_t rw = ((uint64_t)frame[0] << 24) / part_q16[0], rh = ((uint64_t)frame[1] << 24) / part_q16[1];
    uint64_t w = rw, h = rh;
    if (out_w == 0U || out_h == 0U) return;
    if (rh * out_w < rw * out_h) w = rh * out_w / out_h;
    else                         h = rw * out_h / out_w;
    uint32_t v[2] = { (uint32_t)((w + 128U) >> 8), (uint32_t)((h + 128U) >> 8) };
    for (uint32_t k = 0U; k < 2U; k++) {
        if (v[k] > frame[k]) v[k] = frame[k];
        rect[k]      = (uint16_t)((frame[k] - v[k]) / 2U);
        rect[k + 2U] = (uint16_t)v[k];
    }
}

/* AF window record shared by 0x841b and 0x841c (H16ISP 0x24ec04e10..0x24ec04f08, 0x24ed12758..0x24ed12798):
 * +0x00 u32 channel, +0x04 u16 index of the window with TrackLargestFace (0xffff = none): the largest face of the
 * frame replaces it, +0x06 u16 FaceTrackingScale Q12 (0x24ec04ed0..0x24ec04f08),
 * +0x08 16 x {hStart, vStart, width, height} u16, +0x88 u16 window count, +0x8a 16 x u8 weight, +0x9a u16 mask. */
#define FUXI_H16_AF_WINDOW_REC_BYTES 0x9CU

static void ctrl_set_af_roi(FuxiH16Controller *ctrl, const FuxiH16ChState *cs, QcomCamAfRoi *roi)
{
    uint16_t frame[2];
    uint32_t part[2];
    ctrl_frame_part_q16(cs, (uint32_t)(cs - ctrl->ch), frame, part);
    roi->x_q16 = frame_q16_to_raw(roi->x_q16, part[0], 0);
    roi->y_q16 = frame_q16_to_raw(roi->y_q16, part[1], 0);
    roi->w_q16 = frame_q16_to_raw(roi->w_q16, part[0], 1);
    roi->h_q16 = frame_q16_to_raw(roi->h_q16, part[1], 1);
    if (ctrl->ops.set_af_roi != NULL) (void)ctrl->ops.set_af_roi(ctrl->ops.ctx, cs->backing_stream, roi);
}

static void ctrl_apply_af_windows(FuxiH16Controller *ctrl, FuxiH16ChState *cs, const uint8_t *rec)
{
    const uint16_t count    = rd_u16(rec, 0x88U);
    if (count == 0U || count > 16U) return;
    for (uint32_t i = 0U; i < count; i++) {
        for (uint32_t k = 0U; k < 4U; k++) cs->af_win[i][k] = rd_u16(rec, 0x08U + i * 8U + k * 2U);
    }
    cs->af_win_cnt = count;

    /* The focus statistics have one region: the box around the weighted windows. */
    uint32_t any = 0U;
    for (uint32_t i = 0U; i < count; i++) any |= rec[0x8AU + i];
    uint32_t x0 = 1000U, y0 = 1000U, x1 = 0U, y1 = 0U;
    for (uint32_t i = 0U; i < count; i++) {
        if (any != 0U && rec[0x8AU + i] == 0U) continue;
        const uint32_t x = rd_u16(rec, 0x08U + i * 8U), y = rd_u16(rec, 0x0AU + i * 8U);
        const uint32_t w = rd_u16(rec, 0x0CU + i * 8U), h = rd_u16(rec, 0x0EU + i * 8U);
        if (w == 0U || h == 0U) continue;
        if (x < x0) x0 = x;
        if (y < y0) y0 = y;
        if (x + w > x1) x1 = x + w;
        if (y + h > y1) y1 = y + h;
    }
    if (x1 > 1000U) x1 = 1000U;
    if (y1 > 1000U) y1 = 1000U;
    if (x1 <= x0 || y1 <= y0) return;

    QcomCamAfRoi roi;
    memset(&roi, 0, sizeof(roi));
    roi.source  = QCOM_CAM_AF_ROI_WINDOW;
    roi.x_q16   = permille_to_q16((uint16_t)x0);
    roi.y_q16   = permille_to_q16((uint16_t)y0);
    roi.w_q16   = permille_to_q16((uint16_t)(x1 - x0));
    roi.h_q16   = permille_to_q16((uint16_t)(y1 - y0));
    roi.weight  = 1000U;
    if (roi.w_q16 == 0U || roi.h_q16 == 0U) return;
    ctrl_set_af_roi(ctrl, cs, &roi);
}

/* Frame record of the unified capture command, written by H16ISP 0x24ec32b64 (0x44 B): +0x00 s16 exposure bias
 * Q7.8, +0x04 u8 exposure type (3: +0x08 f32 gain and +0x0c u32 integration time in us), +0x14 f32 MaxAGC. */
#define FUXI_H16_STILL_REC_BYTES     0x44U
#define FUXI_H16_STILL_CH_REC_BYTES  0x598U
#define FUXI_H16_STILL_CH_REC_OFF    0x11CU

static uint32_t f32_bits_to_q8(uint32_t bits)
{
    const uint32_t exp = (bits >> 23) & 0xFFU;
    if ((bits >> 31) != 0U || exp < 119U || exp > 150U) return 0U;
    const uint32_t man = (bits & 0x7FFFFFU) | 0x800000U;
    return man >> (142U - (exp < 142U ? exp : 142U)); /* value * 256 = man * 2^(exp - 127 - 23 + 8) */
}

/* CMCapture sends the exposure compensation as 2^EV x 256 (0x1b05e4f80), 256 at 0 EV. The nearest EV in Q7.8, by the
 * EV table of the Chromatix. */
static int16_t ev_q8_of_ratio(uint32_t ratio_q8)
{
    int32_t lo = -1536, hi = 1536;
    while (lo < hi) {
        const int32_t mid = lo + (hi - lo) / 2;
        if (qcom_cam_chromatix_ev_bias_mult_q10(mid) < ratio_q8 * 4U) lo = mid + 1;
        else hi = mid;
    }
    return (int16_t)lo;
}

static void ctrl_begin_stills(FuxiH16Controller *ctrl, uint32_t ch, const uint8_t *recs, uint32_t count)
{
    FuxiH16ChState *cs = &ctrl->ch[ch];
    QcomCamStillFrame frames[QCOM_CAM_STILL_FRAMES];
    memset(frames, 0, sizeof(frames));
    const uint32_t pre = cs->prebracket; /* One frame with the running exposure */
    if (count == 0U && pre == 0U) count = 1U;
    if (count > QCOM_CAM_STILL_FRAMES - pre) count = QCOM_CAM_STILL_FRAMES - pre;
    for (uint32_t i = 0U; recs != NULL && i < count; i++) {
        const uint8_t *r = recs + i * FUXI_H16_STILL_REC_BYTES;
        QcomCamStillFrame *f = &frames[i + pre];
        f->bias_q8 = rd_i16(r, 0x00U);
        f->manual  = (r[0x04U] == 3U) ? 1U : 0U;
        f->gain_q8 = f32_bits_to_q8(rd_u32(r, 0x08U));
        f->time_us = rd_u32(r, 0x0CU);
    }
    count += pre;
    for (uint32_t i = 0U; i < count; i++) {
        const uint32_t rec = (i < pre) ? 0U : ((uint32_t)cs->still_rec_first + i - pre);
        frames[i].tone = (rec < cs->still_rec_cnt) ? cs->still_rec_tone[rec] : 0U;
    }
    cs->still_pending_frames = (uint16_t)count;
    cs->still_use_flash      = (cs->strobe_armed || cs->flash_armed) ? 1U : 0U;
    cs->bracketing_total     = (uint8_t)count;
    cs->bracketing_idx       = 0U;
    if (ctrl->ops.capture_stills != NULL) {
        (void)ctrl->ops.capture_stills(ctrl->ops.ctx, cs->backing_stream, frames, count);
    }
}

uint32_t fuxi_h16_ctrl_active_stream(const FuxiH16Controller *ctrl, uint32_t ch)
{
    if (ctrl == NULL || ch >= FUXI_H16_MAX_CHANNELS) return 0U;
    return ctrl->ch[ch].backing_stream;
}

int fuxi_h16_ctrl_ch_wants_still(const FuxiH16Controller *ctrl, uint32_t ch,
                                 uint32_t pool_type, int *out_use_flash,
                                 uint32_t *out_warm_permille)
{
    if (out_use_flash != NULL) *out_use_flash = 0;
    if (out_warm_permille != NULL) *out_warm_permille = 500U;
    if (ctrl == NULL || ch >= FUXI_H16_MAX_CHANNELS) return 0;
    const FuxiH16ChState *cs = &ctrl->ch[ch];
    const int is_still = (pool_type == FUXI_H16_POOL_TYPE_STILL ||
                          pool_type == FUXI_H16_POOL_TYPE_STILL_YCC) ? 1 : 0;
    if (is_still) {
        if (out_use_flash != NULL) {
            *out_use_flash = (cs->still_use_flash || cs->strobe_armed || cs->flash_armed) ? 1 : 0;
        }
        if (out_warm_permille != NULL) {
            *out_warm_permille = cs->torch_warm_permille;
        }
    }
    return is_still;
}

void fuxi_h16_ctrl_color_space(const FuxiH16Controller *ctrl, uint32_t ch, uint32_t pixel_fmt, uint32_t width,
                               int is_still, QcomCamColorSpace *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof(*out));
    if (ctrl == NULL || ch >= FUXI_H16_MAX_CHANNELS) return;
    const FuxiH16ChState *cs = &ctrl->ch[ch];
    const int full    = qcom_cam_px_full_range(pixel_fmt, 0);
    const int to_2020 = (cs->primaries == FUXI_H16_PRIMARIES_P3 && cs->bt2020_outputs != 0U && !is_still) ? 1 : 0;

    out->gamut = (to_2020 || cs->primaries == FUXI_H16_PRIMARIES_BT2020) ? QCOM_CAM_GAMUT_BT2020
                 : (cs->primaries == FUXI_H16_PRIMARIES_P3)              ? QCOM_CAM_GAMUT_P3
                                                                         : QCOM_CAM_GAMUT_BT709;
    out->transfer = (cs->transfer == FUXI_H16_TRANSFER_HLG) ? QCOM_CAM_TRANSFER_HLG : QCOM_CAM_TRANSFER_SDR;

    /* 0x24ebbd0cc and 0x24ebcdfec: BT.601 for the full range formats; the video range formats carry the requested
     * matrix, or BT.709 from a width of 960 and BT.601 below */
    if (to_2020) {
        out->ycc = full ? QCOM_CAM_YCC_BT2020_FULL : QCOM_CAM_YCC_BT2020_VIDEO;
    } else if (full) {
        out->ycc = QCOM_CAM_YCC_BT601_FULL;
    } else if (cs->transfer == FUXI_H16_TRANSFER_APPLE_LOG) {
        out->ycc = QCOM_CAM_YCC_BT2020_VIDEO;
    } else if (!is_still && (cs->out_ycc == FUXI_H16_YCC_BT601_VIDEO || cs->out_ycc == FUXI_H16_YCC_BT709_VIDEO)) {
        out->ycc = (cs->out_ycc == FUXI_H16_YCC_BT709_VIDEO) ? QCOM_CAM_YCC_BT709_VIDEO : QCOM_CAM_YCC_BT601_VIDEO;
    } else {
        out->ycc = (width >= 960U) ? QCOM_CAM_YCC_BT709_VIDEO : QCOM_CAM_YCC_BT601_VIDEO;
    }
}

void fuxi_h16_ctrl_record_still_result(FuxiH16Controller *ctrl, uint32_t ch,
                                       uint32_t flash_fired, uint32_t strobe_ma,
                                       uint32_t strobe_cct)
{
    if (ctrl == NULL || ch >= FUXI_H16_MAX_CHANNELS) return;
    FuxiH16ChState *cs = &ctrl->ch[ch];
    cs->last_flash_fired = flash_fired ? 1U : 0U;
    cs->last_strobe_ma   = (uint16_t)(strobe_ma & 0xFFFFU);
    cs->last_strobe_cct  = (uint16_t)(strobe_cct & 0xFFFFU);
    if (cs->still_pending_frames > 0U && cs->still_pools_active == 0U) {
        /* If client didn't activate a separate STILL_META pool, decrement on pixel completion. */
        cs->still_pending_frames--;
    }
}

static void ctrl_sync_torch_currents(FuxiH16ChState *cs)
{
    const uint32_t total = (cs->torch_level_milli * 510U + 500U) / 1000U;
    uint32_t warm_p = cs->torch_warm_permille;
    if (warm_p > 1000U) warm_p = 1000U;
    const uint32_t warm = (total * warm_p + 500U) / 1000U;
    const uint32_t cool = (total >= warm) ? (total - warm) : 0U;
    cs->torch_cool_current = (uint16_t)cool;
    cs->torch_warm_current = (uint16_t)warm;
}

static void ctrl_record_opcode(FuxiH16Controller *ctrl, uint16_t opcode, uint8_t ch,
                               uint8_t unhandled, int32_t rc)
{
    const uint32_t ridx = ctrl->recent_op_write_idx % FUXI_H16_RECENT_OPS_SIZE;
    ctrl->recent_ops[ridx].opcode    = opcode;
    ctrl->recent_ops[ridx].unhandled = unhandled;
    ctrl->recent_ops[ridx].channel   = ch;
    ctrl->recent_ops[ridx].rc        = rc;
    ctrl->recent_op_write_idx        = (ridx + 1U) % FUXI_H16_RECENT_OPS_SIZE;
    ctrl->recent_op_total++;

    for (uint32_t i = 0U; i < ctrl->opcode_hist_count; ++i) {
        if (ctrl->opcode_hist[i].opcode == opcode) {
            ctrl->opcode_hist[i].count++;
            ctrl->opcode_hist[i].last_ch = ch;
            ctrl->opcode_hist[i].last_rc = rc;
            if (unhandled != 0U) {
                ctrl->opcode_hist[i].unhandled = 1U;
            }
            if (rc != FUXI_H16_RC_SUCCESS) {
                ctrl->opcode_hist[i].err_count++;
            }
            return;
        }
    }
    if (ctrl->opcode_hist_count < FUXI_H16_OPCODE_HIST_SIZE) {
        FuxiH16OpcodeStat *st = &ctrl->opcode_hist[ctrl->opcode_hist_count++];
        st->opcode    = opcode;
        st->unhandled = unhandled;
        st->last_ch   = ch;
        st->count     = 1U;
        st->err_count = (rc != FUXI_H16_RC_SUCCESS) ? 1U : 0U;
        st->last_rc   = rc;
    } else {
        ctrl->opcode_hist_overflow++;
    }
}

static size_t diag_append_ch(char *out, size_t cap, size_t pos, char c)
{
    if (pos + 1U < cap) {
        out[pos] = c;
    }
    return pos + 1U;
}

static size_t diag_append_str(char *out, size_t cap, size_t pos, const char *s)
{
    while (*s != '\0') {
        pos = diag_append_ch(out, cap, pos, *s++);
    }
    return pos;
}

static size_t diag_append_u32(char *out, size_t cap, size_t pos, uint32_t v)
{
    char tmp[10];
    uint32_t n = 0U;
    if (v == 0U) {
        return diag_append_ch(out, cap, pos, '0');
    }
    while (v > 0U && n < 10U) {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U) {
        pos = diag_append_ch(out, cap, pos, tmp[--n]);
    }
    return pos;
}

static size_t diag_append_hex16(char *out, size_t cap, size_t pos, uint16_t v)
{
    static const char kHex[16] QCOM_CAM_RO_DATA = {
        '0','1','2','3','4','5','6','7','8','9','a','b','c','d','e','f'
    };
    pos = diag_append_str(out, cap, pos, "0x");
    int started = 0;
    for (int shift = 12; shift >= 0; shift -= 4) {
        const uint32_t nib = ((uint32_t)v >> (uint32_t)shift) & 0xFU;
        if (nib != 0U || started || shift == 0) {
            started = 1;
            pos = diag_append_ch(out, cap, pos, kHex[nib]);
        }
    }
    return pos;
}

static size_t diag_append_hex32(char *out, size_t cap, size_t pos, uint32_t v)
{
    pos = diag_append_str(out, cap, pos, "0x");
    int started = 0;
    for (int shift = 28; shift >= 0; shift -= 4) {
        const uint32_t nib = (v >> (uint32_t)shift) & 0xFU;
        if (nib != 0U || started || shift == 0) {
            started = 1;
            pos = diag_append_ch(out, cap, pos,
                                 (char)(nib < 10U ? ('0' + nib) : ('a' + (nib - 10U))));
        }
    }
    return pos;
}

void fuxi_h16_record_cmd_err(FuxiH16Controller *ctrl, uint16_t opcode, uint32_t size, int32_t rc)
{
    if (ctrl == NULL || rc == FUXI_H16_RC_SUCCESS) {
        return;
    }
    const uint16_t sz16 = (size > 0xFFFFU) ? 0xFFFFU : (uint16_t)size;
    for (uint32_t i = 0U; i < ctrl->cmd_err_count; ++i) {
        FuxiH16CmdErrEntry *e = &ctrl->cmd_errs[i];
        if (e->opcode == opcode && e->size == sz16 && e->rc == rc) {
            e->count++;
            return;
        }
    }
    if (ctrl->cmd_err_count < FUXI_H16_ERR_LIST_SIZE) {
        FuxiH16CmdErrEntry *e = &ctrl->cmd_errs[ctrl->cmd_err_count++];
        e->opcode = opcode;
        e->size   = sz16;
        e->rc     = rc;
        e->count  = 1U;
    } else {
        /* Evict oldest unique entry so recent runtime errors stay visible in H16CmdErrs. */
        memmove(&ctrl->cmd_errs[0], &ctrl->cmd_errs[1],
                (FUXI_H16_ERR_LIST_SIZE - 1U) * sizeof(ctrl->cmd_errs[0]));
        FuxiH16CmdErrEntry *e = &ctrl->cmd_errs[FUXI_H16_ERR_LIST_SIZE - 1U];
        e->opcode = opcode;
        e->size   = sz16;
        e->rc     = rc;
        e->count  = 1U;
    }
}

void fuxi_h16_record_sel_err(FuxiH16Controller *ctrl, uint16_t selector, int32_t rc)
{
    if (ctrl == NULL || rc == FUXI_H16_RC_SUCCESS) {
        return;
    }
    for (uint32_t i = 0U; i < ctrl->sel_err_count; ++i) {
        FuxiH16SelErrEntry *e = &ctrl->sel_errs[i];
        if (e->selector == selector && e->rc == rc) {
            e->count++;
            return;
        }
    }
    if (ctrl->sel_err_count < FUXI_H16_ERR_LIST_SIZE) {
        FuxiH16SelErrEntry *e = &ctrl->sel_errs[ctrl->sel_err_count++];
        e->selector = selector;
        e->pad      = 0U;
        e->rc       = rc;
        e->count    = 1U;
    } else {
        /* Evict oldest unique entry so recent runtime errors stay visible in H16SelErrs. */
        memmove(&ctrl->sel_errs[0], &ctrl->sel_errs[1],
                (FUXI_H16_ERR_LIST_SIZE - 1U) * sizeof(ctrl->sel_errs[0]));
        FuxiH16SelErrEntry *e = &ctrl->sel_errs[FUXI_H16_ERR_LIST_SIZE - 1U];
        e->selector = selector;
        e->pad      = 0U;
        e->rc       = rc;
        e->count    = 1U;
    }
}

uint32_t fuxi_h16_format_cmd_errs(const FuxiH16Controller *ctrl, char *out, size_t out_len)
{
    if (ctrl == NULL || out == NULL || out_len == 0U) {
        return 0U;
    }
    size_t pos = 0U;
    for (uint32_t i = 0U; i < ctrl->cmd_err_count; ++i) {
        const FuxiH16CmdErrEntry *e = &ctrl->cmd_errs[i];
        char item[32];
        size_t ipos = 0U;
        if (i > 0U) {
            item[ipos++] = ',';
        }
        ipos = diag_append_hex16(item, sizeof(item), ipos, e->opcode);
        ipos = diag_append_ch(item, sizeof(item), ipos, ':');
        ipos = diag_append_u32(item, sizeof(item), ipos, (uint32_t)e->size);
        ipos = diag_append_ch(item, sizeof(item), ipos, ':');
        ipos = diag_append_hex32(item, sizeof(item), ipos, (uint32_t)e->rc);
        if (pos + ipos + 1U > out_len) {
            break;
        }
        memcpy(out + pos, item, ipos);
        pos += ipos;
    }
    const size_t written = (pos < out_len) ? pos : (out_len - 1U);
    out[written] = '\0';
    return (uint32_t)written;
}

uint32_t fuxi_h16_format_sel_errs(const FuxiH16Controller *ctrl, char *out, size_t out_len)
{
    if (ctrl == NULL || out == NULL || out_len == 0U) {
        return 0U;
    }
    size_t pos = 0U;
    for (uint32_t i = 0U; i < ctrl->sel_err_count; ++i) {
        const FuxiH16SelErrEntry *e = &ctrl->sel_errs[i];
        char item[24];
        size_t ipos = 0U;
        if (i > 0U) {
            item[ipos++] = ',';
        }
        ipos = diag_append_u32(item, sizeof(item), ipos, (uint32_t)e->selector);
        ipos = diag_append_ch(item, sizeof(item), ipos, ':');
        ipos = diag_append_hex32(item, sizeof(item), ipos, (uint32_t)e->rc);
        if (pos + ipos + 1U > out_len) {
            break;
        }
        memcpy(out + pos, item, ipos);
        pos += ipos;
    }
    const size_t written = (pos < out_len) ? pos : (out_len - 1U);
    out[written] = '\0';
    return (uint32_t)written;
}

uint32_t fuxi_h16_format_ops_chunk(const FuxiH16Controller *ctrl, uint32_t start_idx,
                                   uint32_t *out_next_idx, char *out, size_t out_len)
{
    if (out_next_idx != NULL) {
        *out_next_idx = start_idx;
    }
    if (ctrl == NULL || out == NULL || out_len == 0U) {
        return 0U;
    }
    size_t pos = 0U;
    uint32_t idx = start_idx;
    const uint32_t total = ctrl->opcode_hist_count;
    while (idx < total) {
        const FuxiH16OpcodeStat *st = &ctrl->opcode_hist[idx];
        char item[32];
        size_t ipos = 0U;
        if (idx > start_idx) {
            item[ipos++] = ',';
        }
        ipos = diag_append_hex16(item, sizeof(item), ipos, st->opcode);
        ipos = diag_append_ch(item, sizeof(item), ipos, ':');
        ipos = diag_append_u32(item, sizeof(item), ipos, st->count);
        if (st->err_count > 0U) {
            ipos = diag_append_ch(item, sizeof(item), ipos, '/');
            ipos = diag_append_u32(item, sizeof(item), ipos, st->err_count);
        }
        if (st->unhandled != 0U) {
            ipos = diag_append_ch(item, sizeof(item), ipos, '*');
        }
        if (pos + ipos + 1U > out_len) {
            break;
        }
        memcpy(out + pos, item, ipos);
        pos += ipos;
        idx++;
    }
    const size_t written = (pos < out_len) ? pos : (out_len - 1U);
    out[written] = '\0';
    if (out_next_idx != NULL) {
        *out_next_idx = idx;
    }
    return (uint32_t)written;
}

uint32_t fuxi_h16_format_diag_summary(const FuxiH16Controller *ctrl, char *out, size_t out_len)
{
    if (ctrl == NULL || out == NULL || out_len == 0U) {
        return 0U;
    }
    size_t pos = 0U;
    pos = diag_append_str(out, out_len, pos, "cf=");
    pos = diag_append_u32(out, out_len, pos, ctrl->cmd_fail_count);
    pos = diag_append_str(out, out_len, pos, " ef=");
    pos = diag_append_u32(out, out_len, pos, ctrl->ext_fail_count);
    pos = diag_append_str(out, out_len, pos, " u=");
    pos = diag_append_u32(out, out_len, pos, ctrl->opcode_hist_count);
    pos = diag_append_str(out, out_len, pos, " ov=");
    pos = diag_append_u32(out, out_len, pos, ctrl->opcode_hist_overflow);

    /* Last up to 8 dispatched opcodes (oldest -> newest). Keep summary compact (<140 chars). */
    pos = diag_append_str(out, out_len, pos, " rc=");
    const uint32_t rtot = ctrl->recent_op_total;
    const uint32_t rcnt = (rtot < 8U) ? rtot : 8U;
    const uint32_t rstart = (ctrl->recent_op_write_idx + FUXI_H16_RECENT_OPS_SIZE - rcnt) % FUXI_H16_RECENT_OPS_SIZE;
    for (uint32_t i = 0U; i < rcnt; ++i) {
        const FuxiH16RecentOp *ro = &ctrl->recent_ops[(rstart + i) % FUXI_H16_RECENT_OPS_SIZE];
        if (i > 0U) pos = diag_append_ch(out, out_len, pos, ',');
        pos = diag_append_hex16(out, out_len, pos, ro->opcode);
        if (ro->unhandled != 0U) pos = diag_append_ch(out, out_len, pos, '*');
        if (ro->rc != FUXI_H16_RC_SUCCESS) pos = diag_append_ch(out, out_len, pos, '!');
    }

    const size_t written = (pos < out_len) ? pos : (out_len - 1U);
    out[written] = '\0';
    return (uint32_t)written;
}

/* Fill the 24-byte Q14 color calibration reply shared by 0x0807, 0x0808, and 0x0817.
 * Prefers real per-module EEPROM AWB calibration (Q10 -> Q14) when valid, falling back
 * to Chromatix Q14 gains when EEPROM AWB is unavailable. */
static void ctrl_fill_abs_color_cal(const FuxiH16Controller *ctrl, uint32_t ch, uint8_t *buf)
{
    uint16_t hi_rg = (uint16_t)FUXI_H16_Q14_UNITY;
    uint16_t hi_bg = (uint16_t)FUXI_H16_Q14_UNITY;
    uint16_t lo_rg = (uint16_t)FUXI_H16_Q14_UNITY;
    uint16_t lo_bg = (uint16_t)FUXI_H16_Q14_UNITY;
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        uint32_t rg50_q8 = 0U, bg50_q8 = 0U;
        uint32_t rg28_q8 = 0U, bg28_q8 = 0U;
        qcom_cam_isp_wb_gains_for_cct(sid, 5000U, &rg50_q8, &bg50_q8);
        qcom_cam_isp_wb_gains_for_cct(sid, 2850U, &rg28_q8, &bg28_q8);

        uint32_t hr = rg50_q8 << 6;
        uint32_t hb = bg50_q8 << 6;
        uint32_t lr = rg28_q8 << 6;
        uint32_t lb = bg28_q8 << 6;

        QcomCamEepromCal cal;
        if (ctrl != NULL && ctrl->ops.get_eeprom != NULL &&
            ctrl->ops.get_eeprom(ctrl->ops.ctx, sid, &cal) == 0 &&
            cal.awb_valid && cal.awb_rg_q10 > 0U && cal.awb_bg_q10 > 0U) {
            /* EEPROM AWB ratios are Q10 -> Q14 (<< 4). */
            hr = (uint32_t)cal.awb_rg_q10 << 4;
            hb = (uint32_t)cal.awb_bg_q10 << 4;
            /* Preserve per-unit ratio variation at 2850K relative to golden D50. */
            uint16_t grg_q10 = 0U, gbg_q10 = 0U;
            qcom_cam_isp_golden_d50(sid, &grg_q10, &gbg_q10);
            if (grg_q10 > 0U && gbg_q10 > 0U) {
                lr = (uint32_t)(((uint64_t)lr * (uint64_t)cal.awb_rg_q10) / (uint64_t)grg_q10);
                lb = (uint32_t)(((uint64_t)lb * (uint64_t)cal.awb_bg_q10) / (uint64_t)gbg_q10);
            }
        }

        if (hr > 0xFFFFU) hr = 0xFFFFU;
        if (hb > 0xFFFFU) hb = 0xFFFFU;
        if (lr > 0xFFFFU) lr = 0xFFFFU;
        if (lb > 0xFFFFU) lb = 0xFFFFU;
        if (hr > 0U) hi_rg = (uint16_t)hr;
        if (hb > 0U) hi_bg = (uint16_t)hb;
        if (lr > 0U) lo_rg = (uint16_t)lr;
        if (lb > 0U) lo_bg = (uint16_t)lb;
    }
    wr_u16(buf, 0x0CU, hi_rg);
    wr_u16(buf, 0x0EU, hi_bg);
    wr_u16(buf, 0x10U, lo_rg);
    wr_u16(buf, 0x12U, lo_bg);
    wr_u8(buf,  0x14U, 1U); /* valid = 1 (0 returns -0x31f3 Unsupported) */
    buf[0x15U] = 0U;
    buf[0x16U] = 0U;
    buf[0x17U] = 0U;
}

/* Commands that use bits 31..16 of the channel word for something else than the session flag. */
static int ctrl_own_channel_word(uint16_t opcode)
{
    switch (opcode) {
    case FUXI_CISP_CMD_CH_START:
    case FUXI_CISP_CMD_CH_STOP:
    case FUXI_CISP_CMD_CH_RECT_SET_0815:
    case FUXI_CISP_CMD_CH_MANUAL_AWB_GAINS:
    case FUXI_CISP_CMD_CH_FLASH_AUX_AWB_GAINS:
    case FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B:
    case FUXI_CISP_CMD_CH_CFG_0904:
    case FUXI_CISP_CMD_STILL_BRACKET_TRIGGER:
    case FUXI_CISP_CMD_STILL_BRACKET_TRIGGER_EXT:
    case FUXI_CISP_CMD_CH_STILL_AUX_014F:
    case FUXI_CISP_CMD_GDC_CALIBRATION_GET:
    case FUXI_CISP_CMD_GROUP_STILL_UNIFIED:
    case FUXI_CISP_CMD_GROUP_STILL_BRACKET:
    case FUXI_CISP_CMD_AF_GROUP_WINDOW_PARAMS:
        return 1;
    default:
        return 0;
    }
}

/* Members of the multi-camera session that channel ch belongs to, or ch alone. */
static uint32_t ctrl_session_members(const FuxiH16Controller *ctrl, uint32_t ch)
{
    for (uint32_t g = 0U; ctrl->multicam_active != 0U && g < 3U; ++g) {
        const uint32_t m = (uint32_t)ctrl->multicam_group_masks[g];
        if ((m & (1U << ch)) != 0U) return m;
    }
    return 1U << ch;
}

int32_t fuxi_h16_ctrl_send_command(FuxiH16Controller *ctrl, uint32_t client_type,
                                   uint32_t client_sync_epoch, uint8_t *buf, uint32_t size,
                                   uint16_t *out_cisp_status)
{
    if (out_cisp_status != NULL) *out_cisp_status = FUXI_H16_CISP_STATUS_ERROR;
    if (ctrl == NULL || buf == NULL || size < sizeof(FuxiH16CispCmdHeader)) {
        return FUXI_H16_RC_BAD_ARGUMENT;
    }

    FuxiH16CispCmdHeader hdr;
    memcpy(&hdr, buf, sizeof(hdr));
    const uint16_t opcode = hdr.opcode;
    const uint32_t raw_w0 = (size >= 12U) ? rd_u32(buf, 8U) : 0U;
    /* Some opcodes (0x0158/0x0159/0x023d/0x024d/0x014f/0x7002) pack channel in low 16 bits of +0x08.
     * Sideband TimeSync (0x000c) has u64 hostTime at +0x08; SendDeviceImpacts (0x07b3) has u8 count at +0x08;
     * GetGDCMaxStrength (0x0a46, H16ISP 0x24eba8048..0x24eba8164) leaves +0x08 == 0 (non-channel field). */
    const int no_ch_op = (opcode == FUXI_CISP_CMD_SIDEBAND_TIME_SYNC ||
                          opcode == FUXI_CISP_CMD_DEVICE_IMPACTS ||
                          opcode == FUXI_CISP_CMD_MULTICAM_POOL_CFG_3408 ||
                          opcode == FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET ||
                          opcode == FUXI_CISP_CMD_GDC_MAX_STRENGTH_GET);
    const uint32_t ch = no_ch_op ? 0xFFFFFFFFU :
                        (opcode == FUXI_CISP_CMD_CH_RECT_SET_0815)
                            ? (raw_w0 & 0x7FFFFFFFU) :
                        ((opcode == FUXI_CISP_CMD_CH_MANUAL_AWB_GAINS ||
                          opcode == FUXI_CISP_CMD_CH_FLASH_AUX_AWB_GAINS ||
                          opcode == FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B ||
                          opcode == FUXI_CISP_CMD_CH_CFG_0904 ||
                          opcode == FUXI_CISP_CMD_STILL_BRACKET_TRIGGER ||
                          opcode == FUXI_CISP_CMD_STILL_BRACKET_TRIGGER_EXT ||
                          opcode == FUXI_CISP_CMD_CH_STILL_AUX_014F ||
                          opcode == FUXI_CISP_CMD_GDC_CALIBRATION_GET)
                             ? (raw_w0 & 0xFFFFU) : raw_w0);
    const uint8_t diag_ch = (ch < FUXI_H16_MAX_CHANNELS) ? (uint8_t)ch : 0xFFU;
    ctrl->last_cmd_unhandled = 0U;
    ctrl->last_cmd_ch        = diag_ch;

    /* V57AP ISP_SendCommand_gated (08d9cb78) power gate: MUST return kIOReturnNoPower (0xe00002e3)! */
    if (!ctrl->powered_on) {
        ctrl->cmd_fail_count++;
        fuxi_h16_record_cmd_err(ctrl, opcode, size, FUXI_H16_RC_NO_POWER);
        ctrl_record_opcode(ctrl, opcode, diag_ch, 0U, FUXI_H16_RC_NO_POWER);
        fuxi_h16_diag_record(&ctrl->diag, opcode, diag_ch, 1U, FUXI_H16_RC_NO_POWER);
        return FUXI_H16_RC_NO_POWER;
    }
    /* V57AP client power epoch check for cameracaptured / mediaserverd (cls == 2). */
    if (client_type == 2U && client_sync_epoch != ctrl->power_up_count) {
        ctrl->cmd_fail_count++;
        fuxi_h16_record_cmd_err(ctrl, opcode, size, FUXI_H16_RC_NO_POWER);
        ctrl_record_opcode(ctrl, opcode, diag_ch, 0U, FUXI_H16_RC_NO_POWER);
        fuxi_h16_diag_record(&ctrl->diag, opcode, diag_ch, 1U, FUXI_H16_RC_NO_POWER);
        return FUXI_H16_RC_NO_POWER;
    }

    /* Channel word: bits 15..0 the channel, bit 31 the whole session the channel belongs to (H16ISP
     * 0x24ec1ca3c..0x24ec1ca80: set when the channel is in a session, +0x1120, and not controlled on its own,
     * +0x1134). A session is configured before its channels start, and the request must reach them then: the
     * first focus request (0x8415) precedes 0x0105. The named channel comes last, so a reply is its own. */
    const uint32_t named = raw_w0 & 0xFFFFU;
    if ((raw_w0 & 0x80000000U) != 0U && !no_ch_op && named < FUXI_H16_MAX_CHANNELS && !ctrl_own_channel_word(opcode)) {
        const uint32_t sel = (raw_w0 >> 16) & 0x7FFFU;
        const uint32_t members = ((sel != 0U) ? sel : ctrl_session_members(ctrl, named)) & ~(1U << named);
        int32_t rc = FUXI_H16_RC_SUCCESS;
        for (uint32_t c = 0U; c <= FUXI_H16_MAX_CHANNELS; c++) {
            const uint32_t to = (c < FUXI_H16_MAX_CHANNELS) ? c : named;
            if (c < FUXI_H16_MAX_CHANNELS && (members & (1U << c)) == 0U) continue;
            wr_u32(buf, 8U, to);
            const int32_t r = fuxi_h16_ctrl_send_command(ctrl, client_type, client_sync_epoch, buf, size, out_cisp_status);
            if (rc == FUXI_H16_RC_SUCCESS) rc = r;
        }
        wr_u32(buf, 8U, raw_w0);
        return rc;
    }

    uint16_t cisp_status = FUXI_H16_CISP_STATUS_OK;
    int32_t  cmd_ret     = FUXI_H16_RC_SUCCESS;
    FuxiH16ChState *cs   = (ch < FUXI_H16_MAX_CHANNELS) ? &ctrl->ch[ch] : NULL;
    const uint32_t st    = (cs != NULL) ? cs->backing_stream : 0U;

    switch (opcode) {
    case FUXI_CISP_CMD_SYS_INFO_GET:
        if (size >= 16U) {
            /* H16ISP 0x24eb8f2a8..0x24eb8f41c: timeStampFrequency = 24 MHz (clockScale == 1.0,
             * matching SM8550 24 MHz Mach timebase and META Slot 0 +0x188). */
            wr_u32(buf, 8U, 24000000U);
            wr_u32(buf, 12U, ctrl->num_channels);
        }
        break;
    case FUXI_CISP_CMD_SIDEBAND_TIME_SYNC: /* 0x000c (24 B: +0x08 u64 hostTime, +0x10 u64 ispTime) */
        if (size < 24U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_FW_VERSION_GET:
        if (size >= 0x68U) {
            memset(buf + 0x28U, 0, 64U);
            memcpy(buf + 0x28U, "2026-12-24", 11U);
            memcpy(buf + 0x48U, "Fuxi-SM8550-Titan780-1.0", 25U);
        }
        break;
    case FUXI_CISP_CMD_CH_START: {
        const uint32_t mask = (raw_w0 & 0x80000000U)
                                  ? ((raw_w0 >> 16) & 0x3FU)
                                  : ((raw_w0 < ctrl->num_channels) ? (1U << raw_w0) : 0U);
        if (mask == 0U || fuxi_h16_ctrl_start_camera(ctrl, mask) != FUXI_H16_RC_SUCCESS) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
        }
        break;
    }
    case FUXI_CISP_CMD_CH_STOP: {
        const uint32_t mask = (raw_w0 & 0x80000000U)
                                  ? ((raw_w0 >> 16) & 0x3FU)
                                  : ((raw_w0 < ctrl->num_channels) ? (1U << raw_w0) : 0U);
        if (mask != 0U) {
            (void)fuxi_h16_ctrl_stop_camera(ctrl, mask);
        }
        break;
    }
    case FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET:
        if (size >= (0x10U + sizeof(FuxiH16SensorConfig))) {
            const uint32_t cfg_idx = rd_u32(buf, 12U);
            const uint32_t probed  = ctrl_ch_probed(ctrl, ch, NULL) ? 1U : 0U;
            cisp_status = fuxi_h16_fill_sensor_config_cmd(ch, cfg_idx, probed, buf, size);
        } else {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_CH_SET_CONFIG:
        if (cs != NULL && size >= 16U) {
            uint32_t cfg_idx = rd_u32(buf, 12U);
            const uint32_t ncfg = fuxi_h16_channel_num_configs(ch, 1U);
            if (ncfg > 0U && cfg_idx >= ncfg) cfg_idx = ncfg - 1U;
            cs->selected_cfg = cfg_idx;
            QcomCamModeId mode = QCOM_CAM_MODE_VIDEO_16_9_30;
            if (fuxi_h16_config_to_mode(ch, cfg_idx, &mode)) {
                cs->base_mode = mode;
                cs->active_mode = mode;
                (void)ctrl_reconfigure_stream_mode(ctrl, ch, st, mode);
            }
        }
        break;
    case FUXI_CISP_CMD_CH_INFO_GET:
        if (size >= 12U) {
            uint32_t chip_id = 0U;
            const int ok = ctrl_ch_probed(ctrl, ch, &chip_id);
            QcomCamEepromCal cal;
            const QcomCamEepromCal *cal_ptr = NULL;
            if (ok && ctrl->ops.get_eeprom != NULL) {
                QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                if (fuxi_h16_channel_to_sensor(ch, &sid, NULL) &&
                    ctrl->ops.get_eeprom(ctrl->ops.ctx, sid, &cal) == 0) {
                    cal_ptr = &cal;
                }
            }
            cisp_status = fuxi_h16_fill_ch_info_cmd(ch, ok ? 1U : 0U,
                                                    chip_id, cal_ptr, buf, size);
        }
        break;
    case FUXI_CISP_CMD_CH_BUFFER_POOL_IDS_GET:
        if (size >= (0x10U + sizeof(FuxiH16PoolEntry))) {
            uint32_t max_cnt = rd_u32(buf, 12U);
            const uint32_t cap = (size - 0x10U) / (uint32_t)sizeof(FuxiH16PoolEntry);
            if (max_cnt == 0U || max_cnt > cap) max_cnt = cap;
            const uint32_t written = fuxi_h16_build_pool_reply(
                ch, (FuxiH16PoolEntry *)(void *)(buf + 0x10U), max_cnt);
            wr_u32(buf, 12U, written);
        }
        break;
    case FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET:
        if (ch >= ctrl->num_channels) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_NO_RESOURCES;
        } else if (size < FUXI_H16_LSC_POLY_BYTES) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            const uint32_t cfg_idx = rd_u32(buf, 12U);
            const uint32_t probed  = ctrl_ch_probed(ctrl, ch, NULL) ? 1U : 0U;
            QcomCamLscTable lsc;
            const QcomCamLscTable *lsc_ptr = NULL;
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            if (probed && fuxi_h16_channel_to_sensor(ch, &sid, NULL) &&
                ctrl->ops.get_lsc != NULL &&
                ctrl->ops.get_lsc(ctrl->ops.ctx, sid, &lsc) == 0 && lsc.valid) {
                lsc_ptr = &lsc;
            }
            uint8_t poly72[FUXI_H16_LSC_POLY_BYTES];
            if (fuxi_h16_fill_lsc_poly_from_lsc(ch, cfg_idx, probed, lsc_ptr, poly72)) {
                memcpy(buf, poly72, sizeof(poly72));
            } else {
                if (size > 16U) memset(buf + 16U, 0, (size_t)(size - 16U));
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
            }
        }
        break;
    case FUXI_CISP_CMD_CH_NVM_READ:
        if (size >= 20U) {
            const uint32_t off = rd_u32(buf, 12U);
            uint32_t len = rd_u32(buf, 16U);
            if (len > (size - 20U)) len = size - 20U;
            memset(buf + 20U, 0, (size_t)len);
            uint32_t chip_id = 0U;
            if (ctrl_ch_probed(ctrl, ch, &chip_id) && off == 0U && len > 0U) {
                QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                QcomCamEepromCal cal;
                const QcomCamEepromCal *cal_ptr = NULL;
                if (fuxi_h16_channel_to_sensor(ch, &sid, NULL) &&
                    ctrl->ops.get_eeprom != NULL &&
                    ctrl->ops.get_eeprom(ctrl->ops.ctx, sid, &cal) == 0) {
                    cal_ptr = &cal;
                }
                FuxiH16ChannelInfo ci;
                if (fuxi_h16_fill_channel_info(ch, 1U, chip_id, cal_ptr, &ci)) {
                    const uint32_t cp = (len < sizeof(ci.nvm_prefix)) ? len : (uint32_t)sizeof(ci.nvm_prefix);
                    memcpy(buf + 20U, ci.nvm_prefix, (size_t)cp);
                }
            }
        }
        break;
    case FUXI_CISP_CMD_CH_EXTRA_INFO_GET: /* 0x0701 -> SEL 14 +0x66 */
        if (size >= 16U) {
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            uint32_t val = 0U;
            if (fuxi_h16_channel_to_sensor(ch, &sid, NULL) && ctrl_ch_probed(ctrl, ch, NULL)) {
                val = channel_extra_info_word(sid);
            }
            wr_u32(buf, 0x0CU, val);
        }
        break;
    case FUXI_CISP_CMD_ISP_VERSION_REV_GET: /* 0x0632 -> exact SEL 104 {ver, rev} word order */
        if (size >= 16U) {
            wr_u16(buf, 0x0CU, (uint16_t)(ctrl->isp_version & 0xFFFFU));
            wr_u16(buf, 0x0EU, (uint16_t)(ctrl->isp_revision & 0xFFFFU));
        }
        break;
    case FUXI_CISP_CMD_PEARL_AUTH_061D: /* 0x061d (104 B, ch3 'firc', +0x4e u16 out_status) */
        if (size > 12U) {
            memset(buf + 12U, 0, (size_t)(size - 12U));
        }
        if (size >= 0x50U) {
            wr_u16(buf, 0x4EU, 1U); /* Non-zero status ends appleh16camerad 500 ms poll loop cleanly */
        }
        break;

    /* ---- Property Read (0x0121) & Property Write (0x0122) ---- */
    case FUXI_CISP_CMD_CH_PROPERTY_READ:
        if (size >= 20U) {
            /* All 6 bus error counters (0=MIPI, 1=I2C, 2=SIF, 3=UART, 4=LPDP, 6=Projector) -> 0. */
            wr_u32(buf, 0x10U, 0U);
        }
        break;
    case FUXI_CISP_CMD_CH_PROPERTY_WRITE:
        if (cs != NULL && size >= 20U) {
            const uint32_t prop_id = rd_u32(buf, 0x0CU);
            const uint32_t val     = rd_u32(buf, 0x10U);
            ctrl_store_prop(cs, prop_id, val);
            switch (prop_id) {
            case 0x053FU: /* ImageCaptureWaitForAEEnabled */
                cs->wait_for_ae_still = (val != 0U) ? 1U : 0U;
                break;
            case 0x090AU: /* SetMotionDataSamplingRate -> EIS enable + gyro rate */
                cs->motion_rate_hz = val;
                cs->eis_enabled = (val > 0U) ? 1U : 0U;
                if (ctrl->ops.set_eis_enable != NULL) {
                    (void)ctrl->ops.set_eis_enable(ctrl->ops.ctx, st, cs->eis_enabled ? 1 : 0);
                }
                break;
            case 0x0809U: /* Crop/Zoom/EIS scaler flag */
                cs->eis_enabled = (val != 0U) ? 1U : 0U;
                if (ctrl->ops.set_eis_enable != NULL) {
                    (void)ctrl->ops.set_eis_enable(ctrl->ops.ctx, st, cs->eis_enabled ? 1 : 0);
                }
                break;
            case 0x0902U: /* Motion/OIS mode property (0=startup default no-op, 1=center, 2=still, 3=movie, 4=off) */
                if (val != 0U) {
                    QcomCamOisMode m_ois = QCOM_CAM_OIS_MODE_CENTER;
                    if (val == 2U)      m_ois = QCOM_CAM_OIS_MODE_STILL;
                    else if (val == 3U) m_ois = QCOM_CAM_OIS_MODE_MOVIE;
                    else if (val == 4U) m_ois = QCOM_CAM_OIS_MODE_OFF;
                    cs->ois_mode = m_ois;
                    if (ctrl->ops.set_ois_mode != NULL) {
                        (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, m_ois);
                    }
                }
                break;
            case 0x05DCU: /* JasperLockAfFrequency -> AF lock (1=lock, 0=auto) */
                cs->af_continuous = (val != 0U) ? 0U : 1U;
                if (ctrl->ops.set_focus_auto != NULL) {
                    (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, st, cs->af_continuous ? 1 : 0);
                }
                break;
            case 0x0702U: /* Manual focus DAC property */ {
                uint16_t dac_max = FUXI_VCM_DAC_MAX;
                QcomCamAfState af_st;
                if (ctrl->ops.get_focus_state != NULL &&
                    ctrl->ops.get_focus_state(ctrl->ops.ctx, st, &af_st) == 0 && af_st.dac_max > 0U) {
                    dac_max = af_st.dac_max;
                }
                const uint16_t dac = (val <= (uint32_t)dac_max) ? (uint16_t)val : dac_max;
                cs->af_continuous    = 0U;
                cs->manual_focus_dac = dac;
                if (ctrl->ops.set_focus_auto != NULL) {
                    (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, st, 0);
                }
                if (ctrl->ops.set_focus_dac != NULL) {
                    (void)ctrl->ops.set_focus_dac(ctrl->ops.ctx, st, dac);
                }
                break;
            }
            case 0x841BU: /* Tap AF ROI packed (x_u8<<24)|(y_u8<<16)|(w_u8<<8)|h_u8 (0=reset center) */
                if (ctrl->ops.set_af_roi != NULL) {
                    if (val == 0U) {
                        (void)ctrl->ops.set_af_roi(ctrl->ops.ctx, st, NULL);
                    } else {
                        QcomCamAfRoi roi;
                        memset(&roi, 0, sizeof(roi));
                        roi.source = QCOM_CAM_AF_ROI_TOUCH;
                        roi.x_q16  = ((val >> 24) & 0xFFU) << 8;
                        roi.y_q16  = ((val >> 16) & 0xFFU) << 8;
                        roi.w_q16  = ((val >> 8)  & 0xFFU) << 8;
                        roi.h_q16  = (val & 0xFFU) << 8;
                        roi.weight = 1000U;
                        ctrl_set_af_roi(ctrl, cs, &roi);
                    }
                }
                break;
            case 0x0226U: /* AE lock property */
                cs->ae_locked = (val != 0U) ? 1U : 0U;
                if (ctrl->ops.set_ae_lock != NULL) {
                    (void)ctrl->ops.set_ae_lock(ctrl->ops.ctx, st, cs->ae_locked ? 1 : 0);
                }
                break;
            case 0x0204U: /* EV bias compensation (signed Q7.8) */
                cs->exp_bias_q8 = (int16_t)(val & 0xFFFFU);
                if (ctrl->ops.set_ae_bias != NULL) {
                    (void)ctrl->ops.set_ae_bias(ctrl->ops.ctx, st, (int32_t)cs->exp_bias_q8);
                }
                break;
            case 0x030FU: /* AWB lock property */
                cs->awb_locked = (val != 0U) ? 1U : 0U;
                if (ctrl->ops.set_awb_lock != NULL) {
                    (void)ctrl->ops.set_awb_lock(ctrl->ops.ctx, st, cs->awb_locked ? 1 : 0);
                }
                break;
            case 0x0743U: /* Sphere / OIS mode property */
                cs->sphere_mode = val;
                cs->ois_mode    = fuxi_h16_sphere_mode_to_ois(val);
                if (ctrl->ops.set_ois_mode != NULL) {
                    (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, cs->ois_mode);
                }
                break;
            case 0x0603U: /* Torch level property (0..1000 milli) */
                cs->torch_level_milli = (val > 1000U) ? 1000U : val;
                ctrl_sync_torch_currents(cs);
                ctrl->strobe_state = (cs->torch_level_milli > 0U) ? 1U : 0U;
                if (ctrl->ops.set_torch_cct != NULL) {
                    (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, cs->torch_level_milli, cs->torch_warm_permille);
                }
                if (ctrl->ops.notify_strobe_prop != NULL) {
                    ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, (cs->torch_level_milli > 0U) ? 1 : 0);
                }
                break;
            case 0x0629U: /* Flash/strobe mode property (0=OFF, 1=AUTO, 2=ON, 3=TORCH) */
                cs->strobe_armed = (val != 0U) ? 1U : 0U;
                cs->flash_armed  = (val == FUXI_H16_FLASH_ON || val == FUXI_H16_FLASH_AUTO) ? 1U : 0U;
                if (ctrl->ops.set_flash_mode != NULL) {
                    (void)ctrl->ops.set_flash_mode(ctrl->ops.ctx, st, val <= 3U ? val : FUXI_H16_FLASH_AUTO);
                }
                break;
            default:
                break;
            }
        }
        break;

    /* ---- Autofocus (AF) & Manual Focus ---- */
    case FUXI_CISP_CMD_AF_MODE_SET: /* 0x8409 (16 B) */
        if (cs != NULL && size >= 14U) {
            cs->af_mode = rd_u16(buf, 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_MANUAL_FOCUS_NOW: /* 0x0702 (20 B) */
        if (cs != NULL && size >= 20U) {
            /* +0x0c u8 position (0..255), +0x10 u32 command tag (H16ISP 0x24ed11a9c, caller 0x24ec7f9d4) */
            QcomCamAfState af_st;
            memset(&af_st, 0, sizeof(af_st));
            if (ctrl->ops.get_focus_state != NULL) {
                (void)ctrl->ops.get_focus_state(ctrl->ops.ctx, st, &af_st);
            }
            const uint16_t dac = h16_focus_position_to_dac(&af_st, buf[0x0CU]);
            cs->af_continuous    = 0U;
            cs->manual_focus_dac = dac;
            if (ctrl->ops.set_focus_auto != NULL) {
                (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, st, 0);
            }
            if (ctrl->ops.set_focus_dac != NULL) {
                (void)ctrl->ops.set_focus_dac(ctrl->ops.ctx, st, dac);
            }
            cs->manual_focus_tag = rd_u32(buf, 0x10U);
        }
        break;
    case FUXI_CISP_CMD_AF_NOW: /* 0x8408 (20 B) */
        if (cs != NULL && size >= 20U) {
            if (ctrl->ops.trigger_af != NULL) {
                (void)ctrl->ops.trigger_af(ctrl->ops.ctx, st);
            }
            /* +0x0c u32 scan type, +0x10 u32 command tag (H16ISP 0x24ec82250..0x24ec82260). CMCapture completes
             * the request on a frame with this tag whose focus status is not 2, so the search starts first. */
            cs->af_now_tag = rd_u32(buf, 0x10U);
        }
        break;
    case FUXI_CISP_CMD_FOCUS_NOW: /* 0x8415 (44 B) */
        /* CMCapture 0x1b060ba24 sends this for tap to focus and when continuous focus starts. Layout from H16ISP
         * 0x24ec1ca60..0x24ec1cda4: +0x0c u8 focus pixels enabled, +0x0d u8 lock after focus, +0x10 u32 lock
         * timeout, +0x14 u32 region strictness, +0x18 u32 secondary method, +0x1c u32 direction hint, +0x20 u32
         * tuning preset, +0x24 u32 speed, +0x28 u32 command tag. */
        if (cs != NULL && size >= 0x2CU) {
            const uint8_t caf = (buf[0x0DU] != 0U) ? 0U : 1U;
            if (ctrl->ops.trigger_af != NULL) {
                (void)ctrl->ops.trigger_af(ctrl->ops.ctx, st);
            }
            /* With the search running this only selects tracking or a held lens after the lock */
            cs->af_continuous = caf;
            if (ctrl->ops.set_focus_auto != NULL) {
                (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, st, (int)caf);
            }
            /* CMCapture 0x1b04df518..0x1b04df5a4 completes the operation on a frame that carries this tag and a
             * focus status other than 2. Until then it sends no further focus command (0x1b060ba64). */
            cs->af_now_tag = rd_u32(buf, 0x28U);
        }
        break;
    case FUXI_CISP_CMD_AF_CONTINUOUS_OR_LOCK: /* 0x840f (16 B) */
        if (cs != NULL && size >= 13U) {
            const uint8_t caf = buf[0x0CU] ? 1U : 0U;
            cs->af_continuous = caf;
            if (ctrl->ops.set_focus_auto != NULL) {
                (void)ctrl->ops.set_focus_auto(ctrl->ops.ctx, st, (int)caf);
            }
        }
        break;
    case FUXI_CISP_CMD_AF_HINT_NOW: /* 0x8413 (12 B) */
        /* The client sends it every 1 to 2 s while its scene monitor reports a change (CMCapture 0x1b04df97c), without a
         * completion tag. H16ISP names the results focusNowHintFW_PDAFCorrAccSearchPosCount and
         * focusNowHintFW_RangeRestrictedRemapSearchPos (0x24ecf21dc..0x24ecf30ec): a check by phase correlation. */
        if (cs != NULL && ctrl->ops.hint_af != NULL) {
            (void)ctrl->ops.hint_af(ctrl->ops.ctx, st);
        }
        break;
    case FUXI_CISP_CMD_AF_WINDOW_PARAMS: /* 0x841b (164 B): one window record at +0x08 */
        if (cs != NULL && size >= 0x08U + FUXI_H16_AF_WINDOW_REC_BYTES) {
            ctrl_apply_af_windows(ctrl, cs, buf + 0x08U);
        }
        break;
    case FUXI_CISP_CMD_AF_GROUP_WINDOW_PARAMS: /* 0x841c (952 B): +0x0c u32 count, records at +0x10 */
        if (cs != NULL && size >= 0x10U + FUXI_H16_AF_WINDOW_REC_BYTES) {
            uint32_t recs = rd_u32(buf, 0x0CU);
            const uint32_t fit = (uint32_t)((size - 0x10U) / FUXI_H16_AF_WINDOW_REC_BYTES);
            if (recs > fit) recs = fit;
            for (uint32_t i = 0U; i < recs; i++) {
                const uint8_t *rec = buf + 0x10U + i * FUXI_H16_AF_WINDOW_REC_BYTES;
                const uint32_t rec_ch = rd_u32(rec, 0x00U) & 0x7FFFFFFFU;
                if (rec_ch >= FUXI_H16_MAX_CHANNELS || ctrl->ch[rec_ch].backing_stream >= QCOM_CAM_ACTIVE_STREAMS) {
                    continue;
                }
                ctrl_apply_af_windows(ctrl, &ctrl->ch[rec_ch], rec);
            }
        }
        break;
    case FUXI_CISP_CMD_AF_ASSIST_ENABLE: /* 0x0400 */
        if (cs != NULL && size >= 16U) {
            cs->af_assist = (rd_u32(buf, 0x0CU) != 0U) ? 1U : 0U;
        }
        break;
    case FUXI_CISP_CMD_AF_EARLY_OUT: /* 0x0403 */
        break;

    /* ---- Auto Exposure (AE) & Manual Exposure/Gain ---- */
    case FUXI_CISP_CMD_AE_ENABLE: /* 0x0200 */
        if (cs != NULL) {
            cs->ae_enabled = 1U;
            cs->ae_locked  = 0U;
            if (ctrl->ops.set_ae_auto != NULL) (void)ctrl->ops.set_ae_auto(ctrl->ops.ctx, st, 1);
            if (ctrl->ops.set_ae_lock != NULL) (void)ctrl->ops.set_ae_lock(ctrl->ops.ctx, st, 0);
        }
        break;
    case FUXI_CISP_CMD_AE_DISABLE: /* 0x0201 */
        if (cs != NULL) {
            cs->ae_enabled = 0U;
            if (ctrl->ops.set_ae_auto != NULL) (void)ctrl->ops.set_ae_auto(ctrl->ops.ctx, st, 0);
        }
        break;
    case FUXI_CISP_CMD_AE_LOCK_NOW: /* 0x0226 */
        if (cs != NULL) {
            cs->ae_locked = 1U;
            if (ctrl->ops.set_ae_lock != NULL) (void)ctrl->ops.set_ae_lock(ctrl->ops.ctx, st, 1);
        }
        break;
    case FUXI_CISP_CMD_AE_UNLOCK_NOW: /* 0x0227 */
        if (cs != NULL) {
            cs->ae_locked = 0U;
            if (ctrl->ops.set_ae_lock != NULL) (void)ctrl->ops.set_ae_lock(ctrl->ops.ctx, st, 0);
        }
        break;
    case FUXI_CISP_CMD_AE_MANUAL_NOW: /* 0x023c (44 B) */
        if (cs != NULL && size >= 32U) {
            const uint32_t num   = rd_u32(buf, 0x0CU);
            const uint16_t agc   = rd_u16(buf, 0x10U);
            const uint32_t den   = rd_u32(buf, 0x18U);
            const uint32_t tag   = rd_u32(buf, 0x1CU);
            uint64_t shutter_ns  = 0ULL;
            if (den > 0U) {
                const uint64_t q = (uint64_t)(num / den);
                const uint64_t r = (uint64_t)(num % den);
                shutter_ns = q * 1000000000ULL + (r * 1000000000ULL) / (uint64_t)den;
            } else {
                shutter_ns = (uint64_t)num * 1000ULL;
            }
            cs->ae_enabled    = 0U;
            cs->manual_ae_tag = tag;
            if (ctrl->ops.set_manual_ae != NULL) {
                (void)ctrl->ops.set_manual_ae(ctrl->ops.ctx, st, shutter_ns, (uint32_t)agc);
            }
        }
        break;
    case FUXI_CISP_CMD_AE_EXPOSURE_BIAS: /* 0x0204 (20 B, u16 ratio Q8 at +0x0c: H16ISP 0x24ec0af84) */
        if (cs != NULL && size >= 20U) {
            cs->exp_bias_q8  = ev_q8_of_ratio(rd_u16(buf, 0x0CU));
            cs->exp_bias_tag = rd_u32(buf, 0x10U);
            if (ctrl->ops.set_ae_bias != NULL) {
                (void)ctrl->ops.set_ae_bias(ctrl->ops.ctx, st, (int32_t)cs->exp_bias_q8);
            }
        }
        break;
    case FUXI_CISP_CMD_AE_WINDOW_PARAMS: /* 0x8200 (24 B) */
        if (cs != NULL && size >= 24U) {
            const uint16_t hs = rd_u16(buf, 0x10U);
            const uint16_t vs = rd_u16(buf, 0x12U);
            const uint16_t rw_in = rd_u16(buf, 0x14U);
            const uint16_t rh_in = rd_u16(buf, 0x16U);
            if (rw_in == 0U || rh_in == 0U) {
                if (ctrl->ops.set_ae_roi != NULL) {
                    (void)ctrl->ops.set_ae_roi(ctrl->ops.ctx, st, NULL);
                }
            } else {
                QcomCamAeRoi roi;
                uint16_t frame[2];
                uint32_t part[2];
                ctrl_frame_part_q16(cs, (uint32_t)(cs - ctrl->ch), frame, part);
                roi.x_q16  = frame_q16_to_raw(permille_to_q16(hs), part[0], 0);
                roi.y_q16  = frame_q16_to_raw(permille_to_q16(vs), part[1], 0);
                roi.w_q16  = frame_q16_to_raw(permille_to_q16(rw_in), part[0], 1);
                roi.h_q16  = frame_q16_to_raw(permille_to_q16(rh_in), part[1], 1);
                roi.weight = 1000U;
                if (ctrl->ops.set_ae_roi != NULL) {
                    (void)ctrl->ops.set_ae_roi(ctrl->ops.ctx, st, &roi);
                }
            }
        }
        break;
    case FUXI_CISP_CMD_AE_METERING_MODE: /* 0x8206 (16 B) */
        if (cs != NULL && size >= 13U) {
            cs->ae_metering_mode = buf[0x0CU];
            QcomCamAeMeterMode mm = QCOM_CAM_AE_METER_CENTER;
            if (cs->ae_metering_mode == 2U) mm = QCOM_CAM_AE_METER_EQUAL;
            else if (cs->ae_metering_mode == 4U) mm = QCOM_CAM_AE_METER_SPOT;
            if (ctrl->ops.set_ae_metering != NULL) {
                (void)ctrl->ops.set_ae_metering(ctrl->ops.ctx, st, mm);
            }
        }
        break;
    case FUXI_CISP_CMD_AE_MATRIX_META_SET: /* 0x820b (16 B: +0x08 u32 ch, +0x0c u32 enable) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->ae_matrix_meta_en = (rd_u32(buf, 0x0CU) != 0U) ? 1U : 0U;
        }
        break;
    /* AE maximum integration time in us (MaxIntegrationTime, H16ISP 0x24ebba97c and 0x24ec3c70c). CMCapture multiplies the
     * answer by AEMaxGain (0x1b0774f54) and takes the telephoto in a movie session only while its exposure is below 70
     * percent of that product (0x1b0551328). */
    case FUXI_CISP_CMD_AE_MAX_INTEGRATION_SET: /* 0x020e (16 B) */
        if (cs != NULL && size >= 16U) cs->ae_max_integ_us = rd_u32(buf, 0x0CU);
        break;
    case FUXI_CISP_CMD_AE_MAX_INTEGRATION_GET: /* 0x020d (16 B) */
        if (cs != NULL && size >= 16U) wr_u32(buf, 0x0CU, ctrl_max_integration_us(cs));
        break;
    case FUXI_CISP_CMD_AE_MAX_GAIN: /* 0x020c (16 B) */
        if (cs != NULL && size >= 16U) {
            cs->ae_max_gain_q8 = rd_u32(buf, 0x0CU);
            if (ctrl->ops.set_ae_max_gain != NULL) {
                (void)ctrl->ops.set_ae_max_gain(ctrl->ops.ctx, st, cs->ae_max_gain_q8);
            }
        }
        break;
    case FUXI_CISP_CMD_AE_LIMIT_RANGE_LO: /* 0x0235 */
        if (cs != NULL && size >= 14U) cs->ae_range_lo = rd_u16(buf, 0x0CU);
        break;
    case FUXI_CISP_CMD_AE_LIMIT_RANGE_HI: /* 0x0237 */
        if (cs != NULL && size >= 14U) cs->ae_range_hi = rd_u16(buf, 0x0CU);
        break;

    /* ---- Auto White Balance (AWB) & Color Lock ---- */
    case FUXI_CISP_CMD_AWB_LOCK_NOW: /* 0x030f */
        if (cs != NULL) {
            cs->awb_locked = 1U;
            if (ctrl->ops.set_awb_lock != NULL) (void)ctrl->ops.set_awb_lock(ctrl->ops.ctx, st, 1);
        }
        break;
    case FUXI_CISP_CMD_AWB_UNLOCK_NOW: /* 0x0310 */
        if (cs != NULL) {
            cs->awb_locked = 0U;
            if (ctrl->ops.set_awb_lock != NULL) (void)ctrl->ops.set_awb_lock(ctrl->ops.ctx, st, 0);
            if (ctrl->ops.set_wb_auto != NULL)  (void)ctrl->ops.set_wb_auto(ctrl->ops.ctx, st, 1);
        }
        break;
    case FUXI_CISP_CMD_COLOR_LOCK_A2B: /* 0x0a2b */
        if (cs != NULL) cs->lsc_color_locked = 1U;
        break;
    case FUXI_CISP_CMD_COLOR_UNLOCK_A2C: /* 0x0a2c */
        if (cs != NULL) cs->lsc_color_locked = 0U;
        break;
    case FUXI_CISP_CMD_COLOR_LSC_LOCK_A32: /* 0x0a32 */
        if (cs != NULL && size >= 16U) cs->lsc_color_locked = (rd_u32(buf, 0x0CU) != 0U) ? 1U : 0U;
        break;
    case FUXI_CISP_CMD_LSC_IDEAL_PCT_SET: /* 0x0a4e (16 B: +0x08 u32 ch, +0x0c u16 idealPct) */
        if (size < 14U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->lsc_ideal_pct = rd_u16(buf, 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_AWB_1ST_GAIN_MANUAL: /* 0x0311 (24 B) */
        if (cs != NULL && size >= 22U) {
            const uint16_t en = rd_u16(buf, 0x0CU);
            if (en != 0U) {
                const uint32_t r  = (uint32_t)rd_u16(buf, 0x0EU);
                const uint32_t gr = (uint32_t)rd_u16(buf, 0x10U);
                const uint32_t gb = (uint32_t)rd_u16(buf, 0x12U);
                const uint32_t b  = (uint32_t)rd_u16(buf, 0x14U);
                const uint32_t g  = ((gr + gb) > 0U) ? ((gr + gb) >> 1) : 4096U;
                if (ctrl->ops.set_manual_awb != NULL) {
                    (void)ctrl->ops.set_manual_awb(ctrl->ops.ctx, st, r, g, b);
                }
            } else if (ctrl->ops.set_wb_auto != NULL) {
                (void)ctrl->ops.set_wb_auto(ctrl->ops.ctx, st, 1);
            }
        }
        break;
    case FUXI_CISP_CMD_AWB_MANUAL_GAIN: /* 0x0312 (28 B) */
        if (cs != NULL && size >= 28U) {
            const uint32_t r   = rd_u32(buf, 0x0CU);
            const uint32_t g   = rd_u32(buf, 0x10U);
            const uint32_t b   = rd_u32(buf, 0x14U);
            cs->manual_awb_tag = rd_u32(buf, 0x18U);
            if (ctrl->ops.set_manual_awb != NULL) {
                (void)ctrl->ops.set_manual_awb(ctrl->ops.ctx, st, r, g, b);
            }
        }
        break;
    case FUXI_CISP_CMD_CH_MANUAL_AWB_GAINS: /* 0x0158 (20 B) */
    case FUXI_CISP_CMD_CH_FLASH_AUX_AWB_GAINS: /* 0x0159 (20 B) */
        if (cs != NULL && size >= 20U) {
            const uint32_t p0 = rd_u32(buf, 0x0CU);
            const uint32_t p1 = rd_u32(buf, 0x10U);
            if (opcode == FUXI_CISP_CMD_CH_MANUAL_AWB_GAINS && p0 > 0U && p1 > 0U &&
                ctrl->ops.set_manual_awb != NULL) {
                (void)ctrl->ops.set_manual_awb(ctrl->ops.ctx, st, p0, 4096U, p1);
            }
        }
        break;
    case FUXI_CISP_CMD_COLOR_CAL_BIAS_HI: /* 0x0805 */
        if (cs != NULL && size >= 16U) {
            cs->color_bias[0] = rd_u16(buf, 0x0CU);
            cs->color_bias[1] = rd_u16(buf, 0x0EU);
        }
        break;
    case FUXI_CISP_CMD_ABS_COLOR_CAL_0807_GET: /* 0x0807 (24 B = 0x18 GET: twin of 0x0808) */
    case FUXI_CISP_CMD_ABS_COLOR_CAL_GET:      /* 0x0808 (24 B = 0x18 GET: CopyAbsoluteColorCalibrations) */
    case FUXI_CISP_CMD_ABS_COLOR_CAL_0817_GET: /* 0x0817 (24 B = 0x18 GET: twin of 0x0808) */
        if (size < 0x18U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            ctrl_fill_abs_color_cal(ctrl, ch, buf);
        }
        break;
    case FUXI_CISP_CMD_CAL_FLOAT_INFO_GET: /* 0x051d (120 B = 0x78 GET: +0x0c ver=1|2, +0x10 valid) */
        if (size < 0x78U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP 0x24ec86fdc: valid=0 returns -0x31ef (NotSupported).
             * No verified calibration table/units exist for these 14 (v1) / 24 (v2) floats,
             * so report valid=0 cleanly rather than fabricating floats. */
            memset(buf + 0x0CU, 0, 0x78U - 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_APS_STARTUP_CAL_STATS_GET: /* 0x07a6 (88 B = 0x58 GET: CopyAPSOffsetEstimatorInfo) */
        if (size < 0x58U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP 0x24ec384bc: +0x0e != 1 returns -0x31ef (NotSupported).
             * Xiaomi 13 has no Apple APS startup offset estimator stats; keep +0x0e = 0. */
            memset(buf + 0x0CU, 0, 0x58U - 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_AF_MIN_OBJECT_DIST_GET: /* 0x07ae (20 B = 0x14 GET: GetAFMinimumObjectDistance) */
        if (size < 0x14U || ch >= ctrl->num_channels) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP H16ISP GetAFMinimumObjectDistance (0x24eb9a240..0x24eb9a330, 0x24eba1060..0x24eba10dc):
             * 20 B GET (+0x08 u32 ch) returning sCIspChLCAFMOD {int32 down_q24_8, int32 up_q24_8} in cm
             * at +0x0c (MinimumFocusDistanceFacingDown) and +0x10 (MinimumFocusDistanceFacingUp),
             * converted via scvtf * (1/256.0f = 0x3b800000). Gated by has_focus_actuator at 0x24eb99174. */
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            const int32_t mod_q8 = fuxi_h16_channel_to_sensor(ch, &sid, NULL)
                                       ? kSensorMinFocusDistCmQ8[sid]
                                       : 0;
            wr_i32(buf, 0x0CU, mod_q8);
            wr_i32(buf, 0x10U, mod_q8);
        }
        break;
    case FUXI_CISP_CMD_CH_SCALE_080F_GET: /* 0x080f (16 B = 0x10 GET: +0x0c u16 UQ6.10, +0x0e u16) */
        if (size < 0x10U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP 0x24ec29a04 converts +0x0c via ucvtf(..., #0xa) -> float (1.0 = 0x0400). */
            wr_u16(buf, 0x0CU, (uint16_t)FUXI_H16_UQ10_UNITY);
            wr_u16(buf, 0x0EU, 0U);
        }
        break;
    case FUXI_CISP_CMD_APS_MODE_SET: /* 0x0784 (16 B = 0x10 SET: SetAPSMode, +0x0c u32 < 9) */
        if (size < 0x10U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            const uint32_t mode = rd_u32(buf, 0x0CU);
            if (mode > FUXI_H16_APS_MODE_MAX) {
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
            } else if (cs != NULL) {
                cs->aps_mode = mode;
            }
        }
        break;
    case FUXI_CISP_CMD_APS_MODE_GET: /* 0x0785 (16 B = 0x10 GET: GetAPSMode, +0x0c u32 < 9) */
        if (size < 0x10U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u32(buf, 0x0CU, (cs != NULL) ? cs->aps_mode : 0U);
        }
        break;
    case FUXI_CISP_CMD_CH_FOCUS_STATE_0703_GET: /* 0x0703 (16 B = 0x10 GET: +0x0c u8) */
    case FUXI_CISP_CMD_CH_PARAM_0709_GET:       /* 0x0709 (16 B = 0x10 GET: +0x0c u16) */
    case FUXI_CISP_CMD_CH_PARAM_0792_GET:       /* 0x0792 (16 B = 0x10 GET: +0x0c u32) */
    case FUXI_CISP_CMD_AWB_SCHEME_GET:          /* 0x8306 (16 B = 0x10 GET: GetAWBScheme, +0x0c u8) */
        if (size < 0x10U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            memset(buf + 0x0CU, 0, 4U);
        }
        break;
    case FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET: /* 0x831b (92 B = 0x5c GET: 2x Q12 3x3 CCM calibration) */
        if (size < 0x5CU) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            int16_t ccm_a[9];
            int16_t ccm_b[9];
            uint32_t id0 = 0U;
            uint32_t id1 = 0U;
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            if (fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
                qcom_cam_isp_interp_ccm_q12(sid, 5000U, ccm_a);
                qcom_cam_isp_interp_ccm_q12(sid, 3000U, ccm_b);
                id0 = 5000U;
                id1 = 3000U;
            } else {
                for (uint32_t k = 0U; k < 9U; ++k) {
                    const int16_t diag = ((k % 4U) == 0U) ? (int16_t)FUXI_H16_Q12_UNITY : (int16_t)0;
                    ccm_a[k] = diag;
                    ccm_b[k] = diag;
                }
            }
            wr_u32(buf, 0x0CU, id0);
            wr_u32(buf, 0x10U, id1);
            for (uint32_t k = 0U; k < 9U; ++k) {
                wr_i32(buf, 0x14U + (size_t)k * 4U, (int32_t)ccm_a[k]);
                wr_i32(buf, 0x38U + (size_t)k * 4U, (int32_t)ccm_b[k]);
            }
        }
        break;

    /* ---- OIS / Sphere Control ---- */
    case FUXI_CISP_CMD_SPHERE_MODE_SET: /* 0x0743 (16 B) */
        if (cs != NULL && size >= 16U) {
            const uint32_t smode = rd_u32(buf, 0x0CU);
            cs->sphere_mode = smode;
            cs->ois_mode    = fuxi_h16_sphere_mode_to_ois(smode);
            if (smode == FUXI_H16_SPHERE_VIDEO || smode == FUXI_H16_SPHERE_VIDEO_HIGH_RANGE) {
                cs->capture_path = (uint8_t)FUXI_H16_PATH_VIDEO;
            } else if (smode == FUXI_H16_SPHERE_STILL_PREVIEW) {
                cs->capture_path = (uint8_t)FUXI_H16_PATH_PREVIEW;
            }
            if (ctrl->ops.set_ois_mode != NULL) {
                (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, cs->ois_mode);
            }
        }
        break;
    case FUXI_CISP_CMD_OIS_ACTUATOR_SET: /* 0x074a (16 B) */
        if (cs != NULL && size >= 16U) {
            cs->ois_actuator[0] = rd_i16(buf, 0x0CU);
            cs->ois_actuator[1] = rd_i16(buf, 0x0EU);
            if (cs->ois_actuator[0] == 0 && cs->ois_actuator[1] == 0 &&
                cs->sphere_mode == FUXI_H16_SPHERE_INACTIVE &&
                ctrl->ops.set_ois_mode != NULL) {
                cs->ois_mode = QCOM_CAM_OIS_MODE_OFF;
                (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, QCOM_CAM_OIS_MODE_OFF);
            }
        }
        break;
    case FUXI_CISP_CMD_OIS_POSITION_SET: /* 0x0740 (20 B) */
        if (cs != NULL && size >= 20U) {
            cs->ois_pos[0] = rd_i32(buf, 0x0CU);
            cs->ois_pos[1] = rd_i32(buf, 0x10U);
            if (cs->ois_pos[0] == 0 && cs->ois_pos[1] == 0 &&
                ctrl->ops.set_ois_mode != NULL) {
                cs->ois_mode = QCOM_CAM_OIS_MODE_CENTER;
                (void)ctrl->ops.set_ois_mode(ctrl->ops.ctx, st, QCOM_CAM_OIS_MODE_CENTER);
            }
        }
        break;
    case FUXI_CISP_CMD_CH_OIS_EXTENDED_STROKE: /* 0x0137 (16 B) */
        if (cs != NULL && size >= 13U) {
            cs->ois_extended_stroke = buf[0x0CU] ? 1U : 0U;
        }
        break;
    case FUXI_CISP_CMD_DEVICE_IMPACTS: /* 0x07b3 (232 B: +0x08 u8 count, +0x0c count * 20 B records) */
        if (size < 12U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            const uint32_t count = (uint32_t)buf[0x08U];
            if (0x0CU + count * 20U > size) {
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
            }
        }
        break;

    /* ---- Flash / Strobe / Torch Control ---- */
    case FUXI_CISP_CMD_TORCH_OFF: /* 0x0602 (12 B) */
        if (cs != NULL) {
            cs->torch_level_milli  = 0U;
            cs->torch_cool_current = 0U;
            cs->torch_warm_current = 0U;
            cs->torch_off_ts       = ctrl_now_cont(ctrl);
        }
        ctrl->strobe_state = 0U;
        if (ctrl->ops.set_torch_cct != NULL) {
            (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, 0U, 500U);
        }
        if (ctrl->ops.notify_strobe_prop != NULL) {
            ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, 0);
        }
        break;
    case FUXI_CISP_CMD_TORCH_LEVEL: /* 0x0603 (16 B, 0..1000 milli scalar) */
        if (cs != NULL && size >= 16U) {
            uint32_t lvl = rd_u32(buf, 0x0CU);
            if (lvl > 1000U) lvl = 1000U;
            cs->torch_level_milli = lvl;
            ctrl_sync_torch_currents(cs);
            if (lvl > 0U) {
                cs->torch_on_ts    = ctrl_now_cont(ctrl);
                ctrl->strobe_state = 1U;
            } else {
                cs->torch_off_ts   = ctrl_now_cont(ctrl);
                ctrl->strobe_state = 0U;
            }
            if (ctrl->ops.set_torch_cct != NULL) {
                (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, lvl, cs->torch_warm_permille);
            }
            if (ctrl->ops.notify_strobe_prop != NULL) {
                ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, (lvl > 0U) ? 1 : 0);
            }
        }
        break;
    case FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE: /* 0x0612 (16 B: +0x0c = 4 x uint8_t LED currents 0..255) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            const uint32_t cool = (uint32_t)buf[0x0CU] + (uint32_t)buf[0x0DU];
            const uint32_t warm = (uint32_t)buf[0x0EU] + (uint32_t)buf[0x0FU];
            const uint32_t sum  = cool + warm;
            uint32_t lvl = 0U;
            if (sum > 0U) {
                lvl = (sum * 1000U + 255U) / 510U;
                if (lvl > 1000U) lvl = 1000U;
                cs->torch_warm_permille = (warm * 1000U + sum / 2U) / sum;
                cs->torch_on_ts         = ctrl_now_cont(ctrl);
                ctrl->strobe_state      = 1U;
            } else {
                cs->torch_off_ts        = ctrl_now_cont(ctrl);
                ctrl->strobe_state      = 0U;
            }
            cs->torch_cool_current = (uint16_t)cool;
            cs->torch_warm_current = (uint16_t)warm;
            cs->torch_level_milli  = lvl;
            if (ctrl->ops.set_torch_cct != NULL) {
                (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, lvl, cs->torch_warm_permille);
            }
            if (ctrl->ops.notify_strobe_prop != NULL) {
                ctrl->ops.notify_strobe_prop(ctrl->ops.ctx, (lvl > 0U) ? 1 : 0);
            }
        }
        break;
    case FUXI_CISP_CMD_TORCH_COLOR_SET: /* 0x0606 (16 B) */
        if (cs != NULL && size >= 14U) {
            uint32_t warm = (uint32_t)rd_u16(buf, 0x0CU);
            if (warm <= 100U) warm *= 10U;
            if (warm > 1000U) warm = 1000U;
            cs->torch_warm_permille = warm;
            ctrl_sync_torch_currents(cs);
            if (cs->torch_level_milli > 0U && ctrl->ops.set_torch_cct != NULL) {
                (void)ctrl->ops.set_torch_cct(ctrl->ops.ctx, cs->torch_level_milli, warm);
            }
        }
        break;
    case FUXI_CISP_CMD_TORCH_CURRENTS_GET: /* 0x0607 (16 B: reply +0x0c u16 cool, +0x0e u16 warm) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u16(buf, 0x0CU, (cs != NULL) ? cs->torch_cool_current : 0U);
            wr_u16(buf, 0x0EU, (cs != NULL) ? cs->torch_warm_current : 0U);
        }
        break;
    case FUXI_CISP_CMD_STROBE_STATE_GET: /* 0x062a (24 B) */
        if (cs != NULL && size >= 14U) {
            buf[0x0CU] = cs->strobe_flags[0];
            buf[0x0DU] = cs->strobe_flags[1];
        }
        break;
    case FUXI_CISP_CMD_STROBE_STATE_SET: /* 0x0629 (24 B) */
        if (cs != NULL && size >= 14U) {
            cs->strobe_flags[0] = buf[0x0CU];
            cs->strobe_flags[1] = buf[0x0DU];
            cs->strobe_armed    = (buf[0x0CU] != 0U || buf[0x0DU] != 0U) ? 1U : 0U;
            if (ctrl->ops.set_flash_mode != NULL) {
                (void)ctrl->ops.set_flash_mode(ctrl->ops.ctx, st,
                                               cs->strobe_armed ? FUXI_H16_FLASH_ON : FUXI_H16_FLASH_OFF);
            }
        }
        break;
    case FUXI_CISP_CMD_FLASH_PREFLASH_CONFIG: /* 0x0234 (24 B) */
        if (cs != NULL && size >= 16U) {
            const uint16_t fflags = rd_u16(buf, 0x0CU);
            cs->flash_armed = (fflags != 0U) ? 1U : 0U;
            if (fflags != 0U) {
                cs->preflash_on_ts = ctrl_now_cont(ctrl);
                if (ctrl->ops.set_flash_mode != NULL) {
                    (void)ctrl->ops.set_flash_mode(ctrl->ops.ctx, st, FUXI_H16_FLASH_ON);
                }
                cs->preflash_off_ts = ctrl_now_cont(ctrl);
            }
        }
        break;
    case FUXI_CISP_CMD_FLASH_AE_METERING: /* 0x024a (100 B) */
        if (cs != NULL) {
            cs->flash_armed = 1U;
        }
        break;

    /* ---- Frame Rate, Crop, Zoom, OutputConfig & Still Capture ---- */
    case FUXI_CISP_CMD_SET_MAX_FRAMERATE: /* 0x0208 (16 B, Q24.8 FPS) */
        if (cs != NULL && size >= 16U) {
            const uint32_t fps_q8 = rd_u32(buf, 0x0CU);
            cs->max_fps_q8 = fps_q8 ? fps_q8 : (30U << 8);
            const uint32_t fps = (cs->max_fps_q8 + 128U) >> 8;
            if (fps >= 60U) {
                cs->capture_path = (uint8_t)FUXI_H16_PATH_VIDEO;
            }
            const QcomCamSensorId phys = (QcomCamSensorId)st;
            const QcomCamSensorModeDesc *cur = qcom_cam_sensor_mode_desc(phys, cs->base_mode);
            /* Preserve the 0x0107-selected sensor mode (e.g. 4:3 Photo STILL_4_3_30) whenever it
             * already supports the requested FPS; only switch when fps exceeds cur->max_fps! */
            if (cur == NULL || fps > cur->max_fps) {
                const QcomCamModeId mode = fuxi_h16_select_mode_for_fps(
                    phys, fps, (cs->capture_path == (uint8_t)FUXI_H16_PATH_STILL) ? 1 : 0,
                    cs->out_w, cs->out_h);
                cs->base_mode = mode;
                if (!(ch == FUXI_H16_CH_REAR_WIDE && cs->zoom_q8 >= FUXI_H16_ZOOM_2X_ISZ_Q8 && fps <= 30U)) {
                    if (cs->active_mode != mode) {
                        if (ctrl_reconfigure_stream_mode(ctrl, ch, st, mode) == 0) {
                            cs->active_mode = mode;
                        }
                    }
                }
            }
            ctrl_apply_capture_path_tuning(ctrl, ch);
        }
        break;
    case FUXI_CISP_CMD_GET_MAX_FRAMERATE: /* 0x0209 */
        if (cs != NULL && size >= 16U) wr_u32(buf, 0x0CU, cs->max_fps_q8);
        break;
    case FUXI_CISP_CMD_SET_MIN_FRAMERATE: /* 0x020a (16 B, Q24.8 FPS) */
        if (cs != NULL && size >= 16U) cs->min_fps_q8 = rd_u32(buf, 0x0CU);
        break;
    case FUXI_CISP_CMD_GET_MIN_FRAMERATE: /* 0x020b */
        if (cs != NULL && size >= 16U) wr_u32(buf, 0x0CU, cs->min_fps_q8);
        break;
    case FUXI_CISP_CMD_CH_CROP_SET: /* 0x0801 (28 B) */
        if (cs != NULL && size >= 28U) {
            cs->crop[0] = (uint16_t)rd_u32(buf, 0x0CU);
            cs->crop[1] = (uint16_t)rd_u32(buf, 0x10U);
            cs->crop[2] = (uint16_t)rd_u32(buf, 0x14U);
            cs->crop[3] = (uint16_t)rd_u32(buf, 0x18U);
        }
        break;
    case FUXI_CISP_CMD_ZOOM_FACTOR_SET: /* 0x0810 (16 B, Q8 zoom) */
        if (cs != NULL && size >= 14U) {
            uint16_t z = rd_u16(buf, 0x0CU);
            if (z < FUXI_H16_ZOOM_1X_Q8) z = (uint16_t)FUXI_H16_ZOOM_1X_Q8;
            if (ch == FUXI_H16_CH_REAR_WIDE) {
                ctrl_apply_wide_zoom(ctrl, z);
            } else {
                cs->zoom_q8 = z;
            }
        }
        break;
    case FUXI_CISP_CMD_CH_SCALE_0814: /* 0x0814 (16 B, Q6.10 scale = 1.0) */
        if (size >= 0x0EU) {
            wr_u16(buf, 0x0CU, 0x0400U);
        }
        break;
    case FUXI_CISP_CMD_CH_BUFFER_LIMIT_0D02: /* 0x0d02 (28 B, stream buffer limit = 10) */
        if (size >= 0x14U) {
            wr_u32(buf, 0x10U, 10U);
        }
        break;
    case FUXI_CISP_CMD_AMBIENT_VIEWING_LEVEL_GET: /* 0x200b (16 B, GradedAmbientViewingLevel = 0.0f) */
        if (size >= 0x10U) {
            wr_u32(buf, 0x0CU, 0U);
        }
        break;
    case FUXI_CISP_CMD_PREPOST_LTM_CFG_SET: /* 0x200e (20 B: PrePostLTMThumbnail config) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_PREPOST_LTM_MAX_DIMS_GET: /* 0x200f (16 B: +0x0c u16 max_w, +0x0e u16 max_h) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u16(buf, 0x0CU, (uint16_t)FUXI_H16_THUMB_MAX_W);
            wr_u16(buf, 0x0EU, (uint16_t)FUXI_H16_THUMB_MAX_H);
        }
        break;
    case FUXI_CISP_CMD_WSEG_THUMB_CFG_SET: /* 0x2010 (24 B: WSegThumbnail config) */
        if (size < 24U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_WSEG_THUMB_MAX_DIMS_GET: /* 0x2011 (16 B: +0x0c u16 max_w, +0x0e u16 max_h) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u16(buf, 0x0CU, (uint16_t)FUXI_H16_THUMB_MAX_W);
            wr_u16(buf, 0x0EU, (uint16_t)FUXI_H16_THUMB_MAX_H);
        }
        break;
    case FUXI_CISP_CMD_GDC_CALIBRATION_GET: /* 0x7002 (0x1118 = 4,376 B GDC + calibrated view matrix) */
        if (size >= 0x918U) {
            const uint32_t gdc_ch = (uint32_t)rd_u16(buf, 0x08U);
            uint64_t valid_rad = FUXI_H16_GDC_VALID_RAD_REAR_F64;
            uint32_t cx_f32    = FUXI_H16_GDC_CX_REAR_F32;
            uint32_t cy_f32    = FUXI_H16_GDC_CY_REAR_F32;
            if (gdc_ch == FUXI_H16_CH_FRONT) {
                valid_rad = FUXI_H16_GDC_VALID_RAD_FRONT_F64;
                cx_f32    = FUXI_H16_GDC_CXY_FRONT_F32;
                cy_f32    = FUXI_H16_GDC_CXY_FRONT_F32;
            }
            memset(buf + 0x10U, 0, (size_t)(size - 0x10U));
            wr_u32(buf, 0x10U, FUXI_H16_GDC_VERSION_TAG);
            wr_u64(buf, 0x1CU, valid_rad);
            wr_u32(buf, 0x890U, cx_f32);
            wr_u32(buf, 0x894U, cy_f32);
            ctrl_write_pose(ctrl, gdc_ch, buf, 0x8B8U);
        } else {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_CAMERA_VIEW_MATRIX_GET: /* 0x7005 (0x70 = 112 B, row-major 3x4 f64) */
        if (size >= 0x70U) {
            memset(buf + 0x10U, 0, (size_t)(size - 0x10U));
            ctrl_write_pose(ctrl, ch, buf, 0x10U);
        } else {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_OUTPUT_CONFIG_SET: /* 0x0b01 (56 B) */
        if (cs != NULL && size >= 48U) {
            const uint32_t ow = rd_u32(buf, 0x0CU);
            const uint32_t oh = rd_u32(buf, 0x10U);
            const uint32_t aw = rd_u32(buf, 0x28U);
            const uint32_t ah = rd_u32(buf, 0x2CU);
            cs->out_w   = aw ? aw : ow;
            cs->out_h   = ah ? ah : oh;
            cs->out_ycc = rd_u32(buf, 0x14U);
            cs->out_fmt = rd_u32(buf, 0x18U);
            ctrl_apply_capture_path_tuning(ctrl, ch);
        }
        break;
    case FUXI_CISP_CMD_STILL_RAW_POOL_ACTIVATE:  /* 0x0b07 */
    case FUXI_CISP_CMD_STILL_META_POOL_ACTIVATE: /* 0x0b0a */
    case FUXI_CISP_CMD_STILL_POOL_ACTIVATE:      /* 0x0b0b */
        if (cs != NULL) cs->still_pools_active = 1U;
        break;
    case FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT: /* 0x0b15 (84 B = 0x54 GET: ISP_GetGDCBesOutputValidRect) */
        if (size < 0x54U || ch >= ctrl->num_channels) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP H16ISP ISP_GetGDCBesOutputValidRect / sCIspCmdChBESOutputValidRect
             * (0x24eba8168..0x24eba82e8; callers GetGDCMaxStrength 0x24eba8124 and
             * CopyGeometricDistortionCorrectedRects 0x24ec84380 / 0x24ec84524):
             * 84 B (0x54) GET: +0x08 u32 ch, +0x0c/+0x10 sensor_w/h, +0x38/+0x3c out_w/h,
             * +0x40 f32 zoomFactor -> output sCIspRect at +0x44..+0x53:
             *   +0x44 int32 x = 0, +0x48 int32 y = 0 (scvtf at 0x24ec84474..0x24ec84478),
             *   +0x4c uint32 w, +0x50 uint32 h (ucvtf at 0x24ec84480..0x24ec84484).
             * Identity GDC valid rect equals full output dims (fallback: sensor_w/h, then
             * channel active output/config dims) so CGRectIsEmpty == false and
             * baseZoomFactorAfterGDC == 1.0f. */
            uint32_t rect_w = rd_u32(buf, 0x38U);
            uint32_t rect_h = rd_u32(buf, 0x3CU);
            if (rect_w == 0U) {
                rect_w = rd_u32(buf, 0x0CU);
            }
            if (rect_h == 0U) {
                rect_h = rd_u32(buf, 0x10U);
            }
            if ((rect_w == 0U || rect_h == 0U) && cs != NULL) {
                if (rect_w == 0U) rect_w = cs->out_w;
                if (rect_h == 0U) rect_h = cs->out_h;
                if (rect_w == 0U || rect_h == 0U) {
                    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                    if (fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
                        uint32_t cnt = 0U;
                        const FuxiH16V57CfgSpec *tbl = v57_cfg_table(sid, &cnt);
                        if (tbl != NULL && cnt > 0U) {
                            const uint32_t idx = (cs->selected_cfg < cnt) ? cs->selected_cfg : 0U;
                            if (rect_w == 0U) rect_w = (uint32_t)tbl[idx].width;
                            if (rect_h == 0U) rect_h = (uint32_t)tbl[idx].height;
                        } else {
                            if (rect_w == 0U) rect_w = (uint32_t)kV57SensorDimW[sid];
                            if (rect_h == 0U) rect_h = (uint32_t)kV57SensorDimH[sid];
                        }
                    }
                }
            }
            wr_i32(buf, 0x44U, 0);
            wr_i32(buf, 0x48U, 0);
            wr_u32(buf, 0x4CU, rect_w);
            wr_u32(buf, 0x50U, rect_h);
        }
        break;
    case FUXI_CISP_CMD_GDC_MAX_STRENGTH_GET: /* 0x0a46 (84 B = 0x54 GET: GetGDCMaxStrength) */
        if (size < 0x54U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            /* V57AP H16ISP GetGDCMaxStrength (0x24eba8048..0x24eba8164; CopyVideoOutputConfigurations
             * 0x24eba34fc / 0x24eba4444 -> SinglePassMaxGeometricDistortionCorrectionStrength):
             * 84 B (0x54) GET; caller leaves +0x08 = 0 and populates +0x40..+0x4f via 0x0b15.
             * Return 0.0f (0x00000000U) matching identity/zero-distortion 0x7002 GDC calibration. */
            wr_u32(buf, 0x50U, 0x00000000U);
        }
        break;
    case FUXI_CISP_CMD_CH_CAPTURE_CONFIG: /* 0x0140 (20 B) */
        if (cs != NULL && size >= 16U) {
            const uint32_t cmode = rd_u32(buf, 0x0CU);
            if (cmode == 1U) cs->capture_path = (uint8_t)FUXI_H16_PATH_VIDEO;
            else if (cmode >= 2U) cs->capture_path = (uint8_t)FUXI_H16_PATH_STILL;
            else cs->capture_path = (uint8_t)FUXI_H16_PATH_PREVIEW;
            ctrl_apply_capture_path_tuning(ctrl, ch);
        }
        break;
    case FUXI_CISP_CMD_STILL_CAPTURE_PARAMS: /* 0x0a3f (1948 B) */
        /* +0x0c u8 record count, 0x40-byte records at +0x10 with u32 type at +0x14 (2: the frame that precedes
         * the bracket), +0x790 u32: that frame goes to the streaming outputs instead (H16ISP 0x24ec22318). */
        if (cs != NULL) {
            cs->still_params_loaded = 1U;
            /* +0x04 ToneCurve, +0x18 state of the multi-band noise reduction (H16ISP 0x24ec241b4). A bracket starts at
             * the second record when the first is the frame ahead of it or empty (0x24ec22318, 0x24ec223b0). */
            const uint32_t recs = (size >= 0x790U) ? buf[0x0CU] : 0U;
            cs->still_rec_cnt   = (uint8_t)((recs < FUXI_H16_STILL_PARAM_RECS) ? recs : FUXI_H16_STILL_PARAM_RECS);
            cs->still_rec_first = (cs->still_rec_cnt > 1U && rd_u32(buf, 0x24U) != 1U) ? 1U : 0U;
            for (uint32_t i = 0U; i < cs->still_rec_cnt; ++i) {
                const uint32_t r = 0x10U + i * 0x40U;
                cs->still_rec_tone[i] = (uint8_t)((rd_u32(buf, r + 0x04U) & QCOM_CAM_STILL_TONE_CURVE_MASK) |
                                                  ((rd_u32(buf, r + 0x18U) == 2U) ? QCOM_CAM_STILL_TONE_NR_OFF : 0U));
            }
            cs->prebracket = (size >= 0x794U && buf[0x0CU] != 0U && rd_u32(buf, 0x24U) == 2U &&
                              rd_u32(buf, 0x790U) != 1U) ? 1U : 0U;
        }
        break;
    case FUXI_CISP_CMD_STILL_FLASH_TRIGGER: /* 0x3003 (100 B) */
        if (cs != NULL && size >= 18U) {
            const uint16_t nframes = rd_u16(buf, 0x0CU);
            const uint16_t flags   = rd_u16(buf, 0x0EU);
            const uint16_t tag     = rd_u16(buf, 0x10U);
            cs->capture_path         = (uint8_t)FUXI_H16_PATH_STILL;
            cs->still_pending_frames = nframes ? nframes : 1U;
            cs->still_capture_tag    = tag;
            cs->still_use_flash      = (cs->strobe_armed || cs->flash_armed || ((flags & 1U) != 0U)) ? 1U : 0U;
            cs->bracketing_total     = 0U;
            cs->bracketing_idx       = 0U;
            ctrl_apply_capture_path_tuning(ctrl, ch);
        }
        break;
    case FUXI_CISP_CMD_STILL_BRACKET_TRIGGER:     /* 0x023d (312 B) */
    case FUXI_CISP_CMD_STILL_BRACKET_TRIGGER_EXT: /* 0x024d (312 B) */
        if (cs != NULL && size >= 14U) {
            const uint16_t nframes = rd_u16(buf, 0x0CU);
            const uint16_t cnt     = nframes ? nframes : 1U;
            cs->capture_path         = (uint8_t)FUXI_H16_PATH_STILL;
            cs->still_pending_frames = cnt;
            cs->still_use_flash      = (cs->strobe_armed || cs->flash_armed) ? 1U : 0U;
            cs->bracketing_total     = (cnt > 255U) ? 255U : (uint8_t)cnt;
            cs->bracketing_idx       = 0U;
            ctrl_apply_capture_path_tuning(ctrl, ch);
        }
        break;
    case FUXI_CISP_CMD_GROUP_STILL_UNIFIED: /* 0x025d: +0x0c u16 channel records, +0x0e u16 frames in each */
        if (size >= FUXI_H16_STILL_CH_REC_OFF) {
            const uint32_t nch    = rd_u16(buf, 0x0CU);
            const uint32_t frames = rd_u16(buf, 0x0EU);
            for (uint32_t i = 0U; i < nch && i < 3U; i++) {
                const size_t off = FUXI_H16_STILL_CH_REC_OFF + (size_t)i * FUXI_H16_STILL_CH_REC_BYTES;
                if (off + FUXI_H16_STILL_CH_REC_BYTES > size || frames > QCOM_CAM_STILL_FRAMES) break;
                const uint32_t rec_ch = rd_u32(buf, (uint32_t)off) & 0xFFFFU;
                if (rec_ch < FUXI_H16_MAX_CHANNELS) ctrl_begin_stills(ctrl, rec_ch, buf + off + 4U, frames);
            }
        }
        break;
    case FUXI_CISP_CMD_GROUP_STILL_BRACKET: /* 0x021c */
    case FUXI_CISP_CMD_GROUP_STILL:         /* 0x012a */
        if (size >= 0x10U) {
            const uint32_t frames = rd_u16(buf, opcode == FUXI_CISP_CMD_GROUP_STILL ? 0x0EU : 0x0CU);
            const uint32_t pri    = raw_w0 & 0xFFFFU;
            const uint32_t mask   = ((raw_w0 >> 16) & 0x7FFFU) | (pri < FUXI_H16_MAX_CHANNELS ? (1U << pri) : 0U);
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; c++) {
                if ((mask & (1U << c)) != 0U) ctrl_begin_stills(ctrl, c, NULL, frames);
            }
        }
        break;
    case FUXI_CISP_CMD_MULTICAM_SESSION_CREATE: /* 0x3400 (76 B) */
        if (size >= sizeof(FuxiH16CispMultiCamCreate)) {
            FuxiH16CispMultiCamCreate mc;
            memcpy(&mc, buf, sizeof(mc));
            ctrl->multicam_active     = 1U;
            ctrl->multicam_union_mask = mc.union_mask;
            ctrl->multicam_num_groups = mc.num_groups;
            for (uint32_t g = 0U; g < 3U; ++g) {
                ctrl->multicam_group_masks[g] = mc.groups[g].mask;
            }
        }
        break;
    case FUXI_CISP_CMD_CH_META_SECTION_SET: /* 0x0126 (20 B: +0x0c u16 sec, +0x0e u16 en -> +0x10 u32 meta_buf_size) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            const uint16_t sec = rd_u16(buf, 0x0CU);
            const uint16_t en  = rd_u16(buf, 0x0EU);
            if (sec < 32U) {
                const uint32_t bit = (1U << sec);
                if (en != 0U) cs->meta_section_mask |= bit;
                else          cs->meta_section_mask &= ~bit;
            }
            /* Verified verbatim in V57AP H16ISP.mediacapture (0x24ebb5884..0x24ebb5920):
             *   ldr w8, [sp, #0x1c] (+0x10 of 0x0126 reply)
             *   str w8, [ch_entry, #0x88] (overwrites cached 0x010d +0x68 META/STILLMETA byte size!).
             * Returning meta_section_mask (e.g. 0x41280000) caused STILLMETA to allocate
             * 68,321,281x8 (1.093 GiB each x 18 = 19.6 GiB) IOSurfaces and Jetsam-OOM cameracaptured! */
            wr_u32(buf, 0x10U, FUXI_H16_META_BUF_SIZE);
        }
        break;
    case FUXI_CISP_CMD_CH_ENABLE_SBS: /* 0x013b (16 B: +0x08 u32 ch, +0x0c u8 enable) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->sbs_enabled = (buf[0x0CU] != 0U) ? 1U : 0U;
        }
        break;
    case FUXI_CISP_CMD_CH_STREAM_PREPARE_0157: /* 0x0157 (16 B: +0x08 u32 ch, +0x0c u32 arg) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->stream_prep_0157 = rd_u32(buf, 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_CH_PFL_STATE_SAVE: /* 0x0165 (PFLEstimatorState save) */
    case FUXI_CISP_CMD_CH_PFL_STATE_LOAD: /* 0x0166 (PFLEstimatorState load) */
        if (size < 12U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->pfl_saved = 1U;
        }
        break;
    case FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B: /* 0x0a3b (32 B: +0x08 u16 ch, +0x0c u32 tag) */
        if (size < 32U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    /* ---- Output colour space (16 B: +0x08 u32 ch, +0x0c value) ---- */
    case FUXI_CISP_CMD_COLOR_PRIMARIES_SET: /* 0x831d */
        if (cs != NULL && size >= 13U) cs->primaries = buf[0x0CU];
        break;
    case FUXI_CISP_CMD_TRANSFER_FUNCTION_SET: /* 0x200a */
        if (cs != NULL && size >= 16U) cs->transfer = rd_u32(buf, 0x0CU);
        break;
    case FUXI_CISP_CMD_CH_PARAM_2004: /* 0x2004 */
        if (cs != NULL && size >= 14U) cs->param_2004 = rd_u16(buf, 0x0CU);
        break;
    case FUXI_CISP_CMD_BT2020_OUTPUTS_SET: /* 0x0a48 */
        if (cs != NULL && size >= 13U) cs->bt2020_outputs = (buf[0x0CU] != 0U) ? 1U : 0U;
        break;
    case FUXI_CISP_CMD_CH_CFG_010E: /* 0x010e (16 B: SetCameraConfig sub-cmd) */
    case FUXI_CISP_CMD_CH_CFG_0167: /* 0x0167 (16 B: channel config param) */
    case FUXI_CISP_CMD_FD_COORD_SPACE_SET: /* 0x0903 (16 B: FD metadata coordinate space) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_CH_CFG_010F: /* 0x010f (12 B: SetCameraConfig commit) */
        if (size < 12U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_FD_PARAMS_0900: /* 0x0900 (28 B: FD metadata params) */
        if (size < 28U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_FD_PARAMS_0901: /* 0x0901 (20 B: FD metadata params) */
    case FUXI_CISP_CMD_CH_META_CFG_8102: /* 0x8102 (20 B: channel metadata cfg) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_CH_PARAM_1005: /* 0x1005 (20 B: +0x08 u32 ch, +0x0c u32 p0, +0x10 u32 p1) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->param_1005[0] = rd_u32(buf, 0x0CU);
            cs->param_1005[1] = rd_u32(buf, 0x10U);
        }
        break;
    case FUXI_CISP_CMD_CH_FRAME_SKIP_RATIO:
        /* iOS runs the cameras it does not show at a fraction of the frame rate (CMCapture FrameSkippingEnabled). With
         * three rear cameras the IPE depends on it: a full frame takes about 11 ms of the 33 ms. */
        if (cs != NULL && size >= 16U && ctrl->tele_enabled != 0U) {
            cs->frame_skip = rd_u32(buf, 0x0CU);
            ctrl_apply_frame_skip(ctrl, ch, st);
        }
        break;
    case FUXI_CISP_CMD_SYNC_PRIMARY_013A: /* 0x013a (16 B: +0x08 u32 primary_ch, +0x0c u32 primary_ch) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            const uint32_t pri_ch = rd_u32(buf, 0x08U) & 0xFFFFU;
            if (pri_ch < FUXI_H16_MAX_CHANNELS) {
                for (uint32_t g = 0U; g < 3U; ++g) {
                    if ((ctrl->multicam_group_masks[g] & (1U << pri_ch)) != 0U) {
                        ctrl->multicam_group_primary[g] = (uint8_t)pri_ch;
                    }
                }
            }
        }
        break;
    case FUXI_CISP_CMD_MULTICAM_GROUP_MASTER_CFG: /* 0x3406 (88 B: SetGroupMasterConfiguration) */
        if (size < 24U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            uint32_t pri_ch = (uint32_t)buf[0x0CU];
            if (pri_ch >= FUXI_H16_MAX_CHANNELS) {
                pri_ch = rd_u32(buf, 0x08U) & 0xFFFFU;
            }
            if (pri_ch < FUXI_H16_MAX_CHANNELS) {
                int matched = 0;
                for (uint32_t g = 0U; g < 3U; ++g) {
                    if ((ctrl->multicam_group_masks[g] & (1U << pri_ch)) != 0U) {
                        ctrl->multicam_group_primary[g] = (uint8_t)pri_ch;
                        ctrl_apply_group_config(ctrl, ctrl->multicam_group_masks[g], pri_ch, buf, size);
                        matched = 1;
                    }
                }
                if (!matched && ctrl->multicam_num_groups > 0U) {
                    ctrl->multicam_group_primary[0] = (uint8_t)pri_ch;
                }
            }
        }
        break;
    case FUXI_CISP_CMD_MULTICAM_POOL_CFG_3408: /* 0x3408 (20 B: +0x08 u16 grp, +0x0a u16 mask) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET: /* 0x3409 (52 B = 0x34 B: GetSharedRawBufferPoolInfo) */
        cisp_status = fuxi_h16_fill_shared_raw_pool_info(ctrl, buf, size);
        if (cisp_status != FUXI_H16_CISP_STATUS_OK) {
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY: /* 0x3401 (8 B) */
        cmd_ret = fuxi_h16_ctrl_destroy_multicam(ctrl);
        if (cmd_ret != FUXI_H16_RC_SUCCESS) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
        }
        break;
    case FUXI_CISP_CMD_DESK_VIEW_ENABLED_SET: /* 0x0a50 (16 B SET: SetDeskViewEnabled) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->desk_view_en = (buf[0x0CU] != 0U) ? 1U : 0U;
        }
        break;
    case FUXI_CISP_CMD_PRIMARY_FRAME_SKIP_SET: /* 0x016f (16 B SET: SetPrimaryFrameSkip) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->primary_frame_skip = rd_u32(buf, 0x0CU);
        }
        break;
    case FUXI_CISP_CMD_CH_RECT_SET_0815: /* 0x0815 (20 B SET: +0x08 ch|(flag<<31), +0x0c..+0x12 4x u16) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else if (cs != NULL) {
            cs->rect_0815_flag = (raw_w0 & 0x80000000U) ? 1U : 0U;
            cs->rect_0815[0]   = rd_u16(buf, 0x0CU);
            cs->rect_0815[1]   = rd_u16(buf, 0x0EU);
            cs->rect_0815[2]   = rd_u16(buf, 0x10U);
            cs->rect_0815[3]   = rd_u16(buf, 0x12U);
        }
        break;
    case FUXI_CISP_CMD_CH_CFG_0904: /* 0x0904 (44 B SET: SetCameraConfig sub-cmd) */
        if (size < 44U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        }
        break;
    case FUXI_CISP_CMD_PAIRED_QUERY_011E: /* 0x011e (16 B GET: +0x08 u32 ch -> +0x0c u32 0) */
        if (size < 16U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u32(buf, 0x0CU, 0U);
        }
        break;
    case FUXI_CISP_CMD_PAIRED_QUERY_011F: /* 0x011f (20 B GET: +0x08 u32 ch, +0x0c u32 arg -> +0x10 u32 0) */
        if (size < 20U) {
            cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            cmd_ret = FUXI_H16_RC_BAD_ARGUMENT;
        } else {
            wr_u32(buf, 0x10U, 0U);
        }
        break;
    default:
        ctrl->last_cmd_unhandled = 1U;
        cisp_status = FUXI_H16_CISP_STATUS_OK;
        break;
    }

    hdr.status = cisp_status;
    memcpy(buf, &hdr, sizeof(hdr));
    if (out_cisp_status != NULL) {
        *out_cisp_status = cisp_status;
    }

    int32_t final_rc = cmd_ret;
    if (final_rc == FUXI_H16_RC_SUCCESS) {
        if (cisp_status == FUXI_H16_CISP_STATUS_UNSUPPORTED) final_rc = FUXI_H16_RC_UNSUPPORTED;
        else if (cisp_status != FUXI_H16_CISP_STATUS_OK)     final_rc = FUXI_H16_RC_ERROR;
    }
    if (final_rc != FUXI_H16_RC_SUCCESS) {
        ctrl->cmd_fail_count++;
        fuxi_h16_record_cmd_err(ctrl, opcode, size, final_rc);
    }
    ctrl_record_opcode(ctrl, opcode, diag_ch, ctrl->last_cmd_unhandled, final_rc);
    fuxi_h16_diag_record(&ctrl->diag, opcode, diag_ch, 1U, final_rc);
    return final_rc;
}

/* When the wide camera takes over from the telephoto: satFallbackT2W=60:70:445:405|60:70:400:360 of
 * odm/etc/camera/camxoverridesettings.txt, for photo and video: nearer than 60 cm until farther than 70 cm, lux index above
 * 445 until below 405. The distance is that of the telephoto, whose lens stops at its near end on a nearer subject. */
#define H16_TELE_NEAR_CM 60U
#define H16_TELE_FAR_CM  70U
static void h16_update_tele_range(FuxiH16Controller *ctrl)
{
    const uint32_t choice = __atomic_load_n(&qcom_cam_tele_choice, __ATOMIC_RELAXED);
    if (choice != QCOM_CAM_TELE_AUTO) {
        ctrl->tele_too_close = (choice == QCOM_CAM_TELE_NEVER) ? 1U : 0U;
        ctrl->tele_too_dark  = 0U;
        return;
    }
    const uint32_t st = ctrl->ch[FUXI_H16_CH_REAR_TELE].backing_stream;
    QcomCamAfState af;
    if (ctrl->ops.get_focus_state != NULL && ctrl->ops.get_focus_state(ctrl->ops.ctx, st, &af) == 0 &&
        af.phase == QCOM_CAM_AF_LOCKED) {
        const uint32_t cm_q8 = qcom_cam_af_distance_cm_q8(&af, af.cur_dac);
        if (cm_q8 != 0U && cm_q8 < H16_TELE_NEAR_CM * 256U)  ctrl->tele_too_close = 1U;
        else if (cm_q8 == 0U || cm_q8 > H16_TELE_FAR_CM * 256U) ctrl->tele_too_close = 0U;
    }
    QcomCamera3ATelemetry t3a;
    if (ctrl->ops.get_3a_telemetry != NULL && ctrl->ops.get_3a_telemetry(ctrl->ops.ctx, st, &t3a) == 0) {
        const int video = ctrl->ch[FUXI_H16_CH_REAR_WIDE].capture_path == FUXI_H16_PATH_VIDEO;
        if (t3a.lux_idx > (video ? 400U : 445U))      ctrl->tele_too_dark = 1U;
        else if (t3a.lux_idx < (video ? 360U : 405U)) ctrl->tele_too_dark = 0U;
    }
}

size_t fuxi_h16_ctrl_fill_meta(FuxiH16Controller *ctrl, uint32_t ch, uint32_t frame_seq,
                               uint8_t is_still, uint16_t out_w, uint16_t out_h, uint16_t sec_w, uint16_t sec_h,
                               uint64_t sof_qtimer, const FuxiH16StillColor *color,
                               uint8_t *meta_buf, size_t meta_len)
{
    if (ctrl == NULL || meta_buf == NULL || ch >= FUXI_H16_MAX_CHANNELS) {
        return 0U;
    }
    FuxiH16ChState *cs = &ctrl->ch[ch];
    const uint32_t st  = cs->backing_stream;
    const QcomCamSensorId phys = (st < QCOM_CAM_ACTIVE_STREAMS) ? (QcomCamSensorId)st : QCOM_CAM_REAR_MAIN;
    const QcomCamSensorDesc *sd = qcom_cam_sensor_desc(phys);
    const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc(phys, cs->active_mode);

    FuxiH16MetaSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.channel         = ch;
    snap.isp_version     = ctrl->isp_version;
    snap.apple_sensor_id = fuxi_h16_apple_sensor_id(ch);
    snap.cfg_idx         = (uint8_t)cs->selected_cfg;
    snap.is_still        = (is_still != 0U) ? 1U : 0U;
    snap.capture_path    = snap.is_still ? (uint8_t)FUXI_H16_PATH_STILL : cs->capture_path;
    if (snap.is_still && color != NULL) snap.color = *color;
    snap.bayer_phase     = sd ? kQcomToAppleBayer[(uint32_t)sd->bayer_fmt & 3U] : 3U;
    snap.has_vcm         = (qcom_cam_sensor_has_vcm(phys) != 0) ? 1U : 0U;
    snap.has_ois         = (qcom_cam_sensor_has_ois(phys) != 0) ? 1U : 0U;
    snap.flash_available = (ctrl->ops.flash_available != NULL &&
                            ctrl->ops.flash_available(ctrl->ops.ctx) != 0) ? 1U : 0U;
    snap.flash_fired       = cs->last_flash_fired;
    snap.strobe_current_ma = cs->last_strobe_ma;
    snap.strobe_cct_k      = cs->last_strobe_cct;
    snap.raw_width         = md ? (uint16_t)md->raw_width : (sd ? (uint16_t)sd->raw_width : 0U);
    snap.raw_height        = md ? (uint16_t)md->raw_height : (sd ? (uint16_t)sd->raw_height : 0U);
    snap.raw_stride        = md ? (uint16_t)md->raw_stride : 0U;
    snap.full_width        = kSensorFullW[phys];
    snap.full_height       = kSensorFullH[phys];
    snap.bin_h             = (md && md->binning_h) ? (uint16_t)md->binning_h : 1U;
    snap.bin_v             = (md && md->binning_v) ? (uint16_t)md->binning_v : 1U;
    snap.out_width         = out_w ? out_w : (uint16_t)cs->out_w;
    snap.out_height        = out_h ? out_h : (uint16_t)cs->out_h;
    snap.sec_width         = sec_w;
    snap.sec_height        = sec_h;
    uint16_t frame[2];
    uint32_t part[2];
    ctrl_frame_part_q16(cs, ch, frame, part);
    snap.frame_width       = frame[0];
    snap.frame_height      = frame[1];
    snap.frame_w_q16       = part[0];
    snap.frame_h_q16       = part[1];
    snap.pinhole_f_q16     = ctrl_pinhole_q16(ctrl, ch, phys, md, part[0]);
    if (frame[0] != 0U && frame[1] != 0U) {
        ctrl_output_rect(frame, part, snap.out_width, snap.out_height, snap.crop);
        ctrl_output_rect(frame, part, sec_w, sec_h, snap.sec_crop);
    }
    /* The zoom contained in the image. CMCapture crops the rest itself (0x1b04dac04 multiplies this value by
     * BaseZoomFactor). Only the 2x readout of the wide sensor enlarges; the outputs cover the whole frame. */
    snap.zoom_q8           = (cs->active_mode == QCOM_CAM_MODE_STILL_2X_ISZ) ? FUXI_H16_ZOOM_2X_ISZ_Q8 : FUXI_H16_ZOOM_1X_Q8;
    snap.af_mode           = cs->af_mode;
    snap.ae_metering_mode  = (uint16_t)cs->ae_metering_mode;
    snap.color_bias[0]     = cs->color_bias[0];
    snap.color_bias[1]     = cs->color_bias[1];
    snap.color_bias[2]     = cs->color_bias[2];
    snap.color_bias[3]     = cs->color_bias[3];
    snap.frame_seq         = frame_seq;
    snap.fps_q8            = md ? (md->max_fps << 8) : cs->max_fps_q8;
    snap.black_level10     = (uint32_t)qcom_cam_isp_black_level10(phys);
    snap.sphere_mode       = cs->sphere_mode;
    snap.sphere_status     = (snap.has_ois && cs->ois_mode != QCOM_CAM_OIS_MODE_OFF) ? 1U : 0U;
    snap.exp_bias_tag      = cs->exp_bias_tag;
    snap.manual_ae_tag     = cs->manual_ae_tag;
    snap.manual_focus_tag  = cs->manual_focus_tag;
    snap.af_now_tag        = cs->af_now_tag;
    memcpy(snap.af_win, cs->af_win, sizeof(snap.af_win));
    snap.af_win_cnt        = cs->af_win_cnt;
    snap.manual_awb_tag    = cs->manual_awb_tag;
    /* Capture time is the sensor SOF. The two mach clocks differ by the time spent asleep. */
    snap.capture_ts        = ctrl_now_cont(ctrl);
    if (sof_qtimer != 0ULL && ctrl->ops.qtimer_ns_to_abs != NULL) {
        const uint64_t asleep = snap.capture_ts - ctrl_now_abs(ctrl);
        snap.capture_ts = ctrl->ops.qtimer_ns_to_abs(ctrl->ops.ctx, qcom_cam_csid_qtimer_to_ns(sof_qtimer)) + asleep;
    }
    snap.torch_on_ts       = cs->torch_on_ts;
    snap.torch_off_ts      = cs->torch_off_ts;
    snap.preflash_on_ts    = cs->preflash_on_ts;
    snap.preflash_off_ts   = cs->preflash_off_ts;
    snap.phys_sensor       = phys;

    /* Multi-cam frame synchronization metadata (H16ISP 0x24ebda110 / 0x24ecc1cac & CMCapture 0x1b04da780):
     * Emit matching 24-bit SynchronizedStreamsCaptureID + SynchronizedStreamsIsPrimaryStream across
     * active channels in the same multi-cam sync group so BWMultiStream synchronizer emits every pair. */
    if (ctrl->multicam_active != 0U) {
        for (uint32_t g = 0U; g < 3U; ++g) {
            const uint32_t gmask = (uint32_t)ctrl->multicam_group_masks[g];
            if ((gmask & (1U << ch)) == 0U) continue;
            const uint32_t active_mask = (gmask & ctrl->streaming_mask) | (1U << ch);
            uint32_t sync_cnt = 0U;
            uint32_t lowest_ch = ch;
            int lowest_set = 0;
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                if ((active_mask & (1U << c)) != 0U) {
                    if (c == ch || ctrl->ch[c].outputs_off == 0U) sync_cnt++;
                    if (!lowest_set) { lowest_ch = c; lowest_set = 1; }
                }
            }
            if (sync_cnt > 15U) sync_cnt = 15U;
            uint32_t pri_ch = (uint32_t)ctrl->multicam_group_primary[g];
            if (pri_ch >= FUXI_H16_MAX_CHANNELS || (active_mask & (1U << pri_ch)) == 0U) {
                pri_ch = lowest_ch;
            }
            const uint8_t is_pri = (ch == pri_ch || sync_cnt <= 1U) ? 1U : 0U;
            uint32_t gseq = ctrl->multicam_group_sync_seq[g];
            uint32_t seq  = 1U;
            if (is_pri != 0U) {
                /* Primary advances group sequence; if a slave already ticked 1 ahead, meet it. */
                uint32_t next_seq = (gseq >= 0x00FFFFFEU) ? 1U : (gseq + 1U);
                uint32_t max_peer = 0U;
                for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                    if (c != ch && (active_mask & (1U << c)) != 0U && ctrl->ch[c].outputs_off == 0U) {
                        if (ctrl->ch[c].last_sync_seq > max_peer) {
                            max_peer = ctrl->ch[c].last_sync_seq;
                        }
                    }
                }
                if (max_peer > gseq && (max_peer - gseq) <= 4U) {
                    next_seq = max_peer;
                }
                seq = next_seq;
                ctrl->multicam_group_sync_seq[g] = seq;
            } else {
                /* Slave pairs with latest primary capture ID; if slightly ahead, step +1 cleanly. */
                if (gseq == 0U) {
                    ctrl->multicam_group_sync_seq[g] = 1U;
                    seq = 1U;
                } else if (cs->last_sync_seq < gseq || (cs->last_sync_seq - gseq) > 4U) {
                    seq = gseq;
                } else {
                    seq = (cs->last_sync_seq >= 0x00FFFFFEU) ? 1U : (cs->last_sync_seq + 1U);
                }
            }
            cs->last_sync_seq    = seq;
            snap.sync_word       = 0x80000000U | ((sync_cnt & 0xFU) << 24) | (seq & 0x00FFFFFFU);
            snap.sync_is_primary = is_pri;
            snap.sync_primary_ch = (uint8_t)pri_ch;
            /* With autoFocusRecommendedPrimaryPortTypeEnabled (AVCaptureSession.plist) CMCapture takes the ultra wide
             * at 1x, which is the macro mode, and the telephoto only when this field names them (0x1b0551698,
             * 0x1b05513a8). The ultra wide of this phone has a fixed focus with a nearest distance of 40.5 cm against
             * 10 cm of the wide camera, so it never comes closer than the wide camera. */
            const uint32_t has_wide = active_mask & (1U << FUXI_H16_CH_REAR_WIDE);
            const uint32_t has_tele = active_mask & (1U << FUXI_H16_CH_REAR_TELE);
            if (has_wide == 0U) ctrl->tele_too_close = ctrl->tele_too_dark = 0U;
            else if (has_tele != 0U && ch == FUXI_H16_CH_REAR_WIDE) h16_update_tele_range(ctrl);
            snap.sync_af_ch = (uint8_t)pri_ch;
            if (has_tele != 0U && ctrl->tele_too_close == 0U && ctrl->tele_too_dark == 0U) snap.sync_af_ch = FUXI_H16_CH_REAR_TELE;
            else if (has_wide != 0U) snap.sync_af_ch = FUXI_H16_CH_REAR_WIDE;
            break;
        }
    }

    if (md != NULL && md->pixel_clk_hz > 0ULL && md->line_length_pclk > 0U) {
        const uint64_t line_ns = ((uint64_t)md->line_length_pclk * 1000000000ULL) / md->pixel_clk_hz;
        snap.readout_time_us = (uint32_t)(((uint64_t)md->raw_height * line_ns) / 1000ULL);
    }

    if (cs->bracketing_total > 0U && snap.is_still) {
        const uint32_t pre = cs->prebracket;
        snap.bracketing_pre    = (pre != 0U && cs->bracketing_idx == 0U) ? 1U : 0U;
        snap.bracketing_active = snap.bracketing_pre ? 0U : 1U;
        snap.bracketing_count  = snap.bracketing_pre ? 0U : (uint8_t)(cs->bracketing_idx - pre);
        snap.bracketing_last   = ((uint32_t)cs->bracketing_idx + 1U >= (uint32_t)cs->bracketing_total) ? 1U : 0U;
    }

    if (ctrl->ops.get_3a_telemetry != NULL) {
        (void)ctrl->ops.get_3a_telemetry(ctrl->ops.ctx, st, &snap.t3a);
    }
    QcomCamAePending fe;
    if (ctrl->ops.frame_exposure != NULL &&
        ctrl->ops.frame_exposure(ctrl->ops.ctx, st, sof_qtimer, &fe) == 0) {
        snap.t3a.shutter_ns      = fe.shutter_ns;
        snap.t3a.shutter_lines   = fe.shutter_lines;
        snap.t3a.again_q8        = fe.analog_gain_q8;
        snap.t3a.sensor_dgain_q8 = fe.sensor_dgain_q8;
        snap.t3a.isp_dgain_q8    = fe.isp_dgain_q8;
    }
    if (ctrl->ops.get_focus_state != NULL) {
        (void)ctrl->ops.get_focus_state(ctrl->ops.ctx, st, &snap.af);
    }
    if (ctrl->ops.get_pdaf_telemetry != NULL) {
        (void)ctrl->ops.get_pdaf_telemetry(ctrl->ops.ctx, st, &snap.pdaf_active);
    }
    if (ctrl->ops.get_eeprom != NULL) {
        (void)ctrl->ops.get_eeprom(ctrl->ops.ctx, phys, &snap.eeprom);
    }
    if (ctrl->ops.get_lsc != NULL) {
        QcomCamLscTable lsc;
        if (ctrl->ops.get_lsc(ctrl->ops.ctx, phys, &lsc) == 0 && lsc.valid) {
            snap.lsc_from_eeprom = 1U;
        }
    }
    if (snap.has_ois && ctrl->ops.read_ois_hall != NULL) {
        (void)ctrl->ops.read_ois_hall(ctrl->ops.ctx, st, &snap.hall);
    }
    if (ctrl->ops.read_motion != NULL) {
        (void)ctrl->ops.read_motion(ctrl->ops.ctx, st, &snap.motion);
    }
    if (ctrl->ops.qtimer_ns_to_abs != NULL) {
        for (uint32_t i = 0U; i < snap.hall.count; ++i) {
            snap.hall.samples[i].timestamp_ns = ctrl->ops.qtimer_ns_to_abs(ctrl->ops.ctx, snap.hall.samples[i].timestamp_ns);
        }
        for (uint32_t i = 0U; i < snap.motion.count; ++i) {
            snap.motion.samples[i].timestamp_ns = ctrl->ops.qtimer_ns_to_abs(ctrl->ops.ctx, snap.motion.samples[i].timestamp_ns);
        }
    }

    /* Consume pending still frame counters once STILL_META is emitted. */
    if (snap.is_still) {
        if (cs->still_pending_frames > 0U) {
            cs->still_pending_frames--;
        }
        if (cs->bracketing_total > 0U) {
            cs->bracketing_idx++;
            if (cs->bracketing_idx >= cs->bracketing_total) {
                cs->bracketing_total = 0U;
                cs->bracketing_idx   = 0U;
                cs->prebracket       = 0U;
            }
        }
        cs->last_flash_fired = 0U;
        cs->last_strobe_ma   = 0U;
        cs->last_strobe_cct  = 0U;
    }

    return fuxi_h16_write_meta_buffer(meta_buf, meta_len, &snap);
}
