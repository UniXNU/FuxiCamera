/*
 * QcomCamIfe780.c - Qualcomm SM8550 Titan 780 Full IFE 780 IPP, BUS_WR WM0..26,
 * Dual-IFE striping, RT-CDM 2.1 command compilation, and Hardware 3A/AFD/FD stats.
 *
 * 100% binary-grounded in Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM firmware:
 *   - camera.ko, camera.qcom.so, libisphwsetting.so, libcamxifestriping.so,
 *     libcamximageformatutils.so, com.qti.stats.afd.so, fdconfigpreview.bin
 *
 * Freestanding C11 (-mgeneral-regs-only, ZERO float/double/NEON).
 * Every static const table is annotated QCOM_CAM_RO_DATA (__DATA,__firmware) so
 * (__TEXT,__const) == 0 B and (__DATA_CONST,__const) == 0 B on Darwin arm64e KERNEL.
 */
#include "QcomCamIfe780.h"
#include "QcomCamIpeBps.h"

/* =========================================================================
 * 1. Read-Only Hardware Tables (ALL in QCOM_CAM_RO_DATA / __DATA,__firmware)
 * ========================================================================= */

static const QcomCamIfe780CoreDesc kIfe780FullCores[IFE780_FULL_COUNT] QCOM_CAM_RO_DATA = {
    {
        0U, 0U,
        (uint8_t)QCOM_CAM_REG_VFE0,
        (uint8_t)QCOM_CAM_REG_CSID0,
        (uint8_t)QCOM_CAM_REG_RT_CDM0,
        { 0U, 0U, 0U },
        QCOM_CAM_RT_CDM_BASE_IFE0,
        QCOM_CAM_RT_CDM_BASE_CSID0
    },
    {
        1U, 0U,
        (uint8_t)QCOM_CAM_REG_VFE1,
        (uint8_t)QCOM_CAM_REG_CSID1,
        (uint8_t)QCOM_CAM_REG_RT_CDM1,
        { 0U, 0U, 0U },
        QCOM_CAM_RT_CDM_BASE_IFE1,
        QCOM_CAM_RT_CDM_BASE_CSID1
    },
    {
        2U, 0U,
        (uint8_t)QCOM_CAM_REG_VFE2,
        (uint8_t)QCOM_CAM_REG_CSID2,
        (uint8_t)QCOM_CAM_REG_RT_CDM2,
        { 0U, 0U, 0U },
        QCOM_CAM_RT_CDM_BASE_IFE2,
        QCOM_CAM_RT_CDM_BASE_CSID2
    },
};

static const QcomCamIfe780CoreDesc kIfe780LiteCores[IFE780_LITE_COUNT] QCOM_CAM_RO_DATA = {
    {
        0U, 1U,
        (uint8_t)QCOM_CAM_REG_VFE_LITE0,
        (uint8_t)QCOM_CAM_REG_CSID_LITE0,
        (uint8_t)QCOM_CAM_REG_RT_CDM3,
        { 0U, 0U, 0U },
        QCOM_CAM_RT_CDM_BASE_IFE_LITE0,
        QCOM_CAM_RT_CDM_BASE_CSID_LITE0
    },
    {
        1U, 1U,
        (uint8_t)QCOM_CAM_REG_VFE_LITE1,
        (uint8_t)QCOM_CAM_REG_CSID_LITE1,
        (uint8_t)QCOM_CAM_REG_RT_CDM4,
        { 0U, 0U, 0U },
        QCOM_CAM_RT_CDM_BASE_IFE_LITE1,
        QCOM_CAM_RT_CDM_BASE_CSID_LITE1
    },
};

/* Complete safe-bypass register list across all optional 67-block IFE 780 IPP modules
 * (ife780_ipp_spec.md Table 4.1). Writing 0x0 to every entry before programming active
 * blocks guarantees unconfigured modules pass pixels unmodified and never corrupt output. */
static const uint32_t kIfe780SafeBypassRegs[] QCOM_CAM_RO_DATA = {
    /* PDAF30 */
    0x0458U, 0x045CU, 0x0460U,
    /* PDPC311 */
    0x3D58U, 0x3D5CU, 0x3D60U,
    /* BC101 */
    0x3F60U, 0x3F64U, 0x3F68U,
    /* NOTE: COMPDECOMP20 (0x4160) reset default is 0x04 on SM8550 silicon — do NOT overwrite with 0! */
    /* GIC311 */
    0x4758U, 0x475CU, 0x4760U,
    /* BPCABF411 */
    0x4958U, 0x495CU, 0x4960U,
    /* BayerGTM101 */
    0x4D58U, 0x4D5CU, 0x4D60U,
    /* BayerLTM121 */
    0x5258U, 0x525CU, 0x5260U,
    /* LCAC111 */
    0x5458U, 0x545CU, 0x5460U,
    /* GTM131 */
    0x5A58U, 0x5A5CU, 0x5A60U,
    /* UVGamma101 */
    0x6358U, 0x635CU, 0x6360U,
    /* ChromaUp22, SparsePD, LCR10 (NOTE: 0x6560 SFE_HDR_MUX_CFG MUST be 1 per 14/14 golden modes & live silicon!) */
    0x6760U, 0x6960U, 0x6B60U,
    /* GTM_FD_OUT (camxifegtmfd131titan680.cpp: 0x7158..0x7160) & output paths (RAW, FD, DISP, DS4/16, VID, DSX, DS3) */
    0x7158U, 0x715CU, 0x7160U,
    0x7660U,
    0x7860U, 0x7A60U, 0x7C60U, 0x7E60U,
    0x8060U, 0x8260U, 0x8460U, 0x8660U, 0x8860U, 0x8A60U, 0x8C60U, 0x8E60U,
    0x9060U, 0x9260U, 0x9460U, 0x9660U, 0x9860U, 0x9A60U, 0x9C60U, 0x9E60U,
    0xA058U, 0xA05CU, 0xA060U, 0xA258U, 0xA25CU, 0xA260U, 0xA460U, 0xA660U,
    0xA860U, 0xAA60U, 0xAC60U, 0xAE60U,
    /* Stats engines */
    0xB060U, 0xB260U, 0xB460U, 0xB660U, 0xB860U, 0xBA60U,
    0xBC60U, 0xBE60U, 0xC060U,
    0xC258U, 0xC25CU, 0xC260U,
    0xC458U, 0xC45CU, 0xC460U,
    0xC660U
};

/* Exact linear sRGB -> Display P3_D65 3x3 primary transform in Q10 (exact row sums == 1024). */
static const int16_t kIfe780SrgbToP3Q10[9] QCOM_CAM_RO_DATA = {
    842, 182,   0,
     34, 990,   0,
     17,  74, 933
};

/* Exact IFECST12 (0x6168..0x61AC) RGB->YCbCr matrices, 12-bit post-offsets, and 12-bit clamps.
 * Verified verbatim against CST12Setting::CalculateHWSetting (0xfac400) & IFECST12Titan680 (0xef1730). */
typedef struct Ife780Cst12Preset {
    int16_t  m[3][3];       /* Row-major Q10 signed 13b coeffs for Y, Cb, Cr */
    int16_t  post_off[3];   /* 12-bit domain post-offset (0 / 256 / 2048) */
    uint16_t clamp_min[3];  /* 12-bit unsigned clamp min */
    uint16_t clamp_max[3];  /* 12-bit unsigned clamp max */
} Ife780Cst12Preset;

static const Ife780Cst12Preset kIfe780Cst12Table[IFE780_CS_COUNT] QCOM_CAM_RO_DATA = {
    /* IFE780_CS_BT601_FULL ('420f'): verbatim live Xiaomi 13 SM8550 CST12 values */
    {
        { {  306,  601,  117 }, { -172, -338,  510 }, {  510, -427,  -83 } },
        { 0, 2048, 2048 },
        { 0U, 0U, 0U },
        { 4095U, 4095U, 4095U }
    },
    /* IFE780_CS_BT601_VIDEO ('420v') */
    {
        { {  263,  516,  100 }, { -152, -298,  450 }, {  450, -377,  -73 } },
        { 256, 2048, 2048 },
        { 256U, 256U, 256U },
        { 3760U, 3840U, 3840U }
    },
    /* IFE780_CS_BT709_FULL ('420f') */
    {
        { {  218,  732,   74 }, { -117, -395,  512 }, {  512, -465,  -47 } },
        { 0, 2048, 2048 },
        { 0U, 0U, 0U },
        { 4095U, 4095U, 4095U }
    },
    /* IFE780_CS_BT709_VIDEO ('420v') */
    {
        { {  187,  629,   63 }, { -103, -347,  450 }, {  450, -408,  -41 } },
        { 256, 2048, 2048 },
        { 256U, 256U, 256U },
        { 3760U, 3840U, 3840U }
    },
    /* IFE780_CS_DISPLAY_P3_FULL ('420f': P3_D65 CCM + BT.709 Full CST12) */
    {
        { {  218,  732,   74 }, { -117, -395,  512 }, {  512, -465,  -47 } },
        { 0, 2048, 2048 },
        { 0U, 0U, 0U },
        { 4095U, 4095U, 4095U }
    },
    /* IFE780_CS_DISPLAY_P3_VIDEO ('420v': P3_D65 CCM + BT.709 Video CST12) */
    {
        { {  187,  629,   63 }, { -103, -347,  450 }, {  450, -408,  -41 } },
        { 256, 2048, 2048 },
        { 256U, 256U, 256U },
        { 3760U, 3840U, 3840U }
    },
};

/* Exact UBWCTileInfo table from libcamximageformatutils.so @ 0x7334 */
typedef struct Ife780UbwcTileInfo {
    uint16_t tile_w;
    uint16_t meta_div_w;
    uint16_t meta_div_h_y;
    uint16_t meta_div_h_uv;
    uint16_t stride_align;
    uint16_t scanline_align;
    uint8_t  bpp_num;
    uint8_t  bpp_den;
    uint16_t pad;
} Ife780UbwcTileInfo;

static const Ife780UbwcTileInfo kIfe780UbwcTiles[3] QCOM_CAM_RO_DATA = {
    /* IFE780_FMT_UBWC_NV12 */
    { 32U, 32U, 8U, 4U, 128U, 32U, 1U, 1U, 0U },
    /* IFE780_FMT_UBWC_NV12_4R */
    { 64U, 64U, 4U, 4U, 256U, 16U, 1U, 1U, 0U },
    /* IFE780_FMT_UBWC_TP10 */
    { 48U, 64U, 4U, 4U, 256U, 16U, 4U, 3U, 0U },
};

/* Verbatim 720-entry half-degree Q10 signed sine LUT from Xiaomi 13 com.qti.stats.afd.so @ 0xb0b0.
 * cos(idx) = kIfe780AfdSinQ10[(idx + 180) % 720]. */
static const int16_t kIfe780AfdSinQ10[IFE780_AFD_SIN_LUT_LEN] QCOM_CAM_RO_DATA = {
        0,     9,    18,    27,    36,    45,    54,    63,    71,    80,    89,    98,
      107,   116,   125,   134,   143,   151,   160,   169,   178,   187,   195,   204,
      213,   222,   230,   239,   248,   256,   265,   274,   282,   291,   299,   308,
      316,   325,   333,   342,   350,   359,   367,   375,   384,   392,   400,   408,
      416,   425,   433,   441,   449,   457,   465,   473,   481,   489,   496,   504,
      512,   520,   527,   535,   543,   550,   558,   565,   573,   580,   587,   595,
      602,   609,   616,   623,   630,   637,   644,   651,   658,   665,   672,   679,
      685,   692,   698,   705,   711,   718,   724,   730,   737,   743,   749,   755,
      761,   767,   773,   779,   784,   790,   796,   801,   807,   812,   818,   823,
      828,   834,   839,   844,   849,   854,   859,   864,   868,   873,   878,   882,
      887,   891,   896,   900,   904,   908,   912,   916,   920,   924,   928,   932,
      935,   939,   943,   946,   949,   953,   956,   959,   962,   965,   968,   971,
      974,   977,   979,   982,   984,   987,   989,   991,   994,   996,   998,  1000,
     1002,  1003,  1005,  1007,  1008,  1010,  1011,  1013,  1014,  1015,  1016,  1017,
     1018,  1019,  1020,  1021,  1022,  1022,  1023,  1023,  1023,  1024,  1024,  1024,
     1024,  1024,  1024,  1024,  1023,  1023,  1023,  1022,  1022,  1021,  1020,  1019,
     1018,  1017,  1016,  1015,  1014,  1013,  1011,  1010,  1008,  1007,  1005,  1003,
     1002,  1000,   998,   996,   994,   991,   989,   987,   984,   982,   979,   977,
      974,   971,   968,   965,   962,   959,   956,   953,   949,   946,   943,   939,
      935,   932,   928,   924,   920,   916,   912,   908,   904,   900,   896,   891,
      887,   882,   878,   873,   868,   864,   859,   854,   849,   844,   839,   834,
      828,   823,   818,   812,   807,   801,   796,   790,   784,   779,   773,   767,
      761,   755,   749,   743,   737,   730,   724,   718,   711,   705,   698,   692,
      685,   679,   672,   665,   658,   651,   644,   637,   630,   623,   616,   609,
      602,   595,   587,   580,   573,   565,   558,   550,   543,   535,   527,   520,
      512,   504,   496,   489,   481,   473,   465,   457,   449,   441,   433,   425,
      416,   408,   400,   392,   384,   375,   367,   359,   350,   342,   333,   325,
      316,   308,   299,   291,   282,   274,   265,   256,   248,   239,   230,   222,
      213,   204,   195,   187,   178,   169,   160,   151,   143,   134,   125,   116,
      107,    98,    89,    80,    71,    63,    54,    45,    36,    27,    18,     9,
        0,    -9,   -18,   -27,   -36,   -45,   -54,   -63,   -71,   -80,   -89,   -98,
     -107,  -116,  -125,  -134,  -143,  -151,  -160,  -169,  -178,  -187,  -195,  -204,
     -213,  -222,  -230,  -239,  -248,  -256,  -265,  -274,  -282,  -291,  -299,  -308,
     -316,  -325,  -333,  -342,  -350,  -359,  -367,  -375,  -384,  -392,  -400,  -408,
     -416,  -425,  -433,  -441,  -449,  -457,  -465,  -473,  -481,  -489,  -496,  -504,
     -512,  -520,  -527,  -535,  -543,  -550,  -558,  -565,  -573,  -580,  -587,  -595,
     -602,  -609,  -616,  -623,  -630,  -637,  -644,  -651,  -658,  -665,  -672,  -679,
     -685,  -692,  -698,  -705,  -711,  -718,  -724,  -730,  -737,  -743,  -749,  -755,
     -761,  -767,  -773,  -779,  -784,  -790,  -796,  -801,  -807,  -812,  -818,  -823,
     -828,  -834,  -839,  -844,  -849,  -854,  -859,  -864,  -868,  -873,  -878,  -882,
     -887,  -891,  -896,  -900,  -904,  -908,  -912,  -916,  -920,  -924,  -928,  -932,
     -935,  -939,  -943,  -946,  -949,  -953,  -956,  -959,  -962,  -965,  -968,  -971,
     -974,  -977,  -979,  -982,  -984,  -987,  -989,  -991,  -994,  -996,  -998, -1000,
    -1002, -1003, -1005, -1007, -1008, -1010, -1011, -1013, -1014, -1015, -1016, -1017,
    -1018, -1019, -1020, -1021, -1022, -1022, -1023, -1023, -1023, -1024, -1024, -1024,
    -1024, -1024, -1024, -1024, -1023, -1023, -1023, -1022, -1022, -1021, -1020, -1019,
    -1018, -1017, -1016, -1015, -1014, -1013, -1011, -1010, -1008, -1007, -1005, -1003,
    -1002, -1000,  -998,  -996,  -994,  -991,  -989,  -987,  -984,  -982,  -979,  -977,
     -974,  -971,  -968,  -965,  -962,  -959,  -956,  -953,  -949,  -946,  -943,  -939,
     -935,  -932,  -928,  -924,  -920,  -916,  -912,  -908,  -904,  -900,  -896,  -891,
     -887,  -882,  -878,  -873,  -868,  -864,  -859,  -854,  -849,  -844,  -839,  -834,
     -828,  -823,  -818,  -812,  -807,  -801,  -796,  -790,  -784,  -779,  -773,  -767,
     -761,  -755,  -749,  -743,  -737,  -730,  -724,  -718,  -711,  -705,  -698,  -692,
     -685,  -679,  -672,  -665,  -658,  -651,  -644,  -637,  -630,  -623,  -616,  -609,
     -602,  -595,  -587,  -580,  -573,  -565,  -558,  -550,  -543,  -535,  -527,  -520,
     -512,  -504,  -496,  -489,  -481,  -473,  -465,  -457,  -449,  -441,  -433,  -425,
     -416,  -408,  -400,  -392,  -384,  -375,  -367,  -359,  -350,  -342,  -333,  -325,
     -316,  -308,  -299,  -291,  -282,  -274,  -265,  -256,  -248,  -239,  -230,  -222,
     -213,  -204,  -195,  -187,  -178,  -169,  -160,  -151,  -143,  -134,  -125,  -116,
     -107,   -98,   -89,   -80,   -71,   -63,   -54,   -45,   -36,   -27,   -18,    -9
};

/* =========================================================================
 * 2. Pure-Integer Utility Helpers
 * ========================================================================= */

static inline void ife780_zero_mem(void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0U; i < n; i++) p[i] = 0U;
}

static inline uint32_t ife780_align_up(uint32_t v, uint32_t a)
{
    if (a <= 1U) return v;
    return ((v + a - 1U) / a) * a;
}

static inline uint32_t ife780_clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int32_t ife780_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int32_t ife780_iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static inline int32_t ife780_round_div_i64(int64_t num, int64_t den)
{
    if (den == 0) return 0;
    if (num >= 0) return (int32_t)((num + (den >> 1)) / den);
    return (int32_t)((num - (den >> 1)) / den);
}

static inline uint32_t ife780_pack_s12(int32_t v)
{
    return ((uint32_t)ife780_clamp_i32(v, -2048, 2047)) & 0xFFFU;
}

static inline uint32_t ife780_pack_s13(int32_t v)
{
    return ((uint32_t)ife780_clamp_i32(v, -4096, 4095)) & 0x1FFFU;
}

/* =========================================================================
 * 3. Dynamic 4-Sensor -> Full IFE 780 / Dual-IFE / IFE_LITE Allocator
 * ========================================================================= */

uint32_t qcom_cam_ife780_bayer_hw_phase(QcomCamBayerFmt fmt)
{
    switch (fmt) {
    case QCOM_CAM_BAYER_RGGB: return IFE780_BAYER_HW_RGGB;
    case QCOM_CAM_BAYER_GRBG: return IFE780_BAYER_HW_GRBG;
    case QCOM_CAM_BAYER_BGGR: return IFE780_BAYER_HW_BGGR;
    case QCOM_CAM_BAYER_GBRG: return IFE780_BAYER_HW_GBRG;
    default:                  return IFE780_BAYER_HW_BGGR;
    }
}

void qcom_cam_ife780_router_init(QcomCamIfe780Router *router)
{
    if (!router) return;
    ife780_zero_mem(router, sizeof(*router));
    for (uint32_t i = 0U; i < IFE780_FULL_COUNT; i++) router->full_owner[i] = 0xFFU;
    for (uint32_t i = 0U; i < IFE780_LITE_COUNT; i++) router->lite_owner[i] = 0xFFU;
}

static int ife780_pick_free_full(const QcomCamIfe780Router *r, QcomCamSensorId id)
{
    uint32_t pref = 0U;
    if (id == QCOM_CAM_REAR_MAIN)       pref = 0U;
    else if (id == QCOM_CAM_REAR_TELE)  pref = 1U;
    else                                pref = 2U;

    if (r->full_owner[pref] == 0xFFU) return (int)pref;
    for (uint32_t i = 0U; i < IFE780_FULL_COUNT; i++) {
        if (r->full_owner[i] == 0xFFU) return (int)i;
    }
    return -1;
}

static int ife780_pick_free_lite(const QcomCamIfe780Router *r)
{
    for (uint32_t i = 0U; i < IFE780_LITE_COUNT; i++) {
        if (r->lite_owner[i] == 0xFFU) return (int)i;
    }
    return -1;
}

int qcom_cam_ife780_router_alloc(QcomCamIfe780Router *router, QcomCamSensorId sensor_id,
                                 const QcomCamSensorModeDesc *mode, int prefer_full_ife,
                                 QcomCamIfe780Route *out_route)
{
    if (!router || !mode || !out_route) return -1;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(sensor_id);
    if (!d) return -1;

    ife780_zero_mem(out_route, sizeof(*out_route));
    out_route->sensor_id      = sensor_id;
    out_route->phy_sel        = (uint8_t)(d->csiphy_id + CSID780_PHY_SEL_BASE_IDX);
    out_route->bayer_hw_phase = (uint8_t)qcom_cam_ife780_bayer_hw_phase(d->bayer_fmt);

    const uint8_t lanes = (mode->csi_lanes > 0U && mode->csi_lanes <= 4U)
                              ? mode->csi_lanes
                              : ((d->csi_lanes > 0U && d->csi_lanes <= 4U) ? d->csi_lanes : 4U);
    out_route->csid_rx_cfg0 = (uint32_t)(lanes - 1U) |
                              ((uint32_t)d->lane_assign << 4) |
                              ((uint32_t)out_route->phy_sel << 20) |
                              (d->is_cphy ? CSID780_RX_CFG0_PHY_MODE_CPHY : 0U);
    uint32_t rx_cfg1 = CSID780_RX_CFG1_MISR_EN | CSID780_RX_CFG1_ECC_EN;
    if (mode->pd_vc > 3U) rx_cfg1 |= CSID780_RX_CFG1_VC_MODE;
    out_route->csid_rx_cfg1 = rx_cfg1;

    /* Dual-IFE trigger: line buffer > 4000 px (IMX800 4096x3072 -> Dual-IFE; OV13B10 4000x3000,
     * S5K3K1 3648x2736, OV32C 3264x2448 -> Single-IFE) OR sustained IFE pixel rate > 785 MHz. */
    const uint64_t fps = (uint64_t)(mode->max_fps ? mode->max_fps : 30U);
    const uint64_t eff_rate = (((uint64_t)mode->raw_width * (uint64_t)mode->raw_height * fps) * 115ULL) / 100ULL;
    const int need_dual = (prefer_full_ife &&
                           (mode->raw_width > IFE780_DUAL_TRIGGER_MAX_W ||
                            eff_rate > IFE780_MAX_CLK_HZ)) ? 1 : 0;

    if (need_dual) {
        int a = -1, b = -1;
        /* Prefer IFE0 + IFE1 pair for Dual-IFE striping */
        if (router->full_owner[0] == 0xFFU && router->full_owner[1] == 0xFFU) {
            a = 0; b = 1;
        } else {
            for (uint32_t i = 0U; i < IFE780_FULL_COUNT; i++) {
                if (router->full_owner[i] == 0xFFU) {
                    if (a < 0) a = (int)i;
                    else if (b < 0) { b = (int)i; break; }
                }
            }
        }
        if (a < 0 || b < 0) return -2;

        router->full_owner[a] = (uint8_t)sensor_id;
        router->full_owner[b] = (uint8_t)sensor_id;
        out_route->is_dual_ife        = 1U;
        out_route->is_lite            = 0U;
        out_route->primary            = kIfe780FullCores[a];
        out_route->secondary          = kIfe780FullCores[b];
        out_route->recommended_corner = QCOM_CAM_CLK_NOMINAL;
        return 0;
    }

    if (prefer_full_ife) {
        const int fidx = ife780_pick_free_full(router, sensor_id);
        if (fidx >= 0) {
            router->full_owner[fidx] = (uint8_t)sensor_id;
            out_route->is_dual_ife   = 0U;
            out_route->is_lite       = 0U;
            out_route->primary       = kIfe780FullCores[fidx];
            if (eff_rate <= 466000000ULL)      out_route->recommended_corner = QCOM_CAM_CLK_LOWSVS;
            else if (eff_rate <= 594000000ULL) out_route->recommended_corner = QCOM_CAM_CLK_SVS;
            else if (eff_rate <= 675000000ULL) out_route->recommended_corner = QCOM_CAM_CLK_SVS_L1;
            else                               out_route->recommended_corner = QCOM_CAM_CLK_NOMINAL;
            return 0;
        }
        /* All 3 Full IFEs occupied -> 4th simultaneous stream gracefully falls back to IFE_LITE RDI */
        const int lidx = ife780_pick_free_lite(router);
        if (lidx < 0) return -2;
        router->lite_owner[lidx]      = (uint8_t)sensor_id;
        out_route->is_dual_ife        = 0U;
        out_route->is_lite            = 1U;
        out_route->primary            = kIfe780LiteCores[lidx];
        out_route->recommended_corner = QCOM_CAM_CLK_LOWSVS;
        return 0;
    }

    /* Explicit RDI / offline BPS preference: use IFE_LITE first */
    const int lidx = ife780_pick_free_lite(router);
    if (lidx >= 0) {
        router->lite_owner[lidx]      = (uint8_t)sensor_id;
        out_route->is_dual_ife        = 0U;
        out_route->is_lite            = 1U;
        out_route->primary            = kIfe780LiteCores[lidx];
        out_route->recommended_corner = QCOM_CAM_CLK_LOWSVS;
        return 0;
    }
    const int fidx = ife780_pick_free_full(router, sensor_id);
    if (fidx < 0) return -2;
    router->full_owner[fidx]      = (uint8_t)sensor_id;
    out_route->is_dual_ife        = 0U;
    out_route->is_lite            = 0U;
    out_route->primary            = kIfe780FullCores[fidx];
    out_route->recommended_corner = QCOM_CAM_CLK_LOWSVS;
    return 0;
}

void qcom_cam_ife780_router_free(QcomCamIfe780Router *router, const QcomCamIfe780Route *route)
{
    if (!router || !route) return;
    if (route->primary.is_lite) {
        if (route->primary.ife_idx < IFE780_LITE_COUNT &&
            router->lite_owner[route->primary.ife_idx] == (uint8_t)route->sensor_id) {
            router->lite_owner[route->primary.ife_idx] = 0xFFU;
        }
    } else {
        if (route->primary.ife_idx < IFE780_FULL_COUNT &&
            router->full_owner[route->primary.ife_idx] == (uint8_t)route->sensor_id) {
            router->full_owner[route->primary.ife_idx] = 0xFFU;
        }
        if (route->is_dual_ife && route->secondary.ife_idx < IFE780_FULL_COUNT &&
            router->full_owner[route->secondary.ife_idx] == (uint8_t)route->sensor_id) {
            router->full_owner[route->secondary.ife_idx] = 0xFFU;
        }
    }
}

/* =========================================================================
 * 4. Dual-IFE Striping & UBWC 4.0 Plane Geometry
 * ========================================================================= */

static uint32_t ife780_mnds_aa_phase_init(uint32_t in_dim, uint32_t out_dim)
{
    if (out_dim == 0U || in_dim <= out_dim || in_dim >= out_dim * 2U) return 0U;
    /* -0.5 * (2.0 - r) * 2^21 = -((2*out - in) * 2^20) / out */
    const uint64_t diff = (uint64_t)(2U * out_dim - in_dim);
    const int64_t phase = -(int64_t)(((diff << 20) + (uint64_t)(out_dim >> 1)) / (uint64_t)out_dim);
    return ((uint32_t)(int32_t)phase) & 0x1FFFFFFFU;
}

static uint32_t ife780_mnds_hw_out_cnt(uint32_t mnds_in_w, uint32_t step_in_w,
                                       uint32_t step_out_w, uint32_t phase_q21)
{
    if (mnds_in_w <= 1U || step_in_w == 0U || step_out_w == 0U) return step_out_w;
    const uint64_t step_q21 = (((uint64_t)step_in_w << 21) + (uint64_t)(step_out_w >> 1)) / (uint64_t)step_out_w;
    if (step_q21 == 0ULL) return mnds_in_w;
    /* Sign-extend 29-bit signed Q21 phase_q21 */
    int64_t ph = (int64_t)(phase_q21 & 0x1FFFFFFFU);
    if ((phase_q21 & (1U << 28)) != 0U) {
        ph -= (1LL << 29);
    }
    const int64_t span = (int64_t)((uint64_t)(mnds_in_w - 1U) << 21);
    if (span < ph) return 0U;
    return (uint32_t)(((uint64_t)(span - ph)) / step_q21) + 1U;
}

/* Exact Titan 780 MNDS23 pre-crop right-edge solver (verified 12/12 against Xiaomi 13 golden dumps):
 *   Finds largest even mnds_in_w <= (stripe_in_w - pre_first_x) so that:
 *     1. pre_last_x = pre_first_x + mnds_in_w - 1 is strictly odd (2-px MNDS alignment)
 *     2. HW Y output == 2 * HW C output (no Y/C line-length skew!)
 *     3. When need_mod4 != 0 (VID/DISP feeding DSX/DS4), prefer Y output % 16 == 0 so
 *        DSX0 (yo/4) is mod-4 and DSX1 chroma (yo/8) is strictly EVEN for 2x2 R2PD,
 *        falling back to % 8, % 4, and even.
 *     4. Y output >= min_y_out (covers post-MNDS RNDCLAMP crop without underrun). */
static void ife780_mnds_solve_pre_last(uint32_t stripe_in_w, uint32_t pre_first_x,
                                       uint32_t step_in_w, uint32_t step_out_w,
                                       uint32_t ph_y_q21, uint32_t ph_c_q21,
                                       uint32_t min_y_out, int need_mod4,
                                       uint16_t *out_pre_last_x, uint16_t *out_mnds_w)
{
    const uint32_t max_in = (stripe_in_w > pre_first_x) ? ((stripe_in_w - pre_first_x) & ~1U) : 2U;
    const uint32_t out_c  = (step_out_w >= 2U) ? (step_out_w / 2U) : 1U;
    const uint32_t floor_in = (max_in > 64U) ? (max_in - 64U) : 2U;
    const uint32_t start_pass = need_mod4 ? 0U : 3U;

    for (uint32_t pass = start_pass; pass < 4U; pass++) {
        const uint32_t mask = (pass < 3U) ? ((16U >> pass) - 1U) : 0U;
        for (uint32_t m_in = max_in; m_in >= floor_in; m_in -= 2U) {
            const uint32_t yo = ife780_mnds_hw_out_cnt(m_in, step_in_w, step_out_w, ph_y_q21);
            const uint32_t co = ife780_mnds_hw_out_cnt(m_in, step_in_w, out_c, ph_c_q21);
            if (yo < min_y_out) break;
            if (yo == co * 2U && (yo & mask) == 0U) {
                *out_pre_last_x = (uint16_t)(pre_first_x + m_in - 1U);
                *out_mnds_w     = (uint16_t)yo;
                return;
            }
            if (m_in < 4U) break;
        }
    }
    const uint32_t yo = ife780_mnds_hw_out_cnt(max_in, step_in_w, step_out_w, ph_y_q21);
    *out_pre_last_x = (uint16_t)(pre_first_x + max_in - 1U);
    *out_mnds_w     = (uint16_t)((yo >= min_y_out) ? yo : min_y_out);
}

static void ife780_fill_stripe_mnds_right(uint32_t in_w, uint32_t out_w,
                                          uint32_t split_in, uint32_t split_out,
                                          uint32_t right_first, uint32_t right_in_w,
                                          int need_mod4,
                                          QcomCamIfe780StripeGeom *right)
{
    const uint32_t right_out_w = out_w - split_out;
    right->csid_first_px = (uint16_t)right_first;
    right->csid_last_px  = (uint16_t)(in_w - 1U);
    right->stripe_in_w   = (uint16_t)right_in_w;
    right->out_w         = (uint16_t)right_out_w;
    right->wm_h_init_y   = (uint16_t)split_out;
    right->wm_h_init_uv  = (uint16_t)split_out;

    const uint32_t out_c_w    = out_w / 2U;
    const uint32_t split_c    = split_out / 2U;
    const uint64_t step_y_q21 = (((uint64_t)in_w << 21) + (uint64_t)(out_w >> 1)) / (uint64_t)out_w;
    const uint64_t step_c_q21 = (((uint64_t)in_w << 21) + (uint64_t)(out_c_w >> 1)) / (uint64_t)out_c_w;

    const uint32_t min_in_x   = right_first + 2U;
    const uint32_t avail_in   = (split_in > min_in_x) ? (split_in - min_in_x) : 0U;
    uint32_t crop_c = 0U;
    if (out_w == in_w && split_in == split_out && split_in >= right_first) {
        /* 1:1 scale right stripe: keep exact overlap (split_in - right_first)/2 so MNDS_Y/C
         * start cleanly at pre_first_x = 0 with full right-stripe pixel margin (zero RNDCLAMP underrun). */
        crop_c = (split_in - right_first) / 2U;
        if (crop_c > split_c) crop_c = split_c;
    } else {
        crop_c = (uint32_t)(((uint64_t)avail_in * (uint64_t)out_c_w) / (uint64_t)in_w);
        if (crop_c > split_c) crop_c = split_c;
        while (crop_c > 0U) {
            const uint64_t xy = (uint64_t)(split_out - crop_c * 2U) * step_y_q21;
            const uint64_t xc = (uint64_t)(split_c - crop_c) * step_c_q21;
            if ((xy >> 21) >= (uint64_t)right_first && (xc >> 21) >= (uint64_t)right_first) {
                break;
            }
            crop_c--;
        }
        /* Align right-stripe post-MNDS overlap crop to multiple of 32 Y px (16 C pairs) whenever possible
         * so DS4 (crop_y/4) and DS16 (crop_y/16) divide cleanly to even R2PD boundaries! */
        if (crop_c >= 16U) {
            crop_c &= ~15U;
        } else if (crop_c >= 8U) {
            crop_c &= ~7U;
        }
    }
    const uint32_t crop_y = crop_c * 2U;
    const uint64_t x_y_q21 = (uint64_t)(split_out - crop_y) * step_y_q21;
    const uint64_t x_c_q21 = (uint64_t)(split_c - crop_c) * step_c_q21;
    const uint32_t x_y_fl  = (uint32_t)(x_y_q21 >> 21);
    const uint32_t x_c_fl  = (uint32_t)(x_c_q21 >> 21);
    const uint32_t off_y   = (x_y_fl >= right_first) ? (x_y_fl - right_first) : 0U;
    const uint32_t off_c   = (x_c_fl >= right_first) ? (x_c_fl - right_first) : 0U;

    /* Force shared EVEN pre_first_x for both Y & C (exact golden CamX invariant: 0x7880==0x7A80,
     * 0x8080==0x8280, 0x9880==0x9A80) and fold any 1-px remainder into 29-bit signed Q21 phase_init! */
    const uint32_t off_even = ((off_y < off_c) ? off_y : off_c) & ~1U;
    const uint64_t base_q21 = (uint64_t)(right_first + off_even) << 21;
    const int64_t  ph_y_s   = (int64_t)x_y_q21 - (int64_t)base_q21;
    const int64_t  ph_c_s   = (int64_t)x_c_q21 - (int64_t)base_q21;

    right->mnds_y_pixel_offset = (uint16_t)off_even;
    right->mnds_y_phase_init   = ((uint32_t)(int32_t)ph_y_s) & 0x1FFFFFFFU;
    right->mnds_c_pixel_offset = (uint16_t)off_even;
    right->mnds_c_phase_init   = ((uint32_t)(int32_t)ph_c_s) & 0x1FFFFFFFU;
    right->out_crop_first_y    = (uint16_t)crop_y;
    right->out_crop_last_y     = (uint16_t)(crop_y + right_out_w - 1U);
    right->out_crop_first_c    = (uint16_t)crop_c;
    right->out_crop_last_c     = (uint16_t)(crop_c + (right_out_w / 2U) - 1U);

    ife780_mnds_solve_pre_last(right_in_w, off_even, in_w, out_w,
                               right->mnds_y_phase_init, right->mnds_c_phase_init,
                               crop_y + right_out_w, need_mod4,
                               &right->mnds_pre_last_x, &right->mnds_out_w);
}

int qcom_cam_ife780_compute_stripes(uint32_t in_w, uint32_t in_h,
                                    uint32_t out_w, uint32_t out_h,
                                    int is_ubwc, int enable_bpcabf,
                                    QcomCamIfe780StripePlan *out_plan)
{
    if (!out_plan || in_w < 64U || in_h < 64U || out_w < 16U || out_h < 16U) return -1;
    if ((in_w & 1U) || (in_h & 1U) || (out_w & 1U) || (out_h & 1U)) return -2;
    if (out_w > in_w || out_h > in_h) return -3;

    ife780_zero_mem(out_plan, sizeof(*out_plan));
    out_plan->in_w    = (uint16_t)in_w;
    out_plan->in_h    = (uint16_t)in_h;
    out_plan->out_w   = (uint16_t)out_w;
    out_plan->out_h   = (uint16_t)out_h;
    out_plan->is_ubwc = is_ubwc ? 1U : 0U;

    const int need_dual = (in_w > IFE780_DUAL_TRIGGER_MAX_W || out_w > IFE780_SINGLE_OUT_MAX_W) ? 1 : 0;
    if (!need_dual) {
        out_plan->is_dual                = 0U;
        out_plan->overlap_px             = 0U;
        out_plan->split_in_x             = (uint16_t)in_w;
        out_plan->split_out_x            = (uint16_t)out_w;
        out_plan->left.csid_first_px     = 0U;
        out_plan->left.csid_last_px      = (uint16_t)(in_w - 1U);
        out_plan->left.stripe_in_w       = (uint16_t)in_w;
        out_plan->left.out_w             = (uint16_t)out_w;
        out_plan->left.mnds_y_phase_init = ife780_mnds_aa_phase_init(in_w, out_w);
        out_plan->left.mnds_c_phase_init = ife780_mnds_aa_phase_init(in_w, out_w / 2U);
        out_plan->left.out_crop_first_y  = 0U;
        out_plan->left.out_crop_last_y   = (uint16_t)(out_w - 1U);
        out_plan->left.out_crop_first_c  = 0U;
        out_plan->left.out_crop_last_c   = (uint16_t)((out_w / 2U) - 1U);
        out_plan->left.mnds_out_w        = (uint16_t)out_w;
        out_plan->left.mnds_pre_last_x   = (uint16_t)(in_w - 1U);
        out_plan->left.stats_h_offset    = 0U;
        out_plan->left.stats_h_width     = (uint16_t)in_w;
        return 0;
    }

    const uint32_t overlap = enable_bpcabf ? IFE780_DUAL_OVERLAP_FULL : IFE780_DUAL_OVERLAP_MIN;
    /* UBWC_TP10 requires 48-px tile / 256-B meta alignment -> lcm(48, 64) = 192 px!
     * Linear NV12 requires 64-px alignment. Pick nearest aligned split to out_w / 2. */
    const uint32_t out_align = is_ubwc ? 192U : 64U;
    uint32_t split_out = (((out_w / 2U) + (out_align / 2U)) / out_align) * out_align;
    if (split_out == 0U || split_out >= out_w) {
        split_out = (out_w / 2U) & ~1U;
    }
    /* Align Dual-IFE CSID input split to 16 px (matching golden Xiaomi 13 8/16-px CSID boundaries
     * so left_in_w, right_first, and right_in_w are strictly 16-px aligned). */
    const uint32_t split_in_raw = (uint32_t)(((uint64_t)split_out * (uint64_t)in_w) / (uint64_t)out_w);
    const uint32_t split_in     = (split_in_raw + 8U) & ~15U;

    const uint32_t left_last   = ((split_in + overlap) < in_w) ? (split_in + overlap - 1U) : (in_w - 1U);
    const uint32_t right_first = (split_in > overlap) ? ((split_in - overlap) & ~1U) : 0U; /* Strictly even: Bayer CFA! */
    const uint32_t left_in_w   = left_last + 1U;
    const uint32_t right_in_w  = in_w - right_first;

    if (left_in_w > IFE780_SINGLE_LINE_BUF_MAX || right_in_w > IFE780_SINGLE_LINE_BUF_MAX) {
        return -4; /* Exceeds 2x Dual-IFE line buffer capacity */
    }

    out_plan->is_dual     = 1U;
    out_plan->overlap_px  = (uint16_t)overlap;
    out_plan->split_in_x  = (uint16_t)split_in;
    out_plan->split_out_x = (uint16_t)split_out;

    /* Left Stripe (Primary IFE/CSID) */
    out_plan->left.csid_first_px       = 0U;
    out_plan->left.csid_last_px        = (uint16_t)left_last;
    out_plan->left.stripe_in_w         = (uint16_t)left_in_w;
    out_plan->left.out_w               = (uint16_t)split_out;
    out_plan->left.wm_h_init_y         = 0U;
    out_plan->left.wm_h_init_uv        = 0U;
    out_plan->left.mnds_y_pixel_offset = 0U;
    out_plan->left.mnds_c_pixel_offset = 0U;
    /* Official Xiaomi 13 Dual-IFE (imx800_video_4k 4096->3840): horizontal AA is disabled on Dual-IFE
     * (Left H_PHASE_INIT=0, AA_WEIGHT bits[19:16]=0); enabling H AA stalls Dual-IFE VFE0/VFE1 at 0 frames! */
    out_plan->left.mnds_y_phase_init   = 0U;
    out_plan->left.mnds_c_phase_init   = 0U;
    out_plan->left.out_crop_first_y    = 0U;
    out_plan->left.out_crop_last_y     = (uint16_t)(split_out - 1U);
    out_plan->left.out_crop_first_c    = 0U;
    out_plan->left.out_crop_last_c     = (uint16_t)((split_out / 2U) - 1U);
    ife780_mnds_solve_pre_last(left_in_w, 0U, in_w, out_w,
                               out_plan->left.mnds_y_phase_init, out_plan->left.mnds_c_phase_init,
                               split_out, 1,
                               &out_plan->left.mnds_pre_last_x, &out_plan->left.mnds_out_w);
    out_plan->left.lsc_h_start_subgrid = 0U;
    out_plan->left.lsc_grid_idx        = 0U;
    out_plan->left.stats_h_offset      = 0U;
    out_plan->left.stats_h_width       = (uint16_t)split_in;

    /* Right Stripe (Secondary IFE/CSID): exact official Xiaomi 13 CamX overlap stripping in post-MNDS CROP_H! */
    ife780_fill_stripe_mnds_right(in_w, out_w, split_in, split_out, right_first, right_in_w, 1, &out_plan->right);

    /* Exact Xiaomi 13 camera.qcom.so (0x10736d0 / 0x1070170) LSC421 Bayer-quad start position for right stripe */
    const uint32_t right_quad_x = right_first >> 1;
    const uint32_t quad_w_full  = in_w >> 1;
    const uint32_t lsc_blk_q    = (quad_w_full >= 16U) ? ((quad_w_full + 15U) / 16U) : 1U;
    out_plan->right.lsc_grid_idx        = (uint16_t)(right_quad_x / lsc_blk_q);
    out_plan->right.lsc_h_start_subgrid = (uint16_t)right_quad_x;

    /* Non-overlapping stats span across Primary + Secondary IFEs */
    out_plan->right.stats_h_offset = (uint16_t)(split_in - right_first);
    out_plan->right.stats_h_width  = (uint16_t)(in_w - split_in);
    return 0;
}

int qcom_cam_ife780_derive_sub_stripe(const QcomCamIfe780StripePlan *master_plan,
                                      uint32_t out_w, uint32_t out_h, int is_ubwc,
                                      QcomCamIfe780StripePlan *out_sub)
{
    if (!master_plan || !out_sub || out_w < 16U || out_h < 16U) return -1;
    if ((out_w & 1U) || (out_h & 1U)) return -2;
    const uint32_t in_w = master_plan->in_w;
    const uint32_t in_h = master_plan->in_h;
    if (out_w > in_w || out_h > in_h) return -3;

    if (!master_plan->is_dual) {
        return qcom_cam_ife780_compute_stripes(in_w, in_h, out_w, out_h, is_ubwc, 1, out_sub);
    }

    ife780_zero_mem(out_sub, sizeof(*out_sub));
    out_sub->is_dual    = 1U;
    out_sub->is_ubwc    = is_ubwc ? 1U : 0U;
    out_sub->overlap_px = master_plan->overlap_px;
    out_sub->in_w       = master_plan->in_w;
    out_sub->in_h       = master_plan->in_h;
    out_sub->out_w      = (uint16_t)out_w;
    out_sub->out_h      = (uint16_t)out_h;
    out_sub->split_in_x = master_plan->split_in_x;

    const uint32_t out_align = is_ubwc ? 192U : 32U;
    uint32_t split_out = (uint32_t)(((uint64_t)master_plan->split_in_x * (uint64_t)out_w) / (uint64_t)in_w);
    split_out = ((split_out + (out_align / 2U)) / out_align) * out_align;
    if (split_out == 0U || split_out >= out_w) {
        split_out = (out_w / 2U) & ~1U;
    }
    out_sub->split_out_x = (uint16_t)split_out;

    /* Preserve exact master CSID stripe crop window so DISP/FD match the live CSID0/CSID1 pixel streams! */
    out_sub->left.csid_first_px       = master_plan->left.csid_first_px;
    out_sub->left.csid_last_px        = master_plan->left.csid_last_px;
    out_sub->left.stripe_in_w         = master_plan->left.stripe_in_w;
    out_sub->left.out_w               = (uint16_t)split_out;
    out_sub->left.wm_h_init_y         = 0U;
    out_sub->left.wm_h_init_uv        = 0U;
    out_sub->left.mnds_y_pixel_offset = 0U;
    out_sub->left.mnds_c_pixel_offset = 0U;
    out_sub->left.mnds_y_phase_init   = 0U;
    out_sub->left.mnds_c_phase_init   = 0U;
    out_sub->left.out_crop_first_y    = 0U;
    out_sub->left.out_crop_last_y     = (uint16_t)(split_out - 1U);
    out_sub->left.out_crop_first_c    = 0U;
    out_sub->left.out_crop_last_c     = (uint16_t)((split_out / 2U) - 1U);
    const int need_mod4 = (out_w > IFE780_FD_DEFAULT_W) ? 1 : 0; /* VID/DISP feed DSX/DS4; FD has no DS */
    ife780_mnds_solve_pre_last(master_plan->left.stripe_in_w, 0U, in_w, out_w,
                               out_sub->left.mnds_y_phase_init, out_sub->left.mnds_c_phase_init,
                               split_out, need_mod4,
                               &out_sub->left.mnds_pre_last_x, &out_sub->left.mnds_out_w);
    out_sub->left.stats_h_offset = master_plan->left.stats_h_offset;
    out_sub->left.stats_h_width  = master_plan->left.stats_h_width;

    ife780_fill_stripe_mnds_right(in_w, out_w, master_plan->split_in_x, split_out,
                                  master_plan->right.csid_first_px, master_plan->right.stripe_in_w,
                                  need_mod4, &out_sub->right);
    out_sub->right.lsc_grid_idx        = master_plan->right.lsc_grid_idx;
    out_sub->right.lsc_h_start_subgrid = master_plan->right.lsc_h_start_subgrid;
    out_sub->right.stats_h_offset      = master_plan->right.stats_h_offset;
    out_sub->right.stats_h_width       = master_plan->right.stats_h_width;
    return 0;
}

int qcom_cam_ife780_calc_ubwc_planes(QcomCamIfe780SurfaceFmt fmt, uint32_t width, uint32_t height,
                                     uint32_t linear_stride_align, QcomCamIfe780UbwcLayout *out)
{
    if (!out || width == 0U || height == 0U) return -1;
    if ((fmt != IFE780_FMT_LINEAR_Y8) && ((width & 1U) || (height & 1U))) return -2;

    ife780_zero_mem(out, sizeof(*out));
    out->fmt    = fmt;
    out->width  = width;
    out->height = height;

    if (fmt == IFE780_FMT_LINEAR_NV12 || fmt == IFE780_FMT_LINEAR_Y8) {
        uint32_t align = (linear_stride_align >= 16U) ? linear_stride_align : 64U;
        out->y_data_stride    = ife780_align_up(width, align);
        out->y_data_scanlines = height;
        out->y_data_size      = ife780_align_up(out->y_data_stride * height, 4096U);
        if (fmt == IFE780_FMT_LINEAR_NV12) {
            out->uv_data_stride    = out->y_data_stride;
            out->uv_data_scanlines = height / 2U;
            out->uv_data_size      = ife780_align_up(out->uv_data_stride * out->uv_data_scanlines, 4096U);
        }
        out->total_bytes = out->y_data_size + out->uv_data_size;
        return 0;
    }

    uint32_t tidx = 0U;
    if (fmt == IFE780_FMT_UBWC_NV12)         tidx = 0U;
    else if (fmt == IFE780_FMT_UBWC_NV12_4R) tidx = 1U;
    else if (fmt == IFE780_FMT_UBWC_TP10)    tidx = 2U;
    else return -3;

    const Ife780UbwcTileInfo *ti = &kIfe780UbwcTiles[tidx];
    const uint32_t w_aligned = ife780_align_up(width, ti->tile_w);
    const uint32_t w_bytes   = (w_aligned * (uint32_t)ti->bpp_num) / (uint32_t)ti->bpp_den;

    /* Y Plane (exact Xiaomi 13 libcamximageformatutils.so SetupUBWCPlanes @ 0x15684..0x15780):
     *   meta_stride    = sb_cols << 10 (= sb_cols * 1024, 16-row meta superblock stride!)
     *   meta_size      = align_up(sb_rows * meta_stride, 4096)
     *   meta_scanlines = meta_size / meta_stride */
    const uint32_t y_sb_cols = (w_bytes + (uint32_t)ti->meta_div_w * 64U - 1U) / ((uint32_t)ti->meta_div_w * 64U);
    const uint32_t y_sb_rows = (height  + (uint32_t)ti->meta_div_h_y * 16U - 1U) / ((uint32_t)ti->meta_div_h_y * 16U);
    out->y_meta_stride    = y_sb_cols * 1024U;
    out->y_meta_size      = ife780_align_up(y_sb_rows * out->y_meta_stride, 4096U);
    out->y_meta_scanlines = (out->y_meta_stride > 0U) ? (out->y_meta_size / out->y_meta_stride) : 0U;
    out->y_data_stride    = ife780_align_up(w_bytes, ti->stride_align);
    out->y_data_scanlines = ife780_align_up(height, ti->scanline_align);
    out->y_data_size      = ife780_align_up(out->y_data_stride * out->y_data_scanlines, 4096U);

    /* UV Plane (interleaved CbCr -> height/2, SetupUBWCPlanes @ 0x15798..0x158a4) */
    const uint32_t uv_h       = height / 2U;
    const uint32_t uv_sb_cols = (w_bytes + (uint32_t)ti->meta_div_w * 64U - 1U) / ((uint32_t)ti->meta_div_w * 64U);
    const uint32_t uv_sb_rows = (uv_h    + (uint32_t)ti->meta_div_h_uv * 16U - 1U) / ((uint32_t)ti->meta_div_h_uv * 16U);
    out->uv_meta_stride    = uv_sb_cols * 1024U;
    out->uv_meta_size      = ife780_align_up(uv_sb_rows * out->uv_meta_stride, 4096U);
    out->uv_meta_scanlines = (out->uv_meta_stride > 0U) ? (out->uv_meta_size / out->uv_meta_stride) : 0U;
    out->uv_data_stride    = ife780_align_up(w_bytes, ti->stride_align);
    out->uv_data_scanlines = ife780_align_up(uv_h, ti->scanline_align);
    out->uv_data_size      = ife780_align_up(out->uv_data_stride * out->uv_data_scanlines, 4096U);

    out->total_bytes = out->y_meta_size + out->y_data_size + out->uv_meta_size + out->uv_data_size;
    return 0;
}

/* Exact Xiaomi 13 libcamximageformatutils.so GetUBWCPartialTileInfo (0x17ed0..0x17f5c)
 * + camera.qcom.so SetupUBWCInitialConfig (0x7cb188..0x7cb1a8) for UBWC_CTRL_2 (+0x50). */
static uint32_t ife780_calc_ubwc_ctrl2(QcomCamIfe780SurfaceFmt fmt, uint32_t h_init, uint32_t width)
{
    uint32_t tidx = 0U;
    if (fmt == IFE780_FMT_UBWC_NV12)         tidx = 0U;
    else if (fmt == IFE780_FMT_UBWC_NV12_4R) tidx = 1U;
    else if (fmt == IFE780_FMT_UBWC_TP10)    tidx = 2U;
    else return 0U;

    const Ife780UbwcTileInfo *ti = &kIfe780UbwcTiles[tidx];
    const uint32_t bpp_num = (uint32_t)ti->bpp_num;
    const uint32_t bpp_den = (uint32_t)ti->bpp_den;
    const uint32_t div_w   = (uint32_t)ti->meta_div_w;
    if (bpp_den == 0U || div_w == 0U) return 0U;

    const uint32_t rem_w   = width % bpp_den;
    const uint32_t w_al    = (rem_w != 0U) ? (width - rem_w + bpp_den) : width;
    const uint32_t left_b  = (uint32_t)(((uint64_t)h_init * (uint64_t)bpp_num) / (uint64_t)bpp_den);
    const uint32_t right_b = (uint32_t)((((uint64_t)h_init + (uint64_t)w_al) * (uint64_t)bpp_num) / (uint64_t)bpp_den);
    const uint32_t p_left  = left_b & 0x3FU;
    const uint32_t r_mod   = right_b & 0x3FU;
    const uint32_t p_right = (r_mod != 0U && div_w > r_mod) ? (div_w - r_mod) : 0U;
    return ((p_right & 0x3FU) << 23) | ((p_left & 0x3FU) << 16);
}

/* =========================================================================
 * 5. Chromatix -> Full IFE 780 Fixed-Point Compilers & LUT Packers
 * ========================================================================= */

void qcom_cam_ife780_compile_bls12(QcomCamSensorId sensor_id, uint32_t analog_gain_q8,
                                   QcomCamIfe780BlsCompiled *out)
{
    if (!out) return;
    ife780_zero_mem(out, sizeof(*out));
    qcom_cam_isp_black_level14(sensor_id, analog_gain_q8 ? analog_gain_q8 : 256U, out->bl14);

    /* Captured packets of all 14 modes: threshold 15360 (rear) / 16352 (OV32C) in bits [31:14], scale =
     * 2048 * 16383 / (16383 - threshold / 16) = 0x087F / 0x0888, offsets 0 (IFEDemuxBLS141 subtracts them). */
    const uint32_t thresh14 = qcom_cam_isp_bls12_threshold14(sensor_id);
    out->scale_q11 = (2048U * 16383U) / (16383U - thresh14 / 16U);
    out->regs[0] = (thresh14 & 0x3FFFFU) << 14;         /* 0x4B68 THRESHOLD_MAX */
    out->regs[1] = out->scale_q11 & 0x1FFFFU;           /* 0x4B6C SCALE_FACTOR */
}

void qcom_cam_ife780_compile_wb211(uint32_t g_q10, uint32_t b_q10, uint32_t r_q10,
                                   QcomCamIfe780WbCompiled *out)
{
    if (!out) return;
    ife780_zero_mem(out, sizeof(*out));
    const uint32_t g = ife780_clamp_u32(g_q10 ? g_q10 : 1024U, 256U, 0x7FFFU);
    const uint32_t b = ife780_clamp_u32(b_q10 ? b_q10 : 1024U, 256U, 0x7FFFU);
    const uint32_t r = ife780_clamp_u32(r_q10 ? r_q10 : 1024U, 256U, 0x7FFFU);
    out->g_q10 = (uint16_t)g;
    out->b_q10 = (uint16_t)b;
    out->r_q10 = (uint16_t)r;

    /* Exact binary- & silicon-verified G, B, R channel order & ceilings (live Xiaomi 13 SM8550):
     *   0x4568 = G, 0x456C = B, 0x4570 = R, packed into bits[31:17] (15-bit unsigned Q10)
     *   0x4574..0x4588 = 0x0F000000, 0x458C = 0x00101010, 0x4590 = 0x7FFFE000, 0x4594 = 0x0000030C. */
    out->regs[0]  = (g & 0x7FFFU) << 17;  /* 0x4568 GAIN_G */
    out->regs[1]  = (b & 0x7FFFU) << 17;  /* 0x456C GAIN_B */
    out->regs[2]  = (r & 0x7FFFU) << 17;  /* 0x4570 GAIN_R */
    out->regs[3]  = 0x0F000000U;          /* 0x4574..0x4588 highlight ceilings */
    out->regs[4]  = 0x0F000000U;
    out->regs[5]  = 0x0F000000U;
    out->regs[6]  = 0x0F000000U;
    out->regs[7]  = 0x0F000000U;
    out->regs[8]  = 0x0F000000U;
    out->regs[9]  = 0x00101010U;          /* 0x458C */
    out->regs[10] = 0x7FFFE000U;          /* 0x4590 */
    out->regs[11] = 0x0000030CU;          /* 0x4594 */
}

void qcom_cam_ife780_compile_wb211_d50(QcomCamSensorId sensor_id, QcomCamIfe780WbCompiled *out)
{
    if (!out) return;
    uint16_t rg_q10 = 512U, bg_q10 = 512U;
    qcom_cam_isp_golden_d50(sensor_id, &rg_q10, &bg_q10);
    const uint32_t r_q10 = (rg_q10 > 0U) ? ((1024U * 1024U + (uint32_t)(rg_q10 >> 1)) / (uint32_t)rg_q10) : 1024U;
    const uint32_t b_q10 = (bg_q10 > 0U) ? ((1024U * 1024U + (uint32_t)(bg_q10 >> 1)) / (uint32_t)bg_q10) : 1024U;
    qcom_cam_ife780_compile_wb211(1024U, b_q10, r_q10, out);
}

void qcom_cam_ife780_compile_cc141(const int16_t ccm_rgb_q10[9], int is_display_p3,
                                   QcomCamIfe780CcCompiled *out)
{
    if (!ccm_rgb_q10 || !out) return;
    ife780_zero_mem(out, sizeof(*out));
    out->is_display_p3 = is_display_p3 ? 1U : 0U;

    /* Step 1: Optional Display P3 premultiplication M_p3 = M_{sRGB->P3} * CCM_srgb in pure integer Q10 */
    int32_t rgb_q10[9];
    if (is_display_p3) {
        for (uint32_t r = 0U; r < 3U; r++) {
            for (uint32_t c = 0U; c < 3U; c++) {
                const int64_t acc = (int64_t)kIfe780SrgbToP3Q10[r * 3U + 0U] * (int64_t)ccm_rgb_q10[0U * 3U + c] +
                                    (int64_t)kIfe780SrgbToP3Q10[r * 3U + 1U] * (int64_t)ccm_rgb_q10[1U * 3U + c] +
                                    (int64_t)kIfe780SrgbToP3Q10[r * 3U + 2U] * (int64_t)ccm_rgb_q10[2U * 3U + c];
                rgb_q10[r * 3U + c] = ife780_round_div_i64(acc, 1024LL);
            }
        }
    } else {
        for (uint32_t k = 0U; k < 9U; k++) rgb_q10[k] = (int32_t)ccm_rgb_q10[k];
    }

    /* Step 2: Permute RGB [0=R,1=G,2=B] -> Hardware G, B, R order [0=G,1=B,2=R] */
    int32_t gbr_q10[9];
    gbr_q10[0] = rgb_q10[4]; gbr_q10[1] = rgb_q10[5]; gbr_q10[2] = rgb_q10[3]; /* G row: GG, GB, GR */
    gbr_q10[3] = rgb_q10[7]; gbr_q10[4] = rgb_q10[8]; gbr_q10[5] = rgb_q10[6]; /* B row: BG, BB, BR */
    gbr_q10[6] = rgb_q10[1]; gbr_q10[7] = rgb_q10[2]; gbr_q10[8] = rgb_q10[0]; /* R row: RG, RB, RR */

    /* Step 3: Dynamic Q_FACTOR selection (CC13Setting::CalculateHWSetting 0xfab220: scale = 2^(q_factor + 7)):
     *   q_factor = 3 (Q10, x1024) if max|c_q10| <= 2047  (IMX800/OV13B10/S5K3K1 D50)
     *   q_factor = 2 (Q9,  x512)  if max|c_q10| <= 4094  (OV32C ALL 5 CCT anchors where c00 in [2.15..2.56]!)
     *   q_factor = 1 (Q8,  x256)  if max|c_q10| <= 8188
     *   q_factor = 0 (Q7,  x128)  otherwise */
    int32_t max_abs = 0;
    for (uint32_t k = 0U; k < 9U; k++) {
        const int32_t a = ife780_iabs32(gbr_q10[k]);
        if (a > max_abs) max_abs = a;
    }
    uint8_t qf = 3U;
    if (max_abs > 2047) qf = 2U;
    if (max_abs > 4094) qf = 1U;
    if (max_abs > 8188) qf = 0U;
    out->q_factor = qf;

    const uint32_t rshift = (uint32_t)(3U - qf);
    const int32_t  target_sum = 1024 >> rshift;
    for (uint32_t k = 0U; k < 9U; k++) {
        int32_t v = gbr_q10[k];
        if (rshift > 0U) {
            v = ife780_round_div_i64((int64_t)v, (int64_t)(1U << rshift));
        }
        out->gbr_coeff[k] = (int16_t)ife780_clamp_i32(v, -2048, 2047);
    }
    /* Preserve exact gray-axis unity sum per row after Q-format rounding */
    for (uint32_t r = 0U; r < 3U; r++) {
        const int32_t sum = (int32_t)out->gbr_coeff[r * 3U + 0U] +
                            (int32_t)out->gbr_coeff[r * 3U + 1U] +
                            (int32_t)out->gbr_coeff[r * 3U + 2U];
        const int32_t diag = (int32_t)out->gbr_coeff[r * 3U + r] + (target_sum - sum);
        if (diag >= -2048 && diag <= 2047) {
            out->gbr_coeff[r * 3U + r] = (int16_t)diag;
        }
    }

    /* Step 4: Pack 10 hardware registers (0x5868..0x588C) per IFECC131Titan680::PackIQRegisterSetting (0xee7fa0) */
    out->regs[0] = ife780_pack_s12(out->gbr_coeff[0]) | (ife780_pack_s12(out->gbr_coeff[3]) << 16); /* GG, BG */
    out->regs[1] = ife780_pack_s12(out->gbr_coeff[6]);                                             /* RG */
    out->regs[2] = ife780_pack_s12(out->gbr_coeff[1]) | (ife780_pack_s12(out->gbr_coeff[4]) << 16); /* GB, BB */
    out->regs[3] = ife780_pack_s12(out->gbr_coeff[7]);                                             /* RB */
    out->regs[4] = ife780_pack_s12(out->gbr_coeff[2]) | (ife780_pack_s12(out->gbr_coeff[5]) << 16); /* GR, BR */
    out->regs[5] = ife780_pack_s12(out->gbr_coeff[8]);                                             /* RR */
    out->regs[6] = 0U; /* 0x5880 K_G */
    out->regs[7] = 0U; /* 0x5884 K_B */
    out->regs[8] = 0U; /* 0x5888 K_R */
    out->regs[9] = (uint32_t)(qf & 0x3U); /* 0x588C Q_FACTOR */
}

void qcom_cam_ife780_compile_cc141_sensor(QcomCamSensorId sensor_id, uint32_t cct_k,
                                          int is_display_p3, QcomCamIfe780CcCompiled *out)
{
    if (!out) return;
    int16_t ccm_q10[9];
    qcom_cam_isp_interp_ccm(sensor_id, cct_k ? cct_k : 5000U, ccm_q10);
    qcom_cam_ife780_compile_cc141(ccm_q10, is_display_p3, out);
}

void qcom_cam_ife780_pack_lsc421_luts(const QcomCamLscTable *lsc,
                                      uint32_t out_grr[IFE780_LSC_NODES],
                                      uint32_t out_gbb[IFE780_LSC_NODES],
                                      uint32_t out_grid[IFE780_LSC_NODES])
{
    /* Exact 14-bit DMI packing from IFELSC421Titan780 (libisphwsetting.so @ 0x2a9d0..0x2aa18
     * & camera.qcom.so @ 0x106e95c..0x106e984):
     *   tbl 1 (GRR):  (R_q10 & 0x3FFF) | ((Gr_q10 & 0x3FFF) << 14)
     *   tbl 2 (GBB):  (B_q10 & 0x3FFF) | ((Gb_q10 & 0x3FFF) << 14)
     *   tbl 3 (Ratio/Tintless): zeroed when MODULE_CFG bit[1] == 0 */
    for (uint32_t i = 0U; i < IFE780_LSC_NODES; i++) {
        uint32_t r  = 1024U, gr = 1024U, gb = 1024U, b = 1024U;
        if (lsc && lsc->valid) {
            r  = ife780_clamp_u32(lsc->gain_q10[0][i], 1024U, 0x3FFFU);
            gr = ife780_clamp_u32(lsc->gain_q10[1][i], 1024U, 0x3FFFU);
            gb = ife780_clamp_u32(lsc->gain_q10[2][i], 1024U, 0x3FFFU);
            b  = ife780_clamp_u32(lsc->gain_q10[3][i], 1024U, 0x3FFFU);
        }
        if (out_grr)  out_grr[i]  = (r & 0x3FFFU) | ((gr & 0x3FFFU) << 14);
        if (out_gbb)  out_gbb[i]  = (b & 0x3FFFU) | ((gb & 0x3FFFU) << 14);
        if (out_grid) out_grid[i] = 0U;
    }
}

/* Tables 4 to 7, which 0x4360 bit 4 multiplies onto the mesh by the distance from the centre: radii, gains, and the slope and shift
 * between two entries (LSC421Setting::CalculateHWSetting, camera.qcom.so 0x106fa9c to 0x10700f0; packed by libisphwsetting.so
 * 0x2ad20). The radii are those of lsc42_ife_v2, one set in the tuning of all four cameras (OV32C file offset 6862330), times 4096.
 * Every radial gain of that tuning is 1.0, 1024 here, so that the slopes and shifts of tables 7 and 6 are zero. */
void qcom_cam_ife780_pack_lsc421_radial(uint32_t out[2U * IFE780_LSC_RADIAL_DMI_BYTES / 4U])
{
    static const uint16_t kRadii[64] QCOM_CAM_RO_DATA = {
        0U, 61U, 127U, 188U, 254U, 319U, 381U, 446U, 512U, 573U, 639U, 700U, 766U, 831U, 893U, 958U,
        1024U, 1085U, 1151U, 1212U, 1278U, 1343U, 1405U, 1470U, 1536U, 1597U, 1663U, 1724U, 1790U, 1855U, 1917U, 1982U,
        2048U, 2109U, 2175U, 2236U, 2302U, 2367U, 2429U, 2494U, 2560U, 2621U, 2687U, 2748U, 2814U, 2879U, 2941U, 3006U,
        3072U, 3133U, 3199U, 3260U, 3326U, 3391U, 3453U, 3518U, 3584U, 3645U, 3711U, 3772U, 3838U, 3903U, 3965U, 4030U,
    };
    for (uint32_t i = 0U; i < 256U; i++) {
        out[i]        = kRadii[i & 63U];
        out[i + 256U] = 1024U;
    }
}

/* Exact Xiaomi 13 camera.qcom.so LSC421 subgrid solver (0x10736d0) in pure integer arithmetic. */
static void ife780_lsc421_calc_subgrid(uint32_t in_w, uint32_t in_h,
                                       uint32_t *out_sub_log2,
                                       uint32_t *out_h_start, uint32_t *out_v_start,
                                       uint32_t *out_sub_w, uint32_t *out_sub_h,
                                       uint32_t *out_mesh_h, uint32_t *out_mesh_v)
{
    const uint32_t quad_w = (in_w >= 2U) ? (in_w >> 1) : 1U;
    const uint32_t quad_h = (in_h >= 2U) ? (in_h >> 1) : 1U;
    uint32_t mesh_h = 16U;
    uint32_t mesh_v = 12U;
    uint32_t sub_log2 = 4U;
    uint32_t sub_w = 0U, sub_h = 0U, h_pad = 0U, v_pad = 0U;

    for (;;) {
        if (sub_log2 == 0U) {
            if (mesh_h < 9U || mesh_v < 7U) {
                break;
            }
            mesh_h -= 4U;
            mesh_v -= 3U;
            sub_log2 = 3U;
        } else {
            sub_log2--;
        }
        const uint32_t sub_cnt = 1U << sub_log2;
        const uint32_t raw_bw  = (quad_w + mesh_h - 1U) / mesh_h;
        sub_w = (raw_bw + sub_cnt - 1U) >> sub_log2;
        const uint32_t blk_w   = sub_w << sub_log2;
        h_pad = (blk_w * mesh_h >= quad_w) ? (blk_w * mesh_h - quad_w) : 0U;

        const uint32_t raw_bh  = (quad_h + mesh_v - 1U) / mesh_v;
        sub_h = (raw_bh + sub_cnt - 1U) >> sub_log2;
        const uint32_t blk_h   = sub_h << sub_log2;
        v_pad = (blk_h * mesh_v >= quad_h) ? (blk_h * mesh_v - quad_h) : 0U;

        if (blk_w < 18U || blk_h < 9U || sub_w < 9U || sub_h < 9U ||
            h_pad >= blk_w || v_pad >= blk_h) {
            continue;
        }
        const uint32_t h_off = (h_pad + 1U) >> 1;
        if (blk_w < h_off + 18U) continue;
        if (sub_w - (h_off % sub_w) < 9U) continue;
        break;
    }

    *out_sub_log2 = sub_log2;
    *out_h_start  = (h_pad + 1U) >> 1;
    *out_v_start  = (v_pad + 1U) >> 1;
    *out_sub_w    = sub_w ? sub_w : 9U;
    *out_sub_h    = sub_h ? sub_h : 9U;
    *out_mesh_h   = mesh_h;
    *out_mesh_v   = mesh_v;
}

/* Catmull-Rom weights for nodes -1, 0, +1, +2 at fraction f_q15; the four Q16 weights add up to 65536. */
static void lsc_cubic_weights(int32_t f_q15, int32_t w[4])
{
    const int32_t f1 = f_q15;
    const int32_t f2 = (int32_t)(((int64_t)f1 * f1) >> 15);
    const int32_t f3 = (int32_t)(((int64_t)f2 * f1) >> 15);
    w[0] = 2 * f2 - f3 - f1;
    w[2] = f1 + 4 * f2 - 3 * f3;
    w[3] = f3 - f2;
    w[1] = 65536 - w[0] - w[2] - w[3];
}

/* LSC421Setting::ScaleTables (camera.qcom.so 0x1073890): resample the 17x13 mesh of the full sensor field onto
 * the hardware grid of the streamed window, in Bayer quads. The mesh gains a border row and column by linear
 * extrapolation; interior hardware nodes use Catmull-Rom weights, the outer ring uses bilinear weights.
 * Nodes are rounded to Q10 and clamped to [0x400, 0x3FFF] (CalculateHWSetting 0x106c7f0..0x106c824). */
int qcom_cam_ife780_lsc421_scale(const uint32_t mesh_q16[4][FUXI_EEPROM_LSC_NODES], const QcomCamLscWindow *win,
                                 int32_t ext[QCOM_CAM_LSC_EXT_H][QCOM_CAM_LSC_EXT_W], QcomCamLscTable *out)
{
    if (!mesh_q16 || !win || !ext || !out || win->full_w < 64U || win->full_h < 64U || win->scale == 0U ||
        win->stream_w * win->scale > win->full_w || win->stream_h * win->scale > win->full_h) {
        return -1;
    }
    uint32_t sub_log2 = 0U, h_start = 0U, v_start = 0U, sub_w = 0U, sub_h = 0U, mesh_h = 0U, mesh_v = 0U;
    ife780_lsc421_calc_subgrid(win->stream_w, win->stream_h, &sub_log2, &h_start, &v_start,
                               &sub_w, &sub_h, &mesh_h, &mesh_v);
    if (mesh_h != FUXI_EEPROM_LSC_W - 1U || mesh_v != FUXI_EEPROM_LSC_H - 1U) return -2;

    const int32_t s     = (int32_t)win->scale;
    const int32_t blk_w = (int32_t)(sub_w << sub_log2) * s;
    const int32_t blk_h = (int32_t)(sub_h << sub_log2) * s;
    const int32_t x_org = (int32_t)((win->full_w - win->stream_w * win->scale) >> 2) - (int32_t)h_start * s;
    const int32_t y_org = (int32_t)((win->full_h - win->stream_h * win->scale) >> 2) - (int32_t)v_start * s;
    const int32_t den_x = (int32_t)(win->full_w >> 1) - 1;
    const int32_t den_y = (int32_t)(win->full_h >> 1) - 1;

    for (uint32_t ch = 0U; ch < 4U; ch++) {
        for (uint32_t r = 0U; r < FUXI_EEPROM_LSC_H; r++) {
            for (uint32_t c = 0U; c < FUXI_EEPROM_LSC_W; c++) {
                ext[r + 1U][c + 1U] = (int32_t)mesh_q16[ch][r * FUXI_EEPROM_LSC_W + c];
            }
            ext[r + 1U][0]                  = 2 * ext[r + 1U][1] - ext[r + 1U][2];
            ext[r + 1U][FUXI_EEPROM_LSC_W + 1U] = 2 * ext[r + 1U][FUXI_EEPROM_LSC_W] - ext[r + 1U][FUXI_EEPROM_LSC_W - 1U];
        }
        /* Corners extrapolate along the diagonal, the rest of the border along its column. */
        for (uint32_t c = 0U; c < QCOM_CAM_LSC_EXT_W; c++) {
            const uint32_t c1 = (c == 0U) ? 1U : ((c == FUXI_EEPROM_LSC_W + 1U) ? FUXI_EEPROM_LSC_W : c);
            const uint32_t c2 = (c == 0U) ? 2U : ((c == FUXI_EEPROM_LSC_W + 1U) ? FUXI_EEPROM_LSC_W - 1U : c);
            ext[0][c] = 2 * ext[1][c1] - ext[2][c2];
            ext[FUXI_EEPROM_LSC_H + 1U][c] = 2 * ext[FUXI_EEPROM_LSC_H][c1] - ext[FUXI_EEPROM_LSC_H - 1U][c2];
        }

        for (uint32_t r = 0U; r < FUXI_EEPROM_LSC_H; r++) {
            const int32_t ny = (y_org + (int32_t)r * blk_h) * (int32_t)(FUXI_EEPROM_LSC_H - 1U) + den_y;
            const int32_t iy = ife780_clamp_i32(ny / den_y, 0, (int32_t)FUXI_EEPROM_LSC_H);
            const int32_t fy = ife780_clamp_i32(((ny - iy * den_y) << 15) / den_y, 0, 32768);
            for (uint32_t c = 0U; c < FUXI_EEPROM_LSC_W; c++) {
                const int32_t nx = (x_org + (int32_t)c * blk_w) * (int32_t)(FUXI_EEPROM_LSC_W - 1U) + den_x;
                const int32_t ix = ife780_clamp_i32(nx / den_x, 0, (int32_t)FUXI_EEPROM_LSC_W);
                const int32_t fx = ife780_clamp_i32(((nx - ix * den_x) << 15) / den_x, 0, 32768);
                int64_t g;
                if (r == 0U || c == 0U || r == FUXI_EEPROM_LSC_H - 1U || c == FUXI_EEPROM_LSC_W - 1U ||
                    iy < 1 || ix < 1 || iy > (int32_t)FUXI_EEPROM_LSC_H - 1 || ix > (int32_t)FUXI_EEPROM_LSC_W - 1) {
                    const int64_t top = (int64_t)ext[iy][ix] * (32768 - fx) + (int64_t)ext[iy][ix + 1] * fx;
                    const int64_t bot = (int64_t)ext[iy + 1][ix] * (32768 - fx) + (int64_t)ext[iy + 1][ix + 1] * fx;
                    g = ((top >> 15) * (32768 - fy) + (bot >> 15) * fy) >> 15;
                } else {
                    int32_t wx[4], wy[4];
                    lsc_cubic_weights(fx, wx);
                    lsc_cubic_weights(fy, wy);
                    g = 0;
                    for (int32_t j = 0; j < 4; j++) {
                        int64_t row = 0;
                        for (int32_t k = 0; k < 4; k++) row += (int64_t)ext[iy - 1 + j][ix - 1 + k] * wx[k];
                        g += (row >> 16) * wy[j];
                    }
                    g >>= 16;
                }
                const int32_t q10 = (int32_t)((g + 32) >> 6);
                out->gain_q10[ch][r * FUXI_EEPROM_LSC_W + c] = (uint16_t)ife780_clamp_i32(q10, 0x400, 0x3FFF);
            }
        }
    }
    out->valid = 1U;
    return 0;
}

void qcom_cam_ife780_pack_gamma151_lut(QcomCamSensorId sensor_id, uint32_t curve,
                                       uint32_t out_lut[IFE780_GAMMA151_ENTRIES])
{
    if (!out_lut) return;
    if (curve == QCOM_CAM_IFE_GAMMA_OFFICIAL) {
        /* Gamma151Setting::CalculateHWSetting 0x1022ac0 at contrast level 5 */
        const uint16_t *k = qcom_cam_isp_ife_gamma_knots(sensor_id);
        for (uint32_t i = 0U; i < IFE780_GAMMA151_ENTRIES; i++) {
            out_lut[i] = (uint32_t)k[i] | (((uint32_t)(k[i + 1U] - k[i]) & 0xFFFU) << 12);
        }
        return;
    }
    const uint8_t *g257 = qcom_cam_isp_sensor_gamma_lut(sensor_id);
    /* Scale 8-bit 257-knot Chromatix curve to Titan 780 12-bit internal domain [0..4095],
     * packing word[i] = ((delta & 0xFFF) << 12) | (y[i] & 0xFFF) per Gamma15Setting (0xfaf470).
     * Clamp y1 <= 4095 so y0 + delta never overflows 12-bit SRAM (4096 -> 0 highlight wrap!). */
    for (uint32_t i = 0U; i < IFE780_GAMMA151_ENTRIES; i++) {
        const uint32_t g0 = g257 ? (uint32_t)g257[i] : i;
        const uint32_t g1 = g257 ? (uint32_t)g257[i + 1U] : ((i + 1U < 256U) ? (i + 1U) : 255U);
        const uint32_t y0 = (g0 << 4) | (g0 >> 4);
        const uint32_t y1 = (g1 >= 255U) ? 4095U : ((g1 << 4) | (g1 >> 4));
        const int32_t delta = ife780_clamp_i32((int32_t)y1 - (int32_t)y0, -2048, 2047);
        out_lut[i] = (y0 & 0xFFFU) | ((((uint32_t)delta) & 0xFFFU) << 12);
    }
}

void qcom_cam_ife780_pack_gamma151_linear_lut(uint32_t out_lut[IFE780_GAMMA151_ENTRIES])
{
    if (!out_lut) return;
    /* Clean 12-bit linear identity [0..4095] for Path A (IFE -> UBWC TP10 -> IPE) where
     * IPE0 Pst2 Gamma15 (0x014E08) applies the display sRGB tone curve (zero double-gamma,
     * zero highlight wrap at i=255: y0=4080, delta=15 -> 4095). */
    for (uint32_t i = 0U; i < IFE780_GAMMA151_ENTRIES; i++) {
        const uint32_t y0 = i * 16U;
        const uint32_t delta = (i == (IFE780_GAMMA151_ENTRIES - 1U)) ? 15U : 16U;
        out_lut[i] = (y0 & 0xFFFU) | ((delta & 0xFFFU) << 12);
    }
}

void qcom_cam_ife780_pack_uvgamma101_lut(uint32_t out_lut[IFE780_UVGAMMA101_ENTRIES])
{
    if (!out_lut) return;
    /* Live Titan 780 silicon-verified IFEUVGamma101 (0x6308) SRAM mask is 0x000FFFFF (20-bit):
     *   128 piecewise-linear entries spanning 10-bit [0..1023],
     *   word[i] = (base10 & 0x3FF) | ((delta10 & 0x3FF) << 10).
     *   Unity 1:1 identity curve: base = i * 8, delta = 8 (7 at i=127 -> 1023).
     *   (IPE0 UVGamma101 0x10E08 is 28-bit / 14-bit and uses qcom_cam_ipe_pack_uvgamma101_lut.) */
    for (uint32_t i = 0U; i < IFE780_UVGAMMA101_ENTRIES; i++) {
        const uint32_t y0 = (i * 8U) & 0x3FFU;
        const uint32_t delta = ((i == (IFE780_UVGAMMA101_ENTRIES - 1U)) ? 7U : 8U) & 0x3FFU;
        out_lut[i] = y0 | (delta << 10);
    }
}

void qcom_cam_ife780_pack_dsx_luts(uint32_t out_y[IFE780_DSX_Y_WORDS],
                                   uint32_t out_c[IFE780_DSX_C_WORDS])
{
    /* Exact Xiaomi 13 camera.qcom.so IPEDSX101Titan780 (0xf6c320..0xf6ca2c) DMI packing:
     *   - Two 13-bit signed weights per 32-bit word: bits[12:0] even tap, bits[28:16] odd tap
     *   - DSX_Y (0xA008): 192 words (768 B) = 32 phases x 6 words (12 taps/phase)
     *   - DSX_C (0xA208):  96 words (384 B) = 32 phases x 3 words ( 6 taps/phase)
     *   Normalized 4:1 box filter (4 x 256 = 1024 = 1.0 in Q10 per phase). */
    const uint32_t pair_256 = (256U & 0x1FFFU) | ((256U & 0x1FFFU) << 16);
    const uint32_t hi_256   = (256U & 0x1FFFU) << 16;
    const uint32_t lo_256   = (256U & 0x1FFFU);

    if (out_y) {
        for (uint32_t ph = 0U; ph < 32U; ph++) {
            const uint32_t base = ph * 6U;
            out_y[base + 0U] = 0U;
            out_y[base + 1U] = 0U;
            out_y[base + 2U] = pair_256;
            out_y[base + 3U] = pair_256;
            out_y[base + 4U] = 0U;
            out_y[base + 5U] = 0U;
        }
    }
    if (out_c) {
        for (uint32_t ph = 0U; ph < 32U; ph++) {
            const uint32_t base = ph * 3U;
            out_c[base + 0U] = hi_256;
            out_c[base + 1U] = pair_256;
            out_c[base + 2U] = lo_256;
        }
    }
}

int qcom_cam_ife780_cst12_regs(QcomCamIfe780ColorSpace cs, uint32_t out_regs[18])
{
    if (!out_regs || (uint32_t)cs >= (uint32_t)IFE780_CS_COUNT) return -1;
    const Ife780Cst12Preset *p = &kIfe780Cst12Table[cs];
    /* Exact live Xiaomi 13 SM8550 IFECST12 layout (0x6168..0x61AC):
     *   Titan 780 hardware channel order is (G, B, R), NOT (R, G, B), and post_off is at +0x08 (regs[2])!
     *     regs[0] (+0x00): [12:0]=coeff_G, [28:16]=coeff_B
     *     regs[1] (+0x04): [12:0]=coeff_R
     *     regs[2] (+0x08): post_offset << 19  (0x00000000 for Y full, 0x40000000 for Cb/Cr +512)
     *     regs[3] (+0x0C): pre_offset (0)
     *     regs[4] (+0x10): clamp_min << 20
     *     regs[5] (+0x14): clamp_max << 20 */
    for (uint32_t c = 0U; c < 3U; c++) {
        const uint32_t base = c * 6U;
        out_regs[base + 0U] = ife780_pack_s13(p->m[c][1]) | (ife780_pack_s13(p->m[c][2]) << 16); /* G, B */
        out_regs[base + 1U] = ife780_pack_s13(p->m[c][0]);                                      /* R */
        out_regs[base + 2U] = ife780_pack_s13(p->post_off[c]) << 19;                            /* post_off */
        out_regs[base + 3U] = 0U;                                                               /* pre_off */
        out_regs[base + 4U] = ((uint32_t)p->clamp_min[c] & 0xFFFU) << 20;
        out_regs[base + 5U] = ((uint32_t)p->clamp_max[c] & 0xFFFU) << 20;
    }
    return 0;
}

/* =========================================================================
 * 6. RT-CDM 2.1 Full IFE 780 IPP & BUS_WR Command Buffer Emitters
 * ========================================================================= */

uint32_t qcom_cam_ife780_wm_addr_cfg_off(uint8_t wm_id)
{
    /* Binary-verified camera.ko vfe780_bus_hw_info quirk:
     * WM[1] (VIDEO_FULL_C) aliases WM[0]'s addr_cfg at 0x0E70 instead of 0x0F70! */
    if (wm_id == (uint8_t)IFE780_WM_VIDEO_FULL_C) {
        return IFE780_WM_BASE(IFE780_WM_VIDEO_FULL_Y) + IFE780_WM_ADDR_CFG; /* 0x0E70 */
    }
    return IFE780_WM_BASE((uint32_t)wm_id) + IFE780_WM_ADDR_CFG;
}

int qcom_cam_ife780_emit_safe_bypass(QcomCamCdmBuf *buf)
{
    if (!buf) return -1;
    const uint32_t mod_cnt = (uint32_t)(sizeof(kIfe780SafeBypassRegs) / sizeof(kIfe780SafeBypassRegs[0]));
    const uint32_t wm_cnt  = 20U; /* Disable stale BUS_WR WM[0..19] CFG registers on stream init */
    QcomCamCdmRegPair pairs[(sizeof(kIfe780SafeBypassRegs) / sizeof(kIfe780SafeBypassRegs[0])) + 20U];
    for (uint32_t i = 0U; i < mod_cnt; i++) {
        pairs[i].offset = kIfe780SafeBypassRegs[i];
        pairs[i].value  = 0U;
    }
    for (uint32_t w = 0U; w < wm_cnt; w++) {
        pairs[mod_cnt + w].offset = IFE780_WM_BASE(w) + IFE780_WM_CFG;
        pairs[mod_cnt + w].value  = 0U;
    }
    return qcom_cam_cdm_emit_reg_random(buf, pairs, mod_cnt + wm_cnt);
}

static uint32_t ife780_mnds_interp_reso(uint32_t in_dim, uint32_t out_dim)
{
    if (out_dim == 0U) return 3U;
    if (in_dim > out_dim * 64U) return 0U;
    if (in_dim > out_dim * 32U) return 1U;
    if (in_dim > out_dim * 16U) return 2U;
    return 3U;
}

static uint32_t ife780_mnds_aa_weight(uint32_t in_dim, uint32_t out_dim)
{
    if (out_dim == 0U || in_dim <= out_dim || in_dim >= out_dim * 2U) return 0U;
    const uint32_t w = (uint32_t)((((uint64_t)(2U * out_dim - in_dim) * 16ULL) + (uint64_t)(out_dim >> 1)) /
                                  (uint64_t)out_dim);
    return (w > 15U) ? 15U : w;
}

static int ife780_emit_mnds23_ex(QcomCamCdmBuf *buf, uint32_t mnds_base,
                                 uint32_t stripe_in_w, uint32_t in_h,
                                 uint32_t step_in_w, uint32_t step_out_w, uint32_t out_h,
                                 uint32_t pre_first_x, uint32_t pre_last_x,
                                 uint32_t h_phase_init_override,
                                 int use_phase_override, int enable_pre_crop)
{
    if (!buf || stripe_in_w == 0U || in_h == 0U || step_in_w == 0U || step_out_w == 0U || out_h == 0U) return -1;
    if (step_out_w > step_in_w || out_h > in_h || pre_first_x >= stripe_in_w) return -2;
    if (pre_last_x >= stripe_in_w || pre_last_x < pre_first_x) pre_last_x = stripe_in_w - 1U;

    /* Exact live Xiaomi 13 SM8550 MNDS23 10-reg layout (verified across all 4 cameras & 14 modes):
     *   +0x00 MODULE_CFG:   bit[0]=EN (1), bit[8]=PRE_CROP_EN (1 on dual-IFE, 0 on single-IFE)
     *   +0x04 CONFIG:       bit[9]=H_EN (1), bit[10]=V_EN (1) (= 0x600)
     *   +0x08 IN_SIZE:      [29:16]=(mnds_in_w-1), [13:0]=(in_h-1)
     *   +0x0C H_PHASE_STEP: [31:30]=h_reso, [28:0]=Q21 step (full_in_w / full_out_w)
     *   +0x10 H_PHASE_INIT: [28:0]=Q21 phase init
     *   +0x14 V_PHASE_STEP: [31:30]=v_reso, [28:0]=Q21 step (in_h / out_h)
     *   +0x18 V_PHASE_INIT: [28:0]=Q21 phase init (0 for chroma when ratio >= 2!)
     *   +0x1C PRE_CROP_V:   [29:16]=0, [13:0]=(in_h-1)
     *   +0x20 PRE_CROP_H:   [29:16]=pre_first_x, [13:0]=pre_last_x
     *   +0x24 AA_WEIGHT:    [19:16]=aa_h, [3:0]=aa_v */
    const uint32_t pre_crop_en = (enable_pre_crop || pre_first_x != 0U || pre_last_x < (stripe_in_w - 1U)) ? 1U : 0U;
    const uint32_t mnds_in_w   = (pre_last_x - pre_first_x) + 1U;
    const uint32_t mod_cfg     = 1U | (pre_crop_en << 8);
    const uint32_t cfg_reg     = (1U << 9) | (1U << 10);

    const uint32_t h_reso = ife780_mnds_interp_reso(step_in_w, step_out_w);
    const uint32_t v_reso = ife780_mnds_interp_reso(in_h, out_h);
    const uint32_t h_step_q21 = (uint32_t)((((uint64_t)step_in_w << 21) + (uint64_t)(step_out_w >> 1)) / (uint64_t)step_out_w);
    const uint32_t v_step_q21 = (uint32_t)((((uint64_t)in_h << 21) + (uint64_t)(out_h >> 1)) / (uint64_t)out_h);

    const uint32_t h_phase = use_phase_override
                                 ? (h_phase_init_override & 0x1FFFFFFFU)
                                 : ife780_mnds_aa_phase_init(step_in_w, step_out_w);
    const uint32_t v_phase = ife780_mnds_aa_phase_init(in_h, out_h);

    /* Official Xiaomi 13 Dual-IFE (imx800_video_4k: 0x8084=0x0000000f) vs Single-IFE (ov13b10_video_4k:
     * 0x8084=0x000f000f): horizontal AA (aa_h) MUST be 0 on Dual-IFE (use_phase_override != 0)! */
    const uint32_t aa_h = use_phase_override ? 0U : ife780_mnds_aa_weight(step_in_w, step_out_w);
    const uint32_t aa_v = ife780_mnds_aa_weight(in_h, out_h);

    uint32_t regs[10];
    regs[0] = mod_cfg;
    regs[1] = cfg_reg;
    regs[2] = (((mnds_in_w - 1U) & 0x3FFFU) << 16) | ((in_h - 1U) & 0x3FFFU);
    regs[3] = (h_reso << 30) | (h_step_q21 & 0x1FFFFFFFU);
    regs[4] = h_phase;
    regs[5] = (v_reso << 30) | (v_step_q21 & 0x1FFFFFFFU);
    regs[6] = v_phase;
    regs[7] = (in_h - 1U) & 0x3FFFU; /* PRE_CROP_V: first_y=0, last_y=in_h-1 */
    regs[8] = ((pre_first_x & 0x3FFFU) << 16) | (pre_last_x & 0x3FFFU); /* PRE_CROP_H */
    regs[9] = ((aa_h & 0xFU) << 16) | (aa_v & 0xFU);
    return qcom_cam_cdm_emit_reg_cont(buf, mnds_base, regs, 10U);
}

int qcom_cam_ife780_emit_mnds23(QcomCamCdmBuf *buf, uint32_t mnds_base,
                                uint32_t in_w, uint32_t in_h,
                                uint32_t out_w, uint32_t out_h,
                                uint32_t h_pixel_offset, uint32_t h_phase_init_override,
                                int use_phase_override, int is_chroma)
{
    (void)is_chroma;
    return ife780_emit_mnds23_ex(buf, mnds_base, in_w, in_h, in_w, out_w, out_h,
                                 h_pixel_offset, (in_w > 0U) ? (in_w - 1U) : 0U,
                                 h_phase_init_override, use_phase_override,
                                 (h_pixel_offset != 0U) ? 1 : 0);
}

/* Compute uniform MNDS vertical output height + vertical center-crop start when
 * output aspect ratio is wider than sensor (e.g. 4:3 -> 16:9).
 * Matches golden ov32c (3264x2448 -> 1920x1080: scale_h=1440, v_first_y=180) and
 * keeps chroma MNDS23 vertical downscale <= 8.0x (eliminates 0x0064=0x20 violation). */
static void ife780_calc_mnds_scale_h(uint32_t in_w, uint32_t in_h,
                                     uint32_t out_w, uint32_t out_h,
                                     uint32_t *out_scale_h, uint32_t *out_v_first_y)
{
    uint32_t scale_h = out_h;
    if (in_w > 0U && (uint64_t)in_h * (uint64_t)out_w > (uint64_t)in_w * (uint64_t)out_h) {
        uint32_t sh = (uint32_t)(((uint64_t)out_w * (uint64_t)in_h) / (uint64_t)in_w);
        sh &= ~1U;
        if (sh < out_h) sh = out_h;
        if (sh > in_h)  sh = in_h;
        scale_h = sh;
    }
    uint32_t v_first_y = (scale_h > out_h) ? (((scale_h - out_h) / 2U) & ~1U) : 0U;
    if (out_scale_h)   *out_scale_h   = scale_h;
    if (out_v_first_y) *out_v_first_y = v_first_y;
}

static int ife780_emit_output_path(QcomCamCdmBuf *buf,
                                   uint32_t mnds_y_base, uint32_t mnds_c_base,
                                   uint32_t rnd_base, uint32_t crop_base,
                                   uint32_t in_w, uint32_t in_h,
                                   uint32_t out_w, uint32_t out_h,
                                   int enable_chroma, int is_10bit,
                                   const QcomCamIfe780StripeGeom *stripe)
{
    const uint32_t stripe_in_w = stripe ? (uint32_t)stripe->stripe_in_w : in_w;
    const uint32_t eff_out_w   = stripe ? (uint32_t)stripe->out_w : out_w;
    const uint32_t h_off_y     = stripe ? (uint32_t)stripe->mnds_y_pixel_offset : 0U;
    const uint32_t h_off_c     = stripe ? (uint32_t)stripe->mnds_c_pixel_offset : 0U;
    const int      is_dual     = (stripe != NULL) ? 1 : 0;

    uint32_t scale_h = out_h, v_first_y = 0U;
    ife780_calc_mnds_scale_h(in_w, in_h, out_w, out_h, &scale_h, &v_first_y);
    const uint32_t v_last_y  = v_first_y + out_h - 1U;
    const uint32_t v_first_c = v_first_y / 2U;

    /* Exact solved MNDS23 pre-crop right edge (guarantees Y_out == 2*C_out & mod-4 for DSX/DS4,
     * with ZERO mismatch between MNDS23 actual output and downstream DSX/DISP_DS4 input width!). */
    const uint32_t pre_last_x = (is_dual && stripe->mnds_pre_last_x >= h_off_y &&
                                 stripe->mnds_pre_last_x < stripe_in_w)
                                    ? (uint32_t)stripe->mnds_pre_last_x
                                    : (stripe_in_w - 1U);
    const int pre_crop_y = (is_dual && (h_off_y != 0U || pre_last_x < (stripe_in_w - 1U))) ? 1 : 0;
    int rc = ife780_emit_mnds23_ex(buf, mnds_y_base, stripe_in_w, in_h, in_w, out_w, scale_h,
                                   h_off_y, pre_last_x, stripe ? stripe->mnds_y_phase_init : 0U, is_dual,
                                   pre_crop_y);
    if (rc != 0) return rc;

    const uint32_t full_cw  = (out_w >= 2U) ? (out_w / 2U) : 1U;
    const uint32_t out_cw   = (eff_out_w >= 2U) ? (eff_out_w / 2U) : 1U;
    const uint32_t scale_ch = (scale_h >= 2U) ? (scale_h / 2U) : 1U;
    const uint32_t out_ch   = (out_h >= 2U) ? (out_h / 2U) : 1U;
    const uint32_t v_last_c = v_first_c + out_ch - 1U;
    if (enable_chroma) {
        const int pre_crop_c = (h_off_c != 0U || pre_last_x < (stripe_in_w - 1U)) ? 1 : 0;
        rc = ife780_emit_mnds23_ex(buf, mnds_c_base, stripe_in_w, in_h, in_w, full_cw, scale_ch,
                                   h_off_c, pre_last_x, stripe ? stripe->mnds_c_phase_init : 0U, is_dual,
                                   pre_crop_c);
        if (rc != 0) return rc;
    } else {
        uint32_t zero = 0U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, mnds_c_base, &zero, 1U);
        if (rc != 0) return rc;
    }

    uint32_t rc_y_cfg = 0x00000E01U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_base, &rc_y_cfg, 1U);
    if (rc != 0) return rc;

    const uint32_t cy_first = stripe ? (uint32_t)stripe->out_crop_first_y : 0U;
    const uint32_t cy_last  = (stripe && stripe->out_crop_last_y >= stripe->out_crop_first_y)
                                  ? (uint32_t)stripe->out_crop_last_y
                                  : (eff_out_w - 1U);
    uint32_t crop_y[2];
    crop_y[0] = ((v_first_y & 0x3FFFU) << 16) | (v_last_y & 0x3FFFU); /* +0x08 CROP_V */
    crop_y[1] = ((cy_first & 0x3FFFU) << 16) | (cy_last & 0x3FFFU);   /* +0x0C CROP_H */
    rc = qcom_cam_cdm_emit_reg_cont(buf, crop_base, crop_y, 2U);
    if (rc != 0) return rc;

    uint32_t rc_y_regs[10];
    ife780_zero_mem(rc_y_regs, sizeof(rc_y_regs));
    rc_y_regs[1] = is_10bit ? 0x06U : 0x16U;
    rc_y_regs[6] = is_10bit ? 0x3FFU : 0xFFU;
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_base + 0x10U, rc_y_regs, 10U);
    if (rc != 0) return rc;

    const uint32_t rnd_c_base  = rnd_base + 0x200U;
    const uint32_t crop_c_base = crop_base + 0x200U;
    if (enable_chroma) {
        uint32_t rc_c_cfg = 0x00003E01U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base, &rc_c_cfg, 1U);
        if (rc != 0) return rc;

        const uint32_t cc_first = stripe ? (uint32_t)stripe->out_crop_first_c : 0U;
        const uint32_t cc_last  = (stripe && stripe->out_crop_last_c >= stripe->out_crop_first_c)
                                      ? (uint32_t)stripe->out_crop_last_c
                                      : (out_cw - 1U);
        uint32_t crop_c[2];
        crop_c[0] = ((v_first_c & 0x3FFFU) << 16) | (v_last_c & 0x3FFFU); /* +0x08 CROP_V */
        crop_c[1] = ((cc_first & 0x3FFFU) << 16) | (cc_last & 0x3FFFU);   /* +0x0C CROP_H */
        rc = qcom_cam_cdm_emit_reg_cont(buf, crop_c_base, crop_c, 2U);
        if (rc != 0) return rc;

        uint32_t rc_c_regs[10];
        ife780_zero_mem(rc_c_regs, sizeof(rc_c_regs));
        rc_c_regs[1] = is_10bit ? 0x07U : 0x17U;
        rc_c_regs[3] = is_10bit ? 0x07U : 0x17U;
        rc_c_regs[6] = is_10bit ? 0x3FFU : 0xFFU;
        rc_c_regs[7] = is_10bit ? 0x3FFU : 0xFFU;
        return qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base + 0x10U, rc_c_regs, 10U);
    } else {
        uint32_t rc_c_off = 0U;
        return qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base, &rc_c_off, 1U);
    }
}

/* Exact official Xiaomi 13 Titan 780 DS4/DSX/DS16 + RNDCLAMP geometry & CDM emitters
 * (verified verbatim across all 14 golden dumps: ov13b10, imx800, ov32c, s5k3k1).
 * DS4/DSX taps pre-crop directly from MNDS23 output (mnds_out_w); DS16 taps directly from DS4/DSX output! */
typedef struct Ife780DsGeom {
    uint32_t mnds_w;
    uint32_t full_h;
    uint32_t ds4_in_w;
    uint32_t ds4_h;
    uint32_t ds4_crop_first_y;
    uint32_t ds4_crop_w;
    uint32_t ds4_wm_w;
    uint32_t ds4_wm_h;
    uint32_t ds4_wm_h_init;
    uint32_t ds4_stride;
    uint32_t ds16_in_w;
    uint32_t ds16_h;
    uint32_t ds16_crop_first_y;
    uint32_t ds16_crop_w;
    uint32_t ds16_wm_w;
    uint32_t ds16_wm_h;
    uint32_t ds16_wm_h_init;
    uint32_t ds16_stride;
} Ife780DsGeom;

static void ife780_calc_ds_geom(uint32_t full_w, uint32_t full_h,
                                const QcomCamIfe780StripeGeom *stripe,
                                Ife780DsGeom *g)
{
    ife780_zero_mem(g, sizeof(*g));
    const uint32_t eff_out_w = (stripe && stripe->out_w >= 16U) ? (uint32_t)stripe->out_w : full_w;
    uint32_t mnds_w = (stripe && stripe->mnds_out_w >= eff_out_w) ? (uint32_t)stripe->mnds_out_w : eff_out_w;
    mnds_w &= ~1U;
    if (mnds_w < 16U) mnds_w = 16U;

    const uint32_t crop_first_y = stripe ? (uint32_t)stripe->out_crop_first_y : 0U;
    const uint32_t wm_h_init    = stripe ? (uint32_t)stripe->wm_h_init_y : 0U;

    /* DS4 / DSX (4x downscale of MNDS output, R2PD 2x2 packed into 64-bit words) */
    uint32_t ds4_in_w = ((mnds_w + 7U) / 8U) * 2U;
    if (ds4_in_w < 8U) ds4_in_w = 8U;
    /* The IPE firmware rejects CONFIG_IO (0xA0001) unless DS4 is the full size rounded up to 8, divided by 4
     * (CAMERA_ICP.elf CalculateDS4 0x4cee4), e.g. 608 lines for 2428. */
    const uint32_t ds4_h      = ((full_h + 7U) / 8U) * 2U;
    const uint32_t ds4_full_y = ((full_w + 7U) / 8U) * 2U;
    uint32_t ds4_crop_first_y = (crop_first_y / 4U) & ~1U;
    uint32_t ds4_crop_w = 0U;
    uint32_t ds4_h_init_y = 0U;
    if (!stripe) {
        ds4_crop_w = ds4_full_y;
    } else if (wm_h_init == 0U) {
        ds4_crop_w = ((eff_out_w + 3U) / 4U) & ~1U;
    } else {
        ds4_h_init_y = ((wm_h_init + 3U) / 4U) & ~1U;
        ds4_crop_w   = (ds4_full_y > ds4_h_init_y) ? (ds4_full_y - ds4_h_init_y) : 2U;
    }
    if (ds4_crop_w < 2U) ds4_crop_w = 2U;
    if (ds4_crop_w > ds4_in_w) ds4_crop_w = ds4_in_w;
    if (ds4_crop_first_y + ds4_crop_w > ds4_in_w) {
        ds4_crop_first_y = (ds4_in_w - ds4_crop_w) & ~1U;
    }

    /* DS16 (4x downscale of DS4/DSX output = 16x total, R2PD 2x2 packed into 64-bit words) */
    uint32_t ds16_in_w = ((ds4_in_w + 7U) / 8U) * 2U;
    if (ds16_in_w < 4U) ds16_in_w = 4U;
    uint32_t ds16_h = (((ds4_h + 3U) / 4U) + 1U) & ~1U;
    if (ds16_h < 2U) ds16_h = 2U;

    uint32_t ds16_full_y = (((ds4_full_y + 3U) / 4U) + 1U) & ~1U;
    if (ds16_full_y < 2U) ds16_full_y = 2U;
    uint32_t ds16_crop_first_y = (ds4_crop_first_y / 4U) & ~1U;
    uint32_t ds16_crop_w = 0U;
    uint32_t ds16_h_init_y = 0U;
    if (!stripe) {
        ds16_crop_w = ds16_full_y;
    } else if (wm_h_init == 0U) {
        ds16_crop_w = (((ds4_crop_w + 3U) / 4U) + 1U) & ~1U;
    } else {
        ds16_h_init_y = (((ds4_h_init_y + 3U) / 4U) + 1U) & ~1U;
        ds16_crop_w   = (ds16_full_y > ds16_h_init_y) ? (ds16_full_y - ds16_h_init_y) : 2U;
    }
    if (ds16_crop_w < 2U) ds16_crop_w = 2U;
    if (ds16_crop_w > ds16_in_w) ds16_crop_w = ds16_in_w;
    if (ds16_crop_first_y + ds16_crop_w > ds16_in_w) {
        ds16_crop_first_y = (ds16_in_w - ds16_crop_w) & ~1U;
    }

    g->mnds_w            = mnds_w;
    g->full_h            = full_h;
    g->ds4_in_w          = ds4_in_w;
    g->ds4_h             = ds4_h;
    g->ds4_crop_first_y  = ds4_crop_first_y;
    g->ds4_crop_w        = ds4_crop_w;
    g->ds4_wm_w          = ds4_crop_w / 2U;
    g->ds4_wm_h          = ds4_h / 2U;
    g->ds4_wm_h_init     = ds4_h_init_y / 2U;
    g->ds4_stride        = ife780_align_up((ds4_full_y / 2U) * 8U, 256U);
    g->ds16_in_w         = ds16_in_w;
    g->ds16_h            = ds16_h;
    g->ds16_crop_first_y = ds16_crop_first_y;
    g->ds16_crop_w       = ds16_crop_w;
    g->ds16_wm_w         = ds16_crop_w / 2U;
    g->ds16_wm_h         = ds16_h / 2U;
    g->ds16_wm_h_init    = ds16_h_init_y / 2U;
    g->ds16_stride       = ife780_align_up((ds16_full_y / 2U) * 8U, 256U);
}

int qcom_cam_ife780_calc_ds_layout(uint32_t full_w, uint32_t full_h, QcomCamIfe780DsLayout *out)
{
    if (!out || full_w == 0U || full_h == 0U) return -1;
    Ife780DsGeom g;
    ife780_calc_ds_geom(full_w, full_h, NULL, &g);
    out->ds4_w          = g.ds4_crop_w;
    out->ds4_h          = g.ds4_h;
    out->ds4_stride     = g.ds4_stride;
    out->ds4_scanlines  = ife780_align_up(g.ds4_wm_h, 16U);
    out->ds16_w         = g.ds16_crop_w;
    out->ds16_h         = g.ds16_h;
    out->ds16_stride    = g.ds16_stride;
    out->ds16_scanlines = ife780_align_up(g.ds16_wm_h, 16U);
    return 0;
}

static int ife780_emit_rndclamp_pair_10b(QcomCamCdmBuf *buf, uint32_t rnd_y_base,
                                         uint32_t out_h, uint32_t crop_first_y, uint32_t crop_w)
{
    const uint32_t crop_last_y  = crop_first_y + crop_w - 1U;
    const uint32_t crop_first_c = crop_first_y / 2U;
    const uint32_t crop_last_c  = crop_first_c + (crop_w / 2U) - 1U;
    const uint32_t out_ch       = (out_h >= 2U) ? (out_h / 2U) : 1U;

    uint32_t rc_y_cfg = 0x00000E01U;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_y_base, &rc_y_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t cy[2];
    cy[0] = (out_h - 1U) & 0x3FFFU;
    cy[1] = ((crop_first_y & 0x3FFFU) << 16) | (crop_last_y & 0x3FFFU);
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_y_base + 0x08U, cy, 2U);
    if (rc != 0) return rc;
    uint32_t rc_y[10];
    ife780_zero_mem(rc_y, sizeof(rc_y));
    rc_y[1] = 0x06U;
    rc_y[6] = 0x3FFU;
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_y_base + 0x10U, rc_y, 10U);
    if (rc != 0) return rc;

    const uint32_t rnd_c_base = rnd_y_base + 0x200U;
    uint32_t rc_c_cfg = 0x00003E01U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base, &rc_c_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t cc[2];
    cc[0] = (out_ch - 1U) & 0x3FFFU;
    cc[1] = ((crop_first_c & 0x3FFFU) << 16) | (crop_last_c & 0x3FFFU);
    rc = qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base + 0x08U, cc, 2U);
    if (rc != 0) return rc;
    uint32_t rc_c[10];
    ife780_zero_mem(rc_c, sizeof(rc_c));
    rc_c[1] = 0x07U;
    rc_c[3] = 0x07U;
    rc_c[6] = 0x3FFU;
    rc_c[7] = 0x3FFU;
    return qcom_cam_cdm_emit_reg_cont(buf, rnd_c_base + 0x10U, rc_c, 10U);
}

static int ife780_emit_vid_ds_modules(QcomCamCdmBuf *buf, uint32_t full_w, uint32_t full_h,
                                      uint32_t bank, const QcomCamIfe780StripeGeom *stripe)
{
    Ife780DsGeom g;
    ife780_calc_ds_geom(full_w, full_h, stripe, &g);
    uint32_t zeros24[24];
    ife780_zero_mem(zeros24, sizeof(zeros24));

    /* VID DSX_Y (0xA058..0xA07C, 0xA080..0xA0DC x24, 0xA100..0xA15C x24) + DSX_C (0xA258..0xA2E0)
     * Exact golden Xiaomi 13 register ranges (verified verbatim in ov32c & imx800 CDM dumps). */
    uint32_t dsx_y[10];
    dsx_y[0] = bank & 1U; dsx_y[1] = bank & 1U; dsx_y[2] = 1U; dsx_y[3] = 0U;
    dsx_y[4] = 0x00030000U; dsx_y[5] = 0x00030000U;
    dsx_y[6] = 0x00080000U; dsx_y[7] = 0x00080000U;
    dsx_y[8] = ((g.ds4_h & 0xFFFFU) << 16) | (g.ds4_in_w & 0xFFFFU);
    dsx_y[9] = ((g.full_h & 0xFFFFU) << 16) | (g.mnds_w & 0xFFFFU);
    int rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA058U, dsx_y, 10U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA080U, zeros24, 24U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA100U, zeros24, 24U);
    if (rc != 0) return rc;

    uint32_t dsx_c[10];
    dsx_c[0] = bank & 1U; dsx_c[1] = bank & 1U; dsx_c[2] = 1U; dsx_c[3] = 0U;
    dsx_c[4] = 0x00030000U; dsx_c[5] = 0x00030000U;
    dsx_c[6] = 0x00080000U; dsx_c[7] = 0x00080000U;
    dsx_c[8] = (((g.ds4_h / 2U) & 0xFFFFU) << 16) | ((g.ds4_in_w / 2U) & 0xFFFFU);
    dsx_c[9] = (((g.full_h / 2U) & 0xFFFFU) << 16) | ((g.mnds_w / 2U) & 0xFFFFU);
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA258U, dsx_c, 10U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA280U, zeros24, 7U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA2C0U, zeros24, 9U);
    if (rc != 0) return rc;

    /* RNDCLAMP_DSX Y/C (0xA460 / 0xA660) */
    rc = ife780_emit_rndclamp_pair_10b(buf, 0xA460U, g.ds4_h, g.ds4_crop_first_y, g.ds4_crop_w);
    if (rc != 0) return rc;

    /* VID DS16 Y/C (0xA860/0xA868/0xA904/0xA908 & 0xAA60/0xAB04/0xAB08) */
    uint32_t ds16_cfg = 0x00000F07U;
    uint32_t ds16_flt = 0x09016C7DU;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA860U, &ds16_cfg, 1U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA868U, &ds16_flt, 1U);
    if (rc != 0) return rc;
    uint32_t pc_y[2] = { (g.ds4_h - 1U) & 0x3FFFU, (g.ds4_in_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xA904U, pc_y, 2U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xAA60U, &ds16_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t pc_c[2] = { ((g.ds4_h / 2U) - 1U) & 0x3FFFU, (g.ds4_in_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0xAB04U, pc_c, 2U);
    if (rc != 0) return rc;

    /* RNDCLAMP_DS16 Y/C (0xAC60 / 0xAE60) */
    return ife780_emit_rndclamp_pair_10b(buf, 0xAC60U, g.ds16_h, g.ds16_crop_first_y, g.ds16_crop_w);
}

static int ife780_emit_disp_ds_modules(QcomCamCdmBuf *buf, uint32_t full_w, uint32_t full_h,
                                       uint32_t v_first_y,
                                       const QcomCamIfe780StripeGeom *stripe)
{
    Ife780DsGeom g;
    ife780_calc_ds_geom(full_w, full_h, stripe, &g);
    const uint32_t v_last_y  = v_first_y + g.full_h - 1U;
    const uint32_t v_first_c = v_first_y / 2U;
    const uint32_t v_last_c  = v_first_c + (g.full_h / 2U) - 1U;

    /* DISP DS4 Y/C (0x8860/0x8868/0x8904/0x8908 & 0x8A60/0x8B04/0x8B08)
     * Exact golden ov32c: 0x8904/0x8B04 apply identical vertical pre-crop as DISP_RNDCLAMP! */
    uint32_t ds4_cfg = 0x00000307U;
    uint32_t ds_flt  = 0x09016C7DU;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, 0x8860U, &ds4_cfg, 1U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x8868U, &ds_flt, 1U);
    if (rc != 0) return rc;
    uint32_t pc4_y[2] = { ((v_first_y & 0x3FFFU) << 16) | (v_last_y & 0x3FFFU),
                          (g.mnds_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x8904U, pc4_y, 2U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x8A60U, &ds4_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t pc4_c[2] = { ((v_first_c & 0x3FFFU) << 16) | (v_last_c & 0x3FFFU),
                          (g.mnds_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x8B04U, pc4_c, 2U);
    if (rc != 0) return rc;

    /* RNDCLAMP_DISP_DS4 Y/C (0x8C60 / 0x8E60) */
    rc = ife780_emit_rndclamp_pair_10b(buf, 0x8C60U, g.ds4_h, g.ds4_crop_first_y, g.ds4_crop_w);
    if (rc != 0) return rc;

    /* DISP DS16 Y/C (0x9060/0x9068/0x9104/0x9108 & 0x9260/0x9304/0x9308) */
    uint32_t ds16_cfg = 0x00000F07U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x9060U, &ds16_cfg, 1U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x9068U, &ds_flt, 1U);
    if (rc != 0) return rc;
    uint32_t pc16_y[2] = { (g.ds4_h - 1U) & 0x3FFFU, (g.ds4_in_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x9104U, pc16_y, 2U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x9260U, &ds16_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t pc16_c[2] = { ((g.ds4_h / 2U) - 1U) & 0x3FFFU, (g.ds4_in_w - 1U) & 0x3FFFU };
    rc = qcom_cam_cdm_emit_reg_cont(buf, 0x9304U, pc16_c, 2U);
    if (rc != 0) return rc;

    /* RNDCLAMP_DISP_DS16 Y/C (0x9460 / 0x9660) */
    return ife780_emit_rndclamp_pair_10b(buf, 0x9460U, g.ds16_h, g.ds16_crop_first_y, g.ds16_crop_w);
}

int qcom_cam_ife780_emit_pipeline_cdm_stages(QcomCamCdmBuf *buf, const QcomCamIfe780Route *route,
                                             const QcomCamIfe780PipeCfg *cfg,
                                             uint32_t stage_mask,
                                             int is_secondary_stripe, int emit_csid_rup,
                                             int emit_gen_irq, uint8_t irq_cookie)
{
    if (!buf || !route || !cfg || cfg->in_w < 16U || cfg->in_h < 16U) return -1;
    if (is_secondary_stripe && !route->is_dual_ife) return -2;

    const QcomCamIfe780CoreDesc *core = is_secondary_stripe ? &route->secondary : &route->primary;
    if (core->is_lite) return -3; /* Full IPP pipeline applies to Full IFE0/1/2 only */

    const uint32_t bayer_hw = qcom_cam_ife780_bayer_hw_phase(cfg->bayer_fmt);
    /* When skip_dmi_luts is set (per-frame update with unchanged static LSC/Gamma LUTs),
     * stay on bank 0 (the bank loaded on stream init) and never clobber live DMI SRAM mid-frame. */
    const uint32_t bank     = cfg->skip_dmi_luts ? 0U : qcom_cam_cdm_next_lut_bank(cfg->frame_seq);
    int rc = 0;

    /* 1. CHANGE_BASE(IFEk) whenever emitting any IFE stage */
    if ((stage_mask & IFE780_CDM_STAGE_ALL) != 0U) {
        rc = qcom_cam_cdm_emit_change_base(buf, core->ife_cam_base);
        if (rc != 0) return rc;
    }

    if ((stage_mask & IFE780_CDM_STAGE_TOP) != 0U) {
        /* 2. Safe-bypass sweep across all unused 67-block modules on stream init */
        if (cfg->emit_safe_bypass) {
            rc = qcom_cam_ife780_emit_safe_bypass(buf);
            if (rc != 0) return rc;
        }

        /* 3. IFE TOP core configuration (0x0024..0x002C) + 0x6560 = 1
         *    Verified verbatim on live Xiaomi 13 SM8550 silicon across all 4 cameras & 14 modes:
         *      0x0024 CORE_CFG_0   = 0x00000000 (live CSID Bayer)
         *      0x0028 CORE_CFG_1   = 0x00000011
         *      0x002C THROTTLE_CFG = 0x00000000
         *      0x6560              = 0x00000001 (all 14/14 golden modes & live VFE1/2) */
        uint32_t top_regs[3];
        top_regs[0] = IFE780_CORE_CFG0_NON_R2PD_MASK | IFE780_CORE_CFG0_INPUT_BAYER;
        top_regs[1] = IFE780_CORE_CFG1_LIVE_DEF;
        top_regs[2] = 0U; /* THROTTLE_CFG = 0 (unthrottled) */
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_CORE_CFG_0, top_regs, 3U);
        if (rc != 0) return rc;

        uint32_t sfe_mux = 1U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_SFE_HDR_MUX_CFG, &sfe_mux, 1U);
        if (rc != 0) return rc;

        /* Exact live Xiaomi 13 VFE1/VFE2 readback across all 4 cameras / 14 modes:
         *   0x008C PERIOD_CFG = 0, 0x0090 IRQ_SUB_PATTERN_CFG = 1, 0x009C EPOCH_HEIGHT_CFG = (in_h/2)-1,
         *   0x00FC TOP_DEBUG_CFG = 3, 0x0C58 BUS_UBWC_STATIC_CFG = 0x1036.
         *   DIAG_CONFIG (0x0050 = 0x00400000), BUS_CGC_OVERRIDE (0x0C08 = 0), and
         *   BUS_DEBUG_STATUS_TOP_CFG (0x0C54 = 0) MUST remain at silicon defaults! */
        uint32_t sub_regs[2];
        sub_regs[0] = 0U;
        sub_regs[1] = 1U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_PERIOD_CFG, sub_regs, 2U);
        if (rc != 0) return rc;

        uint32_t epoch_h = (cfg->in_h > 1U) ? ((cfg->in_h / 2U) - 1U) : 0U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_EPOCH_HEIGHT_CFG, &epoch_h, 1U);
        if (rc != 0) return rc;

        uint32_t dbg_en = 3U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_TOP_DEBUG_CFG, &dbg_en, 1U);
        if (rc != 0) return rc;

        uint32_t ubwc_static = IFE780_UBWC_STATIC_CFG_HBB16;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_BUS_UBWC_STATIC_CFG, &ubwc_static, 1U);
        if (rc != 0) return rc;
    }

    if ((stage_mask & IFE780_CDM_STAGE_IQ_REGS) != 0U) {
        /* 4. IFEDemux10 (0x3960): YUV422-only per camera.qcom.so camxifedemux10titan680.cpp — keep disabled (0) for Bayer! */
        uint32_t demux_cfg = 0U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMUX10_CFG, &demux_cfg, 1U);
        if (rc != 0) return rc;

        /* 5. IFEDemuxBLS141 (0x3B60, 0x3B68..0x3B94) & IFEBLS121 (0x4B60, 0x4B68..0x4B7C) */
        if (cfg->minimal_passthrough) {
            uint32_t z0 = 0U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMUXBLS14_CFG, &z0, 1U);
            if (rc != 0) return rc;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_BLS121_CFG, &z0, 1U);
            if (rc != 0) return rc;
        } else {
            QcomCamIfe780BlsCompiled bls;
            qcom_cam_ife780_compile_bls12(cfg->sensor_id, cfg->analog_gain_q8, &bls);
            (void)bayer_hw;

            /* Exact live Xiaomi 13 SM8550 IFEDemuxBLS141 (0x3B60..0x3B94) across all 4 cameras:
             *   0x3B60 = 0x00100001 (fixed; NEVER shift bayer_hw into bits[22:20]!)
             *   0x3B68/0x3B6C = 0xCA/0x9C on the BGGR sensors, 0x9C/0xCA on S5K3K1 (GRBG)
             *   0x3B70..0x3B74 = 0x04040404 (0x04000400 on OV32C)
             *   0x3B78..0x3B84 = 14-bit black level << 18. Channel order Gb, Gr, B, R on BGGR and Gr, Gb, B, R
             *     on GRBG (Demux141Setting 0x10204a4 / 0x102059c, matched on the captures of OV13B10, S5K3K1)
             *   0x3B88..0x3B94 = bls.regs[0] (0x0F000000 / 0x0FF80000 — 14-bit clamp max; 0 clamps all pixels to black!) */
            uint32_t dbls_cfg = 0x00100001U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMUXBLS14_CFG, &dbls_cfg, 1U);
            if (rc != 0) return rc;

            const uint32_t dbls_gain = (cfg->sensor_id == QCOM_CAM_FRONT) ? 0x04000400U : 0x04040404U;
            uint32_t dbls_regs[12];
            const int is_grbg = (cfg->bayer_fmt == QCOM_CAM_BAYER_GRBG) ? 1 : 0;
            dbls_regs[0]  = is_grbg ? 0x0000009CU : 0x000000CAU;
            dbls_regs[1]  = is_grbg ? 0x000000CAU : 0x0000009CU;
            dbls_regs[2]  = dbls_gain;
            dbls_regs[3]  = dbls_gain;
            dbls_regs[4]  = ((uint32_t)bls.bl14[is_grbg ? 1 : 2] & 0x3FFFU) << 18;
            dbls_regs[5]  = ((uint32_t)bls.bl14[is_grbg ? 2 : 1] & 0x3FFFU) << 18;
            dbls_regs[6]  = ((uint32_t)bls.bl14[3] & 0x3FFFU) << 18;
            dbls_regs[7]  = ((uint32_t)bls.bl14[0] & 0x3FFFU) << 18;
            dbls_regs[8]  = bls.regs[0];
            dbls_regs[9]  = bls.regs[0];
            dbls_regs[10] = bls.regs[0];
            dbls_regs[11] = bls.regs[0];
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMUXBLS14_CFG + 0x08U, dbls_regs, 12U);
            if (rc != 0) return rc;

            uint32_t bls12_en = 1U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_BLS121_CFG, &bls12_en, 1U);
            if (rc != 0) return rc;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_BLS121_CFG + 0x08U, bls.regs, 6U);
            if (rc != 0) return rc;
        }

        /* 6. IFELSC421Titan780 (0x4358..0x4360 x3, 0x4368..0x43B8 x21; 0x4364 unmapped).
         *    Verified verbatim against Xiaomi 13 libisphwsetting.so IFELSC421Titan780 (0x29d40..0x2a928)
         *    and camera.qcom.so LSC421 solver (0x10736d0, 0x1070170..0x107051c, 0x106e958, 0x106f720..0x106f930):
         *      - 0x4360: bit[0]=EN, bit[1]=0 (ratio/tintless off), bit[2]=0 (radial off),
         *                bits[13:12]=subgrid_log2, bits[19:16]=init_blk_x, bits[23:20]=init_blk_y,
         *                bits[26:24]=init_sub_x, bits[30:28]=init_sub_y
         *      - 0x4368: ((mesh_v - 1) << 4) | (mesh_h - 1)  (= 0xBF for 17x13 mesh!)
         *      - 0x436C: ((block_h - 1) << 16) | (block_w - 1)
         *      - 0x4370: (bx_inv << 12) | (subgrid_w - 1),   bx_inv = clamp(2^20 / subgrid_w, 0x200, 0x1C71C)
         *      - 0x4374: (by_inv << 12) | (subgrid_h - 1),   by_inv = clamp(2^20 / subgrid_h, 0x400, 0x1C71C)
         *      - 0x4378: (init_px_y << 16) | init_px_x
         *      - 0x4380: min(init_px_y * by_inv, 0xE38E0)
         *      - 0x43AC..0x43B8: R2_INIT, R2_MAX, RADIAL_CENTER(dx,dy), R2_SHIFT/STEP */
        if (cfg->enable_lsc) {
            uint32_t sub_log2 = 0U, h_start = 0U, v_start = 0U;
            uint32_t sub_w = 16U, sub_h = 16U, mesh_h = 16U, mesh_v = 12U;
            ife780_lsc421_calc_subgrid(cfg->in_w, cfg->in_h,
                                       &sub_log2, &h_start, &v_start,
                                       &sub_w, &sub_h, &mesh_h, &mesh_v);
            if (cfg->stripe_geom) {
                h_start += (uint32_t)(cfg->stripe_geom->csid_first_px >> 1);
            }

            const uint32_t sub_cnt  = 1U << (sub_log2 & 3U);
            const uint32_t sub_w_m1 = ife780_clamp_u32((sub_w > 0U) ? (sub_w - 1U) : 8U, 8U, 2047U);
            const uint32_t sub_h_m1 = ife780_clamp_u32((sub_h > 0U) ? (sub_h - 1U) : 8U, 8U, 1023U);
            const uint32_t eff_sw   = sub_w_m1 + 1U;
            const uint32_t eff_sh   = sub_h_m1 + 1U;
            const uint32_t blk_w_m1 = ife780_clamp_u32(sub_w * sub_cnt - 1U, 17U, 2047U);
            const uint32_t blk_h_m1 = ife780_clamp_u32(sub_h * sub_cnt - 1U, 8U, 1023U);
            const uint32_t bx_inv   = ife780_clamp_u32(0x100000U / eff_sw, 0x200U, 0x1C71CU);
            const uint32_t by_inv   = ife780_clamp_u32(0x100000U / eff_sh, 0x400U, 0x1C71CU);

            const uint32_t h_sub_idx  = h_start / eff_sw;
            const uint32_t v_sub_idx  = v_start / eff_sh;
            const uint32_t init_blk_x = ife780_clamp_u32(h_sub_idx >> (sub_log2 & 3U), 0U, 15U);
            const uint32_t init_blk_y = ife780_clamp_u32(v_sub_idx >> (sub_log2 & 3U), 0U, 11U);
            const uint32_t init_sub_x = ife780_clamp_u32(h_sub_idx & (sub_cnt - 1U), 0U, 7U);
            const uint32_t init_sub_y = ife780_clamp_u32(v_sub_idx & (sub_cnt - 1U), 0U, 7U);
            const uint32_t init_px_x  = ife780_clamp_u32(h_start % eff_sw, 0U, 2029U);
            const uint32_t init_px_y  = ife780_clamp_u32(v_start % eff_sh, 0U, 1005U);
            const uint32_t init_y_acc = ife780_clamp_u32(init_px_y * by_inv, 0U, 0xE38E0U);

            const uint32_t lsc_bank = cfg->skip_dmi_luts ? (cfg->lsc_bank & 1U) : bank;
            uint32_t lsc_hdr[3];
            lsc_hdr[0] = lsc_bank;
            lsc_hdr[1] = lsc_bank;
            /* bit 4: the radial tables, on for OV32C only (enable flag of lsc42_ife_v2, and its captures) */
            lsc_hdr[2] = 1U |
                         ((cfg->sensor_id == QCOM_CAM_FRONT) ? 0x10U : 0U) |
                         ((sub_log2 & 0x3U) << 12) |
                         ((init_blk_x & 0xFU) << 16) |
                         ((init_blk_y & 0xFU) << 20) |
                         ((init_sub_x & 0x7U) << 24) |
                         ((init_sub_y & 0x7U) << 28);
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, lsc_hdr, 3U);
            if (rc != 0) return rc;

            /* Exact Xiaomi 13 official golden LSC421 21 contiguous regs 0x4368..0x43B8
             * (leaving 0x437C/0x4384/0x4394/0x4398 zeroed clamps LSC output to 0!). */
            const uint32_t bls_clamp = (cfg->sensor_id == QCOM_CAM_FRONT) ? 0x0FF80000U : 0x0F000000U;
            uint32_t lsc_geom[21];
            ife780_zero_mem(lsc_geom, sizeof(lsc_geom));
            lsc_geom[0]  = (((mesh_v - 1U) & 0xFU) << 4) | ((mesh_h - 1U) & 0xFU); /* 0x4368 MESH_SIZE (0xBF) */
            lsc_geom[1]  = ((blk_h_m1 & 0x3FFU) << 16) | (blk_w_m1 & 0x7FFU);      /* 0x436C BLOCK_SIZE */
            lsc_geom[2]  = ((bx_inv & 0x1FFFFU) << 12) | (sub_w_m1 & 0x7FFU);      /* 0x4370 SUBGRID_H_CFG */
            lsc_geom[3]  = ((by_inv & 0x1FFFFU) << 12) | (sub_h_m1 & 0x3FFU);      /* 0x4374 SUBGRID_V_CFG */
            lsc_geom[4]  = ((init_px_y & 0x3FFU) << 16) | (init_px_x & 0x7FFU);    /* 0x4378 INIT_POS */
            lsc_geom[5]  = bls_clamp;                                              /* 0x437C */
            lsc_geom[6]  = init_y_acc & 0xFFFFFU;                                  /* 0x4380 INIT_Y_ACC */
            lsc_geom[7]  = 0x04000000U;                                            /* 0x4384 */
            lsc_geom[8]  = 0x00000040U;                                            /* 0x4388 */
            lsc_geom[11] = bls_clamp;                                              /* 0x4394 */
            lsc_geom[12] = 0x10000000U;                                            /* 0x4398 */
            lsc_geom[13] = 0x03000555U;                                            /* 0x439C */
            lsc_geom[14] = 0x03000555U;                                            /* 0x43A0 */
            lsc_geom[15] = 0x03000555U;                                            /* 0x43A4 */
            lsc_geom[16] = 0x03000555U;                                            /* 0x43A8 */
            /* Radial geometry 0x43AC..0x43B8, one set per sensor in the captures of all its modes. */
            static const uint32_t kLscRadial[QCOM_CAM_SENSOR_COUNT][3] QCOM_CAM_RO_DATA = {
                { 0x01900000U, 0x30003400U, 0x000C0028U }, /* IMX800 */
                { 0x00FE0100U, 0x33403670U, 0x000B0020U }, /* OV32C */
                { 0x005F5E10U, 0x38303A24U, 0x000A002AU }, /* OV13B10 */
                { 0x004F5240U, 0x38E03AA8U, 0x000A0033U }, /* S5K3K1 */
            };
            const uint32_t *radial = kLscRadial[((uint32_t)cfg->sensor_id < QCOM_CAM_SENSOR_COUNT)
                                                    ? (uint32_t)cfg->sensor_id : 0U];
            lsc_geom[17] = radial[0];
            lsc_geom[18] = radial[0];
            lsc_geom[19] = radial[1];
            lsc_geom[20] = radial[2];
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_LSC421_BASE + 0x68U, lsc_geom, 21U);
            if (rc != 0) return rc;
        } else {
            uint32_t lsc_off[3];
            lsc_off[0] = 0U; lsc_off[1] = 0U; lsc_off[2] = 0x10U; /* Preserve SM8550 silicon reset 0x4360 = 0x10 */
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, lsc_off, 3U);
            if (rc != 0) return rc;
        }

        /* 7. IFEWB211 (0x4560, 0x4568..0x4594 — exact G, B, R channel order!) */
        if (cfg->minimal_passthrough) {
            uint32_t wb_off = 0U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_WB211_CFG, &wb_off, 1U);
            if (rc != 0) return rc;
        } else {
            QcomCamIfe780WbCompiled wb;
            if (cfg->wb_r_q10 != 0U && cfg->wb_b_q10 != 0U) {
                qcom_cam_ife780_compile_wb211(cfg->wb_g_q10 ? cfg->wb_g_q10 : 1024U,
                                              cfg->wb_b_q10, cfg->wb_r_q10, &wb);
            } else {
                qcom_cam_ife780_compile_wb211_d50(cfg->sensor_id, &wb);
            }
            if (cfg->sensor_id == QCOM_CAM_FRONT) {
                /* ov32c captures: highlight ceilings 0x0FF80000 (16352), 0x4594 = 0x30A */
                for (uint32_t k = 3U; k <= 8U; k++) wb.regs[k] = 0x0FF80000U;
                wb.regs[11] = 0x0000030AU;
            }
            uint32_t wb_en = 1U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_WB211_CFG, &wb_en, 1U);
            if (rc != 0) return rc;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_WB211_CFG + 0x08U, wb.regs, 12U);
            if (rc != 0) return rc;
        }

        /* 8. IFEDemosaic361 (0x5660, 0x5668..0x5674 — exact live Xiaomi 13 SM8550 values across all 4 cameras) */
        uint32_t dem_cfg = 0x00004001U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMOSAIC361_CFG, &dem_cfg, 1U);
        if (rc != 0) return rc;
        uint32_t dem_regs[4];
        dem_regs[0] = 0x00000000U; /* 0x5668 */
        dem_regs[1] = 0x00000080U; /* 0x566C */
        dem_regs[2] = 0x01000000U; /* 0x5670 */
        dem_regs[3] = 0x00000066U; /* 0x5674 */
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_DEMOSAIC361_CFG + 0x08U, dem_regs, 4U);
        if (rc != 0) return rc;

        /* 9. IFECC141 / CC131 (0x5860, 0x5868..0x588C — G,B,R order + Display P3 + OV32C Q_FACTOR=2!) */
        if (cfg->minimal_passthrough) {
            uint32_t cc_off = 0U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CC141_CFG, &cc_off, 1U);
            if (rc != 0) return rc;
        } else if (cfg->cc141_identity_q7) {
            /* Exact 14/14 golden Xiaomi 13 SM8550 IFECC141 Q7 identity (IPE0 Pst0 0x15768 applies CCM). */
            static const uint32_t kIfeCc141IdQ7[10] QCOM_CAM_RO_DATA = {
                0x00000080U, 0x00000000U, 0x00800000U, 0x00000000U, 0x00000000U,
                0x00000080U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U,
            };
            uint32_t cc_en = 1U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CC141_CFG, &cc_en, 1U);
            if (rc != 0) return rc;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CC141_CFG + 0x08U, kIfeCc141IdQ7, 10U);
            if (rc != 0) return rc;
        } else {
            const int is_p3 = (cfg->color_space == IFE780_CS_DISPLAY_P3_FULL ||
                               cfg->color_space == IFE780_CS_DISPLAY_P3_VIDEO) ? 1 : 0;
            QcomCamIfe780CcCompiled cc;
            if (cfg->custom_ccm_valid) {
                qcom_cam_ife780_compile_cc141(cfg->custom_ccm_q10, is_p3, &cc);
            } else {
                qcom_cam_ife780_compile_cc141_sensor(cfg->sensor_id, cfg->cct_k, is_p3, &cc);
            }
            uint32_t cc_en = 1U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CC141_CFG, &cc_en, 1U);
            if (rc != 0) return rc;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CC141_CFG + 0x08U, cc.regs, 10U);
            if (rc != 0) return rc;
        }

        /* 10. IFEGamma151 header (0x5F58..0x5F60) BEFORE DMI uploads (exact camera.qcom.so 0xefa520 order!) */
        uint32_t gam_hdr[3];
        if (cfg->enable_gamma) {
            gam_hdr[0] = bank;
            gam_hdr[1] = bank;
            gam_hdr[2] = 1U; /* MODULE_EN */
        } else {
            gam_hdr[0] = 0U;
            gam_hdr[1] = 0U;
            gam_hdr[2] = 0U;
        }
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, gam_hdr, 3U);
        if (rc != 0) return rc;

        /* 11. IFECST12 (0x6160, 0x6168..0x61AC — exact BT.601/BT.709/P3 '420f'/'420v') */
        uint32_t cst_regs[18];
        rc = qcom_cam_ife780_cst12_regs(cfg->color_space, cst_regs);
        if (rc != 0) return rc;
        uint32_t cst_en = 1U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CST12_CFG, &cst_en, 1U);
        if (rc != 0) return rc;
        rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_CST12_CFG + 0x08U, cst_regs, 18U);
        if (rc != 0) return rc;

        /* 11b. IFEUVGamma101 (0x6358..0x6360) — ALWAYS enabled in 14/14 golden Xiaomi 13 modes
         *      right between CST12 and the VID/DISP/FD output branches! */
        if (cfg->uvgamma_iova != 0U) {
            uint32_t uvg_hdr[3] = { bank, bank, 1U };
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_UVGAMMA101_BASE + IFE780_DMI_OFF_LUT_BANK_SEL,
                                            uvg_hdr, 3U);
            if (rc != 0) return rc;
        }

        /* 11c. CLC_CROP_RND_CLAMP_PIXEL_RAW_OUT (0x7660..0x7694) — MUST ONLY be enabled when WM10
         *      is active! Enabling 0x7660 with WM10 disabled causes IPP violation 0x1a & backpressures
         *      the entire VFE0/VFE1 pixel pipe after ~2 lines! */
        if (cfg->enable_raw_out) {
            const int raw_is_dual = (cfg->dual_ife_stripe != 0U && cfg->stripe_geom != NULL) ? 1 : 0;
            uint32_t raw_cfg = raw_is_dual ? 0x00000E01U : 0x00000C01U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, 0x7660U, &raw_cfg, 1U);
            if (rc != 0) return rc;
            uint32_t raw_first_x = 0U;
            uint32_t raw_last_x  = cfg->in_w - 1U;
            if (raw_is_dual) {
                raw_first_x = (uint32_t)cfg->stripe_geom->stats_h_offset;
                raw_last_x  = raw_first_x + (uint32_t)cfg->stripe_geom->stats_h_width - 1U;
                if (raw_last_x >= cfg->stripe_geom->stripe_in_w) {
                    raw_last_x = (uint32_t)cfg->stripe_geom->stripe_in_w - 1U;
                }
            }
            uint32_t raw_crop[2];
            raw_crop[0] = (cfg->in_h - 1U) & 0x3FFFU;
            raw_crop[1] = ((raw_first_x & 0x3FFFU) << 16) | (raw_last_x & 0x3FFFU);
            rc = qcom_cam_cdm_emit_reg_cont(buf, 0x7668U, raw_crop, 2U);
            if (rc != 0) return rc;
            uint32_t raw_rc[10];
            ife780_zero_mem(raw_rc, sizeof(raw_rc));
            raw_rc[1] = 0x06U;
            raw_rc[6] = 0x3FFFU;
            rc = qcom_cam_cdm_emit_reg_cont(buf, 0x7670U, raw_rc, 10U);
            if (rc != 0) return rc;
        } else {
            uint32_t raw_off = 0U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, 0x7660U, &raw_off, 1U);
            if (rc != 0) return rc;
        }

        /* 12. Active Output Scaler/Crop/RoundClamp + DS4/DS16 Paths (exact Xiaomi 13 official topology) */
        if (cfg->enable_disp_out) {
            const uint32_t dw = cfg->disp_out_w ? cfg->disp_out_w : cfg->in_w;
            const uint32_t dh = cfg->disp_out_h ? cfg->disp_out_h : cfg->in_h;
            const QcomCamIfe780StripeGeom *dsg = cfg->disp_stripe_geom ? cfg->disp_stripe_geom : cfg->stripe_geom;
            uint32_t disp_scale_h = dh, disp_v_first_y = 0U;
            ife780_calc_mnds_scale_h(cfg->in_w, cfg->in_h, dw, dh, &disp_scale_h, &disp_v_first_y);
            rc = ife780_emit_output_path(buf, IFE780_PATH_DISP_MNDS_Y, IFE780_PATH_DISP_MNDS_C,
                                         IFE780_PATH_DISP_RNDCLAMP, IFE780_PATH_DISP_CROP,
                                         cfg->in_w, cfg->in_h, dw, dh, 1, 0, dsg);
            if (rc != 0) return rc;
            if (cfg->enable_disp_ds) {
                rc = ife780_emit_disp_ds_modules(buf, dw, dh, disp_v_first_y, dsg);
                if (rc != 0) return rc;
            }
        }
        if (cfg->enable_vid_out) {
            const uint32_t vw = cfg->vid_out_w ? cfg->vid_out_w : cfg->in_w;
            const uint32_t vh = cfg->vid_out_h ? cfg->vid_out_h : cfg->in_h;
            uint32_t vid_scale_h = vh, vid_v_first_y = 0U;
            ife780_calc_mnds_scale_h(cfg->in_w, cfg->in_h, vw, vh, &vid_scale_h, &vid_v_first_y);
            (void)vid_v_first_y;
            rc = ife780_emit_output_path(buf, IFE780_PATH_VID_MNDS_Y, IFE780_PATH_VID_MNDS_C,
                                         IFE780_PATH_VID_RNDCLAMP, IFE780_PATH_VID_CROP,
                                         cfg->in_w, cfg->in_h, vw, vh, 1, cfg->vid_is_10bit ? 1 : 0,
                                         cfg->stripe_geom);
            if (rc != 0) return rc;
            if (cfg->enable_vid_ds) {
                rc = ife780_emit_vid_ds_modules(buf, vw, vid_scale_h, bank, cfg->stripe_geom);
                if (rc != 0) return rc;
            }
        }
        if (cfg->enable_fd_out) {
            const uint32_t fw = cfg->fd_out_w ? cfg->fd_out_w : IFE780_FD_DEFAULT_W;
            const uint32_t fh = cfg->fd_out_h ? cfg->fd_out_h : IFE780_FD_DEFAULT_H;
            const QcomCamIfe780StripeGeom *fd_sgeom = cfg->fd_stripe_geom;
            QcomCamIfe780StripePlan fd_plan;
            if (!fd_sgeom && cfg->stripe_geom != NULL && cfg->dual_ife_stripe != 0U) {
                if (qcom_cam_ife780_compute_stripes(cfg->in_w, cfg->in_h, fw, fh, 0, 1, &fd_plan) == 0) {
                    fd_sgeom = (cfg->dual_ife_stripe == 2U) ? &fd_plan.right : &fd_plan.left;
                }
            }
            rc = ife780_emit_output_path(buf, IFE780_PATH_FD_MNDS_Y, IFE780_PATH_FD_MNDS_C,
                                         IFE780_PATH_FD_RNDCLAMP, IFE780_PATH_FD_CROP,
                                         cfg->in_w, cfg->in_h, fw, fh,
                                         cfg->enable_fd_chroma ? 1 : 0, 0, fd_sgeom);
            if (rc != 0) return rc;
        }

        /* 13. Dual-IFE master trigger sync (IFE_WAIT_TRIGGER = 1 on primary left stripe) */
        if (cfg->dual_ife_stripe == 1U) {
            uint32_t trig = 1U;
            rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_WAIT_TRIGGER, &trig, 1U);
            if (rc != 0) return rc;
        }
    }

    /* DMI LUT uploads AFTER 0x4358..0x4360 & 0x5F58..0x5F60 headers (exact camera.qcom.so order).
     * A running stream uploads the LSC mesh to the idle bank when the trigger values move it. */
    if ((stage_mask & IFE780_CDM_STAGE_DMI_LUTS) != 0U && (!cfg->skip_dmi_luts || cfg->lsc_dmi_update)) {
        if (cfg->enable_lsc) {
            if (cfg->lsc_grr_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->lsc_grr_iova,
                                           IFE780_LSC_DMI_BYTES, 1U,
                                           IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->lsc_gbb_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->lsc_gbb_iova,
                                           IFE780_LSC_DMI_BYTES, 2U,
                                           IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->lsc_grid_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->lsc_grid_iova,
                                           IFE780_LSC_DMI_BYTES, 3U,
                                           IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->lsc_zero_iova != 0U) {
                /* Golden Xiaomi 13 uploads all 7 LSC421 DMI banks (1..3 x 884B + 4..7 x 1024B) */
                for (uint8_t tbl = 4U; tbl <= 7U; tbl++) {
                    const uint32_t radial = (tbl < 6U && cfg->lsc_radial_iova != 0U)
                                                ? cfg->lsc_radial_iova + (tbl - 4U) * IFE780_LSC_RADIAL_DMI_BYTES : cfg->lsc_zero_iova;
                    rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, radial,
                                               IFE780_LSC_RADIAL_DMI_BYTES, tbl,
                                               IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_CFG);
                    if (rc != 0) return rc;
                }
            }
        }
    }

    if ((stage_mask & IFE780_CDM_STAGE_DMI_LUTS) != 0U && !cfg->skip_dmi_luts) {
        if (cfg->enable_gamma) {
            if (cfg->gamma_r_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->gamma_r_iova,
                                           IFE780_GAMMA151_DMI_BYTES, 1U,
                                           IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->gamma_g_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->gamma_g_iova,
                                           IFE780_GAMMA151_DMI_BYTES, 2U,
                                           IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->gamma_b_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->gamma_b_iova,
                                           IFE780_GAMMA151_DMI_BYTES, 3U,
                                           IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
        }
        /* Mandatory UVGamma101 512B DMI LUT upload (0x01006308, exact golden 14/14 modes!) */
        if (cfg->uvgamma_iova != 0U) {
            rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->uvgamma_iova,
                                       IFE780_UVGAMMA101_DMI_BYTES, 1U,
                                       IFE780_MOD_UVGAMMA101_BASE + IFE780_DMI_OFF_CFG);
            if (rc != 0) return rc;
        }
        /* Mandatory DSX101 polyphase DMI LUT uploads (0xA008 Y H/V 768B, 0xA208 C H/V 384B)
         * present in 14/14 official Xiaomi 13 golden dumps whenever VID DSX is enabled! */
        if (cfg->enable_vid_out && cfg->enable_vid_ds) {
            if (cfg->dsx_y_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->dsx_y_iova,
                                           IFE780_DSX_Y_DMI_BYTES, 1U,
                                           IFE780_PATH_DSX0_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->dsx_y_iova,
                                           IFE780_DSX_Y_DMI_BYTES, 2U,
                                           IFE780_PATH_DSX0_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
            if (cfg->dsx_c_iova != 0U) {
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->dsx_c_iova,
                                           IFE780_DSX_C_DMI_BYTES, 1U,
                                           IFE780_PATH_DSX1_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
                rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->dsx_c_iova,
                                           IFE780_DSX_C_DMI_BYTES, 2U,
                                           IFE780_PATH_DSX1_BASE + IFE780_DMI_OFF_CFG);
                if (rc != 0) return rc;
            }
        }
    }

    /* 14. Atomic CSID_RUP_AUP_CMD = 0x00010001 (Titan 780 latches all shadow registers via CSID!) */
    if (emit_csid_rup) {
        rc = qcom_cam_cdm_emit_csid_rup(buf, core->csid_cam_base, CSID780_RUP_AUP_IPP);
        if (rc != 0) return rc;
    }

    /* 15. Optional inline completion IRQ */
    if (emit_gen_irq) {
        rc = qcom_cam_cdm_emit_gen_irq(buf, 0U, irq_cookie, 1);
        if (rc != 0) return rc;
    }
    return 0;
}

int qcom_cam_ife780_emit_pipeline_cdm(QcomCamCdmBuf *buf, const QcomCamIfe780Route *route,
                                      const QcomCamIfe780PipeCfg *cfg,
                                      int is_secondary_stripe, int emit_csid_rup,
                                      int emit_gen_irq, uint8_t irq_cookie)
{
    return qcom_cam_ife780_emit_pipeline_cdm_stages(buf, route, cfg, IFE780_CDM_STAGE_ALL,
                                                    is_secondary_stripe, emit_csid_rup,
                                                    emit_gen_irq, irq_cookie);
}

typedef enum Ife780IqTableId {
    IFE780_IQ_ABF_REGS  = 0,
    IFE780_IQ_ABF_LUT   = 1,
    IFE780_IQ_PDPC_REGS = 2,
    IFE780_IQ_PDPC_LUT  = 3,
    IFE780_IQ_GIC_REGS  = 4,
    IFE780_IQ_GIC_LUT   = 5,
    IFE780_IQ_LCAC_REGS = 6,
    IFE780_IQ_LCAC_LUT  = 7,
    QCOM_CAM_IFE_IQ_TABLE_COUNT
} Ife780IqTableId;

#include "QcomCamIfeIqNodes.h"

typedef struct Ife780IqModule {
    uint16_t base;     /* module base; DMI at +0x08, LUT bank select at +0x58 and +0x5c, configuration at +0x60 */
    uint16_t lut_off;  /* in the LUT buffer */
    uint16_t lut_len;  /* per LUT */
    uint8_t  luts;
    uint8_t  regs_id;
} Ife780IqModule;

/* In the bit order of QCOM_CAM_IQ_IFE_* */
static const Ife780IqModule kIfe780IqModules[4] QCOM_CAM_RO_DATA = {
    { IFE780_MOD_BPCABF411_BASE, 0x000U, 256U, 1U, IFE780_IQ_ABF_REGS },
    { IFE780_MOD_PDPC311_BASE,   0x100U, 512U, 1U, IFE780_IQ_PDPC_REGS },
    { IFE780_MOD_GIC311_BASE,    0x300U, 512U, 1U, IFE780_IQ_GIC_REGS },
    { IFE780_MOD_LCAC111_BASE,   0x500U,  68U, 2U, IFE780_IQ_LCAC_REGS },
};

void qcom_cam_ife780_pack_iq_luts(QcomCamSensorId sensor_id, uint8_t *dst)
{
    if (!dst || (uint32_t)sensor_id >= QCOM_CAM_SENSOR_COUNT) return;
    ife780_zero_mem(dst, IFE780_IQ_LUT_BYTES);
    for (uint32_t k = 0U; k < 4U; k++) {
        const Ife780IqModule *m = &kIfe780IqModules[k];
        (void)qcom_cam_iq_table_copy(&kIfeIqNodes[sensor_id][m->regs_id + 1U], 0U,
                                     (uint32_t *)(void *)(dst + m->lut_off), ((uint32_t)m->lut_len * m->luts) / 4U);
    }
}

int qcom_cam_ife780_emit_iq_modules(QcomCamCdmBuf *buf, QcomCamSensorId sensor_id,
                                    uint32_t in_w, uint32_t in_h, uint32_t mask, uint32_t gain_node,
                                    uint32_t wb_r_q10, uint32_t wb_g_q10, uint32_t wb_b_q10,
                                    uint32_t lut_iova)
{
    /* The radial centres and crop limits in the tables belong to these modes */
    static const uint16_t kFullMode[QCOM_CAM_SENSOR_COUNT][2] QCOM_CAM_RO_DATA = {
        { 4096U, 3072U }, { 3264U, 2448U }, { 4000U, 3000U }, { 3648U, 2736U },
    };
    if (!buf || (uint32_t)sensor_id >= QCOM_CAM_SENSOR_COUNT) return -1;
    if (in_w != kFullMode[sensor_id][0] || in_h != kFullMode[sensor_id][1]) return 0;

    for (uint32_t k = 0U; k < 4U; k++) {
        if ((mask & (1U << k)) == 0U) continue;
        const Ife780IqModule *m = &kIfe780IqModules[k];
        uint32_t w[40];
        const uint32_t n = qcom_cam_iq_table_copy(&kIfeIqNodes[sensor_id][m->regs_id], gain_node, w, 40U);
        if (n < 2U || (w[0] & 1U) == 0U) continue; /* the module is off for this sensor */

        if (m->regs_id == IFE780_IQ_PDPC_REGS) {
            /* White balance gains and their inverses in Q12; clamp, crop offset and mode as captured
             * (cam_packets.bin request 1 of the four preview modes, 0x3d60..0x3d88) */
            const uint32_t g = wb_g_q10 ? wb_g_q10 : 1024U;
            const uint32_t r = ((wb_r_q10 ? wb_r_q10 : 1024U) * 4096U + g / 2U) / g;
            const uint32_t b = ((wb_b_q10 ? wb_b_q10 : 1024U) * 4096U + g / 2U) / g;
            w[3]  = (sensor_id == QCOM_CAM_FRONT) ? 0x0FF80000U : 0x0F000000U;
            w[9]  = r;
            w[10] = b;
            w[11] = (0x1000000U + r / 2U) / r;
            w[12] = (0x1000000U + b / 2U) / b;
            w[13] = (sensor_id == QCOM_CAM_REAR_ULTRA) ? 0x000C0000U : ((sensor_id == QCOM_CAM_REAR_TELE) ? 0x00080000U : 0U);
            if (sensor_id == QCOM_CAM_REAR_TELE) w[0] = 0x1303U;
        }

        for (uint32_t i = 1U; i + 1U < n;) {
            const uint32_t cnt = w[i] & 0xFFFFU;
            if (cnt == 0U || i + 2U + cnt > n) return -2;
            const int rc = qcom_cam_cdm_emit_reg_cont(buf, w[i + 1U], &w[i + 2U], cnt);
            if (rc != 0) return rc;
            i += 2U + cnt;
        }
        const uint32_t hdr[3] = { 0U, 0U, w[0] };
        int rc = qcom_cam_cdm_emit_reg_cont(buf, (uint32_t)m->base + IFE780_DMI_OFF_LUT_BANK_SEL, hdr, 3U);
        if (rc != 0) return rc;
        for (uint32_t i = 0U; lut_iova != 0U && i < m->luts; i++) {
            rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, lut_iova + m->lut_off + i * m->lut_len, m->lut_len,
                                       (uint8_t)(i + 1U), (uint32_t)m->base + IFE780_DMI_OFF_CFG);
            if (rc != 0) return rc;
        }
    }
    return 0;
}

/* GTM131 (0x5A58..0x5E70): a gain by the luma of the pixel, (16 R + 32 G + 16 B) / 64. The input levels are the same in
 * every captured packet of the rear cameras and in GTM131Setting::CalculateHWSetting (0x1037fb0). */
static const uint16_t kIfe780GtmX[256] QCOM_CAM_RO_DATA = {
        0U,     1U,     1U,     1U,     2U,     3U,     4U,     5U,     7U,     8U,    10U,    12U,
       15U,    17U,    20U,    22U,    25U,    28U,    32U,    35U,    39U,    42U,    46U,    50U,
       54U,    59U,    63U,    68U,    72U,    77U,    82U,    87U,    92U,    98U,   103U,   109U,
      115U,   120U,   126U,   133U,   139U,   145U,   152U,   158U,   165U,   172U,   179U,   186U,
      193U,   201U,   208U,   216U,   224U,   231U,   239U,   248U,   256U,   264U,   273U,   281U,
      290U,   299U,   308U,   317U,   327U,   336U,   346U,   356U,   366U,   376U,   386U,   396U,
      407U,   417U,   428U,   439U,   450U,   462U,   473U,   485U,   496U,   508U,   520U,   533U,
      545U,   558U,   571U,   584U,   597U,   610U,   624U,   638U,   652U,   666U,   680U,   695U,
      710U,   725U,   740U,   756U,   771U,   787U,   804U,   820U,   837U,   854U,   871U,   889U,
      906U,   924U,   943U,   961U,   980U,   999U,  1019U,  1039U,  1059U,  1079U,  1100U,  1121U,
     1142U,  1164U,  1186U,  1208U,  1231U,  1255U,  1278U,  1302U,  1326U,  1351U,  1376U,  1402U,
     1428U,  1454U,  1481U,  1509U,  1536U,  1565U,  1594U,  1623U,  1653U,  1683U,  1714U,  1745U,
     1777U,  1810U,  1843U,  1876U,  1911U,  1946U,  1981U,  2017U,  2054U,  2092U,  2130U,  2169U,
     2208U,  2249U,  2290U,  2332U,  2374U,  2418U,  2462U,  2507U,  2553U,  2600U,  2648U,  2697U,
     2746U,  2797U,  2848U,  2901U,  2955U,  3010U,  3065U,  3122U,  3180U,  3240U,  3300U,  3362U,
     3425U,  3489U,  3555U,  3622U,  3690U,  3760U,  3831U,  3904U,  3978U,  4054U,  4131U,  4210U,
     4291U,  4373U,  4458U,  4544U,  4632U,  4722U,  4814U,  4907U,  5003U,  5102U,  5202U,  5304U,
     5409U,  5516U,  5626U,  5738U,  5853U,  5970U,  6090U,  6213U,  6338U,  6467U,  6598U,  6733U,
     6871U,  7012U,  7156U,  7304U,  7455U,  7610U,  7769U,  7931U,  8098U,  8268U,  8443U,  8622U,
     8805U,  8993U,  9186U,  9383U,  9586U,  9793U, 10006U, 10224U, 10448U, 10677U, 10912U, 11154U,
    11401U, 11655U, 11916U, 12183U, 12458U, 12739U, 13028U, 13325U, 13630U, 13943U, 14264U, 14594U,
    14933U, 15281U, 15639U, 16006U,
};

/* Entry i in 64 bits: gain at level i, 22 bits, 4096 is 1.0; slope to the next one, 26 bits, in 2^-30 per level and limited to
 * that width; its shift, 5 bits, always 30 (IFEGTM131Titan680::PackIQRegisterSetting 0xefd500, tables of 0x1037fb0). */
void qcom_cam_ife780_pack_gtm131(QcomCamSensorId id, uint32_t lux_idx, uint32_t adrc_q8, int unity,
                                 uint32_t out[IFE780_GTM131_DMI_BYTES / 4U])
{
    if (!out) return;
    uint32_t g[256];
    if (unity) {
        for (uint32_t i = 0U; i < 256U; i++) g[i] = 1U << 20;
    } else {
        qcom_cam_isp_gtm_gains(id, lux_idx, adrc_q8, kIfe780GtmX, g);
    }
    for (uint32_t i = 0U; i < 256U; i++) {
        const int64_t dx = (int64_t)((i < 255U) ? kIfe780GtmX[i + 1U] : 16384U) - kIfe780GtmX[i];
        const int64_t dy = (int64_t)((i < 255U) ? g[i + 1U] : 1048512U) - g[i]; /* 16383 / 16384 at the end */
        int64_t slope = (dx > 0) ? dy * (1 << 22) / dx : 0;
        if (slope < -(1 << 25))     slope = -(1 << 25);
        if (slope > (1 << 25) - 1)  slope = (1 << 25) - 1;
        const uint64_t w = (uint64_t)(((g[i] + 128U) >> 8) & 0x3FFFFFU) | (((uint64_t)slope & 0x3FFFFFFULL) << 22) | (30ULL << 48);
        out[2U * i]      = (uint32_t)w;
        out[2U * i + 1U] = (uint32_t)(w >> 32);
    }
}

int qcom_cam_ife780_emit_gtm131(QcomCamCdmBuf *buf, uint32_t lut_iova, uint32_t lut_bank)
{
    if (!buf || lut_iova == 0U) return -1;
    uint32_t w[263] = { lut_bank & 1U, lut_bank & 1U, 1U, 16U, 32U, 16U, 0U };
    for (uint32_t i = 0U; i < 256U; i++) w[7U + i] = kIfe780GtmX[i];
    const int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_GTM131_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, w, 263U);
    if (rc != 0) return rc;
    return qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, lut_iova, IFE780_GTM131_DMI_BYTES, 1U,
                                 IFE780_MOD_GTM131_BASE + IFE780_DMI_OFF_CFG);
}

int qcom_cam_ife780_emit_wm_config(QcomCamCdmBuf *buf, const QcomCamIfe780WmCfg *cfg)
{
    if (!buf || !cfg || cfg->wm_id >= IFE780_WM_COUNT) return -1;

    const int is_ubwc = (cfg->fmt == IFE780_FMT_UBWC_NV12 ||
                         cfg->fmt == IFE780_FMT_UBWC_NV12_4R ||
                         cfg->fmt == IFE780_FMT_UBWC_TP10) ? 1 : 0;
    const int is_ubwc_capable = (cfg->wm_id == (uint8_t)IFE780_WM_VIDEO_FULL_Y ||
                                 cfg->wm_id == (uint8_t)IFE780_WM_VIDEO_FULL_C ||
                                 cfg->wm_id == (uint8_t)IFE780_WM_DISPLAY_FULL_Y ||
                                 cfg->wm_id == (uint8_t)IFE780_WM_DISPLAY_FULL_C) ? 1 : 0;
    if (is_ubwc && !is_ubwc_capable) return -2;

    /* Enforce verified camera.ko WM[1] (VIDEO_FULL_C) addr_cfg 0x0E70 aliasing guard!
     * For linear NV12 on WM[1], if low byte differs from WM[0], writing 0x0E70 corrupts WM[0] Y!
     * Direct Linear NV12 IOSurfaces MUST use DISPLAY_FULL WM[4..5] (0x1270 / 0x1370). */
    const uint8_t low_byte = (uint8_t)(cfg->image_iova & 0xFFULL);
    if (cfg->wm_id == (uint8_t)IFE780_WM_VIDEO_FULL_C && !is_ubwc &&
        low_byte != cfg->paired_y_low_byte) {
        return -3;
    }
    if (is_ubwc && ((cfg->image_iova & 0xFFFULL) != 0ULL || (cfg->meta_iova & 0xFFULL) != 0ULL)) {
        return -4; /* UBWC requires 4096B-aligned data plane & 256B-aligned meta plane */
    }
    if (!cfg->is_1d_mode && (cfg->stride == 0U || (cfg->stride & 0xFU) != 0U)) {
        return -5; /* 2D BUS_WR requires 16-byte aligned stride */
    }

    const uint32_t base = IFE780_WM_BASE((uint32_t)cfg->wm_id);
    uint32_t packer = IFE780_PACKER_LINEAR_PLAIN8; /* 0x03 = PACKER_FMT_VER3_PLAIN_8_LSB_MSB_10 */
    uint32_t ubwc_mode = IFE780_UBWC_MODE_LINEAR;
    if (cfg->fmt == IFE780_FMT_UBWC_NV12) {
        packer    = IFE780_PACKER_UBWC_NV12;
        ubwc_mode = cfg->is_chroma_plane ? IFE780_UBWC_MODE_NV12_UV : IFE780_UBWC_MODE_NV12_Y;
    } else if (cfg->fmt == IFE780_FMT_UBWC_NV12_4R) {
        packer    = IFE780_PACKER_UBWC_NV12;
        ubwc_mode = cfg->is_chroma_plane ? IFE780_UBWC_MODE_NV12_4R_UV : IFE780_UBWC_MODE_NV12_4R_Y;
    } else if (cfg->fmt == IFE780_FMT_UBWC_TP10) {
        packer    = IFE780_PACKER_UBWC_TP10;
        ubwc_mode = cfg->is_chroma_plane ? IFE780_UBWC_MODE_TP10_UV : IFE780_UBWC_MODE_TP10_Y;
    } else if (cfg->fmt == IFE780_FMT_STATS_PLAIN32) {
        packer    = IFE780_PACKER_PLAIN_32;
    } else if (cfg->fmt == IFE780_FMT_STATS_PLAIN64) {
        packer    = IFE780_PACKER_PLAIN_64;
    } else if (cfg->fmt == IFE780_FMT_STATS_PLAIN128) {
        packer    = IFE780_PACKER_PLAIN_128;
    } else if (cfg->fmt == IFE780_FMT_STATS_PLAIN8) {
        packer    = IFE780_PACKER_PLAIN_8;
    } else if (cfg->fmt == IFE780_FMT_STATS_PLAIN16) {
        packer    = IFE780_PACKER_PLAIN_16;
    }

    const uint32_t frame_bytes = cfg->frame_bytes
                                     ? cfg->frame_bytes
                                     : (cfg->is_1d_mode ? cfg->width : (cfg->stride * cfg->height));
    const uint32_t wm_cfg = IFE780_WM_CFG_EN | (cfg->is_1d_mode ? IFE780_WM_CFG_MODE_1D : IFE780_WM_CFG_MODE_2D);
    /* Verified verbatim in Xiaomi 13 camera.ko & live golden kmsg (cam_vfe_bus_ver3_update_wm):
     *   - 1D frame-based WMs (stats): IMAGE_CFG_0 = 0x00000000, IMAGE_CFG_2 (stride) = full frame_bytes
     *     (e.g. WM11=0xA0000, WM18=0x10000, WM19=0x1000)!
     *   - 2D line-based WMs: IMAGE_CFG_0 = (height << 16) | width, stride = aligned stride. */
    const uint32_t img_cfg0   = cfg->is_1d_mode ? 0U : (((cfg->height & 0xFFFFU) << 16) | (cfg->width & 0xFFFFU));
    const uint32_t img_stride = cfg->is_1d_mode ? (frame_bytes ? frame_bytes : 1U) : (cfg->stride & 0xFFFFU);
    /* Exact Xiaomi 13 camera.ko cam_vfe_bus_ver3_update_hfr:
     *   irq_subsample_period=0, irq_subsample_pattern=1, framedrop_pattern=1 (NEVER 0xFFFFFFFF!). */
    const uint32_t fd_pat = cfg->framedrop_pattern ? cfg->framedrop_pattern : 1U;

    /* 1. Static WM configuration BEFORE pushing frame address FIFO (exact cam_vfe_bus_ver3_start_wm):
     *    IMAGE_CFG_0 (+0x0C), PACKER_CFG (+0x18), UBWC static (+0x44..+0x5C & +0x1C),
     *    MMU_PREF (+0x60..+0x64), WM_CFG (+0x00), DEBUG_STATUS_CFG (+0x84).
     *    CRITICAL: NEVER write UBWC_META_ADDR (+0x40) in linear mode (it pushes a bogus FIFO entry)! */
    int rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_IMAGE_CFG_0, &img_cfg0, 1U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_PACKER_CFG, &packer, 1U);
    if (rc != 0) return rc;

    if (is_ubwc_capable) {
        /* Verified across all 14 official Xiaomi 13 golden dumps (including 640x480 where 640%48=16):
         * UBWC_CTRL_2 (+0x50) is ALWAYS 0x12 (stride>=2048 || width>=1024) or 0x02 (narrow) when
         * h_init is tile-aligned; only mid-tile Dual-IFE splits set non-zero p_left in bits[21:16]. */
        const uint32_t ubwc_base_ctrl2 = (cfg->stride >= 2048U || cfg->width >= 1024U) ? 0x12U : 0x02U;
        const uint32_t partial_left = (is_ubwc && cfg->h_init != 0U)
                                          ? (ife780_calc_ubwc_ctrl2(cfg->fmt, cfg->h_init, cfg->width) & 0x003F0000U)
                                          : 0U;
        const uint32_t ctrl2 = is_ubwc
                                   ? (cfg->ubwc_ctrl_2 ? cfg->ubwc_ctrl_2 : (partial_left | ubwc_base_ctrl2))
                                   : 0U;
        /* Static UBWC regs ONLY (+0x44..+0x5C: 7 regs); +0x40 UBWC_META_ADDR is written below ONLY if is_ubwc! */
        uint32_t ubwc_static_regs[7];
        ubwc_static_regs[0] = is_ubwc ? cfg->meta_stride : 0U; /* +0x44 UBWC_META_CFG */
        ubwc_static_regs[1] = ubwc_mode;                       /* +0x48 UBWC_MODE_CFG */
        ubwc_static_regs[2] = 0U;                              /* +0x4C UBWC_STATS_CTRL */
        ubwc_static_regs[3] = ctrl2;                           /* +0x50 UBWC_CTRL_2 */
        ubwc_static_regs[4] = is_ubwc ? 0x08440000U : 0U;      /* +0x54 LOSSY_TH0 */
        ubwc_static_regs[5] = is_ubwc ? 0x00060608U : 0U;      /* +0x58 LOSSY_TH1 */
        ubwc_static_regs[6] = 0U;                              /* +0x5C LOSSY_VAR */
        rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_UBWC_META_CFG, ubwc_static_regs, 7U);
        if (rc != 0) return rc;
        uint32_t bw_lim = is_ubwc ? (cfg->is_chroma_plane ? 0x27U : 0x13U) : 0U;
        rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_BW_LIMITER, &bw_lim, 1U);
        if (rc != 0) return rc;
    }

    /* SMMU prefetch (+0x60..+0x64 ONLY; NEVER write +0x68 system_cache_cfg / LLCC SCID!) */
    uint32_t pref_regs[2];
    pref_regs[0] = 1U;          /* MMU_PREF_CFG */
    pref_regs[1] = 0xFFFFFFFFU; /* MMU_PREF_MAX */
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_MMU_PREF_CFG, pref_regs, 2U);
    if (rc != 0) return rc;

    /* Enable WM_CFG (+0x00) and constraint-error detection (+0x84 = 0x0B00) BEFORE pushing address! */
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_CFG, &wm_cfg, 1U);
    if (rc != 0) return rc;
    uint32_t dbg = 0x0B00U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_DEBUG_STATUS_CFG, &dbg, 1U);
    if (rc != 0) return rc;

    /* 2. Framedrop / IRQ subsample (+0x30..+0x3C) matching vfe780_bus_hw_info & cam_vfe_bus_ver3_update_hfr */
    uint32_t drop_regs[4];
    drop_regs[0] = cfg->framedrop_period; /* +0x30 FRAMEDROP_PER */
    drop_regs[1] = fd_pat;                /* +0x34 FRAMEDROP_PAT */
    drop_regs[2] = 0U;                    /* +0x38 IRQ_SUB_PER */
    drop_regs[3] = 1U;                    /* +0x3C IRQ_SUB_PAT */
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_FRAMEDROP_PER, drop_regs, 4U);
    if (rc != 0) return rc;

    /* 3. Per-frame WM update in exact cam_vfe_bus_ver3_update_wm order:
     *    IMAGE_CFG_1 (+0x10 h_init), IMAGE_CFG_2 (+0x14 stride), optional UBWC_META_ADDR (+0x40),
     *    IMAGE_ADDR (+0x04), ADDR_CFG (+0x70, skip WM1 alias), and FRAME_INCR (+0x08) LAST! */
    uint32_t geom_regs[2];
    geom_regs[0] = cfg->h_init & 0xFFFFU;
    geom_regs[1] = img_stride;
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_IMAGE_CFG_1, geom_regs, 2U);
    if (rc != 0) return rc;

    if (is_ubwc) {
        uint32_t meta_addr = (uint32_t)(cfg->meta_iova >> 8);
        rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_UBWC_META_ADDR, &meta_addr, 1U);
        if (rc != 0) return rc;
    }

    uint32_t img_addr = (uint32_t)(cfg->image_iova >> 8);
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_IMAGE_ADDR, &img_addr, 1U);
    if (rc != 0) return rc;

    /* Independent addr_cfg (+0x70); for WM[1] (which aliases 0x0E70), skip +0x70 so WM[0]'s 0x0E70 isn't touched! */
    if (cfg->wm_id != (uint8_t)IFE780_WM_VIDEO_FULL_C) {
        uint32_t addr_lo = (uint32_t)low_byte;
        rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_ADDR_CFG, &addr_lo, 1U);
        if (rc != 0) return rc;
    }

    uint32_t frm_incr = frame_bytes >> 8;
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_FRAME_INCR, &frm_incr, 1U);
    if (rc != 0) return rc;

    /* Exact cam_vfe_bus_ver3_process_cmd (0xb3a7c..0xb3a94): re-emit WM_CFG (+0x00)
     * AFTER FRAME_INCR (+0x08) to commit the per-frame address & stride update! */
    return qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_WM_CFG, &wm_cfg, 1U);
}

int qcom_cam_ife780_emit_display_full_iosurface(QcomCamCdmBuf *buf,
                                                uint64_t y_iova, uint32_t y_stride,
                                                uint64_t uv_iova, uint32_t uv_stride,
                                                uint32_t width, uint32_t height,
                                                const QcomCamIfe780StripeGeom *opt_stripe)
{
    if (!buf || width == 0U || height == 0U || (width & 1U) || (height & 1U)) return -1;
    /* SM8550 Titan 780 linear BUS_WR WM stride alignment is 16 B (128-bit bus unit);
     * 64 B tile alignment applies only to UBWC formats. Match emit_wm_config & upstream checks. */
    if ((y_stride & 0xFU) != 0U || (uv_stride & 0xFU) != 0U) return -2;
    if (y_stride < width || uv_stride < width) return -3;

    const uint32_t out_w   = opt_stripe ? (uint32_t)opt_stripe->out_w : width;
    const uint32_t h_init  = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_y : 0U;
    const uint32_t h_initc = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_uv : 0U;

    /* DISPLAY_FULL Y -> WM[4] (independent addr_cfg 0x1270) */
    QcomCamIfe780WmCfg wm_y;
    ife780_zero_mem(&wm_y, sizeof(wm_y));
    wm_y.wm_id       = (uint8_t)IFE780_WM_DISPLAY_FULL_Y;
    wm_y.fmt         = IFE780_FMT_LINEAR_NV12;
    wm_y.hbb_is_16   = 1U;
    wm_y.image_iova  = y_iova;
    wm_y.width       = out_w;
    wm_y.height      = height;
    wm_y.h_init      = h_init;
    wm_y.stride      = y_stride;
    wm_y.frame_bytes = y_stride * height;
    int rc = qcom_cam_ife780_emit_wm_config(buf, &wm_y);
    if (rc != 0) return rc;

    /* DISPLAY_FULL C -> WM[5] (independent addr_cfg 0x1370) */
    QcomCamIfe780WmCfg wm_c;
    ife780_zero_mem(&wm_c, sizeof(wm_c));
    wm_c.wm_id           = (uint8_t)IFE780_WM_DISPLAY_FULL_C;
    wm_c.is_chroma_plane = 1U;
    wm_c.fmt             = IFE780_FMT_LINEAR_NV12;
    wm_c.hbb_is_16       = 1U;
    wm_c.image_iova      = uv_iova;
    wm_c.width           = out_w;
    wm_c.height          = height / 2U;
    wm_c.h_init          = h_initc;
    wm_c.stride          = uv_stride;
    wm_c.frame_bytes     = uv_stride * (height / 2U);
    return qcom_cam_ife780_emit_wm_config(buf, &wm_c);
}

int qcom_cam_ife780_emit_video_full_ubwc_tp10(QcomCamCdmBuf *buf,
                                              uint64_t base_iova, uint32_t width, uint32_t height,
                                              const QcomCamIfe780StripeGeom *opt_stripe,
                                              QcomCamIfe780UbwcLayout *out_layout)
{
    if (!buf || (base_iova & 0xFFFULL) != 0ULL) return -1;

    QcomCamIfe780UbwcLayout lay;
    int rc = qcom_cam_ife780_calc_ubwc_planes(IFE780_FMT_UBWC_TP10, width, height, 0U, &lay);
    if (rc != 0) return rc;
    if (out_layout) *out_layout = lay;

    const uint64_t y_meta_iova  = base_iova;
    const uint64_t y_data_iova  = y_meta_iova + (uint64_t)lay.y_meta_size;
    const uint64_t uv_meta_iova = y_data_iova + (uint64_t)lay.y_data_size;
    const uint64_t uv_data_iova = uv_meta_iova + (uint64_t)lay.uv_meta_size;

    const uint32_t out_w   = opt_stripe ? (uint32_t)opt_stripe->out_w : width;
    const uint32_t h_init  = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_y : 0U;
    const uint32_t h_initc = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_uv : 0U;

    /* VIDEO_FULL Y -> WM[0] UBWC 4.0 TP10 with HBB=16 (0x1036) */
    QcomCamIfe780WmCfg wm_y;
    ife780_zero_mem(&wm_y, sizeof(wm_y));
    wm_y.wm_id          = (uint8_t)IFE780_WM_VIDEO_FULL_Y;
    wm_y.fmt            = IFE780_FMT_UBWC_TP10;
    wm_y.hbb_is_16      = 1U;
    wm_y.image_iova     = y_data_iova;
    wm_y.meta_iova      = y_meta_iova;
    wm_y.width          = out_w;
    wm_y.height         = height;
    wm_y.h_init         = h_init;
    wm_y.stride         = lay.y_data_stride;
    wm_y.frame_bytes    = lay.y_data_size + lay.y_meta_size; /* cam_vfe_bus_ver3.c:3607-3611 */
    wm_y.meta_stride    = lay.y_meta_stride;
    wm_y.meta_scanlines = lay.y_meta_scanlines;
    rc = qcom_cam_ife780_emit_wm_config(buf, &wm_y);
    if (rc != 0) return rc;

    /* VIDEO_FULL C -> WM[1] UBWC 4.0 TP10 with HBB=16 (0x1036), 4096B-aligned (low_byte == 0) */
    QcomCamIfe780WmCfg wm_c;
    ife780_zero_mem(&wm_c, sizeof(wm_c));
    wm_c.wm_id             = (uint8_t)IFE780_WM_VIDEO_FULL_C;
    wm_c.is_chroma_plane   = 1U;
    wm_c.fmt               = IFE780_FMT_UBWC_TP10;
    wm_c.hbb_is_16         = 1U;
    wm_c.image_iova        = uv_data_iova;
    wm_c.meta_iova         = uv_meta_iova;
    wm_c.width             = out_w;
    wm_c.height            = height / 2U;
    wm_c.h_init            = h_initc;
    wm_c.stride            = lay.uv_data_stride;
    wm_c.frame_bytes       = lay.uv_data_size + lay.uv_meta_size; /* cam_vfe_bus_ver3.c:3607-3611 */
    wm_c.meta_stride       = lay.uv_meta_stride;
    wm_c.meta_scanlines    = lay.uv_meta_scanlines;
    wm_c.paired_y_low_byte = 0U;
    return qcom_cam_ife780_emit_wm_config(buf, &wm_c);
}

int qcom_cam_ife780_emit_video_full_linear_nv12(QcomCamCdmBuf *buf,
                                                uint64_t y_iova, uint32_t y_stride,
                                                uint64_t uv_iova, uint32_t uv_stride,
                                                uint32_t width, uint32_t height,
                                                const QcomCamIfe780StripeGeom *opt_stripe)
{
    if (!buf || width == 0U || height == 0U || (width & 1U) || (height & 1U)) return -1;
    if ((y_stride & 0xFU) != 0U || (uv_stride & 0xFU) != 0U) return -2;
    if (y_stride < width || uv_stride < width) return -3;

    const uint32_t out_w   = opt_stripe ? (uint32_t)opt_stripe->out_w : width;
    const uint32_t h_init  = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_y : 0U;
    const uint32_t h_initc = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_uv : 0U;

    QcomCamIfe780WmCfg wm_y;
    ife780_zero_mem(&wm_y, sizeof(wm_y));
    wm_y.wm_id       = (uint8_t)IFE780_WM_VIDEO_FULL_Y;
    wm_y.fmt         = IFE780_FMT_LINEAR_NV12;
    wm_y.hbb_is_16   = 1U;
    wm_y.image_iova  = y_iova;
    wm_y.width       = out_w;
    wm_y.height      = height;
    wm_y.h_init      = h_init;
    wm_y.stride      = y_stride;
    wm_y.frame_bytes = y_stride * height;
    int rc = qcom_cam_ife780_emit_wm_config(buf, &wm_y);
    if (rc != 0) return rc;

    QcomCamIfe780WmCfg wm_c;
    ife780_zero_mem(&wm_c, sizeof(wm_c));
    wm_c.wm_id             = (uint8_t)IFE780_WM_VIDEO_FULL_C;
    wm_c.is_chroma_plane   = 1U;
    wm_c.fmt               = IFE780_FMT_LINEAR_NV12;
    wm_c.hbb_is_16         = 1U;
    wm_c.image_iova        = uv_iova;
    wm_c.width             = out_w;
    wm_c.height            = height / 2U;
    wm_c.h_init            = h_initc;
    wm_c.stride            = uv_stride;
    wm_c.frame_bytes       = uv_stride * (height / 2U);
    wm_c.paired_y_low_byte = (uint8_t)(y_iova & 0xFFULL);
    return qcom_cam_ife780_emit_wm_config(buf, &wm_c);
}

static int ife780_emit_ds_wm_pair(QcomCamCdmBuf *buf, uint8_t wm_ds4, uint8_t wm_ds16,
                                  uint64_t ds4_iova, uint64_t ds16_iova,
                                  uint32_t full_w, uint32_t full_h,
                                  const QcomCamIfe780StripeGeom *opt_stripe)
{
    if (!buf || ds4_iova == 0ULL || ds16_iova == 0ULL) return -1;
    Ife780DsGeom g;
    ife780_calc_ds_geom(full_w, full_h, opt_stripe, &g);

    QcomCamIfe780WmCfg w4;
    ife780_zero_mem(&w4, sizeof(w4));
    w4.wm_id       = wm_ds4;
    w4.fmt         = IFE780_FMT_STATS_PLAIN64; /* pk_fmt = 10 (R2PD 2x2 packed 64-bit) */
    w4.image_iova  = ds4_iova;
    w4.width       = g.ds4_wm_w;
    w4.height      = g.ds4_wm_h;
    w4.h_init      = g.ds4_wm_h_init;
    w4.stride      = g.ds4_stride;
    w4.frame_bytes = g.ds4_stride * ife780_align_up(g.ds4_wm_h, 16U);
    int rc = qcom_cam_ife780_emit_wm_config(buf, &w4);
    if (rc != 0) return rc;

    QcomCamIfe780WmCfg w16;
    ife780_zero_mem(&w16, sizeof(w16));
    w16.wm_id       = wm_ds16;
    w16.fmt         = IFE780_FMT_STATS_PLAIN64; /* pk_fmt = 10 (R2PD 2x2 packed 64-bit) */
    w16.image_iova  = ds16_iova;
    w16.width       = g.ds16_wm_w;
    w16.height      = g.ds16_wm_h;
    w16.h_init      = g.ds16_wm_h_init;
    w16.stride      = g.ds16_stride;
    w16.frame_bytes = g.ds16_stride * ife780_align_up(g.ds16_wm_h, 16U);
    return qcom_cam_ife780_emit_wm_config(buf, &w16);
}

int qcom_cam_ife780_emit_vid_ds_wms(QcomCamCdmBuf *buf,
                                    uint64_t ds4_iova, uint64_t ds16_iova,
                                    uint32_t full_w, uint32_t full_h,
                                    const QcomCamIfe780StripeGeom *opt_stripe)
{
    return ife780_emit_ds_wm_pair(buf, (uint8_t)IFE780_WM_VIDEO_DS4, (uint8_t)IFE780_WM_VIDEO_DS16,
                                  ds4_iova, ds16_iova, full_w, full_h, opt_stripe);
}

int qcom_cam_ife780_emit_disp_ds_wms(QcomCamCdmBuf *buf,
                                     uint64_t ds4_iova, uint64_t ds16_iova,
                                     uint32_t full_w, uint32_t full_h,
                                     const QcomCamIfe780StripeGeom *opt_stripe)
{
    return ife780_emit_ds_wm_pair(buf, (uint8_t)IFE780_WM_DISPLAY_DS4, (uint8_t)IFE780_WM_DISPLAY_DS16,
                                  ds4_iova, ds16_iova, full_w, full_h, opt_stripe);
}

int qcom_cam_ife780_emit_fd_nv12_ex(QcomCamCdmBuf *buf, uint64_t y_iova, uint64_t uv_iova,
                                    uint32_t width, uint32_t height, uint32_t src_fps,
                                    const QcomCamIfe780StripeGeom *opt_stripe)
{
    if (!buf) return -1;
    const uint32_t w = width ? width : IFE780_FD_DEFAULT_W;
    const uint32_t h = height ? height : IFE780_FD_DEFAULT_H;
    const uint32_t stride = ife780_align_up(w, 64U);

    uint32_t drop_per = 0U;
    uint32_t drop_pat = 1U;
    if (src_fps >= 2U * IFE780_FD_CADENCE_HZ) {
        const uint32_t div = src_fps / IFE780_FD_CADENCE_HZ;
        drop_per = (div > 1U) ? (div - 1U) : 0U;
        drop_pat = 1U;
    }

    QcomCamIfe780WmCfg wm;
    ife780_zero_mem(&wm, sizeof(wm));
    wm.wm_id             = (uint8_t)IFE780_WM_FD_Y;
    wm.fmt               = IFE780_FMT_LINEAR_Y8;
    wm.image_iova        = y_iova;
    wm.width             = opt_stripe ? (uint32_t)opt_stripe->out_w : w;
    wm.height            = h;
    wm.h_init            = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_y : 0U;
    wm.stride            = stride;
    wm.frame_bytes       = stride * h;
    wm.framedrop_period  = drop_per;
    wm.framedrop_pattern = drop_pat;
    int rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    if (rc != 0) return rc;

    if (uv_iova != 0ULL) {
        QcomCamIfe780WmCfg wmc;
        ife780_zero_mem(&wmc, sizeof(wmc));
        wmc.wm_id             = (uint8_t)IFE780_WM_FD_C;
        wmc.is_chroma_plane   = 1U;
        wmc.fmt               = IFE780_FMT_LINEAR_NV12;
        wmc.image_iova        = uv_iova;
        wmc.width             = opt_stripe ? (uint32_t)opt_stripe->out_w : w;
        wmc.height            = h / 2U;
        wmc.h_init            = opt_stripe ? (uint32_t)opt_stripe->wm_h_init_uv : 0U;
        wmc.stride            = stride;
        wmc.frame_bytes       = stride * (h / 2U);
        wmc.framedrop_period  = drop_per;
        wmc.framedrop_pattern = drop_pat;
        return qcom_cam_ife780_emit_wm_config(buf, &wmc);
    }

    uint32_t fd_c_off = 0U;
    return qcom_cam_cdm_emit_reg_cont(buf, IFE780_WM_BASE(IFE780_WM_FD_C) + IFE780_WM_CFG, &fd_c_off, 1U);
}

int qcom_cam_ife780_emit_fd_y8_ex(QcomCamCdmBuf *buf, uint64_t y_iova,
                                  uint32_t width, uint32_t height, uint32_t src_fps,
                                  const QcomCamIfe780StripeGeom *opt_stripe)
{
    return qcom_cam_ife780_emit_fd_nv12_ex(buf, y_iova, 0ULL, width, height, src_fps, opt_stripe);
}

int qcom_cam_ife780_emit_fd_y8(QcomCamCdmBuf *buf, uint64_t y_iova,
                               uint32_t width, uint32_t height, uint32_t src_fps)
{
    return qcom_cam_ife780_emit_fd_y8_ex(buf, y_iova, width, height, src_fps, NULL);
}

int qcom_cam_ife780_emit_comp_groups(QcomCamCdmBuf *buf,
                                     const uint32_t group_wm_masks[IFE780_COMP_GROUP_COUNT],
                                     uint32_t irq_mask0, uint32_t irq_mask1)
{
    if (!buf || !group_wm_masks) return -1;
    (void)group_wm_masks; /* Titan 780 BUS_WR comp_grp assignments are hardwired per WM (vfe780_bus_hw_info)! */

    /* Verified verbatim in live Xiaomi 13 VFE1/VFE2 readback & cam_vfe_bus_ver3_start_vfe_out:
     *   - BUS_UBWC_STATIC_CFG (0x0C58) = 0x1036 (HBB=16); NEVER override BUS_CGC (0x0C08=0) or 0x0C54=0!
     *   - TOP_IRQ_MASK_0 (0x0034) = 0x0007F1D1, TOP_IRQ_MASK_1 (0x0038) = 0x00000000! */
    uint32_t ubwc_static = IFE780_UBWC_STATIC_CFG_HBB16;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_BUS_UBWC_STATIC_CFG, &ubwc_static, 1U);
    if (rc != 0) return rc;

    uint32_t masks[2];
    masks[0] = irq_mask0;
    masks[1] = irq_mask1;
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_BUS_IRQ_MASK_0, masks, 2U);
    if (rc != 0) return rc;

    uint32_t top_masks[2];
    top_masks[0] = IFE780_TOP_IRQ0_BUS_WR | IFE780_TOP_IRQ0_ERR_MASK;
    top_masks[1] = 0U;
    return qcom_cam_cdm_emit_reg_cont(buf, IFE780_TOP_IRQ_MASK_0, top_masks, 2U);
}

/* =========================================================================
 * 7. Direct MMIO Reset & BUS_WR Composite-Group IRQ Demux
 * ========================================================================= */

int qcom_cam_ife780_reset(const QcomCamOps *ops, uint32_t vfe_region)
{
    if (!ops || !ops->rd32) return -1;
    /* Verified verbatim in Xiaomi 13 camera.ko:
     *   - cam_vfe_top_ver4_reset (0xbaa04) is a no-op (VFE780 has no GLOBAL_RESET_CMD IRQ bit 31)
     *   - cam_vfe_top_ver4_init_hw (0xba964) verifies IFE_HW_VERSION (+0x000, 0x30010000 on fuxi). */
    const uint32_t ver = ops->rd32(ops->ctx, vfe_region, IFE780_HW_VERSION);
    return (ver != 0U && ver != 0xFFFFFFFFU) ? 0 : -2;
}

int qcom_cam_ife780_handle_bus_irq(const QcomCamOps *ops, uint32_t vfe_region,
                                   QcomCamIfe780BusIrqEvent *out_ev)
{
    if (!ops || !ops->rd32 || !ops->wr32 || !out_ev) return -1;
    ife780_zero_mem(out_ev, sizeof(*out_ev));

    const uint32_t top0 = ops->rd32(ops->ctx, vfe_region, IFE780_TOP_IRQ_STATUS_0);
    const uint32_t top1 = ops->rd32(ops->ctx, vfe_region, IFE780_TOP_IRQ_STATUS_1);
    const uint32_t st0  = ops->rd32(ops->ctx, vfe_region, IFE780_BUS_IRQ_STATUS_0);
    const uint32_t st1  = ops->rd32(ops->ctx, vfe_region, IFE780_BUS_IRQ_STATUS_1);
    out_ev->top_status0 = top0;
    out_ev->top_status1 = top1;
    out_ev->status0 = st0;
    out_ev->status1 = st1;
    if (top0 == 0U && top1 == 0U && st0 == 0U && st1 == 0U) return 0;

    /* Latch exact offending WM violation bitmasks BEFORE clearing IRQ status! */
    if ((st0 & IFE780_BUS_IRQ0_ERR_MASK) != 0U) {
        out_ev->ccif_status = ops->rd32(ops->ctx, vfe_region, IFE780_BUS_CCIF_VIOLATION_STATUS);
        out_ev->ovf_status  = ops->rd32(ops->ctx, vfe_region, IFE780_BUS_OVERFLOW_STATUS);
        out_ev->isz_status  = ops->rd32(ops->ctx, vfe_region, IFE780_BUS_IMAGE_SIZE_VIOLATION);
    }
    if ((top0 & IFE780_TOP_IRQ0_ERR_MASK) != 0U) {
        out_ev->top_err = ops->rd32(ops->ctx, vfe_region, 0x0064U);
    }

    if (st0 != 0U || st1 != 0U) {
        ops->wr32(ops->ctx, vfe_region, IFE780_BUS_IRQ_CLEAR_0, st0);
        ops->wr32(ops->ctx, vfe_region, IFE780_BUS_IRQ_CLEAR_1, st1);
        ops->wr32(ops->ctx, vfe_region, IFE780_BUS_IRQ_CMD, 1U);
    }
    if (top0 != 0U || top1 != 0U) {
        if (top0 != 0U) ops->wr32(ops->ctx, vfe_region, IFE780_TOP_IRQ_CLEAR_0, top0);
        if (top1 != 0U) ops->wr32(ops->ctx, vfe_region, IFE780_TOP_IRQ_CLEAR_1, top1);
        ops->wr32(ops->ctx, vfe_region, IFE780_TOP_IRQ_CMD, 1U);
    }

    out_ev->rup_done        = ((st0 & IFE780_BUS_IRQ0_RUP_DONE) != 0U) ? 1 : 0;
    out_ev->comp_group_mask = (st0 >> 1) & 0x1FU;
    out_ev->overflow        = ((st0 & IFE780_BUS_IRQ0_CCIF_VIOLATION) != 0U) ? 1 : 0;
    out_ev->violation       = ((st0 & IFE780_BUS_IRQ0_ERR_MASK) != 0U) ? 1 : 0;
    out_ev->wm_done_mask    = st1 & 0x07FFFFFFU;
    out_ev->handled         = 1;
    return 1;
}

/* =========================================================================
 * 8. Hardware 3A / AFD / CAF / Hist / LTM Stats CDM Emitters
 * ========================================================================= */

int qcom_cam_ife780_emit_bg_stats(QcomCamCdmBuf *buf, const QcomCamIfe780BgCfg *cfg)
{
    if (!buf || !cfg || cfg->h_num == 0U || cfg->v_num == 0U ||
        cfg->h_num > IFE780_BG_MAX_H_NUM || cfg->v_num > IFE780_BG_MAX_V_NUM ||
        cfg->rgn_width == 0U || cfg->rgn_height == 0U) {
        return -1;
    }

    const uint32_t h_off = (cfg->mod_base == IFE780_STATS_TINTLESS_BG_CFG)
                               ? ((uint32_t)cfg->h_offset & 0x3FFEU)
                               : ((uint32_t)cfg->h_offset & 0x3FFFU);
    const uint32_t sat18 = (cfg->sat_thresh_18b ? cfg->sat_thresh_18b : IFE780_BG_SAT_FIRST) & 0x3FFFFU;

    /* Exact camera.qcom.so camxifeaecbestats17titan680 / camxifeawbbgstats17titan680 order:
     *   +0x0C x5 -> +0x20 x10 -> +0x08 x1 -> +0x04 x1 -> +0x00 (MODULE_CFG) x1 LAST!
     *   - rgn_width / rgn_height rounded down to even (camera.qcom.so 0x979538..0x97953c)
     *   - +0x04 = sat_min / pedestal (0U, matching sat_regs[5..9] = 0U per 0xeda380..0xeda538)
     *   - +0x00 = bits[31:16] = 0xFFFF (0x979e14 / 0x97709c) | extended<<9 | MODULE_EN */
    uint32_t rw = (uint32_t)cfg->rgn_width & ~1U;
    uint32_t rh = (uint32_t)cfg->rgn_height & ~1U;
    if (rw < 2U) rw = 2U;
    if (rh < 2U) rh = 2U;
    uint32_t grid_regs[5];
    grid_regs[0] = (((uint32_t)(cfg->h_num - 1U) & 0x3FU) << 16) | h_off;
    grid_regs[1] = (rw - 1U) & 0x1FFU;
    grid_regs[2] = (((uint32_t)(cfg->v_num - 1U) & 0x3FU) << 16) | ((uint32_t)cfg->v_offset & 0x3FFFU);
    grid_regs[3] = (rh - 1U) & 0x1FFU;
    grid_regs[4] = 0U;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, cfg->mod_base + 0x0CU, grid_regs, 5U);
    if (rc != 0) return rc;

    uint32_t sat_regs[10];
    for (uint32_t i = 0U; i < 5U; i++) sat_regs[i] = sat18 << 14;
    for (uint32_t i = 5U; i < 10U; i++) sat_regs[i] = 0U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, cfg->mod_base + 0x20U, sat_regs, 10U);
    if (rc != 0) return rc;

    /* Exact Xiaomi 13 golden (imx800_preview_1920x1440) + camera.qcom.so 0xcca170..0xcca2c8:
     *   +0x08 = RGB->Y luma weights (R=5<<9, G=9<<17, B=2<<25)
     *   +0x04 = 0x0F000000U
     *   +0x00 = 0xFFFF0201U: bit 9 adds the saturated-pixel half of the 80-byte cell. The hardware writes
     *           80-byte cells with bit 9 clear too, leaving that half zero. */
    uint32_t r08 = (5U << 9) | (9U << 17) | (2U << 25);
    rc = qcom_cam_cdm_emit_reg_cont(buf, cfg->mod_base + 0x08U, &r08, 1U);
    if (rc != 0) return rc;

    uint32_t r04 = 0x0F000000U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, cfg->mod_base + 0x04U, &r04, 1U);
    if (rc != 0) return rc;

    uint32_t r00 = 0xFFFF0001U | (cfg->extended ? (1U << 9) : 0U);
    rc = qcom_cam_cdm_emit_reg_cont(buf, cfg->mod_base, &r00, 1U);
    if (rc != 0) return rc;

    if (cfg->dma_iova != 0ULL) {
        const uint32_t cell_bytes = cfg->extended ? (uint32_t)sizeof(QcomCamIfe780BgExtendedCell)
                                                  : (uint32_t)sizeof(QcomCamIfe780BgRegularCell);
        const uint32_t tot_bytes = (uint32_t)cfg->h_num * (uint32_t)cfg->v_num * cell_bytes;
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id       = cfg->wm_id;
        wm.is_1d_mode  = 1U;
        wm.fmt         = IFE780_FMT_STATS_PLAIN64;
        wm.image_iova  = cfg->dma_iova;
        wm.width       = (tot_bytes <= 0xFFFFU) ? tot_bytes : 0xFFFFU;
        wm.height      = 1U;
        wm.stride      = ife780_align_up((tot_bytes <= 0xFFFFU) ? tot_bytes : 0xFFFFU, 16U);
        wm.frame_bytes = tot_bytes;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

int qcom_cam_ife780_emit_rs16_stats(QcomCamCdmBuf *buf, const QcomCamIfe780Rs16Cfg *cfg)
{
    if (!buf || !cfg || cfg->h_num == 0U || cfg->h_num > IFE780_RS16_MAX_H_NUM ||
        cfg->v_num == 0U || cfg->v_num > IFE780_RS16_MAX_V_NUM ||
        cfg->rgn_width == 0U || cfg->rgn_height == 0U || cfg->rgn_height > 32U) {
        return -1;
    }

    const uint32_t first_w = cfg->first_rgn_width ? (uint32_t)cfg->first_rgn_width : (uint32_t)cfg->rgn_width;
    const uint32_t last_w  = cfg->last_rgn_width  ? (uint32_t)cfg->last_rgn_width  : (uint32_t)cfg->rgn_width;
    const uint32_t bright  = cfg->bright_thr_18b  ? cfg->bright_thr_18b            : 0x3C000U;
    const uint32_t dark    = cfg->dark_thr_18b    ? cfg->dark_thr_18b              : 0x04800U;

    /* Exact Xiaomi 13 camera.qcom.so (0xa3da4c..0xa3da84):
     *   shift_bits = floor(log2(rgn_width * rgn_height)) + 3 (clamped [0, 31]). */
    uint32_t shift_bits = (uint32_t)cfg->shift_bits;
    if (shift_bits == 0U) {
        uint32_t area = (uint32_t)cfg->rgn_width * (uint32_t)cfg->rgn_height;
        uint32_t lg = 0U;
        while (area > 1U) {
            area >>= 1;
            lg++;
        }
        shift_bits = lg + 3U;
        if (shift_bits > 31U) shift_bits = 31U;
    }

    /* Grp 0 (+0x00): RS_MODULE_CFG */
    uint32_t mod_cfg = 1U |
                       (((uint32_t)cfg->channel_sel & 0x7U) << 5) |
                       ((shift_bits & 0x1FU) << 8);
    int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_RS16_CFG, &mod_cfg, 1U);
    if (rc != 0) return rc;

    /* Grp 1..4 (+0x08..+0x1C): 6 contiguous regs per IFEBayerRSStats16Titan780 (0x27ae0..0x27c2c)
     * & camera.qcom.so (0xa3d4f4..0xa3d514: RGB->Y luma weights scaled by 16 -> {5, 9, 2}, sum=16). */
    uint32_t g14[6];
    g14[0] = (((uint32_t)cfg->v_offset & 0x3FFFU) << 16) | ((uint32_t)cfg->h_offset & 0x3FFFU);
    g14[1] = (((uint32_t)(cfg->v_num - 1U) & 0x3FFU) << 16) | ((uint32_t)(cfg->h_num - 1U) & 0x7U);
    g14[2] = (((uint32_t)(cfg->rgn_height - 1U) & 0x1FU) << 16) | ((uint32_t)(cfg->rgn_width - 1U) & 0x1FFFU);
    g14[3] = (bright & 0x3FFFFU) << 14;
    g14[4] = (((first_w - 1U) & 0x1FFFU) << 16) | ((last_w - 1U) & 0x1FFFU);
    g14[5] = (5U) | (9U << 9) | (2U << 18); /* Exact camera.qcom.so 0xa3d4f4 luma weights {5, 9, 2} */
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_RS16_CFG + 0x08U, g14, 6U);
    if (rc != 0) return rc;

    /* Grp 5 (+0x20..+0x64): 18 PWL regs per libisphwsetting.so IFEBayerRSStats16Titan780 (0x27c30..0x27e0c):
     *   pwl[0..7]   (+0x20..+0x3C): segmentBase[0..7] in bits[31:14] (18-bit unsigned)
     *   pwl[8..9]   (+0x40..+0x44): segmentStartBin[0..7] (4-bit monotonic bins at bits 0,6,12,18)
     *   pwl[10..17] (+0x48..+0x64): segmentSlope[0..7] in bits[31:14] (unity 1.0 in Q10 = 1024) */
    uint32_t pwl[18];
    for (uint32_t i = 0U; i < 8U; i++) {
        pwl[i]       = ((i * 0x8000U) & 0x3FFFFU) << 14;
        pwl[10U + i] = (1024U & 0x3FFFFU) << 14;
    }
    pwl[8] = (0U) | (2U << 6) | (4U << 12) | (6U << 18);
    pwl[9] = (8U) | (10U << 6) | (12U << 12) | (14U << 18);
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_RS16_CFG + 0x20U, pwl, 18U);
    if (rc != 0) return rc;

    /* Grp 6 (+0x68..+0x6C): bright/dark pixel rejection thresholds */
    uint32_t thr[2];
    thr[0] = (bright & 0x3FFFFU) << 14;
    thr[1] = (dark & 0x3FFFFU) << 14;
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_RS16_CFG + 0x68U, thr, 2U);
    if (rc != 0) return rc;

    /* WM[18] DMA configuration (4 * h_num * v_num bytes, max 32 KiB) */
    if (cfg->dma_iova != 0ULL) {
        const uint32_t tot_bytes = 4U * (uint32_t)cfg->h_num * (uint32_t)cfg->v_num;
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id             = (uint8_t)IFE780_WM_STATS_RS;
        wm.is_1d_mode        = 1U;
        wm.fmt               = IFE780_FMT_STATS_PLAIN32;
        wm.image_iova        = cfg->dma_iova;
        wm.width             = tot_bytes;
        wm.height            = 1U;
        wm.stride            = ife780_align_up(tot_bytes, 16U);
        wm.frame_bytes       = tot_bytes;
        wm.framedrop_period  = (cfg->frame_skip > 1U) ? (uint32_t)(cfg->frame_skip - 1U) : 0U;
        wm.framedrop_pattern = 1U;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

/*
 * CAF10 (0xC658..0xC6FC, 41 registers, DMI 0xC608, WM16).
 *
 * Register values: golden_fuxi_isp_dump cam_packets.bin, identical in imx800_preview_1920x1440,
 * imx800_photo_4096x3072, s5k3k1_preview_1920x1440 and s5k3k1_photo_3648x2736 from request 1 on
 * (requests 2, 3, 5 and 6 repeat them). Field layout: libisphwsetting.so IFECAFStats10Titan780
 * 0x263f0..0x26e84 and register groups 0x24d68..0x24f60; table packing: camera.qcom.so
 * CAFStats10::Execute 0x9a1d78..0x9a1fac.
 */
#define IFE780_CAF10_MODULE_CFG            0x00220001U /* EN | H IIR (bit 17) | V IIR (bit 21), flexible grid (bit 24 = 0) */
#define IFE780_CAF10_CELL_MIN              8U          /* camera.qcom.so 0x9a45ac, 0x9a47f4 */
#define IFE780_CAF10_CELL_MAX              1024U       /* camera.qcom.so 0x9a45bc, 0x9a4808 */
#define IFE780_CAF10_H_OFFSET_MIN          6U          /* camera.qcom.so 0x9a4528 */
/* Widest active window without the downscaler: the official check takes ceil(log2((width + 12) / 1824)) as the needed
 * downscale power (camera.qcom.so ValidateDependenceParams 0x9a1434..0x9a1470), and the downscaler is off here. A wider
 * window adds a constant energy to one column of the grid. */
#define IFE780_CAF10_ACTIVE_W_MAX          (1824U - 12U)
#define IFE780_CAF10_LEAD_IN               50U         /* Filter lead-in left of / above the grid: 1352 - 1302, 1204 - 1154 */

/* 0xC668..0xC6E4: luma weights off, FIR off, H and V IIR coefficients (Q14), coring thresholds and LUTs */
static const uint32_t kIfe780Caf10FilterRegs[32] QCOM_CAM_RO_DATA = {
    0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, 0x00000000U, /* 0xC668..0xC67C */
    0x000008DDU, 0x773BF723U, 0x08DDC763U, 0xF7230000U, 0xD11766A0U,              /* 0xC680..0xC690 H IIR */
    0x000008DDU, 0x773BF723U, 0x08DDC763U, 0xF7230000U, 0xD11766A0U,              /* 0xC694..0xC6A4 V IIR */
    0x00000011U,                                                                  /* 0xC6A8 output shifts */
    0x00000011U, 0x00000000U, 0x03081040U, 0x0B247144U, 0x0000040DU,              /* 0xC6AC..0xC6BC H coring */
    0x00000011U, 0x00000000U, 0x03081040U, 0x0B247144U, 0x0000040DU,              /* 0xC6C0..0xC6D0 V coring */
    0x00000010U, 0x00000010U, 0x00000000U, 0x00000000U, 0x00000000U               /* 0xC6D4..0xC6E4 */
};

/*
 * Focus region -> 5x5 grid. On the 4:3 modes the default region reproduces the official registers:
 * IMX800 offset 1352,1014 with 278 px columns, S5K3K1 offset 1204,902. The column width is confirmed
 * by the official dual-IFE split (1352 + 4 * 278 = 896 + 1568).
 */
int qcom_cam_ife780_caf10_layout(uint32_t raw_w, uint32_t raw_h, const QcomCamAfRoi *roi,
                                 QcomCamIfe780Caf10Cfg *out)
{
    const uint32_t n = IFE780_CAF10_ROI_GRID;
    if (!roi || !out || raw_w > 0x3FFFU || raw_h > 0x3FFFU ||
        raw_w < n * IFE780_CAF10_CELL_MIN + IFE780_CAF10_H_OFFSET_MIN || raw_h < n * IFE780_CAF10_CELL_MIN) {
        return -1;
    }
    ife780_zero_mem(out, sizeof(*out));

    uint32_t x = (uint32_t)(((uint64_t)roi->x_q16 * raw_w + 32768ULL) >> 16);
    uint32_t y = (uint32_t)(((uint64_t)roi->y_q16 * raw_h + 32768ULL) >> 16) & ~1U;
    uint32_t w = (uint32_t)(((uint64_t)roi->w_q16 * raw_w + 32768ULL) >> 16);
    uint32_t h = (uint32_t)(((uint64_t)roi->h_q16 * raw_h + 32768ULL) >> 16);

    const uint32_t w_max = IFE780_CAF10_ACTIVE_W_MAX - IFE780_CAF10_LEAD_IN;
    if (w > w_max) {
        x += (w - w_max) / 2U;
        w = w_max;
    }

    uint32_t cell_w = w / n;
    uint32_t cell_h = (h / n) & ~1U;
    if (cell_w < IFE780_CAF10_CELL_MIN) cell_w = IFE780_CAF10_CELL_MIN;
    if (cell_w > IFE780_CAF10_CELL_MAX) cell_w = IFE780_CAF10_CELL_MAX;
    if (cell_h < IFE780_CAF10_CELL_MIN) cell_h = IFE780_CAF10_CELL_MIN;
    if (cell_h > IFE780_CAF10_CELL_MAX) cell_h = IFE780_CAF10_CELL_MAX;
    const uint32_t cell_w_fit = (raw_w - IFE780_CAF10_H_OFFSET_MIN) / n;
    const uint32_t cell_h_fit = (raw_h / n) & ~1U;
    if (cell_w > cell_w_fit) cell_w = cell_w_fit;
    if (cell_h > cell_h_fit) cell_h = cell_h_fit;
    if (w < cell_w * n) w = cell_w * n;
    if (h < cell_h * n) h = cell_h * n;

    if (x > raw_w - cell_w * n) x = raw_w - cell_w * n;
    if (x < IFE780_CAF10_H_OFFSET_MIN) x = IFE780_CAF10_H_OFFSET_MIN;
    if (y > raw_h - cell_h * n) y = (raw_h - cell_h * n) & ~1U;

    const uint32_t x_end = (x + w < raw_w) ? (x + w) : raw_w;
    const uint32_t y_end = (y + h < raw_h) ? (y + h) : raw_h;
    out->h_offset   = (uint16_t)x;
    out->v_offset   = (uint16_t)y;
    out->h_num      = (uint16_t)n;
    out->v_num      = (uint16_t)n;
    out->rgn_width  = (uint16_t)cell_w;
    out->rgn_height = (uint16_t)cell_h;
    out->act_x_min  = (uint16_t)((x > IFE780_CAF10_LEAD_IN + IFE780_CAF10_H_OFFSET_MIN)
                                     ? (x - IFE780_CAF10_LEAD_IN) : IFE780_CAF10_H_OFFSET_MIN);
    out->act_y_min  = (uint16_t)((y > IFE780_CAF10_LEAD_IN) ? (y - IFE780_CAF10_LEAD_IN) : 0U);
    out->act_x_max  = (uint16_t)(x_end - 1U);
    out->act_y_max  = (uint16_t)(y_end - 1U);
    return 0;
}

void qcom_cam_ife780_pack_caf10_grid(const QcomCamIfe780Caf10Cfg *cfg, uint32_t *lut)
{
    if (!cfg || !lut) return;
    const uint32_t words = IFE780_CAF10_GRID_LUT_BYTES / 4U;
    for (uint32_t i = 0U; i < words; i++) {
        lut[i]         = (i < cfg->h_num) ? ((uint32_t)cfg->rgn_width - 1U)  : 0U;
        lut[words + i] = (i < cfg->v_num) ? ((uint32_t)cfg->rgn_height - 1U) : 0U;
    }
}

int qcom_cam_ife780_emit_caf10_stats(QcomCamCdmBuf *buf, const QcomCamIfe780Caf10Cfg *cfg)
{
    if (!buf || !cfg || cfg->h_num == 0U || cfg->h_num > IFE780_CAF10_MAX_GRID ||
        cfg->v_num == 0U || cfg->v_num > IFE780_CAF10_MAX_GRID ||
        cfg->rgn_width == 0U || cfg->rgn_height == 0U) {
        return -1;
    }
    const uint32_t cell_bytes = (uint32_t)cfg->h_num * (uint32_t)cfg->v_num *
                                (uint32_t)sizeof(QcomCamIfe780CafRoiCell);
    if (cfg->dma_bytes != 0U && cfg->dma_bytes < cell_bytes) return -1;

    const uint32_t bank = cfg->lut_bank & 1U;
    uint32_t hdr[3];
    hdr[0] = bank;
    hdr[1] = bank;
    hdr[2] = IFE780_CAF10_MODULE_CFG;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_CAF10_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, hdr, 3U);
    if (rc != 0) return rc;
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_CAF10_BASE + 0x68U, kIfe780Caf10FilterRegs, 32U);
    if (rc != 0) return rc;

    uint32_t geom[6];
    geom[0] = (((uint32_t)(cfg->h_num - 1U) & 0x3FU) << 16) | ((uint32_t)cfg->h_offset & 0x3FFFU);
    geom[1] = (((uint32_t)(cfg->v_num - 1U) & 0x3FU) << 16) | ((uint32_t)cfg->v_offset & 0x1FFFU);
    geom[2] = (((uint32_t)cfg->act_y_min & 0x3FFFU) << 16) | ((uint32_t)cfg->act_x_min & 0x3FFFU);
    geom[3] = (((uint32_t)cfg->act_y_max & 0x3FFFU) << 16) | ((uint32_t)cfg->act_x_max & 0x3FFFU);
    geom[4] = 0U;
    geom[5] = 0U;
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_CAF10_BASE + 0xE8U, geom, 6U);
    if (rc != 0) return rc;

    if (cfg->grid_dmi_iova != 0U) {
        for (uint32_t t = 0U; t < 2U; t++) {
            rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI,
                                       cfg->grid_dmi_iova + t * IFE780_CAF10_GRID_LUT_BYTES,
                                       IFE780_CAF10_GRID_LUT_BYTES, (uint8_t)(3U + t),
                                       IFE780_STATS_CAF10_BASE + IFE780_DMI_OFF_CFG);
            if (rc != 0) return rc;
        }
    }

    if (cfg->dma_iova != 0ULL) {
        const uint32_t slot_bytes = cfg->dma_bytes ? cfg->dma_bytes : ife780_align_up(cell_bytes, 256U);
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id       = (uint8_t)IFE780_WM_STATS_CAF;
        wm.is_1d_mode  = 1U;
        wm.fmt         = IFE780_FMT_STATS_PLAIN64;
        wm.image_iova  = cfg->dma_iova;
        wm.width       = slot_bytes;
        wm.height      = 1U;
        wm.stride      = slot_bytes;
        wm.frame_bytes = slot_bytes;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

int qcom_cam_ife780_emit_bhist_stats(QcomCamCdmBuf *buf, int is_bhist0, uint32_t in_w, uint32_t in_h,
                                     uint32_t lut_bank, uint64_t dma_iova)
{
    if (!buf || in_w == 0U || in_h == 0U) return -1;
    const uint32_t base  = is_bhist0 ? IFE780_STATS_BHIST0_BASE : IFE780_STATS_BHIST_BASE;
    const uint8_t  wm_id = is_bhist0 ? (uint8_t)IFE780_WM_STATS_BHIST0 : (uint8_t)IFE780_WM_STATS_BHIST;
    const uint32_t bank  = lut_bank & 1U;

    uint32_t hdr[3];
    hdr[0] = bank;
    hdr[1] = bank;
    hdr[2] = 1U;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, base + IFE780_DMI_OFF_LUT_BANK_SEL, hdr, 3U);
    if (rc != 0) return rc;

    uint32_t roi[3];
    roi[0] = ((in_w - 1U) & 0x3FFFU) << 16; /* H [0..in_w-1] */
    roi[1] = ((in_h - 1U) & 0x3FFFU) << 16; /* V [0..in_h-1] */
    roi[2] = (19U) | (38U << 10) | (7U << 20);
    rc = qcom_cam_cdm_emit_reg_cont(buf, base + 0x64U, roi, 3U);
    if (rc != 0) return rc;

    if (dma_iova != 0ULL) {
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id       = wm_id;
        wm.is_1d_mode  = 1U;
        wm.fmt         = IFE780_FMT_STATS_PLAIN64;
        wm.image_iova  = dma_iova;
        wm.width       = IFE780_BHIST_BYTES;
        wm.height      = 1U;
        wm.stride      = IFE780_BHIST_BYTES;
        wm.frame_bytes = IFE780_BHIST_BYTES;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

int qcom_cam_ife780_emit_ihist_stats_win(QcomCamCdmBuf *buf, uint32_t full_w, uint32_t in_h,
                                         uint32_t h_offset, uint32_t h_width,
                                         uint32_t lut_bank, uint32_t dmi_zero_iova,
                                         uint64_t dma_iova)
{
    if (!buf || full_w == 0U || in_h == 0U || h_width == 0U) return -1;
    const uint32_t bank = lut_bank & 1U;
    /* Exact Xiaomi 13 official golden IFEIHist (verified across all 7 golden modes):
     *   0xC060 = (full_w * in_h >= 12M) ? 0x1001 : 0x0C01
     *   0xC058..0xC05C = bank, then 4x 1024B zero DMI @ 0xC008 (sel=1..4)
     *   0xC068 = (0 << 16) | h_offset
     *   0xC06C = ((v_half - 1) << 16) | (h_half - 1), h_half = h_width/2, v_half = (in_h/2)*9/10 */
    uint32_t cfg0 = ((uint64_t)full_w * (uint64_t)in_h >= 12000000ULL) ? 0x00001001U : 0x00000C01U;
    int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_IHIST_BASE + IFE780_DMI_OFF_MODULE_CFG, &cfg0, 1U);
    if (rc != 0) return rc;

    uint32_t banks[2] = { bank, bank };
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_IHIST_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, banks, 2U);
    if (rc != 0) return rc;

    if (dmi_zero_iova != 0U) {
        for (uint8_t sel = 1U; sel <= 4U; sel++) {
            rc = qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, dmi_zero_iova,
                                       1024U, sel, IFE780_STATS_IHIST_BASE + IFE780_DMI_OFF_CFG);
            if (rc != 0) return rc;
        }
    }

    uint32_t h_half = (((h_width >= 2U) ? (h_width / 2U) : 1U) * 9U) / 10U;
    uint32_t v_half = (((in_h >= 2U) ? (in_h / 2U) : 1U) * 9U) / 10U;
    if (h_half == 0U) h_half = 1U;
    if (v_half == 0U) v_half = 1U;
    uint32_t win[2];
    win[0] = h_offset & 0x3FFFU; /* 0xC068: [29:16]=v_off(0), [13:0]=h_off */
    win[1] = (((v_half - 1U) & 0x3FFFU) << 16) | ((h_half - 1U) & 0x3FFFU); /* 0xC06C */
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_STATS_IHIST_BASE + 0x68U, win, 2U);
    if (rc != 0) return rc;

    if (dma_iova != 0ULL) {
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id       = (uint8_t)IFE780_WM_STATS_IHIST;
        wm.is_1d_mode  = 1U;
        wm.fmt         = IFE780_FMT_STATS_PLAIN16;
        wm.image_iova  = dma_iova;
        wm.width       = IFE780_IHIST_BYTES;
        wm.height      = 1U;
        wm.stride      = IFE780_IHIST_BYTES;
        wm.frame_bytes = IFE780_IHIST_BYTES;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

int qcom_cam_ife780_emit_ihist_stats_ex(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                        uint32_t lut_bank, uint32_t dmi_zero_iova,
                                        uint64_t dma_iova)
{
    return qcom_cam_ife780_emit_ihist_stats_win(buf, in_w, in_h, 0U, in_w, lut_bank, dmi_zero_iova, dma_iova);
}

int qcom_cam_ife780_emit_ihist_stats(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                     uint32_t lut_bank, uint64_t dma_iova)
{
    return qcom_cam_ife780_emit_ihist_stats_ex(buf, in_w, in_h, lut_bank, 0U, dma_iova);
}

int qcom_cam_ife780_emit_ltm_stats(QcomCamCdmBuf *buf, uint32_t in_w, uint32_t in_h,
                                   uint32_t lut_bank, uint64_t dma_iova)
{
    if (!buf || in_w == 0U || in_h == 0U) return -1;
    const uint32_t bank = lut_bank & 1U;
    uint32_t hdr[3];
    hdr[0] = bank;
    hdr[1] = bank;
    hdr[2] = 0x3U; /* bit[0]=EN | bit[1]=DC stats enable */
    int rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_BLTM121_BASE + IFE780_DMI_OFF_LUT_BANK_SEL, hdr, 3U);
    if (rc != 0) return rc;

    uint32_t dim[2];
    dim[0] = ((in_h & 0x3FFFU) << 16) | (in_w & 0x3FFFU);
    dim[1] = ((IFE780_LTM_DC_H & 0x1FU) << 16) | (IFE780_LTM_DC_W & 0x1FU);
    rc = qcom_cam_cdm_emit_reg_cont(buf, IFE780_MOD_BLTM121_BASE + 0x68U, dim, 2U);
    if (rc != 0) return rc;

    if (dma_iova != 0ULL) {
        /* Verbatim cam_vfe_bus_ver3.c:1271-1276: LTM_STATS uses 2D mode (en_cfg=1), PLAIN32 (0x09),
         * stride = ALIGNUP(width*4, 16) = 64 B for 15x13 grid. */
        const uint32_t ltm_stride = ife780_align_up(IFE780_LTM_DC_W * 4U, 16U);
        QcomCamIfe780WmCfg wm;
        ife780_zero_mem(&wm, sizeof(wm));
        wm.wm_id       = (uint8_t)IFE780_WM_LTM_STATS;
        wm.is_1d_mode  = 0U;
        wm.fmt         = IFE780_FMT_STATS_PLAIN32;
        wm.image_iova  = dma_iova;
        wm.width       = IFE780_LTM_DC_W;
        wm.height      = IFE780_LTM_DC_H;
        wm.stride      = ltm_stride;
        wm.frame_bytes = ltm_stride * IFE780_LTM_DC_H;
        rc = qcom_cam_ife780_emit_wm_config(buf, &wm);
    }
    return rc;
}

/* =========================================================================
 * 9. Zero-Copy Hardware Stats Parsers (WM11..26)
 * ========================================================================= */

static void ife780_unpack_bg_cell(const void *buf, uint32_t idx, int extended,
                                  uint64_t *r_s, uint64_t *gr_s, uint64_t *gb_s, uint64_t *b_s,
                                  uint32_t *r_c, uint32_t *gr_c, uint32_t *gb_c, uint32_t *b_c)
{
    if (extended) {
        /* camera.qcom.so 0xcca170..0xcca2c8 steps 0x50 per cell: pixels below the saturation threshold in the
         * first five channels, pixels above it in the last five. The cell average needs both parts. */
        const QcomCamIfe780BgExtendedCell *c = ((const QcomCamIfe780BgExtendedCell *)buf) + idx;
        uint64_t sum[4];
        uint32_t cnt[4];
        for (uint32_t k = 0U; k < 4U; k++) {
            sum[k] = (c->unsat[k] & 0x3FFFFFFFFULL) + (c->sat[k] & 0x3FFFFFFFFULL);
            cnt[k] = (uint32_t)((c->unsat[k] >> 48) & 0xFFFFULL) + (uint32_t)((c->sat[k] >> 48) & 0xFFFFULL);
        }
        *r_s  = sum[0];
        *gr_s = sum[1];
        *gb_s = sum[2];
        *b_s  = sum[3];
        *r_c  = cnt[0];
        *gr_c = cnt[1];
        *gb_c = cnt[2];
        *b_c  = cnt[3];
    } else {
        const QcomCamIfe780BgRegularCell *c = ((const QcomCamIfe780BgRegularCell *)buf) + idx;
        *r_s   = (uint64_t)(c->r_sum  & 0x3FFFFFFFU);
        *gr_s  = (uint64_t)(c->gr_sum & 0x3FFFFFFFU);
        *gb_s  = (uint64_t)(c->gb_sum & 0x3FFFFFFFU);
        *b_s   = (uint64_t)(c->b_sum  & 0x3FFFFFFFU);
        *r_c   = (uint32_t)c->r_cnt;
        *gr_c  = (uint32_t)c->gr_cnt;
        *gb_c  = (uint32_t)c->gb_cnt;
        *b_c   = (uint32_t)c->b_cnt;
    }
}

int qcom_cam_ife780_parse_aec_be(const void *buf, uint32_t h_num, uint32_t v_num,
                                 int extended, uint32_t shift, QcomCamIfe780AecBeParsed *out)
{
    if (!buf || !out || h_num == 0U || v_num == 0U ||
        h_num > IFE780_BG_MAX_H_NUM || v_num > IFE780_BG_MAX_V_NUM) {
        return -1;
    }
    ife780_zero_mem(out, sizeof(*out));

    uint32_t grid_sum[QCOM_CAM_AE_GRID_CELLS];
    uint32_t grid_sum16[QCOM_CAM_AE_GRID_CELLS];
    uint32_t grid_cnt[QCOM_CAM_AE_GRID_CELLS];
    uint32_t hist64[QCOM_CAM_HIST_BINS];
    ife780_zero_mem(grid_sum, sizeof(grid_sum));
    ife780_zero_mem(grid_sum16, sizeof(grid_sum16));
    ife780_zero_mem(grid_cnt, sizeof(grid_cnt));
    ife780_zero_mem(hist64, sizeof(hist64));

    uint64_t total_y10 = 0ULL;
    uint32_t total_cells = 0U;
    uint32_t sat_cells = 0U;

    for (uint32_t v = 0U; v < v_num; v++) {
        const uint32_t ae_r = (v * QCOM_CAM_AE_GRID_H) / v_num;
        for (uint32_t h = 0U; h < h_num; h++) {
            uint64_t rs = 0ULL, grs = 0ULL, gbs = 0ULL, bs = 0ULL;
            uint32_t rc = 0U, grc = 0U, gbc = 0U, bc = 0U;
            ife780_unpack_bg_cell(buf, v * h_num + h, extended,
                                  &rs, &grs, &gbs, &bs, &rc, &grc, &gbc, &bc);
            const uint32_t gc = grc + gbc;
            if (rc == 0U || gc == 0U || bc == 0U) continue;

            const uint32_t r_avg = ife780_clamp_u32((uint32_t)((rs / (uint64_t)rc) >> shift), 0U, 1023U);
            const uint32_t g_avg = ife780_clamp_u32((uint32_t)(((grs + gbs) / (uint64_t)gc) >> shift), 0U, 1023U);
            const uint32_t b_avg = ife780_clamp_u32((uint32_t)((bs / (uint64_t)bc) >> shift), 0U, 1023U);
            const uint32_t y10   = ife780_clamp_u32((r_avg * 306U + g_avg * 601U + b_avg * 116U + 512U) >> 10, 0U, 1023U);

            const uint32_t ae_c = (h * QCOM_CAM_AE_GRID_W) / h_num;
            const uint32_t gidx = ae_r * QCOM_CAM_AE_GRID_W + ae_c;
            grid_sum[gidx] += (y10 >> 2);
            grid_sum16[gidx] += ((uint32_t)(rs / (uint64_t)rc) * 306U + (uint32_t)((grs + gbs) / (uint64_t)gc) * 601U +
                                 (uint32_t)(bs / (uint64_t)bc) * 116U) >> (shift + 4U);
            grid_cnt[gidx]++;

            hist64[y10 >> 4]++;
            total_y10 += (uint64_t)y10;
            total_cells++;
            if (y10 >= (IFE780_AEC_SAT_FRONT >> IFE780_BG_SHIFT_10BIT)) sat_cells++;
        }
    }

    if (total_cells == 0U) return -2;

    for (uint32_t i = 0U; i < QCOM_CAM_AE_GRID_CELLS; i++) {
        out->ae_grid_luma8[i] = (grid_cnt[i] > 0U)
                                    ? (uint8_t)ife780_clamp_u32(grid_sum[i] / grid_cnt[i], 0U, 255U)
                                    : 0U;
        out->ae_grid_luma16[i] = (grid_cnt[i] > 0U)
                                     ? (uint16_t)ife780_clamp_u32(grid_sum16[i] / grid_cnt[i], 0U, 65535U)
                                     : 0U;
    }

    const uint32_t t05 = (total_cells * 5U) / 100U;
    const uint32_t t98 = (total_cells * 98U) / 100U;
    uint32_t acc = 0U, p05 = 0U, p98 = 0U;
    int got05 = 0, got98 = 0;
    for (uint32_t b = 0U; b < QCOM_CAM_HIST_BINS; b++) {
        acc += hist64[b];
        if (!got05 && acc >= t05) { p05 = b * 4U + 2U; got05 = 1; }
        if (!got98 && acc >= t98) { p98 = b * 4U + 2U; got98 = 1; }
    }

    out->avg_luma10    = (uint32_t)(total_y10 / (uint64_t)total_cells);
    out->p05_luma8     = ife780_clamp_u32(p05, 0U, 255U);
    out->p98_luma8     = ife780_clamp_u32(p98, 0U, 255U);
    out->sat_ratio_q10 = (sat_cells * 1024U) / total_cells;
    out->valid_cells   = total_cells;
    out->valid         = 1U;
    return 0;
}

uint32_t qcom_cam_ife780_saturated_cells(const void *buf, uint32_t h_num, uint32_t v_num, const QcomCamAfRoi *roi, uint32_t pct)
{
    if (!buf || !roi) return 0U;
    const uint32_t h0 = (roi->x_q16 * h_num) >> 16, h1 = ((roi->x_q16 + roi->w_q16) * h_num) >> 16;
    const uint32_t v0 = (roi->y_q16 * v_num) >> 16, v1 = ((roi->y_q16 + roi->h_q16) * v_num) >> 16;
    uint32_t cells = 0U;
    for (uint32_t v = v0; v < v1 && v < v_num; v++) {
        for (uint32_t h = h0; h < h1 && h < h_num; h++) {
            const QcomCamIfe780BgExtendedCell *c = ((const QcomCamIfe780BgExtendedCell *)buf) + v * h_num + h;
            uint32_t sat = 0U, all = 0U;
            for (uint32_t k = 0U; k < 4U; k++) {
                sat += (uint32_t)(c->sat[k] >> 48);
                all += (uint32_t)(c->unsat[k] >> 48) + (uint32_t)(c->sat[k] >> 48);
            }
            if (sat * 100U > all * pct) cells++;
        }
    }
    return cells;
}

int qcom_cam_ife780_parse_awb_bg(const void *buf, uint32_t h_num, uint32_t v_num,
                                 int extended, uint32_t shift, const QcomCamIspConfig *cfg, QcomCamCompactStats *out_stats)
{
    if (!buf || !out_stats || h_num == 0U || v_num == 0U ||
        h_num > IFE780_BG_MAX_H_NUM || v_num > IFE780_BG_MAX_V_NUM) {
        return -1;
    }
    ife780_zero_mem(out_stats, sizeof(*out_stats));

    QcomCamAwbState *awb = cfg ? cfg->awb_state : NULL;
    qcom_cam_awb_frame_begin(awb, cfg, h_num * v_num);

    uint32_t ae_sum[QCOM_CAM_AE_GRID_CELLS];
    uint32_t ae_cnt[QCOM_CAM_AE_GRID_CELLS];
    ife780_zero_mem(ae_sum, sizeof(ae_sum));
    ife780_zero_mem(ae_cnt, sizeof(ae_cnt));

    uint64_t total_g = 0ULL;
    uint32_t total_cnt = 0U;
    uint32_t sat_cnt = 0U;
    uint32_t dark_cnt = 0U;

    for (uint32_t v = 0U; v < v_num; v++) {
        const uint32_t ae_r = (v * QCOM_CAM_AE_GRID_H) / v_num;
        for (uint32_t h = 0U; h < h_num; h++) {
            uint64_t rs = 0ULL, grs = 0ULL, gbs = 0ULL, bs = 0ULL;
            uint32_t rc = 0U, grc = 0U, gbc = 0U, bc = 0U;
            ife780_unpack_bg_cell(buf, v * h_num + h, extended,
                                  &rs, &grs, &gbs, &bs, &rc, &grc, &gbc, &bc);
            const uint32_t gc = grc + gbc;
            if (rc == 0U || gc == 0U || bc == 0U) continue;

            const uint32_t rr = (uint32_t)((rs / (uint64_t)rc) >> shift);
            const uint32_t gg = (uint32_t)(((grs + gbs) / (uint64_t)gc) >> shift);
            const uint32_t bb = (uint32_t)((bs / (uint64_t)bc) >> shift);

            out_stats->raw_sum_r += (uint64_t)rr;
            out_stats->raw_sum_g += (uint64_t)gg;
            out_stats->raw_sum_b += (uint64_t)bb;
            out_stats->raw_samples++;

            const uint32_t y10 = ife780_clamp_u32((rr * 306U + gg * 601U + bb * 116U + 512U) >> 10, 0U, 1023U);
            total_g += (uint64_t)ife780_clamp_u32(gg, 0U, 1023U);
            total_cnt++;
            out_stats->hist64[y10 >> 4]++;
            /* SFStatScrV1 leaves a cell out by its share of saturated pixels: it gets the first half of the cell only */
            uint64_t ws[4] = { rs, grs, gbs, bs };
            uint32_t wc[4] = { rc, grc, gbc, bc };
            for (uint32_t k = 0U; extended != 0 && k < 4U; k++) {
                const uint64_t u = ((const QcomCamIfe780BgExtendedCell *)buf)[v * h_num + h].unsat[k];
                ws[k] = u & 0x3FFFFFFFFULL;
                wc[k] = (uint32_t)(u >> 48);
            }
            out_stats->bg_valid_zones += (uint32_t)qcom_cam_awb_frame_cell(awb, ws[0], ws[1] + ws[2], ws[3], wc[0],
                                                                          wc[1] + wc[2], wc[3], shift);
            const uint32_t white = IFE780_AWB_SAT_FRONT >> IFE780_BG_SHIFT_10BIT;
            if (rr >= white || gg >= white || bb >= white) {
                sat_cnt++;
                continue;
            }
            if (y10 < 32U) dark_cnt++;

            const uint32_t ae_c = (h * QCOM_CAM_AE_GRID_W) / h_num;
            const uint32_t gidx = ae_r * QCOM_CAM_AE_GRID_W + ae_c;
            ae_sum[gidx] += (y10 >> 2);
            ae_cnt[gidx]++;
        }
    }

    if (total_cnt == 0U) return -2;

    uint64_t w_num = 0ULL, w_den = 0ULL;
    for (uint32_t r = 0U; r < QCOM_CAM_AE_GRID_H; r++) {
        for (uint32_t c = 0U; c < QCOM_CAM_AE_GRID_W; c++) {
            const uint32_t idx = r * QCOM_CAM_AE_GRID_W + c;
            const uint8_t lv = (ae_cnt[idx] > 0U)
                                   ? (uint8_t)ife780_clamp_u32(ae_sum[idx] / ae_cnt[idx], 0U, 255U)
                                   : 0U;
            out_stats->ae_luma8[idx] = lv;
            const uint32_t wt = qcom_cam_chromatix_ae_center_weight_q8(r, c);
            w_num += (uint64_t)lv * (uint64_t)wt;
            w_den += (uint64_t)wt;
        }
    }

    out_stats->avg_luma10     = (uint32_t)(total_g / (uint64_t)total_cnt);
    out_stats->weighted_luma8 = (w_den > 0ULL) ? (uint32_t)((w_num + (w_den >> 1)) / w_den) : 0U;
    out_stats->sat_ratio_q10  = (sat_cnt  * 1024U) / total_cnt;
    out_stats->dark_ratio_q10 = (dark_cnt * 1024U) / total_cnt;

    const uint32_t t05 = (total_cnt * 5U) / 100U;
    const uint32_t t98 = (total_cnt * 98U) / 100U;
    uint32_t acc = 0U, p05 = 0U, p98 = 0U;
    int got05 = 0, got98 = 0;
    for (uint32_t b = 0U; b < QCOM_CAM_HIST_BINS; b++) {
        acc += out_stats->hist64[b];
        if (!got05 && acc >= t05) { p05 = b * 4U + 2U; got05 = 1; }
        if (!got98 && acc >= t98) { p98 = b * 4U + 2U; got98 = 1; }
    }
    out_stats->p05_luma8     = ife780_clamp_u32(p05, 0U, 255U);
    out_stats->p98_luma8     = ife780_clamp_u32(p98, 0U, 255U);
    out_stats->high_contrast = (out_stats->p98_luma8 > out_stats->p05_luma8 + 110U) ? 1U : 0U;
    out_stats->valid         = 1U;
    return 0;
}

uint64_t qcom_cam_ife780_parse_caf10(const QcomCamIfe780CafRoiCell *cells,
                                     uint32_t h_num, uint32_t v_num, const QcomCamAfRoi *opt_roi)
{
    if (!cells || h_num == 0U || v_num == 0U ||
        h_num > IFE780_CAF10_MAX_GRID || v_num > IFE780_CAF10_MAX_GRID) {
        return 0ULL;
    }

    uint32_t x0 = 0U, x1 = h_num, y0 = 0U, y1 = v_num;
    if (opt_roi && opt_roi->w_q16 > 0U && opt_roi->h_q16 > 0U) {
        x0 = (uint32_t)(((uint64_t)opt_roi->x_q16 * (uint64_t)h_num) >> 16);
        x1 = (uint32_t)(((uint64_t)(opt_roi->x_q16 + opt_roi->w_q16) * (uint64_t)h_num + 65535ULL) >> 16);
        y0 = (uint32_t)(((uint64_t)opt_roi->y_q16 * (uint64_t)v_num) >> 16);
        y1 = (uint32_t)(((uint64_t)(opt_roi->y_q16 + opt_roi->h_q16) * (uint64_t)v_num + 65535ULL) >> 16);
        if (x0 >= h_num) x0 = h_num - 1U;
        if (y0 >= v_num) y0 = v_num - 1U;
        if (x1 > h_num)  x1 = h_num;
        if (y1 > v_num)  y1 = v_num;
        if (x1 <= x0)    x1 = x0 + 1U;
        if (y1 <= y0)    y1 = y0 + 1U;
    }

    /* Energy per cell. Bits 39..61 of the first word (camera.qcom.so 0xcc431c..0xcc4370) hold a sample count that is
     * 5000 to 9200 for cells of 58380 pixels and changes with the picture content. A mean over that count stays
     * nearly level while the energy falls with the blur, so the count is not part of the score. */
    uint64_t sum_sq = 0ULL;
    for (uint32_t y = y0; y < y1; y++) {
        for (uint32_t x = x0; x < x1; x++) {
            const QcomCamIfe780CafRoiCell *c = &cells[y * h_num + x];
            sum_sq += (c->h1_sum_sq & 0xFFFFFFFFFFULL) + (c->v_sum_sq & 0xFFFFFFFFFFULL);
        }
    }
    return sum_sq / ((uint64_t)(x1 - x0) * (uint64_t)(y1 - y0));
}

void qcom_cam_ife780_merge_ihist(const QcomCamIfe780IHistOutput *left,
                                 const QcomCamIfe780IHistOutput *right,
                                 QcomCamIfe780IHistOutput *out)
{
    if (!left || !right || !out) return;
    /* 16-bit saturating add matching TitanStatsParser::ParseIHistStats (0xcd2728..0xcd2780) */
    for (uint32_t ch = 0U; ch < 4U; ch++) {
        for (uint32_t b = 0U; b < 256U; b++) {
            const uint32_t s = (uint32_t)left->ch[ch][b] + (uint32_t)right->ch[ch][b];
            out->ch[ch][b] = (s > 65535U) ? 65535U : (uint16_t)s;
        }
    }
}

uint32_t qcom_cam_ife780_parse_ltm_dc_mean(const QcomCamIfe780LtmDcStats *stats)
{
    if (!stats) return 0U;
    uint64_t acc = 0ULL;
    for (uint32_t r = 0U; r < IFE780_LTM_DC_H; r++) {
        for (uint32_t c = 0U; c < IFE780_LTM_DC_W; c++) {
            acc += (uint64_t)(stats->dc_grid[r][c] & 0x3FFFU);
        }
    }
    return (uint32_t)(acc / (uint64_t)(IFE780_LTM_DC_H * IFE780_LTM_DC_W));
}

/* =========================================================================
 * 10. Hardware RS16 Anti-Flicker (AFD) Engine & FLL-Invariant Band Step
 *     Ported verbatim from Xiaomi 13 com.qti.stats.afd.so (0x20c60..0x25200)
 * ========================================================================= */

const int16_t *qcom_cam_ife780_afd_sin_q10_lut(void)
{
    return kIfe780AfdSinQ10;
}

void qcom_cam_ife780_band_steps(uint64_t pixel_clk_hz, uint32_t llp,
                                uint32_t *out_50hz, uint32_t *out_60hz)
{
    qcom_cam_ae_compute_band_steps(pixel_clk_hz, llp, out_50hz, out_60hz);
}

uint32_t qcom_cam_ife780_afd_correlate_q10(const int32_t *diff, uint32_t v_num, uint32_t p_bins,
                                           int64_t *out_sin, int64_t *out_cos)
{
    if (out_sin) *out_sin = 0;
    if (out_cos) *out_cos = 0;
    if (!diff || v_num == 0U || p_bins == 0U) return 0U;

    int64_t  acc_sin    = 0;
    int64_t  acc_cos    = 0;
    uint64_t sig_energy = 0ULL;

    for (uint32_t v = 0U; v < v_num; v++) {
        const uint32_t phi = ((v * IFE780_AFD_SIN_LUT_LEN) / p_bins) % IFE780_AFD_SIN_LUT_LEN;
        uint32_t cphi = phi + 180U;
        if (cphi >= IFE780_AFD_SIN_LUT_LEN) cphi -= IFE780_AFD_SIN_LUT_LEN;
        const int64_t d = (int64_t)diff[v];
        acc_sin    += (int64_t)kIfe780AfdSinQ10[phi]  * d;
        acc_cos    += (int64_t)kIfe780AfdSinQ10[cphi] * d;
        sig_energy += (uint64_t)(d * d);
    }

    if (out_sin) *out_sin = acc_sin;
    if (out_cos) *out_cos = acc_cos;
    if (sig_energy == 0ULL) return 0U;

    /* Exact normalized energy ratio R_q16 = 2 * ((X_sin^2 + X_cos^2) >> 20) * 65536 / (N * sig_energy).
     * Shift symmetrically if needed to prevent 64-bit overflow on large signals. */
    uint64_t e_raw = ((uint64_t)(acc_sin * acc_sin) + (uint64_t)(acc_cos * acc_cos)) >> 20;
    uint64_t denom = (uint64_t)v_num * sig_energy;
    if (denom == 0ULL) return 0U;

    while (e_raw > (UINT64_MAX >> 17) && denom > 1ULL) {
        e_raw >>= 1;
        denom >>= 1;
    }
    const uint64_t ratio = (e_raw << 17) / denom;
    return (ratio > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (uint32_t)ratio;
}

void qcom_cam_ife780_afd_init(QcomCamIfe780AfdCtx *ctx)
{
    if (!ctx) return;
    ife780_zero_mem(ctx, sizeof(*ctx));
    ctx->state = IFE780_AFD_DETECTING;
}

void qcom_cam_ife780_afd_set_spectral_hz(QcomCamIfe780AfdCtx *ctx, uint8_t hz)
{
    if (!ctx) return;
    if (hz == 50U || hz == 60U) ctx->spectral_hz = hz;
    else                        ctx->spectral_hz = 0U;
}

static uint32_t ife780_afd_period_bins(uint64_t pixel_clk_hz, uint32_t llp,
                                       uint32_t rgn_height, uint32_t flicker_hz)
{
    const uint64_t den = (uint64_t)flicker_hz * (uint64_t)llp * (uint64_t)rgn_height;
    if (den == 0ULL) return 0U;
    return (uint32_t)((pixel_clk_hz + (den >> 1)) / den);
}

static uint64_t ife780_u64_abs_diff(uint64_t a, uint64_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

static int ife780_dt_is_near_harmonic(uint64_t dt_ns, uint64_t period_ns)
{
    if (dt_ns == 0ULL || period_ns == 0ULL) return 0;
    const uint64_t rem = dt_ns % period_ns;
    const uint64_t dist = (rem <= (period_ns >> 1)) ? rem : (period_ns - rem);
    return (dist * 10ULL <= period_ns) ? 1 : 0; /* Within +/-10% of integer multiple */
}

int qcom_cam_ife780_afd_process_rs16(QcomCamIfe780AfdCtx *ctx,
                                     const QcomCamIfe780Rs16Word *rs_left, uint32_t h_left,
                                     const QcomCamIfe780Rs16Word *rs_right, uint32_t h_right,
                                     uint32_t v_num, uint32_t rgn_width, uint32_t rgn_height,
                                     uint64_t pixel_clk_hz, uint32_t llp, uint64_t sof_ns,
                                     QcomCamIfe780AfdResult *out_res)
{
    if (!ctx || !rs_left || !out_res || h_left == 0U || v_num < 16U ||
        v_num > IFE780_AFD_MAX_V_BINS || rgn_height == 0U || pixel_clk_hz == 0ULL || llp == 0U) {
        return -1;
    }
    const uint32_t h_right_eff = rs_right ? h_right : 0U;
    const uint32_t h_tot = h_left + h_right_eff;
    if (h_tot == 0U || h_tot > IFE780_RS16_MAX_H_NUM) return -2;

    ife780_zero_mem(out_res, sizeof(*out_res));
    ctx->frame_cnt++;

    const uint32_t p50 = ife780_afd_period_bins(pixel_clk_hz, llp, rgn_height, 100U);
    const uint32_t p60 = ife780_afd_period_bins(pixel_clk_hz, llp, rgn_height, 120U);
    out_res->p_bins_50 = p50;
    out_res->p_bins_60 = p60;

    /* 1. Spectral Sensor Fusion (com.qti.stats.afd.so 0x2ef80..0x2f310): immediate 1-frame lock */
    if (ctx->spectral_hz == 50U || ctx->spectral_hz == 60U) {
        ctx->state              = (ctx->spectral_hz == 50U) ? IFE780_AFD_LOCKED_50HZ : IFE780_AFD_LOCKED_60HZ;
        out_res->state          = ctx->state;
        out_res->antiband_mode  = (ctx->spectral_hz == 50U) ? QCOM_CAM_ANTIBAND_50HZ : QCOM_CAM_ANTIBAND_60HZ;
        out_res->used_spectral  = 1U;
        return 0;
    }

    /* 2. Extract per-column normalized Q8 row luma & apply pixel-count validity gate (0x211cc..0x2154c) */
    const uint32_t min_px = ((rgn_width * rgn_height) >= 4U) ? ((rgn_width * rgn_height) / 4U) : 1U;
    uint16_t cur_col_q8[IFE780_RS16_MAX_H_NUM][IFE780_AFD_MAX_V_BINS];
    uint32_t cur_mean_q8[IFE780_RS16_MAX_H_NUM];
    uint8_t  cur_valid[IFE780_RS16_MAX_H_NUM];

    for (uint32_t h = 0U; h < h_tot; h++) {
        uint32_t bad_bins = 0U;
        uint64_t sum_q8   = 0ULL;
        for (uint32_t v = 0U; v < v_num; v++) {
            const QcomCamIfe780Rs16Word *w = (h < h_left)
                                                 ? &rs_left[v * h_left + h]
                                                 : &rs_right[v * h_right_eff + (h - h_left)];
            if ((uint32_t)w->pixel_count < min_px) {
                bad_bins++;
                cur_col_q8[h][v] = 0U;
            } else {
                const uint32_t val_q8 = (((uint32_t)w->row_sum) << 8) / (uint32_t)w->pixel_count;
                cur_col_q8[h][v] = (val_q8 > 65535U) ? 65535U : (uint16_t)val_q8;
                sum_q8 += (uint64_t)cur_col_q8[h][v];
            }
        }
        cur_valid[h]   = (bad_bins * 4U <= v_num) ? 1U : 0U;
        cur_mean_q8[h] = (uint32_t)(sum_q8 / (uint64_t)v_num);
    }

    /* 3. Compute reference noise-floor frequencies strictly outside the Rayleigh main lobe (1/T_ro):
     *    >= 2 cycles of 50 Hz -> out-of-band 60 Hz & 170 Hz;
     *    <  2 cycles of 50 Hz -> 2nd/3rd harmonics 240 Hz & 300 Hz. */
    const int two_cycles = (p50 > 0U && v_num >= p50 * 2U) ? 1 : 0;
    const uint32_t p_ref_a = ife780_afd_period_bins(pixel_clk_hz, llp, rgn_height, two_cycles ? 60U  : 240U);
    const uint32_t p_ref_b = ife780_afd_period_bins(pixel_clk_hz, llp, rgn_height, two_cycles ? 170U : 300U);

    uint32_t r50 = 0U, r60 = 0U, rref = 0U;
    uint32_t valid_cols = 0U;
    int used_static = 0;

    if (p50 >= 8U && p60 >= 8U && v_num * 5U >= p60 * 4U) {
        int32_t sig[IFE780_AFD_MAX_V_BINS];

        /* 3a. Primary Rolling-Band Relative Frame-Difference Correlation:
         *     d_rel[v] = ((cur[v] - prev[v]) << 10) / ((cur[v] + prev[v]) >> 1)
         *     divides out multiplicative static scene contrast S(v) cleanly! */
        if (ctx->has_prev && ctx->prev_v_num == (uint16_t)v_num && ctx->prev_h_num == (uint8_t)h_tot) {
            uint64_t sum_r50 = 0ULL, sum_r60 = 0ULL, sum_ra = 0ULL, sum_rb = 0ULL;
            for (uint32_t h = 0U; h < h_tot; h++) {
                if (!cur_valid[h] || !ctx->prev_col_valid[h]) continue;
                const uint32_t pm = ctx->prev_col_mean_q8[h] ? ctx->prev_col_mean_q8[h] : 1U;
                const uint64_t dm = ife780_u64_abs_diff((uint64_t)cur_mean_q8[h], (uint64_t)ctx->prev_col_mean_q8[h]);
                if (dm * 100ULL > (uint64_t)pm * 12ULL) continue; /* Motion outlier guard */

                int64_t d_acc = 0;
                for (uint32_t v = 0U; v < v_num; v++) {
                    const int32_t c_val = (int32_t)cur_col_q8[h][v];
                    const int32_t p_val = (int32_t)ctx->prev_col_q8[h][v];
                    const int32_t avg   = (c_val + p_val) >> 1;
                    sig[v] = (avg > 0) ? (((c_val - p_val) * 1024) / avg) : 0;
                    d_acc += (int64_t)sig[v];
                }
                const int32_t d_mean = (int32_t)(d_acc / (int64_t)v_num);
                uint64_t ac_energy = 0ULL;
                for (uint32_t v = 0U; v < v_num; v++) {
                    sig[v] -= d_mean;
                    ac_energy += (uint64_t)((int64_t)sig[v] * (int64_t)sig[v]);
                }
                /* Require minimum AC modulation (> ~0.5% RMS in Q10) above quantization floor */
                if (ac_energy < (uint64_t)v_num * 25ULL) continue;

                sum_r50 += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p50, NULL, NULL);
                sum_r60 += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p60, NULL, NULL);
                if (p_ref_a >= 4U) sum_ra += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p_ref_a, NULL, NULL);
                if (p_ref_b >= 4U) sum_rb += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p_ref_b, NULL, NULL);
                valid_cols++;
            }
            if (valid_cols > 0U) {
                r50 = (uint32_t)(sum_r50 / (uint64_t)valid_cols);
                r60 = (uint32_t)(sum_r60 / (uint64_t)valid_cols);
                const uint32_t ra = (uint32_t)(sum_ra / (uint64_t)valid_cols);
                const uint32_t rb = (uint32_t)(sum_rb / (uint64_t)valid_cols);
                rref = (ra >= rb) ? ra : rb;
            }
        }

        /* 3b. Static-Band Fallback (com.qti.stats.afd.so 0x24c3c..0x25200):
         *     When T_frame is near an integer multiple of 8.333 ms (30.00 fps / 60 Hz aliasing)
         *     or 10.000 ms (25.00 fps / 50 Hz aliasing), frame-diff cancels stationary bands. */
        const uint64_t dt_ns = (ctx->has_prev && sof_ns > ctx->prev_sof_ns) ? (sof_ns - ctx->prev_sof_ns) : 0ULL;
        const int near_alias = ife780_dt_is_near_harmonic(dt_ns, 8333333ULL) ||
                               ife780_dt_is_near_harmonic(dt_ns, 10000000ULL);
        if (ctx->has_prev && near_alias && (valid_cols == 0U || (r50 < 16384U && r60 < 16384U))) {
            uint64_t sum_r50 = 0ULL, sum_r60 = 0ULL, sum_ra = 0ULL, sum_rb = 0ULL;
            uint32_t s_cols = 0U;
            for (uint32_t h = 0U; h < h_tot; h++) {
                if (!cur_valid[h]) continue;
                uint64_t ac_energy = 0ULL;
                for (uint32_t v = 0U; v < v_num; v++) {
                    sig[v] = (int32_t)cur_col_q8[h][v] - (int32_t)cur_mean_q8[h];
                    ac_energy += (uint64_t)((int64_t)sig[v] * (int64_t)sig[v]);
                }
                if (ac_energy < (uint64_t)v_num * 4ULL) continue;
                sum_r50 += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p50, NULL, NULL);
                sum_r60 += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p60, NULL, NULL);
                if (p_ref_a >= 4U) sum_ra += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p_ref_a, NULL, NULL);
                if (p_ref_b >= 4U) sum_rb += (uint64_t)qcom_cam_ife780_afd_correlate_q10(sig, v_num, p_ref_b, NULL, NULL);
                s_cols++;
            }
            if (s_cols > 0U) {
                r50 = (uint32_t)(sum_r50 / (uint64_t)s_cols);
                r60 = (uint32_t)(sum_r60 / (uint64_t)s_cols);
                const uint32_t ra = (uint32_t)(sum_ra / (uint64_t)s_cols);
                const uint32_t rb = (uint32_t)(sum_rb / (uint64_t)s_cols);
                rref = (ra >= rb) ? ra : rb;
                valid_cols = s_cols;
                used_static = 1;
            }
        }
    }

    /* 4. SNR + Separation Gate & 3-Frame Confirmation Hysteresis */
    const uint32_t min_energy = used_static ? 28000U : 16384U;
    const uint32_t snr_mult   = 4U;
    const int is_50 = (valid_cols > 0U && r50 >= min_energy &&
                       r50 > rref * snr_mult &&
                       (two_cycles ? (r50 > r60 + (r60 >> 2)) : (r50 > r60 + (r60 >> 5)))) ? 1 : 0;
    const int is_60 = (valid_cols > 0U && r60 >= min_energy &&
                       r60 > rref * snr_mult &&
                       (two_cycles ? (r60 > r50 + (r50 >> 2)) : (r60 > r50 + (r50 >> 5)))) ? 1 : 0;

    if (is_50 && !is_60) {
        if (ctx->confirm_50 < 255U) ctx->confirm_50++;
        ctx->confirm_60    = 0U;
        ctx->confirm_clear = 0U;
        if (ctx->confirm_50 >= 3U) ctx->state = IFE780_AFD_LOCKED_50HZ;
    } else if (is_60 && !is_50) {
        if (ctx->confirm_60 < 255U) ctx->confirm_60++;
        ctx->confirm_50    = 0U;
        ctx->confirm_clear = 0U;
        if (ctx->confirm_60 >= 3U) ctx->state = IFE780_AFD_LOCKED_60HZ;
    } else {
        ctx->confirm_50 = 0U;
        ctx->confirm_60 = 0U;
        if (ctx->has_prev && ctx->confirm_clear < 255U) ctx->confirm_clear++;
        if (ctx->confirm_clear >= 6U) {
            ctx->state = IFE780_AFD_DETECTING;
        }
    }

    /* 5. Save current frame columns for next frame's rolling-band frame-diff */
    for (uint32_t h = 0U; h < h_tot; h++) {
        ctx->prev_col_valid[h]   = cur_valid[h];
        ctx->prev_col_mean_q8[h] = cur_mean_q8[h];
        for (uint32_t v = 0U; v < v_num; v++) {
            ctx->prev_col_q8[h][v] = cur_col_q8[h][v];
        }
    }
    ctx->prev_v_num  = (uint16_t)v_num;
    ctx->prev_h_num  = (uint8_t)h_tot;
    ctx->prev_sof_ns = sof_ns;
    ctx->has_prev    = 1U;

    out_res->state            = ctx->state;
    out_res->ratio_50_q16     = r50;
    out_res->ratio_60_q16     = r60;
    out_res->noise_ref_q16    = rref;
    out_res->valid_cols       = valid_cols;
    out_res->used_static_band = (uint8_t)used_static;
    if (ctx->state == IFE780_AFD_LOCKED_50HZ)      out_res->antiband_mode = QCOM_CAM_ANTIBAND_50HZ;
    else if (ctx->state == IFE780_AFD_LOCKED_60HZ) out_res->antiband_mode = QCOM_CAM_ANTIBAND_60HZ;
    else                                           out_res->antiband_mode = QCOM_CAM_ANTIBAND_OFF;
    return 0;
}
