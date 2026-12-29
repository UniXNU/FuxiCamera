/*
 * QcomCamIpeBps.c - SM8550 Titan 780 IPE 680, ICA411 Cooperative OIS+EIS,
 * BPS 680 Offline Bayer, SFE 780 Inline sHDR, and Unified IPE/BPS Striping.
 *
 * 100% pure-integer freestanding C11 (-mgeneral-regs-only -fno-builtin,
 * 0 B in __TEXT,__const, 0 B in __DATA_CONST,__const via QCOM_CAM_RO_DATA).
 */
#include "QcomCamIpeBps.h"
#include "QcomCamIfe780.h"
#include "QcomCamIpeIqTables.h"
#include "QcomCamIpeIqNodes.h"
#include <string.h>

/* ============================================================================
 * Read-Only Hardware Tables (QCOM_CAM_RO_DATA -> __DATA,__firmware on iOS KERNEL)
 * ============================================================================ */

/* Official 29-entry CAMERA_ICP.elf::ppsDisableTbl @ 0x000e9a00 (rel. IPE0 0x0AC42000). */
static const uint32_t kIpe680PpsDisableOffsets[29] QCOM_CAM_RO_DATA = {
    0x10260U, /* HNR11      */ 0x10460U, /* LENR10     */ 0x10860U, /* BLUR10     */
    0x10A60U, /* CAC23      */ 0x10C60U, /* CHROMA_UP0 */ 0x10E60U, /* UVG10      */
    0x11060U, /* CST12_0    */ 0x11260U, /* HDR10P     */ 0x11460U, /* 2DLUT11    */
    0x11660U, /* CV_CHR_ENH */ 0x11860U, /* CS20       */ 0x11A60U, /* SCE11      */
    0x11C60U, /* ASF35      */ 0x12060U, /* VSE10      */ 0x14060U, /* CHROMA_UP1 */
    0x14260U, /* CHROMA_UP2 */ 0x14460U, /* CST12_1    */ 0x14660U, /* CST12_2    */
    0x14860U, /* MFHDR_GAM0 */ 0x14A60U, /* MFHDR_GAM1 */ 0x14C60U, /* MFHDR_GAM2 */
    0x14E60U, /* GAMMA_GLUT */ 0x15060U, /* GTM13      */ 0x15560U, /* LTM20      */
    0x15760U, /* CC14       */ 0x15960U, /* MFHDR_MAC  */ 0x08C60U, /* UPSCALE_Y  */
    0x08C68U, /* UPSCALE_C  */ 0x08E60U, /* GRA10      */
};

/* Verified CST 1.2 Q10 register sets (bps_ipe_sfe_spec.md §5.7): 3 ch x {c0, c1, add, sub, min, max}. */
typedef struct Cst12Preset {
    uint32_t words[18];
} Cst12Preset;

static const Cst12Preset kCst12Presets[5] QCOM_CAM_RO_DATA = {
    /* 0: BT.601 Full (420f) */
    {{
        0x02590132U, 0x00000075U, (0U   << 22), 0U, (0U  << 22), (1023U << 22),
        0x1EAD1F53U, 0x00000200U, (512U << 22), 0U, (0U  << 22), (1023U << 22),
        0x1E530200U, 0x00001FADU, (512U << 22), 0U, (0U  << 22), (1023U << 22),
    }},
    /* 1: BT.601 Video (420v) */
    {{
        0x02040107U, 0x00000064U, (64U  << 22), 0U, (64U << 22), (940U  << 22),
        0x1ED61F68U, 0x000001C2U, (512U << 22), 0U, (64U << 22), (960U  << 22),
        0x1E8701C2U, 0x00001FB7U, (512U << 22), 0U, (64U << 22), (960U  << 22),
    }},
    /* 2: BT.709 Full (420f — iOS Preview + Display P3) */
    {{
        0x02DC00DAU, 0x0000004AU, (0U   << 22), 0U, (0U  << 22), (1023U << 22),
        0x1E751F8BU, 0x00000200U, (512U << 22), 0U, (0U  << 22), (1023U << 22),
        0x1E2F0200U, 0x00001FD1U, (512U << 22), 0U, (0U  << 22), (1023U << 22),
    }},
    /* 3: BT.709 Video (420v — iOS Video / QcomIris) */
    {{
        0x027500BBU, 0x0000003FU, (64U  << 22), 0U, (64U << 22), (940U  << 22),
        0x1EA51F99U, 0x000001C2U, (512U << 22), 0U, (64U << 22), (960U  << 22),
        0x1E6701C2U, 0x00001FD7U, (512U << 22), 0U, (64U << 22), (960U  << 22),
    }},
    /* 4: BT.2020-NCL Video (P010 / HDR10 / HLG) */
    {{
        0x025200E6U, 0x00000034U, (64U  << 22), 0U, (64U << 22), (940U  << 22),
        0x1EBC1F83U, 0x000001C2U, (512U << 22), 0U, (64U << 22), (960U  << 22),
        0x1E6301C2U, 0x00001FDBU, (512U << 22), 0U, (64U << 22), (960U  << 22),
    }},
};

/* Official Xiaomi 13 ASF35 SharpnessCompensateRatio (%) per QcomCamSensorId [Wide, Front, Ultra, Tele]. */
static const uint16_t kFuxiAsfCompPct[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    QCOM_CAM_FUXI_ASF_RATIO_WIDE_PCT,  /* 0: IMX800 Wide  -> 45% (0.45x override!) */
    QCOM_CAM_FUXI_ASF_RATIO_FRONT_PCT, /* 1: OV32C Front  -> 100% */
    QCOM_CAM_FUXI_ASF_RATIO_ULTRA_PCT, /* 2: OV13B10 Ultra-> 45% (0.45x override!) */
    QCOM_CAM_FUXI_ASF_RATIO_TELE_PCT,  /* 3: S5K3K1 Tele  -> 100% */
};

/* Gain-adaptive baseline Chromatix V3.5.1 ANR14 & TF22 profiles per sensor (bps_ipe_sfe_spec.md §5.8). */
typedef struct SensorNrProfile {
    uint16_t anr_y_thr_base;
    uint16_t anr_c_thr_base;
    uint16_t anr_y_bil_base;
    uint16_t anr_c_bil_base;
    uint16_t tf_blend_y_max_lo;
    uint16_t tf_blend_y_max_hi;
    uint16_t tf_blend_y_min_lo;
    uint16_t tf_blend_y_min_hi;
} SensorNrProfile;

static const SensorNrProfile kFuxiNrProfiles[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    /* Wide IMX800 */   { 12U, 20U, 8U,  12U, 100U, 100U, 30U, 30U },
    /* Front OV32C */   { 16U, 24U, 10U, 16U,  23U, 148U, 10U, 86U },
    /* Ultra OV13B10 */ { 18U, 28U, 12U, 18U, 100U, 100U, 30U, 30U },
    /* Tele S5K3K1 */   { 16U, 26U, 10U, 16U, 100U, 100U, 30U, 30U },
};

/* Static RO tables in QCOM_CAM_RO_DATA (__DATA,__firmware) to keep __TEXT,__const at 0 B. */
static const uint32_t kBpsDmCfg[2] QCOM_CAM_RO_DATA = { 102U, (128U << 16) | 128U };
static const uint32_t kBpsDsDiv[3] QCOM_CAM_RO_DATA = { 4U, 16U, 64U };
static const uint32_t kSfeRmBases[3] QCOM_CAM_RO_DATA = {
    QCOM_CAM_SFE_BUS_RM0, QCOM_CAM_SFE_BUS_RM1, QCOM_CAM_SFE_BUS_RM2,
};
static const uint32_t kSfeRsBases[3] QCOM_CAM_RO_DATA = {
    QCOM_CAM_SFE_RS0_BASE, QCOM_CAM_SFE_RS2_BASE, QCOM_CAM_SFE_RS1_BASE,
};
static const uint32_t kIpePassDivs[4] QCOM_CAM_RO_DATA = { 1U, 4U, 16U, 64U };
/* Official Xiaomi 13 Titan 780 3-pass coarse-to-fine order (R23/R26/R27 4/4 cameras): DS16 -> DS4 -> FULL. */
static const uint32_t kIpePassDivs3[3] QCOM_CAM_RO_DATA = { 16U, 4U, 1U };

/* ============================================================================
 * Freestanding Memory & Fixed-Point Math Helpers
 * ============================================================================ */

static void ipe_memzero(void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0U; i < n; i++) p[i] = 0U;
}

static inline int32_t ipe_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline uint32_t ipe_clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int32_t ipe_rshift_round(int64_t v, uint32_t shift)
{
    if (shift == 0U) return (int32_t)v;
    const int64_t half = 1LL << (shift - 1U);
    if (v >= 0) return (int32_t)((v + half) >> shift);
    return (int32_t)(-(((-v) + half) >> shift));
}

/* Pure-integer 64-bit floor sqrt for Q30 quaternion renormalization (exact bit-by-bit). */
static uint64_t ipe_isqrt64(uint64_t x)
{
    if (x == 0ULL) return 0ULL;
    uint64_t bit = 1ULL << 62;
    while (bit > x) bit >>= 2;
    uint64_t res = 0ULL;
    while (bit != 0ULL) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* ============================================================================
 * 1. Pure-Integer Q30 Quaternion & Cooperative OIS+EIS Engine
 * ============================================================================ */

static QcomCamQuatQ30 quat_identity(void)
{
    QcomCamQuatQ30 q;
    q.w = (int32_t)(1U << 30);
    q.x = 0;
    q.y = 0;
    q.z = 0;
    return q;
}

static QcomCamQuatQ30 quat_conj(QcomCamQuatQ30 q)
{
    QcomCamQuatQ30 r;
    r.w =  q.w;
    r.x = -q.x;
    r.y = -q.y;
    r.z = -q.z;
    return r;
}

static QcomCamQuatQ30 quat_normalize(QcomCamQuatQ30 q)
{
    const uint64_t norm2 = (uint64_t)((int64_t)q.w * q.w + (int64_t)q.x * q.x +
                                      (int64_t)q.y * q.y + (int64_t)q.z * q.z);
    if (norm2 == 0ULL) return quat_identity();
    const uint64_t norm = ipe_isqrt64(norm2);
    if (norm == 0ULL) return quat_identity();
    QcomCamQuatQ30 out;
    const int64_t scale = (int64_t)(1ULL << 30);
    out.w = (int32_t)(((int64_t)q.w * scale) / (int64_t)norm);
    out.x = (int32_t)(((int64_t)q.x * scale) / (int64_t)norm);
    out.y = (int32_t)(((int64_t)q.y * scale) / (int64_t)norm);
    out.z = (int32_t)(((int64_t)q.z * scale) / (int64_t)norm);
    return out;
}

static QcomCamQuatQ30 quat_mul(QcomCamQuatQ30 a, QcomCamQuatQ30 b)
{
    QcomCamQuatQ30 r;
    const int64_t rw = (int64_t)a.w * b.w - (int64_t)a.x * b.x - (int64_t)a.y * b.y - (int64_t)a.z * b.z;
    const int64_t rx = (int64_t)a.w * b.x + (int64_t)a.x * b.w + (int64_t)a.y * b.z - (int64_t)a.z * b.y;
    const int64_t ry = (int64_t)a.w * b.y - (int64_t)a.x * b.z + (int64_t)a.y * b.w + (int64_t)a.z * b.x;
    const int64_t rz = (int64_t)a.w * b.z + (int64_t)a.x * b.y - (int64_t)a.y * b.x + (int64_t)a.z * b.w;
    r.w = ipe_rshift_round(rw, 30U);
    r.x = ipe_rshift_round(rx, 30U);
    r.y = ipe_rshift_round(ry, 30U);
    r.z = ipe_rshift_round(rz, 30U);
    return r;
}

static QcomCamQuatQ30 quat_nlerp(QcomCamQuatQ30 a, QcomCamQuatQ30 b, uint32_t t_q16)
{
    if (t_q16 > 65536U) t_q16 = 65536U;
    /* Shortest hemisphere check */
    const int64_t dot = (int64_t)a.w * b.w + (int64_t)a.x * b.x +
                        (int64_t)a.y * b.y + (int64_t)a.z * b.z;
    if (dot < 0) {
        b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z;
    }
    const int64_t t   = (int64_t)t_q16;
    const int64_t omt = 65536LL - t;
    QcomCamQuatQ30 r;
    r.w = ipe_rshift_round(omt * a.w + t * b.w, 16U);
    r.x = ipe_rshift_round(omt * a.x + t * b.x, 16U);
    r.y = ipe_rshift_round(omt * a.y + t * b.y, 16U);
    r.z = ipe_rshift_round(omt * a.z + t * b.z, 16U);
    return quat_normalize(r);
}

/* Build incremental delta quaternion from small rotation vector dtheta in Q24 radians. */
static QcomCamQuatQ30 quat_from_dtheta_q24(int32_t dx_q24, int32_t dy_q24, int32_t dz_q24)
{
    /* dq = (1 - |dtheta|^2 / 8, dtheta / 2) in Q30 */
    const int64_t sq_q48 = (int64_t)dx_q24 * dx_q24 + (int64_t)dy_q24 * dy_q24 + (int64_t)dz_q24 * dz_q24;
    const int64_t w_corr = sq_q48 >> 21; /* (Q48 >> 18 = Q30) / 8 = >> 21 */
    QcomCamQuatQ30 dq;
    dq.w = (int32_t)((1LL << 30) - w_corr);
    dq.x = (int32_t)((int64_t)dx_q24 * 32LL); /* Q24 / 2 * 2^6 = * 32 -> Q30 */
    dq.y = (int32_t)((int64_t)dy_q24 * 32LL);
    dq.z = (int32_t)((int64_t)dz_q24 * 32LL);
    return quat_normalize(dq);
}

/* Convert unit Q30 quaternion to 3x3 rotation matrix R in Q15 (32768 = 1.0). */
static void quat_to_rot_q15(QcomCamQuatQ30 q, int32_t r_q15[9])
{
    const int64_t w = q.w, x = q.x, y = q.y, z = q.z;
    /* Products of Q30*Q30 = Q60 -> shift right by 45 to get Q15 (with factor 2 -> >> 44). */
    const int32_t xx = ipe_rshift_round(x * x, 44U);
    const int32_t yy = ipe_rshift_round(y * y, 44U);
    const int32_t zz = ipe_rshift_round(z * z, 44U);
    const int32_t xy = ipe_rshift_round(x * y, 44U);
    const int32_t xz = ipe_rshift_round(x * z, 44U);
    const int32_t yz = ipe_rshift_round(y * z, 44U);
    const int32_t wx = ipe_rshift_round(w * x, 44U);
    const int32_t wy = ipe_rshift_round(w * y, 44U);
    const int32_t wz = ipe_rshift_round(w * z, 44U);

    r_q15[0] = 32768 - (yy + zz);
    r_q15[1] = xy - wz;
    r_q15[2] = xz + wy;
    r_q15[3] = xy + wz;
    r_q15[4] = 32768 - (xx + zz);
    r_q15[5] = yz - wx;
    r_q15[6] = xz - wy;
    r_q15[7] = yz + wx;
    r_q15[8] = 32768 - (xx + yy);
}

/* Device ENU angular velocity -> Camera sensor frame (afd_eis_fd_spec.md §2.2.D). */
static void gyro_enu_to_cam(uint16_t roll_deg, int32_t gx, int32_t gy, int32_t gz,
                            int32_t *cx, int32_t *cy, int32_t *cz)
{
    if (roll_deg == 90U) {
        /* Rear 90 deg: (sensor +u = -Y_dev, +v = -X_dev, +w = -Z_dev) */
        *cx = -gy;
        *cy = -gx;
        *cz = -gz;
    } else if (roll_deg == 270U) {
        /* Front 270 deg (+w = +Z_dev) */
        *cx = -gy;
        *cy =  gx;
        *cz =  gz;
    } else {
        *cx = gx;
        *cy = gy;
        *cz = gz;
    }
}

/* Same rotation with its axis expressed in the device frame: the inverse of gyro_enu_to_cam. */
QcomCamQuatQ30 qcom_cam_eis_quat_to_device(uint16_t mount_roll_deg, QcomCamQuatQ30 q)
{
    QcomCamQuatQ30 d = q;
    if (mount_roll_deg == 90U) {
        d.x = -q.y;
        d.y = -q.x;
        d.z = -q.z;
    } else if (mount_roll_deg == 270U) {
        d.x =  q.y;
        d.y = -q.x;
        d.z =  q.z;
    }
    return d;
}

uint32_t qcom_cam_ica411_pack_fp18_6(int32_t value_q16)
{
    /* Qualcomm ICA411 FP18.6: word = (mantissa_s18 & 0x3FFFF) | ((exp_s6 & 0x3F) << 18),
     * value = mantissa_s18 * 2^exp_s6. Input is Q16 (value_q16 * 2^-16). */
    if (value_q16 == 0) return 0U;
    int64_t mant = (int64_t)value_q16;
    int32_t exp  = -16;
    while (mant > 131071LL || mant < -131072LL) {
        mant >>= 1;
        exp++;
    }
    while (exp > -32 && mant != 0 && (mant * 2LL) <= 131071LL && (mant * 2LL) >= -131072LL) {
        mant *= 2LL;
        exp--;
    }
    exp = ipe_clamp_i32(exp, -32, 31);
    return ((uint32_t)((int32_t)mant) & 0x3FFFFU) | (((uint32_t)exp & 0x3FU) << 18);
}

void qcom_cam_ica411_identity_pose(QcomCamIcaRowPose *pose)
{
    if (!pose) return;
    ipe_memzero(pose, sizeof(*pose));
    pose->r_q15[0] = 32768;
    pose->r_q15[4] = 32768;
    pose->r_q15[8] = 32768;
}

void qcom_cam_eis_init(QcomCamEisState *eis, QcomCamSensorId sensor_id,
                       uint32_t smooth_alpha_q16, uint64_t ois_disable_exp_ns)
{
    if (!eis) return;
    ipe_memzero(eis, sizeof(*eis));
    eis->sensor_id          = sensor_id;
    eis->initialized        = 1U;
    eis->ois_coop_enabled   = (uint8_t)(qcom_cam_sensor_has_ois(sensor_id) ? 1U : 0U);
    eis->smooth_alpha_q16   = (smooth_alpha_q16 == 0U || smooth_alpha_q16 > 65536U)
                                  ? 6554U /* ~0.10 default */
                                  : smooth_alpha_q16;
    eis->ois_disable_exp_ns = (ois_disable_exp_ns == 0ULL) ? 66000000ULL : ois_disable_exp_ns;
    eis->q_curr             = quat_identity();
    eis->q_smooth           = quat_identity();
}

void qcom_cam_eis_compute_query_windows(QcomCamSensorId sensor_id,
                                        uint64_t sof_ns, uint64_t exposure_ns,
                                        uint64_t readout_ns, uint64_t frame_period_ns,
                                        QcomCamEisQueryWindow *out_win)
{
    if (!out_win) return;
    const QcomCamOisEisParams *p = qcom_cam_ois_eis_params(sensor_id);
    const int64_t gyro_off_ns = p ? (int64_t)p->gyro_sof_offset_ns : 0LL;
    const int64_t ois_off_ns  = p ? (int64_t)p->ois_sof_offset_ns  : 0LL;

    /* Exact com.qti.eisv3.so (0x5d620..0x5d8b8) window padding constants in ns:
     * gyro_pad = 2,625,000 ns (1.05 / 400 Hz), ois_pad = 2,059,000 ns (1.05 / 509.89 Hz). */
    const uint64_t gyro_pad_ns = 2625000ULL;
    const uint64_t ois_pad_ns  = 2059000ULL;
    const uint64_t frame_pad   = frame_period_ns / 10ULL;

    const int64_t half_exp     = (int64_t)(exposure_ns >> 1);
    const int64_t g_shift      = gyro_off_ns - half_exp;
    const int64_t g_start_s    = (int64_t)sof_ns + ((g_shift < 0) ? g_shift : 0LL)
                                 - (int64_t)frame_pad - (int64_t)(2ULL * gyro_pad_ns);
    const int64_t ro_pad       = (int64_t)((readout_ns * 105ULL) / 100ULL);
    const int64_t g_end_s      = (int64_t)sof_ns + ((g_shift > 0) ? g_shift : 0LL)
                                 + ro_pad + (int64_t)gyro_pad_ns;

    out_win->gyro_start_ns = (g_start_s > 0) ? (uint64_t)g_start_s : 0ULL;
    out_win->gyro_end_ns   = (g_end_s > g_start_s + (int64_t)(2ULL * gyro_pad_ns))
                                 ? (uint64_t)g_end_s
                                 : (out_win->gyro_start_ns + 2ULL * gyro_pad_ns);

    const int64_t o_shift   = ois_off_ns - half_exp;
    const int64_t o_anc_s   = (int64_t)sof_ns + ((o_shift < 0) ? o_shift : 0LL)
                              - (int64_t)frame_pad - (int64_t)(2ULL * ois_pad_ns);
    const uint64_t o_anc    = (o_anc_s > 0) ? (uint64_t)o_anc_s : 0ULL;
    const uint64_t o_from_g = (out_win->gyro_start_ns > 2ULL * ois_pad_ns)
                                  ? (out_win->gyro_start_ns - 2ULL * ois_pad_ns)
                                  : 0ULL;
    out_win->ois_start_ns   = (o_anc < o_from_g) ? o_anc : o_from_g;
    /* 7 * ois_pad (~14.4 ms) lookahead for CCI Hall FIFO burst latency (eisv3 0x5d890). */
    out_win->ois_end_ns     = out_win->gyro_end_ns + 7ULL * ois_pad_ns;
}

static void eis_interp_ois_hall(const QcomCamOisHallSample *samples, uint32_t count,
                                uint64_t t_ns, int32_t *out_hx_q8, int32_t *out_hy_q8)
{
    *out_hx_q8 = 0;
    *out_hy_q8 = 0;
    if (!samples || count == 0U) return;
    if (count == 1U || t_ns <= samples[0].timestamp_ns) {
        *out_hx_q8 = (int32_t)samples[0].hall_x * 256;
        *out_hy_q8 = (int32_t)samples[0].hall_y * 256;
        return;
    }
    if (t_ns >= samples[count - 1U].timestamp_ns) {
        *out_hx_q8 = (int32_t)samples[count - 1U].hall_x * 256;
        *out_hy_q8 = (int32_t)samples[count - 1U].hall_y * 256;
        return;
    }
    for (uint32_t i = 0U; i + 1U < count; i++) {
        const uint64_t t0 = samples[i].timestamp_ns;
        const uint64_t t1 = samples[i + 1U].timestamp_ns;
        if (t_ns >= t0 && t_ns <= t1) {
            if (t1 <= t0) {
                *out_hx_q8 = (int32_t)samples[i].hall_x * 256;
                *out_hy_q8 = (int32_t)samples[i].hall_y * 256;
                return;
            }
            const int64_t frac_q8 = (int64_t)(((t_ns - t0) << 8) / (t1 - t0));
            const int64_t dx = (int64_t)samples[i + 1U].hall_x - (int64_t)samples[i].hall_x;
            const int64_t dy = (int64_t)samples[i + 1U].hall_y - (int64_t)samples[i].hall_y;
            *out_hx_q8 = (int32_t)((int64_t)samples[i].hall_x * 256LL + dx * frac_q8);
            *out_hy_q8 = (int32_t)((int64_t)samples[i].hall_y * 256LL + dy * frac_q8);
            return;
        }
    }
}

static uint32_t quat_vec_norm_q30(QcomCamQuatQ30 q)
{
    return (uint32_t)ipe_isqrt64((uint64_t)((int64_t)q.x * q.x + (int64_t)q.y * q.y + (int64_t)q.z * q.z));
}

void qcom_cam_eis_feed_gyro(QcomCamEisState *eis, uint16_t mount_roll_deg,
                            const QcomCamGyroSample *samples, uint32_t count)
{
    if (!eis || !samples) return;
    for (uint32_t i = 0U; i < count; i++) {
        const uint64_t t_ns = qcom_cam_csid_qtimer_to_ns(samples[i].timestamp_qtimer);
        if (t_ns <= eis->last_gyro_ts_ns) continue; /* Windows of neighbouring frames overlap */
        int32_t w[3];
        gyro_enu_to_cam(mount_roll_deg, samples[i].gx_q16, samples[i].gy_q16, samples[i].gz_q16,
                        &w[0], &w[1], &w[2]);
        if (eis->last_gyro_ts_ns != 0ULL) {
            /* Trapezoidal rate over the interval: dtheta_q24 = mean_w_q16 * dt_ns * 2^8 / 1e9 */
            const int64_t dt_ns = (int64_t)(t_ns - eis->last_gyro_ts_ns);
            int32_t d[3];
            for (uint32_t k = 0U; k < 3U; k++) {
                d[k] = (int32_t)(((((int64_t)eis->last_w_q16[k] + (int64_t)w[k]) >> 1) * dt_ns * 256LL) / 1000000000LL);
            }
            eis->q_curr = quat_normalize(quat_mul(eis->q_curr, quat_from_dtheta_q24(d[0], d[1], d[2])));
        }
        for (uint32_t k = 0U; k < 3U; k++) eis->last_w_q16[k] = w[k];
        eis->last_gyro_ts_ns = t_ns;

        if (eis->hist_cnt == QCOM_CAM_EIS_HIST) {
            for (uint32_t k = 1U; k < QCOM_CAM_EIS_HIST; k++) {
                eis->hist_ts[k - 1U] = eis->hist_ts[k];
                eis->hist_q[k - 1U]  = eis->hist_q[k];
                for (uint32_t a = 0U; a < 3U; a++) eis->hist_w_q16[k - 1U][a] = eis->hist_w_q16[k][a];
            }
            eis->hist_cnt--;
        }
        eis->hist_ts[eis->hist_cnt] = t_ns;
        eis->hist_q[eis->hist_cnt]  = eis->q_curr;
        eis->hist_w_q16[eis->hist_cnt][0] = samples[i].gx_q16;
        eis->hist_w_q16[eis->hist_cnt][1] = samples[i].gy_q16;
        eis->hist_w_q16[eis->hist_cnt][2] = samples[i].gz_q16;
        eis->hist_cnt++;
    }
}

QcomCamQuatQ30 qcom_cam_eis_orientation_at(const QcomCamEisState *eis, uint64_t t_ns)
{
    if (!eis || eis->hist_cnt == 0U) return eis ? eis->q_curr : quat_identity();
    if (t_ns <= eis->hist_ts[0]) return eis->hist_q[0];
    for (uint32_t i = 0U; i + 1U < eis->hist_cnt; i++) {
        if (t_ns <= eis->hist_ts[i + 1U]) {
            const uint64_t span = eis->hist_ts[i + 1U] - eis->hist_ts[i];
            const uint32_t frac = (uint32_t)(((t_ns - eis->hist_ts[i]) << 16) / span);
            return quat_nlerp(eis->hist_q[i], eis->hist_q[i + 1U], frac);
        }
    }
    return eis->hist_q[eis->hist_cnt - 1U];
}

/* OIS Hall counts (Q8) -> image shift in virtual px, S13.4. hall_scale gives px of the reference frame,
 * in which the focal length is ref_focal_len_px. */
static int32_t eis_hall_to_vpx_q4(int32_t hall_q8, int32_t scale_q16, uint32_t f_vpx_q16, uint32_t ref_f_px)
{
    const int64_t shift_ref_q16 = ((int64_t)hall_q8 * (int64_t)scale_q16) >> 8;
    return (int32_t)(((shift_ref_q16 * (int64_t)(f_vpx_q16 >> 12)) / (int64_t)ref_f_px) >> 16);
}

int qcom_cam_eis_solve_row_poses(QcomCamEisState *eis,
                                 const QcomCamIcaWarpCfg *warp_cfg,
                                 const QcomCamEisFrameInput *frame_in,
                                 QcomCamIcaRowPose *out_poses, uint32_t num_rows)
{
    if (!eis || !warp_cfg || !frame_in || !out_poses || num_rows == 0U || num_rows > 67U) {
        return -1;
    }
    qcom_cam_eis_feed_gyro(eis, frame_in->mount_roll_deg, frame_in->gyro_samples, frame_in->gyro_count);

    const uint64_t sof_ns = qcom_cam_csid_qtimer_to_ns(frame_in->sof_qtimer_ticks);
    const QcomCamOisEisParams *ois_p = qcom_cam_ois_eis_params(eis->sensor_id);
    const int64_t gyro_sof_off = (int64_t)qcom_cam_gyro_sof_offset_ns(eis->sensor_id);
    const int64_t ois_sof_off  = ois_p ? (int64_t)ois_p->ois_sof_offset_ns  : 0LL;
    const uint32_t fx_q16 = (warp_cfg->f_vpx_q16 != 0U) ? warp_cfg->f_vpx_q16 : (4096U << 16);
    const uint32_t fy_q16 = (warp_cfg->fy_vpx_q16 != 0U) ? warp_cfg->fy_vpx_q16 : fx_q16;

    const int ois_active = (eis->ois_coop_enabled && ois_p != NULL &&
                            frame_in->ois_samples != NULL && frame_in->ois_count > 0U &&
                            frame_in->exposure_ns <= eis->ois_disable_exp_ns) ? 1 : 0;

    /* Mid-exposure time of a sensor line, in the sensor clock */
    const int64_t t_line0 = (int64_t)sof_ns - (int64_t)(frame_in->exposure_ns >> 1);
    const int64_t t_mid   = t_line0 + (int64_t)((uint64_t)(warp_cfg->in_h >> 1) * (uint64_t)frame_in->line_time_ns);

    /* Virtual camera: low-pass of the measured orientation at the frame center. */
    const QcomCamQuatQ30 q_center = qcom_cam_eis_orientation_at(eis, (uint64_t)(t_mid + gyro_sof_off));
    if (eis->smooth_alpha_q16 > 0U) {
        eis->q_smooth = quat_nlerp(eis->q_smooth, q_center, eis->smooth_alpha_q16);
    }

    int32_t mid_du = 0, mid_dv = 0;
    if (ois_active) {
        int32_t hx_q8 = 0, hy_q8 = 0;
        eis_interp_ois_hall(frame_in->ois_samples, frame_in->ois_count, (uint64_t)(t_mid + ois_sof_off), &hx_q8, &hy_q8);
        mid_du = eis_hall_to_vpx_q4(hx_q8, ois_p->hall_x_scale_q16, fx_q16, ois_p->ref_focal_len_px);
        mid_dv = eis_hall_to_vpx_q4(hy_q8, ois_p->hall_y_scale_q16, fy_q16, ois_p->ref_focal_len_px);
    }

    /* The correction may not move the output window past the input frame. The crop leaves
     * (1 - scale) / 2 of each dimension per side; beyond that the virtual camera follows. */
    const uint32_t scale_q16 = (warp_cfg->eis_scale_q16 == 0U) ? 65536U : warp_cfg->eis_scale_q16;
    if (scale_q16 < 65536U) {
        const int64_t mx_q4 = (((int64_t)(65536U - scale_q16) * 4096LL) >> 12) - (int64_t)((mid_du < 0) ? -mid_du : mid_du);
        const int64_t my_q4 = (((int64_t)(65536U - scale_q16) * 3072LL) >> 12) - (int64_t)((mid_dv < 0) ? -mid_dv : mid_dv);
        const uint32_t fx = ((fx_q16 >> 16) > 4096U) ? (fx_q16 >> 16) : 4096U;
        const uint32_t fy = ((fy_q16 >> 16) > 4096U) ? (fy_q16 >> 16) : 4096U;
        const int64_t lx = (mx_q4 > 0) ? ((mx_q4 << 25) / (int64_t)fx) : 0LL; /* sin(theta / 2) in Q30 */
        const int64_t ly = (my_q4 > 0) ? ((my_q4 << 25) / (int64_t)fy) : 0LL;
        const uint32_t lim = (uint32_t)((lx < ly) ? lx : ly);
        const QcomCamQuatQ30 q_c = quat_normalize(quat_mul(quat_conj(q_center), eis->q_smooth));
        const uint32_t mag = quat_vec_norm_q30(q_c);
        if (mag > lim) {
            const uint32_t t_q16 = (uint32_t)(((uint64_t)lim << 16) / (uint64_t)mag);
            eis->q_smooth = quat_normalize(quat_mul(q_center, quat_nlerp(quat_identity(), q_c, t_q16)));
        }
    }

    for (uint32_t r = 0U; r < num_rows; r++) {
        const uint32_t sensor_y = (num_rows > 1U)
                                      ? ((r * (uint32_t)(warp_cfg->in_h - 1U)) / (num_rows - 1U))
                                      : 0U;
        const int64_t t_row = t_line0 + (int64_t)((uint64_t)sensor_y * (uint64_t)frame_in->line_time_ns);

        /* Output ray -> world by the virtual camera -> ray of the real camera at this line. */
        const QcomCamQuatQ30 q_row = qcom_cam_eis_orientation_at(eis, (uint64_t)(t_row + gyro_sof_off));
        quat_to_rot_q15(quat_normalize(quat_mul(quat_conj(q_row), eis->q_smooth)), out_poses[r].r_q15);

        out_poses[r].ois_du_vpx_q4 = 0;
        out_poses[r].ois_dv_vpx_q4 = 0;
        if (ois_active) {
            int32_t hx_q8 = 0, hy_q8 = 0;
            eis_interp_ois_hall(frame_in->ois_samples, frame_in->ois_count, (uint64_t)(t_row + ois_sof_off), &hx_q8, &hy_q8);
            out_poses[r].ois_du_vpx_q4 = eis_hall_to_vpx_q4(hx_q8, ois_p->hall_x_scale_q16, fx_q16, ois_p->ref_focal_len_px);
            out_poses[r].ois_dv_vpx_q4 = eis_hall_to_vpx_q4(hy_q8, ois_p->hall_y_scale_q16, fy_q16, ois_p->ref_focal_len_px);
        }
    }
    return 0;
}

static int pose_is_identity(const QcomCamIcaRowPose *p)
{
    return (p->r_q15[0] == 32768 && p->r_q15[1] == 0 && p->r_q15[2] == 0 &&
            p->r_q15[3] == 0     && p->r_q15[4] == 32768 && p->r_q15[5] == 0 &&
            p->r_q15[6] == 0     && p->r_q15[7] == 0 && p->r_q15[8] == 32768) ? 1 : 0;
}

int qcom_cam_ica411_build_grid(const QcomCamIcaWarpCfg *cfg,
                               const QcomCamIcaRowPose *row_poses, uint32_t num_poses,
                               uint64_t *dmi_even, uint32_t max_even,
                               uint64_t *dmi_odd, uint32_t max_odd,
                               uint32_t *out_even_cnt, uint32_t *out_odd_cnt)
{
    if (!cfg || !dmi_even || !dmi_odd) return -1;

    uint32_t grid_w = 0U, grid_h = 0U;
    int32_t  cx = 0, cy = 0, step = 0;
    uint32_t req_even = 0U, req_odd = 0U;

    if (cfg->grid_geometry == QCOM_CAM_ICA_GRID_GEOM_35X27) {
        grid_w   = QCOM_CAM_ICA_GRID_35X27_W;
        grid_h   = QCOM_CAM_ICA_GRID_35X27_H;
        cx       = 17;
        cy       = 13;
        step     = 256;
        req_even = QCOM_CAM_ICA_GRID_35X27_EVEN_PTS;
        req_odd  = QCOM_CAM_ICA_GRID_35X27_ODD_PTS;
    } else if (cfg->grid_geometry == QCOM_CAM_ICA_GRID_GEOM_67X51) {
        grid_w   = QCOM_CAM_ICA_GRID_67X51_W;
        grid_h   = QCOM_CAM_ICA_GRID_67X51_H;
        cx       = 33;
        cy       = 25;
        step     = 128;
        req_even = QCOM_CAM_ICA_GRID_67X51_EVEN_PTS;
        req_odd  = QCOM_CAM_ICA_GRID_67X51_ODD_PTS;
    } else {
        return -1;
    }

    if (max_even < req_even || max_odd < req_odd) return -2;

    QcomCamIcaRowPose id_pose;
    qcom_cam_ica411_identity_pose(&id_pose);
    const int has_ldc = (cfg->ldc_k1_q20 != 0 || cfg->ldc_k2_q20 != 0 ||
                         cfg->ldc_p1_q20 != 0 || cfg->ldc_p2_q20 != 0) ? 1 : 0;
    const uint32_t scale_q16 = (cfg->eis_scale_q16 == 0U) ? 65536U : cfg->eis_scale_q16;
    const uint32_t crop_x    = (cfg->crop_x_q16 == 0U) ? 65536U : cfg->crop_x_q16;
    const uint32_t crop_y    = (cfg->crop_y_q16 == 0U) ? 65536U : cfg->crop_y_q16;
    const uint32_t scale_x   = (uint32_t)(((uint64_t)scale_q16 * crop_x) >> 16);
    const uint32_t scale_y   = (uint32_t)(((uint64_t)scale_q16 * crop_y) >> 16);
    const uint32_t f_vpx_q16 = (cfg->f_vpx_q16 == 0U) ? (4096U << 16) : cfg->f_vpx_q16;
    const uint32_t inv_f_q24 = (cfg->inv_f_vpx_q24 == 0U)
                                   ? (uint32_t)((1ULL << 40) / (uint64_t)f_vpx_q16)
                                   : cfg->inv_f_vpx_q24;
    const uint32_t fy_vpx_q16 = (cfg->fy_vpx_q16 != 0U) ? cfg->fy_vpx_q16 : f_vpx_q16;
    const uint32_t inv_fy_q24 = (cfg->fy_vpx_q16 != 0U)
                                    ? (uint32_t)((1ULL << 40) / (uint64_t)fy_vpx_q16)
                                    : inv_f_q24;
    const int scanline_is_x = (cfg->roll_deg == 90U || cfg->roll_deg == 270U) ? 1 : 0;

    uint32_t idx = 0U;
    for (uint32_t gy = 0U; gy < grid_h; gy++) {
        const int32_t vy_out = ((int32_t)gy - cy) * step;

        for (uint32_t gx = 0U; gx < grid_w; gx++) {
            const int32_t vx_out = ((int32_t)gx - cx) * step;

            /* Select per-scanline rolling-shutter pose (along gx for 90/270 deg portrait, gy for landscape). */
            const QcomCamIcaRowPose *pose = &id_pose;
            if (row_poses && num_poses > 0U) {
                uint32_t p_idx;
                if (scanline_is_x) {
                    p_idx = (grid_w > 1U) ? ((gx * (num_poses - 1U)) / (grid_w - 1U)) : 0U;
                    if (cfg->roll_deg == 90U) p_idx = (num_poses - 1U) - p_idx;
                } else {
                    p_idx = (grid_h > 1U) ? ((gy * (num_poses - 1U)) / (grid_h - 1U)) : 0U;
                }
                if (p_idx >= num_poses) p_idx = num_poses - 1U;
                pose = &row_poses[p_idx];
            }

            /* Step 1: EIS crop margin scale + Front H-mirror + 90/180/270 sensor mounting roll */
            int32_t ux = (scale_x == 65536U)
                             ? vx_out
                             : ipe_rshift_round((int64_t)vx_out * (int64_t)scale_x, 16U);
            int32_t uy = (scale_y == 65536U)
                             ? vy_out
                             : ipe_rshift_round((int64_t)vy_out * (int64_t)scale_y, 16U);
            if (cfg->h_mirror) ux = -ux;

            int32_t sx, sy;
            if (cfg->roll_deg == 90U) {
                sx = (uy * 4) / 3;
                sy = -(ux * 3) / 4;
            } else if (cfg->roll_deg == 270U) {
                sx = -(uy * 4) / 3;
                sy = (ux * 3) / 4;
            } else if (cfg->roll_deg == 180U) {
                sx = -ux;
                sy = -uy;
            } else {
                sx = ux;
                sy = uy;
            }

            int32_t vx_q4, vy_q4;
            if (!has_ldc && pose_is_identity(pose)) {
                /* Exact integer identity / rotation / mirror + OIS subtraction (0 LSB drift). */
                vx_q4 = (sx * 16) + pose->ois_du_vpx_q4;
                vy_q4 = (sy * 16) + pose->ois_dv_vpx_q4;
            } else {
                const int32_t *R = pose->r_q15;

                /* Step 2: Back-project to normalized ray (xn, yn, 1) in Q16 */
                const int32_t xn_q16 = ipe_rshift_round((int64_t)sx * (int64_t)inv_f_q24, 8U);
                const int32_t yn_q16 = ipe_rshift_round((int64_t)sy * (int64_t)inv_fy_q24, 8U);

                /* Step 3: 3D Rolling-Shutter Homography: p' = R_corr * (xn, yn, 1)^T */
                const int64_t rx = ((int64_t)R[0] * xn_q16 + (int64_t)R[1] * yn_q16 + ((int64_t)R[2] * 65536LL)) >> 15;
                const int64_t ry = ((int64_t)R[3] * xn_q16 + (int64_t)R[4] * yn_q16 + ((int64_t)R[5] * 65536LL)) >> 15;
                int64_t       rz = ((int64_t)R[6] * xn_q16 + (int64_t)R[7] * yn_q16 + ((int64_t)R[8] * 65536LL)) >> 15;
                if (rz < 16384LL) rz = 16384LL;

                const int32_t px_q16 = (int32_t)((rx * 65536LL) / rz);
                const int32_t py_q16 = (int32_t)((ry * 65536LL) / rz);

                /* Step 4: Brown-Conrady Optical LDC (radial k1, k2 + tangential p1, p2) */
                int32_t dx_q16 = px_q16;
                int32_t dy_q16 = py_q16;
                if (has_ldc) {
                    const int64_t x2_q16  = ((int64_t)px_q16 * px_q16) >> 16;
                    const int64_t y2_q16  = ((int64_t)py_q16 * py_q16) >> 16;
                    const int64_t r2_q16  = x2_q16 + y2_q16;
                    const int64_t r4_q16  = (r2_q16 * r2_q16) >> 16;
                    const int64_t rad_q20 = (1LL << 20)
                                          + (((int64_t)cfg->ldc_k1_q20 * r2_q16) >> 16)
                                          + (((int64_t)cfg->ldc_k2_q20 * r4_q16) >> 16);
                    const int64_t xy2_q16 = ((int64_t)px_q16 * py_q16) >> 15;
                    dx_q16 = (int32_t)((((int64_t)px_q16 * rad_q20) >> 20)
                                     + (((int64_t)cfg->ldc_p1_q20 * xy2_q16
                                       + (int64_t)cfg->ldc_p2_q20 * (r2_q16 + 2LL * x2_q16)) >> 20));
                    dy_q16 = (int32_t)((((int64_t)py_q16 * rad_q20) >> 20)
                                     + (((int64_t)cfg->ldc_p2_q20 * xy2_q16
                                       + (int64_t)cfg->ldc_p1_q20 * (r2_q16 + 2LL * y2_q16)) >> 20));
                }

                /* Step 5: Re-project to virtual S13.4 px; the lens shift displaces the image by the same amount. */
                vx_q4 = ipe_rshift_round((int64_t)dx_q16 * (int64_t)f_vpx_q16, 28U) + pose->ois_du_vpx_q4;
                vy_q4 = ipe_rshift_round((int64_t)dy_q16 * (int64_t)fy_vpx_q16, 28U) + pose->ois_dv_vpx_q4;
            }

            /* Clamp to signed 18-bit range [-131072, +131071] */
            vx_q4 = ipe_clamp_i32(vx_q4, -131072, 131071);
            vy_q4 = ipe_clamp_i32(vy_q4, -131072, 131071);

            /* Step 6: Pack into dual-bank interleaved DMI Sel 2 (even) & Sel 3 (odd) */
            const uint64_t packed = qcom_cam_ica411_pack_vertex(vx_q4, vy_q4);
            if ((idx & 1U) == 0U) {
                dmi_even[idx >> 1] = packed;
            } else {
                dmi_odd[idx >> 1] = packed;
            }
            idx++;
        }
    }

    /* Zero-pad tail up to hardware DMI bank length (1,712 words for 67x51) if caller provided space. */
    if (cfg->grid_geometry == QCOM_CAM_ICA_GRID_GEOM_67X51) {
        for (uint32_t i = req_even; i < max_even && i < QCOM_CAM_ICA_DMI_BANK_WORDS_64; i++) {
            dmi_even[i] = 0ULL;
        }
        for (uint32_t i = req_odd; i < max_odd && i < QCOM_CAM_ICA_DMI_BANK_WORDS_64; i++) {
            dmi_odd[i] = 0ULL;
        }
    }

    if (out_even_cnt) *out_even_cnt = req_even;
    if (out_odd_cnt)  *out_odd_cnt  = req_odd;
    return 0;
}

int qcom_cam_ipe_emit_ica_cdm(QcomCamCdmBuf *buf, int is_ica2,
                              const QcomCamIcaWarpCfg *cfg, uint32_t input_fmt_hw,
                              uint32_t dmi_even_iova, uint32_t dmi_odd_iova,
                              uint32_t persp_iova, uint8_t lut_bank)
{
    if (!buf || !cfg || cfg->in_w == 0U || cfg->in_h == 0U || cfg->out_w == 0U || cfg->out_h == 0U) {
        return -1;
    }

    const uint32_t dmi_off = is_ica2 ? QCOM_CAM_IPE_ICA2_DMI_CFG : QCOM_CAM_IPE_ICA1_DMI_CFG;

    /* 1. Upload ICA411 dual-bank DMI LUTs (Sel 2 = even vertices, Sel 3 = odd vertices, optional Sel 1 persp). */
    const uint32_t grid_bytes = (cfg->grid_geometry == QCOM_CAM_ICA_GRID_GEOM_67X51)
                                    ? QCOM_CAM_ICA_DMI_BANK_BYTES
                                    : (QCOM_CAM_ICA_GRID_35X27_EVEN_PTS * 8U);
    /* Golden Xiaomi 13 hal3_dump PKT #2 pat[1] ICA1 BL is strictly 0x24 bytes (3 OP_DMI commands):
     *   Sel 1 persp (0x120 B), Sel 2 grid even (0x3580 B), Sel 3 grid odd (0x3580 B) -> 0x4008.
     * Golden icp_patches.bin contains ZERO OP_REG_RANDOM commands and ZERO host writes to
     * 0x4058/0x4060..0x4160 — CAMERA_ICP.elf compiles all ICA411 registers into IPE_FW_CDM. */
    (void)is_ica2;
    (void)lut_bank;
    (void)input_fmt_hw;
    if (persp_iova != 0U) {
        /* Golden Xiaomi 13 hal3_dump PKT #2 pat[39]: Sel 1 persp uses flag=0x00 (0x0100011f),
         * while Sel 2/3 grid banks use flag=0x21 (0x0121357f). */
        const uint32_t w0_idx = buf->len_words;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, persp_iova,
                                  QCOM_CAM_ICA_DMI_PERSP_BYTES, QCOM_CAM_ICA_DMI_SEL_PERSP, dmi_off) != 0) {
            return -2;
        }
        buf->words[w0_idx] &= ~0x00FF0000U;
    }
    if (dmi_even_iova != 0U) {
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, dmi_even_iova,
                                  grid_bytes, QCOM_CAM_ICA_DMI_SEL_GRID_EVEN, dmi_off) != 0) {
            return -2;
        }
    }
    if (dmi_odd_iova != 0U) {
        const uint32_t odd_bytes = (cfg->grid_geometry == QCOM_CAM_ICA_GRID_GEOM_67X51)
                                       ? QCOM_CAM_ICA_DMI_BANK_BYTES
                                       : (QCOM_CAM_ICA_GRID_35X27_ODD_PTS * 8U);
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, dmi_odd_iova,
                                  odd_bytes, QCOM_CAM_ICA_DMI_SEL_GRID_ODD, dmi_off) != 0) {
            return -2;
        }
    }
    return 0;
}

/* ============================================================================
 * 2. IPE 680 IQ Compiler (ANR14, TF22, LTM20, ASF35 w/ 0.45x Override, CC14, Gamma15, CST12)
 * ============================================================================ */

uint16_t qcom_cam_ipe_asf_comp_pct(QcomCamSensorId sensor_id)
{
    const uint32_t idx = ((uint32_t)sensor_id < QCOM_CAM_SENSOR_COUNT) ? (uint32_t)sensor_id : 0U;
    return kFuxiAsfCompPct[idx];
}

/* IPE CC141 register block 0x15768..0x1578C as the official packets fill it: Q7 coefficients (Q_FACTOR 0) in
 * column order [GG BG] [RG] [GB BB] [RB] [GR BR] [RR], then zero offsets and Q_FACTOR. */
void qcom_cam_ipe_pack_cc141_q7(const int16_t ccm_q13[9], uint32_t out_regs[10])
{
    uint32_t q7[9];
    for (uint32_t k = 0U; k < 9U; k++) {
        const int32_t v = ccm_q13[k];
        q7[k] = (uint32_t)((v >= 0) ? ((v + 32) / 64) : -((32 - v) / 64)) & 0xFFFU;
    }
    for (uint32_t k = 0U; k < 10U; k++) out_regs[k] = 0U;
    out_regs[0] = q7[4] | (q7[7] << 16);
    out_regs[1] = q7[1];
    out_regs[2] = q7[5] | (q7[8] << 16);
    out_regs[3] = q7[2];
    out_regs[4] = q7[3] | (q7[6] << 16);
    out_regs[5] = q7[0];
}

void qcom_cam_ipe_compile_cc14(const int16_t ccm_rgb_q10[9], uint32_t *out_q_factor, uint32_t out_regs[5])
{
    /* Hardware CC 1.4.1 consumes row-major GBR (NOT RGB!) with dynamic Q_FACTOR in {0..3}
     * (scale = 1 << (Q_FACTOR + 7), 12-bit signed [-2048..+2047], bps_ipe_sfe_spec.md §5.5).
     * CRITICAL: OV32C Front exceeds 1.999 in m_RR -> automatically selects Q_FACTOR=2 (Q9)! */
    const int16_t gbr_q10[9] = {
        ccm_rgb_q10[4], ccm_rgb_q10[5], ccm_rgb_q10[3], /* G row: m_GG, m_GB, m_GR */
        ccm_rgb_q10[7], ccm_rgb_q10[8], ccm_rgb_q10[6], /* B row: m_BG, m_BB, m_BR */
        ccm_rgb_q10[1], ccm_rgb_q10[2], ccm_rgb_q10[0], /* R row: m_RG, m_RB, m_RR */
    };

    int32_t max_abs = 0;
    for (uint32_t i = 0U; i < 9U; i++) {
        const int32_t a = (gbr_q10[i] < 0) ? -(int32_t)gbr_q10[i] : (int32_t)gbr_q10[i];
        if (a > max_abs) max_abs = a;
    }

    uint32_t qf = 3U; /* Q10 (scale=1024) default */
    if (max_abs > 2047) {
        if ((max_abs + 1) / 2 <= 2047) qf = 2U;      /* Q9 (scale=512) */
        else if ((max_abs + 2) / 4 <= 2047) qf = 1U; /* Q8 (scale=256) */
        else qf = 0U;                                 /* Q7 (scale=128) */
    }
    const uint32_t shift = 3U - qf;

    int32_t c[9];
    for (uint32_t i = 0U; i < 9U; i++) {
        const int32_t v = ipe_rshift_round((int64_t)gbr_q10[i], shift);
        c[i] = ipe_clamp_i32(v, -2048, 2047);
    }

    out_regs[0] = ((uint32_t)c[0] & 0xFFFU) | (((uint32_t)c[1] & 0xFFFU) << 16);
    out_regs[1] = ((uint32_t)c[2] & 0xFFFU) | (((uint32_t)c[3] & 0xFFFU) << 16);
    out_regs[2] = ((uint32_t)c[4] & 0xFFFU) | (((uint32_t)c[5] & 0xFFFU) << 16);
    out_regs[3] = ((uint32_t)c[6] & 0xFFFU) | (((uint32_t)c[7] & 0xFFFU) << 16);
    out_regs[4] = ((uint32_t)c[8] & 0xFFFU) | ((qf & 0x3U) << 16);
    if (out_q_factor) *out_q_factor = qf;
}

void qcom_cam_ipe_pack_gamma15(const uint16_t knots_257[257], uint32_t bit_depth, uint32_t out_256[256])
{
    if (!knots_257 || !out_256) return;
    const uint32_t b_out  = (bit_depth >= 12U) ? 12U : 10U;
    const uint32_t v_mask = (1U << b_out) - 1U;
    const int32_t  d_max  = (int32_t)((1U << (b_out - 1U)) - 1U);
    const int32_t  d_min  = -d_max - 1;

    for (uint32_t i = 0U; i < 256U; i++) {
        const uint32_t y0 = (uint32_t)knots_257[i] & v_mask;
        const uint32_t y1 = (uint32_t)knots_257[i + 1U] & v_mask;
        const int32_t  d  = ipe_clamp_i32((int32_t)y1 - (int32_t)y0, d_min, d_max);
        out_256[i] = y0 | (((uint32_t)d & v_mask) << b_out);
    }
}

void qcom_cam_ipe_pack_uvgamma101_lut(uint32_t out_128[128])
{
    if (!out_128) return;
    /* Exact Xiaomi 13 IPE0 UVGamma101 (0x01010E08, 28-bit SRAM): 128 piecewise-linear
     * entries spanning 14-bit [0..16383], neutral zero-point 0x2000 at i=64.
     * Clamp last entry (i=127: y0=16256, delta=127 -> 16383) so 14-bit never wraps. */
    for (uint32_t i = 0U; i < 128U; i++) {
        const uint32_t y0    = (i * 128U) & 0x3FFFU;
        const uint32_t delta = ((i == 127U) ? 127U : 128U) & 0x3FFFU;
        out_128[i] = y0 | (delta << 14);
    }
}

void qcom_cam_ipe_compile_iq(const QcomCamIpeIqParams *in, QcomCamIpeCompiledIq *out)
{
    if (!in || !out) return;
    ipe_memzero(out, sizeof(*out));

    const uint32_t sid = ((uint32_t)in->sensor_id < QCOM_CAM_SENSOR_COUNT) ? (uint32_t)in->sensor_id : 0U;
    const SensorNrProfile *nr = &kFuxiNrProfiles[sid];
    const uint32_t gain_q8 = (in->analog_gain_q8 < 256U) ? 256U : in->analog_gain_q8;

    /* 1. ANR14 spatial denoise: scales smoothly with analog gain (gain_q8 / 256). */
    const uint32_t g_mult_q4 = ipe_clamp_u32(gain_q8 >> 4, 16U, 256U); /* 1.0x..16.0x in Q4 */
    out->anr_y_thr = (uint16_t)ipe_clamp_u32((nr->anr_y_thr_base * g_mult_q4 + 8U) >> 4, 4U, 255U);
    out->anr_c_thr = (uint16_t)ipe_clamp_u32((nr->anr_c_thr_base * g_mult_q4 + 8U) >> 4, 8U, 255U);
    out->anr_y_bil = (uint16_t)ipe_clamp_u32((nr->anr_y_bil_base * g_mult_q4 + 8U) >> 4, 4U, 128U);
    out->anr_c_bil = (uint16_t)ipe_clamp_u32((nr->anr_c_bil_base * g_mult_q4 + 8U) >> 4, 4U, 128U);
    out->anr_pyr_edge[0] = out->anr_y_thr;
    out->anr_pyr_edge[1] = (uint16_t)((out->anr_y_thr * 3U) >> 2);
    out->anr_pyr_edge[2] = (uint16_t)(out->anr_y_thr >> 1);
    out->anr_pyr_edge[3] = (uint16_t)(out->anr_y_thr >> 2);

    /* 2. TF22 temporal noise reduction (bps_ipe_sfe_spec.md §5.8). */
    out->tf_lightweight = (gain_q8 < 512U) ? 1U : 0U; /* Lightweight at 1x, full TNR >= 2x */
    out->tf_invalid_ref = in->tf_invalid_ref ? 1U : 0U;
    const uint32_t t_q8 = ipe_clamp_u32((gain_q8 > 256U) ? ((gain_q8 - 256U) >> 4) : 0U, 0U, 256U);
    out->tf_blend_y_max = (uint16_t)(nr->tf_blend_y_max_lo +
                                     (((uint32_t)(nr->tf_blend_y_max_hi - nr->tf_blend_y_max_lo) * t_q8) >> 8));
    out->tf_blend_y_min = (uint16_t)(nr->tf_blend_y_min_lo +
                                     (((uint32_t)(nr->tf_blend_y_min_hi - nr->tf_blend_y_min_lo) * t_q8) >> 8));

    /* 3. LTM20 local tone mapping (cleanly disabled at Night lux_idx > 460 per bps_ipe_sfe_spec.md §5.8). */
    if (!in->ltm_enable || in->lux_idx > 460U) {
        out->ltm_master_q8     = 0U;
        out->ltm_dark_boost_q8 = 0U;
        out->ltm_bright_sup_q8 = 0U;
        out->ltm_shift_scale_q8 = 256U;
    } else {
        /* Measure dynamic contrast from IFE 780 LTM_STATS (16x12 WM[26]) if provided. */
        uint32_t dark_cnt = 0U, bright_cnt = 0U;
        if (in->ltm_stats_16x12) {
            for (uint32_t i = 0U; i < 192U; i++) {
                if (in->ltm_stats_16x12[i] < 192U) dark_cnt++;
                else if (in->ltm_stats_16x12[i] > 768U) bright_cnt++;
            }
        }
        const uint32_t lux_atten = (in->lux_idx <= 360U) ? 256U : (((460U - in->lux_idx) * 256U) / 100U);
        out->ltm_master_q8      = (uint16_t)ipe_clamp_u32((200U * lux_atten) >> 8, 0U, 256U);
        out->ltm_dark_boost_q8  = (uint16_t)ipe_clamp_u32(64U + dark_cnt, 0U, 256U);
        out->ltm_bright_sup_q8  = (uint16_t)ipe_clamp_u32(48U + bright_cnt, 0U, 256U);
        out->ltm_shift_scale_q8 = 256U;
    }
    for (uint32_t i = 0U; i < 64U; i++) {
        /* 64-entry local adaptation curve (linear base + shadow lift / highlight rolloff). */
        const uint32_t base_y = (i * 1023U) / 63U;
        const uint32_t lift   = (i < 24U && out->ltm_master_q8 > 0U)
                                    ? (((24U - i) * out->ltm_dark_boost_q8 * out->ltm_master_q8) >> 14)
                                    : 0U;
        const uint32_t drop   = (i > 48U && out->ltm_master_q8 > 0U)
                                    ? (((i - 48U) * out->ltm_bright_sup_q8 * out->ltm_master_q8) >> 15)
                                    : 0U;
        const int32_t  adj    = ipe_clamp_i32((int32_t)base_y + (int32_t)lift - (int32_t)drop, 0, 1023);
        out->ltm_la_curve[i]  = (uint32_t)adj;
    }

    /* 4. ASF35 sharpening with mandatory Xiaomi 13 0.45x Wide/Ultra SharpnessCompensateRatio! */
    const uint16_t comp_pct = qcom_cam_ipe_asf_comp_pct(in->sensor_id);
    out->asf_comp_pct = comp_pct;
    const uint32_t raw_l1_q8  = (in->asf_raw_l1_gain_q8 == 0U) ? 128U : (uint32_t)in->asf_raw_l1_gain_q8;
    const uint32_t raw_l1_q10 = raw_l1_q8 << 2; /* Convert Q8 -> HW Q10 (camera.qcom.so 0x100b7e0) */
    const uint32_t eff_l1_q10 = (raw_l1_q10 * (uint32_t)comp_pct + 50U) / 100U;
    out->asf_eff_l1_gain_q10  = (uint16_t)ipe_clamp_u32(in->asf_enable ? eff_l1_q10 : 0U, 0U, 1023U);
    out->asf_ratio_q4         = (uint16_t)ipe_clamp_u32(((uint32_t)comp_pct * 16U + 50U) / 100U, 0U, 16U);

    /* 5. CC14 3x3 CCM (GBR permutation + dynamic Q_FACTOR). */
    qcom_cam_ipe_compile_cc14(in->ccm_rgb_q10, &out->cc14_q_factor, out->cc14_regs);
}

int qcom_cam_ipe_emit_pps_bypass_cdm(QcomCamCdmBuf *buf, uint32_t keep_mask)
{
    if (!buf) return -1;
    QcomCamCdmRegPair pairs[29];
    uint32_t cnt = 0U;
    for (uint32_t i = 0U; i < 29U; i++) {
        if ((keep_mask & (1U << i)) == 0U) {
            pairs[cnt].offset = kIpe680PpsDisableOffsets[i];
            pairs[cnt].value  = 0U;
            cnt++;
        }
    }
    if (cnt == 0U) return 0;
    return qcom_cam_cdm_emit_reg_random(buf, pairs, cnt);
}

int qcom_cam_ipe_emit_iq_cdm(QcomCamCdmBuf *buf, const QcomCamIpeIqParams *params,
                             const QcomCamIpeCompiledIq *iq, uint8_t lut_bank,
                             uint32_t ltm_la_iova, uint32_t gamma_r_iova,
                             uint32_t gamma_g_iova, uint32_t gamma_b_iova)
{
    if (!buf || !params || !iq) return -1;

    /* Golden Xiaomi 13 hal3_dump PKT #2 PreLtm writes parameter offsets (+0x08/+0x10) only —
     * NOT MODULE_CFG (+0x00) — and LTM20 0x15508 Sel 1 is 0x60 B (0x0121005f), not 0x100 B. */

    /* 1. ANR14 (0x004870) */
    if (params->anr_enable) {
        const uint32_t anr_regs[4] = {
            ((uint32_t)iq->anr_c_thr << 16) | (uint32_t)iq->anr_y_thr,
            ((uint32_t)iq->anr_c_bil << 16) | (uint32_t)iq->anr_y_bil,
            ((uint32_t)iq->anr_pyr_edge[1] << 16) | (uint32_t)iq->anr_pyr_edge[0],
            ((uint32_t)iq->anr_pyr_edge[3] << 16) | (uint32_t)iq->anr_pyr_edge[2],
        };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_ANR14_BASE + 0x10U, anr_regs, 4U) != 0) return -2;
    }

    /* 2. TF22 (0x005868) */
    if (params->tf_enable) {
        const uint32_t tf_regs[2] = {
            ((uint32_t)iq->tf_blend_y_max << 16) | (uint32_t)iq->tf_blend_y_min,
            (uint32_t)(lut_bank & 1U),
        };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_TF22_BASE + 0x08U, tf_regs, 2U) != 0) return -2;
    }

    /* 3. CC14 3x3 CCM (0x015768) */
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_CC14_BASE + 0x08U, iq->cc14_regs, 5U) != 0) return -2;

    /* 4. LTM20 (0x015568, DMI 0x015508 Sel 1 = 0x60 B per golden 0x0121005f) */
    const uint32_t ltm_en = (params->ltm_enable && iq->ltm_master_q8 > 0U) ? 1U : 0U;
    if (ltm_en && ltm_la_iova != 0U) {
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, ltm_la_iova,
                                  0x60U, 1U, QCOM_CAM_IPE_LTM20_DMI) != 0) {
            return -2;
        }
    }
    if (ltm_en) {
        const uint32_t ltm_regs[4] = {
            (uint32_t)iq->ltm_master_q8,
            (uint32_t)iq->ltm_dark_boost_q8,
            (uint32_t)iq->ltm_bright_sup_q8,
            (uint32_t)iq->ltm_shift_scale_q8,
        };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_LTM20_BASE + 0x08U, ltm_regs, 4U) != 0) return -2;
    }

    /* 5. Gamma15 GLUT (DMI 0x014E08 Sel 1=R, 2=G, 3=B, 0x400 B each) */
    if (gamma_r_iova != 0U && gamma_g_iova != 0U && gamma_b_iova != 0U) {
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_r_iova, 0x400U, 1U, QCOM_CAM_IPE_GAMMA15_DMI) != 0) return -2;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_g_iova, 0x400U, 2U, QCOM_CAM_IPE_GAMMA15_DMI) != 0) return -2;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_b_iova, 0x400U, 3U, QCOM_CAM_IPE_GAMMA15_DMI) != 0) return -2;
    }

    /* 6. CST12 (0x011068) — verified Q10 BT.601/709/2020 420f/420v tables */
    const uint32_t cst_idx = ((uint32_t)params->color_std < 5U) ? (uint32_t)params->color_std : 2U;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_CST12_0_BASE + 0x08U, kCst12Presets[cst_idx].words, 18U) != 0) return -2;

    /* 7. ASF35 (0x011C68) — carries Xiaomi 13 0.45x Wide/Ultra compensated Q10 gain! */
    const uint32_t asf_en = (params->asf_enable && iq->asf_eff_l1_gain_q10 > 0U) ? 1U : 0U;
    if (asf_en) {
        const uint32_t asf_regs[3] = {
            ((uint32_t)iq->asf_ratio_q4 << 16) | (uint32_t)(iq->asf_eff_l1_gain_q10 & 0x3FFU),
            (uint32_t)params->asf_coring_thr,
            (((uint32_t)params->asf_clamp_neg & 0xFFFFU) << 16) | ((uint32_t)params->asf_clamp_pos & 0xFFFFU),
        };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_IPE_ASF35_BASE + 0x08U, asf_regs, 3U) != 0) return -2;
    }

    return 0;
}

/* ============================================================================
 * 2b. Official IQ settings by node
 *
 * The camera library interpolates the tuning data linearly between trigger regions and converts the
 * result to registers. The tables hold its output at fixed nodes; the nearest node is used.
 * ============================================================================ */

uint32_t qcom_cam_iq_gain_node(uint32_t gain_q8)
{
    /* 256 * 2^((k + 0.5) / 4): upper limit of node k */
    static const uint32_t kLimit[24] QCOM_CAM_RO_DATA = {
        279U, 332U, 395U, 470U, 558U, 664U, 790U, 939U, 1117U, 1328U, 1579U, 1878U,
        2233U, 2656U, 3158U, 3756U, 4467U, 5312U, 6317U, 7512U, 8933U, 10624U, 12634U, 15024U,
    };
    uint32_t k = 0U;
    while (k < 24U && gain_q8 > kLimit[k]) k++;
    return k;
}

uint32_t qcom_cam_ipe_iq_lux_node(uint32_t lux_idx)
{
    const uint32_t n = (lux_idx + 10U) / 20U;
    return (n > 25U) ? 25U : n;
}

uint32_t qcom_cam_ipe_iq_2dlut_node(uint32_t lux_idx, uint32_t cct_k)
{
    const uint32_t c = ipe_clamp_u32(cct_k, 2000U, 7500U);
    return qcom_cam_ipe_iq_lux_node(lux_idx) * 12U + (c - 2000U + 250U) / 500U;
}

uint32_t qcom_cam_iq_table_copy(const QcomCamIqTable *t, uint32_t node, uint32_t *dst, uint32_t cap_words)
{
    if (!t || !t->base || !dst || t->words > cap_words) return 0U;
    memcpy(dst, t->base, (size_t)t->words * 4U);
    if (t->vars != 0U) {
        const uint32_t *row = &t->rows[(uint32_t)t->node[node] * t->vars];
        for (uint32_t i = 0U; i < t->vars; i++) dst[t->var[i]] = row[i];
    }
    return t->words;
}

uint32_t qcom_cam_ipe_iq_copy(QcomCamSensorId sensor_id, QcomCamIpeIqTableId id, uint32_t node,
                              uint32_t *dst, uint32_t cap_words)
{
    if ((uint32_t)sensor_id >= QCOM_CAM_SENSOR_COUNT || (uint32_t)id >= QCOM_CAM_IPE_IQ_TABLE_COUNT) return 0U;
    return qcom_cam_iq_table_copy(&kIpeIqNodes[sensor_id][id], node, dst, cap_words);
}

/* Radius scale of ASF35 and the stripes: the squared half diagonal maps to 18 bits. Equal to the captured
 * striping words 0x2e0008 (1920x1440), 0x37000a (3840x2160) and 0x2a000a (4000x3000). */
void qcom_cam_ipe_radius_scale(uint32_t w, uint32_t h, uint32_t *out_scale, uint32_t *out_shift)
{
    const uint32_t r2 = (w / 2U) * (w / 2U) + (h / 2U) * (h / 2U);
    uint32_t shift = 0U;
    while ((r2 >> shift) >= 8192U) shift++;
    *out_shift = shift;
    *out_scale = (r2 != 0U) ? (uint32_t)(((uint64_t)262144U << shift) / r2) : 0U;
}

/* Registers of ASF35 that depend on the image size: centre, RNR anchors, radius scale, squared half diagonal.
 * asf_regs is the CDM block that starts with the 0x11c68 header; 0x11cd4 is word 30. */
void qcom_cam_ipe_asf_geometry(QcomCamSensorId sensor_id, uint32_t w, uint32_t h, uint32_t *asf_regs)
{
    const uint32_t sid = ((uint32_t)sensor_id < QCOM_CAM_SENSOR_COUNT) ? (uint32_t)sensor_id : 0U;
    const uint32_t r2  = (w / 2U) * (w / 2U) + (h / 2U) * (h / 2U);
    uint32_t scale = 0U, shift = 0U;
    qcom_cam_ipe_radius_scale(w, h, &scale, &shift);
    asf_regs[30] = (((0U - (h / 2U)) & 0x3FFFU) << 16) | ((0U - (w / 2U)) & 0x3FFFU);
    for (uint32_t i = 0U; i < 3U; i++) {
        asf_regs[31U + i] = (uint32_t)(((uint64_t)r2 * kIpeAsfAnchorQ20[sid][i]) >> (20U + shift));
    }
    asf_regs[34] = (scale << 8) | shift;
    asf_regs[35] = r2;
}

/* The size goes into 0x10314 (centre), 0x10318 (squared half diagonal) and 0x1031c (radius scale), as for ASF35. The
 * settings are those of the OV13B10 capture: hnrParameters.moduleCfg without FD_SNR_EN, snrSkinSmoothingStr 2. */
void qcom_cam_ipe_hnr_setup(uint32_t w, uint32_t h, uint32_t *hnr_regs, QcomCamIpeIqSettingsBlob *blob)
{
    uint32_t scale = 0U, shift = 0U;
    qcom_cam_ipe_radius_scale(w, h, &scale, &shift);
    hnr_regs[45] = (((0U - (w / 2U)) & 0x3FFFU) << 16) | ((0U - (h / 2U)) & 0x3FFFU);
    hnr_regs[46] = (w / 2U) * (w / 2U) + (h / 2U) * (h / 2U);
    hnr_regs[47] = (scale << 8) | shift;
    for (uint32_t o = 0x0D30U; o <= 0x0D58U; o += 4U) blob->words[o / 4U] = (o != 0x0D48U) ? 1U : 0U;
    blob->words[0x0D5CU / 4U] = 2U;
}

/* ExtrLnrEllipse (camera.qcom.so 0x12e3070) and CalcLnrEllipse (0x12e31b0), centre in the middle of the image */
void qcom_cam_ipe_lnr_ellipse(uint32_t w, uint32_t h, uint32_t scale_x, uint32_t scale_y, QcomCamIpeLnrEllipse *out)
{
    ipe_memzero(out, sizeof(*out));
    if (w < 2U || h < 2U) return;
    const int64_t cx = (int64_t)(w / 2U), cy = (int64_t)(h / 2U);
    const int64_t lx = (int64_t)w - 1, ly = (int64_t)h - 1;
    const int64_t dx = ((cx < lx - cx) ? lx : 0) - cx;
    const int64_t dy = ((cy < ly - cy) ? ly : 0) - cy;
    const int64_t ax = ((int64_t)scale_x * dx) >> 10, ay = ((int64_t)scale_y * dy) >> 10;
    const uint64_t r2 = (uint64_t)(((ax * ax) >> 10) + ((ay * ay) >> 10));
    uint64_t r = ipe_isqrt64(r2);
    if (r * r < r2) r++;
    if (r == 0U) r = 1U;
    const uint64_t k  = 0xFFFF0000ULL / r;
    const int64_t  sx = (int64_t)((k * scale_x) >> 23), sy = (int64_t)((k * scale_y) >> 23);
    for (uint32_t sh = 0U; sh < 8U; sh++) {
        const int64_t x = sx >> sh, y = sy >> sh;
        const int64_t v[4] = { 1 - x * cx, 1 - y * cy, 1 + x * (ly - cx), 1 + y * (lx - cy) };
        int fits = (2 * x < 0x1FFFF && 2 * y < 0x1FFFF);
        for (uint32_t i = 0U; i < 4U; i++) fits = fits && v[i] >= -0x1000000 && v[i] <= 0xFFFFFF;
        if (!fits && sh < 7U) continue;
        out->start_x  = (int32_t)(v[0] >> 1);
        out->start_y  = (int32_t)(v[1] >> 1);
        out->step_x   = (int32_t)x;
        out->step_y   = (int32_t)y;
        out->range    = 7U - sh;
        out->center_x = (int32_t)cx;
        out->center_y = (int32_t)cy;
        return;
    }
}

/* IQ settings, anrParameters.parameters[Full, DS4, DS16].cylpfParameters: lnrXStart, lnrXRelInc, lnrYStart,
 * lnrYRelInc and lnrRadiusRange */
void qcom_cam_ipe_iq_blob_lnr(uint32_t w, uint32_t h, uint32_t lnr_scale_x, uint32_t lnr_scale_y,
                              QcomCamIpeIqSettingsBlob *blob)
{
    if (!blob) return;
    for (uint32_t p = 0U; p < 3U; p++) {
        uint32_t *q = &blob->words[(0x0498U + p * 0x38U) / 4U];
        const uint32_t div = 1U << (2U * p);
        QcomCamIpeLnrEllipse e;
        qcom_cam_ipe_lnr_ellipse((w + div - 1U) / div, (h + div - 1U) / div, lnr_scale_x, lnr_scale_y, &e);
        q[5]  = (uint32_t)e.start_x;
        q[6]  = (uint32_t)e.step_x;
        q[7]  = (uint32_t)e.start_y;
        q[9]  = (uint32_t)e.step_y;
        q[11] = e.range;
    }
}

/* IQ settings, anrParameters.parameters[Full, DS4, DS16]: RNF_BYPASS luma, chroma and CYLPF_FILTER2_BYPASS */
void qcom_cam_ipe_iq_blob_anr_bypass(QcomCamSensorId sensor_id, QcomCamIpeIqSettingsBlob *blob)
{
    if (!blob || (uint32_t)sensor_id >= QCOM_CAM_SENSOR_COUNT) return;
    for (uint32_t p = 0U; p < 3U; p++) {
        uint32_t *q = &blob->words[(0x0498U + p * 0x38U) / 4U];
        for (uint32_t k = 0U; k < 3U; k++) q[1U + k] = kIpeAnrBypass[sensor_id][p * 3U + k];
    }
}

/* ============================================================================
 * 3. TF22 4-Slot TNR Reference Ring & Simultaneous Multi-Output IPE Builders
 * ============================================================================ */

void qcom_cam_ipe_tnr_ring_init(QcomCamIpeTnrRing *ring, const QcomCamIcpFrameBuffers slots[QCOM_CAM_IPE_TNR_RING_SLOTS])
{
    if (!ring) return;
    ipe_memzero(ring, sizeof(*ring));
    if (slots) {
        for (uint32_t i = 0U; i < QCOM_CAM_IPE_TNR_RING_SLOTS; i++) {
            ring->slots[i] = slots[i];
        }
    }
}

void qcom_cam_ipe_tnr_ring_bind(const QcomCamIpeTnrRing *ring, QcomCamIpeFrameSet *fs, int *out_invalid_ref)
{
    if (!ring || !fs) return;
    const uint32_t wr_slot = ring->write_idx & (QCOM_CAM_IPE_TNR_RING_SLOTS - 1U);
    const uint32_t rd_slot = (wr_slot + QCOM_CAM_IPE_TNR_RING_SLOTS - 1U) & (QCOM_CAM_IPE_TNR_RING_SLOTS - 1U);

    fs->buffers[QCOM_CAM_IPE_OUT_FULL_REF] = ring->slots[wr_slot];
    if (ring->valid_count == 0U) {
        /* Frame 0: no prior TNR ref yet; point slot 4 safely to slot 10 and flag invalidMctfpImage=1! */
        fs->buffers[QCOM_CAM_IPE_IN_FULL_REF] = ring->slots[wr_slot];
        if (out_invalid_ref) *out_invalid_ref = 1;
    } else {
        fs->buffers[QCOM_CAM_IPE_IN_FULL_REF] = ring->slots[rd_slot];
        if (out_invalid_ref) *out_invalid_ref = 0;
    }
}

void qcom_cam_ipe_tnr_ring_advance(QcomCamIpeTnrRing *ring)
{
    if (!ring) return;
    ring->write_idx = (ring->write_idx + 1U) & (QCOM_CAM_IPE_TNR_RING_SLOTS - 1U);
    ring->valid_count++;
}

static void fill_image_desc_out(QcomCamIcpImageDescriptor *d, const QcomCamIpeOutPortCfg *p)
{
    ipe_memzero(d, sizeof(*d));
    if (!p || !p->enabled) return;
    d->info.format                     = p->format;
    d->info.dimensions.widthPixels     = p->width;
    d->info.dimensions.heightLines     = p->height;
    d->info.pixelPackingAlignment      = (p->format == QCOM_CAM_ICP_FMT_LINEAR_P010) ? 1U : 0U;
    /* Live Xiaomi 13 M14 CFG (+0x31c/+0x37c): linear NV12/P010 outputs MUST keep ubwcVersion = 0. */
    d->info.ubwcVersion                = (p->format == QCOM_CAM_ICP_FMT_UBWC_TP_10 ||
                                          p->format == QCOM_CAM_ICP_FMT_UBWC_NV12 ||
                                          p->format == QCOM_CAM_ICP_FMT_UBWC_P010)
                                             ? QCOM_CAM_ICP_UBWC_V4 : 0U;
    d->info.isHDRContent               = (p->format == QCOM_CAM_ICP_FMT_LINEAR_P010 ||
                                          p->format == QCOM_CAM_ICP_FMT_UBWC_P010) ? 1U : 0U;
    d->bufferLayout[0].bufferStride    = p->y_stride;
    d->bufferLayout[0].bufferHeight    = p->y_scanline;
    d->bufferLayout[1].bufferStride    = p->uv_stride;
    d->bufferLayout[1].bufferHeight    = p->uv_scanline;
    /* Linear NV12/P010 metadataBufferLayout[0..1] stays 0! */
}

static void fill_image_desc_ubwc_in(QcomCamIcpImageDescriptor *d, const QcomCamIpeUbwcInCfg *in)
{
    ipe_memzero(d, sizeof(*d));
    d->info.format                         = in->format ? in->format : QCOM_CAM_ICP_FMT_UBWC_TP_10;
    d->info.dimensions.widthPixels         = in->width;
    d->info.dimensions.heightLines         = in->height;
    d->info.ubwcVersion                    = QCOM_CAM_ICP_UBWC_V4;
    /* Official Xiaomi 13 R21/R27 (4/4 cameras): IN_FULL UBWC 4.0 lossy/BW params (+0x20..0x2c). */
    d->info.ubwcLossyMode                  = 1U;
    d->info.ubwcBwLimit                    = 4U;
    d->info.ubwcThreshLossy0               = 0x08440000U;
    d->info.ubwcThreshLossy1               = 0x00060608U;
    d->bufferLayout[0].bufferStride        = in->y_stride;
    d->bufferLayout[0].bufferHeight        = in->y_scanline;
    d->bufferLayout[1].bufferStride        = in->uv_stride;
    d->bufferLayout[1].bufferHeight        = in->uv_scanline;
    d->metadataBufferLayout[0].bufferStride = in->y_meta_stride;
    d->metadataBufferLayout[0].bufferHeight = in->y_meta_scanline;
    d->metadataBufferLayout[1].bufferStride = in->uv_meta_stride;
    d->metadataBufferLayout[1].bufferHeight = in->uv_meta_scanline;
}

/* scratchBufferOffsetSize as libipebpsstriping.so 0x29a10 lays out the scratch buffer (titan 7.8.0): one 4 KiB
 * aligned block per intermediate image, first those of the DS16 pass, then DS4. CONFIG_IO names the five blocks
 * that are in use without TNR; the others keep their place. */
static void ipe_scratch_layout(QcomCamIpeConfigIoData *io, const QcomCamIpeDsInCfg *ds4, const QcomCamIpeDsInCfg *ds16)
{
    static const uint8_t kOrder[9] QCOM_CAM_RO_DATA = { 3U, 1U, 0U, 4U, 5U, 6U, 7U, 9U, 10U };
    const uint32_t full = io->images[QCOM_CAM_IPE_IN_FULL].info.dimensions.widthPixels *
                          io->images[QCOM_CAM_IPE_IN_FULL].info.dimensions.heightLines;
    uint32_t off = 0U;
    for (uint32_t pass = 2U; pass != 0U; pass--) {
        const QcomCamIpeDsInCfg *d = (pass == 2U) ? ds16 : ds4;
        if (d->width == 0U || d->height == 0U) continue;
        const uint32_t w = d->width, h = d->height, half_h = (h + 1U) / 2U;
        for (uint32_t k = 0U; k < 9U; k++) {
            const uint32_t id = kOrder[k];
            uint32_t bytes;
            if (id == 0U)      bytes = ((w + 9U) / 10U) * 64U * half_h;        /* PD10 */
            else if (id == 1U) bytes = ((w / 2U + 127U) & ~127U) * h;
            else if (id == 3U) bytes = ((w + 15U) & ~15U) * half_h;
            else if (id == 4U) bytes = w * 2U * h;
            else               bytes = w * h;
            bytes = (bytes + 0xFFFU) & ~0xFFFU;
            if (id <= 5U && id != 3U) {
                io->scratchBufferOffsetSize[id].offset[pass] = off;
                io->scratchBufferOffsetSize[id].size[pass]   = bytes;
            }
            off += bytes;
        }
    }
    off += 0x1000U + ((full + 0xFFFU) & ~0xFFFU); /* blocks 8 and 11 */
    if (ds4->width != 0U) {
        io->scratchBufferOffsetSize[2].offset[1] = off;
        io->scratchBufferOffsetSize[2].size[1]   = 0x0140U;
    }
    if (ds16->width != 0U) {
        io->scratchBufferOffsetSize[2].offset[2] = off + 0x0140U;
        io->scratchBufferOffsetSize[2].size[2]   = 0x0040U;
    }
}

int qcom_cam_ipe_build_config_io(const QcomCamIpeMultiOutCfg *cfg, QcomCamIpeConfigIo *out_cfg)
{
    if (!cfg || !out_cfg || cfg->input_full.width == 0U || cfg->input_full.height == 0U) {
        return -1;
    }
    ipe_memzero(out_cfg, sizeof(*out_cfg));
    QcomCamIpeConfigIoData *io = &out_cfg->cmdData;

    /* Slot 0: Primary UBWC 4.0 TP10 input */
    fill_image_desc_ubwc_in(&io->images[QCOM_CAM_IPE_IN_FULL], &cfg->input_full);
    /* Slots 1 & 2: Official 3-pass DS4 / DS16 PD_10 inputs (R21 CFG 0060..0104: fmt=10, ubwc=0) */
    if (cfg->input_ds4.width > 0U && cfg->input_ds4.height > 0U && cfg->input_ds4.stride > 0U) {
        QcomCamIcpImageDescriptor *d4 = &io->images[QCOM_CAM_IPE_IN_DS4];
        d4->info.format                   = QCOM_CAM_ICP_FMT_PD_10;
        d4->info.dimensions.widthPixels   = cfg->input_ds4.width;
        d4->info.dimensions.heightLines   = cfg->input_ds4.height;
        d4->info.ubwcVersion              = 0U;
        d4->bufferLayout[0].bufferStride  = cfg->input_ds4.stride;
        d4->bufferLayout[0].bufferHeight  = cfg->input_ds4.scanline;
    }
    if (cfg->input_ds16.width > 0U && cfg->input_ds16.height > 0U && cfg->input_ds16.stride > 0U) {
        QcomCamIcpImageDescriptor *d16 = &io->images[QCOM_CAM_IPE_IN_DS16];
        d16->info.format                  = QCOM_CAM_ICP_FMT_PD_10;
        d16->info.dimensions.widthPixels  = cfg->input_ds16.width;
        d16->info.dimensions.heightLines  = cfg->input_ds16.height;
        d16->info.ubwcVersion             = 0U;
        d16->bufferLayout[0].bufferStride = cfg->input_ds16.stride;
        d16->bufferLayout[0].bufferHeight = cfg->input_ds16.scanline;
    }
    /* Slots 4 & 10: TF22 TNR Ref input/output ONLY when TNR is enabled (never NULL IOVAs on non-TNR stills!) */
    if (cfg->tnr_enable != 0U) {
        fill_image_desc_ubwc_in(&io->images[QCOM_CAM_IPE_IN_FULL_REF], &cfg->input_full);
        fill_image_desc_ubwc_in(&io->images[QCOM_CAM_IPE_OUT_FULL_REF], &cfg->input_full);
    }

    /* Simultaneous zero-copy outputs: Display (slot 8) + Video (slot 9) + App (slot 51) */
    fill_image_desc_out(&io->images[QCOM_CAM_IPE_OUT_DISPLAY], &cfg->disp_out);
    /* iOS '420f'/'420v' expects NV12 (Cb, Cr) plane order; Xiaomi Android HAL3 sets
     * enableByteSwap=1 for NV21 (Cr, Cb). Live silicon proof: R=128 gives (Y=39, b0=192, b1=106)
     * with enableByteSwap=1 vs exact NV12 (Y=39, b0=106, b1=192) with enableByteSwap=0. */
    if (cfg->disp_out.enabled) {
        io->images[QCOM_CAM_IPE_OUT_DISPLAY].info.enableByteSwap = 0U;
    }
    fill_image_desc_out(&io->images[QCOM_CAM_IPE_OUT_VIDEO],   &cfg->video_out);
    if (cfg->video_out.enabled) {
        io->images[QCOM_CAM_IPE_OUT_VIDEO].info.enableByteSwap = 0U;
    }
    fill_image_desc_out(&io->images[QCOM_CAM_IPE_OUT_APP],     &cfg->app_out);
    if (cfg->app_out.enabled) {
        io->images[QCOM_CAM_IPE_OUT_APP].info.enableByteSwap = 0U;
    }

    /* Slot 60 (IPE_OUTPUT_IMAGE_BLTM_STATS) is Bayer-only: NEVER enable on YUV TOPOLOGY_TYPE_DEFAULT! */
    if (cfg->ltm_stats_bytes > 0U && cfg->topology != QCOM_CAM_IPE_TOPO_DEFAULT) {
        io->images[QCOM_CAM_IPE_OUT_LTM_STATS].info.format                 = QCOM_CAM_ICP_FMT_LTM_DC_STATS;
        io->images[QCOM_CAM_IPE_OUT_LTM_STATS].info.ubwcVersion            = QCOM_CAM_ICP_UBWC_V4;
        io->images[QCOM_CAM_IPE_OUT_LTM_STATS].bufferLayout[0].bufferStride = cfg->ltm_stats_bytes;
        io->images[QCOM_CAM_IPE_OUT_LTM_STATS].bufferLayout[0].bufferHeight = 1U;
    }

    /* Slot 16 (IPE_INPUT_OUTPUT_SCRATCHBUFFER) MUST remain zero (IMAGE_FORMAT_INVALID) in
     * IPE_CONFIG_IO: firmware computes and returns scratchMemSize in IpeConfigIoResult, and
     * setting LINEAR_PLAIN_8 with ubwcVersion=0 trips IPETP error 0x000A0003! The scratch IOVA
     * is bound per-frame in IPE_FRAME_PROCESS FrameSet.buffers[16]. */

    io->stabilizationMargins.widthPixels = cfg->eis_margin_x;
    io->stabilizationMargins.heightLines = cfg->eis_margin_y;
    io->secureMode                       = 0U;
    /* camera.qcom.so never writes this field. With 0 the ICA only crops and the upscaler enlarges. */
    io->icaMaxUpscalingQ16               = 0U;
    io->maxBatchSize                     = (cfg->max_batch_size >= 1U && cfg->max_batch_size <= 16U)
                                               ? cfg->max_batch_size : 1U;
    io->topologyType                     = (uint32_t)cfg->topology;
    ipe_scratch_layout(io, &cfg->input_ds4, &cfg->input_ds16);
    return 0;
}

/* Luma min, max, chroma min, max, in units of the output format */
static void ipe_output_clamp(uint32_t *w, const QcomCamIpeOutPortCfg *out)
{
    if (!out->enabled) return;
    const int ten = (out->format == QCOM_CAM_ICP_FMT_LINEAR_P010 || out->format == QCOM_CAM_ICP_FMT_LINEAR_TP_10);
    if (!out->full_range) {
        const uint32_t s = ten ? 2U : 0U;
        w[0] = 16U << s;
        w[1] = 235U << s;
        w[2] = 16U << s;
        w[3] = 240U << s;
    } else if (ten) {
        w[0] = 0U;
        w[1] = 1023U;
        w[2] = 0U;
        w[3] = 1023U;
    }
}

int qcom_cam_ipe_build_iq_blob(const QcomCamIpeIqParams *params, const QcomCamIpeMultiOutCfg *mo,
                               QcomCamIpeIqSettingsBlob *out_blob)
{
    if (!params || !mo || !out_blob) return -1;
    ipe_memzero(out_blob, sizeof(*out_blob));

    /* Seed all 298 verbatim Xiaomi 13 R22 IQ words first (ZERO hand-estimated stub!), then
     * override only per-frame dimensions/enables/clamps. */
    uint32_t *w = out_blob->words;
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kFuxiIpeIqDefaults) / sizeof(kFuxiIpeIqDefaults[0])); i++) {
        if ((uint32_t)kFuxiIpeIqDefaults[i].off + 4U <= QCOM_CAM_IPE_IQ_SETTINGS_BYTES) {
            w[kFuxiIpeIqDefaults[i].off / 4U] = kFuxiIpeIqDefaults[i].val;
        }
    }

    /* ICA1 (+0x0000): input dimensions (+0x00/+0x04/+0x10/+0x14), isGridEnable (+0xB0),
     * gridTransformGeometry (+0xC0), forceWarpOn (+0xC4=0 per golden hal3_dump), icaRotationEn (+0xC8) */
    w[0x0000U / 4U] = mo->input_full.width;
    w[0x0004U / 4U] = mo->input_full.height;
    w[0x0010U / 4U] = mo->input_full.width;
    w[0x0014U / 4U] = mo->input_full.height;
    /* Live Xiaomi 13 M14 IQ0: ICA1 (+0x34/+0x44) and ICA2 (+0x280/+0x290) enable/config flags. */
    w[0x0034U / 4U] = 1U;
    w[0x0044U / 4U] = 1U;
    w[0x00B0U / 4U] = params->ica_enable ? 1U : 0U;
    w[0x00C0U / 4U] = (uint32_t)(params->ica_grid_geom & 1U);
    w[0x00C4U / 4U] = 0U;
    w[0x00C8U / 4U] = params->ica_rotation_en ? 1U : 0U;

    /* ICA2 (+0x024C): TNR ref alignment only when TNR is active AND prior ref buffer is valid
     * (never enable ICA2 on frame 0 when FrameSet.buffers[4] IN_FULL_REF is unbound!). */
    const int ica2_on = (params->tf_enable && !params->tf_invalid_ref && params->ica_enable) ? 1 : 0;
    w[0x0280U / 4U] = 1U;
    w[0x0290U / 4U] = 1U;
    w[(0x024CU + 0x00B0U) / 4U] = ica2_on ? 1U : 0U;
    w[(0x024CU + 0x00C0U) / 4U] = (uint32_t)(params->ica_grid_geom & 1U);
    w[(0x024CU + 0x00C4U) / 4U] = 0U;

    /* ANR14 (+0x0498): pass 0 moduleCfg.EN */
    w[0x0498U / 4U] = params->anr_enable ? 1U : 0U;

    /* TF22 (+0x0578, stride 0x19C): pass 0 moduleCfg.EN (+0x00) & invalidMctfpImage (+0x04) */
    w[0x0578U / 4U] = params->tf_enable ? 1U : 0U;
    w[0x057CU / 4U] = (params->tf_enable && params->tf_invalid_ref) ? 1U : 0U;

    /* ASF35_680 (+0x0D00): EN (+0x00), LAYER_1_EN (+0x0C) */
    w[0x0D00U / 4U] = params->asf_enable ? 1U : 0U;
    w[0x0D0CU / 4U] = params->asf_enable ? 1U : 0U;

    /* Video/Display/App clamps: preserve verbatim R22 IQ defaults when disabled or full-range
     * (R22 leaves +0x0e18..+0x0e28=0, +0x0e2c/+0x0e34=0xff, +0x14fc..+0x1508=0). */
    ipe_output_clamp(&w[0x0E18U / 4U], &mo->video_out);
    ipe_output_clamp(&w[0x0E28U / 4U], &mo->disp_out);
    if (mo->app_out.enabled && !mo->app_out.full_range) {
        w[0x14FCU / 4U] = 16U;
        w[0x1500U / 4U] = 235U;
        w[0x1504U / 4U] = 16U;
        w[0x1508U / 4U] = 240U;
    }

    /* LTM20 v2 (+0x1464): moduleCfg.EN (+0x00), ltmImgProcessEn (+0x18). The official stripes depend on this flag
     * (libipebpsstriping.so gives the DS passes other outputs without LTM), so with 0 here the stripes must come from
     * QcomCamIpeLinearStripes.h; with the others every frame ends in timeout 0xa0007. In the dark (lux index above
     * 460) the compiled curve is neutral instead. */
    const uint32_t ltm_on = params->ltm_enable ? 1U : 0U;
    w[0x1464U / 4U] = ltm_on;
    w[0x147CU / 4U] = ltm_on;

    if (params->linear) {
        w[0x0CBCU / 4U] = 0U; /* lut2dParameters.moduleCfg.EN */
        w[0x0CC4U / 4U] = 0U; /* chromaSupressionParameters.moduleCfg.EN */
        w[0x0CC8U / 4U] = 0U; /* skinEnhancementParameters.moduleCfg.EN */
        if (!params->anr_enable) {
            /* Every pass has its own enable. The two small passes exist for the noise reduction of the full one, so
             * without them the frame has one pass, as the first request of every official session. */
            w[0x04D0U / 4U] = 0U; /* anrParameters.parameters[1], quarter size */
            w[0x0508U / 4U] = 0U; /* anrParameters.parameters[2], 1/16 size */
        }
    }

    return 0;
}

int qcom_cam_ipe_build_frame_process(const QcomCamIpeMultiOutCfg *mo,
                                     const QcomCamIpeTnrRing *tnr_ring,
                                     uint32_t req_id, uint64_t timestamp_ns,
                                     QcomCamIpeFrameOpMode op_mode,
                                     uint32_t target_ns,
                                     uint32_t striping_iova, uint32_t iq_iova,
                                     uint32_t cdm_scratch_iova, uint32_t cdm_scratch_bytes,
                                     uint32_t cdm_prog_base_iova, uint32_t cdm_ica1_off,
                                     uint32_t cdm_ica2_off,
                                     const QcomCamIcaWarpCfg *ica1_cfg,
                                     QcomCamIpeFrameProcess *out_fp)
{
    if (!mo || !out_fp) return -1;
    ipe_memzero(out_fp, sizeof(*out_fp));
    QcomCamIpeFrameProcessData *d = &out_fp->cmdData;

    d->stripingLibOutAddr       = striping_iova;
    d->iqSettingsAddr           = iq_iova;
    d->cdmBufferAddress         = cdm_scratch_iova;
    d->cdmBufferSize            = cdm_scratch_bytes;
    d->maxNumOfCoresToUse       = 1U; /* Single IPE 680 core on SM8550 */
    d->targetCompletionTimeInNs = target_ns ? target_ns : 0x07F28160U; /* R21 FP +0x1c */
    /* Official Xiaomi 13 cam_packets.bin (4/4 cameras): all cdmProgramArray*Addr fields and
     * fs->cdmProgramArrayIca{1,2}Addr are BYTE OFFSETS relative to cdmProgramArrayBase (+0x20),
     * NOT absolute 32-bit IOVAs! Offsets match live R21 FP +0x24..0x78 and R26 ARR_*. */
    d->cdmProgramArrayBase      = cdm_prog_base_iova;
    if (cdm_prog_base_iova != 0U) {
        d->cdmProgramArrayPreLtmAddr       = 0x0100U;
        d->cdmProgramArrayPostLtmAddr      = 0x0198U;
        d->cdmProgramArrayAnrFullPassAddr  = 0x0D48U;
        d->cdmProgramArrayAnrDc4Addr       = 0x0D80U;
        d->cdmProgramArrayAnrDc16Addr      = 0x0DB8U;
        d->cdmProgramArrayAnrDc64Addr      = 0x0DF0U;
        d->cdmProgramArrayTfFullPassAddr   = 0x0E28U;
        d->cdmProgramArrayTfDc4Addr        = 0x0E60U;
        d->cdmProgramArrayTfDc16Addr       = 0x0E98U;
        d->cdmProgramArrayTfDc64Addr       = 0x0ED0U;
        d->cdmProgramArrayDsxDc4Addr       = 0x0370U;
        d->cdmProgramArrayDsxDc16Addr      = 0x03C0U;
        d->cdmProgramArrayDsxDc64Addr      = 0x0410U;
        d->cdmProgramArrayMfhdrPreLtmAddr  = 0x0248U;
        d->cdmProgramArrayMfhdrPostLtmAddr = 0x02F8U;
        d->cdmProgramArrayLtmMpFullAddr    = 0x0A80U;
        d->cdmProgramArrayLtmMpDc4Addr     = 0x0AB8U;
        d->cdmProgramArrayLtmMpDc16Addr    = 0x0AF0U;
        d->cdmProgramArrayLtmMpDc64Addr    = 0x0B28U;
    }
    d->requestId                = req_id;
    qcom_cam_icp_u64_split(timestamp_ns, &d->timestampLo, &d->timestampHi);
    d->frameOpMode              = (uint32_t)op_mode;
    d->numFrameSetsInBatch      = 1U;

    QcomCamIpeFrameSet *fs = &d->frameSets[0];
    /* Input Full UBWC 4.0 TP10 + DS4/DS16 PD_10 (live Xiaomi 13 R21 FP +0xbc..0xdc: IOVA >> 8) */
    fs->buffers[QCOM_CAM_IPE_IN_FULL].bufferPtr[0]         = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_full.y_data_iova);
    fs->buffers[QCOM_CAM_IPE_IN_FULL].bufferPtr[1]         = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_full.uv_data_iova);
    fs->buffers[QCOM_CAM_IPE_IN_FULL].metadataBufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_full.y_meta_iova);
    fs->buffers[QCOM_CAM_IPE_IN_FULL].metadataBufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_full.uv_meta_iova);
    if (mo->input_ds4.iova != 0U) {
        fs->buffers[QCOM_CAM_IPE_IN_DS4].bufferPtr[0]      = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_ds4.iova);
    }
    if (mo->input_ds16.iova != 0U) {
        fs->buffers[QCOM_CAM_IPE_IN_DS16].bufferPtr[0]     = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->input_ds16.iova);
    }

    /* Parallel zero-copy Linear NV12 IOSurface outputs */
    if (mo->disp_out.enabled) {
        fs->buffers[QCOM_CAM_IPE_OUT_DISPLAY].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->disp_out.y_iova);
        fs->buffers[QCOM_CAM_IPE_OUT_DISPLAY].bufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->disp_out.uv_iova);
    }
    if (mo->video_out.enabled) {
        fs->buffers[QCOM_CAM_IPE_OUT_VIDEO].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->video_out.y_iova);
        fs->buffers[QCOM_CAM_IPE_OUT_VIDEO].bufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->video_out.uv_iova);
    }
    if (mo->app_out.enabled) {
        fs->buffers[QCOM_CAM_IPE_OUT_APP].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->app_out.y_iova);
        fs->buffers[QCOM_CAM_IPE_OUT_APP].bufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->app_out.uv_iova);
    }

    /* Scratch (slot 16); slot 60 (BLTM_STATS) is Bayer-only and omitted on YUV TOPOLOGY_TYPE_DEFAULT! */
    fs->buffers[QCOM_CAM_IPE_IO_SCRATCH].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->scratch_iova);
    if (mo->topology != QCOM_CAM_IPE_TOPO_DEFAULT && mo->ltm_stats_iova != 0U) {
        fs->buffers[QCOM_CAM_IPE_OUT_LTM_STATS].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(mo->ltm_stats_iova);
    }

    /* TNR reference ping-pong ring (only bound when TNR is enabled) */
    if (mo->tnr_enable != 0U && tnr_ring) {
        qcom_cam_ipe_tnr_ring_bind(tnr_ring, fs, NULL);
    }

    /* ICA1 & ICA2 per-frame CDM (relative byte offsets from cdmProgramArrayBase).
     * Golden Xiaomi 13 cam_packets.bin (4/4 cameras) AND hal3_dump leave fs->icaGeoParameters
     * (fp+0x504..0x764) 100% zeroed — ICA geometry is supplied via IpeIQSettings and CDM. */
    (void)ica1_cfg;
    fs->cdmProgramArrayIca1Addr = cdm_ica1_off;
    fs->cdmProgramArrayIca2Addr = cdm_ica2_off;

    return 0;
}

/* ============================================================================
 * 4. BPS 680 Offline Bayer Processor (50MP/32MP/12MP/10MP Stills & 4th Cam)
 * ============================================================================ */

void qcom_cam_bps_calc_bls12(uint16_t bl_10b, uint32_t *out_off18, uint32_t *out_scale_q11)
{
    /* Disassembled Titan 780 BLS 1.2 (bps_ipe_sfe_spec.md §5.1): B = 18-bit (M = 262144). */
    const uint32_t off18 = ipe_clamp_u32((uint32_t)bl_10b << 8, 0U, 262143U);
    uint32_t scale_q11 = 2048U;
    if (262144U > off18) {
        const uint64_t num = 262144ULL * 2048ULL;
        const uint64_t den = (uint64_t)(262144U - off18);
        scale_q11 = (uint32_t)ipe_clamp_u32((uint32_t)(num / den), 0U, 131071U);
    }
    if (out_off18)     *out_off18     = off18;
    if (out_scale_q11) *out_scale_q11 = scale_q11;
}

uint32_t qcom_cam_bps_pack_wb21_gain(uint32_t gain_q10)
{
    /* BPSWB211Titan780 (libisphwsetting.so @ 0x241d0): clamp [0, 32767] << 17 */
    return (ipe_clamp_u32(gain_q10, 0U, 32767U) & 0x7FFFU) << 17;
}

int qcom_cam_bps_emit_cdm(QcomCamCdmBuf *buf, const QcomCamBpsJobCfg *cfg,
                          uint32_t lsc_sel1_iova, uint32_t lsc_sel2_iova,
                          uint32_t gamma_iova, uint8_t lut_bank)
{
    if (!buf || !cfg) return -1;

    /* 1. LSC 4.2 17x13 (0x3660, DMI 0x3608 Sel 1 & Sel 2, 0x374 B = 884 B each) */
    if (lsc_sel1_iova != 0U && lsc_sel2_iova != 0U) {
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, lsc_sel1_iova, 0x374U, 1U, QCOM_CAM_BPS_LSC42_DMI) != 0) return -2;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, lsc_sel2_iova, 0x374U, 2U, QCOM_CAM_BPS_LSC42_DMI) != 0) return -2;
        const uint32_t lsc_en = 1U;
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_LSC42_BASE, &lsc_en, 1U) != 0) return -2;
    }

    /* 2. BLS 1.2 (0x3E60): exact 18-bit offset + Q11 reciprocal scale (OV32C BL=2 -> 0x200 / 0x804) */
    uint32_t bls_off18 = 0U, bls_scale = 2048U;
    const uint16_t avg_bl = (uint16_t)(((uint32_t)cfg->bls_10b[0] + cfg->bls_10b[1] +
                                        cfg->bls_10b[2] + cfg->bls_10b[3] + 2U) >> 2);
    qcom_cam_bps_calc_bls12(avg_bl, &bls_off18, &bls_scale);
    const uint32_t bls_en = 1U;
    const uint32_t bls_regs[2] = { bls_off18, bls_scale };
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_BLS12_BASE, &bls_en, 1U) != 0) return -2;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_BLS12_BASE + 0x08U, bls_regs, 2U) != 0) return -2;

    /* 3. WB 2.1 (0x3860): G, B, R order at 0x3868/0x386C/0x3870 (Q10 << 17) */
    const uint32_t wb_en = 1U;
    const uint32_t wb_regs[3] = {
        qcom_cam_bps_pack_wb21_gain(cfg->wb_gain_q10[0] ? cfg->wb_gain_q10[0] : 1024U),
        qcom_cam_bps_pack_wb21_gain(cfg->wb_gain_q10[1] ? cfg->wb_gain_q10[1] : 1024U),
        qcom_cam_bps_pack_wb21_gain(cfg->wb_gain_q10[2] ? cfg->wb_gain_q10[2] : 1024U),
    };
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_WB21_BASE, &wb_en, 1U) != 0) return -2;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_WB21_BASE + 0x08U, wb_regs, 3U) != 0) return -2;

    /* 4. Demosaic 3.6 (0x4960): directional blend weight a=0.1 -> +102 Q10 */
    const uint32_t dm_en = 1U;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_DEMOSAIC36_BASE, &dm_en, 1U) != 0) return -2;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_DEMOSAIC36_BASE + 0x08U, kBpsDmCfg, 2U) != 0) return -2;

    /* 5. CC 1.4 (0x4B60): GBR order + dynamic Q_FACTOR */
    uint32_t cc_qf = 3U;
    uint32_t cc_regs[5];
    qcom_cam_ipe_compile_cc14(cfg->ccm_rgb_q10, &cc_qf, cc_regs);
    const uint32_t cc_en = 1U;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_CC14_BASE, &cc_en, 1U) != 0) return -2;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_CC14_BASE + 0x08U, cc_regs, 5U) != 0) return -2;

    /* 6. Gamma15 GLUT (0x5260, DMI 0x5208) */
    if (gamma_iova != 0U) {
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_iova, 0x400U, 1U, QCOM_CAM_BPS_GLUT_DMI) != 0) return -2;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_iova, 0x400U, 2U, QCOM_CAM_BPS_GLUT_DMI) != 0) return -2;
        if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, gamma_iova, 0x400U, 3U, QCOM_CAM_BPS_GLUT_DMI) != 0) return -2;
        const uint32_t bank = (uint32_t)(lut_bank & 1U);
        const uint32_t gam_en = 1U;
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_GLUT_BASE - 8U, &bank, 1U) != 0) return -2;
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_GLUT_BASE, &gam_en, 1U) != 0) return -2;
    }

    /* 7. CST 1.2 (0x5460) */
    const uint32_t cst_idx = ((uint32_t)cfg->color_std < 5U) ? (uint32_t)cfg->color_std : 2U;
    const uint32_t cst_en  = 1U;
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_CST12_BASE, &cst_en, 1U) != 0) return -2;
    return qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_BPS_CST12_BASE + 0x08U, kCst12Presets[cst_idx].words, 18U);
}

int qcom_cam_bps_build_config_io(const QcomCamBpsJobCfg *cfg, QcomCamBpsConfigIo *out_cfg)
{
    if (!cfg || !out_cfg || cfg->raw_width == 0U || cfg->raw_height == 0U) return -1;
    ipe_memzero(out_cfg, sizeof(*out_cfg));
    QcomCamBpsConfigIoData *io = &out_cfg->cmdData;

    /* Slot 0: RAW Bayer input */
    QcomCamIcpImageDescriptor *in = &io->images[QCOM_CAM_BPS_IN_RAW];
    in->info.format                 = cfg->raw_format ? cfg->raw_format : QCOM_CAM_ICP_FMT_MIPI_10;
    in->info.dimensions.widthPixels = cfg->raw_width;
    in->info.dimensions.heightLines = cfg->raw_height;
    in->info.bayerOrder             = cfg->bayer_order & 3U;
    in->info.ubwcVersion            = QCOM_CAM_ICP_UBWC_V4;
    in->bufferLayout[0].bufferStride = cfg->raw_stride;
    in->bufferLayout[0].bufferHeight = cfg->raw_height;

    /* Slot 1: Full YUV output */
    QcomCamIcpImageDescriptor *full = &io->images[QCOM_CAM_BPS_OUT_FULL];
    full->info.format                 = cfg->out_format ? cfg->out_format : QCOM_CAM_ICP_FMT_UBWC_TP_10;
    full->info.dimensions.widthPixels = cfg->raw_width;
    full->info.dimensions.heightLines = cfg->raw_height;
    full->info.ubwcVersion            = QCOM_CAM_ICP_UBWC_V4;
    full->bufferLayout[0].bufferStride = cfg->out_y_stride;
    full->bufferLayout[0].bufferHeight = cfg->out_y_scanline;
    full->bufferLayout[1].bufferStride = cfg->out_uv_stride;
    full->bufferLayout[1].bufferHeight = cfg->out_uv_scanline;

    /* Optional DS4 / DS16 / DS64 pyramid outputs (slots 2..4) */
    const uint32_t ds_iovas[3] = { cfg->out_ds4_iova, cfg->out_ds16_iova, cfg->out_ds64_iova };
    for (uint32_t p = 0U; p < 3U; p++) {
        if (ds_iovas[p] != 0U) {
            QcomCamIcpImageDescriptor *ds = &io->images[QCOM_CAM_BPS_OUT_DS4 + p];
            const uint32_t dw = (cfg->raw_width / kBpsDsDiv[p] > 2U) ? (cfg->raw_width / kBpsDsDiv[p]) : 2U;
            const uint32_t dh = (cfg->raw_height / kBpsDsDiv[p] > 2U) ? (cfg->raw_height / kBpsDsDiv[p]) : 2U;
            ds->info.format                 = QCOM_CAM_ICP_FMT_LINEAR_NV12;
            ds->info.dimensions.widthPixels = dw;
            ds->info.dimensions.heightLines = dh;
            ds->info.ubwcVersion            = QCOM_CAM_ICP_UBWC_V4;
            ds->bufferLayout[0].bufferStride = (dw + 63U) & ~63U;
            ds->bufferLayout[0].bufferHeight = dh;
            ds->bufferLayout[1].bufferStride = (dw + 63U) & ~63U;
            ds->bufferLayout[1].bufferHeight = (dh + 1U) >> 1;
        }
    }

    /* Optional BG & BHIST stats (slots 5 & 6) */
    if (cfg->stats_bg_iova != 0U) {
        io->images[QCOM_CAM_BPS_OUT_STATS_BG].info.format      = QCOM_CAM_ICP_FMT_STATS_BG;
        io->images[QCOM_CAM_BPS_OUT_STATS_BG].info.ubwcVersion = QCOM_CAM_ICP_UBWC_V4;
    }
    if (cfg->stats_bhist_iova != 0U) {
        io->images[QCOM_CAM_BPS_OUT_STATS_BHIST].info.format      = QCOM_CAM_ICP_FMT_STATS_BHIST;
        io->images[QCOM_CAM_BPS_OUT_STATS_BHIST].info.ubwcVersion = QCOM_CAM_ICP_UBWC_V4;
    }

    /* Slot 11 (BPS scratch) stays zero (IMAGE_FORMAT_INVALID) in BPS_CONFIG_IO; firmware
     * returns required scratchMemSize in BpsConfigIoResult and host binds IOVA per-frame. */

    io->secureMode    = 0U;
    io->cadlNumPasses = 0U;
    return 0;
}

int qcom_cam_bps_build_frame_process(const QcomCamBpsJobCfg *cfg,
                                     uint32_t req_id, uint64_t timestamp_ns,
                                     uint32_t target_ns,
                                     uint32_t striping_iova, uint32_t iq_iova,
                                     uint32_t cdm_scratch_iova, uint32_t cdm_scratch_bytes,
                                     uint32_t cdm_prog_iova,
                                     QcomCamBpsFrameProcess *out_fp)
{
    if (!cfg || !out_fp) return -1;
    ipe_memzero(out_fp, sizeof(*out_fp));
    QcomCamBpsFrameProcessData *d = &out_fp->cmdData;

    d->maxNumOfCoresToUse       = 1U;
    d->targetCompletionTimeInNs = cfg->is_realtime ? target_ns : 0U;
    d->cdmBufferAddress         = cdm_scratch_iova;
    d->cdmBufferSize            = cdm_scratch_bytes;
    d->iqSettingsAddr           = iq_iova;
    d->stripingLibOutAddr       = striping_iova;
    d->cdmProgramArrayAddr      = cdm_prog_iova;
    d->requestId                = req_id;
    qcom_cam_icp_u64_split(timestamp_ns, &d->timestampLo, &d->timestampHi);
    d->numFrameSetsInBatch      = 1U;

    QcomCamBpsFrameSet *fs = &d->frameSets[0];
    fs->frameBuffers[QCOM_CAM_BPS_IN_RAW].bufferPtr[0]             = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->raw_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_FULL].bufferPtr[0]           = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_y_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_FULL].bufferPtr[1]           = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_uv_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_FULL].metadataBufferPtr[0]   = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_y_meta_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_FULL].metadataBufferPtr[1]   = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_uv_meta_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_DS4].bufferPtr[0]            = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_ds4_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_DS16].bufferPtr[0]           = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_ds16_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_DS64].bufferPtr[0]           = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->out_ds64_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_STATS_BG].bufferPtr[0]       = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->stats_bg_iova);
    fs->frameBuffers[QCOM_CAM_BPS_OUT_STATS_BHIST].bufferPtr[0]    = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->stats_bhist_iova);
    fs->frameBuffers[QCOM_CAM_BPS_IO_SCRATCH].bufferPtr[0]         = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(cfg->scratch_iova);
    return 0;
}

/* ============================================================================
 * 5. SFE 780 Inline 2-Exp / 3-Exp sHDR & XCFA RT-CDM 2.1 Builder
 * ============================================================================ */

int qcom_cam_sfe_emit_shdr_cdm(QcomCamCdmBuf *buf, const QcomCamSfeShdrCfg *cfg)
{
    if (!buf || !cfg || cfg->sfe_idx >= 2U || cfg->width == 0U || cfg->height == 0U) {
        return -1;
    }

    /* SFE0 (0x09E000) / SFE1 (0x0A6000) share paired IFE RT-CDM 2.1 via CHANGE_BASE (0x08)! */
    const uint32_t sfe_base = (cfg->sfe_idx == 0U) ? QCOM_CAM_RT_CDM_BASE_SFE0 : QCOM_CAM_RT_CDM_BASE_SFE1;
    if (qcom_cam_cdm_emit_change_base(buf, sfe_base) != 0) return -2;

    const uint32_t bank = (uint32_t)(cfg->lut_bank & 1U);
    const uint32_t num_exp = (cfg->mode == QCOM_CAM_SFE_MODE_SHDR_3EXP) ? 3U :
                             (cfg->mode == QCOM_CAM_SFE_MODE_SHDR_2EXP) ? 2U : 1U;

    /* 1. SFEXCFADEMUX301 (0x3058): per-exposure black level subtraction & demux */
    const uint32_t demux_regs[4] = {
        1U | ((num_exp & 3U) << 4),
        ((uint32_t)cfg->bls_10b[1] << 16) | (uint32_t)cfg->bls_10b[0],
        ((uint32_t)cfg->bls_10b[3] << 16) | (uint32_t)cfg->bls_10b[2],
        bank,
    };
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_XCFADEMUX_BASE, demux_regs, 4U) != 0) return -2;

    /* 2. SFEXCFAChannelGain151 (0x4860): exposure ratio gain normalization */
    const uint32_t ratio_ls = cfg->exp_ratio_ls_q8 ? cfg->exp_ratio_ls_q8 : 256U;
    const uint32_t ratio_lm = cfg->exp_ratio_lm_q8 ? cfg->exp_ratio_lm_q8 : 256U;
    const uint32_t cg_regs[3] = { 1U, ratio_ls, ratio_lm };
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_XCFACHAINGAIN_BASE, cg_regs, 3U) != 0) return -2;

    /* 3. SFEHDR511 (0x5860) OR SFEXCFARemosaicBin201 (muxed @ 0x5800) */
    if (cfg->mode == QCOM_CAM_SFE_MODE_SHDR_2EXP || cfg->mode == QCOM_CAM_SFE_MODE_SHDR_3EXP) {
        for (uint32_t sel = 0U; sel < 4U; sel++) {
            if (cfg->hdr_lut_iova[sel] != 0U) {
                if (qcom_cam_cdm_emit_dmi(buf, QCOM_CAM_CDM_OP_DMI, cfg->hdr_lut_iova[sel],
                                          0x100U, (uint8_t)(sel + 1U), QCOM_CAM_SFE_HDR511_DMI) != 0) {
                    return -2;
                }
            }
        }
        const uint32_t hdr_bank_regs[2] = { bank, bank };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_HDR511_BASE - 8U, hdr_bank_regs, 2U) != 0) return -2;
        const uint32_t hdr_mod_cfg = 1U | ((num_exp & 3U) << 4);
        const uint32_t hdr_params[4] = {
            hdr_mod_cfg,
            ((uint32_t)(cfg->height - 1U) << 16) | (uint32_t)(cfg->width - 1U),
            ratio_ls,
            (num_exp == 3U) ? ratio_lm : 256U,
        };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_HDR511_BASE, hdr_params, 4U) != 0) return -2;
    } else if (cfg->mode == QCOM_CAM_SFE_MODE_XCFA_REMOSAIC) {
        const uint32_t remosaic_cfg[2] = { 1U | (1U << 8), ((uint32_t)(cfg->height - 1U) << 16) | (uint32_t)(cfg->width - 1U) };
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_HDR511_BASE, remosaic_cfg, 2U) != 0) return -2;
    } else {
        const uint32_t bypass = 0U;
        if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_HDR511_BASE, &bypass, 1U) != 0) return -2;
    }

    /* 4. Optional offline fetch RM0..RM2 (0x0450 / 0x04F0 / 0x0590) for staggered HDR */
    for (uint32_t e = 0U; e < num_exp; e++) {
        if (cfg->rm_iova[e] != 0U) {
            const uint32_t rm_regs[4] = {
                1U,
                cfg->rm_iova[e],
                ((uint32_t)cfg->height << 16) | (uint32_t)cfg->width,
                cfg->rm_stride[e],
            };
            if (qcom_cam_cdm_emit_reg_cont(buf, kSfeRmBases[e], rm_regs, 4U) != 0) return -2;
        }
    }

    /* 5. SFECROP0 (0x5C60) active frame crop */
    const uint32_t crop_regs[3] = {
        1U,
        (uint32_t)(cfg->width - 1U) << 16,
        (uint32_t)(cfg->height - 1U) << 16,
    };
    if (qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_SFE_CROP0_BASE, crop_regs, 3U) != 0) return -2;

    /* 6. Optional per-exposure SFE Bayer RS16 row-sum stats (0x6660 Long, 0x6460 Med, 0x6260 Short) */
    if (cfg->enable_rs_stats) {
        const uint32_t h_num = 8U;
        const uint32_t rgn_h = (cfg->height > 2048U) ? 8U : 4U;
        const uint32_t v_num = ipe_clamp_u32(cfg->height / rgn_h, 1U, 1024U);
        const uint32_t rgn_w = (cfg->width / h_num > 0U) ? (cfg->width / h_num) : 1U;
        for (uint32_t e = 0U; e < num_exp; e++) {
            const uint32_t rs_cfg = 1U | (10U << 8); /* EN=1, CHANNEL_SEL=0 (Y), SHIFT_BITS=10 */
            const uint32_t rs_rgn[3] = {
                0U,
                ((v_num - 1U) << 16) | (h_num - 1U),
                ((rgn_h - 1U) << 16) | (rgn_w - 1U),
            };
            if (qcom_cam_cdm_emit_reg_cont(buf, kSfeRsBases[e], &rs_cfg, 1U) != 0) return -2;
            if (qcom_cam_cdm_emit_reg_cont(buf, kSfeRsBases[e] + 0x08U, rs_rgn, 3U) != 0) return -2;
        }
    }

    return 0;
}

/* ============================================================================
 * 6. Unified IPE 680 / BPS 680 Pure-C Multi-Stripe Generator (libipebpsstriping.so)
 * ============================================================================ */

static uint32_t compute_stripes_generic(uint32_t width, uint32_t line_buf_px,
                                        uint32_t overlap_px, uint32_t align_px,
                                        QcomCamStripeSpan *out_spans, uint32_t max_spans)
{
    if (width == 0U || line_buf_px <= 2U * overlap_px) return 0U;
    if (align_px < 2U) align_px = 2U;

    /* Single-stripe fast path when entire frame width fits inside HW line buffer. */
    if (width <= line_buf_px) {
        if (out_spans && max_spans >= 1U) {
            out_spans[0].in_first      = 0U;
            out_spans[0].in_last       = (uint16_t)(width - 1U);
            out_spans[0].out_first     = 0U;
            out_spans[0].out_last      = (uint16_t)(width - 1U);
            out_spans[0].left_overlap  = 0U;
            out_spans[0].right_overlap = 0U;
            out_spans[0].is_first      = 1U;
            out_spans[0].is_last       = 1U;
            out_spans[0].pad[0]        = 0U;
            out_spans[0].pad[1]        = 0U;
        }
        return 1U;
    }

    const uint32_t max_net = line_buf_px - 2U * overlap_px; /* 240 px IPE / 384 px BPS */
    /* Minimum stripes covering width with balanced even-aligned net widths <= max_net. */
    uint32_t n = (width + max_net - 1U) / max_net;
    if (n < 2U) n = 2U;
    /* Ensure aligned stripe step still respects max_net for all stripes including last! */
    for (;;) {
        const uint32_t raw_step = (width + n - 1U) / n;
        const uint32_t aligned  = ((raw_step + align_px - 1U) / align_px) * align_px;
        if (aligned <= max_net) break;
        n++;
    }

    if (!out_spans) return n;
    if (n > max_spans) return 0U;

    uint32_t cur_x = 0U;
    for (uint32_t i = 0U; i < n; i++) {
        const uint32_t rem_stripes = n - i;
        const uint32_t rem_px      = width - cur_x;
        uint32_t out_w;
        if (rem_stripes == 1U) {
            out_w = rem_px;
        } else {
            uint32_t target = (rem_px + rem_stripes - 1U) / rem_stripes;
            target = ((target + align_px - 1U) / align_px) * align_px;
            if (target > max_net) target = (max_net / align_px) * align_px;
            if (target >= rem_px) target = rem_px - align_px;
            out_w = target;
        }

        const uint32_t out_first = cur_x;
        const uint32_t out_last  = cur_x + out_w - 1U;
        const uint32_t ov_l      = (i == 0U) ? 0U : overlap_px;
        const uint32_t ov_r      = (i + 1U == n) ? 0U : overlap_px;
        const uint32_t in_first  = (out_first > ov_l) ? (out_first - ov_l) : 0U;
        const uint32_t in_last   = (out_last + ov_r < width) ? (out_last + ov_r) : (width - 1U);

        out_spans[i].in_first      = (uint16_t)in_first;
        out_spans[i].in_last       = (uint16_t)in_last;
        out_spans[i].out_first     = (uint16_t)out_first;
        out_spans[i].out_last      = (uint16_t)out_last;
        out_spans[i].left_overlap  = (uint16_t)(out_first - in_first);
        out_spans[i].right_overlap = (uint16_t)(in_last - out_last);
        out_spans[i].is_first      = (uint8_t)(i == 0U ? 1U : 0U);
        out_spans[i].is_last       = (uint8_t)(i + 1U == n ? 1U : 0U);
        out_spans[i].pad[0]        = 0U;
        out_spans[i].pad[1]        = 0U;
        cur_x += out_w;
    }

    return n;
}

/* Official Xiaomi 13 IPE 680 3-pass balanced stripe partition (live-proven 3/3 done_err=0, smmu=0x400
 * on 4000x3000->1920x1080, 4000x3000->2304x1650, and 1920x1440->1920x1080):
 * - P1 (DS4): max_net=200, ov=18 (5 stripes for 1000 px).
 * - P2 (Full): max_net=280, ov_l=28, ov_r=26 (iw <= 334 px <= 336 px line buffer). */
/* Stripes of the DS4 and DS16 passes, from right to left (libipebpsstriping.so 0x32db0 with their format table): 336 columns less
 * 2 x 12 at the edges, outputs in units of 10 columns. */
#define IPE_PASS_DS_NET_PX      310U
#define IPE_PASS_DS_EDGE_PX     18U  /* 12 of the pass and 6 of its filters */
#define IPE_PASS_DS_WM_EDGE_PX  12U
#define IPE_PASS_DS_WM_ALIGN_PX 10U

static uint32_t ipe_split_ds_pass(uint32_t width, QcomCamStripeSpan *spans, uint32_t max_spans)
{
    const uint32_t n = (width > QCOM_CAM_IPE680_LINE_BUF_PX) ? ((width + IPE_PASS_DS_NET_PX - 1U) / IPE_PASS_DS_NET_PX) : 1U;
    if (width == 0U || n > max_spans) return 0U;
    if (spans == NULL) return n;
    uint32_t end = width;
    for (uint32_t i = 0U; i < n; i++) {
        QcomCamStripeSpan *sp = &spans[i];
        ipe_memzero(sp, sizeof(*sp));
        sp->is_last  = (i == 0U) ? 1U : 0U;
        sp->is_first = (i + 1U == n) ? 1U : 0U;
        const uint32_t e = sp->is_last ? (width - 1U) : (end - 1U + IPE_PASS_DS_EDGE_PX);
        uint32_t b = (uint32_t)(((uint64_t)width * (n - 1U - i)) / n), s = 0U;
        if (sp->is_first) {
            b = 0U;
        } else {
            const uint32_t wm = (b / IPE_PASS_DS_WM_ALIGN_PX) * IPE_PASS_DS_WM_ALIGN_PX;
            b &= ~1U;
            s = b - IPE_PASS_DS_EDGE_PX;
            if (wm - IPE_PASS_DS_WM_EDGE_PX < s) s = wm - IPE_PASS_DS_WM_EDGE_PX;
            if (e - s >= QCOM_CAM_IPE680_LINE_BUF_PX) s = (e - QCOM_CAM_IPE680_LINE_BUF_PX + 2U) & ~1U;
            b = s + IPE_PASS_DS_EDGE_PX;
        }
        sp->in_first      = (uint16_t)s;
        sp->in_last       = (uint16_t)e;
        sp->out_first     = (uint16_t)b;
        sp->out_last      = (uint16_t)(end - 1U);
        sp->left_overlap  = (uint16_t)(b - s);
        sp->right_overlap = (uint16_t)(e - sp->out_last);
        end = b;
    }
    return n;
}

static void fill_mnds_1d(QcomCamStripingMnds1d *m, uint32_t in_len, uint32_t out_len,
                         uint32_t stripe_in_first, uint32_t stripe_out_first,
                         uint32_t stripe_out_len, uint16_t overlap)
{
    ipe_memzero(m, sizeof(*m));
    if (in_len == 0U || out_len == 0U || stripe_out_len == 0U) return;
    /* Q21 phase step (Titan 780 MNDS v21 standard fixed-point polyphase accumulator). */
    const uint64_t step_q21 = ((uint64_t)in_len << 21) / (uint64_t)out_len;
    const uint64_t global_pos_q21 = (uint64_t)stripe_out_first * step_q21;
    const int64_t  rel_phase_q21  = (int64_t)global_pos_q21 - (int64_t)((uint64_t)stripe_in_first << 21);

    m->cropParams.enable   = 1;
    m->cropParams.firstOut = (int16_t)stripe_out_first;
    /* Live Xiaomi 13 M14 (PASS/S0/SL 12/12): MNDS cropParams.lastOut is INPUT length - 1
     * (e.g. 0x59f for ph=1440, 0x113 for core_w=276), even for chroma 2:1 (VIDEO_C/DISP_C)! */
    m->cropParams.lastOut  = (int16_t)(in_len - 1U);
    m->phase_init                 = (int32_t)(rel_phase_q21 & 0x1FFFFFLL);
    m->phase_step                 = (uint32_t)step_q21;
    m->en                         = (in_len != out_len) ? 1U : 0U;
    m->input_l                    = (uint16_t)in_len;
    m->output_l                   = (uint16_t)stripe_out_len;
    m->pixel_offset               = (uint16_t)stripe_in_first;
    m->interp_reso                = 3U;
    m->overlap                    = overlap;
}

/* ---- Split of the full pass: libipebpsstriping.so 0x32db0 (stripe count and loop), 0x32550 (targets), 0x53c60 and
 * 0x55690 (input columns of an output range), 0x590f0 (output columns of an input range). The outputs are cut out of
 * the input by their scalers, so that each keeps the aspect ratio of the scene. ---- */
#define IPE_PASS_FULL_EDGE_PX    26U  /* columns lost on an inner stripe edge: 6 + 6 + 4 + 2 + 8 (0x5aad8..0x5ad08) */
#define IPE_PASS_FULL_COUNT_PX   288U /* 336 - 2 x (6 + 18), the usable width for the stripe count (0x32ec8..0x32f08) */
#define IPE_PASS_FULL_HNR_PX     10U  /* more columns lost on an inner edge with HNR on */
#define IPE_STRIPE_MIN_IN_PX     29   /* 0x57934 */
#define IPE_STRIPE_MIN_OUT_PX    6    /* limits +0x1c0, +0x1c2 of the format table */

typedef struct QcomCamIpeScaler {
    uint32_t out_w, out_h;
    uint32_t x, y, w, h;     /* centred part of the input with the aspect ratio of the output */
    uint32_t step_x[2];      /* Q21 luma, chroma */
    uint32_t step_y[2];
    int32_t  align;          /* output columns: 6 for TP10, 2 for the other formats */
} QcomCamIpeScaler;

/* Luma scaler and crop of the display, video and application output in the striping structures; chroma is the next */
static const uint8_t kIpeScalerIdx[3] QCOM_CAM_RO_DATA = {
    QCOM_CAM_IPE_MNDS_IDX_DISP_Y, QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y, QCOM_CAM_IPE_MNDS_IDX_APP_Y };
static const uint8_t kIpeScalerCrop[3] QCOM_CAM_RO_DATA = { 8U, 6U, 10U };

typedef struct QcomCamIpeFullSplit {
    uint32_t          win_x, win_w;                      /* input columns used by the outputs, in units of 8 */
    uint32_t          win_y, win_h;                      /* and rows */
    int               windowed;                          /* the outputs leave out a part of the input */
    uint32_t          hnr_px;                            /* IPE_PASS_FULL_HNR_PX with HNR on */
    uint16_t          out[2][QCOM_CAM_IPE680_MAX_STRIPES][2]; /* output columns of each stripe, first and last */
    QcomCamStripeSpan span[QCOM_CAM_IPE680_MAX_STRIPES]; /* from right to left */
} QcomCamIpeFullSplit;

static void ipe_scaler_init(QcomCamIpeScaler *s, uint32_t in_w, uint32_t in_h, uint32_t out_w, uint32_t out_h,
                            uint32_t format)
{
    s->out_w = out_w;
    s->out_h = out_h;
    s->x = 0U; s->y = 0U; s->w = in_w; s->h = in_h;
    const uint64_t a = (uint64_t)in_h * out_w, b = (uint64_t)in_w * out_h;
    if (a < b) {
        s->w = (uint32_t)((a + out_h - 1U) / out_h);
        s->x = (uint32_t)((b - a) / (2U * (uint64_t)out_h));
    } else if (a > b) {
        s->h = (uint32_t)((b + out_w - 1U) / out_w);
        s->y = (uint32_t)((a - b) / (2U * (uint64_t)out_w));
    }
    for (uint32_t c = 0U; c < 2U; c++) {
        s->step_x[c] = (uint32_t)(((uint64_t)s->w << (21U + c)) / out_w);
        s->step_y[c] = (uint32_t)(((uint64_t)s->h << (21U + c)) / out_h);
    }
    s->align = (format == QCOM_CAM_ICP_FMT_LINEAR_TP_10) ? 6 : 2;
}

/* Multiple of a at or below x; toward zero for the negative columns left of the crop (0x55c3c..0x55c5c). */
static inline int32_t ipe_align_down(int32_t x, int32_t a)
{
    return (x >= 0) ? (x / a) * a : ((x - a + 1) / a) * a;
}

/* Fraction bits of the scaler positions: 3 up to a ratio of 16, one less for every doubling beyond. */
static uint32_t ipe_scaler_reso(uint32_t step)
{
    uint32_t reso = 3U;
    for (uint64_t lim = 16ULL << 21; reso > 0U && step > lim; lim <<= 1) reso--;
    return reso;
}

/* First output column whose position is at or after input column x (0x2ecb0). */
static int32_t ipe_scaler_first(uint32_t step, int32_t x)
{
    if (x < 0) return 0;
    const uint32_t sh = ipe_scaler_reso(step);
    const int64_t pos = (int64_t)x << sh;
    int64_t k = ((int64_t)x << 21) / (int64_t)step;
    if ((((k + 1) * (int64_t)step) >> (21U - sh)) <= pos) k++;
    return (int32_t)(((k * (int64_t)step) >> (21U - sh)) == pos ? k : k + 1);
}

/* Last output column that input columns up to x can produce (0x59990..0x599f4). */
static int32_t ipe_scaler_last(uint32_t step, int32_t x)
{
    if (x < 0) return -1;
    const uint32_t sh = ipe_scaler_reso(step);
    const int64_t n = (int64_t)x + 1;
    const int64_t k = (n << 21) / (int64_t)step;
    return (int32_t)(((((k + 1) * (int64_t)step) >> (21U - sh)) > (n << sh)) ? (k - 1) : k);
}

/* Input column needed by the end of output column o (0x53e00..0x53e38). */
static int32_t ipe_scaler_in_last(uint32_t step, int32_t o)
{
    if (step == (1U << 21)) return o;
    const uint32_t sh = ipe_scaler_reso(step);
    const int64_t p = (int64_t)(o + 1) * step;
    const int64_t q = p >> 21;
    return (int32_t)(((q << sh) == (p >> (21U - sh))) ? (q - 1) : q);
}

static int32_t ipe_scaler_in_first(uint32_t step, int32_t o)
{
    return (int32_t)(((int64_t)o * step) >> 21);
}

/* Last input column of the stripe that ends at output column last[k] (0x53c60). */
static int32_t ipe_split_in_last(const QcomCamIpeScaler *sc, uint32_t nsc, const int32_t *target, const int32_t *last,
                                 int32_t win_x, int32_t win_w, int32_t hnr_px)
{
    int32_t e = 0;
    for (uint32_t k = 0U; k < nsc; k++) {
        if (last[k] < 0) continue;
        const int32_t al = sc[k].align;
        int32_t o = (last[k] - target[k] + 1 < IPE_STRIPE_MIN_OUT_PX) ? (target[k] + IPE_STRIPE_MIN_OUT_PX - 1) : last[k];
        o = (o / al) * al + al - 1;
        if (o > (int32_t)sc[k].out_w - 1) o = (int32_t)sc[k].out_w - 1;
        const int32_t y = ipe_scaler_in_last(sc[k].step_x[0], o);
        const int32_t c = ipe_scaler_in_last(sc[k].step_x[1], o / 2);
        const int32_t x = ipe_align_down(((y > c) ? y : c) + (int32_t)sc[k].x - win_x, 2) + 1;
        if (x > e) e = x;
    }
    if (e >= win_w) e = win_w - 1;
    return ipe_align_down(ipe_align_down(e, 2) + 1 + 14, 2) + 1 + 12 + hnr_px + win_x;
}

/* First input column of the stripe that starts at output column target[k] (0x55690). */
static int32_t ipe_split_in_first(const QcomCamIpeScaler *sc, uint32_t nsc, const int32_t *target, const int32_t *last,
                                  int32_t win_x, int32_t in_w, int32_t hnr_px)
{
    int32_t s = in_w - 1;
    for (uint32_t k = 0U; k < nsc; k++) {
        if (last[k] < 0) continue;
        const int32_t al = sc[k].align;
        const int32_t narrow = (last[k] - target[k] + 1 < IPE_STRIPE_MIN_OUT_PX) ? 1 : 0;
        int32_t e = narrow ? (target[k] + IPE_STRIPE_MIN_OUT_PX - 1) : last[k];
        e = (e / al) * al + al - 1;
        if (e > (int32_t)sc[k].out_w - 1) e = (int32_t)sc[k].out_w - 1;
        int32_t o = (e + 1 - target[k] < IPE_STRIPE_MIN_OUT_PX) ? (e + 1 - IPE_STRIPE_MIN_OUT_PX) : target[k];
        o = (o > 0) ? (o / al) * al : 0;
        const int32_t y = ipe_scaler_in_first(sc[k].step_x[0], o);
        const int32_t c = ipe_scaler_in_first(sc[k].step_x[1], o / 2);
        const int32_t x = ipe_align_down(((y < c) ? y : c) + (int32_t)sc[k].x - win_x, 2);
        if (x < s) s = x;
    }
    if (s < 0) s = 0;
    s = ipe_align_down(s - 14, 2) - 12 - hnr_px + win_x;
    return (s < in_w - 1) ? s : (in_w - 1);
}

/* Output columns of one stripe (0x5cac0, 0x60030): what the usable input columns a..b (relative to the window) give,
 * within the target and what is left. Returns 0 when the stripe has no column of this output. */
static int ipe_split_out(const QcomCamIpeScaler *s, int32_t off, int32_t a, int32_t b, int32_t target, int32_t last,
                         int32_t *out_first, int32_t *out_last)
{
    const int32_t al = s->align, ow = (int32_t)s->out_w, end = off + (int32_t)s->w - 1;
    if (a < off) a += ((off - a) / 2) * 2;
    if (b > end) b -= ((b - end) / 2) * 2;
    int32_t y = ipe_scaler_first(s->step_x[0], a - off);
    int32_t c = ipe_scaler_first(s->step_x[1], a - off) * 2;
    int32_t first = (y > c) ? y : c;
    first += first & 1;
    y = ipe_scaler_last(s->step_x[0], b - off);
    c = (ipe_scaler_last(s->step_x[1], b - off) * 2) | 1;
    int32_t avail = (y < c) ? y : c;
    avail += (avail & 1) - 1;
    int32_t p = (first > target) ? first : target;
    int32_t z = (avail < last) ? avail : last;
    if (z <= p) return 0;
    p = ((p + al - 1) / al) * al;
    z = (ow - 1 > z) ? ((z + 1) / al) * al - 1 : ow - 1;
    if (z - p + 1 < IPE_STRIPE_MIN_OUT_PX) {
        int32_t e = ((p + IPE_STRIPE_MIN_OUT_PX - 1) / al) * al + al - 1;
        if (e > avail) {
            e = (ow - 1 <= avail) ? (ow - 1) : ((avail + 1) / al) * al - 1;
            if (e - p + 1 < IPE_STRIPE_MIN_OUT_PX) {
                p = ((e - (IPE_STRIPE_MIN_OUT_PX - 1)) / al) * al;
                if (p < first) p = ((first + al - 1) / al) * al;
            }
        }
        z = (e < ow - 1) ? e : (ow - 1);
    }
    *out_first = p;
    *out_last  = z;
    return 1;
}

/* The part of the input that holds every output, widened to units of 8. */
static void ipe_split_window(uint32_t in_w, uint32_t in_h, const QcomCamIpeScaler *sc, uint32_t nsc, QcomCamIpeFullSplit *f)
{
    uint32_t x0 = in_w, x1 = 0U, y0 = in_h, y1 = 0U;
    for (uint32_t k = 0U; k < nsc; k++) {
        if (sc[k].x < x0) x0 = sc[k].x;
        if (sc[k].y < y0) y0 = sc[k].y;
        if (sc[k].x + sc[k].w > x1) x1 = sc[k].x + sc[k].w;
        if (sc[k].y + sc[k].h > y1) y1 = sc[k].y + sc[k].h;
    }
    f->windowed = (x0 != 0U || y0 != 0U || x1 != in_w || y1 != in_h) ? 1 : 0;
    x1 = (x1 + 7U) & ~7U;
    y1 = (y1 + 7U) & ~7U;
    f->win_x = x0 & ~7U;
    f->win_y = y0 & ~7U;
    f->win_w = ((x1 < in_w) ? x1 : in_w) - f->win_x;
    f->win_h = ((y1 < in_h) ? y1 : in_h) - f->win_y;
}

/* One direction of an output scaler, luma and chroma: output positions first..last out of the pixels a..b, both relative
 * to the window; off is the start of the crop in the window (0x58610). */
static void ipe_fill_scaler_1d(QcomCamStripingMnds1d *y, QcomCamStripingMnds1d *c, QcomCamStripingCrc1d *crop_y,
                               QcomCamStripingCrc1d *crop_c, const uint32_t step[2], int32_t off, int32_t a,
                               int32_t first, int32_t last)
{
    for (uint32_t i = 0U; i < 2U; i++) {
        QcomCamStripingMnds1d *m = i ? c : y;
        const int32_t o0 = first >> i, o1 = last >> i;
        const int32_t p0 = ipe_scaler_in_first(step[i], o0) + off;
        const int32_t p1 = ipe_scaler_in_last(step[i], o1) + off;
        const int32_t i0 = a + ipe_align_down(p0 - a, 2);
        const int32_t i1 = a + ipe_align_down(p1 - a, 2) + 1;
        const int32_t drop = (p0 > i0) ? 1 : 0;
        ipe_memzero(m, sizeof(*m));
        m->cropParams.enable   = 1;
        m->cropParams.firstOut = (int16_t)(i0 - a);
        m->cropParams.lastOut  = (int16_t)(i1 - a);
        m->phase_init          = (int32_t)((int64_t)(o0 - drop) * step[i] - (int64_t)(i0 - off) * (1LL << 21));
        m->phase_step          = step[i];
        m->en                  = (step[i] != (1U << 21)) ? 1U : 0U;
        m->input_l             = (uint16_t)(i1 - i0 + 1);
        m->output_l            = (uint16_t)(o1 - o0 + drop + 1);
        m->interp_reso         = (uint16_t)ipe_scaler_reso(step[i]);
        /* The extra first position is dropped by the luma scaler and cut off behind the chroma scaler */
        QcomCamStripingCrc1d *crop = i ? crop_c : crop_y;
        crop->enable = 1;
        if (i == 0U) {
            m->drop_first_output = drop;
            crop->firstOut = 0;
            crop->lastOut  = (int16_t)(o1 - o0);
        } else {
            crop->firstOut = (int16_t)drop;
            crop->lastOut  = (int16_t)(o1 - o0 + drop);
        }
    }
}

/* The same for a scaler without output columns or rows in this stripe or pass. */
static void ipe_fill_unscaled_1d(QcomCamStripingMnds1d *y, QcomCamStripingMnds1d *c, QcomCamStripingCrc1d *crop_y,
                                 QcomCamStripingCrc1d *crop_c, uint32_t len)
{
    fill_mnds_1d(y, len, len, 0U, 0U, len, 0U);
    fill_mnds_1d(c, len, len, 0U, 0U, len, 0U);
    crop_y->enable = 1; crop_y->firstOut = 0; crop_y->lastOut = (int16_t)(len - 1U);
    crop_c->enable = 1; crop_c->firstOut = 0; crop_c->lastOut = (int16_t)((len >> 1) - 1U);
}

/* Start of the dithering sequence at a pixel: 30-bit multiplicative generator, one step per two pixels
 * (0x36ae8..0x36d38), seed 25. */
static uint32_t ipe_dither_seed(uint32_t x, uint32_t y)
{
    uint32_t s = 25U;
    uint32_t mul[2] = { 0x0E858601U, 0x2E523085U };
    uint32_t n[2]   = { y / 2U, x / 2U };
    for (uint32_t i = 0U; i < 2U; i++) {
        for (; n[i] != 0U; n[i] >>= 1) {
            if ((n[i] & 1U) != 0U) s = (s * mul[i]) & 0x3FFFFFFFU;
            mul[i] = (mul[i] * mul[i]) & 0x3FFFFFFFU;
        }
    }
    return s;
}

/* Stripes of the full pass, from right to left. Returns their number, 0 when the outputs cannot be covered. */
static uint32_t ipe_split_full_pass(uint32_t in_w, const QcomCamIpeScaler *sc, uint32_t nsc, QcomCamIpeFullSplit *f)
{
    const int32_t lim = (int32_t)QCOM_CAM_IPE680_LINE_BUF_PX;
    uint32_t x0 = in_w, x1 = 0U;
    for (uint32_t k = 0U; k < nsc; k++) {
        if (sc[k].x < x0) x0 = sc[k].x;
        if (sc[k].x + sc[k].w > x1) x1 = sc[k].x + sc[k].w;
    }
    const int32_t win_x = (int32_t)f->win_x, win_w = (int32_t)f->win_w, right = win_x + win_w - 1;

    const int32_t  hnr_px = (int32_t)f->hnr_px;
    const int32_t  edge   = (int32_t)IPE_PASS_FULL_EDGE_PX + hnr_px;
    const uint64_t usable = (f->win_w > QCOM_CAM_IPE680_LINE_BUF_PX) ? (IPE_PASS_FULL_COUNT_PX - 2U * f->hnr_px)
                                                                     : QCOM_CAM_IPE680_LINE_BUF_PX;
    uint32_t n = 1U;
    for (uint32_t k = 0U; k < nsc; k++) {
        const uint64_t step  = sc[k].step_x[0], al = (uint64_t)sc[k].align;
        const uint64_t total = (step + ((uint64_t)f->win_w << 21) - 1U) / step;
        const uint64_t per   = (((usable << 21) / step) / al) * al;
        if (per == 0U) return 0U;
        const uint64_t m = (total + per - 1U) / per;
        if (m > n) n = (uint32_t)((m < QCOM_CAM_IPE680_MAX_STRIPES) ? m : QCOM_CAM_IPE680_MAX_STRIPES);
    }

    /* One more stripe whenever the outputs are not covered (0x33d3c..0x33d88) */
    for (; n <= QCOM_CAM_IPE680_MAX_STRIPES; n++) {
        int32_t last[2] = { 0, 0 };
        for (uint32_t k = 0U; k < nsc; k++) last[k] = (int32_t)sc[k].out_w - 1;
        for (uint32_t i = 0U; i < n; i++) {
            int32_t target[2] = { 0, 0 };
            for (uint32_t k = 0U; k < nsc && i + 1U < n; k++) {
                const int32_t al  = sc[k].align;
                const int64_t pos = (int64_t)x1 - (int64_t)(((uint64_t)(x1 - x0) * (i + 1U) + n - 1U) / n) - (int64_t)sc[k].x;
                int32_t t = (int32_t)(pos * (int64_t)sc[k].out_w / (int64_t)sc[k].w);
                t = (t > 0) ? (t / al) * al : 0;
                if (t > 0 && t < IPE_STRIPE_MIN_OUT_PX) t = (IPE_STRIPE_MIN_OUT_PX / al) * al;
                target[k] = t;
            }
            int32_t e = ipe_split_in_last(sc, nsc, target, last, win_x, win_w, hnr_px);
            int32_t s = ipe_align_down(ipe_split_in_first(sc, nsc, target, last, win_x, (int32_t)in_w, hnr_px), 2);
            e = ipe_align_down(e + 2, 2) - 1;
            if (e - s >= lim) s = ipe_align_down(e - lim + 2, 2);
            if (e - s + 1 <= IPE_STRIPE_MIN_IN_PX) {
                e = ipe_align_down(s + IPE_STRIPE_MIN_IN_PX + 2, 2) - 1;
                if (e > right) e = right;
                if (s > e - IPE_STRIPE_MIN_IN_PX) s = e - IPE_STRIPE_MIN_IN_PX;
                s = ipe_align_down(s, 2);
            }
            const uint8_t is_last = (e >= right) ? 1U : 0U;
            if (is_last) {
                s = ipe_split_in_first(sc, nsc, target, last, win_x, (int32_t)in_w, hnr_px);
                if (s > right - IPE_STRIPE_MIN_IN_PX) s = right - IPE_STRIPE_MIN_IN_PX;
                if (s < win_x) s = win_x;
                s = ipe_align_down(s, 2);
                e = right;
                if (e - s >= lim) s = ipe_align_down(e - lim + 2, 2);
            }
            const uint8_t is_first = (s <= win_x) ? 1U : 0U;
            if (is_first) {
                e = ipe_split_in_last(sc, nsc, target, last, win_x, win_w, hnr_px);
                if (e < win_x + IPE_STRIPE_MIN_IN_PX) e = win_x + IPE_STRIPE_MIN_IN_PX;
                e = ipe_align_down(e + 2, 2) - 1;
                if (e > right) e = right;
                s = win_x;
                if (e - s >= lim) {
                    e = ipe_align_down(s + lim - 2, 2) - 1;
                    if (e > right) e = right;
                }
            }

            QcomCamStripeSpan *sp = &f->span[i];
            ipe_memzero(sp, sizeof(*sp));
            const int32_t a = s + (is_first ? 0 : edge);
            const int32_t b = e - (is_last ? 0 : edge);
            sp->in_first      = (uint16_t)s;
            sp->in_last       = (uint16_t)e;
            sp->out_first     = (uint16_t)a;
            sp->out_last      = (uint16_t)b;
            sp->left_overlap  = (uint16_t)(a - s);
            sp->right_overlap = (uint16_t)(e - b);
            sp->is_first      = is_first;
            sp->is_last       = is_last;

            int open = 0;
            for (uint32_t k = 0U; k < nsc; k++) {
                int32_t p = 0, z = 0;
                if (ipe_split_out(&sc[k], (int32_t)sc[k].x - win_x, a - win_x, b - win_x, target[k], last[k], &p, &z)) {
                    last[k] = p - 1;
                }
                f->out[k][i][0] = (uint16_t)p;
                f->out[k][i][1] = (uint16_t)z;
                if (last[k] > 0) open = 1;
            }
            if (!open) return i + 1U;
        }
    }
    return 0U;
}

uint32_t qcom_cam_ipe_compute_stripes(uint32_t width, uint32_t overlap_px,
                                      int align16, QcomCamStripeSpan *out_spans, uint32_t max_spans)
{
    const uint32_t ov = (overlap_px == 0U) ? QCOM_CAM_IPE680_OVERLAP_FULL_PX : overlap_px;
    return compute_stripes_generic(width, QCOM_CAM_IPE680_LINE_BUF_PX, ov,
                                   align16 ? 16U : 2U, out_spans, max_spans);
}

uint32_t qcom_cam_bps_compute_stripes(uint32_t width, uint32_t overlap_px,
                                      int align16, QcomCamStripeSpan *out_spans, uint32_t max_spans)
{
    const uint32_t ov = (overlap_px == 0U) ? QCOM_CAM_BPS680_OVERLAP_PX : overlap_px;
    return compute_stripes_generic(width, QCOM_CAM_BPS680_LINE_BUF_PX, ov,
                                   align16 ? 16U : 2U, out_spans, max_spans);
}

static void calc_scaled_stripe_span(const QcomCamStripeSpan *sp, uint32_t pw, uint32_t out_w,
                                    uint32_t *out_s0, uint32_t *out_s1)
{
    uint32_t s0 = sp->is_first ? 0U : (((uint32_t)sp->out_first * out_w) / pw);
    uint32_t s1 = sp->is_last  ? out_w : ((((uint32_t)sp->out_last + 1U) * out_w) / pw);
    /* Keep interior stripe boundaries 2-pixel aligned for NV12 4:2:0 chroma continuity. */
    if (!sp->is_first) s0 &= ~1U;
    if (!sp->is_last)  s1 &= ~1U;
    if (s1 <= s0) {
        s0 = ((uint32_t)sp->out_first * out_w) / pw;
        s1 = (((uint32_t)sp->out_last + 1U) * out_w) / pw;
        if (s1 <= s0 && s0 < out_w) s1 = s0 + 1U;
    }
    if (s1 > out_w) s1 = out_w;
    *out_s0 = s0;
    *out_s1 = s1;
}

typedef struct QcomCamIpeStillStripes {
    uint16_t        in_w;
    uint16_t        in_h;
    uint16_t        out_w;
    uint16_t        out_h;
    uint32_t        format;
    uint8_t         stripes[3]; /* DS16, DS4, Full */
    const uint16_t *data;
} QcomCamIpeStillStripes;

#include "QcomCamIpeStillStripes.h"
#include "QcomCamIpeLinearStripes.h"

static const QcomCamIpeStillStripes *ipe_find_still_stripes(uint32_t in_w, uint32_t in_h, uint32_t out_w,
                                                            uint32_t out_h, uint32_t format)
{
    if (format == QCOM_CAM_ICP_FMT_LINEAR_P010) format = QCOM_CAM_ICP_FMT_LINEAR_NV12; /* the same stripes */
    for (uint32_t i = 0U; i < (uint32_t)(sizeof(kIpeStillStripes) / sizeof(kIpeStillStripes[0])); i++) {
        const QcomCamIpeStillStripes *t = &kIpeStillStripes[i];
        if (t->in_w == in_w && t->in_h == in_h && t->out_w == out_w && t->out_h == out_h && t->format == format) {
            return t;
        }
    }
    return NULL;
}

int qcom_cam_ipe_output_supported(uint32_t in_w, uint32_t in_h, uint32_t out_w, uint32_t out_h, uint32_t format)
{
    if (out_w <= in_w && out_h <= in_h) return 1;
    return (ipe_find_still_stripes(in_w, in_h, out_w, out_h, format) != NULL) ? 1 : 0;
}

/* Copy ref (NULL = zeros), then put in the changed half words of one record. Returns the next record. */
static const uint16_t *ipe_unpack_record(const uint16_t *rec, const void *ref, void *dst, uint32_t bytes)
{
    if (ref) memcpy(dst, ref, bytes);
    uint16_t *h = (uint16_t *)dst;
    const uint32_t n = rec[0];
    for (uint32_t i = 0U; i < n; i++) h[rec[1U + 2U * i]] = rec[2U + 2U * i];
    return &rec[1U + 2U * n];
}

static const QcomCamIpeStillStripes *ipe_find_linear_stripes(uint32_t in_w, uint32_t in_h, uint32_t out_w,
                                                             uint32_t out_h, uint32_t format, uint32_t anr_off)
{
    if (format == QCOM_CAM_ICP_FMT_LINEAR_P010) format = QCOM_CAM_ICP_FMT_LINEAR_NV12; /* the same stripes */
    for (uint32_t i = 0U; i < QCOM_CAM_IPE_LINEAR_SIZES; i++) {
        const QcomCamIpeStillStripes *t = &kIpeLinearStripes[anr_off ? 1U : 0U][i];
        if (t->in_w == in_w && t->in_h == in_h && t->out_w == out_w && t->out_h == out_h && t->format == format) {
            return t;
        }
    }
    return NULL;
}

int qcom_cam_ipe_linear_supported(uint32_t in_w, uint32_t in_h, uint32_t out_w, uint32_t out_h, uint32_t format)
{
    return (ipe_find_linear_stripes(in_w, in_h, out_w, out_h, format, 0U) != NULL) ? 1 : 0;
}

/* Fixed point with 30 fraction bits, 0..1 */
static uint32_t ipe_mul_q30(uint32_t a, uint32_t b)
{
    return (uint32_t)(((uint64_t)a * b + (1ULL << 29)) >> 30);
}

static uint32_t ipe_pow_q30(uint32_t v, uint32_t n)
{
    uint32_t r = 1U << 30;
    while (n-- != 0U) r = ipe_mul_q30(r, v);
    return r;
}

/* v to the power num / (4 x den) */
static uint32_t ipe_pow_frac_q30(uint32_t v, uint32_t num, uint32_t den)
{
    const uint32_t root4 = (uint32_t)ipe_isqrt64(ipe_isqrt64((uint64_t)v << 30) << 30);
    const uint32_t want  = ipe_pow_q30(root4, num);
    uint32_t lo = 0U, hi = 1U << 30;
    while (hi - lo > 1U) {
        const uint32_t mid = (lo + hi) / 2U;
        if (ipe_pow_q30(mid, den) <= want) lo = mid; else hi = mid;
    }
    return hi;
}

/* The three encodings of NRFV4 0x79590, 0..1 to 0..1 */
static uint32_t ipe_tone_encode_q30(uint32_t curve, uint32_t light)
{
    const uint32_t one = 1U << 30;
    uint64_t v = light;
    if (curve == QCOM_CAM_STILL_TONE_SQRT) return (uint32_t)ipe_isqrt64(v << 30); /* 0x2be8c16c0 */
    if (curve == QCOM_CAM_STILL_TONE_BT709) {
        /* 0x2be9c1850: 4.5 x up to 0.018, then 1.099 x^0.45 - 0.099 */
        if (light < 19327353U) return (uint32_t)((v * 9U) / 2U);
        return (uint32_t)((((uint64_t)ipe_pow_frac_q30(light, 9U, 5U) * 1099U) / 1000U) - 106300441U);
    }
    /* 0x2be9c1800: 12.92 x up to 0.0031308, then 1.055 x^(1/2.4) - 0.055. NRFV4 multiplies the decoded light by
     * 0.991124 (0x79cac). */
    v = (v * 1000000U) / 991124U;
    if (v >= one) return one;
    if (v < 3361671U) return (uint32_t)((v * 1292U) / 100U);
    return (uint32_t)((((uint64_t)ipe_pow_frac_q30((uint32_t)v, 5U, 3U) * 1055U) / 1000U) - 59055800U);
}

void qcom_cam_ipe_tone_knots(QcomCamSensorId sensor_id, uint32_t ife_gamma, uint32_t curve, uint16_t out_knots[257])
{
    uint32_t lut[IFE780_GAMMA151_ENTRIES];
    if (!out_knots) return;
    qcom_cam_ife780_pack_gamma151_lut(sensor_id, ife_gamma, lut);
    /* IFE output of the ends of segment i, 12 bits */
    #define IFE_LO(i) (lut[(i)] & 0xFFFU)
    #define IFE_HI(i) ((lut[(i)] + (lut[(i)] >> 12)) & 0xFFFU)
    for (uint32_t k = 0U; k < 257U; k++) {
        /* Knot k is the 10-bit code 4k. Its light is the middle of the range the IFE curve gives this code to. */
        const uint32_t code = 4U * k * 4095U;
        uint32_t lo = 0U, hi = 256U << 16;
        for (uint32_t i = 0U; i < 256U; i++) {
            const uint32_t y0 = IFE_LO(i) * 1023U, y1 = IFE_HI(i) * 1023U;
            if (y1 < code) lo = (i + 1U) << 16;
            else if (y0 < code) lo = (i << 16) + (uint32_t)(((uint64_t)(code - y0) << 16) / (y1 - y0));
        }
        for (uint32_t i = 256U; i-- > 0U;) {
            const uint32_t y0 = IFE_LO(i) * 1023U, y1 = IFE_HI(i) * 1023U;
            if (y0 > code) hi = i << 16;
            else if (y1 > code) hi = (i << 16) + (uint32_t)(((uint64_t)(code - y0) << 16) / (y1 - y0));
        }
        const uint32_t light = (k == 0U) ? 0U : ((lo + hi) / 2U) << 6;
        const uint32_t v = (uint32_t)(((uint64_t)ipe_tone_encode_q30(curve, light) * 1023U + (1ULL << 29)) >> 30);
        out_knots[k] = (uint16_t)((v > 1023U) ? 1023U : v);
    }
    #undef IFE_LO
    #undef IFE_HI
}

void qcom_cam_ipe_tone_cv12(uint32_t curve, uint32_t regs[9])
{
    if (!regs || curve != QCOM_CAM_STILL_TONE_SRGB) return;
    /* Inverse of the matrix at NRFV4 0x2be9c1820: Y = 132 / 1024 + 0.869754 (0.299 R + 0.587 G + 0.114 B) in Q8, Cb and
     * Cr as in the full range block */
    regs[0] = QCOM_CAM_STILL_SRGB_PEDESTAL10 << 21;
    regs[1] = 67U | (131U << 16);
    regs[2] = 25U;
}

static int ipe_unpack_still_stripes(const QcomCamStripingCfg *cfg, const QcomCamIpeStillStripes *t,
                                    uint8_t *out_buf, uint32_t cap_bytes,
                                    uint32_t *out_total_bytes, uint32_t *out_full_stripes)
{
    const uint32_t hdr_bytes = ((uint32_t)sizeof(QcomCamIpeStripingOutMultiFrame) + 7U) & ~7U;
    const uint32_t stripes   = (uint32_t)t->stripes[0] + t->stripes[1] + t->stripes[2];
    const uint32_t total     = hdr_bytes + stripes * (uint32_t)sizeof(QcomCamIpeStripingOutStripe);
    if (out_total_bytes)  *out_total_bytes  = total;
    const uint32_t passes    = (t->stripes[1] != 0U) ? 3U : 1U;
    if (out_full_stripes) *out_full_stripes = t->stripes[passes - 1U];
    if (cap_bytes < total) return -3;

    ipe_memzero(out_buf, total);
    QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)(void *)out_buf;
    mf->recalculate         = 1U;
    mf->formats[0U]         = (int16_t)((cfg->video_width != 0U) ? cfg->out_format : 0U);
    mf->formats[1U]         = (int16_t)cfg->out_format;
    mf->formats[19U]        = 10;
    mf->formats[20U]        = 10;
    mf->numStripesUsed      = (uint16_t)stripes;
    mf->numStripesMax       = (uint16_t)((stripes < 22U) ? 22U : stripes);
    mf->totalSize           = total;
    mf->stripingOutSize     = total;
    mf->frame.numPassesUsed = passes;
    const uint32_t mf_end   = hdr_bytes + (uint32_t)mf->numStripesMax * (uint32_t)sizeof(QcomCamIpeStripingOutStripe);
    mf->stripingOutMultiFrameOffset = mf_end;
    mf->stripingOutOffset[0]        = mf_end;

    const uint16_t *rec = ipe_unpack_record(t->data, NULL, mf->ispConfig, sizeof(mf->ispConfig));
    const QcomCamIpeStripingOutPass   *prev_p = NULL;
    const QcomCamIpeStripingOutStripe *prev_s = NULL;
    QcomCamIpeStripingOutStripe *st = (QcomCamIpeStripingOutStripe *)(void *)(out_buf + hdr_bytes);
    for (uint32_t k0 = 0U; k0 < passes; k0++) {
        const uint32_t p = k0 + 3U - passes; /* 0, 1, 2: 1/16, quarter and full size */
        QcomCamIpeStripingOutPass *pp = &mf->frame.passes[k0];
        rec    = ipe_unpack_record(rec, prev_p, pp, (uint32_t)sizeof(*pp));
        prev_p = pp;
        /* Radius scale and ANR ellipse as for the other surfaces, which use the 1920x1440 capture by default */
        const uint32_t pw = cfg->in_width / kIpePassDivs3[p];
        uint32_t radius_cfg = 0x002E0000U | (p * 4U);
        QcomCamIpeLnrEllipse lnr;
        ipe_memzero(&lnr, sizeof(lnr));
        const int anr_on    = (cfg->linear == 0U || cfg->anr_off == 0U) ? 1 : 0;
        const int lnr_tuned = (anr_on && cfg->lnr_scale[0] != 0U && cfg->lnr_scale[1] != 0U) ? 1 : 0;
        if (cfg->radius_by_size != 0U) {
            uint32_t r_scale = 0U, r_shift = 0U;
            const uint32_t down = 4U * (2U - p);
            qcom_cam_ipe_radius_scale(cfg->in_width, cfg->in_height, &r_scale, &r_shift);
            radius_cfg = (r_scale << 16) | ((r_shift > down) ? (r_shift - down) : 0U);
        }
        if (lnr_tuned) {
            qcom_cam_ipe_lnr_ellipse(pw, (cfg->in_height + kIpePassDivs3[p] - 1U) / kIpePassDivs3[p],
                                     cfg->lnr_scale[0], cfg->lnr_scale[1], &lnr);
            const int64_t y = lnr.start_y + (((int64_t)lnr.step_y * pp->lineRange[0][0]) >> 1);
            *(uint32_t *)(void *)(pp->anrPassParams + 0x0CU) = (uint32_t)(int32_t)y;
        }
        *(uint32_t *)(void *)(pp->module1d + 0x190U) = radius_cfg;
        *(uint32_t *)(void *)(pp->module1d + 0x19CU) = radius_cfg;
        const int32_t anr_base = (p == 0U) ? (int32_t)0xFFE77756U : (int32_t)0xFFCEC284U;
        const int32_t anr_step = (pw > 0U) ? (int32_t)(((int64_t)(-anr_base) * 2) / (int64_t)pw) : 0;
        for (uint32_t k = 0U; k < t->stripes[k0]; k++, st++) {
            rec    = ipe_unpack_record(rec, prev_s, st, (uint32_t)sizeof(*st));
            prev_s = st;
        }
        for (uint32_t k = 1U; k <= t->stripes[k0]; k++) {
            QcomCamIpeStripingOutStripe *q = st - k;
            const uint32_t in_first = q->pixelRange[0][0];
            const uint32_t anr_off  = (in_first == 0U) ? 0U : (in_first + 6U);
            if (anr_on) {
                *(uint32_t *)(void *)(q->anrStripeParams + 0x0CU) =
                    lnr_tuned ? (uint32_t)(int32_t)((((int64_t)anr_off - lnr.center_x) * lnr.step_x + 1) >> 1)
                              : (uint32_t)(anr_base + (int32_t)anr_off * anr_step);
            }
            if (lnr_tuned) {
                *(uint32_t *)(void *)(q->anrStripeParams + 0x1CU) = *(const uint32_t *)(const void *)(pp->anrPassParams + 0x0CU);
            }
            if (cfg->linear == 0U) *(uint32_t *)(void *)(q->asf + 0x04U) = radius_cfg;
            *(uint32_t *)(void *)(q->tailMid + 0x028U) = radius_cfg;
            *(uint32_t *)(void *)(q->tailMid + 0x034U) = radius_cfg;
        }
    }
    return 0;
}

int qcom_cam_ipe_build_striping_blob(const QcomCamStripingCfg *cfg,
                                     uint8_t *out_buf, uint32_t cap_bytes,
                                     uint32_t *out_total_bytes, uint32_t *out_full_stripes)
{
    if (!cfg || !out_buf || cfg->in_width == 0U || cfg->in_height == 0U) return -1;
    if (cfg->disp_width > cfg->in_width || cfg->disp_height > cfg->in_height) {
        const QcomCamIpeStillStripes *t = cfg->linear
            ? ipe_find_linear_stripes(cfg->in_width, cfg->in_height, cfg->disp_width, cfg->disp_height,
                                      cfg->out_format, cfg->anr_off)
            : ipe_find_still_stripes(cfg->in_width, cfg->in_height, cfg->disp_width, cfg->disp_height,
                                     cfg->out_format);
        if (!t || cfg->num_passes != 3U) return -4;
        return ipe_unpack_still_stripes(cfg, t, out_buf, cap_bytes, out_total_bytes, out_full_stripes);
    }

    if (cfg->num_passes == 3U && (cfg->video_width > cfg->in_width || cfg->video_height > cfg->in_height)) return -4;

    const uint32_t passes = (cfg->num_passes == 3U) ? 3U : ((cfg->num_passes == 4U) ? 4U : 1U);
    const uint32_t *divs  = (passes == 3U) ? kIpePassDivs3 : kIpePassDivs;
    const uint32_t full_pass_idx = (passes == 3U) ? 2U : 0U;
    const uint32_t ov_px  = cfg->lightweight_ipe ? QCOM_CAM_IPE680_OVERLAP_LIGHT_PX
                                                 : QCOM_CAM_IPE680_OVERLAP_FULL_PX;
    /* When ICA performs 90/270 deg portrait rotation, output horizontal dimension is rotated W_out! */
    const uint32_t full_w = cfg->ica_rotation_en
                                ? (cfg->out_width ? cfg->out_width : cfg->in_height)
                                : (cfg->out_width ? cfg->out_width : cfg->in_width);
    const uint32_t full_h = cfg->ica_rotation_en
                                ? (cfg->out_height ? cfg->out_height : cfg->in_width)
                                : (cfg->out_height ? cfg->out_height : cfg->in_height);

    const uint32_t vid_fmt = cfg->video_format ? cfg->video_format : cfg->out_format;

    /* Three passes: the split and the scaler settings of the official library */
    const int official = (passes == 3U) ? 1 : 0;
    QcomCamIpeScaler    sc[2];
    uint32_t            nsc = 0U;
    QcomCamIpeFullSplit split;
    QcomCamStripeSpan  *spans = split.span;
    ipe_memzero(sc, sizeof(sc));
    ipe_scaler_init(&sc[0], full_w, full_h, cfg->disp_width ? cfg->disp_width : full_w,
                    cfg->disp_height ? cfg->disp_height : full_h, cfg->out_format);
    nsc = 1U;
    if (cfg->video_width != 0U && cfg->video_height != 0U) {
        ipe_scaler_init(&sc[1], full_w, full_h, cfg->video_width, cfg->video_height, vid_fmt);
        nsc = 2U;
    }
    ipe_split_window(full_w, full_h, sc, nsc, &split);
    split.hnr_px = (official && cfg->hnr != 0U) ? IPE_PASS_FULL_HNR_PX : 0U;
    if (!official) {
        split.win_x = 0U; split.win_y = 0U; split.win_w = full_w; split.win_h = full_h; split.windowed = 0;
    }
    const uint32_t wx = split.win_x, wy = split.win_y, ww = split.win_w, wh = split.win_h;
    const int windowed = split.windowed;

    uint32_t pass_stripes[4] = { 0U, 0U, 0U, 0U };
    uint32_t total_stripes   = 0U;
    for (uint32_t p = 0U; p < passes; p++) {
        const uint32_t pw = (full_w / divs[p] > 2U) ? (full_w / divs[p]) : 2U;
        const uint32_t p_ov = (p == full_pass_idx) ? ov_px : 16U;
        const uint32_t ns = (official && p == full_pass_idx)
                                ? ipe_split_full_pass(pw, sc, nsc, &split)
                                : official
                                      ? ipe_split_ds_pass(pw, NULL, QCOM_CAM_IPE680_MAX_STRIPES)
                                      : qcom_cam_ipe_compute_stripes(pw, p_ov,
                                                                     cfg->ubwc_output ? 1 : 0, NULL, 0U);
        if (ns == 0U || ns > QCOM_CAM_IPE680_MAX_STRIPES) return -2;
        pass_stripes[p] = ns;
        total_stripes  += ns;
    }

    /* Golden Xiaomi 13 hal3_dump aligns the first IpeStripingLibOutStripe to 8 B (0x3268,
     * after sizeof(MultiFrame)=0x3264 + 4 B pad) and encodes both pass offsets relative to
     * `pass` itself:
     *   formatsArrayOffset = offsetof(pass[p]) - offsetof(formats)  (subtracted from pass!)
     *   stripesArrayOffset = stripe_cursor     - offsetof(pass[p])  (added to pass!) */
    const uint32_t hdr_bytes   = ((uint32_t)sizeof(QcomCamIpeStripingOutMultiFrame) + 7U) & ~7U;
    const uint32_t total_bytes = hdr_bytes + total_stripes * (uint32_t)sizeof(QcomCamIpeStripingOutStripe);
    if (out_total_bytes)  *out_total_bytes  = total_bytes;
    if (out_full_stripes) *out_full_stripes = pass_stripes[full_pass_idx];
    if (cap_bytes < total_bytes) return -3;

    ipe_memzero(out_buf, total_bytes);
    QcomCamIpeStripingOutMultiFrame *mf = (QcomCamIpeStripingOutMultiFrame *)out_buf;
    mf->recalculate    = 1U;
    /* Live Xiaomi 13 M14 MFFMT (0x000..0x035): formats = [20, 20, 0..0, 10, 10, 0..0]. */
    const uint32_t out_fmt = cfg->out_format ? cfg->out_format : QCOM_CAM_ICP_FMT_LINEAR_NV12;
    mf->formats[0U]  = (int16_t)((official && nsc < 2U) ? 0U : (vid_fmt ? vid_fmt : out_fmt));
    mf->formats[1U]  = (int16_t)out_fmt;
    mf->formats[19U] = 10;
    mf->formats[20U] = 10;
    mf->numStripesUsed = (uint16_t)total_stripes;
    mf->numStripesMax  = (uint16_t)((passes == 3U && total_stripes < 22U) ? 22U : total_stripes); /* R27 ISTR max=22 */
    mf->totalSize      = total_bytes;
    mf->frame.numPassesUsed = passes;
    mf->stripingOutSize     = total_bytes;
    if (passes == 3U) {
        /* mf->ispConfig (+0x2fa4): sizes and windows of the four pyramid levels, the outputs and their scalers */
        uint32_t *ic = (uint32_t *)(void *)mf->ispConfig;
        ic[0x000U / 4U] = windowed ? 0x0101U : 0U;
        ic[0x004U / 4U] = 8U;
        ic[0x008U / 4U] = 8U;
        ic[0x024U / 4U] = full_w; ic[0x028U / 4U] = full_h;
        ic[0x02CU / 4U] = wx;     ic[0x030U / 4U] = wy;     ic[0x034U / 4U] = ww; ic[0x038U / 4U] = wh;
        ic[0x03CU / 4U] = full_w; ic[0x040U / 4U] = full_h;
        ic[0x044U / 4U] = wx;     ic[0x048U / 4U] = wy;     ic[0x04CU / 4U] = ww; ic[0x050U / 4U] = wh;
        /* Q16; every level is a quarter of the one above, the sizes of whole levels and windows rounded up to even */
        uint32_t lx = wx << 16, ly = wy << 16;
        uint32_t lf[2] = { full_w, full_h }, lwin[2] = { ww, wh };
        for (uint32_t l = 0U; l < 4U; l++) {
            for (uint32_t k = 0U; k < 2U; k++) {
                uint32_t *q = &ic[(0x054U + l * 0x18U + k * 0x60U) / 4U];
                q[0] = (lwin[0] != lf[0]) ? ((full_w << 16) >> (2U * l)) : (lf[0] << 16);
                q[1] = (lwin[1] != lf[1]) ? ((full_h << 16) >> (2U * l)) : (lf[1] << 16);
                q[2] = lx;            q[3] = ly;
                q[4] = lwin[0] << 16; q[5] = lwin[1] << 16;
            }
            lx /= 4U; ly /= 4U;
            for (uint32_t k = 0U; k < 2U; k++) {
                lf[k]   = (((lf[k] + 3U) / 4U) + 1U) & ~1U;
                lwin[k] = (((lwin[k] + 3U) / 4U) + 1U) & ~1U;
            }
        }
        for (uint32_t k = 0U; k < 2U; k++) {
            uint32_t *q = &ic[(0x114U + k * 0x48U) / 4U];
            if (nsc > 1U) {
                q[0] = full_w; q[1] = full_h; q[2] = sc[1].x; q[3] = sc[1].y; q[4] = sc[1].w; q[5] = sc[1].h;
            }
            q[6] = full_w; q[7] = full_h; q[8] = sc[0].x; q[9] = sc[0].y; q[10] = sc[0].w; q[11] = sc[0].h;
        }
        for (uint32_t k = 0U; k < nsc; k++) {
            uint32_t *q = &ic[((k == 0U) ? 0x280U : 0x26CU) / 4U];
            q[0] = (sc[k].step_x[0] != (1U << 21) || sc[k].step_y[0] != (1U << 21)) ? 1U : 0U;
            q[1] = sc[k].step_x[0];
            q[2] = sc[k].step_y[0];
            q[3] = ipe_scaler_reso(sc[k].step_x[0]);
            q[4] = ipe_scaler_reso(sc[k].step_y[0]);
        }
        /* M14 (+0x324c): hdr_bytes (0x3268) + numStripesMax (22) * sizeof(Stripe) (0x8F8) = 0xF7B8 */
        const uint32_t mf_end_off = hdr_bytes + (uint32_t)mf->numStripesMax * (uint32_t)sizeof(QcomCamIpeStripingOutStripe);
        mf->stripingOutMultiFrameOffset = mf_end_off;
        mf->stripingOutOffset[0]        = mf_end_off;
    }

    uint32_t stripe_cursor = hdr_bytes;

    for (uint32_t p = 0U; p < passes; p++) {
        const uint32_t is_full = (p == full_pass_idx) ? 1U : 0U;
        const uint32_t pw = (full_w / divs[p] > 2U) ? (full_w / divs[p]) : 2U;
        const uint32_t ph = (p == full_pass_idx) ? full_h : (((full_h + divs[p] - 1U) / divs[p] + 1U) & ~1U);
        const uint32_t p_ov_cur = is_full ? ov_px : 16U;
        const uint32_t ns = (official && is_full)
                                ? ipe_split_full_pass(pw, sc, nsc, &split)
                                : official
                                      ? ipe_split_ds_pass(pw, spans, QCOM_CAM_IPE680_MAX_STRIPES)
                                      : qcom_cam_ipe_compute_stripes(pw, p_ov_cur,
                                                                     cfg->ubwc_output ? 1 : 0,
                                                                     spans, QCOM_CAM_IPE680_MAX_STRIPES);
        QcomCamIpeStripingOutPass *pp = &mf->frame.passes[p];
        const uint32_t pass_off = (uint32_t)((uintptr_t)pp - (uintptr_t)mf);
        pp->numStripes         = (uint16_t)ns;
        pp->right_stripe_count = (passes == 3U) ? 1 : (int16_t)((ns > 1U) ? (ns - 1U) : 0U); /* R23/M18: 1 on all 3 passes */
        pp->stripesArrayOffset = stripe_cursor - pass_off;
        pp->formatsArrayOffset = pass_off - (uint32_t)offsetof(QcomCamIpeStripingOutMultiFrame, formats);
        /* Authentic live Xiaomi 13 M14 PASS: LTMDCEnable=0, LTMIPEnable=0 (+0x2d4). */
        pp->LTMDCEnable        = 0;
        pp->LTMIPEnable        = 0;
        /* The part of this pass the outputs use: only the full pass is cut */
        const uint32_t px = is_full ? wx : 0U, py = is_full ? wy : 0U;
        const uint32_t pww = is_full ? ww : pw, pwh = is_full ? wh : ph;
        const uint32_t pyl = py + pwh - 1U;
        {
            uint32_t *zw = (uint32_t *)(void *)pp->zoomWindow;
            const uint32_t zoom = (windowed && p > 0U) ? 1U : 0U;
            zw[0x04U / 4U] = (pwh << 16) | pww;
            zw[0x0CU / 4U] = (pww << 16) | py;
            zw[0x10U / 4U] = (zoom << 16) | pwh;
            if (zoom != 0U) {
                zw[0x00U / 4U] = (py << 16) | px;
                zw[0x08U / 4U] = (px << 16) | 1U;
                zw[0x14U / 4U] = (py << 16) | px;
                zw[0x18U / 4U] = (pwh << 16) | pww;
                zw[0x1CU / 4U] = 1U;
            }
        }
        /* LTM grid of 12 x 9 cells over the pass, of at least 27 x 27 */
        const uint32_t cell_w = (pw > 12U * 27U) ? ((pw + 11U) / 12U) : 27U;
        const uint32_t cell_h = (ph > 9U * 27U) ? ((ph + 8U) / 9U) : 27U;
        const uint32_t inv_cell = 65536U / cell_w, inv_cell_h = 65536U / cell_h;

        /* Radius scale of ASF and the MFHDR blocks, and the ANR ellipse of this pass. The defaults are the values
         * of the 1920x1440 capture. */
        uint32_t radius_cfg = 0x002E0000U | (p * 4U);
        QcomCamIpeLnrEllipse lnr;
        ipe_memzero(&lnr, sizeof(lnr));
        const int lnr_tuned = (passes == 3U && cfg->lnr_scale[0] != 0U && cfg->lnr_scale[1] != 0U) ? 1 : 0;
        if (passes == 3U && cfg->radius_by_size != 0U) {
            uint32_t r_scale = 0U, r_shift = 0U;
            qcom_cam_ipe_radius_scale(pw, ph, &r_scale, &r_shift);
            radius_cfg = (((r_scale < 127U) ? r_scale : 127U) << 16) | r_shift;
        }
        uint32_t hnr_scale = 0U, hnr_shift = 0U;
        if (official && cfg->hnr != 0U && pw > 4U && ph > 4U) {
            /* The radius of HNR ends two pixels before the corner; 7-bit scale */
            qcom_cam_ipe_radius_scale(pw - 4U, ph - 4U, &hnr_scale, &hnr_shift);
            if (hnr_scale > 127U) hnr_scale = 127U;
        }
        if (lnr_tuned) {
            qcom_cam_ipe_lnr_ellipse(pw, (full_h + divs[p] - 1U) / divs[p], cfg->lnr_scale[0], cfg->lnr_scale[1], &lnr);
        }

        const int32_t  anr_y_base  = (p == 0U) ? (int32_t)0xFFEC0049U : ((p == 1U) ? (int32_t)0xFFD78292U : (int32_t)0xFFD7749BU);
        const uint32_t anr_start_y = (uint32_t)(lnr_tuned ? (lnr.start_y + (int32_t)(((int64_t)lnr.step_y * py) >> 1))
                                                          : (anr_y_base + (int32_t)py * (int32_t)((-(int64_t)anr_y_base * 2) / (int64_t)ph)));

        /* Rows of the pass before (a quarter in size): ports 14, 15 (LTM) and 2 (noise reduction) */
        uint32_t anr_y[3] = { 0U, 0U, 0U };
        const uint32_t prev_rows  = (p > 0U && passes == 3U) ? ((((full_h + divs[p - 1U] - 1U) / divs[p - 1U]) + 1U) & ~1U) : 1U;
        const int      to_bottom  = (pyl + 1U >= ph) ? 1 : 0;
        const uint32_t ltm_y0     = (py != 0U) ? ((py - 4U) / 4U) : 0U;
        const uint32_t ltm_y1     = ((pyl + 1U) / 4U < prev_rows) ? ((pyl + 1U) / 4U) : (prev_rows - 1U);
        const uint32_t anr_y_pad  = (py != 0U) ? 8U : 0U;
        const uint32_t anr_y_g0   = (py - anr_y_pad) / 4U;
        const uint32_t anr_y_dc4  = to_bottom ? (prev_rows - 1U - anr_y_g0) : (((pwh + anr_y_pad + 3U) / 4U) | 1U);
        const uint32_t anr_y_g1   = (anr_y_g0 + anr_y_dc4 < prev_rows) ? (anr_y_g0 + anr_y_dc4) : (prev_rows - 1U);
        if (passes == 3U) {
            /* Official Xiaomi 13 R23/M18 3-pass module1d & anrPassParams (verified bit-for-bit) */
            const uint32_t ph1 = pwh - 1U;
            const uint32_t phc1 = (pwh > 1U) ? ((pwh >> 1) - 1U) : 0U;
            uint32_t *pm = (uint32_t *)(void *)pp->module1d;
            pm[0x024U / 4U] = 1U;
            pm[0x028U / 4U] = ph1 << 16;
            pm[0x03CU / 4U] = (ph1 << 16) | 1U;
            pm[0x040U / 4U] = 0x0002FFFFU;
            pm[0x044U / 4U] = 0x00180000U;
            pm[0x048U / 4U] = 1U;
            pm[0x04CU / 4U] = ph1 << 16;
            pm[0x054U / 4U] = 1U;
            pm[0x058U / 4U] = phc1 << 16;
            pm[0x0F8U / 4U] = cell_h << 16;
            pm[0x0FCU / 4U] = ((py / cell_h) << 16) | inv_cell_h;
            pm[0x100U / 4U] = ((((py % cell_h) * inv_cell_h) & 0xFFFFU) << 16) | (py % cell_h);
            pm[0x108U / 4U] = (0U - (py / 2U)) << 16;
            pm[0x10CU / 4U] = (0U - (py / 4U)) << 16;
            pm[0x110U / 4U] = 0x00020000U;
            pm[0x114U / 4U] = 0x00020000U;
            pm[0x118U / 4U] = 1U;
            pm[0x120U / 4U] = 1U;
            pm[0x154U / 4U] = 0x001B0000U;
            pm[0x158U / 4U] = 0x0000097BU;
            pm[0x160U / 4U] = (py - 4U * ltm_y0) << 16;
            pm[0x164U / 4U] = (p > 0U) ? (pyl - 4U * ltm_y0) : 0U;
            pm[0x16CU / 4U] = 0x00010000U;
            pm[0x190U / 4U] = radius_cfg;
            pm[0x19CU / 4U] = radius_cfg;
            if (p < 2U) {
                *(uint32_t *)(void *)(pp->zoomWindow + 0x18U) = (ph << 16) | pw;
            }
            /* anrPassParams (+0x1fc..+0x213) */
            if (p > 0U) {
                anr_y[0] = py;
                anr_y[1] = (anr_y_pad << 16) | anr_y_dc4;
                anr_y[2] = (py << 16) | (pwh + anr_y_pad - 1U);
                *(uint32_t *)(void *)(pp->anrPassParams + 0x00U) = anr_y[0];
                *(uint32_t *)(void *)(pp->anrPassParams + 0x04U) = anr_y[1];
                *(uint32_t *)(void *)(pp->anrPassParams + 0x08U) = anr_y[2];
            }
            *(uint32_t *)(void *)(pp->anrPassParams + 0x0CU) =
                anr_start_y;
            if (p == 2U) {
                *(uint32_t *)(void *)(pp->anrPassParams + 0x10U) = (py << 16) | 1U;
            }
            *(uint32_t *)(void *)(pp->anrPassParams + 0x14U) = pyl;
        }

        const uint32_t disp_on = (is_full && cfg->disp_width > 0U && cfg->disp_height > 0U) ? 1U : 0U;
        const uint32_t vid_on  = (is_full && cfg->video_width > 0U && cfg->video_height > 0U) ? 1U : 0U;
        const uint32_t app_on  = (is_full && cfg->app_width > 0U && cfg->app_height > 0U) ? 1U : 0U;
        const uint32_t disp_w = disp_on ? cfg->disp_width   : pw;
        const uint32_t disp_h = disp_on ? cfg->disp_height  : ph;
        const uint32_t vid_w  = vid_on  ? cfg->video_width  : pw;
        const uint32_t vid_h  = vid_on  ? cfg->video_height : ph;
        const uint32_t app_w  = app_on  ? cfg->app_width    : disp_w;
        const uint32_t app_h  = app_on  ? cfg->app_height   : disp_h;

        /* Authentic DWARF DIE 0x29afe layout: lineRange[42][2] ([port][0]=firstLine, [port][1]=lastLine).
         * Exact R23 3-pass active ports:
         *   P0 (DS16): 0, 26, 28(0..1), 31(0..9), 32(0..1), 33, 34
         *   P1 (DS4):  0, 2(prev), 14(prev), 15(prev), 26, 28, 31, 32, 33, 34
         *   P2 (FULL): 0, 2(prev), 14(prev), 15(prev), 20(disp), 21(vid/app), 28, 29, 31, 32 */
        pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][0] = (uint16_t)py;
        pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][1] = (uint16_t)pyl;
        if (passes == 3U) {
            if (p > 0U) {
                pp->lineRange[2U][0]  = (uint16_t)anr_y_g0; pp->lineRange[2U][1]  = (uint16_t)anr_y_g1;
                pp->lineRange[14U][0] = (uint16_t)ltm_y0;   pp->lineRange[14U][1] = (uint16_t)ltm_y1;
                pp->lineRange[15U][0] = (uint16_t)ltm_y0;   pp->lineRange[15U][1] = (uint16_t)ltm_y1;
            }
            if (p < 2U) {
                pp->lineRange[26U][1] = (uint16_t)(ph - 1U);
                pp->lineRange[33U][1] = (uint16_t)(ph - 1U);
                pp->lineRange[34U][1] = (uint16_t)(ph - 1U);
            } else {
                pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1]  = disp_on ? (uint16_t)(disp_h - 1U) : 0U;
                pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] = vid_on  ? (uint16_t)(vid_h  - 1U) : 0U;
                pp->lineRange[29U][1] = app_on ? (uint16_t)(app_h - 1U) : (vid_on ? (uint16_t)(vid_h - 1U) : 0U);
            }
            pp->lineRange[28U][1] = 1U;
            pp->lineRange[31U][1] = 9U;
            pp->lineRange[32U][1] = 1U;
        } else {
            pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1]   = disp_on ? (uint16_t)(disp_h - 1U) : 0U;
            pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1]  = vid_on  ? (uint16_t)(vid_h  - 1U) : 0U;
            pp->lineRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][1]    = app_on  ? (uint16_t)(app_h  - 1U) : 0U;
        }

        if (official) {
            /* Rows: every output of the full pass cuts its part out of the window */
            for (uint32_t k = 0U; k < 3U; k++) {
                const uint32_t mi = kIpeScalerIdx[k], ci = kIpeScalerCrop[k];
                if (is_full && k < nsc) {
                    ipe_fill_scaler_1d(&pp->mndsPass[mi], &pp->mndsPass[mi + 1U], &pp->cropPass[ci], &pp->cropPass[ci + 1U],
                                       sc[k].step_y, (int32_t)(sc[k].y - py), 0, 0, (int32_t)sc[k].out_h - 1);
                } else {
                    ipe_fill_unscaled_1d(&pp->mndsPass[mi], &pp->mndsPass[mi + 1U], &pp->cropPass[ci],
                                         &pp->cropPass[ci + 1U], pwh);
                }
            }
            pp->cropPass[13U].enable = 1; pp->cropPass[13U].lastOut = (int16_t)(pwh - 1U);
        } else if (is_full) {
            const uint32_t on[3]  = { disp_on, vid_on, app_on };
            const uint32_t len[3] = { disp_h, vid_h, app_h };
            for (uint32_t k = 0U; k < 3U; k++) {
                if (on[k] == 0U) continue;
                const uint32_t mi = kIpeScalerIdx[k], ci = kIpeScalerCrop[k];
                const uint32_t len_c = (len[k] > 1U) ? (len[k] >> 1) : 1U;
                pp->cropPass[ci].enable = 1;      pp->cropPass[ci].lastOut      = (int16_t)(len[k] - 1U);
                pp->cropPass[ci + 1U].enable = 1; pp->cropPass[ci + 1U].lastOut = (int16_t)(len_c - 1U);
                fill_mnds_1d(&pp->mndsPass[mi],      ph, len[k], 0U, 0U, len[k], 0U);
                fill_mnds_1d(&pp->mndsPass[mi + 1U], ph, len_c,  0U, 0U, len_c,  0U);
            }
            pp->cropPass[13U].enable = 1; pp->cropPass[13U].lastOut = (int16_t)(ph - 1U);
        }

        QcomCamIpeStripingOutStripe *s_arr = (QcomCamIpeStripingOutStripe *)(out_buf + stripe_cursor);
        uint32_t wm26_end = pw;
        for (uint32_t s = 0U; s < ns; s++) {
            QcomCamIpeStripingOutStripe *st = &s_arr[s];
            /* From right to left with three passes: the first stripe has is_last, the last one is_first */
            const QcomCamStripeSpan *sp = &spans[s];

            uint32_t disp_s0 = sp->out_first, disp_s1 = (uint32_t)sp->out_last + 1U;
            uint32_t vid_s0  = sp->out_first, vid_s1  = (uint32_t)sp->out_last + 1U;
            uint32_t app_s0  = sp->out_first, app_s1  = (uint32_t)sp->out_last + 1U;
            if (is_full && official) {
                disp_s0 = split.out[0][s][0]; disp_s1 = (uint32_t)split.out[0][s][1] + 1U;
                vid_s0  = split.out[1][s][0]; vid_s1  = (uint32_t)split.out[1][s][1] + 1U;
                calc_scaled_stripe_span(sp, pw, app_w,  &app_s0,  &app_s1);
            } else if (is_full) {
                calc_scaled_stripe_span(sp, pw, disp_w, &disp_s0, &disp_s1);
                calc_scaled_stripe_span(sp, pw, vid_w,  &vid_s0,  &vid_s1);
                calc_scaled_stripe_span(sp, pw, app_w,  &app_s0,  &app_s1);
            }

            /* Columns of the pass before (a quarter in size), as for the rows of the pass */
            const uint32_t prev_cols  = (p > 0U && passes == 3U) ? ((full_w / divs[p - 1U] > 2U) ? (full_w / divs[p - 1U]) : 2U) : 1U;
            const uint32_t s_in0 = sp->in_first, s_in1 = sp->in_last, s_iw = s_in1 - s_in0 + 1U;
            const int      to_right   = (s_in1 + 1U >= pw) ? 1 : 0;
            /* What HNR leaves for the modules behind it */
            const uint32_t h_in0 = s_in0 + ((is_full && !sp->is_first) ? split.hnr_px : 0U);
            const uint32_t h_in1 = s_in1 - ((is_full && !sp->is_last) ? split.hnr_px : 0U);
            const uint32_t ltm_x0     = sp->is_first ? ((s_in0 != 0U) ? ((s_in0 - 4U) / 4U) : 0U) : ((h_in0 + 15U) / 4U);
            const uint32_t ltm_x1     = to_right ? (prev_cols - 1U)
                                        : (sp->is_last ? ((s_in1 + 1U) / 4U) : ((h_in1 - 14U) / 4U));
            const uint32_t anr_x_in   = sp->is_first ? s_in0 : (s_in0 + 4U);
            const uint32_t anr_x_pad  = sp->is_first ? ((s_in0 != 0U) ? 8U : 0U) : ((anr_x_in & 7U) + 4U);
            const uint32_t anr_x_g0   = (((s_in0 - anr_x_pad) / 4U) / 10U) * 10U;
            const uint32_t anr_x_left = (s_in0 - anr_x_pad) / 4U - anr_x_g0;
            const uint32_t anr_x_raw  = anr_x_left + (s_iw + anr_x_pad + 3U) / 4U;
            const uint32_t anr_x_dc4  = to_right ? (anr_x_raw - 1U) : (anr_x_raw | 1U);
            const uint32_t anr_x_g1   = ((anr_x_g0 + anr_x_dc4 + 9U) / 10U) * 10U - 1U;
            /* Port 26 writes the DS4 pass in units of 10 columns */
            const uint32_t wm26_x0    = sp->is_first ? 0U
                                        : ((s_in0 + IPE_PASS_DS_WM_EDGE_PX + IPE_PASS_DS_WM_ALIGN_PX - 1U) / IPE_PASS_DS_WM_ALIGN_PX) *
                                              IPE_PASS_DS_WM_ALIGN_PX;
            const uint32_t wm26_x1    = wm26_end - 1U;

            st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][0] = sp->in_first;
            st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][1] = sp->in_last;
            if (is_full) {
                if (disp_on) {
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0] = (uint16_t)disp_s0;
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1] = (uint16_t)((disp_s1 > 0U) ? (disp_s1 - 1U) : 0U);
                }
                if (vid_on) {
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0] = (uint16_t)vid_s0;
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] = (uint16_t)((vid_s1 > 0U) ? (vid_s1 - 1U) : 0U);
                    if (passes == 3U) {
                        st->pixelRange[29U][0] = st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0];
                        st->pixelRange[29U][1] = st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1];
                    }
                }
                if (app_on) {
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][0] = (uint16_t)app_s0;
                    st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][1] = (uint16_t)((app_s1 > 0U) ? (app_s1 - 1U) : 0U);
                }
            } else if (passes == 3U) {
                /* Official Xiaomi 13 R23 P0/P1 (verified 10/10 bit-exact & live-proven done_err=0!):
                 * ports 26 & 33 are core output [out_first, out_last], port 34 is padded +/-2 px;
                 * port 2 is floor_10(in_first/4)..ceil_10(in_last/4+1)-1, ports 14/15 are in/4 +/- 4. */
                const uint32_t o0 = sp->out_first, o1 = sp->out_last;
                st->pixelRange[26U][0] = (uint16_t)wm26_x0;
                st->pixelRange[26U][1] = (uint16_t)wm26_x1;
                st->pixelRange[33U][0] = (uint16_t)o0;
                st->pixelRange[33U][1] = (uint16_t)o1;
                st->pixelRange[34U][0] = (uint16_t)((sp->is_first || p == 0U) ? o0 : (o0 - 2U));
                st->pixelRange[34U][1] = (uint16_t)((sp->is_last || p == 0U) ? o1 : (o1 + 2U));
                st->pixelRange[28U][1] = 1023U;
                st->pixelRange[32U][1] = 255U;
            } else {
                st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0] = sp->out_first;
                st->pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1] = sp->out_last;
            }
            /* Authentic live Xiaomi 13 M14 S0/SL (+0x0a8): stripe[0]={is_first,is_last}, stripe[1]={0,0}. */
            st->stripe[0][0]        = sp->is_first;
            st->stripe[0][1]        = sp->is_last;
            st->stripe[1][0]        = 0U;
            st->stripe[1][1]        = 0U;
            st->tfWorkWindowInStart = 0U; /* R23: 0 when TF is disabled */
            const uint32_t iw = (uint32_t)(sp->in_last - sp->in_first + 1U);
            const uint32_t h_iw = h_in1 - h_in0 + 1U;
            const uint32_t ltm_w = (passes == 3U && h_iw > ((sp->is_first ? 0U : 16U) + (sp->is_last ? 0U : 16U)))
                                       ? (h_iw - (sp->is_first ? 0U : 16U) - (sp->is_last ? 0U : 16U))
                                       : h_iw;
            st->ltm_rgb_in_width    = ltm_w;
            if (passes == 3U) {
                /* Official Xiaomi 13 R23 3-pass per-stripe module1d, anrStripeParams, asf, qos, tailMid
                 * (verified 7/7 stripes bit-exact on R23 1920x1440!) */
                const uint32_t ip_s = sp->is_first ? s_in0 : (h_in0 + 16U);
                const uint32_t ip_c = ip_s / cell_w;
                const uint32_t ip_d = ip_s % cell_w;
                const uint32_t ip_p = (ip_d * inv_cell) & 0xFFFFU;
                if (p > 0U) {
                    st->pixelRange[2U][0]  = (uint16_t)anr_x_g0; st->pixelRange[2U][1]  = (uint16_t)anr_x_g1;
                    st->pixelRange[14U][0] = (uint16_t)ltm_x0;   st->pixelRange[14U][1] = (uint16_t)ltm_x1;
                    st->pixelRange[15U][0] = (uint16_t)ltm_x0;   st->pixelRange[15U][1] = (uint16_t)ltm_x1;
                }
                if (p == 2U) {
                    st->pixelRange[28U][1] = 1023U;
                    st->pixelRange[32U][1] = 255U;
                }
                st->qosIPEcounter = iw * pwh;
                st->mfhdr_ltm_rgb_in_width = 1U;
                /* Stripe module1d (+0x0ac..+0x287): verified 10/10 bit-exact on Xiaomi 13 M14 P0/P1/P2. */
                uint32_t *sm = (uint32_t *)(void *)st->module1d;
                const uint32_t cw_s = (uint32_t)(sp->out_last - sp->out_first + 1U);
                const uint32_t p2_base_ov = (p == 2U) ? ((sp->is_first ? 0U : IPE_PASS_FULL_EDGE_PX) + (sp->is_last ? 0U : IPE_PASS_FULL_EDGE_PX)) : 0U;
                const uint32_t m28_w = (p == 2U && h_iw > p2_base_ov) ? (h_iw - p2_base_ov) : cw_s;
                const uint32_t m28_1 = (m28_w > 0U) ? (m28_w - 1U) : 0U;
                const uint32_t right_ext_3c = (ltm_w > 0U) ? (ltm_w - 1U) : 0U;
                const uint32_t right_ext_4c = sp->is_first ? right_ext_3c : (ltm_w + 3U);
                const uint32_t right_ext_58 = (sp->is_first && sp->is_last) ? (ltm_w - 1U)
                                              : ((sp->is_first || sp->is_last) ? (ltm_w + 2U) : (ltm_w + 6U));
                sm[0x024U / 4U] = 1U;
                sm[0x028U / 4U] = m28_1 << 16;
                sm[0x03CU / 4U] = (right_ext_3c << 16) | 1U;
                sm[0x040U / 4U] = sp->is_first ? 0x0001FFFFU : 0x00010001U;
                sm[0x044U / 4U] = 0x00180000U;
                sm[0x048U / 4U] = 1U;
                sm[0x04CU / 4U] = (right_ext_4c << 16) | (sp->is_first ? 0U : 4U);
                sm[0x054U / 4U] = 1U;
                sm[0x058U / 4U] = (right_ext_58 >> 1) << 16;
                sm[0x0F8U / 4U] = cell_w << 16;
                sm[0x0FCU / 4U] = (ip_c << 16) | inv_cell;
                sm[0x100U / 4U] = (ip_p << 16) | ip_d;
                sm[0x110U / 4U] = 0x00020000U;
                sm[0x114U / 4U] = 0x00020000U;
                sm[0x118U / 4U] = 1U;
                sm[0x120U / 4U] = 1U;
                sm[0x154U / 4U] = 0x001B0000U;
                sm[0x158U / 4U] = 0x0000097BU;
                sm[0x108U / 4U] = (0U - (px / 2U)) << 16;
                sm[0x10CU / 4U] = (0U - (px / 4U)) << 16;
                if (p > 0U) {
                    sm[0x160U / 4U] = (ip_s - 4U * ltm_x0) << 16;
                    sm[0x164U / 4U] = (sp->is_last ? s_in1 : (h_in1 - 16U)) - 4U * ltm_x0;
                }
                /* anrStripeParams (+0x288..+0x2d3): the columns of this pass and of the pass before that the noise
                 * reduction reads; the DS4 columns start on a multiple of 8 pixels (anr_x_pad). */
                if (p > 0U) {
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x00U) = (anr_x_left << 16) | anr_x_in;
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x04U) = (anr_x_pad << 16) | anr_x_dc4;
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x08U) = (s_in0 << 16) | (s_iw + anr_x_pad - 1U);
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x34U) = 1U;
                } else {
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x00U) = anr_x_in;
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x08U) = s_in0 << 16;
                }
                const int32_t anr_base = (p == 0U) ? (int32_t)0xFFE77756U : (int32_t)0xFFCEC284U;
                const int32_t anr_step = (pw > 0U) ? (int32_t)(((int64_t)(-anr_base) * 2) / (int64_t)pw) : 0;
                const uint32_t anr_off = sp->is_first ? s_in0 : (s_in0 + 6U);
                *(uint32_t *)(void *)(st->anrStripeParams + 0x0CU) =
                    lnr_tuned ? (uint32_t)(int32_t)((((int64_t)anr_off - lnr.center_x) * lnr.step_x + 1) >> 1)
                              : (uint32_t)(anr_base + (int32_t)anr_off * anr_step);
                if (p > 0U) {
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x10U) = anr_y[0];
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x14U) = anr_y[1];
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x18U) = anr_y[2];
                }
                *(uint32_t *)(void *)(st->anrStripeParams + 0x1CU) = anr_start_y;
                *(uint32_t *)(void *)(st->anrStripeParams + 0x20U) = ipe_dither_seed(anr_off, py);
                if (p < 2U) {
                    const uint32_t wm26_pad = sp->is_first ? 0U : (wm26_x0 - s_in0 - IPE_PASS_DS_WM_EDGE_PX);
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x2CU) = wm26_pad << 16;
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x30U) = wm26_x1 - wm26_x0 + wm26_pad;
                    *(uint32_t *)(void *)(st->anrStripeParams + 0x38U) = wm26_x0;
                }
                *(uint32_t *)(void *)(st->anrStripeParams + 0x3CU) = iw / 2U;
                *(uint32_t *)(void *)(st->anrStripeParams + 0x40U) = pwh / 2U;
                *(uint32_t *)(void *)(st->anrStripeParams + 0x44U) = iw;
                *(uint32_t *)(void *)(st->anrStripeParams + 0x48U) = pwh;
                /* asf (+0x3a4..+0x3c3): exact radial distance verified 10/10 stripes on R23 (0 LSB) */
                if (hnr_scale != 0U) {
                    /* rnr_out: centre distance x and y, its square, scale and shift; face_horizontal_offset;
                     * sLibModUpscaler: input half size, output size */
                    const uint32_t h_edge = (p == 0U) ? 0U : (is_full ? 6U : 12U);
                    const uint32_t h_x  = s_in0 + (sp->is_first ? 0U : h_edge);
                    const uint32_t h_w  = s_in1 - (sp->is_last ? 0U : h_edge) - h_x + 1U;
                    const int32_t  h_dx = (int32_t)h_x - (int32_t)(pw / 2U), h_dy = (int32_t)py - (int32_t)(ph / 2U);
                    *(uint32_t *)(void *)(st->hnr + 0x00U) = (((uint32_t)h_dy & 0xFFFFU) << 16) | ((uint32_t)h_dx & 0xFFFFU);
                    *(uint32_t *)(void *)(st->hnr + 0x04U) = (uint32_t)(h_dx * h_dx + h_dy * h_dy);
                    *(uint32_t *)(void *)(st->hnr + 0x08U) = (hnr_scale << 16) | hnr_shift;
                    *(uint32_t *)(void *)(st->hnr + 0x0CU) = h_x;
                    *(uint32_t *)(void *)(st->hnr + 0x10U) = h_w / 2U;
                    *(uint32_t *)(void *)(st->hnr + 0x14U) = pwh / 2U;
                    *(uint32_t *)(void *)(st->hnr + 0x18U) = h_w;
                    *(uint32_t *)(void *)(st->hnr + 0x1CU) = pwh;
                }
                const uint32_t asf_x = sp->is_first ? s_in0 : (h_in0 + 18U);
                const int32_t  asf_dx = (int32_t)asf_x - (int32_t)(pw / 2U);
                const int32_t  asf_dy = (int32_t)py - (int32_t)(ph / 2U);
                *(uint32_t *)(void *)(st->asf + 0x00U) = (py << 16) | asf_x;
                *(uint32_t *)(void *)(st->asf + 0x04U) = radius_cfg;
                *(uint32_t *)(void *)(st->asf + 0x08U) = (uint32_t)(asf_dx * asf_dx + asf_dy * asf_dy);
                *(uint32_t *)(void *)(st->asf + 0x0CU) = (((uint32_t)asf_dy & 0xFFFFU) << 16) |
                                                         ((uint32_t)asf_dx & 0xFFFFU);
                const uint32_t asf_ov = (sp->is_first ? 0U : 18U) + (sp->is_last ? 0U : 18U);
                const uint32_t asf_w = (h_iw > asf_ov) ? (h_iw - asf_ov) : ltm_w;
                *(uint32_t *)(void *)(st->asf + 0x10U) = asf_w / 2U;
                *(uint32_t *)(void *)(st->asf + 0x14U) = pwh / 2U;
                *(uint32_t *)(void *)(st->asf + 0x18U) = asf_w;
                *(uint32_t *)(void *)(st->asf + 0x1CU) = pwh;
                /* tailMid (+0x7c4..+0x86f): mfhdr_mac, dsx, LtmMultiPass */
                *(uint32_t *)(void *)(st->tailMid + 0x004U) = 0x00010000U;
                if (!sp->is_first) {
                    *(uint32_t *)(void *)(st->tailMid + 0x018U) = 1U;
                    *(uint32_t *)(void *)(st->tailMid + 0x01CU) = 1U;
                }
                *(uint32_t *)(void *)(st->tailMid + 0x028U) = radius_cfg;
                *(uint32_t *)(void *)(st->tailMid + 0x034U) = radius_cfg;
                *(uint32_t *)(void *)(st->tailMid + 0x040U) = (0U - (px / 2U)) << 16;
                *(uint32_t *)(void *)(st->tailMid + 0x044U) = (0U - (px / 4U)) << 16;
                *(uint32_t *)(void *)(st->tailMid + 0x060U) = (0U - (py / 2U)) << 16;
                *(uint32_t *)(void *)(st->tailMid + 0x064U) = (0U - (py / 4U)) << 16;
                *(uint32_t *)(void *)(st->tailMid + 0x048U) = 0x00020000U;
                *(uint32_t *)(void *)(st->tailMid + 0x04CU) = 0x00020000U;
                *(uint32_t *)(void *)(st->tailMid + 0x050U) = 1U;
                *(uint32_t *)(void *)(st->tailMid + 0x058U) = 1U;
                *(uint32_t *)(void *)(st->tailMid + 0x068U) = 0x00020000U;
                *(uint32_t *)(void *)(st->tailMid + 0x06CU) = 0x00020000U;
                *(uint32_t *)(void *)(st->tailMid + 0x070U) = 1U;
                *(uint32_t *)(void *)(st->tailMid + 0x078U) = 1U;
                *(uint32_t *)(void *)(st->tailMid + 0x0A0U) = (ip_s << 16) | ((p == 0U) ? 0x0100U : ((p == 1U) ? 0x0101U : 0x0001U));
                *(uint32_t *)(void *)(st->tailMid + 0x0A4U) =
                    (p == 0U) ? 0U : ((((uint32_t)(st->pixelRange[14U][1] - st->pixelRange[14U][0] + 1U)) << 16) | py);
                *(uint32_t *)(void *)(st->tailMid + 0x0A8U) = ltm_w;
            }

            wm26_end = wm26_x0;

            const uint32_t core_w = (uint32_t)(sp->out_last - sp->out_first + 1U);
            if (official) {
                for (uint32_t k = 0U; k < 3U; k++) {
                    const uint32_t mi = kIpeScalerIdx[k], ci = kIpeScalerCrop[k];
                    if (is_full && k < nsc && split.out[k][s][1] > split.out[k][s][0]) {
                        ipe_fill_scaler_1d(&st->mndsStripe[mi], &st->mndsStripe[mi + 1U], &st->cropStripe[ci],
                                           &st->cropStripe[ci + 1U], sc[k].step_x, (int32_t)(sc[k].x - px),
                                           (int32_t)(sp->out_first - px), split.out[k][s][0], split.out[k][s][1]);
                    } else {
                        ipe_fill_unscaled_1d(&st->mndsStripe[mi], &st->mndsStripe[mi + 1U], &st->cropStripe[ci],
                                             &st->cropStripe[ci + 1U], core_w);
                    }
                }
                st->cropStripe[13U].lastOut = (int16_t)(core_w - 1U);
            } else if (is_full) {
                const uint32_t on[3]  = { disp_on, vid_on, app_on };
                const uint32_t len[3] = { (disp_s1 > disp_s0) ? (disp_s1 - disp_s0) : 1U,
                                          (vid_s1  > vid_s0)  ? (vid_s1  - vid_s0)  : 1U,
                                          (app_s1  > app_s0)  ? (app_s1  - app_s0)  : 1U };
                for (uint32_t k = 0U; k < 3U; k++) {
                    if (on[k] == 0U) continue;
                    const uint32_t mi = kIpeScalerIdx[k], ci = kIpeScalerCrop[k];
                    const uint32_t len_c = (len[k] > 1U) ? (len[k] >> 1) : 1U;
                    const uint32_t in_w  = (k == 2U) ? len[k] : core_w;
                    st->cropStripe[ci].enable = 1;      st->cropStripe[ci].lastOut      = (int16_t)(len[k] - 1U);
                    st->cropStripe[ci + 1U].enable = 1; st->cropStripe[ci + 1U].lastOut = (int16_t)(len_c - 1U);
                    fill_mnds_1d(&st->mndsStripe[mi],      in_w, len[k], 0U, 0U, len[k], 0U);
                    fill_mnds_1d(&st->mndsStripe[mi + 1U], in_w, len_c,  0U, 0U, len_c,  0U);
                }
                st->cropStripe[13U].lastOut = (int16_t)(core_w - 1U);
            }
        }
        stripe_cursor += ns * (uint32_t)sizeof(QcomCamIpeStripingOutStripe);
    }

    return 0;
}

int qcom_cam_bps_build_striping_blob(const QcomCamStripingCfg *cfg,
                                     uint8_t *out_buf, uint32_t cap_bytes,
                                     uint32_t *out_total_bytes, uint32_t *out_full_stripes)
{
    if (!cfg || !out_buf || cfg->in_width == 0U || cfg->in_height == 0U) return -1;

    const uint32_t ns = qcom_cam_bps_compute_stripes(cfg->in_width, QCOM_CAM_BPS680_OVERLAP_PX,
                                                     cfg->ubwc_output ? 1 : 0, NULL, 0U);
    if (ns == 0U || ns > QCOM_CAM_BPS680_MAX_STRIPES) return -2;

    const uint32_t hdr_bytes   = (uint32_t)sizeof(QcomCamBpsStripingOutMultiFrame);
    const uint32_t total_bytes = hdr_bytes + ns * (uint32_t)sizeof(QcomCamBpsStripingOutStripe);
    if (out_total_bytes)  *out_total_bytes  = total_bytes;
    if (out_full_stripes) *out_full_stripes = ns;
    if (cap_bytes < total_bytes) return -3;

    ipe_memzero(out_buf, total_bytes);
    QcomCamBpsStripingOutMultiFrame *mf = (QcomCamBpsStripingOutMultiFrame *)out_buf;
    mf->numStripesUsed      = (uint16_t)ns;
    mf->numStripesMax       = (uint16_t)ns;
    mf->frame.numPassesUsed = 1U;
    mf->recalculate         = 0U;

    QcomCamBpsStripingOutPass *pp = &mf->frame.passes[0];
    pp->numStripes         = (uint16_t)ns;
    pp->stripesArrayOffset = hdr_bytes;
    /* Authentic DWARF DIE 0x2707e layout: lineRange[7][2] ([port][0]=firstLine, [port][1]=lastLine). */
    for (uint32_t port = 0U; port < QCOM_CAM_BPS_STRIPE_PORT_COUNT; port++) {
        pp->lineRange[port][0] = 0U;
        pp->lineRange[port][1] = (uint16_t)(cfg->in_height - 1U);
    }

    QcomCamStripeSpan spans[QCOM_CAM_BPS680_MAX_STRIPES];
    (void)qcom_cam_bps_compute_stripes(cfg->in_width, QCOM_CAM_BPS680_OVERLAP_PX,
                                       cfg->ubwc_output ? 1 : 0, spans, QCOM_CAM_BPS680_MAX_STRIPES);

    QcomCamBpsStripingOutStripe *s_arr = (QcomCamBpsStripingOutStripe *)(out_buf + hdr_bytes);
    for (uint32_t s = 0U; s < ns; s++) {
        QcomCamBpsStripingOutStripe *st = &s_arr[s];
        const QcomCamStripeSpan *sp = &spans[s];

        /* Authentic DWARF DIE 0x384d1 layout: pixelRange[7][2].
         * Port 0 = MAIN_FETCH (with 32px Demosaic/ABF halo); Ports 1..6 = disjoint outputs. */
        st->pixelRange[0][0] = sp->in_first;
        st->pixelRange[0][1] = sp->in_last;
        for (uint32_t port = 1U; port < QCOM_CAM_BPS_STRIPE_PORT_COUNT; port++) {
            st->pixelRange[port][0] = sp->out_first;
            st->pixelRange[port][1] = sp->out_last;
        }
        st->stripe[0] = sp->is_first;
        st->stripe[1] = sp->is_last;

        st->cropStripe[0].enable   = 1;
        st->cropStripe[0].firstOut = (int16_t)sp->left_overlap;
        st->cropStripe[0].lastOut  = (int16_t)(sp->left_overlap + (sp->out_last - sp->out_first));

        const uint32_t out_s_w = (uint32_t)(sp->out_last - sp->out_first + 1U);
        fill_mnds_1d(&st->mndsStripe[0], cfg->in_width, cfg->in_width,
                     sp->in_first, sp->out_first, out_s_w, sp->left_overlap);
    }

    return 0;
}
