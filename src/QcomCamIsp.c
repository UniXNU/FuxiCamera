/*
 * QcomCamIsp.c - Pure-integer 64-bit SWAR MIPI CSI-2 RAW10 Chromatix V3.5.1 ISP
 * grounded in Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM tuning binaries:
 *   - com.qti.tuned.fuxi_semco_imx800_wide.bin
 *   - com.qti.tuned.fuxi_sunny_ov32c_front.bin
 *   - com.qti.tuned.fuxi_ofilm_ov13b10_ultra.bin
 *   - com.qti.tuned.fuxi_semco_s5k3k1_tele.bin
 *
 * Strictly -mgeneral-regs-only -Oz -Wall -Wextra -Werror safe:
 *   - ZERO float, double, or NEON instructions anywhere.
 *   - ALL static const tables in __DATA,__firmware via QCOM_CAM_RO_DATA (0 B __TEXT,__const).
 *   - 4-pixel 64-bit SWAR RAW10 unpack + branchless SWAR per-channel BLS.
 *   - Quad-Bayer 2x2 directional remosaic (IMX800 50MP & OV32C 32MP).
 *   - Online BPC/PDPC, 17x13 bilinear LSC, dual-quality 5x5 Hamilton-Adams / 2x2 quad demosaic.
 *   - Multi-zone 64x48 Chromatix AWB (SFDistWVV1 + SFIlluWVV1 + SFMLCZV1 + temporalAWBV1
 *     + sensorCalV1 golden D50) + continuous 5-CCT 3x3 CCM.
 *   - Gain-adaptive ANR14 spatial NR, motion-gated SWAR TF22 TNR, fused LTM20/TMC14 + Gamma15
 *     1024-entry LUT, ASF35 coring sharpening (0.45x Wide/Ultra), and 32x32 cache-blocked
 *     SWAR 90/270 deg rotation & front mirror.
 */
#include "QcomCamIsp.h"
#include "QcomCamFocus.h"
#include "QcomCamChromatixTables.h"
#include "QcomCamColorTables.h"

/* ---- Pure-integer utility helpers (zero float/double/NEON) ---- */

static inline int32_t isp_iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static inline uint8_t clamp_u8(int32_t v)
{
    if (v < 0) return 0U;
    if (v > 255) return 255U;
    return (uint8_t)v;
}

static inline int32_t clamp_10(int32_t v)
{
    if (v < 0) return 0;
    if (v > 1023) return 1023;
    return v;
}

static inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline uint32_t clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline uint32_t isqrt_u64(uint64_t n)
{
    if (n == 0ULL) return 0U;
    uint64_t x = n;
    uint64_t y = (x + 1ULL) >> 1;
    while (y < x) {
        x = y;
        y = (x + n / x) >> 1;
    }
    return (uint32_t)x;
}

static inline unsigned sensor_idx(QcomCamSensorId id)
{
    return ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
}

/* Channel index: 0=R, 1=Gr, 2=Gb, 3=B (branchless XOR, zero __TEXT,__const tables) */
static inline uint32_t bayer_channel(QcomCamBayerFmt fmt, uint32_t x, uint32_t y)
{
    const uint32_t phase = ((y & 1U) << 1) | (x & 1U);
    const uint32_t f = (uint32_t)fmt & 3U;
    /* GRBG(0)->1, BGGR(1)->3, RGGB(2)->0, GBRG(3)->2 */
    const uint32_t mask = ((f & 1U) << 1) | (((f >> 1) & 1U) ^ 1U);
    return phase ^ mask;
}

/* Quad-Bayer 2x2 macro-cell channel (0=R, 1=Gr, 2=Gb, 3=B) */
static inline uint32_t quad_channel(QcomCamBayerFmt fmt, uint32_t x, uint32_t y)
{
    return bayer_channel(fmt, x >> 1, y >> 1);
}

static inline void split_bayer(QcomCamBayerFmt fmt, int32_t p00, int32_t p01,
                               int32_t p10, int32_t p11,
                               int32_t *out_r, int32_t *out_g, int32_t *out_b)
{
    switch (fmt) {
    case QCOM_CAM_BAYER_GRBG:
        *out_g = (p00 + p11) >> 1; *out_r = p01; *out_b = p10;
        break;
    case QCOM_CAM_BAYER_BGGR:
        *out_b = p00; *out_g = (p01 + p10) >> 1; *out_r = p11;
        break;
    case QCOM_CAM_BAYER_RGGB:
        *out_r = p00; *out_g = (p01 + p10) >> 1; *out_b = p11;
        break;
    case QCOM_CAM_BAYER_GBRG:
    default:
        *out_g = (p00 + p11) >> 1; *out_b = p01; *out_r = p10;
        break;
    }
}

/* ---- 4-Pixel 64-bit SWAR MIPI RAW10 Unpack & Branchless BLS ---- */

uint8_t qcom_cam_raw10_px8(const uint8_t *row, uint32_t x)
{
    return row[(x >> 2) * 5U + (x & 3U)];
}

uint16_t qcom_cam_raw10_px10(const uint8_t *row, uint32_t x)
{
    const size_t base = (size_t)(x >> 2) * 5U;
    const uint32_t lane = x & 3U;
    return (uint16_t)(((uint32_t)row[base + lane] << 2) |
                      ((uint32_t)(row[base + 4U] >> (lane * 2U)) & 0x03U));
}

void qcom_cam_raw10_pack4(uint8_t out[5], uint16_t p0, uint16_t p1, uint16_t p2, uint16_t p3)
{
    out[0] = (uint8_t)((p0 >> 2) & 0xFFU);
    out[1] = (uint8_t)((p1 >> 2) & 0xFFU);
    out[2] = (uint8_t)((p2 >> 2) & 0xFFU);
    out[3] = (uint8_t)((p3 >> 2) & 0xFFU);
    out[4] = (uint8_t)((p0 & 3U) | ((p1 & 3U) << 2) | ((p2 & 3U) << 4) | ((p3 & 3U) << 6));
}

uint64_t qcom_cam_raw10_unpack4_swar(const uint8_t *src, size_t src_rem)
{
    uint64_t w = 0ULL;
    if (src_rem >= 8U) {
        __builtin_memcpy(&w, src, 8U); /* Compiles to single LDR Xn,[Xm] under -Oz */
    } else {
        w = (uint64_t)src[0]
          | ((uint64_t)src[1] << 8)
          | ((uint64_t)src[2] << 16)
          | ((uint64_t)src[3] << 24)
          | ((uint64_t)src[4] << 32);
    }
    const uint64_t lsb = (w >> 32) & 0xFFULL;
    const uint64_t p0  = (((w >>  0) & 0xFFULL) << 2) | ((lsb >> 0) & 3ULL);
    const uint64_t p1  = (((w >>  8) & 0xFFULL) << 2) | ((lsb >> 2) & 3ULL);
    const uint64_t p2  = (((w >> 16) & 0xFFULL) << 2) | ((lsb >> 4) & 3ULL);
    const uint64_t p3  = (((w >> 24) & 0xFFULL) << 2) | ((lsb >> 6) & 3ULL);
    return p0 | (p1 << 16) | (p2 << 32) | (p3 << 48);
}

uint64_t qcom_cam_swar_sub_bls4(uint64_t px4, uint64_t bl4)
{
    /* Each 16-bit lane is in [0..1023], bl in [0..255]: bit 15 acts as branchless borrow flag */
    const uint64_t guard = 0x8000800080008000ULL;
    const uint64_t p_lo  = px4 & 0x03FF03FF03FF03FFULL;
    const uint64_t b_lo  = bl4 & 0x03FF03FF03FF03FFULL;
    const uint64_t diff  = (p_lo | guard) - b_lo;
    const uint64_t mask  = ((diff & guard) >> 15) * 0xFFFFULL;
    return (diff & ~guard) & mask;
}

void qcom_cam_raw10_unpack_row_swar(const uint8_t *raw_row, uint32_t raw_w,
                                    uint32_t raw_stride, uint16_t *dst_u16)
{
    if (!raw_row || !dst_u16 || raw_w == 0U) return;
    uint32_t x = 0U;
    size_t off = 0U;
    for (; x + 4U <= raw_w; x += 4U, off += 5U) {
        const size_t rem = (raw_stride > off) ? ((size_t)raw_stride - off) : 5U;
        const uint64_t p4 = qcom_cam_raw10_unpack4_swar(raw_row + off, rem);
        dst_u16[x + 0U] = (uint16_t)(p4 & 0xFFFFU);
        dst_u16[x + 1U] = (uint16_t)((p4 >> 16) & 0xFFFFU);
        dst_u16[x + 2U] = (uint16_t)((p4 >> 32) & 0xFFFFU);
        dst_u16[x + 3U] = (uint16_t)((p4 >> 48) & 0xFFFFU);
    }
    for (; x < raw_w; x++) {
        dst_u16[x] = qcom_cam_raw10_px10(raw_row, x);
    }
}

/* ---- Chromatix Table Accessors (100% grounded in QcomCamChromatixTables.h) ---- */

const uint8_t *qcom_cam_gamma_lut(void)
{
    return kGammaLut;
}

const uint8_t *qcom_cam_isp_sensor_gamma_lut(QcomCamSensorId id)
{
    return kChromatixGamma[sensor_idx(id)];
}

uint32_t qcom_cam_isp_bls12_threshold14(QcomCamSensorId id)
{
    return kChromatixBls[sensor_idx(id)].bls12_ceiling_14b;
}

/* Demux141Setting::CalculateHWSetting (camera.qcom.so 0x1020650..0x10206cc): offset = tuned value + bls12
 * threshold / 16, in 14-bit units. demuxblklevel14 is the part above that threshold (64..71 on the three rear
 * sensors with 15360, 2 on OV32C with 16352), so every sensor ends near 1024 = 64 in 10-bit units. */
void qcom_cam_isp_black_level14(QcomCamSensorId id, uint32_t analog_gain_q8, uint16_t out_ch14[4])
{
    if (!out_ch14) return;
    const QcomCamChromatixBlsTable *tbl = &kChromatixBls[sensor_idx(id)];
    uint32_t i0 = 0U, i1 = 0U, num = 0U, den = 1U;
    for (uint32_t i = 0U; i < tbl->tier_count; i++) {
        i0 = i1 = i;
        if (analog_gain_q8 <= tbl->tiers[i].gain_q8) {
            if (i > 0U) {
                i0  = i - 1U;
                num = analog_gain_q8 - tbl->tiers[i0].gain_q8;
                den = tbl->tiers[i].gain_q8 - tbl->tiers[i0].gain_q8;
            }
            break;
        }
    }
    for (uint32_t c = 0U; c < 4U; c++) {
        const uint32_t v0 = tbl->tiers[i0].ch14[c];
        const uint32_t v1 = tbl->tiers[i1].ch14[c];
        const uint32_t v  = (v0 * (den - num) + v1 * num + (den >> 1)) / den;
        out_ch14[c] = (uint16_t)(v + (uint32_t)tbl->bls12_ceiling_14b / 16U);
    }
}

/* Sensor black level in 10-bit units, R, Gr, Gb, B. */
void qcom_cam_isp_black_level_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                       uint16_t out_ch10[4])
{
    if (!out_ch10) return;
    uint16_t ch14[4];
    qcom_cam_isp_black_level14(id, analog_gain_q8, ch14);
    for (uint32_t c = 0U; c < 4U; c++) out_ch10[c] = (uint16_t)(((uint32_t)ch14[c] + 8U) >> 4);
}

uint16_t qcom_cam_isp_black_level10(QcomCamSensorId id)
{
    uint16_t ch[4];
    qcom_cam_isp_black_level_for_gain(id, 256U, ch);
    return ch[1]; /* 1x Gr baseline: IMX800=64, OV32C=2, OV13B10=65, S5K3K1=64 */
}

void qcom_cam_isp_bpc_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                      uint16_t *out_fmax, uint16_t *out_fmin,
                                      uint16_t *out_hot_cor, uint16_t *out_cold_cor,
                                      uint16_t out_noise_q4[9])
{
    const unsigned s = sensor_idx(id);
    const QcomCamChromatixBpcTable *tbl = &kChromatixBpc[s];
    const QcomCamChromatixPdpc *pdpc = &kChromatixPdpc[s];
    const uint32_t n = tbl->tier_count;
    uint32_t i0 = 0U, i1 = 0U;
    uint32_t num = 0U, den = 1U;

    if (n > 1U) {
        if (analog_gain_q8 >= tbl->tiers[n - 1U].gain_q8) {
            i0 = i1 = n - 1U;
        } else if (analog_gain_q8 > tbl->tiers[0].gain_q8) {
            for (uint32_t i = 0U; i + 1U < n; i++) {
                if (analog_gain_q8 >= tbl->tiers[i].gain_q8 &&
                    analog_gain_q8 <= tbl->tiers[i + 1U].gain_q8) {
                    i0 = i;
                    i1 = i + 1U;
                    num = analog_gain_q8 - tbl->tiers[i].gain_q8;
                    den = tbl->tiers[i + 1U].gain_q8 - tbl->tiers[i].gain_q8;
                    if (den == 0U) den = 1U;
                    break;
                }
            }
        }
    }

    const QcomCamChromatixBpcTier *t0 = &tbl->tiers[i0];
    const QcomCamChromatixBpcTier *t1 = &tbl->tiers[i1];
    /* Fold PDPC31 ceiling (S5K3K1 has tighter pdpc_fmax=65 vs 96 on others) */
    uint16_t fmax = t0->fmax_10b;
    uint16_t fmin = t0->fmin_10b;
    if (pdpc->pdpc_fmax < 80U && fmax > 12U) fmax = 12U;
    if (out_fmax)     *out_fmax     = fmax;
    if (out_fmin)     *out_fmin     = fmin;
    if (out_hot_cor)  *out_hot_cor  = t0->hot_cor;
    if (out_cold_cor) *out_cold_cor = t0->cold_cor;
    if (out_noise_q4) {
        for (uint32_t k = 0U; k < 9U; k++) {
            const int32_t v0 = (int32_t)t0->noise_std_q4[k];
            const int32_t v1 = (int32_t)t1->noise_std_q4[k];
            out_noise_q4[k] = (uint16_t)clamp_i32(v0 + ((v1 - v0) * (int32_t)num) / (int32_t)den, 1, 2048);
        }
    }
}

void qcom_cam_isp_denoise_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                          uint16_t *out_anr_y_thr, uint16_t *out_anr_c_thr,
                                          uint16_t *out_tf_max, uint16_t *out_tf_min,
                                          uint8_t *out_tf_light)
{
    const unsigned s = sensor_idx(id);
    const QcomCamChromatixAnrTable *at = &kChromatixAnr[s];
    const QcomCamChromatixTfTable *tt = &kChromatixTf[s];

    /* ANR14 linear interpolation by gain */
    uint32_t ai0 = 0U, ai1 = 0U, anum = 0U, aden = 1U;
    if (at->tier_count > 1U) {
        if (analog_gain_q8 >= at->tiers[at->tier_count - 1U].gain_q8) {
            ai0 = ai1 = at->tier_count - 1U;
        } else if (analog_gain_q8 > at->tiers[0].gain_q8) {
            for (uint32_t i = 0U; i + 1U < at->tier_count; i++) {
                if (analog_gain_q8 >= at->tiers[i].gain_q8 &&
                    analog_gain_q8 <= at->tiers[i + 1U].gain_q8) {
                    ai0 = i; ai1 = i + 1U;
                    anum = analog_gain_q8 - at->tiers[i].gain_q8;
                    aden = at->tiers[i + 1U].gain_q8 - at->tiers[i].gain_q8;
                    if (aden == 0U) aden = 1U;
                    break;
                }
            }
        }
    }
    const int32_t y0 = (int32_t)at->tiers[ai0].y_thr;
    const int32_t y1 = (int32_t)at->tiers[ai1].y_thr;
    const int32_t c0 = (int32_t)at->tiers[ai0].c_thr;
    const int32_t c1 = (int32_t)at->tiers[ai1].c_thr;
    if (out_anr_y_thr) *out_anr_y_thr = (uint16_t)clamp_i32(y0 + ((y1 - y0) * (int32_t)anum) / (int32_t)aden, 1, 255);
    if (out_anr_c_thr) *out_anr_c_thr = (uint16_t)clamp_i32(c0 + ((c1 - c0) * (int32_t)anum) / (int32_t)aden, 1, 255);

    /* TF22 linear interpolation by gain */
    uint32_t ti0 = 0U, ti1 = 0U, tnum = 0U, tden = 1U;
    if (tt->tier_count > 1U) {
        if (analog_gain_q8 >= tt->tiers[tt->tier_count - 1U].gain_q8) {
            ti0 = ti1 = tt->tier_count - 1U;
        } else if (analog_gain_q8 > tt->tiers[0].gain_q8) {
            for (uint32_t i = 0U; i + 1U < tt->tier_count; i++) {
                if (analog_gain_q8 >= tt->tiers[i].gain_q8 &&
                    analog_gain_q8 <= tt->tiers[i + 1U].gain_q8) {
                    ti0 = i; ti1 = i + 1U;
                    tnum = analog_gain_q8 - tt->tiers[i].gain_q8;
                    tden = tt->tiers[i + 1U].gain_q8 - tt->tiers[i].gain_q8;
                    if (tden == 0U) tden = 1U;
                    break;
                }
            }
        }
    }
    const int32_t bm0 = (int32_t)tt->tiers[ti0].blend_y_max;
    const int32_t bm1 = (int32_t)tt->tiers[ti1].blend_y_max;
    const int32_t bn0 = (int32_t)tt->tiers[ti0].blend_y_min;
    const int32_t bn1 = (int32_t)tt->tiers[ti1].blend_y_min;
    if (out_tf_max)   *out_tf_max   = (uint16_t)clamp_i32(bm0 + ((bm1 - bm0) * (int32_t)tnum) / (int32_t)tden, 0, 240);
    if (out_tf_min)   *out_tf_min   = (uint16_t)clamp_i32(bn0 + ((bn1 - bn0) * (int32_t)tnum) / (int32_t)tden, 0, 240);
    if (out_tf_light) *out_tf_light = tt->tiers[ti0].lightweight;
}

void qcom_cam_isp_asf_params_for_gain(QcomCamSensorId id, uint32_t analog_gain_q8,
                                      uint16_t *out_raw_gain_q8, uint16_t *out_eff_gain_q8,
                                      int16_t *out_clamp_pos, int16_t *out_clamp_neg,
                                      uint16_t *out_comp_ratio_q8)
{
    const QcomCamChromatixAsfTable *tbl = &kChromatixAsf[sensor_idx(id)];
    uint32_t i0 = 0U, i1 = 0U, num = 0U, den = 1U;
    if (tbl->tier_count > 1U) {
        if (analog_gain_q8 >= tbl->tiers[tbl->tier_count - 1U].gain_q8) {
            i0 = i1 = tbl->tier_count - 1U;
        } else if (analog_gain_q8 > tbl->tiers[0].gain_q8) {
            for (uint32_t i = 0U; i + 1U < tbl->tier_count; i++) {
                if (analog_gain_q8 >= tbl->tiers[i].gain_q8 &&
                    analog_gain_q8 <= tbl->tiers[i + 1U].gain_q8) {
                    i0 = i; i1 = i + 1U;
                    num = analog_gain_q8 - tbl->tiers[i].gain_q8;
                    den = tbl->tiers[i + 1U].gain_q8 - tbl->tiers[i].gain_q8;
                    if (den == 0U) den = 1U;
                    break;
                }
            }
        }
    }
    const QcomCamChromatixAsfTier *t0 = &tbl->tiers[i0];
    const QcomCamChromatixAsfTier *t1 = &tbl->tiers[i1];
    const int32_t raw_g = (int32_t)t0->l1_gain_raw_q8 + (((int32_t)t1->l1_gain_raw_q8 - (int32_t)t0->l1_gain_raw_q8) * (int32_t)num) / (int32_t)den;
    const int32_t eff_g = (int32_t)t0->l1_gain_eff_q8 + (((int32_t)t1->l1_gain_eff_q8 - (int32_t)t0->l1_gain_eff_q8) * (int32_t)num) / (int32_t)den;
    const int32_t cpos  = (int32_t)t0->l1_clamp_pos   + (((int32_t)t1->l1_clamp_pos   - (int32_t)t0->l1_clamp_pos)   * (int32_t)num) / (int32_t)den;
    const int32_t cneg  = (int32_t)t0->l1_clamp_neg   + (((int32_t)t1->l1_clamp_neg   - (int32_t)t0->l1_clamp_neg)   * (int32_t)num) / (int32_t)den;
    if (out_raw_gain_q8)   *out_raw_gain_q8   = (uint16_t)clamp_i32(raw_g, 0, 2048);
    if (out_eff_gain_q8)   *out_eff_gain_q8   = (uint16_t)clamp_i32(eff_g, 0, 2048);
    if (out_clamp_pos)     *out_clamp_pos     = (int16_t)clamp_i32(cpos, 0, 64);
    if (out_clamp_neg)     *out_clamp_neg     = (int16_t)clamp_i32(cneg, -64, 0);
    if (out_comp_ratio_q8) *out_comp_ratio_q8 = tbl->comp_ratio_q8;
}

void qcom_cam_isp_ltm_params(QcomCamSensorId id, uint32_t lux_idx, uint32_t analog_gain_q8,
                             uint16_t *out_master_q8, uint16_t *out_dark_q8,
                             uint16_t *out_bright_q8)
{
    const QcomCamChromatixLtmTable *tbl = &kChromatixLtm[sensor_idx(id)];
    if (tbl->count == 0U) {
        if (out_master_q8) *out_master_q8 = 0U;
        if (out_dark_q8)   *out_dark_q8   = 0U;
        if (out_bright_q8) *out_bright_q8 = 256U;
        return;
    }
    uint32_t best = 0U;
    uint32_t best_dist = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < tbl->count; i++) {
        const QcomCamChromatixLtmEntry *e = &tbl->entries[i];
        uint32_t d_lux = 0U;
        if (lux_idx < e->lux_lo) d_lux = e->lux_lo - lux_idx;
        else if (lux_idx > e->lux_hi) d_lux = lux_idx - e->lux_hi;
        uint32_t d_gain = 0U;
        if (analog_gain_q8 < e->gain_lo_q8) d_gain = (e->gain_lo_q8 - analog_gain_q8) >> 8;
        else if (analog_gain_q8 > e->gain_hi_q8) d_gain = (analog_gain_q8 - e->gain_hi_q8) >> 8;
        const uint32_t score = d_lux * 4U + d_gain;
        if (score < best_dist) {
            best_dist = score;
            best = i;
        }
    }
    if (out_master_q8) *out_master_q8 = tbl->entries[best].master_scale_q8;
    if (out_dark_q8)   *out_dark_q8   = tbl->entries[best].dark_boost_q8;
    if (out_bright_q8) *out_bright_q8 = tbl->entries[best].bright_suppress_q8;
}

void qcom_cam_isp_golden_d50(QcomCamSensorId id, uint16_t *out_rg_q10, uint16_t *out_bg_q10)
{
    /* Exact Chromatix sensorCalV1 golden 5000K calibration (fixes ~5% refPtV1[3] tint error) */
    const QcomCamSensorCalD50 *sc = &kChromatixSensorCalD50[sensor_idx(id)];
    if (out_rg_q10) *out_rg_q10 = sc->rg_q10;
    if (out_bg_q10) *out_bg_q10 = sc->bg_q10;
}

QcomCamIspTransform qcom_cam_isp_mode_transform(const QcomCamSensorModeDesc *m, int allow_front_mirror)
{
    if (!m) return QCOM_CAM_ISP_XFORM_NONE;
    if (m->mount_roll_deg == 90U) {
        return QCOM_CAM_ISP_XFORM_ROT90_CW;
    }
    if (m->mount_roll_deg == 270U) {
        return (m->front_mirror && allow_front_mirror)
                   ? QCOM_CAM_ISP_XFORM_ROT270_HMIR
                   : QCOM_CAM_ISP_XFORM_ROT270_CW;
    }
    if (m->front_mirror && allow_front_mirror) {
        return QCOM_CAM_ISP_XFORM_HMIRROR;
    }
    return QCOM_CAM_ISP_XFORM_NONE;
}

/* ---- Chromatix AE Table Query Accessors ---- */

uint16_t qcom_cam_chromatix_ae_center_weight_q8(uint32_t row, uint32_t col)
{
    if (row >= 16U || col >= 16U) return 0U;
    return kChromatixAeCenter16x16[row][col];
}

uint8_t qcom_cam_chromatix_ae_target_luma8(QcomCamSensorId id, uint32_t lux_idx, int high_contrast)
{
    const QcomCamAeFrameSaTable *tbl = &kChromatixAeFrameSa[sensor_idx(id)];
    if (tbl->count == 0U) return 48U;
    const uint32_t n = tbl->count;
    if (lux_idx <= tbl->pts[0].lux_hi || n == 1U) {
        return high_contrast ? tbl->pts[0].target_contrast : tbl->pts[0].target_flat;
    }
    if (lux_idx >= tbl->pts[n - 1U].lux_lo) {
        return high_contrast ? tbl->pts[n - 1U].target_contrast : tbl->pts[n - 1U].target_flat;
    }
    for (uint32_t i = 0U; i < n; i++) {
        const uint8_t vi = high_contrast ? tbl->pts[i].target_contrast : tbl->pts[i].target_flat;
        if (lux_idx >= tbl->pts[i].lux_lo && lux_idx <= tbl->pts[i].lux_hi) {
            return vi;
        }
        if (i + 1U < n && lux_idx > tbl->pts[i].lux_hi && lux_idx < tbl->pts[i + 1U].lux_lo) {
            const uint8_t vn = high_contrast ? tbl->pts[i + 1U].target_contrast : tbl->pts[i + 1U].target_flat;
            const uint32_t num = lux_idx - tbl->pts[i].lux_hi;
            const uint32_t den = tbl->pts[i + 1U].lux_lo - tbl->pts[i].lux_hi;
            const int32_t v = (int32_t)vi + (((int32_t)vn - (int32_t)vi) * (int32_t)num) / (int32_t)den;
            return clamp_u8(v);
        }
    }
    return tbl->pts[0].target_flat;
}

uint8_t qcom_cam_chromatix_ae_sat_upper8(QcomCamSensorId id, uint32_t lux_idx, uint32_t sat_ratio_q10)
{
    const QcomCamAeSatPrevTable *tbl = &kChromatixAeSatPrev[sensor_idx(id)];
    if (tbl->count == 0U) return 180U;
    uint32_t best = 0U;
    uint32_t best_d = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < tbl->count; i++) {
        uint32_t d = 0U;
        if (lux_idx < tbl->pts[i].lux_lo) d = tbl->pts[i].lux_lo - lux_idx;
        else if (lux_idx > tbl->pts[i].lux_hi) d = lux_idx - tbl->pts[i].lux_hi;
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    const uint32_t ulo = tbl->pts[best].upper_lo;
    const uint32_t uhi = tbl->pts[best].upper_hi;
    /* Higher sat_ratio pulls bound from upper_hi down toward upper_lo (tighter highlight clamp) */
    const uint32_t t = (sat_ratio_q10 > 256U) ? 256U : sat_ratio_q10;
    const uint32_t ub = uhi - (((uhi - ulo) * t) >> 8);
    return (uint8_t)clamp_u32(ub, 80U, 240U);
}

void qcom_cam_chromatix_ae_dark_floor(QcomCamSensorId id, uint32_t lux_idx,
                                      uint16_t *out_floor_q4, uint8_t *out_ceil)
{
    const QcomCamAeDarkPrevTable *tbl = &kChromatixAeDarkPrev[sensor_idx(id)];
    if (tbl->count == 0U) {
        if (out_floor_q4) *out_floor_q4 = 104U;
        if (out_ceil)     *out_ceil     = 70U;
        return;
    }
    uint32_t best = 0U;
    uint32_t best_d = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < tbl->count; i++) {
        uint32_t d = 0U;
        if (lux_idx < tbl->pts[i].lux_lo) d = tbl->pts[i].lux_lo - lux_idx;
        else if (lux_idx > tbl->pts[i].lux_hi) d = lux_idx - tbl->pts[i].lux_hi;
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    if (out_floor_q4) *out_floor_q4 = tbl->pts[best].dark_floor_q4;
    if (out_ceil)     *out_ceil     = tbl->pts[best].target_ceil;
}

uint32_t qcom_cam_chromatix_ae_exp_knee_count(QcomCamSensorId id)
{
    return kChromatixAeExpTable[sensor_idx(id)].count;
}

void qcom_cam_chromatix_ae_exp_knee(QcomCamSensorId id, uint32_t knee_idx,
                                    uint32_t *out_gain_q8, uint32_t *out_exp_ns)
{
    const QcomCamAeExpTable *tbl = &kChromatixAeExpTable[sensor_idx(id)];
    if (tbl->count == 0U) {
        if (out_gain_q8) *out_gain_q8 = 256U;
        if (out_exp_ns)  *out_exp_ns  = 10000000U;
        return;
    }
    const uint32_t k = (knee_idx < tbl->count) ? knee_idx : (tbl->count - 1U);
    if (out_gain_q8) *out_gain_q8 = tbl->knees[k].gain_q8;
    if (out_exp_ns)  *out_exp_ns  = tbl->knees[k].exp_time_ns;
}

void qcom_cam_chromatix_ae_conv_params(QcomCamSensorId id,
                                       uint16_t *out_rate_up_q8, uint16_t *out_rate_down_q8,
                                       uint16_t *out_step_min_q8, uint16_t *out_step_max_q8,
                                       uint16_t *out_settle_tol8)
{
    const QcomCamAeConvParams *c = &kChromatixAeConv[sensor_idx(id)];
    if (out_rate_up_q8)   *out_rate_up_q8   = c->rate_up_q8;
    if (out_rate_down_q8) *out_rate_down_q8 = c->rate_down_q8;
    if (out_step_min_q8)  *out_step_min_q8  = c->step_min_q8;
    if (out_step_max_q8)  *out_step_max_q8  = c->step_max_q8;
    if (out_settle_tol8)  *out_settle_tol8  = c->settle_tol_luma8;
}

uint32_t qcom_cam_chromatix_ev_bias_mult_q10(int32_t ev_bias_q8)
{
    /* ev_bias_q8 in Q7.8 [-1536..+1536] = [-6.0..+6.0 EV]; each 1/6-EV step = 256/6 */
    const int32_t clamped = clamp_i32(ev_bias_q8, -1536, 1536);
    /* Map [-1536..+1536] -> fixed-point index in Q8: (clamped + 1536) * 6 / 256 = (clamped + 1536) * 6 in Q8 */
    const uint32_t pos_q8 = (uint32_t)(clamped + 1536) * 6U;
    uint32_t idx = pos_q8 >> 8;
    const uint32_t frac = pos_q8 & 0xFFU;
    if (idx >= CHROMATIX_EV_TABLE_LEN - 1U) {
        return kChromatixEvMultQ10[CHROMATIX_EV_TABLE_LEN - 1U];
    }
    const uint32_t v0 = kChromatixEvMultQ10[idx];
    const uint32_t v1 = kChromatixEvMultQ10[idx + 1U];
    return v0 + (((v1 - v0) * frac + 128U) >> 8);
}

/* ---- Defaults & Buffer Size Helpers ---- */

void qcom_cam_isp_default_config(QcomCamIspConfig *cfg, QcomCamSensorId id)
{
    if (!cfg) return;
    for (size_t i = 0U; i < sizeof(*cfg); i++) ((uint8_t *)cfg)[i] = 0U;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    cfg->sensor_id              = d ? d->id : QCOM_CAM_REAR_MAIN;
    cfg->bayer_fmt              = d ? d->bayer_fmt : QCOM_CAM_BAYER_BGGR;
    cfg->use_ccm                = 1U;
    cfg->use_sensor_gamma       = 1U;
    cfg->use_bt709              = 0U;
    cfg->full_range             = 0U;
    cfg->wb_auto                = 1U;
    cfg->ae_auto                = 0U; /* Single-master AE by default (eliminates dual-AE oscillation) */
    cfg->use_bpc                = 1U;
    cfg->use_anr                = 1U;
    cfg->use_tnr                = 1U;
    cfg->use_ltm                = 1U;
    cfg->use_asf                = 1U;
    cfg->remosaic_type          = 0U;
    cfg->orientation_compensate = 0U;
    cfg->front_mirror           = (cfg->sensor_id == QCOM_CAM_FRONT) ? 1U : 0U;
    cfg->mount_roll_deg         = (cfg->sensor_id == QCOM_CAM_FRONT) ? 270U : 90U;
    cfg->target_fps             = 30U;
    cfg->quality                = QCOM_CAM_ISP_QUALITY_AUTO;
    cfg->transform              = QCOM_CAM_ISP_XFORM_NONE;
    cfg->wb_temp_k              = 5000U;
    cfg->brightness_offset      = 0;
    cfg->digital_gain_q8        = 256U;
    cfg->analog_gain_q8         = 256U;
    cfg->lux_idx                = 240U;
}

size_t qcom_cam_nv12_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U || (width & 1U) || (height & 1U)) return 0U;
    return (size_t)width * (size_t)height + ((size_t)width * (size_t)height) / 2U;
}

size_t qcom_cam_yuy2_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U || (width & 1U)) return 0U;
    return (size_t)width * (size_t)height * 2U;
}

size_t qcom_cam_bgra_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U) return 0U;
    return (size_t)width * (size_t)height * 4U;
}

/* ---- Chromatix trigger interpolation (camera.qcom.so IQSettingUtils 0xfc7010) ---- */

typedef struct TrigSel {
    uint8_t  i0;
    uint8_t  i1;
    uint32_t w1_q16; /* weight of i1; i0 has 65536 - w1_q16 */
} TrigSel;

/* Each element starts with its int16/uint16 [lo, hi] range. Inside a range the node applies alone, between two
 * ranges the weight grows linearly from the end of the first to the start of the second. */
static TrigSel trig_select(const void *nodes, size_t stride, uint32_t count, int32_t v, int is_signed)
{
    TrigSel sel = { 0U, 0U, 0U };
    int32_t prev_hi = 0;
    for (uint32_t i = 0U; i < count; i++) {
        const uint16_t *r = (const uint16_t *)(const void *)((const uint8_t *)nodes + (size_t)i * stride);
        const int32_t lo = is_signed ? (int32_t)(int16_t)r[0] : (int32_t)r[0];
        const int32_t hi = is_signed ? (int32_t)(int16_t)r[1] : (int32_t)r[1];
        sel.i0 = sel.i1 = (uint8_t)i;
        if (v < lo && i > 0U) {
            sel.i0     = (uint8_t)(i - 1U);
            sel.w1_q16 = ((uint32_t)(v - prev_hi) << 16) / (uint32_t)(lo - prev_hi);
            return sel;
        }
        if (v <= hi) return sel;
        prev_hi = hi;
    }
    return sel;
}

static inline uint32_t trig_lerp_u32(uint32_t a, uint32_t b, uint32_t w1_q16)
{
    return (uint32_t)(((uint64_t)a * (65536U - w1_q16) + (uint64_t)b * w1_q16 + 32768ULL) >> 16);
}

/* ---- LSC 4.2.1: tuned mesh x golden module / this module ---- */

/* LSC421Interpolation::RunInterpolation (camera.qcom.so 0x149bb40):
 *   gain[ch][node] = lsc42(lux, cct)[ch][node] * lscgolden42[ch][node] / eeprom[ch][node]
 * Output is Q16 over the full field of the sensor mode group, readout order, R, Gr, Gb, B. */
int qcom_cam_isp_lsc42_mesh(QcomCamSensorId id, uint32_t official_mode, const struct QcomCamLscCal *cal,
                            uint32_t lux_idx, uint32_t cct_k, uint32_t out_q16[4][FUXI_EEPROM_LSC_NODES])
{
    if (!out_q16) return -1;
    uint32_t set_idx = 0U;
    uint32_t eep_idx = 0U;
    switch (id) {
    case QCOM_CAM_REAR_MAIN:
        if (official_mode == 2U) set_idx = 1U;
        else if (official_mode >= 3U && official_mode <= 5U) set_idx = 2U;
        else if (official_mode == 9U || official_mode == 12U) set_idx = 3U;
        /* EEPROMDriverData EnableMode of fuxi_semco_imx800_wide.bin: sensor modes 2, 3, 5, 9, 12 */
        eep_idx = (official_mode == 2U || official_mode == 3U || official_mode == 5U ||
                   official_mode == 9U || official_mode == 12U) ? 1U : 0U;
        break;
    case QCOM_CAM_FRONT:      set_idx = 4U; break;
    case QCOM_CAM_REAR_ULTRA: set_idx = 5U; break;
    case QCOM_CAM_REAR_TELE:  set_idx = 6U; break;
    default: return -1;
    }

    const QcomCamLscSet *set = &kLsc42Sets[set_idx];
    const TrigSel lt = trig_select(set->lux, sizeof(set->lux[0]), set->count, (int32_t)lux_idx, 0);
    const QcomCamLscLuxTier *l0 = &set->lux[lt.i0];
    const QcomCamLscLuxTier *l1 = &set->lux[lt.i1];
    const TrigSel c0 = trig_select(l0->cct, sizeof(l0->cct[0]), l0->count, (int32_t)cct_k, 0);
    const TrigSel c1 = trig_select(l1->cct, sizeof(l1->cct[0]), l1->count, (int32_t)cct_k, 0);
    const uint16_t (*golden)[FUXI_EEPROM_LSC_NODES] = kLscGolden42[set->golden];
    const int has_cal = (cal != NULL && cal->valid[eep_idx] != 0U) ? 1 : 0;

    for (uint32_t ch = 0U; ch < 4U; ch++) {
        const uint16_t *m00 = kLsc42Mesh[l0->cct[c0.i0].idx][ch];
        const uint16_t *m01 = kLsc42Mesh[l0->cct[c0.i1].idx][ch];
        const uint16_t *m10 = kLsc42Mesh[l1->cct[c1.i0].idx][ch];
        const uint16_t *m11 = kLsc42Mesh[l1->cct[c1.i1].idx][ch];
        for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
            const uint32_t a = trig_lerp_u32((uint32_t)m00[i] << 4, (uint32_t)m01[i] << 4, c0.w1_q16);
            const uint32_t b = trig_lerp_u32((uint32_t)m10[i] << 4, (uint32_t)m11[i] << 4, c1.w1_q16);
            uint64_t g = (uint64_t)trig_lerp_u32(a, b, lt.w1_q16);
            if (has_cal) {
                const uint32_t mod = cal->mesh[eep_idx][ch][i];
                g = (g * (uint64_t)golden[ch][i] + (uint64_t)(mod >> 1)) / (uint64_t)mod;
            }
            out_q16[ch][i] = (g > 0xFFFFFFULL) ? 0xFFFFFFU : (uint32_t)g;
        }
    }
    return 0;
}

/* ---- Planckian Locus Projection, CCT, & 5-CCT CCM Interpolation ---- */

static void project_onto_refpts(QcomCamSensorId id, uint32_t rg_q10, uint32_t bg_q10,
                                uint32_t *out_cct_k, int32_t *out_d_perp_q10)
{
    const QcomCamRefPt *pts = kChromatixRefPts[sensor_idx(id)];
    uint64_t best_d2 = ~0ULL;
    uint32_t best_cct = 5000U;
    int32_t  best_dperp = 0;

    for (uint32_t i = 0U; i < 9U; i++) {
        const int32_t x0 = (int32_t)pts[i].rg_q10;
        const int32_t y0 = (int32_t)pts[i].bg_q10;
        const int32_t x1 = (int32_t)pts[i + 1U].rg_q10;
        const int32_t y1 = (int32_t)pts[i + 1U].bg_q10;
        const int32_t dx = x1 - x0;
        const int32_t dy = y1 - y0;
        const int64_t len2 = (int64_t)dx * dx + (int64_t)dy * dy;
        if (len2 <= 0) continue;

        const int64_t vx = (int64_t)rg_q10 - x0;
        const int64_t vy = (int64_t)bg_q10 - y0;
        int64_t t_q8 = ((vx * dx + vy * dy) * 256LL) / len2;
        if (t_q8 < 0)   t_q8 = 0;
        if (t_q8 > 256) t_q8 = 256;

        const int32_t px = x0 + (int32_t)((dx * t_q8 + 128LL) >> 8);
        const int32_t py = y0 + (int32_t)((dy * t_q8 + 128LL) >> 8);
        const int64_t ex = (int64_t)rg_q10 - px;
        const int64_t ey = (int64_t)bg_q10 - py;
        const uint64_t d2 = (uint64_t)(ex * ex + ey * ey);

        if (d2 < best_d2) {
            best_d2 = d2;
            const int32_t c0 = (int32_t)pts[i].cct_k;
            const int32_t c1 = (int32_t)pts[i + 1U].cct_k;
            best_cct = (uint32_t)(c0 + (int32_t)(((c1 - c0) * t_q8) >> 8));
            const int64_t cross = vx * dy - vy * dx;
            const uint32_t dist = isqrt_u64(d2);
            best_dperp = (cross >= 0) ? (int32_t)dist : -(int32_t)dist;
        }
    }
    if (out_cct_k)      *out_cct_k      = best_cct;
    if (out_d_perp_q10) *out_d_perp_q10 = best_dperp;
}

uint32_t qcom_cam_isp_estimate_cct(QcomCamSensorId id, uint32_t rg_q10, uint32_t bg_q10)
{
    uint32_t cct_k = 5000U;
    project_onto_refpts(id, rg_q10, bg_q10, &cct_k, NULL);
    return cct_k;
}

void qcom_cam_isp_wb_gains_for_cct(QcomCamSensorId id, uint32_t cct_k,
                                   uint32_t *out_rg_gain_q8, uint32_t *out_bg_gain_q8)
{
    const QcomCamRefPt *pts = kChromatixRefPts[sensor_idx(id)];
    uint32_t rg_q10, bg_q10;

    if (cct_k >= pts[0].cct_k) {
        rg_q10 = pts[0].rg_q10;
        bg_q10 = pts[0].bg_q10;
    } else if (cct_k <= pts[9].cct_k) {
        rg_q10 = pts[9].rg_q10;
        bg_q10 = pts[9].bg_q10;
    } else {
        rg_q10 = pts[3].rg_q10;
        bg_q10 = pts[3].bg_q10;
        for (uint32_t i = 0U; i < 9U; i++) {
            const uint32_t c_hi = pts[i].cct_k;
            const uint32_t c_lo = pts[i + 1U].cct_k;
            if (cct_k <= c_hi && cct_k >= c_lo && c_hi > c_lo) {
                const uint32_t num = c_hi - cct_k;
                const uint32_t den = c_hi - c_lo;
                rg_q10 = (uint32_t)((int32_t)pts[i].rg_q10 +
                    (((int32_t)pts[i + 1U].rg_q10 - (int32_t)pts[i].rg_q10) * (int32_t)num) / (int32_t)den);
                bg_q10 = (uint32_t)((int32_t)pts[i].bg_q10 +
                    (((int32_t)pts[i + 1U].bg_q10 - (int32_t)pts[i].bg_q10) * (int32_t)num) / (int32_t)den);
                break;
            }
        }
    }

    if (rg_q10 < 128U) rg_q10 = 128U;
    if (bg_q10 < 128U) bg_q10 = 128U;
    uint32_t gr = (1024U * 256U) / rg_q10;
    uint32_t gb = (1024U * 256U) / bg_q10;
    gr = clamp_u32(gr, 128U, 1024U);
    gb = clamp_u32(gb, 128U, 1024U);
    if (out_rg_gain_q8) *out_rg_gain_q8 = gr;
    if (out_bg_gain_q8) *out_bg_gain_q8 = gb;
}

void qcom_cam_isp_interp_ccm(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q10[9])
{
    if (!out_ccm_q10) return;
    const QcomCamCcmAnchor *anc = kChromatixCcm[sensor_idx(id)];

    if (cct_k <= anc[0].cct_k) {
        for (uint32_t k = 0U; k < 9U; k++) out_ccm_q10[k] = anc[0].m[k];
        return;
    }
    if (cct_k >= anc[4].cct_k) {
        for (uint32_t k = 0U; k < 9U; k++) out_ccm_q10[k] = anc[4].m[k];
        return;
    }

    for (uint32_t i = 0U; i < 4U; i++) {
        if (cct_k >= anc[i].cct_k && cct_k <= anc[i + 1U].cct_k) {
            const int32_t num = (int32_t)(cct_k - anc[i].cct_k);
            const int32_t den = (int32_t)(anc[i + 1U].cct_k - anc[i].cct_k);
            for (uint32_t k = 0U; k < 9U; k++) {
                const int32_t v0 = anc[i].m[k];
                const int32_t v1 = anc[i + 1U].m[k];
                out_ccm_q10[k] = (int16_t)(v0 + ((v1 - v0) * num) / den);
            }
            for (uint32_t r = 0U; r < 3U; r++) {
                const int32_t rsum = (int32_t)out_ccm_q10[r * 3U + 0U] +
                                     (int32_t)out_ccm_q10[r * 3U + 1U] +
                                     (int32_t)out_ccm_q10[r * 3U + 2U];
                out_ccm_q10[r * 3U + r] = (int16_t)(out_ccm_q10[r * 3U + r] + (1024 - rsum));
            }
            return;
        }
    }
}

void qcom_cam_isp_interp_ccm_q12(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q12[9])
{
    if (!out_ccm_q12) return;
    int16_t m10[9];
    qcom_cam_isp_interp_ccm(id, cct_k, m10);
    for (uint32_t k = 0U; k < 9U; k++) {
        out_ccm_q12[k] = (int16_t)((int32_t)m10[k] * 4);
    }
}

/* cc14_ipe_v2 matrix for the lux index and CCT, Q13, row-major RGB. The captured IPE packets (0x15768) hold the
 * IMX800 245..335 / 4700..5300 K node and the OV13B10 239..349 / 3600..4300 K node of these tables. */
void qcom_cam_isp_ccm_q13(QcomCamSensorId id, uint32_t lux_idx, uint32_t cct_k, int16_t out_ccm_q13[9])
{
    if (!out_ccm_q13) return;
    const QcomCamCcmSet *set = &kCc14Sets[sensor_idx(id)];
    const TrigSel lt = trig_select(set->lux, sizeof(set->lux[0]), set->count, (int32_t)lux_idx, 0);
    const QcomCamCcmLuxTier *l0 = &set->lux[lt.i0];
    const QcomCamCcmLuxTier *l1 = &set->lux[lt.i1];
    const TrigSel c0 = trig_select(l0->cct, sizeof(l0->cct[0]), l0->count, (int32_t)cct_k, 0);
    const TrigSel c1 = trig_select(l1->cct, sizeof(l1->cct[0]), l1->count, (int32_t)cct_k, 0);
    const int64_t wl = (int64_t)lt.w1_q16;
    const int64_t w0 = (int64_t)c0.w1_q16;
    const int64_t w1 = (int64_t)c1.w1_q16;
    for (uint32_t k = 0U; k < 9U; k++) {
        const int64_t a = l0->cct[c0.i0].m[k] * (65536 - w0) + l0->cct[c0.i1].m[k] * w0;
        const int64_t b = l1->cct[c1.i0].m[k] * (65536 - w1) + l1->cct[c1.i1].m[k] * w1;
        out_ccm_q13[k] = (int16_t)(((a / 256) * (65536 - wl) + (b / 256) * wl + (1LL << 23)) >> 24);
    }
}

/* Same matrix in Q10 with every row adding up to 1024, and in Q12 for the iOS metadata. */
static void awb_update_ccm(QcomCamAwbState *awb, QcomCamSensorId sid)
{
    int16_t m13[9];
    qcom_cam_isp_ccm_q13(sid, awb->lux_idx, awb->cct_k, m13);
    for (uint32_t r = 0U; r < 3U; r++) {
        int32_t sum = 0;
        for (uint32_t c = 0U; c < 3U; c++) {
            awb->ccm_q10[r * 3U + c] = (int16_t)(((int32_t)m13[r * 3U + c] + 4) >> 3);
            sum += (int32_t)awb->ccm_q10[r * 3U + c];
        }
        awb->ccm_q10[r * 4U] = (int16_t)((int32_t)awb->ccm_q10[r * 4U] + (1024 - sum));
    }
    for (uint32_t k = 0U; k < 9U; k++) awb->ccm_q12[k] = (int16_t)((int32_t)awb->ccm_q10[k] * 4);
}

/* ---- Multi-Zone 64x48 Chromatix AWB Weight Evaluators ---- */

static uint32_t awb_eval_illu_weight_q8(QcomCamSensorId id, uint32_t lux_idx, uint32_t cct_k)
{
    const QcomCamAwbIlluTier *tiers = kChromatixAwbIllu[sensor_idx(id)];
    /* Pick closest of the 3 lux tiers (0=Outdoor, 1=Indoor, 2=LowLight) */
    uint32_t ti = 1U;
    if (lux_idx <= tiers[0].lux_hi + 40U) ti = 0U;
    else if (lux_idx >= tiers[2].lux_lo - 40U) ti = 2U;

    const QcomCamAwbIlluTier *t = &tiers[ti];
    if (t->pt_count == 0U) return 128U;
    for (uint32_t i = 0U; i < t->pt_count; i++) {
        if (cct_k >= t->pts[i].cct_lo && cct_k <= t->pts[i].cct_hi) {
            return t->pts[i].weight_q8;
        }
        if (i + 1U < t->pt_count && cct_k > t->pts[i].cct_hi && cct_k < t->pts[i + 1U].cct_lo) {
            const uint32_t num = cct_k - t->pts[i].cct_hi;
            const uint32_t den = t->pts[i + 1U].cct_lo - t->pts[i].cct_hi;
            const int32_t w0 = (int32_t)t->pts[i].weight_q8;
            const int32_t w1 = (int32_t)t->pts[i + 1U].weight_q8;
            return (uint32_t)clamp_i32(w0 + ((w1 - w0) * (int32_t)num) / (int32_t)den, 0, 256);
        }
    }
    if (cct_k < t->pts[0].cct_lo) return t->pts[0].weight_q8;
    return t->pts[t->pt_count - 1U].weight_q8;
}

static uint32_t awb_eval_dist_weight_q8(QcomCamSensorId id, uint32_t lux_idx,
                                        uint32_t cct_k, int32_t d_perp_q10)
{
    const QcomCamAwbDistTable *tbl = &kChromatixAwbDist[sensor_idx(id)];
    if (tbl->tier_count == 0U) return (isp_iabs32(d_perp_q10) <= 80) ? 256U : 0U;

    uint32_t ti = 0U;
    uint32_t best_d = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < tbl->tier_count; i++) {
        uint32_t d = 0U;
        if (lux_idx < tbl->tiers[i].lux_lo) d = tbl->tiers[i].lux_lo - lux_idx;
        else if (lux_idx > tbl->tiers[i].lux_hi) d = lux_idx - tbl->tiers[i].lux_hi;
        if (d < best_d) {
            best_d = d;
            ti = i;
        }
    }
    const QcomCamAwbDistTier *tier = &tbl->tiers[ti];
    if (tier->band_count == 0U) return 0U;

    /* Select highest matching CCT band (band 0 is <1500K reject; higher bands are daylight corridor) */
    uint32_t bi = tier->band_count - 1U;
    for (uint32_t b = 0U; b < tier->band_count; b++) {
        if (cct_k <= tier->bands[b].cct_hi) {
            bi = b;
            break;
        }
    }
    const QcomCamAwbDistBand *band = &tier->bands[bi];
    /* For daylight CCT > 3800K, widen symmetric corridor per spec §2.8.4 ([-0.060,+0.070]->1.0, 0.100->0) */
    if (cct_k >= 3800U && band->cct_hi < 3800U) {
        const int32_t ad = isp_iabs32(d_perp_q10);
        if (d_perp_q10 >= -61 && d_perp_q10 <= 72) return 256U;
        if (ad <= 94) return 128U;
        if (ad <= 104) return (uint32_t)((104 - ad) * 12);
        return 0U;
    }

    for (uint32_t p = 0U; p < 5U; p++) {
        const int32_t lo = band->pts[p].d_lo_q10;
        const int32_t hi = band->pts[p].d_hi_q10;
        if (d_perp_q10 >= lo && d_perp_q10 <= hi) {
            return band->pts[p].weight_q8;
        }
        if (p + 1U < 5U && d_perp_q10 > hi && d_perp_q10 < band->pts[p + 1U].d_lo_q10) {
            const int32_t num = d_perp_q10 - hi;
            const int32_t den = band->pts[p + 1U].d_lo_q10 - hi;
            const int32_t w0 = (int32_t)band->pts[p].weight_q8;
            const int32_t w1 = (int32_t)band->pts[p + 1U].weight_q8;
            return (uint32_t)clamp_i32(w0 + ((w1 - w0) * num) / den, 0, 256);
        }
    }
    return 0U;
}

static inline int point_in_box(uint32_t rg_q10, uint32_t bg_q10, const QcomCamAwbZoneBox *box)
{
    return (rg_q10 >= box->rg_min_q10 && rg_q10 <= box->rg_max_q10 &&
            bg_q10 >= box->bg_min_q10 && bg_q10 <= box->bg_max_q10) ? 1 : 0;
}

void qcom_cam_awb_init(QcomCamAwbState *awb, QcomCamSensorId id)
{
    if (!awb) return;
    for (size_t i = 0U; i < sizeof(*awb); i++) ((uint8_t *)awb)[i] = 0U;
    uint16_t grg = 500U, gbg = 600U;
    qcom_cam_isp_golden_d50(id, &grg, &gbg);
    awb->lux_idx        = 240U;
    awb->raw_rg_q10     = grg;
    awb->raw_bg_q10     = gbg;
    awb->prev_in_rg_q10 = grg;
    awb->prev_in_bg_q10 = gbg;
    awb->filt_rg_q10    = grg;
    awb->filt_bg_q10    = gbg;
    awb->cct_k          = 5000U;
    awb->gain_r_q12     = (1024U * 4096U) / (grg ? grg : 512U);
    awb->gain_g_q12     = 4096U;
    awb->gain_b_q12     = (1024U * 4096U) / (gbg ? gbg : 512U);
    awb->manual_r_q12   = awb->gain_r_q12;
    awb->manual_g_q12   = 4096U;
    awb->manual_b_q12   = awb->gain_b_q12;
    awb_update_ccm(awb, id);
}

void qcom_cam_awb_set_lock(QcomCamAwbState *awb, int lock)
{
    if (!awb) return;
    awb->locked = lock ? 1U : 0U;
}

void qcom_cam_awb_set_manual_gains(QcomCamAwbState *awb, uint32_t r_q12, uint32_t g_q12, uint32_t b_q12)
{
    if (!awb) return;
    awb->manual_gains = 1U;
    awb->manual_r_q12 = clamp_u32(r_q12 ? r_q12 : 4096U, 1024U, 32768U);
    awb->manual_g_q12 = clamp_u32(g_q12 ? g_q12 : 4096U, 1024U, 32768U);
    awb->manual_b_q12 = clamp_u32(b_q12 ? b_q12 : 4096U, 1024U, 32768U);
    awb->gain_r_q12   = awb->manual_r_q12;
    awb->gain_g_q12   = awb->manual_g_q12;
    awb->gain_b_q12   = awb->manual_b_q12;
}

void qcom_cam_awb_set_auto(QcomCamAwbState *awb)
{
    if (!awb) return;
    awb->manual_gains = 0U;
}

/* ---- Single-Pass 64x48 BG + 16x16 AE + 64-Bin Histogram + 16x12 LTM Stats ---- */

int qcom_cam_isp_collect_stats_raw10(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                     uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                     QcomCamCompactStats *out_stats)
{
    if (!raw || !cfg || !out_stats || raw_w < 4U || raw_h < 4U) return -1;
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;

    for (size_t i = 0U; i < sizeof(*out_stats); i++) ((uint8_t *)out_stats)[i] = 0U;

    const QcomCamSensorId sid = cfg->sensor_id;
    const unsigned sidx = sensor_idx(sid);
    const uint32_t again_q8 = cfg->analog_gain_q8 ? cfg->analog_gain_q8 : 256U;
    uint16_t bls[4];
    qcom_cam_isp_black_level_for_gain(sid, again_q8, bls);
    const uint32_t sat_thr = kChromatixAwbTempConv[sidx].sat_thresh_10b; /* 964 */
    const QcomCamAwbMlczTable *mlcz = &kChromatixAwbMlcz[sidx];

    /* Optional module-to-golden EEPROM ratio (Q10) using sensorCalV1 golden D50 */
    uint16_t g_rg = cfg->golden_rg_q10;
    uint16_t g_bg = cfg->golden_bg_q10;
    if (g_rg < 200U || g_bg < 200U) {
        qcom_cam_isp_golden_d50(sid, &g_rg, &g_bg);
    }
    uint32_t cal_r_q10 = 1024U;
    uint32_t cal_b_q10 = 1024U;
    if (cfg->eeprom_rg_q10 >= 200U) {
        cal_r_q10 = clamp_u32(((uint32_t)g_rg * 1024U) / (uint32_t)cfg->eeprom_rg_q10, 768U, 1365U);
    }
    if (cfg->eeprom_bg_q10 >= 200U) {
        cal_b_q10 = clamp_u32(((uint32_t)g_bg * 1024U) / (uint32_t)cfg->eeprom_bg_q10, 768U, 1365U);
    }

    uint32_t ae_sum[QCOM_CAM_AE_GRID_CELLS];
    uint16_t ae_cnt[QCOM_CAM_AE_GRID_CELLS];
    uint32_t ltm_sum[QCOM_CAM_LTM_CELLS];
    uint16_t ltm_cnt[QCOM_CAM_LTM_CELLS];
    for (uint32_t i = 0U; i < QCOM_CAM_AE_GRID_CELLS; i++) { ae_sum[i] = 0U; ae_cnt[i] = 0U; }
    for (uint32_t i = 0U; i < QCOM_CAM_LTM_CELLS; i++)     { ltm_sum[i] = 0U; ltm_cnt[i] = 0U; }

    uint64_t total_g = 0ULL;
    uint32_t total_cnt = 0U;
    uint32_t sat_cnt = 0U;
    uint32_t dark_cnt = 0U;

    /* 64x48 BG grid (exact bgStatsConfigV1 geometry); each zone samples a representative Bayer 2x2 quad */
    const uint32_t quad_mask = cfg->remosaic_type ? ~3U : ~1U;
    const uint32_t quad_max_x = (raw_w > (cfg->remosaic_type ? 4U : 2U))
                                    ? ((raw_w - (cfg->remosaic_type ? 4U : 2U)) & quad_mask) : 0U;
    const uint32_t quad_max_y = (raw_h > (cfg->remosaic_type ? 4U : 2U))
                                    ? ((raw_h - (cfg->remosaic_type ? 4U : 2U)) & quad_mask) : 0U;

    for (uint32_t gy = 0U; gy < QCOM_CAM_BG_GRID_H; gy++) {
        uint32_t sy = (((gy * 2U + 1U) * raw_h) / (QCOM_CAM_BG_GRID_H * 2U)) & quad_mask;
        if (sy > quad_max_y) sy = quad_max_y;
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + (cfg->remosaic_type ? (size_t)raw_stride * 2U : (size_t)raw_stride);
        const uint32_t ae_y  = (gy * QCOM_CAM_AE_GRID_H) / QCOM_CAM_BG_GRID_H;
        const uint32_t ltm_y = (gy * QCOM_CAM_LTM_GRID_H) / QCOM_CAM_BG_GRID_H;

        for (uint32_t gx = 0U; gx < QCOM_CAM_BG_GRID_W; gx++) {
            uint32_t sx = (((gx * 2U + 1U) * raw_w) / (QCOM_CAM_BG_GRID_W * 2U)) & quad_mask;
            if (sx > quad_max_x) sx = quad_max_x;

            const uint32_t step = cfg->remosaic_type ? 2U : 1U;
            const uint16_t raw00 = qcom_cam_raw10_px10(r0, sx);
            const uint16_t raw01 = qcom_cam_raw10_px10(r0, sx + step);
            const uint16_t raw10 = qcom_cam_raw10_px10(r1, sx);
            const uint16_t raw11 = qcom_cam_raw10_px10(r1, sx + step);

            const uint32_t ch00 = bayer_channel(cfg->bayer_fmt, 0U, 0U);
            const uint32_t ch01 = bayer_channel(cfg->bayer_fmt, 1U, 0U);
            const uint32_t ch10 = bayer_channel(cfg->bayer_fmt, 0U, 1U);
            const uint32_t ch11 = bayer_channel(cfg->bayer_fmt, 1U, 1U);

            const int32_t p00 = (raw00 > bls[ch00]) ? ((int32_t)raw00 - (int32_t)bls[ch00]) : 0;
            const int32_t p01 = (raw01 > bls[ch01]) ? ((int32_t)raw01 - (int32_t)bls[ch01]) : 0;
            const int32_t p10 = (raw10 > bls[ch10]) ? ((int32_t)raw10 - (int32_t)bls[ch10]) : 0;
            const int32_t p11 = (raw11 > bls[ch11]) ? ((int32_t)raw11 - (int32_t)bls[ch11]) : 0;

            int32_t rr = 0, gg = 0, bb = 0;
            split_bayer(cfg->bayer_fmt, p00, p01, p10, p11, &rr, &gg, &bb);

            /* Accumulate gray-world fallback & AE / LTM / histogram stats */
            out_stats->raw_sum_r += (uint64_t)rr;
            out_stats->raw_sum_g += (uint64_t)gg;
            out_stats->raw_sum_b += (uint64_t)bb;
            out_stats->raw_samples++;

            /* bgStatsConfigV1 BT.601 RGB-to-Y weights [0.2988, 0.5869, 0.1137] -> Q10 [306, 601, 116] */
            const uint32_t y10 = clamp_u32(((uint32_t)rr * 306U + (uint32_t)gg * 601U + (uint32_t)bb * 116U + 512U) >> 10, 0U, 1023U);
            total_g += (uint64_t)gg;
            total_cnt++;

            const uint32_t hbin = y10 >> 4; /* 0..63 */
            out_stats->hist64[hbin]++;
            if (raw00 >= sat_thr || raw01 >= sat_thr || raw10 >= sat_thr || raw11 >= sat_thr) {
                sat_cnt++;
            }
            if (y10 < 32U) {
                dark_cnt++;
            }

            const uint32_t ae_idx = ae_y * QCOM_CAM_AE_GRID_W + (gx * QCOM_CAM_AE_GRID_W) / QCOM_CAM_BG_GRID_W;
            ae_sum[ae_idx] += (y10 >> 2); /* 0..255 linear */
            ae_cnt[ae_idx]++;

            const uint32_t ltm_idx = ltm_y * QCOM_CAM_LTM_GRID_W + (gx * QCOM_CAM_LTM_GRID_W) / QCOM_CAM_BG_GRID_W;
            ltm_sum[ltm_idx] += y10;
            ltm_cnt[ltm_idx]++;

            /* Multi-zone BG AWB filtering: exclude saturated (>= 964) & deep-noise (< 16) cells */
            if (raw00 >= sat_thr || raw01 >= sat_thr || raw10 >= sat_thr || raw11 >= sat_thr) {
                continue;
            }
            if (gg < 16) {
                continue;
            }
            out_stats->bg_valid_zones++;

            /* Module-to-golden space conversion using sensorCalV1 golden D50 */
            const uint32_t rg_mod = ((uint32_t)rr * 1024U) / (uint32_t)gg;
            const uint32_t bg_mod = ((uint32_t)bb * 1024U) / (uint32_t)gg;
            const uint32_t rg_g   = (rg_mod * cal_r_q10 + 512U) >> 10;
            const uint32_t bg_g   = (bg_mod * cal_b_q10 + 512U) >> 10;

            /* SFMLCZV1 daylight & fluorescent zone detection */
            if (point_in_box(rg_g, bg_g, &mlcz->day_detect[0]) ||
                point_in_box(rg_g, bg_g, &mlcz->day_detect[1])) {
                out_stats->bg_day_zones++;
            }
            if (point_in_box(rg_g, bg_g, &mlcz->fl_detect[0]) ||
                point_in_box(rg_g, bg_g, &mlcz->fl_detect[1])) {
                out_stats->bg_fl_zones++;
            }

            /* Project onto sensor refPtV1 Planckian locus & evaluate SFDistWVV1 * SFIlluWVV1 */
            uint32_t cell_cct = 5000U;
            int32_t  d_perp = 0;
            project_onto_refpts(sid, rg_g, bg_g, &cell_cct, &d_perp);

            const uint32_t w_dist = awb_eval_dist_weight_q8(sid, cfg->lux_idx, cell_cct, d_perp);
            if (w_dist == 0U) continue;
            uint32_t w_illu = awb_eval_illu_weight_q8(sid, cfg->lux_idx, cell_cct);
            if (w_illu < 8U) w_illu = 8U; /* Preserve non-zero tail sensitivity when corridor matches */
            const uint32_t w = (w_dist * w_illu + 128U) >> 8;
            if (w == 0U) continue;

            int in_yellow_mlcz = 0;
            for (uint32_t z = 0U; z < 5U; z++) {
                if (point_in_box(rg_g, bg_g, &mlcz->yellow_mlcz[z])) {
                    in_yellow_mlcz = 1;
                    break;
                }
            }
            if (in_yellow_mlcz) {
                out_stats->bg_mlcz_zones++;
                out_stats->awb_mlcz_rg += (uint64_t)rg_g * w;
                out_stats->awb_mlcz_bg += (uint64_t)bg_g * w;
                out_stats->awb_mlcz_w  += (uint64_t)w;
            } else {
                out_stats->awb_sum_rg += (uint64_t)rg_g * w;
                out_stats->awb_sum_bg += (uint64_t)bg_g * w;
                out_stats->awb_sum_w  += (uint64_t)w;
            }
        }
    }

    /* Finalize 16x16 AE grid & Center-Weighted linear luma */
    uint64_t w_num = 0ULL, w_den = 0ULL;
    for (uint32_t r = 0U; r < QCOM_CAM_AE_GRID_H; r++) {
        for (uint32_t c = 0U; c < QCOM_CAM_AE_GRID_W; c++) {
            const uint32_t i = r * QCOM_CAM_AE_GRID_W + c;
            const uint8_t lv = (ae_cnt[i] > 0U) ? (uint8_t)clamp_u32(ae_sum[i] / ae_cnt[i], 0U, 255U) : 0U;
            out_stats->ae_luma8[i] = lv;
            const uint32_t wt = kChromatixAeCenter16x16[r][c];
            w_num += (uint64_t)lv * wt;
            w_den += (uint64_t)wt;
        }
    }
    for (uint32_t i = 0U; i < QCOM_CAM_LTM_CELLS; i++) {
        out_stats->ltm_luma_16x12[i] = (ltm_cnt[i] > 0U)
                                           ? (uint16_t)clamp_u32(ltm_sum[i] / ltm_cnt[i], 0U, 1023U)
                                           : 0U;
    }

    out_stats->avg_luma10     = (total_cnt > 0U) ? (uint32_t)(total_g / total_cnt) : 0U;
    out_stats->weighted_luma8 = (w_den > 0ULL)   ? (uint32_t)((w_num + (w_den >> 1)) / w_den) : 0U;
    out_stats->sat_ratio_q10  = (total_cnt > 0U) ? ((sat_cnt  * 1024U) / total_cnt) : 0U;
    out_stats->dark_ratio_q10 = (total_cnt > 0U) ? ((dark_cnt * 1024U) / total_cnt) : 0U;

    /* 5th and 98th percentile luma (0..255) from 64-bin histogram */
    const uint32_t t05 = (total_cnt * 5U) / 100U;
    const uint32_t t98 = (total_cnt * 98U) / 100U;
    uint32_t acc = 0U;
    uint32_t p05 = 0U, p98 = 0U;
    int got05 = 0, got98 = 0;
    for (uint32_t b = 0U; b < QCOM_CAM_HIST_BINS; b++) {
        acc += out_stats->hist64[b];
        if (!got05 && acc >= t05) { p05 = b * 4U + 2U; got05 = 1; }
        if (!got98 && acc >= t98) { p98 = b * 4U + 2U; got98 = 1; }
    }
    out_stats->p05_luma8     = clamp_u32(p05, 0U, 255U);
    out_stats->p98_luma8     = clamp_u32(p98, 0U, 255U);
    out_stats->high_contrast = (out_stats->p98_luma8 > out_stats->p05_luma8 + 110U) ? 1U : 0U;
    out_stats->valid         = 1U;
    return 0;
}

/* ---- Multi-Zone 64x48 Chromatix AWB Step (IIR, MLCZ, Lock, Manual, 5-CCT CCM) ---- */

void qcom_cam_isp_awb_step(QcomCamAwbState *awb, const QcomCamIspConfig *cfg,
                           const QcomCamCompactStats *stats)
{
    if (!awb || !cfg || !stats || !stats->valid) return;
    const QcomCamSensorId sid = cfg->sensor_id;
    const unsigned sidx = sensor_idx(sid);
    const QcomCamAwbTempConv *tc = &kChromatixAwbTempConv[sidx];
    const QcomCamAwbMlczTable *mlcz = &kChromatixAwbMlcz[sidx];

    awb->lux_idx     = cfg->lux_idx;
    awb->valid_zones = stats->bg_valid_zones;

    /* Compute module-to-golden EEPROM ratio (Q10) anchored to sensorCalV1 */
    uint16_t g_rg = cfg->golden_rg_q10;
    uint16_t g_bg = cfg->golden_bg_q10;
    if (g_rg < 200U || g_bg < 200U) {
        qcom_cam_isp_golden_d50(sid, &g_rg, &g_bg);
    }
    uint32_t cal_r_q10 = 1024U;
    uint32_t cal_b_q10 = 1024U;
    if (cfg->eeprom_rg_q10 >= 200U) {
        cal_r_q10 = clamp_u32(((uint32_t)g_rg * 1024U) / (uint32_t)cfg->eeprom_rg_q10, 768U, 1365U);
    }
    if (cfg->eeprom_bg_q10 >= 200U) {
        cal_b_q10 = clamp_u32(((uint32_t)g_bg * 1024U) / (uint32_t)cfg->eeprom_bg_q10, 768U, 1365U);
    }

    /* Manual explicit RGB gains mode (takes precedence over auto-AWB lock) */
    if (awb->manual_gains) {
        awb->gain_r_q12 = awb->manual_r_q12;
        awb->gain_g_q12 = awb->manual_g_q12 ? awb->manual_g_q12 : 4096U;
        awb->gain_b_q12 = awb->manual_b_q12;
        const uint32_t rg_est = (awb->gain_g_q12 * 1024U) / (awb->gain_r_q12 ? awb->gain_r_q12 : 4096U);
        const uint32_t bg_est = (awb->gain_g_q12 * 1024U) / (awb->gain_b_q12 ? awb->gain_b_q12 : 4096U);
        awb->cct_k = qcom_cam_isp_estimate_cct(sid, (rg_est * cal_r_q10 + 512U) >> 10,
                                               (bg_est * cal_b_q10 + 512U) >> 10);
        awb_update_ccm(awb, sid);
        awb->initialized = 1U;
        return;
    }

    /* Locked AWB holds gains & CCM completely frozen */
    if (awb->locked && awb->initialized) {
        return;
    }

    /* Manual WB temperature mode (wb_auto == 0) */
    if (!cfg->wb_auto) {
        uint32_t cct = cfg->wb_temp_k ? cfg->wb_temp_k : 5000U;
        cct = clamp_u32(cct, 1900U, 8500U);
        uint32_t rg8 = 256U, bg8 = 256U;
        qcom_cam_isp_wb_gains_for_cct(sid, cct, &rg8, &bg8);
        awb->cct_k      = cct;
        awb->gain_r_q12 = (uint32_t)(((uint64_t)rg8 * 16ULL * (uint64_t)cal_r_q10 + 512ULL) >> 10);
        awb->gain_g_q12 = 4096U;
        awb->gain_b_q12 = (uint32_t)(((uint64_t)bg8 * 16ULL * (uint64_t)cal_b_q10 + 512ULL) >> 10);
        awb_update_ccm(awb, sid);
        awb->initialized = 1U;
        return;
    }

    /* Multi-zone Chromatix AWB: SFMLCZV1 daylight yellow rejection */
    const int day_active = (stats->bg_valid_zones > 0U &&
                            stats->bg_day_zones * 10U > stats->bg_valid_zones) ? 1 : 0;
    awb->mlcz_day_active = (uint8_t)day_active;
    awb->mlcz_rejected_zones = day_active ? stats->bg_mlcz_zones : 0U;

    const uint64_t mlcz_scale = day_active ? (uint64_t)mlcz->atten_q8 : 256ULL; /* 64 = 0.25x */
    const uint64_t tot_w  = stats->awb_sum_w  + ((stats->awb_mlcz_w  * mlcz_scale) >> 8);
    const uint64_t tot_rg = stats->awb_sum_rg + ((stats->awb_mlcz_rg * mlcz_scale) >> 8);
    const uint64_t tot_bg = stats->awb_sum_bg + ((stats->awb_mlcz_bg * mlcz_scale) >> 8);

    uint32_t raw_rg_q10, raw_bg_q10;
    int used_multizone = 0;

    if (tot_w >= 64ULL) {
        /* Multi-zone Chromatix corridor succeeded */
        raw_rg_q10 = clamp_u32((uint32_t)(tot_rg / tot_w), 160U, 1800U);
        raw_bg_q10 = clamp_u32((uint32_t)(tot_bg / tot_w), 160U, 1800U);
        used_multizone = 1;
    } else {
        /* Monochromatic or off-locus fallback: clamped gray-world preserving EEPROM cal */
        const uint64_t sg = stats->raw_sum_g + 1ULL;
        const uint64_t sr = stats->raw_sum_r + 1ULL;
        const uint64_t sb = stats->raw_sum_b + 1ULL;
        const uint32_t rg_mod = clamp_u32((uint32_t)((sr * 1024ULL) / sg), 341U, 2048U);
        const uint32_t bg_mod = clamp_u32((uint32_t)((sb * 1024ULL) / sg), 341U, 2048U);
        raw_rg_q10 = (rg_mod * cal_r_q10 + 512U) >> 10;
        raw_bg_q10 = (bg_mod * cal_b_q10 + 512U) >> 10;
    }

    awb->raw_rg_q10 = raw_rg_q10;
    awb->raw_bg_q10 = raw_bg_q10;

    if (!awb->initialized) {
        awb->prev_in_rg_q10 = raw_rg_q10;
        awb->prev_in_bg_q10 = raw_bg_q10;
        awb->filt_rg_q10    = raw_rg_q10;
        awb->filt_bg_q10    = raw_bg_q10;
        awb->initialized    = 1U;
    } else {
        /* tmpConvV1 hysteresis deadband (+/-12 in Q10) suppresses micro-jitter */
        const int32_t dr = isp_iabs32((int32_t)raw_rg_q10 - (int32_t)awb->filt_rg_q10);
        const int32_t db = isp_iabs32((int32_t)raw_bg_q10 - (int32_t)awb->filt_bg_q10);
        if (dr > (int32_t)tc->hysteresis_q10 || db > (int32_t)tc->hysteresis_q10) {
            /* Exact temporalAWBV1 IIR: y[n] = (251*(x[n]+x[n-1]) + 522*y[n-1] + 512) >> 10 */
            const uint32_t c_in  = tc->iir_in_q10;
            const uint32_t c_out = tc->iir_out_q10;
            const uint32_t new_rg = (c_in * (raw_rg_q10 + awb->prev_in_rg_q10) +
                                     c_out * awb->filt_rg_q10 + 512U) >> 10;
            const uint32_t new_bg = (c_in * (raw_bg_q10 + awb->prev_in_bg_q10) +
                                     c_out * awb->filt_bg_q10 + 512U) >> 10;
            awb->prev_in_rg_q10 = raw_rg_q10;
            awb->prev_in_bg_q10 = raw_bg_q10;
            awb->filt_rg_q10    = new_rg;
            awb->filt_bg_q10    = new_bg;
        }
    }
    awb->frame_count++;

    /* Continuous CCT along 10-point refPtV1 locus */
    awb->cct_k = qcom_cam_isp_estimate_cct(sid, awb->filt_rg_q10, awb->filt_bg_q10);

    /* Convert smoothed golden-space ratio back to module gains:
     * rg_mod = rg_golden / cal_r -> gain_r = (1/rg_mod) = cal_r / rg_golden! */
    const uint32_t denom_r = awb->filt_rg_q10 ? awb->filt_rg_q10 : 512U;
    const uint32_t denom_b = awb->filt_bg_q10 ? awb->filt_bg_q10 : 512U;
    uint32_t gr_q12, gb_q12;
    if (used_multizone) {
        gr_q12 = (uint32_t)(((uint64_t)cal_r_q10 * 4096ULL + (denom_r >> 1)) / denom_r);
        gb_q12 = (uint32_t)(((uint64_t)cal_b_q10 * 4096ULL + (denom_b >> 1)) / denom_b);
        gr_q12 = clamp_u32(gr_q12, 2048U, 24576U);
        gb_q12 = clamp_u32(gb_q12, 2048U, 24576U);
    } else {
        /* Clamped gray-world fallback: gain_r = (sum_g / sum_r) * cal_r, clamped [0.5x..3.0x] */
        const uint64_t sg = stats->raw_sum_g + 1ULL;
        const uint64_t sr = stats->raw_sum_r + 1ULL;
        const uint64_t sb = stats->raw_sum_b + 1ULL;
        gr_q12 = (uint32_t)((((sg * 4096ULL) / sr) * (uint64_t)cal_r_q10 + 512ULL) >> 10);
        gb_q12 = (uint32_t)((((sg * 4096ULL) / sb) * (uint64_t)cal_b_q10 + 512ULL) >> 10);
        gr_q12 = clamp_u32(gr_q12, 2048U, 12288U);
        gb_q12 = clamp_u32(gb_q12, 2048U, 12288U);
    }
    awb->gain_r_q12 = gr_q12;
    awb->gain_g_q12 = 4096U;
    awb->gain_b_q12 = gb_q12;

    awb_update_ccm(awb, sid);
}

/* ---- Stage 0b: Directional Quad-Bayer 2x2 Remosaic (xcfaremosaic20_sfe_v2) ---- */

static uint16_t remosaic_pixel_window(const uint16_t *win, uint32_t stride,
                                      int32_t x, int32_t y, int32_t w, int32_t h,
                                      QcomCamBayerFmt fmt)
{
    const uint32_t qch = quad_channel(fmt, (uint32_t)x, (uint32_t)y);
    const uint32_t bch = bayer_channel(fmt, (uint32_t)x, (uint32_t)y);
    const uint16_t center = win[(uint32_t)y * stride + (uint32_t)x];
    if (qch == bch) {
        return center; /* Native color site (4 of 16 positions in 4x4 macro-cell) */
    }

    /* Directional gradients from native quad neighborhood */
    const int32_t xm1 = (x > 0) ? (x - 1) : 0;
    const int32_t xp1 = (x + 1 < w) ? (x + 1) : (w - 1);
    const int32_t ym1 = (y > 0) ? (y - 1) : 0;
    const int32_t yp1 = (y + 1 < h) ? (y + 1) : (h - 1);
    const int32_t dh = isp_iabs32((int32_t)win[(uint32_t)y * stride + (uint32_t)xm1] -
                                  (int32_t)win[(uint32_t)y * stride + (uint32_t)xp1]);
    const int32_t dv = isp_iabs32((int32_t)win[(uint32_t)ym1 * stride + (uint32_t)x] -
                                  (int32_t)win[(uint32_t)yp1 * stride + (uint32_t)x]);

    const uint32_t er_q8 = kChromatixXcfa.edge_ratio_q8; /* 384 = 1.5x */
    uint32_t wh = kChromatixXcfa.w_h_q8;
    uint32_t wv = kChromatixXcfa.w_v_q8;
    uint32_t wd = kChromatixXcfa.w_d_q8;
    if ((uint32_t)dh * 256U + 256U < (uint32_t)dv * er_q8) {
        wh *= 3U;
    } else if ((uint32_t)dv * 256U + 256U < (uint32_t)dh * er_q8) {
        wv *= 3U;
    }

    /* Interpolate target Bayer color from 5x5 window using directional & distance weights */
    uint32_t sum_t = 0U, sum_w = 0U;
    uint32_t sum_q = 0U, cnt_q = 0U;
    for (int32_t dy = -2; dy <= 2; dy++) {
        const int32_t ny = clamp_i32(y + dy, 0, h - 1);
        for (int32_t dx = -2; dx <= 2; dx++) {
            const int32_t nx = clamp_i32(x + dx, 0, w - 1);
            const uint32_t nch = quad_channel(fmt, (uint32_t)nx, (uint32_t)ny);
            const uint16_t nv = win[(uint32_t)ny * stride + (uint32_t)nx];
            if (nch == bch) {
                uint32_t wt;
                if (dy == 0)      wt = wh * ((isp_iabs32(dx) == 1) ? 2U : 1U);
                else if (dx == 0) wt = wv * ((isp_iabs32(dy) == 1) ? 2U : 1U);
                else              wt = wd;
                sum_t += (uint32_t)nv * wt;
                sum_w += wt;
            }
            if (nch == qch && (isp_iabs32(dx) <= 1 && isp_iabs32(dy) <= 1)) {
                sum_q += nv;
                cnt_q++;
            }
        }
    }

    int32_t base = (sum_w > 0U) ? (int32_t)((sum_t + (sum_w >> 1)) / sum_w) : (int32_t)center;
    if (cnt_q > 0U) {
        const int32_t q_avg = (int32_t)(sum_q / cnt_q);
        const int32_t hf = (int32_t)center - q_avg;
        const int32_t inj = clamp_i32((hf * (int32_t)kChromatixXcfa.crosstalk_q8) >> 8,
                                      -(int32_t)kChromatixXcfa.pdpc_fmin,
                                      (int32_t)kChromatixXcfa.pdpc_fmax);
        base += inj;
    }
    return (uint16_t)clamp_10(base);
}

int qcom_cam_isp_remosaic_quad_block(const uint16_t *in_quad, uint32_t w, uint32_t h,
                                     QcomCamBayerFmt fmt, uint16_t *out_bayer)
{
    if (!in_quad || !out_bayer || w < 4U || h < 4U) return -1;
    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            out_bayer[y * w + x] = remosaic_pixel_window(in_quad, w, (int32_t)x, (int32_t)y,
                                                         (int32_t)w, (int32_t)h, fmt);
        }
    }
    return 0;
}

/* ---- Stage 5 Helper: Fused TMC14 DRC + Gamma15 1024-Entry LUT ---- */

static void build_fused_tone_lut(QcomCamSensorId id, uint32_t lux_idx,
                                 uint8_t use_ltm, uint8_t use_sensor_gamma,
                                 uint16_t ltm_master_q8, uint8_t out_lut[1024])
{
    const uint8_t *g257 = use_sensor_gamma ? kChromatixGamma[sensor_idx(id)] : NULL;
    const QcomCamChromatixTmcTable *tmc_tbl = &kChromatixTmc[sensor_idx(id)];

    /* Lookup matching TMC14 DRC dark_boost / bright_sup by lux_idx */
    uint32_t tmc_dark_q8 = 0U;
    uint32_t tmc_bright_q8 = 0U;
    if (use_ltm && ltm_master_q8 > 0U && tmc_tbl->count > 0U) {
        uint32_t best = 0U, best_d = 0xFFFFFFFFU;
        for (uint32_t i = 0U; i < tmc_tbl->count; i++) {
            uint32_t d = 0U;
            if (lux_idx < tmc_tbl->entries[i].lux_lo) d = tmc_tbl->entries[i].lux_lo - lux_idx;
            else if (lux_idx > tmc_tbl->entries[i].lux_hi) d = lux_idx - tmc_tbl->entries[i].lux_hi;
            if (d < best_d) { best_d = d; best = i; }
        }
        tmc_dark_q8   = (tmc_tbl->entries[best].dark_boost_q8 * ltm_master_q8) >> 9;
        tmc_bright_q8 = (tmc_tbl->entries[best].bright_sup_q8 * ltm_master_q8) >> 9;
        if (tmc_dark_q8 > 96U)   tmc_dark_q8   = 96U;
        if (tmc_bright_q8 > 64U) tmc_bright_q8 = 64U;
    }

    for (uint32_t v = 0U; v < 1024U; v++) {
        uint32_t lin = v;
        if (tmc_dark_q8 > 0U || tmc_bright_q8 > 0U) {
            /* Gentle monotonic S-curve DRC: lift shadows smoothly, compress top highlights */
            const uint32_t inv = 1023U - v;
            const uint32_t shadow_w = (inv * inv) >> 10; /* 0..1023, peaks in shadows */
            const uint32_t hi_w     = (v * v) >> 10;     /* 0..1023, peaks in highlights */
            const int32_t lift = (int32_t)((v * shadow_w * tmc_dark_q8) >> 18);
            const int32_t roll = (int32_t)((inv * hi_w * tmc_bright_q8) >> 18);
            lin = (uint32_t)clamp_10((int32_t)v + lift - roll);
        }
        uint8_t gv;
        if (g257) {
            const uint32_t idx  = lin >> 2;
            const uint32_t frac = lin & 3U;
            const uint32_t g0   = g257[idx];
            const uint32_t g1   = g257[idx + 1U];
            gv = (uint8_t)((g0 * (4U - frac) + g1 * frac + 2U) >> 2);
        } else {
            gv = kGammaLut[lin >> 2];
        }
        out_lut[v] = gv;
    }
    out_lut[0]    = 0U;
    out_lut[1023] = 255U;
}

/* ---- Prepare Shared Per-Frame Read-Only Context ---- */

int qcom_cam_isp_prepare_frame_ctx(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                   uint32_t dst_w, uint32_t dst_h,
                                   QcomCamCompactStats *opt_stats,
                                   QcomCamIspFrameCtx *out_ctx)
{
    if (!raw || !cfg || !out_ctx || raw_w < 4U || raw_h < 4U || dst_w < 2U || dst_h < 1U) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;

    for (size_t i = 0U; i < sizeof(*out_ctx); i++) ((uint8_t *)out_ctx)[i] = 0U;

    const QcomCamSensorId sid = cfg->sensor_id;
    const unsigned sidx = sensor_idx(sid);
    const uint32_t again_q8 = cfg->analog_gain_q8 ? cfg->analog_gain_q8 : 256U;

    /* Resolve orientation transform */
    QcomCamIspTransform xform = QCOM_CAM_ISP_XFORM_NONE;
    if (cfg->orientation_compensate) {
        if (cfg->transform != QCOM_CAM_ISP_XFORM_NONE) {
            xform = cfg->transform;
        } else if (cfg->mount_roll_deg == 90U) {
            xform = QCOM_CAM_ISP_XFORM_ROT90_CW;
        } else if (cfg->mount_roll_deg == 270U) {
            xform = cfg->front_mirror ? QCOM_CAM_ISP_XFORM_ROT270_HMIR : QCOM_CAM_ISP_XFORM_ROT270_CW;
        } else if (cfg->front_mirror) {
            xform = QCOM_CAM_ISP_XFORM_HMIRROR;
        }
    }
    const int rot90 = (xform == QCOM_CAM_ISP_XFORM_ROT90_CW ||
                       xform == QCOM_CAM_ISP_XFORM_ROT270_CW ||
                       xform == QCOM_CAM_ISP_XFORM_ROT270_HMIR);
    const uint32_t work_w = rot90 ? dst_h : dst_w;
    const uint32_t work_h = rot90 ? dst_w : dst_h;

    /* Collect compact 64x48 BG + 16x16 AE + 64-bin Histogram + 16x12 LTM stats */
    QcomCamCompactStats local_stats;
    QcomCamCompactStats *st = opt_stats ? opt_stats : &local_stats;
    if (qcom_cam_isp_collect_stats_raw10(raw, raw_w, raw_h, raw_stride, cfg, st) != 0) {
        return -3;
    }

    /* Run multi-zone Chromatix AWB (persistent if cfg->awb_state supplied, else one-shot) */
    QcomCamAwbState local_awb;
    QcomCamAwbState *awb = cfg->awb_state ? cfg->awb_state : &local_awb;
    if (!cfg->awb_state) {
        qcom_cam_awb_init(&local_awb, sid);
    }
    qcom_cam_isp_awb_step(awb, cfg, st);

    /* Exposure digital gain: single-master AE supplies synchronized digital_gain_q8 (ae_auto == 0) */
    uint32_t dgain_q8;
    if (cfg->ae_auto) {
        const uint32_t ag10 = st->avg_luma10;
        dgain_q8 = (ag10 >= 16U) ? ((256U * 256U) / ag10) : (16U * 256U);
        dgain_q8 = clamp_u32(dgain_q8, 128U, 12U * 256U);
    } else {
        dgain_q8 = cfg->digital_gain_q8 ? cfg->digital_gain_q8 : 256U;
        dgain_q8 = clamp_u32(dgain_q8, 64U, 16U * 256U);
    }

    /* Combine WB gains (Q12) * synchronized exposure digital gain (Q8) -> Q8 pixel gains */
    const uint32_t gain_g_q8 = (uint32_t)(((uint64_t)dgain_q8 * (uint64_t)awb->gain_g_q12 + 2048ULL) >> 12);
    const uint32_t gain_r_q8 = (uint32_t)(((uint64_t)dgain_q8 * (uint64_t)awb->gain_r_q12 + 2048ULL) >> 12);
    const uint32_t gain_b_q8 = (uint32_t)(((uint64_t)dgain_q8 * (uint64_t)awb->gain_b_q12 + 2048ULL) >> 12);

    /* Dual-quality demosaic selector: 5x5 Hamilton-Adams vs fast 2x2 quad */
    uint8_t use_5x5 = 0U;
    if (cfg->quality == QCOM_CAM_ISP_QUALITY_HQ_5X5) {
        use_5x5 = 1U;
    } else if (cfg->quality == QCOM_CAM_ISP_QUALITY_FAST_2X2) {
        use_5x5 = 0U;
    } else {
        /* AUTO: 5x5 Hamilton-Adams when <60 fps AND scale < 1.5x (4K/12MP/still); 2x2 quad for >=60fps or >=1.5x downscale */
        use_5x5 = (cfg->target_fps < 60U && raw_w * 2U < work_w * 3U && raw_h * 2U < work_h * 3U) ? 1U : 0U;
    }

    /* Populate frame context */
    out_ctx->sensor_id             = sid;
    out_ctx->fmt                   = cfg->bayer_fmt;
    out_ctx->xform                 = xform;
    out_ctx->use_5x5               = use_5x5;
    out_ctx->use_remosaic          = (cfg->remosaic_type != 0U) ? 1U : 0U;
    out_ctx->use_bpc               = cfg->use_bpc;
    out_ctx->use_anr               = (cfg->use_anr && again_q8 >= 2U * 256U) ? 1U : 0U;
    out_ctx->use_ltm               = cfg->use_ltm;
    out_ctx->use_asf               = cfg->use_asf;
    out_ctx->use_ccm               = cfg->use_ccm;
    out_ctx->use_bt709             = cfg->use_bt709;
    out_ctx->full_range            = cfg->full_range;
    out_ctx->brightness            = clamp_i32(cfg->brightness_offset, -64, 64);
    out_ctx->raw_w                 = raw_w;
    out_ctx->raw_h                 = raw_h;
    out_ctx->raw_stride            = raw_stride;
    out_ctx->work_w                = work_w;
    out_ctx->work_h                = work_h;
    out_ctx->dst_w                 = dst_w;
    out_ctx->dst_h                 = dst_h;
    out_ctx->gain_r_q8             = gain_r_q8;
    out_ctx->gain_g_q8             = gain_g_q8;
    out_ctx->gain_b_q8             = gain_b_q8;
    out_ctx->lsc                   = (cfg->lsc && cfg->lsc->valid) ? cfg->lsc : NULL;
    out_ctx->prev_y                = cfg->prev_y;
    out_ctx->prev_y_stride         = cfg->prev_y_stride;
    out_ctx->prev_uv               = cfg->prev_uv;
    out_ctx->prev_uv_stride        = cfg->prev_uv_stride;

    /* Per-channel gain-adaptive BLS */
    qcom_cam_isp_black_level_for_gain(sid, again_q8, out_ctx->bls_ch10);

    /* Demosaic36 thresholds */
    out_ctx->demosaic_noise_off    = kChromatixDemosaic36[sidx].edge_det_noise_off_10b;
    out_ctx->demosaic_dyna_clamp_g = kChromatixDemosaic36[sidx].en_dyna_clamp_g;

    /* BPC/PDPC gain-adaptive thresholds */
    qcom_cam_isp_bpc_params_for_gain(sid, again_q8, &out_ctx->bpc_fmax, &out_ctx->bpc_fmin,
                                     &out_ctx->bpc_hot_cor, &out_ctx->bpc_cold_cor, out_ctx->bpc_noise_q4);

    /* ANR14 & TF22 gain-adaptive denoise parameters */
    uint16_t tf_min = 0U;
    uint8_t  tf_light = 1U;
    qcom_cam_isp_denoise_params_for_gain(sid, again_q8, &out_ctx->anr_y_thr, &out_ctx->anr_c_thr,
                                         &out_ctx->tf_blend_y_max, &tf_min, &tf_light);
    out_ctx->tf_motion_thr = (uint16_t)clamp_u32(((uint32_t)out_ctx->anr_y_thr * 3U) >> 1, 6U, 96U);
    out_ctx->use_tnr = (cfg->use_tnr && cfg->prev_y != NULL && out_ctx->tf_blend_y_max > 0U &&
                        (!tf_light || again_q8 >= 2U * 256U || sid == QCOM_CAM_FRONT)) ? 1U : 0U;

    /* ASF35 gain-adaptive sharpening (0.45x Wide/Ultra override baked into l1_gain_eff_q8) */
    uint16_t asf_raw = 0U, asf_comp = 256U;
    qcom_cam_isp_asf_params_for_gain(sid, again_q8, &asf_raw, &out_ctx->asf_eff_gain_q8,
                                     &out_ctx->asf_clamp_pos, &out_ctx->asf_clamp_neg, &asf_comp);
    out_ctx->asf_coring_thr = (uint16_t)clamp_u32((uint32_t)out_ctx->anr_y_thr >> 2, 2U, 12U);

    /* LTM20 local gain map (16x12) + fused TMC14/Gamma15 1024-entry tone LUT */
    uint16_t ltm_dark_q8 = 0U, ltm_bright_q8 = 256U;
    qcom_cam_isp_ltm_params(sid, cfg->lux_idx, again_q8, &out_ctx->ltm_master_q8, &ltm_dark_q8, &ltm_bright_q8);
    build_fused_tone_lut(sid, cfg->lux_idx, cfg->use_ltm, cfg->use_sensor_gamma,
                         out_ctx->ltm_master_q8, out_ctx->tone_lut);

    const uint32_t mean_y10 = st->avg_luma10 ? st->avg_luma10 : 1U;
    for (uint32_t i = 0U; i < QCOM_CAM_LTM_CELLS; i++) {
        uint32_t lg = 256U;
        if (cfg->use_ltm && out_ctx->ltm_master_q8 > 0U && st->avg_luma10 >= 16U) {
            const uint32_t loc = st->ltm_luma_16x12[i];
            if (loc < mean_y10) {
                /* Shadow lift bounded by dark_boost_q8 & master_scale_q8 */
                const uint32_t deficit_q8 = ((mean_y10 - loc) * 256U) / mean_y10;
                const uint32_t boost = (deficit_q8 * ltm_dark_q8 * out_ctx->ltm_master_q8) >> 18;
                lg = 256U + clamp_u32(boost, 0U, 128U);
            } else if (loc > mean_y10) {
                /* Highlight rolloff bounded by bright_suppress_q8 */
                const uint32_t excess_q8 = clamp_u32(((loc - mean_y10) * 256U) / mean_y10, 0U, 256U);
                const uint32_t cut = (excess_q8 * (256U - (ltm_bright_q8 > 256U ? 256U : ltm_bright_q8)) * out_ctx->ltm_master_q8) >> 16;
                lg = (cut < 64U) ? (256U - cut) : 192U;
            }
        }
        out_ctx->ltm_gain_q8[i] = (uint16_t)lg;
    }

    /* CCM setup */
    if (cfg->use_ccm) {
        for (uint32_t k = 0U; k < 9U; k++) out_ctx->ccm_q10[k] = awb->ccm_q10[k];
    } else {
        out_ctx->ccm_q10[0] = 1024; out_ctx->ccm_q10[1] = 0;    out_ctx->ccm_q10[2] = 0;
        out_ctx->ccm_q10[3] = 0;    out_ctx->ccm_q10[4] = 1024; out_ctx->ccm_q10[5] = 0;
        out_ctx->ccm_q10[6] = 0;    out_ctx->ccm_q10[7] = 0;    out_ctx->ccm_q10[8] = 1024;
    }

    /* Populate complete ISP metrics snapshot */
    QcomCamIspMetrics *m = &out_ctx->metrics;
    m->est_cct_k         = awb->cct_k;
    m->gain_r_q8         = gain_r_q8;
    m->gain_g_q8         = gain_g_q8;
    m->gain_b_q8         = gain_b_q8;
    m->avg_luma10        = st->avg_luma10;
    m->weighted_luma8    = st->weighted_luma8;
    m->p05_luma8         = st->p05_luma8;
    m->p98_luma8         = st->p98_luma8;
    m->sat_ratio_q10     = st->sat_ratio_q10;
    m->dark_ratio_q10    = st->dark_ratio_q10;
    m->wb_gains_q12[0]   = awb->gain_r_q12;
    m->wb_gains_q12[1]   = awb->gain_g_q12;
    m->wb_gains_q12[2]   = awb->gain_b_q12;
    const uint32_t gg12  = awb->gain_g_q12 ? awb->gain_g_q12 : 4096U;
    m->rg_gain_q14       = (uint32_t)(((uint64_t)awb->gain_r_q12 << 14) / gg12);
    m->bg_gain_q14       = (uint32_t)(((uint64_t)awb->gain_b_q12 << 14) / gg12);
    for (uint32_t k = 0U; k < 9U; k++) {
        m->ccm_q10[k] = out_ctx->ccm_q10[k];
        m->ccm_q12[k] = (int16_t)((int32_t)out_ctx->ccm_q10[k] * 4);
    }
    for (uint32_t c = 0U; c < 4U; c++) m->bls_ch10[c] = out_ctx->bls_ch10[c];
    m->asf_eff_gain_q8   = out_ctx->asf_eff_gain_q8;
    m->used_5x5_demosaic = out_ctx->use_5x5;
    m->used_remosaic     = out_ctx->use_remosaic;
    m->mlcz_day_active   = awb->mlcz_day_active;
    m->awb_locked        = awb->locked;
    return 0;
}

/* ---- Stage 1/2/3/5/7 Per-Pixel & 32x32 Cache-Blocked Tile Engine ---- */

static inline uint32_t sample_lsc_q10(const uint16_t mesh[FUXI_EEPROM_LSC_NODES],
                                      uint32_t sx, uint32_t sy, uint32_t raw_w, uint32_t raw_h)
{
    const uint32_t ux8 = (raw_w > 1U) ? ((sx * ((FUXI_EEPROM_LSC_W - 1U) << 8)) / (raw_w - 1U)) : 0U;
    const uint32_t uy8 = (raw_h > 1U) ? ((sy * ((FUXI_EEPROM_LSC_H - 1U) << 8)) / (raw_h - 1U)) : 0U;
    uint32_t ix = ux8 >> 8;
    uint32_t iy = uy8 >> 8;
    const uint32_t fx = ux8 & 0xFFU;
    const uint32_t fy = uy8 & 0xFFU;
    if (ix >= FUXI_EEPROM_LSC_W - 1U) ix = FUXI_EEPROM_LSC_W - 2U;
    if (iy >= FUXI_EEPROM_LSC_H - 1U) iy = FUXI_EEPROM_LSC_H - 2U;

    const uint32_t row0 = iy * FUXI_EEPROM_LSC_W + ix;
    const uint32_t row1 = row0 + FUXI_EEPROM_LSC_W;
    const uint32_t top = ((uint32_t)mesh[row0] * (256U - fx) + (uint32_t)mesh[row0 + 1U] * fx + 128U) >> 8;
    const uint32_t bot = ((uint32_t)mesh[row1] * (256U - fx) + (uint32_t)mesh[row1 + 1U] * fx + 128U) >> 8;
    return (top * (256U - fy) + bot * fy + 128U) >> 8;
}

static inline uint16_t bpc_conceal_px(const QcomCamIspFrameCtx *ctx,
                                      uint16_t p, uint16_t n, uint16_t s, uint16_t e, uint16_t w)
{
    uint16_t mn = n, mx = n;
    if (s < mn) mn = s;
    if (s > mx) mx = s;
    if (e < mn) mn = e;
    if (e > mx) mx = e;
    if (w < mn) mn = w;
    if (w > mx) mx = w;

    const uint32_t ki = (uint32_t)p >> 7; /* 0..7 */
    const uint32_t kf = (uint32_t)p & 0x7FU;
    const uint32_t s0 = ctx->bpc_noise_q4[ki];
    const uint32_t s1 = ctx->bpc_noise_q4[ki + 1U];
    const uint32_t sigma10 = ((s0 * (128U - kf) + s1 * kf) >> 11); /* 10-bit ADU */

    uint32_t hot_thr  = sigma10 * (uint32_t)ctx->bpc_hot_cor;
    uint32_t cold_thr = sigma10 * (uint32_t)ctx->bpc_cold_cor;
    if (hot_thr  < ctx->bpc_fmax) hot_thr  = ctx->bpc_fmax;
    if (cold_thr < ctx->bpc_fmin) cold_thr = ctx->bpc_fmin;

    if ((uint32_t)p > (uint32_t)mx + hot_thr) return mx;
    if ((uint32_t)p + cold_thr < (uint32_t)mn) return mn;
    return p;
}

/* Read single raw pixel with gain-adaptive BLS (clamped to frame edges) */
static inline uint16_t read_raw_bls(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                                    int32_t rx, int32_t ry)
{
    const uint32_t cx = (uint32_t)clamp_i32(rx, 0, (int32_t)ctx->raw_w - 1);
    const uint32_t cy = (uint32_t)clamp_i32(ry, 0, (int32_t)ctx->raw_h - 1);
    const uint16_t v  = qcom_cam_raw10_px10(raw + (size_t)cy * ctx->raw_stride, cx);
    const uint32_t ch = ctx->use_remosaic ? quad_channel(ctx->fmt, cx, cy)
                                          : bayer_channel(ctx->fmt, cx, cy);
    const uint16_t bl = ctx->bls_ch10[ch];
    return (v > bl) ? (uint16_t)(v - bl) : 0U;
}

/* Read pixel after BLS + optional Quad-Bayer Remosaic + optional BPC + optional LSC */
static uint16_t read_bayer_clean(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                                 int32_t rx, int32_t ry)
{
    uint16_t p;
    if (ctx->use_remosaic) {
        /* Unpack 5x5 raw window around (rx, ry) and run directional Quad-Bayer remosaic */
        uint16_t win[25];
        for (int32_t dy = -2; dy <= 2; dy++) {
            for (int32_t dx = -2; dx <= 2; dx++) {
                win[(uint32_t)(dy + 2) * 5U + (uint32_t)(dx + 2)] =
                    read_raw_bls(ctx, raw, rx + dx, ry + dy);
            }
        }
        /* Evaluate at local (2,2) with global phase preserved by offsetting origin */
        const uint32_t gx = (uint32_t)clamp_i32(rx, 0, (int32_t)ctx->raw_w - 1);
        const uint32_t gy = (uint32_t)clamp_i32(ry, 0, (int32_t)ctx->raw_h - 1);
        const uint32_t qch = quad_channel(ctx->fmt, gx, gy);
        const uint32_t bch = bayer_channel(ctx->fmt, gx, gy);
        if (qch == bch) {
            p = win[12];
        } else {
            const int32_t dh = isp_iabs32((int32_t)win[11] - (int32_t)win[13]);
            const int32_t dv = isp_iabs32((int32_t)win[7]  - (int32_t)win[17]);
            const uint32_t er = kChromatixXcfa.edge_ratio_q8;
            uint32_t wh = kChromatixXcfa.w_h_q8;
            uint32_t wv = kChromatixXcfa.w_v_q8;
            uint32_t wd = kChromatixXcfa.w_d_q8;
            if ((uint32_t)dh * 256U + 256U < (uint32_t)dv * er) wh *= 3U;
            else if ((uint32_t)dv * 256U + 256U < (uint32_t)dh * er) wv *= 3U;
            uint32_t st = 0U, sw = 0U, sq = 0U, cq = 0U;
            for (int32_t dy = -2; dy <= 2; dy++) {
                const uint32_t ny = (uint32_t)clamp_i32(ry + dy, 0, (int32_t)ctx->raw_h - 1);
                for (int32_t dx = -2; dx <= 2; dx++) {
                    const uint32_t nx = (uint32_t)clamp_i32(rx + dx, 0, (int32_t)ctx->raw_w - 1);
                    const uint32_t nch = quad_channel(ctx->fmt, nx, ny);
                    const uint16_t nv = win[(uint32_t)(dy + 2) * 5U + (uint32_t)(dx + 2)];
                    if (nch == bch) {
                        uint32_t wt = (dy == 0) ? (wh * ((isp_iabs32(dx) == 1) ? 2U : 1U))
                                    : (dx == 0) ? (wv * ((isp_iabs32(dy) == 1) ? 2U : 1U)) : wd;
                        st += (uint32_t)nv * wt;
                        sw += wt;
                    }
                    if (nch == qch && isp_iabs32(dx) <= 1 && isp_iabs32(dy) <= 1) {
                        sq += nv;
                        cq++;
                    }
                }
            }
            int32_t base = (sw > 0U) ? (int32_t)((st + (sw >> 1)) / sw) : (int32_t)win[12];
            if (cq > 0U) {
                const int32_t hf = (int32_t)win[12] - (int32_t)(sq / cq);
                base += clamp_i32((hf * (int32_t)kChromatixXcfa.crosstalk_q8) >> 8,
                                  -(int32_t)kChromatixXcfa.pdpc_fmin,
                                  (int32_t)kChromatixXcfa.pdpc_fmax);
            }
            p = (uint16_t)clamp_10(base);
        }
    } else {
        p = read_raw_bls(ctx, raw, rx, ry);
        if (ctx->use_bpc) {
            const uint16_t n = read_raw_bls(ctx, raw, rx, ry - 2);
            const uint16_t s = read_raw_bls(ctx, raw, rx, ry + 2);
            const uint16_t w = read_raw_bls(ctx, raw, rx - 2, ry);
            const uint16_t e = read_raw_bls(ctx, raw, rx + 2, ry);
            p = bpc_conceal_px(ctx, p, n, s, e, w);
        }
    }
    if (ctx->lsc) {
        const uint32_t cx = (uint32_t)clamp_i32(rx, 0, (int32_t)ctx->raw_w - 1);
        const uint32_t cy = (uint32_t)clamp_i32(ry, 0, (int32_t)ctx->raw_h - 1);
        const uint32_t ch = bayer_channel(ctx->fmt, cx, cy);
        const uint32_t lg = sample_lsc_q10(ctx->lsc->gain_q10[ch], cx, cy, ctx->raw_w, ctx->raw_h);
        p = (uint16_t)clamp_10((int32_t)(((uint32_t)p * lg + 512U) >> 10));
    }
    return p;
}

/* 5x5 Hamilton-Adams directional green interpolation at R/B site (using a local 7x7 window) */
static inline int32_t ha_interp_g(const uint16_t w7[49], int32_t lx, int32_t ly,
                                  int32_t noise_off, uint8_t dyna_clamp)
{
    const int32_t c  = (int32_t)w7[(uint32_t)ly * 7U + (uint32_t)lx];
    const int32_t gl = (int32_t)w7[(uint32_t)ly * 7U + (uint32_t)(lx - 1)];
    const int32_t gr = (int32_t)w7[(uint32_t)ly * 7U + (uint32_t)(lx + 1)];
    const int32_t gu = (int32_t)w7[(uint32_t)(ly - 1) * 7U + (uint32_t)lx];
    const int32_t gd = (int32_t)w7[(uint32_t)(ly + 1) * 7U + (uint32_t)lx];
    const int32_t cl = (int32_t)w7[(uint32_t)ly * 7U + (uint32_t)(lx - 2)];
    const int32_t cr = (int32_t)w7[(uint32_t)ly * 7U + (uint32_t)(lx + 2)];
    const int32_t cu = (int32_t)w7[(uint32_t)(ly - 2) * 7U + (uint32_t)lx];
    const int32_t cd = (int32_t)w7[(uint32_t)(ly + 2) * 7U + (uint32_t)lx];

    const int32_t lap_h = 2 * c - cl - cr;
    const int32_t lap_v = 2 * c - cu - cd;
    const int32_t dh = isp_iabs32(gl - gr) + (isp_iabs32(lap_h) >> 1);
    const int32_t dv = isp_iabs32(gu - gd) + (isp_iabs32(lap_v) >> 1);

    int32_t g;
    if (dh + noise_off < dv) {
        g = ((gl + gr + 1) >> 1) + (lap_h >> 3);
    } else if (dv + noise_off < dh) {
        g = ((gu + gd + 1) >> 1) + (lap_v >> 3);
    } else {
        g = (gl + gr + gu + gd + 2) >> 2;
    }

    if (dyna_clamp) {
        int32_t gmin = gl, gmax = gl;
        if (gr < gmin) gmin = gr;
        if (gr > gmax) gmax = gr;
        if (gu < gmin) gmin = gu;
        if (gu > gmax) gmax = gu;
        if (gd < gmin) gmin = gd;
        if (gd > gmax) gmax = gd;
        g = clamp_i32(g, gmin, gmax);
    }
    return clamp_10(g);
}

static void demosaic_5x5_rgb10(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                               uint32_t sx, uint32_t sy,
                               int32_t *out_r, int32_t *out_g, int32_t *out_b)
{
    uint16_t w7[49];
    for (int32_t dy = -3; dy <= 3; dy++) {
        for (int32_t dx = -3; dx <= 3; dx++) {
            w7[(uint32_t)(dy + 3) * 7U + (uint32_t)(dx + 3)] =
                read_bayer_clean(ctx, raw, (int32_t)sx + dx, (int32_t)sy + dy);
        }
    }
    const int32_t noff = (int32_t)ctx->demosaic_noise_off;
    const uint8_t dcl  = ctx->demosaic_dyna_clamp_g;
    const uint32_t ch  = bayer_channel(ctx->fmt, sx, sy);

    int32_t rr, gg, bb;
    if (ch == 0U) {
        /* R site: diagonal neighbors (2,2),(4,2),(2,4),(4,4) are B */
        rr = (int32_t)w7[24];
        gg = ha_interp_g(w7, 3, 3, noff, dcl);
        const int32_t d0 = (int32_t)w7[16] - ha_interp_g(w7, 2, 2, noff, dcl);
        const int32_t d1 = (int32_t)w7[18] - ha_interp_g(w7, 4, 2, noff, dcl);
        const int32_t d2 = (int32_t)w7[30] - ha_interp_g(w7, 2, 4, noff, dcl);
        const int32_t d3 = (int32_t)w7[32] - ha_interp_g(w7, 4, 4, noff, dcl);
        bb = clamp_10(gg + ((d0 + d1 + d2 + d3 + 2) >> 2));
    } else if (ch == 3U) {
        /* B site: diagonal neighbors are R */
        bb = (int32_t)w7[24];
        gg = ha_interp_g(w7, 3, 3, noff, dcl);
        const int32_t d0 = (int32_t)w7[16] - ha_interp_g(w7, 2, 2, noff, dcl);
        const int32_t d1 = (int32_t)w7[18] - ha_interp_g(w7, 4, 2, noff, dcl);
        const int32_t d2 = (int32_t)w7[30] - ha_interp_g(w7, 2, 4, noff, dcl);
        const int32_t d3 = (int32_t)w7[32] - ha_interp_g(w7, 4, 4, noff, dcl);
        rr = clamp_10(gg + ((d0 + d1 + d2 + d3 + 2) >> 2));
    } else if (ch == 1U) {
        /* Gr site: horizontal neighbors (2,3),(4,3) are R; vertical (3,2),(3,4) are B */
        gg = (int32_t)w7[24];
        const int32_t dr0 = (int32_t)w7[23] - ha_interp_g(w7, 2, 3, noff, dcl);
        const int32_t dr1 = (int32_t)w7[25] - ha_interp_g(w7, 4, 3, noff, dcl);
        const int32_t db0 = (int32_t)w7[17] - ha_interp_g(w7, 3, 2, noff, dcl);
        const int32_t db1 = (int32_t)w7[31] - ha_interp_g(w7, 3, 4, noff, dcl);
        rr = clamp_10(gg + ((dr0 + dr1 + 1) >> 1));
        bb = clamp_10(gg + ((db0 + db1 + 1) >> 1));
    } else {
        /* Gb site: horizontal neighbors are B; vertical are R */
        gg = (int32_t)w7[24];
        const int32_t db0 = (int32_t)w7[23] - ha_interp_g(w7, 2, 3, noff, dcl);
        const int32_t db1 = (int32_t)w7[25] - ha_interp_g(w7, 4, 3, noff, dcl);
        const int32_t dr0 = (int32_t)w7[17] - ha_interp_g(w7, 3, 2, noff, dcl);
        const int32_t dr1 = (int32_t)w7[31] - ha_interp_g(w7, 3, 4, noff, dcl);
        rr = clamp_10(gg + ((dr0 + dr1 + 1) >> 1));
        bb = clamp_10(gg + ((db0 + db1 + 1) >> 1));
    }
    *out_r = rr;
    *out_g = gg;
    *out_b = bb;
}

/* Fast 2x2 Bayer-quad debayer using 4-px 64-bit SWAR RAW10 unpack + SWAR BLS */
static inline void demosaic_2x2_swar_rgb10(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                                           uint32_t sx, uint32_t sy,
                                           int32_t *out_r, int32_t *out_g, int32_t *out_b)
{
    uint32_t qx = sx & ~1U;
    uint32_t qy = sy & ~1U;
    if (qx + 1U >= ctx->raw_w) qx = (ctx->raw_w - 2U) & ~1U;
    if (qy + 1U >= ctx->raw_h) qy = (ctx->raw_h - 2U) & ~1U;

    int32_t p00, p01, p10, p11;
    if (ctx->use_remosaic || ctx->use_bpc) {
        p00 = (int32_t)read_bayer_clean(ctx, raw, (int32_t)qx,      (int32_t)qy);
        p01 = (int32_t)read_bayer_clean(ctx, raw, (int32_t)qx + 1,  (int32_t)qy);
        p10 = (int32_t)read_bayer_clean(ctx, raw, (int32_t)qx,      (int32_t)qy + 1);
        p11 = (int32_t)read_bayer_clean(ctx, raw, (int32_t)qx + 1,  (int32_t)qy + 1);
    } else {
        /* Ultra-fast 4-px SWAR unpack + SWAR BLS path */
        const uint32_t g4 = qx & ~3U;
        const size_t off  = (size_t)(g4 >> 2) * 5U;
        const size_t rem  = (ctx->raw_stride > off) ? ((size_t)ctx->raw_stride - off) : 5U;
        const uint32_t sh = (qx & 2U) ? 32U : 0U;

        const uint32_t c00 = bayer_channel(ctx->fmt, 0U, 0U);
        const uint32_t c01 = bayer_channel(ctx->fmt, 1U, 0U);
        const uint32_t c10 = bayer_channel(ctx->fmt, 0U, 1U);
        const uint32_t c11 = bayer_channel(ctx->fmt, 1U, 1U);
        const uint64_t bl_r0 = (uint64_t)ctx->bls_ch10[c00] | ((uint64_t)ctx->bls_ch10[c01] << 16)
                             | ((uint64_t)ctx->bls_ch10[c00] << 32) | ((uint64_t)ctx->bls_ch10[c01] << 48);
        const uint64_t bl_r1 = (uint64_t)ctx->bls_ch10[c10] | ((uint64_t)ctx->bls_ch10[c11] << 16)
                             | ((uint64_t)ctx->bls_ch10[c10] << 32) | ((uint64_t)ctx->bls_ch10[c11] << 48);

        const uint8_t *row0 = raw + (size_t)qy * ctx->raw_stride + off;
        const uint8_t *row1 = row0 + ctx->raw_stride;
        const uint64_t u0 = qcom_cam_swar_sub_bls4(qcom_cam_raw10_unpack4_swar(row0, rem), bl_r0);
        const uint64_t u1 = qcom_cam_swar_sub_bls4(qcom_cam_raw10_unpack4_swar(row1, rem), bl_r1);

        p00 = (int32_t)((u0 >> sh) & 0xFFFFU);
        p01 = (int32_t)((u0 >> (sh + 16U)) & 0xFFFFU);
        p10 = (int32_t)((u1 >> sh) & 0xFFFFU);
        p11 = (int32_t)((u1 >> (sh + 16U)) & 0xFFFFU);

        if (ctx->lsc) {
            const uint32_t l00 = sample_lsc_q10(ctx->lsc->gain_q10[c00], qx,      qy,      ctx->raw_w, ctx->raw_h);
            const uint32_t l01 = sample_lsc_q10(ctx->lsc->gain_q10[c01], qx + 1U, qy,      ctx->raw_w, ctx->raw_h);
            const uint32_t l10 = sample_lsc_q10(ctx->lsc->gain_q10[c10], qx,      qy + 1U, ctx->raw_w, ctx->raw_h);
            const uint32_t l11 = sample_lsc_q10(ctx->lsc->gain_q10[c11], qx + 1U, qy + 1U, ctx->raw_w, ctx->raw_h);
            p00 = clamp_10((int32_t)(((uint32_t)p00 * l00 + 512U) >> 10));
            p01 = clamp_10((int32_t)(((uint32_t)p01 * l01 + 512U) >> 10));
            p10 = clamp_10((int32_t)(((uint32_t)p10 * l10 + 512U) >> 10));
            p11 = clamp_10((int32_t)(((uint32_t)p11 * l11 + 512U) >> 10));
        }
    }
    split_bayer(ctx->fmt, p00, p01, p10, p11, out_r, out_g, out_b);
}

static inline void shade_rgb10_to_rgb8(const QcomCamIspFrameCtx *ctx,
                                       uint32_t wx, uint32_t wy,
                                       int32_t rl, int32_t gl, int32_t bl,
                                       uint8_t *out_r, uint8_t *out_g, uint8_t *out_b)
{
    /* Optional 16x12 local LTM20 gain modulation */
    uint32_t lg = 256U;
    if (ctx->use_ltm && ctx->ltm_master_q8 > 0U) {
        const uint32_t lx = (wx * QCOM_CAM_LTM_GRID_W) / ctx->work_w;
        const uint32_t ly = (wy * QCOM_CAM_LTM_GRID_H) / ctx->work_h;
        lg = ctx->ltm_gain_q8[ly * QCOM_CAM_LTM_GRID_W + lx];
    }

    if (lg != 256U) {
        rl = clamp_10((int32_t)(((uint64_t)(uint32_t)rl * ctx->gain_r_q8 * lg + 32768ULL) >> 16));
        gl = clamp_10((int32_t)(((uint64_t)(uint32_t)gl * ctx->gain_g_q8 * lg + 32768ULL) >> 16));
        bl = clamp_10((int32_t)(((uint64_t)(uint32_t)bl * ctx->gain_b_q8 * lg + 32768ULL) >> 16));
    } else {
        rl = clamp_10((int32_t)(((uint32_t)rl * ctx->gain_r_q8 + 128U) >> 8));
        gl = clamp_10((int32_t)(((uint32_t)gl * ctx->gain_g_q8 + 128U) >> 8));
        bl = clamp_10((int32_t)(((uint32_t)bl * ctx->gain_b_q8 + 128U) >> 8));
    }

    int32_t rc = rl, gc = gl, bc = bl;
    if (ctx->use_ccm) {
        const int16_t *m = ctx->ccm_q10;
        rc = clamp_10((m[0] * rl + m[1] * gl + m[2] * bl + 512) >> 10);
        gc = clamp_10((m[3] * rl + m[4] * gl + m[5] * bl + 512) >> 10);
        bc = clamp_10((m[6] * rl + m[7] * gl + m[8] * bl + 512) >> 10);
    }

    /* Fused TMC14 DRC + Gamma15 1024-byte L1 table lookup */
    *out_r = ctx->tone_lut[rc];
    *out_g = ctx->tone_lut[gc];
    *out_b = ctx->tone_lut[bc];
}

static inline uint8_t rgb8_to_y(const QcomCamIspFrameCtx *ctx, int32_t r, int32_t g, int32_t b)
{
    int32_t y;
    if (ctx->use_bt709) {
        y = ctx->full_range
            ? ((54 * r + 183 * g + 18 * b + 128) >> 8)
            : (((47 * r + 157 * g + 16 * b + 128) >> 8) + 16);
    } else {
        y = ctx->full_range
            ? ((77 * r + 150 * g + 29 * b + 128) >> 8)
            : (((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
    }
    return clamp_u8(y + ctx->brightness);
}

static inline void rgb8_to_uv(const QcomCamIspFrameCtx *ctx, int32_t r, int32_t g, int32_t b,
                              uint8_t *out_u, uint8_t *out_v)
{
    int32_t u, v;
    if (ctx->use_bt709) {
        if (ctx->full_range) {
            u = ((-29 * r - 99 * g + 128 * b + 128) >> 8) + 128;
            v = ((128 * r - 116 * g - 12 * b + 128) >> 8) + 128;
        } else {
            u = ((-26 * r - 86 * g + 112 * b + 128) >> 8) + 128;
            v = ((112 * r - 102 * g - 10 * b + 128) >> 8) + 128;
        }
    } else {
        if (ctx->full_range) {
            u = ((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128;
            v = ((128 * r - 107 * g - 21 * b + 128) >> 8) + 128;
        } else {
            u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
            v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
        }
    }
    *out_u = clamp_u8(u);
    *out_v = clamp_u8(v);
}

/* Pure 64-bit GPR SWAR 8x8 byte matrix transpose for L1-blocked 32x32 tile rotation */
static inline void swar_transpose_8x8(uint64_t r[8])
{
    for (uint32_t i = 0U; i < 8U; i += 2U) {
        const uint64_t a = r[i];
        const uint64_t b = r[i + 1U];
        const uint64_t t = ((a >> 8) ^ b) & 0x00FF00FF00FF00FFULL;
        r[i + 1U] = b ^ t;
        r[i]      = a ^ (t << 8);
    }
    for (uint32_t i = 0U; i < 8U; i += 4U) {
        for (uint32_t j = 0U; j < 2U; j++) {
            const uint64_t a = r[i + j];
            const uint64_t b = r[i + j + 2U];
            const uint64_t t = ((a >> 16) ^ b) & 0x0000FFFF0000FFFFULL;
            r[i + j + 2U] = b ^ t;
            r[i + j]      = a ^ (t << 16);
        }
    }
    for (uint32_t j = 0U; j < 4U; j++) {
        const uint64_t a = r[j];
        const uint64_t b = r[j + 4U];
        const uint64_t t = ((a >> 32) ^ b) & 0x00000000FFFFFFFFULL;
        r[j + 4U] = b ^ t;
        r[j]      = a ^ (t << 32);
    }
}

/* Pure 64-bit GPR SWAR 8-pixel motion-gated TF22 TNR blend */
static inline void tnr_blend_row_swar(uint8_t *cur, const uint8_t *prev, uint32_t count,
                                      uint16_t blend_max, uint16_t motion_thr)
{
    uint32_t x = 0U;
    const uint32_t thr2 = (uint32_t)motion_thr * 2U;
    for (; x + 8U <= count; x += 8U) {
        uint64_t vc = 0ULL, vp = 0ULL;
        __builtin_memcpy(&vc, cur + x, 8U);
        __builtin_memcpy(&vp, prev + x, 8U);
        if (vc == vp) continue; /* Fast SWAR zero-diff skip */
        uint64_t vo = 0ULL;
        for (uint32_t lane = 0U; lane < 8U; lane++) {
            const uint32_t c = (uint32_t)((vc >> (lane * 8U)) & 0xFFU);
            const uint32_t p = (uint32_t)((vp >> (lane * 8U)) & 0xFFU);
            const uint32_t sad = (c >= p) ? (c - p) : (p - c);
            uint32_t w = 0U;
            if (sad <= motion_thr) {
                w = blend_max;
            } else if (sad < thr2 && motion_thr > 0U) {
                w = ((uint32_t)blend_max * (thr2 - sad)) / (uint32_t)motion_thr;
            }
            const uint32_t b = ((256U - w) * c + w * p + 128U) >> 8;
            vo |= ((uint64_t)(b & 0xFFU) << (lane * 8U));
        }
        __builtin_memcpy(cur + x, &vo, 8U);
    }
    for (; x < count; x++) {
        const uint32_t c = cur[x];
        const uint32_t p = prev[x];
        const uint32_t sad = (c >= p) ? (c - p) : (p - c);
        uint32_t w = 0U;
        if (sad <= motion_thr) w = blend_max;
        else if (sad < thr2 && motion_thr > 0U) w = ((uint32_t)blend_max * (thr2 - sad)) / (uint32_t)motion_thr;
        cur[x] = (uint8_t)(((256U - w) * c + w * p + 128U) >> 8);
    }
}

/* Stack-safe (~5.8 KiB) L1-resident 32x32 tile scratch */
typedef struct IspTileScratch {
    uint8_t y_pre[36][36];
    uint8_t y_anr[34][34];
    uint8_t y_out[32][32];
    union {
        struct {
            uint8_t u_pre[18][18];
            uint8_t v_pre[18][18];
            uint8_t u_out[16][16];
            uint8_t v_out[16][16];
            uint8_t rot_y[32][32];
            uint8_t rot_uv[16][32];
        } yuv;
        struct {
            uint8_t r_out[32][32];
            uint8_t g_out[32][32];
            uint8_t b_out[32][32];
        } rgb;
    } u;
} IspTileScratch;

static inline void sample_work_px_rgb8(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                                       int32_t wx, int32_t wy,
                                       uint8_t *out_r, uint8_t *out_g, uint8_t *out_b)
{
    const uint32_t cx = (uint32_t)clamp_i32(wx, 0, (int32_t)ctx->work_w - 1);
    const uint32_t cy = (uint32_t)clamp_i32(wy, 0, (int32_t)ctx->work_h - 1);
    int32_t rl, gl, bl;
    if (ctx->use_5x5) {
        const uint32_t sx = (ctx->work_w > 1U)
            ? (uint32_t)(((uint64_t)cx * (ctx->raw_w - 1U) + (ctx->work_w >> 1)) / (ctx->work_w - 1U))
            : 0U;
        const uint32_t sy = (ctx->work_h > 1U)
            ? (uint32_t)(((uint64_t)cy * (ctx->raw_h - 1U) + (ctx->work_h >> 1)) / (ctx->work_h - 1U))
            : 0U;
        demosaic_5x5_rgb10(ctx, raw, sx, sy, &rl, &gl, &bl);
    } else {
        const uint32_t sx = (uint32_t)(((uint64_t)cx * (ctx->raw_w - 2U)) / ctx->work_w) & ~1U;
        const uint32_t sy = (uint32_t)(((uint64_t)cy * (ctx->raw_h - 2U)) / ctx->work_h) & ~1U;
        demosaic_2x2_swar_rgb10(ctx, raw, sx, sy, &rl, &gl, &bl);
    }
    shade_rgb10_to_rgb8(ctx, cx, cy, rl, gl, bl, out_r, out_g, out_b);
}

/* Stage 4a (ANR14) + Stage 6 (ASF35) on the 36x36 Y tile -> 32x32 y_out */
static void run_tile_anr_asf_y(const QcomCamIspFrameCtx *ctx, IspTileScratch *sc,
                               uint32_t tw, uint32_t th)
{
    /* Stage 4a: Gain-adaptive 5-tap cross bilateral Luma NR (36x36 -> 34x34) */
    if (ctx->use_anr) {
        const int32_t thr  = (int32_t)ctx->anr_y_thr;
        const int32_t thr2 = thr * 2;
        for (uint32_t y = 0U; y < th + 2U; y++) {
            for (uint32_t x = 0U; x < tw + 2U; x++) {
                const int32_t c = (int32_t)sc->y_pre[y + 1U][x + 1U];
                const int32_t nb[4] = {
                    (int32_t)sc->y_pre[y + 0U][x + 1U],
                    (int32_t)sc->y_pre[y + 2U][x + 1U],
                    (int32_t)sc->y_pre[y + 1U][x + 0U],
                    (int32_t)sc->y_pre[y + 1U][x + 2U],
                };
                int32_t sum = c * 4;
                int32_t wsum = 4;
                for (uint32_t k = 0U; k < 4U; k++) {
                    const int32_t d = isp_iabs32(nb[k] - c);
                    int32_t wt = 0;
                    if (d <= thr) wt = 4;
                    else if (d < thr2 && thr > 0) wt = ((thr2 - d) * 4) / thr;
                    sum += nb[k] * wt;
                    wsum += wt;
                }
                sc->y_anr[y][x] = (uint8_t)((sum + (wsum >> 1)) / wsum);
            }
        }
    } else {
        for (uint32_t y = 0U; y < th + 2U; y++) {
            __builtin_memcpy(&sc->y_anr[y][0], &sc->y_pre[y + 1U][1], tw + 2U);
        }
    }

    /* Stage 6: Gain-adaptive ASF35 coring unsharp mask (34x34 -> 32x32) */
    if (ctx->use_asf && ctx->asf_eff_gain_q8 > 0U) {
        const int32_t core = (int32_t)ctx->asf_coring_thr;
        const int32_t gain = (int32_t)ctx->asf_eff_gain_q8;
        const int32_t cpos = (int32_t)ctx->asf_clamp_pos;
        const int32_t cneg = (int32_t)ctx->asf_clamp_neg;
        const int32_t y_lo = ctx->full_range ? 0 : 16;
        const int32_t y_hi = ctx->full_range ? 255 : 235;

        for (uint32_t y = 0U; y < th; y++) {
            for (uint32_t x = 0U; x < tw; x++) {
                const int32_t yc = (int32_t)sc->y_anr[y + 1U][x + 1U];
                const int32_t hp = 4 * yc
                    - (int32_t)sc->y_anr[y + 0U][x + 1U]
                    - (int32_t)sc->y_anr[y + 2U][x + 1U]
                    - (int32_t)sc->y_anr[y + 1U][x + 0U]
                    - (int32_t)sc->y_anr[y + 1U][x + 2U];
                int32_t delta = 0;
                if (hp > core) {
                    delta = ((hp - core) * gain) >> 10;
                } else if (hp < -core) {
                    delta = ((hp + core) * gain) >> 10;
                }
                delta = clamp_i32(delta, cneg, cpos);
                sc->y_out[y][x] = (uint8_t)clamp_i32(yc + delta, y_lo, y_hi);
            }
        }
    } else {
        for (uint32_t y = 0U; y < th; y++) {
            __builtin_memcpy(&sc->y_out[y][0], &sc->y_anr[y + 1U][1], tw);
        }
    }
}

/* Stage 7: Emit 32x32 Y + 16x16 UV tile with L1-blocked 32x32 SWAR rotation/mirror + TF22 TNR */
static void emit_nv12_tile(const QcomCamIspFrameCtx *ctx, IspTileScratch *sc,
                           uint8_t *y_dst, uint32_t y_stride,
                           uint8_t *uv_dst, uint32_t uv_stride,
                           uint32_t tx0, uint32_t ty0, uint32_t tw, uint32_t th)
{
    const uint32_t uv_w = tw >> 1;
    const uint32_t uv_h = th >> 1;

    if (ctx->xform == QCOM_CAM_ISP_XFORM_NONE) {
        for (uint32_t y = 0U; y < th; y++) {
            if (ctx->use_tnr && ctx->prev_y) {
                tnr_blend_row_swar(&sc->y_out[y][0],
                                   ctx->prev_y + (size_t)(ty0 + y) * ctx->prev_y_stride + tx0,
                                   tw, ctx->tf_blend_y_max, ctx->tf_motion_thr);
            }
            __builtin_memcpy(y_dst + (size_t)(ty0 + y) * y_stride + tx0, &sc->y_out[y][0], tw);
        }
        for (uint32_t cy = 0U; cy < uv_h; cy++) {
            uint8_t *dst_uv = uv_dst + (size_t)((ty0 >> 1) + cy) * uv_stride + tx0;
            for (uint32_t cx = 0U; cx < uv_w; cx++) {
                sc->u.yuv.rot_uv[cy][cx * 2U + 0U] = sc->u.yuv.u_out[cy][cx];
                sc->u.yuv.rot_uv[cy][cx * 2U + 1U] = sc->u.yuv.v_out[cy][cx];
            }
            if (ctx->use_tnr && ctx->prev_uv) {
                tnr_blend_row_swar(&sc->u.yuv.rot_uv[cy][0],
                                   ctx->prev_uv + (size_t)((ty0 >> 1) + cy) * ctx->prev_uv_stride + tx0,
                                   tw, ctx->tf_blend_y_max,
                                   (uint16_t)clamp_u32((uint32_t)ctx->anr_c_thr * 2U, 4U, 48U));
            }
            __builtin_memcpy(dst_uv, &sc->u.yuv.rot_uv[cy][0], tw);
        }
        return;
    }

    if (ctx->xform == QCOM_CAM_ISP_XFORM_HMIRROR) {
        const uint32_t dx0 = ctx->dst_w - (tx0 + tw);
        for (uint32_t y = 0U; y < th; y++) {
            for (uint32_t x = 0U; x < tw; x++) {
                sc->u.yuv.rot_y[y][tw - 1U - x] = sc->y_out[y][x];
            }
            if (ctx->use_tnr && ctx->prev_y) {
                tnr_blend_row_swar(&sc->u.yuv.rot_y[y][0],
                                   ctx->prev_y + (size_t)(ty0 + y) * ctx->prev_y_stride + dx0,
                                   tw, ctx->tf_blend_y_max, ctx->tf_motion_thr);
            }
            __builtin_memcpy(y_dst + (size_t)(ty0 + y) * y_stride + dx0, &sc->u.yuv.rot_y[y][0], tw);
        }
        const uint16_t uv_mthr = (uint16_t)clamp_u32((uint32_t)ctx->anr_c_thr * 2U, 4U, 48U);
        for (uint32_t cy = 0U; cy < uv_h; cy++) {
            for (uint32_t cx = 0U; cx < uv_w; cx++) {
                const uint32_t rx = uv_w - 1U - cx;
                sc->u.yuv.rot_uv[cy][rx * 2U + 0U] = sc->u.yuv.u_out[cy][cx];
                sc->u.yuv.rot_uv[cy][rx * 2U + 1U] = sc->u.yuv.v_out[cy][cx];
            }
            if (ctx->use_tnr && ctx->prev_uv) {
                tnr_blend_row_swar(&sc->u.yuv.rot_uv[cy][0],
                                   ctx->prev_uv + (size_t)((ty0 >> 1) + cy) * ctx->prev_uv_stride + dx0,
                                   tw, ctx->tf_blend_y_max, uv_mthr);
            }
            __builtin_memcpy(uv_dst + (size_t)((ty0 >> 1) + cy) * uv_stride + dx0,
                             &sc->u.yuv.rot_uv[cy][0], tw);
        }
        return;
    }

    /* 32x32 cache-blocked L1 transpose (SWAR 8x8 for full 32x32 tiles, exact scalar for border tiles) */
    if (tw == 32U && th == 32U) {
        for (uint32_t by = 0U; by < 32U; by += 8U) {
            for (uint32_t bx = 0U; bx < 32U; bx += 8U) {
                uint64_t blk[8];
                for (uint32_t r = 0U; r < 8U; r++) {
                    __builtin_memcpy(&blk[r], &sc->y_out[by + r][bx], 8U);
                }
                swar_transpose_8x8(blk);
                for (uint32_t r = 0U; r < 8U; r++) {
                    __builtin_memcpy(&sc->u.yuv.rot_y[bx + r][by], &blk[r], 8U);
                }
            }
        }
    } else {
        for (uint32_t y = 0U; y < th; y++) {
            for (uint32_t x = 0U; x < tw; x++) {
                sc->u.yuv.rot_y[x][y] = sc->y_out[y][x];
            }
        }
    }

    /* Now rot_y[x][y] == y_out[y][x] for x in [0..tw-1], y in [0..th-1] */
    if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT270_HMIR) {
        /* Pure transpose: (x_dst, y_dst) = (y_work, x_work) */
        const uint32_t dx0 = ty0;
        const uint32_t dy0 = tx0;
        for (uint32_t r = 0U; r < tw; r++) {
            if (ctx->use_tnr && ctx->prev_y) {
                tnr_blend_row_swar(&sc->u.yuv.rot_y[r][0],
                                   ctx->prev_y + (size_t)(dy0 + r) * ctx->prev_y_stride + dx0,
                                   th, ctx->tf_blend_y_max, ctx->tf_motion_thr);
            }
            __builtin_memcpy(y_dst + (size_t)(dy0 + r) * y_stride + dx0, &sc->u.yuv.rot_y[r][0], th);
        }
        const uint16_t uv_mthr = (uint16_t)clamp_u32((uint32_t)ctx->anr_c_thr * 2U, 4U, 48U);
        for (uint32_t cx = 0U; cx < uv_w; cx++) {
            for (uint32_t cy = 0U; cy < uv_h; cy++) {
                sc->u.yuv.rot_uv[cx][cy * 2U + 0U] = sc->u.yuv.u_out[cy][cx];
                sc->u.yuv.rot_uv[cx][cy * 2U + 1U] = sc->u.yuv.v_out[cy][cx];
            }
            if (ctx->use_tnr && ctx->prev_uv) {
                tnr_blend_row_swar(&sc->u.yuv.rot_uv[cx][0],
                                   ctx->prev_uv + (size_t)((dy0 >> 1) + cx) * ctx->prev_uv_stride + dx0,
                                   th, ctx->tf_blend_y_max, uv_mthr);
            }
            __builtin_memcpy(uv_dst + (size_t)((dy0 >> 1) + cx) * uv_stride + dx0,
                             &sc->u.yuv.rot_uv[cx][0], th);
        }
    } else if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT90_CW) {
        /* (x_dst, y_dst) = (work_h - 1 - y_work, x_work) */
        const uint32_t dx0 = ctx->work_h - (ty0 + th);
        const uint32_t dy0 = tx0;
        for (uint32_t r = 0U; r < tw; r++) {
            uint8_t row_rev[32];
            for (uint32_t c = 0U; c < th; c++) {
                row_rev[th - 1U - c] = sc->u.yuv.rot_y[r][c];
            }
            if (ctx->use_tnr && ctx->prev_y) {
                tnr_blend_row_swar(row_rev,
                                   ctx->prev_y + (size_t)(dy0 + r) * ctx->prev_y_stride + dx0,
                                   th, ctx->tf_blend_y_max, ctx->tf_motion_thr);
            }
            __builtin_memcpy(y_dst + (size_t)(dy0 + r) * y_stride + dx0, row_rev, th);
        }
        const uint16_t uv_mthr = (uint16_t)clamp_u32((uint32_t)ctx->anr_c_thr * 2U, 4U, 48U);
        for (uint32_t cx = 0U; cx < uv_w; cx++) {
            for (uint32_t cy = 0U; cy < uv_h; cy++) {
                const uint32_t rc = uv_h - 1U - cy;
                sc->u.yuv.rot_uv[cx][rc * 2U + 0U] = sc->u.yuv.u_out[cy][cx];
                sc->u.yuv.rot_uv[cx][rc * 2U + 1U] = sc->u.yuv.v_out[cy][cx];
            }
            if (ctx->use_tnr && ctx->prev_uv) {
                tnr_blend_row_swar(&sc->u.yuv.rot_uv[cx][0],
                                   ctx->prev_uv + (size_t)((dy0 >> 1) + cx) * ctx->prev_uv_stride + dx0,
                                   th, ctx->tf_blend_y_max, uv_mthr);
            }
            __builtin_memcpy(uv_dst + (size_t)((dy0 >> 1) + cx) * uv_stride + dx0,
                             &sc->u.yuv.rot_uv[cx][0], th);
        }
    } else {
        /* QCOM_CAM_ISP_XFORM_ROT270_CW: (x_dst, y_dst) = (y_work, work_w - 1 - x_work) */
        const uint32_t dx0 = ty0;
        const uint32_t dy0 = ctx->work_w - (tx0 + tw);
        for (uint32_t r = 0U; r < tw; r++) {
            const uint32_t src_r = tw - 1U - r;
            if (ctx->use_tnr && ctx->prev_y) {
                tnr_blend_row_swar(&sc->u.yuv.rot_y[src_r][0],
                                   ctx->prev_y + (size_t)(dy0 + r) * ctx->prev_y_stride + dx0,
                                   th, ctx->tf_blend_y_max, ctx->tf_motion_thr);
            }
            __builtin_memcpy(y_dst + (size_t)(dy0 + r) * y_stride + dx0, &sc->u.yuv.rot_y[src_r][0], th);
        }
        const uint16_t uv_mthr = (uint16_t)clamp_u32((uint32_t)ctx->anr_c_thr * 2U, 4U, 48U);
        for (uint32_t r = 0U; r < uv_w; r++) {
            const uint32_t src_cx = uv_w - 1U - r;
            for (uint32_t cy = 0U; cy < uv_h; cy++) {
                sc->u.yuv.rot_uv[r][cy * 2U + 0U] = sc->u.yuv.u_out[cy][src_cx];
                sc->u.yuv.rot_uv[r][cy * 2U + 1U] = sc->u.yuv.v_out[cy][src_cx];
            }
            if (ctx->use_tnr && ctx->prev_uv) {
                tnr_blend_row_swar(&sc->u.yuv.rot_uv[r][0],
                                   ctx->prev_uv + (size_t)((dy0 >> 1) + r) * ctx->prev_uv_stride + dx0,
                                   th, ctx->tf_blend_y_max, uv_mthr);
            }
            __builtin_memcpy(uv_dst + (size_t)((dy0 >> 1) + r) * uv_stride + dx0,
                             &sc->u.yuv.rot_uv[r][0], th);
        }
    }
}

void qcom_cam_isp_process_band(const QcomCamIspFrameCtx *ctx, const uint8_t *raw,
                               QcomCamIspOutputFmt out_fmt,
                               uint8_t *plane0, uint32_t stride0,
                               uint8_t *plane1, uint32_t stride1,
                               uint32_t wy_start, uint32_t wy_end)
{
    if (!ctx || !raw || !plane0 || wy_start >= wy_end || wy_end > ctx->work_h) return;

    IspTileScratch sc;

    for (uint32_t ty0 = wy_start; ty0 < wy_end; ty0 += 32U) {
        const uint32_t th = (ty0 + 32U <= wy_end) ? 32U : (wy_end - ty0);
        for (uint32_t tx0 = 0U; tx0 < ctx->work_w; tx0 += 32U) {
            const uint32_t tw = (tx0 + 32U <= ctx->work_w) ? 32U : (ctx->work_w - tx0);

            if (out_fmt == QCOM_CAM_ISP_FMT_NV12_STRIDED) {
                /* Populate 36x36 Y (with 2px halo for ANR14+ASF35) and 18x18 UV (1px halo for Chroma NR) */
                const uint32_t uv_w = tw >> 1;
                const uint32_t uv_h = th >> 1;
                for (uint32_t py = 0U; py < th + 4U; py++) {
                    const int32_t wy = (int32_t)ty0 + (int32_t)py - 2;
                    for (uint32_t px = 0U; px < tw + 4U; px++) {
                        const int32_t wx = (int32_t)tx0 + (int32_t)px - 2;
                        uint8_t r8, g8, b8;
                        sample_work_px_rgb8(ctx, raw, wx, wy, &r8, &g8, &b8);
                        sc.y_pre[py][px] = rgb8_to_y(ctx, r8, g8, b8);
                        if ((py & 1U) == 0U && (px & 1U) == 0U) {
                            const uint32_t uy = py >> 1;
                            const uint32_t ux = px >> 1;
                            if (uy < uv_h + 2U && ux < uv_w + 2U) {
                                rgb8_to_uv(ctx, r8, g8, b8, &sc.u.yuv.u_pre[uy][ux], &sc.u.yuv.v_pre[uy][ux]);
                            }
                        }
                    }
                }

                run_tile_anr_asf_y(ctx, &sc, tw, th);

                /* Chroma 3x3 edge-stopped ANR14 (18x18 -> 16x16) */
                if (ctx->use_anr) {
                    const int32_t cthr = (int32_t)ctx->anr_c_thr;
                    for (uint32_t cy = 0U; cy < uv_h; cy++) {
                        for (uint32_t cx = 0U; cx < uv_w; cx++) {
                            const int32_t uc = (int32_t)sc.u.yuv.u_pre[cy + 1U][cx + 1U];
                            const int32_t vc = (int32_t)sc.u.yuv.v_pre[cy + 1U][cx + 1U];
                            int32_t su = uc, sv = vc, nu = 1, nv = 1;
                            for (int32_t dy = -1; dy <= 1; dy++) {
                                for (int32_t dx = -1; dx <= 1; dx++) {
                                    if (dx == 0 && dy == 0) continue;
                                    const int32_t un = (int32_t)sc.u.yuv.u_pre[(uint32_t)((int32_t)cy + 1 + dy)][(uint32_t)((int32_t)cx + 1 + dx)];
                                    const int32_t vn = (int32_t)sc.u.yuv.v_pre[(uint32_t)((int32_t)cy + 1 + dy)][(uint32_t)((int32_t)cx + 1 + dx)];
                                    if (isp_iabs32(un - uc) <= cthr) { su += un; nu++; }
                                    if (isp_iabs32(vn - vc) <= cthr) { sv += vn; nv++; }
                                }
                            }
                            sc.u.yuv.u_out[cy][cx] = (uint8_t)((su + (nu >> 1)) / nu);
                            sc.u.yuv.v_out[cy][cx] = (uint8_t)((sv + (nv >> 1)) / nv);
                        }
                    }
                } else {
                    for (uint32_t cy = 0U; cy < uv_h; cy++) {
                        __builtin_memcpy(&sc.u.yuv.u_out[cy][0], &sc.u.yuv.u_pre[cy + 1U][1], uv_w);
                        __builtin_memcpy(&sc.u.yuv.v_out[cy][0], &sc.u.yuv.v_pre[cy + 1U][1], uv_w);
                    }
                }

                emit_nv12_tile(ctx, &sc, plane0, stride0, plane1, stride1, tx0, ty0, tw, th);
            } else if (out_fmt == QCOM_CAM_ISP_FMT_YUY2) {
                /* 4:2:2 packed YUY2 with ANR14 + ASF35 */
                for (uint32_t py = 0U; py < th + 4U; py++) {
                    const int32_t wy = (int32_t)ty0 + (int32_t)py - 2;
                    for (uint32_t px = 0U; px < tw + 4U; px++) {
                        const int32_t wx = (int32_t)tx0 + (int32_t)px - 2;
                        uint8_t r8, g8, b8;
                        sample_work_px_rgb8(ctx, raw, wx, wy, &r8, &g8, &b8);
                        sc.y_pre[py][px] = rgb8_to_y(ctx, r8, g8, b8);
                        if (py >= 2U && py < th + 2U && px >= 2U && px < tw + 2U && ((px & 1U) == 0U)) {
                            uint8_t r1, g1, b1;
                            sample_work_px_rgb8(ctx, raw, wx + 1, wy, &r1, &g1, &b1);
                            const int32_t rm = ((int32_t)r8 + (int32_t)r1) >> 1;
                            const int32_t gm = ((int32_t)g8 + (int32_t)g1) >> 1;
                            const int32_t bm = ((int32_t)b8 + (int32_t)b1) >> 1;
                            const uint32_t row_i = py - 2U;
                            const uint32_t pair_i = (px - 2U) >> 1;
                            if (row_i < 16U) {
                                rgb8_to_uv(ctx, rm, gm, bm, &sc.u.yuv.u_out[row_i][pair_i], &sc.u.yuv.v_out[row_i][pair_i]);
                            } else {
                                rgb8_to_uv(ctx, rm, gm, bm, &sc.u.yuv.u_pre[row_i - 16U][pair_i], &sc.u.yuv.v_pre[row_i - 16U][pair_i]);
                            }
                        }
                    }
                }
                run_tile_anr_asf_y(ctx, &sc, tw, th);
                for (uint32_t y = 0U; y < th; y++) {
                    for (uint32_t x = 0U; x < tw; x += 2U) {
                        const uint32_t pi = x >> 1;
                        const uint8_t u8 = (y < 16U) ? sc.u.yuv.u_out[y][pi] : sc.u.yuv.u_pre[y - 16U][pi];
                        const uint8_t v8 = (y < 16U) ? sc.u.yuv.v_out[y][pi] : sc.u.yuv.v_pre[y - 16U][pi];
                        if (ctx->xform == QCOM_CAM_ISP_XFORM_NONE) {
                            uint8_t *dst_row = plane0 + (size_t)(ty0 + y) * stride0 + (size_t)(tx0 + x) * 2U;
                            dst_row[0] = sc.y_out[y][x];
                            dst_row[1] = u8;
                            dst_row[2] = sc.y_out[y][x + 1U];
                            dst_row[3] = v8;
                        } else if (ctx->xform == QCOM_CAM_ISP_XFORM_HMIRROR) {
                            const uint32_t dx = ctx->dst_w - 2U - (tx0 + x);
                            uint8_t *dst_row = plane0 + (size_t)(ty0 + y) * stride0 + (size_t)dx * 2U;
                            dst_row[0] = sc.y_out[y][x + 1U];
                            dst_row[1] = u8;
                            dst_row[2] = sc.y_out[y][x];
                            dst_row[3] = v8;
                        } else {
                            /* Rotated YUY2: write each pixel's Y and pair's U/V at exact rotated coords */
                            for (uint32_t sub = 0U; sub < 2U; sub++) {
                                const uint32_t wx = tx0 + x + sub;
                                const uint32_t wy = ty0 + y;
                                uint32_t dx, dy;
                                if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT90_CW) {
                                    dx = ctx->work_h - 1U - wy; dy = wx;
                                } else if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT270_CW) {
                                    dx = wy; dy = ctx->work_w - 1U - wx;
                                } else {
                                    dx = wy; dy = wx;
                                }
                                uint8_t *cell = plane0 + (size_t)dy * stride0 + (size_t)dx * 2U;
                                cell[0] = sc.y_out[y][x + sub];
                                cell[1] = ((dx & 1U) == 0U) ? u8 : v8;
                            }
                        }
                    }
                }
            } else {
                /* QCOM_CAM_ISP_FMT_BGRA_STRIDED with ANR14 + ASF35 luma delta + 32x32 rotation */
                for (uint32_t py = 0U; py < th + 4U; py++) {
                    const int32_t wy = (int32_t)ty0 + (int32_t)py - 2;
                    for (uint32_t px = 0U; px < tw + 4U; px++) {
                        const int32_t wx = (int32_t)tx0 + (int32_t)px - 2;
                        uint8_t r8, g8, b8;
                        sample_work_px_rgb8(ctx, raw, wx, wy, &r8, &g8, &b8);
                        sc.y_pre[py][px] = rgb8_to_y(ctx, r8, g8, b8);
                        if (py >= 2U && py < th + 2U && px >= 2U && px < tw + 2U) {
                            sc.u.rgb.r_out[py - 2U][px - 2U] = r8;
                            sc.u.rgb.g_out[py - 2U][px - 2U] = g8;
                            sc.u.rgb.b_out[py - 2U][px - 2U] = b8;
                        }
                    }
                }
                run_tile_anr_asf_y(ctx, &sc, tw, th);

                /* Apply exact (y_out - y_orig) luma delta + brightness uniformly to preserve neutral gray */
                for (uint32_t y = 0U; y < th; y++) {
                    for (uint32_t x = 0U; x < tw; x++) {
                        const int32_t dy_luma = (int32_t)sc.y_out[y][x] - (int32_t)sc.y_pre[y + 2U][x + 2U] + ctx->brightness;
                        const uint8_t b8 = clamp_u8((int32_t)sc.u.rgb.b_out[y][x] + dy_luma);
                        const uint8_t g8 = clamp_u8((int32_t)sc.u.rgb.g_out[y][x] + dy_luma);
                        const uint8_t r8 = clamp_u8((int32_t)sc.u.rgb.r_out[y][x] + dy_luma);
                        uint32_t dx, dy;
                        if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT90_CW) {
                            dx = ctx->work_h - 1U - (ty0 + y);
                            dy = tx0 + x;
                        } else if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT270_CW) {
                            dx = ty0 + y;
                            dy = ctx->work_w - 1U - (tx0 + x);
                        } else if (ctx->xform == QCOM_CAM_ISP_XFORM_ROT270_HMIR) {
                            dx = ty0 + y;
                            dy = tx0 + x;
                        } else if (ctx->xform == QCOM_CAM_ISP_XFORM_HMIRROR) {
                            dx = ctx->dst_w - 1U - (tx0 + x);
                            dy = ty0 + y;
                        } else {
                            dx = tx0 + x;
                            dy = ty0 + y;
                        }
                        uint8_t *p = plane0 + (size_t)dy * stride0 + (size_t)dx * 4U;
                        p[0] = b8;
                        p[1] = g8;
                        p[2] = r8;
                        p[3] = 0xFFU;
                    }
                }
            }
        }
    }
}

/* ---- Top-Level Chromatix ISP Entry Points ---- */

int qcom_cam_isp_process_raw10_to_nv12_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *y_dst, uint32_t y_stride,
                                               uint8_t *uv_dst, uint32_t uv_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !y_dst || !uv_dst || raw_w < 4U || raw_h < 4U ||
        dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;
    if (y_stride < dst_w || uv_stride < dst_w) return -3;

    QcomCamIspFrameCtx ctx;
    const int rc = qcom_cam_isp_prepare_frame_ctx(raw, raw_w, raw_h, raw_stride, cfg,
                                                  dst_w, dst_h, NULL, &ctx);
    if (rc != 0) return rc;

    qcom_cam_isp_process_band(&ctx, raw, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                              y_dst, y_stride, uv_dst, uv_stride, 0U, ctx.work_h);
    if (out_metrics) *out_metrics = ctx.metrics;
    return 0;
}

int qcom_cam_isp_process_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!nv12_dst || dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) {
        return -1;
    }
    uint8_t *uv_plane = nv12_dst + (size_t)dst_w * (size_t)dst_h;
    return qcom_cam_isp_process_raw10_to_nv12_strided(
        raw, raw_w, raw_h, raw_stride, cfg,
        nv12_dst, dst_w, uv_plane, dst_w, dst_w, dst_h, out_metrics);
}

int qcom_cam_isp_process_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !yuy2_dst || raw_w < 4U || raw_h < 4U ||
        dst_w < 2U || dst_h < 1U || (dst_w & 1U)) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;

    QcomCamIspFrameCtx ctx;
    const int rc = qcom_cam_isp_prepare_frame_ctx(raw, raw_w, raw_h, raw_stride, cfg,
                                                  dst_w, dst_h, NULL, &ctx);
    if (rc != 0) return rc;

    qcom_cam_isp_process_band(&ctx, raw, QCOM_CAM_ISP_FMT_YUY2,
                              yuy2_dst, dst_w * 2U, NULL, 0U, 0U, ctx.work_h);
    if (out_metrics) *out_metrics = ctx.metrics;
    return 0;
}

int qcom_cam_isp_process_raw10_to_bgra_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *bgra_dst, uint32_t bgra_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !bgra_dst || raw_w < 4U || raw_h < 4U ||
        dst_w < 1U || dst_h < 1U || dst_w > (0xFFFFFFFFU / 4U)) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;
    if (bgra_stride < dst_w * 4U) return -3;

    QcomCamIspFrameCtx ctx;
    const int rc = qcom_cam_isp_prepare_frame_ctx(raw, raw_w, raw_h, raw_stride, cfg,
                                                  dst_w, dst_h, NULL, &ctx);
    if (rc != 0) return rc;

    qcom_cam_isp_process_band(&ctx, raw, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                              bgra_dst, bgra_stride, NULL, 0U, 0U, ctx.work_h);
    if (out_metrics) *out_metrics = ctx.metrics;
    return 0;
}

int qcom_cam_isp_process_raw10_to_bgra(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!bgra_dst || dst_w < 1U || dst_h < 1U || dst_w > (0xFFFFFFFFU / 4U)) {
        return -1;
    }
    return qcom_cam_isp_process_raw10_to_bgra_strided(
        raw, raw_w, raw_h, raw_stride, cfg,
        bgra_dst, dst_w * 4U, dst_w, dst_h, out_metrics);
}

int qcom_cam_debayer_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.bayer_fmt = fmt;
    cfg.ae_auto   = 1U; /* Stateless one-shot legacy helper without sensor AE loop */
    return qcom_cam_isp_process_raw10_to_nv12(raw, raw_w, raw_h, raw_stride, &cfg,
                                              nv12_dst, dst_w, dst_h, NULL);
}

int qcom_cam_debayer_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h)
{
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.bayer_fmt = fmt;
    cfg.ae_auto   = 1U; /* Stateless one-shot legacy helper without sensor AE loop */
    return qcom_cam_isp_process_raw10_to_yuy2(raw, raw_w, raw_h, raw_stride, &cfg,
                                              yuy2_dst, dst_w, dst_h, NULL);
}
