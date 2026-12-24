#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "QcomCamIsp.h"
#include "QcomCamIspWorkers.h"
#include "QcomCamFocus.h"

static void fill_solid_bayer(uint8_t *raw, uint32_t w, uint32_t h, uint32_t stride,
                             QcomCamBayerFmt fmt, uint16_t r10, uint16_t g10, uint16_t b10)
{
    for (uint32_t y = 0U; y < h; y++) {
        uint8_t *row = raw + (size_t)y * stride;
        for (uint32_t x = 0U; x < w; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; i++) {
                uint32_t xx = x + i;
                uint32_t phase = ((y & 1U) << 1) | (xx & 1U);
                if (fmt == QCOM_CAM_BAYER_GRBG) {
                    p[i] = (phase == 1U) ? r10 : (phase == 2U) ? b10 : g10;
                } else if (fmt == QCOM_CAM_BAYER_BGGR) {
                    p[i] = (phase == 0U) ? b10 : (phase == 3U) ? r10 : g10;
                } else if (fmt == QCOM_CAM_BAYER_RGGB) {
                    p[i] = (phase == 0U) ? r10 : (phase == 3U) ? b10 : g10;
                } else {
                    p[i] = (phase == 1U) ? b10 : (phase == 2U) ? r10 : g10;
                }
            }
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }
}

static void pack_bayer_u16(uint8_t *raw, uint32_t w, uint32_t h, uint32_t stride,
                           const uint16_t *img)
{
    for (uint32_t y = 0U; y < h; y++) {
        uint8_t *row = raw + (size_t)y * stride;
        const uint16_t *src = img + (size_t)y * w;
        for (uint32_t x = 0U; x < w; x += 4U) {
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, src[x], src[x + 1U], src[x + 2U], src[x + 3U]);
        }
    }
}

static uint32_t test_prng(uint32_t *state)
{
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static void fill_quad_bayer_solid(uint8_t *raw, uint32_t w, uint32_t h, uint32_t stride,
                                  QcomCamBayerFmt fmt, uint16_t r10, uint16_t g10, uint16_t b10)
{
    for (uint32_t y = 0U; y < h; y++) {
        uint8_t *row = raw + (size_t)y * stride;
        for (uint32_t x = 0U; x < w; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; i++) {
                const uint32_t qx = (x + i) >> 1;
                const uint32_t qy = y >> 1;
                const uint32_t phase = ((qy & 1U) << 1) | (qx & 1U);
                if (fmt == QCOM_CAM_BAYER_GRBG) {
                    p[i] = (phase == 1U) ? r10 : (phase == 2U) ? b10 : g10;
                } else if (fmt == QCOM_CAM_BAYER_BGGR) {
                    p[i] = (phase == 0U) ? b10 : (phase == 3U) ? r10 : g10;
                } else if (fmt == QCOM_CAM_BAYER_RGGB) {
                    p[i] = (phase == 0U) ? r10 : (phase == 3U) ? b10 : g10;
                } else {
                    p[i] = (phase == 1U) ? b10 : (phase == 2U) ? r10 : g10;
                }
            }
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }
}

typedef struct InvalTracker {
    uint32_t calls;
    size_t   total_bytes;
} InvalTracker;

static void track_inval_cb(void *ctx, const void *addr, size_t len)
{
    InvalTracker *t = (InvalTracker *)ctx;
    assert(addr != NULL && len > 0U);
    t->calls++;
    t->total_bytes += len;
}

static void test_swar_unpack_and_gain_adaptive_bls(void)
{
    /* 1. 4-px 64-bit SWAR RAW10 unpack exact match against scalar px10 across full 0..1023 range */
    uint8_t row[45];
    uint16_t ref[36];
    uint32_t rng = 0x13579BDFU;
    for (uint32_t i = 0U; i < 36U; i++) {
        ref[i] = (uint16_t)(test_prng(&rng) & 0x3FFU);
    }
    ref[0] = 0U; ref[1] = 1U; ref[2] = 511U; ref[3] = 1023U;
    for (uint32_t x = 0U; x < 36U; x += 4U) {
        qcom_cam_raw10_pack4(row + (x >> 2) * 5U, ref[x], ref[x + 1U], ref[x + 2U], ref[x + 3U]);
    }

    uint16_t out_row[36];
    qcom_cam_raw10_unpack_row_swar(row, 36U, 45U, out_row);
    for (uint32_t i = 0U; i < 36U; i++) {
        assert(out_row[i] == ref[i]);
        assert(out_row[i] == qcom_cam_raw10_px10(row, i));
    }

    /* Short tail (src_rem == 5 bytes) & branchless SWAR BLS saturation clamp at 0 */
    const uint64_t pk_tail = qcom_cam_raw10_unpack4_swar(row + 40U, 5U);
    assert((pk_tail & 0xFFFFU) == ref[32]);
    assert(((pk_tail >> 16) & 0xFFFFU) == ref[33]);
    assert(((pk_tail >> 32) & 0xFFFFU) == ref[34]);
    assert(((pk_tail >> 48) & 0xFFFFU) == ref[35]);

    const uint64_t px4 = 10ULL | (64ULL << 16) | (65ULL << 32) | (1023ULL << 48);
    const uint64_t bl4 = 64ULL | (64ULL << 16) | (64ULL << 32) | (64ULL << 48);
    const uint64_t sub = qcom_cam_swar_sub_bls4(px4, bl4);
    assert(((sub >>  0) & 0xFFFFU) == 0U);
    assert(((sub >> 16) & 0xFFFFU) == 0U);
    assert(((sub >> 32) & 0xFFFFU) == 1U);
    assert(((sub >> 48) & 0xFFFFU) == 959U);

    /* 2. Gain-adaptive BLS across ALL 4 Xiaomi 13 sensors (exact Chromatix V3.5.1 values) */
    uint16_t bl[4];
    /* OV32C Front: [2, 2, 2, 2] across gains (explicit ground-truth fix!) */
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_FRONT, 256U, bl);
    assert(bl[0] == 2U && bl[1] == 2U && bl[2] == 2U && bl[3] == 2U);
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_FRONT, 4096U, bl);
    assert(bl[0] == 2U && bl[1] == 2U && bl[2] == 2U && bl[3] == 2U);

    /* S5K3K1 Tele: [64, 64, 64, 65] @ 1x -> [66, 70, 71, 71] @ 16x */
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_TELE, 256U, bl);
    assert(bl[0] == 64U && bl[1] == 64U && bl[2] == 64U && bl[3] == 65U);
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_TELE, 16U * 256U, bl);
    assert(bl[0] == 66U && bl[1] == 70U && bl[2] == 71U && bl[3] == 71U);

    /* IMX800 Wide: [64, 64, 64, 64] @ 1x -> [64, 65, 65, 64] @ 16x..64x */
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_MAIN, 256U, bl);
    assert(bl[0] == 64U && bl[1] == 64U && bl[2] == 64U && bl[3] == 64U);
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_MAIN, 16U * 256U, bl);
    assert(bl[0] == 64U && bl[1] == 65U && bl[2] == 65U && bl[3] == 64U);

    /* OV13B10 UltraWide: [65, 65, 65, 66] @ 1x -> [66, 67, 65, 66] @ 16x */
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_ULTRA, 256U, bl);
    assert(bl[0] == 65U && bl[1] == 65U && bl[2] == 65U && bl[3] == 66U);
    qcom_cam_isp_black_level_for_gain(QCOM_CAM_REAR_ULTRA, 16U * 256U, bl);
    assert(bl[0] == 66U && bl[1] == 67U && bl[2] == 65U && bl[3] == 66U);
}

static void test_bpc_demosaic_remosaic_anr_tnr_ltm_asf(void)
{
    const uint32_t w = 64U, h = 64U, rs = 80U;
    uint16_t *img = (uint16_t *)calloc((size_t)w * h, sizeof(uint16_t));
    uint8_t  *raw = (uint8_t *)calloc((size_t)rs * h, 1U);
    uint8_t  *nv1 = (uint8_t *)calloc(qcom_cam_nv12_bytes(w, h), 1U);
    uint8_t  *nv2 = (uint8_t *)calloc(qcom_cam_nv12_bytes(w, h), 1U);
    assert(img && raw && nv1 && nv2);

    /* 1. BPC/PDPC hot & cold pixel concealment (IMX800 BGGR: odd x on even y is Green) */
    for (uint32_t i = 0U; i < w * h; i++) img[i] = 360U;
    img[20U * w + 21U] = 1023U; /* Isolated hot Green pixel */
    img[40U * w + 41U] = 0U;    /* Isolated cold Green pixel */
    pack_bayer_u16(raw, w, h, rs, img);

    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    cfg.use_asf = 0U;
    cfg.use_ltm = 0U;
    cfg.use_anr = 0U;
    cfg.use_bpc = 0U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, NULL) == 0);
    cfg.use_bpc = 1U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, NULL) == 0);

    const uint8_t y_bg = nv2[10U * w + 10U];
    const int diff_hot_off  = abs((int)nv1[20U * w + 21U] - (int)y_bg);
    const int diff_hot_on   = abs((int)nv2[20U * w + 21U] - (int)y_bg);
    const int diff_cold_off = abs((int)nv1[40U * w + 41U] - (int)y_bg);
    const int diff_cold_on  = abs((int)nv2[40U * w + 41U] - (int)y_bg);
    assert(diff_hot_off > 30 && diff_hot_on <= 2);
    assert(diff_cold_off > 30 && diff_cold_on <= 2);

    /* 2. Dual-quality demosaic: 5x5 Hamilton-Adams vs fast 2x2 quad on sharp monochrome edge */
    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            /* Sharp monochrome diagonal + vertical edges that trigger 2x2 zippering */
            img[y * w + x] = ((x + (y & 1U)) < 32U) ? 160U : 820U;
        }
    }
    pack_bayer_u16(raw, w, h, rs, img);

    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.use_bpc = 0U;
    cfg.use_anr = 0U;
    cfg.use_asf = 0U;
    cfg.use_ltm = 0U;
    cfg.wb_auto = 0U;
    cfg.wb_temp_k = 5000U;
    cfg.use_ccm = 0U;

    QcomCamIspMetrics met_fast, met_hq, met_auto30, met_auto60;
    cfg.quality = QCOM_CAM_ISP_QUALITY_FAST_2X2;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, &met_fast) == 0);
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, &met_hq) == 0);
    assert(met_fast.used_5x5_demosaic == 0U && met_hq.used_5x5_demosaic == 1U);

    /* Measure false chroma along the vertical monochrome edge (columns 30..34) */
    uint32_t chroma_err_fast = 0U, chroma_err_hq = 0U;
    for (uint32_t cy = 4U; cy < h / 2U - 4U; cy++) {
        for (uint32_t cx = 14U; cx <= 18U; cx++) {
            const size_t off = (size_t)w * h + (size_t)cy * w + cx * 2U;
            chroma_err_fast += (uint32_t)abs((int)nv1[off] - 128) + (uint32_t)abs((int)nv1[off + 1U] - 128);
            chroma_err_hq   += (uint32_t)abs((int)nv2[off] - 128) + (uint32_t)abs((int)nv2[off + 1U] - 128);
        }
    }
    assert(chroma_err_hq < chroma_err_fast);

    /* AUTO quality selects 5x5 at 30fps 1:1 and 2x2 at 60fps */
    cfg.quality = QCOM_CAM_ISP_QUALITY_AUTO;
    cfg.target_fps = 30U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, &met_auto30) == 0);
    cfg.target_fps = 60U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, &met_auto60) == 0);
    assert(met_auto30.used_5x5_demosaic == 1U && met_auto60.used_5x5_demosaic == 0U);

    /* 3. Quad-Bayer Remosaic (IMX800 50MP & OV32C 32MP, remosaic_type != 0) */
    uint16_t *quad_in  = (uint16_t *)calloc((size_t)w * h, sizeof(uint16_t));
    uint16_t *bayer_out = (uint16_t *)calloc((size_t)w * h, sizeof(uint16_t));
    assert(quad_in && bayer_out);
    for (uint32_t i = 0U; i < w * h; i++) quad_in[i] = 400U;
    assert(qcom_cam_isp_remosaic_quad_block(quad_in, w, h, QCOM_CAM_BAYER_GRBG, bayer_out) == 0);
    for (uint32_t i = 0U; i < w * h; i++) assert(bayer_out[i] == 400U);
    free(quad_in);
    free(bayer_out);

    fill_quad_bayer_solid(raw, w, h, rs, QCOM_CAM_BAYER_BGGR, 380U, 380U, 380U);
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_FRONT);
    cfg.remosaic_type = 1U;
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    QcomCamIspMetrics met_rem;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, &met_rem) == 0);
    assert(met_rem.used_remosaic == 1U);
    assert(nv1[w * h] >= 126U && nv1[w * h] <= 130U);
    assert(nv1[w * h + 1U] >= 126U && nv1[w * h + 1U] <= 130U);

    /* Colored Quad-Bayer red-dominant -> V > U */
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    fill_quad_bayer_solid(raw, w, h, rs, cfg.bayer_fmt, 850U, 220U, 120U);
    cfg.remosaic_type = 1U;
    cfg.wb_auto = 0U;
    cfg.wb_temp_k = 5000U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, &met_rem) == 0);
    assert(nv1[w * h + 1U] > nv1[w * h] + 20U);

    /* 4. Gain-adaptive ANR14 spatial denoise + TF22 motion-gated TNR */
    uint32_t rng = 0xCAFEBABEU;
    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            const int32_t noise = (int32_t)(test_prng(&rng) % 61U) - 30;
            img[y * w + x] = (uint16_t)(360 + noise);
        }
    }
    pack_bayer_u16(raw, w, h, rs, img);

    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.analog_gain_q8 = 16U * 256U; /* High gain triggers ANR14 + TF22 */
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    cfg.use_asf = 0U;
    cfg.use_ltm = 0U;
    cfg.use_anr = 0U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, NULL) == 0);
    cfg.use_anr = 1U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, NULL) == 0);

    uint64_t var_off = 0ULL, var_on = 0ULL;
    for (uint32_t y = 4U; y < h - 4U; y++) {
        for (uint32_t x = 4U; x < w - 4U; x++) {
            const int d1 = (int)nv1[y * w + x] - (int)nv1[y * w + x - 1U];
            const int d2 = (int)nv2[y * w + x] - (int)nv2[y * w + x - 1U];
            var_off += (uint64_t)(d1 * d1);
            var_on  += (uint64_t)(d2 * d2);
        }
    }
    assert(var_on < var_off);

    /* TF22 TNR: static noisy bottom-right blends & smooths, while moving top-left block resets cleanly */
    uint8_t *prev_nv12 = (uint8_t *)malloc(qcom_cam_nv12_bytes(w, h));
    assert(prev_nv12 != NULL);
    memcpy(prev_nv12, nv2, qcom_cam_nv12_bytes(w, h));

    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            const int32_t noise = (int32_t)(test_prng(&rng) % 61U) - 30;
            if (x < 24U && y < 24U) {
                img[y * w + x] = 900U; /* Moving bright object: huge delta -> TNR must NOT ghost */
            } else {
                img[y * w + x] = (uint16_t)(360 + noise);
            }
        }
    }
    pack_bayer_u16(raw, w, h, rs, img);
    cfg.use_tnr = 0U;
    cfg.prev_y = NULL;
    cfg.prev_uv = NULL;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, NULL) == 0);
    cfg.use_tnr = 1U;
    cfg.prev_y = prev_nv12;
    cfg.prev_y_stride = w;
    cfg.prev_uv = prev_nv12 + (size_t)w * h;
    cfg.prev_uv_stride = w;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, NULL) == 0);

    /* Moving region (12, 12) matches no-TNR frame cleanly (zero ghosting!) */
    assert(abs((int)nv2[12U * w + 12U] - (int)nv1[12U * w + 12U]) <= 1);
    /* Static noisy quadrant (x>=32, y>=32) has strictly lower spatial variance with TNR */
    uint64_t tvar_off = 0ULL, tvar_on = 0ULL;
    for (uint32_t y = 34U; y < h - 4U; y++) {
        for (uint32_t x = 34U; x < w - 4U; x++) {
            const int d1 = (int)nv1[y * w + x] - (int)nv1[y * w + x - 1U];
            const int d2 = (int)nv2[y * w + x] - (int)nv2[y * w + x - 1U];
            tvar_off += (uint64_t)(d1 * d1);
            tvar_on  += (uint64_t)(d2 * d2);
        }
    }
    assert(tvar_on < tvar_off);
    free(prev_nv12);

    /* 5. ASF35 0.45x Wide/Ultra official override + coring sharpening + LTM20 shadow lift */
    uint16_t raw_w = 0, eff_w = 0, comp_w = 0;
    uint16_t raw_u = 0, eff_u = 0, comp_u = 0;
    uint16_t raw_t = 0, eff_t = 0, comp_t = 0;
    int16_t cp = 0, cn = 0;
    qcom_cam_isp_asf_params_for_gain(QCOM_CAM_REAR_MAIN,  256U, &raw_w, &eff_w, &cp, &cn, &comp_w);
    qcom_cam_isp_asf_params_for_gain(QCOM_CAM_REAR_ULTRA, 256U, &raw_u, &eff_u, &cp, &cn, &comp_u);
    qcom_cam_isp_asf_params_for_gain(QCOM_CAM_REAR_TELE,  256U, &raw_t, &eff_t, &cp, &cn, &comp_t);
    assert(comp_w == 115U && comp_u == 115U && comp_t == 256U); /* 0.45x Wide/Ultra, 1.00x Tele */
    assert(eff_w < raw_w && eff_u < raw_u && eff_t == raw_t);

    /* ASF35 boosts sharp step-edge contrast while keeping flat regions unchanged via coring */
    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            img[y * w + x] = (x < 32U) ? 260U : 620U;
        }
    }
    pack_bayer_u16(raw, w, h, rs, img);
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_TELE); /* 1.0x ASF */
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    cfg.use_ltm = 0U;
    cfg.use_anr = 0U;
    cfg.use_asf = 0U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, NULL) == 0);
    cfg.use_asf = 1U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, NULL) == 0);
    /* Flat interior pixels unchanged; edge pixels boosted */
    assert(nv2[16U * w + 8U] == nv1[16U * w + 8U]);
    assert(nv2[16U * w + 56U] == nv1[16U * w + 56U]);
    assert((int)nv2[16U * w + 32U] - (int)nv2[16U * w + 31U] >
           (int)nv1[16U * w + 32U] - (int)nv1[16U * w + 31U]);

    /* LTM20: outdoor high-contrast lifts shadow quadrant; deep night (lux_idx=520) turns LTM off */
    uint16_t ltm_m_day = 0, ltm_d = 0, ltm_b = 0, ltm_m_night = 0;
    qcom_cam_isp_ltm_params(QCOM_CAM_REAR_MAIN, 200U, 256U, &ltm_m_day, &ltm_d, &ltm_b);
    qcom_cam_isp_ltm_params(QCOM_CAM_REAR_MAIN, 520U, 256U, &ltm_m_night, &ltm_d, &ltm_b);
    assert(ltm_m_day > 0U && ltm_m_night == 0U);

    for (uint32_t y = 0U; y < h; y++) {
        for (uint32_t x = 0U; x < w; x++) {
            img[y * w + x] = (x < 32U) ? 140U : 880U;
        }
    }
    pack_bayer_u16(raw, w, h, rs, img);
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.lux_idx = 200U;
    cfg.use_asf = 0U;
    cfg.use_anr = 0U;
    cfg.use_ltm = 0U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv1, w, h, NULL) == 0);
    cfg.use_ltm = 1U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, w, h, rs, &cfg, nv2, w, h, NULL) == 0);
    assert(nv2[32U * w + 8U] > nv1[32U * w + 8U]); /* Dark shadow lifted by LTM20! */

    free(img);
    free(raw);
    free(nv1);
    free(nv2);
}

static void test_orientation_rotation_and_4band_bit_exact(void)
{
    /* 1. Verify official Xiaomi 13 sensor mount orientation helper */
    const QcomCamSensorModeDesc *m_wide  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30);
    const QcomCamSensorModeDesc *m_front = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,     QCOM_CAM_MODE_VIDEO_16_9_30);
    assert(m_wide && m_front);
    assert(qcom_cam_isp_mode_transform(m_wide,  1) == QCOM_CAM_ISP_XFORM_ROT90_CW);
    assert(qcom_cam_isp_mode_transform(m_front, 1) == QCOM_CAM_ISP_XFORM_ROT270_HMIR);
    assert(qcom_cam_isp_mode_transform(m_front, 0) == QCOM_CAM_ISP_XFORM_ROT270_CW);

    /* 2. Asymmetric 4-quadrant 96x64 image -> verify exact corner positions for all 4 transforms */
    const uint32_t ww = 96U, wh = 64U, rs = 120U;
    uint16_t *img = (uint16_t *)calloc((size_t)ww * wh, sizeof(uint16_t));
    uint8_t  *raw = (uint8_t *)calloc((size_t)rs * wh, 1U);
    assert(img && raw);
    for (uint32_t y = 0U; y < wh; y++) {
        for (uint32_t x = 0U; x < ww; x++) {
            /* Distinct brightness per quadrant: TL < TR < BL < BR */
            uint16_t v;
            if (y < wh / 2U && x < ww / 2U)      v = 160U; /* TL */
            else if (y < wh / 2U)                v = 320U; /* TR */
            else if (x < ww / 2U)                v = 520U; /* BL */
            else                                 v = 820U; /* BR */
            img[y * ww + x] = v;
        }
    }
    pack_bayer_u16(raw, ww, wh, rs, img);

    uint8_t *nv_rot = (uint8_t *)calloc(qcom_cam_nv12_bytes(wh, ww), 1U);
    uint8_t *nv_hm  = (uint8_t *)calloc(qcom_cam_nv12_bytes(ww, wh), 1U);
    uint8_t *bg_rot = (uint8_t *)calloc(qcom_cam_bgra_bytes(wh, ww), 1U);
    assert(nv_rot && nv_hm && bg_rot);

    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    cfg.orientation_compensate = 1U;
    cfg.use_ltm = 0U;
    cfg.use_asf = 0U;

    /* ROT90_CW (64x96): TL->TR, TR->BR, BL->TL, BR->BL => TL(BL) > TR(TL), BL(BR) > BR(TR) */
    cfg.transform = QCOM_CAM_ISP_XFORM_ROT90_CW;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, ww, wh, rs, &cfg, nv_rot, wh, ww, NULL) == 0);
    {
        const uint8_t tl = nv_rot[8U * wh + 8U];
        const uint8_t tr = nv_rot[8U * wh + (wh - 8U)];
        const uint8_t bl = nv_rot[(ww - 8U) * wh + 8U];
        const uint8_t br = nv_rot[(ww - 8U) * wh + (wh - 8U)];
        /* tr=old_TL < br=old_TR < tl=old_BL < bl=old_BR */
        assert(tr < br && br < tl && tl < bl);
    }

    /* ROT90_CW BGRA32 matches exact same corner geometry */
    assert(qcom_cam_isp_process_raw10_to_bgra(raw, ww, wh, rs, &cfg, bg_rot, wh, ww, NULL) == 0);
    {
        const uint8_t tl = bg_rot[(8U * wh + 8U) * 4U + 1U];
        const uint8_t tr = bg_rot[(8U * wh + (wh - 8U)) * 4U + 1U];
        const uint8_t bl = bg_rot[((ww - 8U) * wh + 8U) * 4U + 1U];
        const uint8_t br = bg_rot[((ww - 8U) * wh + (wh - 8U)) * 4U + 1U];
        assert(tr < br && br < tl && tl < bl);
    }

    /* ROT270_CW (64x96): TL->BL, TR->TL, BL->BR, BR->TR => bl=old_TL < tl=old_TR < br=old_BL < tr=old_BR */
    cfg.transform = QCOM_CAM_ISP_XFORM_ROT270_CW;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, ww, wh, rs, &cfg, nv_rot, wh, ww, NULL) == 0);
    {
        const uint8_t tl = nv_rot[8U * wh + 8U];
        const uint8_t tr = nv_rot[8U * wh + (wh - 8U)];
        const uint8_t bl = nv_rot[(ww - 8U) * wh + 8U];
        const uint8_t br = nv_rot[(ww - 8U) * wh + (wh - 8U)];
        assert(bl < tl && tl < br && br < tr);
    }

    /* ROT270_HMIR (64x96 transpose): TL->TL, TR->BL, BL->TR, BR->BR => tl < bl < tr < br */
    cfg.transform = QCOM_CAM_ISP_XFORM_ROT270_HMIR;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, ww, wh, rs, &cfg, nv_rot, wh, ww, NULL) == 0);
    {
        const uint8_t tl = nv_rot[8U * wh + 8U];
        const uint8_t tr = nv_rot[8U * wh + (wh - 8U)];
        const uint8_t bl = nv_rot[(ww - 8U) * wh + 8U];
        const uint8_t br = nv_rot[(ww - 8U) * wh + (wh - 8U)];
        assert(tl < bl && bl < tr && tr < br);
    }

    /* HMIRROR (96x64): TL<->TR, BL<->BR => tr < tl < br < bl */
    cfg.transform = QCOM_CAM_ISP_XFORM_HMIRROR;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, ww, wh, rs, &cfg, nv_hm, ww, wh, NULL) == 0);
    {
        const uint8_t tl = nv_hm[8U * ww + 8U];
        const uint8_t tr = nv_hm[8U * ww + (ww - 8U)];
        const uint8_t bl = nv_hm[(wh - 8U) * ww + 8U];
        const uint8_t br = nv_hm[(wh - 8U) * ww + (ww - 8U)];
        assert(tr < tl && tl < br && br < bl);
    }

    free(img); free(raw); free(nv_rot); free(nv_hm); free(bg_rot);

    /* 3. BIT-EXACT 4-band parallel == 1-band output across ALL ISP stages & transforms! */
    const uint32_t pw = 160U, ph = 128U, prs = 200U;
    uint16_t *pimg = (uint16_t *)calloc((size_t)pw * ph, sizeof(uint16_t));
    uint8_t  *praw = (uint8_t *)calloc((size_t)prs * ph, 1U);
    assert(pimg && praw);
    uint32_t rng = 0x98765432U;
    for (uint32_t y = 0U; y < ph; y++) {
        for (uint32_t x = 0U; x < pw; x++) {
            uint32_t base = 160U + (x * 4U) + (y * 2U);
            if (((x / 16U) ^ (y / 16U)) & 1U) base += 120U;
            base += (test_prng(&rng) & 31U);
            if (base > 1000U) base = 1000U;
            pimg[y * pw + x] = (uint16_t)base;
        }
    }
    pimg[64U * pw + 80U] = 1023U; /* Defect pixel on band boundary! */
    pack_bayer_u16(praw, pw, ph, prs, pimg);

    QcomCamLscTable lsc;
    memset(&lsc, 0, sizeof(lsc));
    lsc.valid = 1U;
    for (uint32_t i = 0U; i < FUXI_EEPROM_LSC_NODES; i++) {
        for (uint32_t c = 0U; c < 4U; c++) lsc.gain_q10[c][i] = (uint16_t)(1024U + (i % 17U) * 16U);
    }

    const size_t nv_sz = qcom_cam_nv12_bytes(pw, ph);
    uint8_t *prev = (uint8_t *)malloc(nv_sz);
    uint8_t *out1 = (uint8_t *)calloc(nv_sz, 1U);
    uint8_t *out4 = (uint8_t *)calloc(nv_sz, 1U);
    assert(prev && out1 && out4);
    for (size_t i = 0U; i < nv_sz; i++) prev[i] = (uint8_t)(80U + (i & 63U));

    const QcomCamIspTransform xforms[4] = {
        QCOM_CAM_ISP_XFORM_NONE,
        QCOM_CAM_ISP_XFORM_ROT90_CW,
        QCOM_CAM_ISP_XFORM_ROT270_HMIR,
        QCOM_CAM_ISP_XFORM_HMIRROR,
    };
    for (uint32_t ti = 0U; ti < 4U; ti++) {
        const QcomCamIspTransform xf = xforms[ti];
        const int rot = (xf == QCOM_CAM_ISP_XFORM_ROT90_CW || xf == QCOM_CAM_ISP_XFORM_ROT270_HMIR);
        const uint32_t dw = rot ? ph : pw;
        const uint32_t dh = rot ? pw : ph;

        qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
        cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
        cfg.analog_gain_q8 = 8U * 256U;
        cfg.lux_idx = 220U;
        cfg.lsc = &lsc;
        cfg.use_bpc = 1U;
        cfg.use_anr = 1U;
        cfg.use_tnr = 1U;
        cfg.use_ltm = 1U;
        cfg.use_asf = 1U;
        cfg.prev_y = prev;
        cfg.prev_y_stride = dw;
        cfg.prev_uv = prev + (size_t)dw * dh;
        cfg.prev_uv_stride = dw;
        cfg.orientation_compensate = (xf != QCOM_CAM_ISP_XFORM_NONE) ? 1U : 0U;
        cfg.transform = xf;

        QcomCamIspJob job1, job4;
        QcomCamIspMetrics m1, m4;
        InvalTracker tr = { 0U, 0U };
        assert(qcom_cam_isp_job_prepare(&job1, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                        out1, dw, out1 + (size_t)dw * dh, dw, dw, dh, 1U,
                                        NULL, NULL, NULL) == 0);
        assert(job1.band_count == 1U);
        qcom_cam_isp_job_execute(&job1, NULL, NULL, &m1);

        assert(qcom_cam_isp_job_prepare(&job4, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                        out4, dw, out4 + (size_t)dw * dh, dw, dw, dh, 4U,
                                        track_inval_cb, &tr, NULL) == 0);
        assert(job4.band_count == 4U);
        /* Run bands in reverse order to prove total inter-band independence */
        for (int b = 3; b >= 0; b--) {
            qcom_cam_isp_job_run_band(&job4, (uint32_t)b);
        }
        m4 = job4.ctx.metrics;
        assert(tr.calls == 4U && tr.total_bytes >= (size_t)prs * ph);
        assert(memcmp(out1, out4, nv_sz) == 0);
        assert(m1.est_cct_k == m4.est_cct_k && m1.avg_luma10 == m4.avg_luma10);
    }

    /* Also verify bit-exact 4-band == 1-band for BGRA32 (ROT90_CW) and YUY2 (NONE) */
    const size_t bg_sz = qcom_cam_bgra_bytes(ph, pw);
    uint8_t *bg1 = (uint8_t *)calloc(bg_sz, 1U);
    uint8_t *bg4 = (uint8_t *)calloc(bg_sz, 1U);
    assert(bg1 && bg4);
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    cfg.analog_gain_q8 = 8U * 256U;
    cfg.lsc = &lsc;
    cfg.orientation_compensate = 1U;
    cfg.transform = QCOM_CAM_ISP_XFORM_ROT90_CW;
    {
        QcomCamIspJob j1, j4;
        assert(qcom_cam_isp_job_prepare(&j1, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                                        bg1, ph * 4U, NULL, 0U, ph, pw, 1U, NULL, NULL, NULL) == 0);
        assert(qcom_cam_isp_job_prepare(&j4, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                                        bg4, ph * 4U, NULL, 0U, ph, pw, 4U, NULL, NULL, NULL) == 0);
        qcom_cam_isp_job_run_sync(&j1);
        for (int b = (int)j4.band_count - 1; b >= 0; b--) qcom_cam_isp_job_run_band(&j4, (uint32_t)b);
        assert(memcmp(bg1, bg4, bg_sz) == 0);
    }

    const size_t yy_sz = qcom_cam_yuy2_bytes(pw, ph);
    uint8_t *yy1 = (uint8_t *)calloc(yy_sz, 1U);
    uint8_t *yy4 = (uint8_t *)calloc(yy_sz, 1U);
    assert(yy1 && yy4);
    cfg.orientation_compensate = 0U;
    cfg.transform = QCOM_CAM_ISP_XFORM_NONE;
    {
        QcomCamIspJob j1, j4;
        assert(qcom_cam_isp_job_prepare(&j1, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_YUY2,
                                        yy1, pw * 2U, NULL, 0U, pw, ph, 1U, NULL, NULL, NULL) == 0);
        assert(qcom_cam_isp_job_prepare(&j4, praw, pw, ph, prs, &cfg, QCOM_CAM_ISP_FMT_YUY2,
                                        yy4, pw * 2U, NULL, 0U, pw, ph, 4U, NULL, NULL, NULL) == 0);
        qcom_cam_isp_job_run_sync(&j1);
        for (int b = (int)j4.band_count - 1; b >= 0; b--) qcom_cam_isp_job_run_band(&j4, (uint32_t)b);
        assert(memcmp(yy1, yy4, yy_sz) == 0);
    }

    free(pimg); free(praw); free(prev); free(out1); free(out4);
    free(bg1); free(bg4); free(yy1); free(yy4);
}

static void test_multizone_chromatix_awb(void)
{
    /* 1. Exact sensorCalV1 golden D50 ratios across ALL 4 Xiaomi 13 sensors */
    uint16_t rg = 0U, bg = 0U;
    qcom_cam_isp_golden_d50(QCOM_CAM_REAR_MAIN,  &rg, &bg); assert(rg == 500U && bg == 600U);
    qcom_cam_isp_golden_d50(QCOM_CAM_FRONT,      &rg, &bg); assert(rg == 632U && bg == 621U);
    qcom_cam_isp_golden_d50(QCOM_CAM_REAR_ULTRA, &rg, &bg); assert(rg == 590U && bg == 678U);
    qcom_cam_isp_golden_d50(QCOM_CAM_REAR_TELE,  &rg, &bg); assert(rg == 571U && bg == 675U);

    /* 2. Continuous 5-CCT Q12 CCM row-sum == 4096 across all 4 sensors */
    for (uint32_t sid = 0U; sid < QCOM_CAM_SENSOR_COUNT; sid++) {
        int16_t m12[9];
        qcom_cam_isp_interp_ccm_q12((QcomCamSensorId)sid, 3800U, m12);
        for (int r = 0; r < 3; r++) {
            assert((int)m12[r * 3] + (int)m12[r * 3 + 1] + (int)m12[r * 3 + 2] == 4096);
        }
    }

    /* 3. End-to-end RAW10 64x48 BG stats + SFMLCZV1 yellow-wall rejection:
     *    Top 35% of RAW10 frame = IMX800 D50 daylight (R/G=512, B/G=614, inside day_detect[0] [362..588]x[471..696])
     *    Bottom 65% of RAW10 frame = yellow MLC wall (R/G=768, B/G=333, inside yellow_mlcz[1] [660..855]x[189..364]) */
    const uint32_t aw = 128U, ah = 96U, ars = 160U;
    uint8_t *araw = (uint8_t *)calloc((size_t)ars * ah, 1U);
    assert(araw != NULL);
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.lux_idx = 200U; /* Outdoor daylight */

    for (uint32_t y = 0U; y < ah; y++) {
        uint8_t *row = araw + (size_t)y * ars;
        const int is_day = (y < 34U);
        const uint16_t r10 = is_day ? (64U + 200U) : (64U + 300U);
        const uint16_t g10 = 64U + 400U;
        const uint16_t b10 = is_day ? (64U + 240U) : (64U + 130U);
        for (uint32_t x = 0U; x < aw; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; i++) {
                const uint32_t phase = ((y & 1U) << 1) | ((x + i) & 1U);
                /* IMX800 BGGR: 0=B, 1=Gb, 2=Gr, 3=R */
                p[i] = (phase == 0U) ? b10 : (phase == 3U) ? r10 : g10;
            }
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }

    QcomCamCompactStats st;
    assert(qcom_cam_isp_collect_stats_raw10(araw, aw, ah, ars, &cfg, &st) == 0);
    assert(st.valid == 1U && st.bg_day_zones > 0U && st.bg_mlcz_zones > 0U);

    QcomCamAwbState awb;
    qcom_cam_awb_init(&awb, QCOM_CAM_REAR_MAIN);
    qcom_cam_isp_awb_step(&awb, &cfg, &st);
    assert(awb.mlcz_day_active == 1U);
    assert(awb.mlcz_rejected_zones > 0U);
    assert(awb.cct_k >= 4400U); /* Daylight preserved instead of collapsing to ~3000K yellow wall! */

    /* 4. SFDistWVV1 off-locus rejection: mix 50% D50 neutral with 50% saturated green (off Planckian locus) */
    for (uint32_t y = 0U; y < ah; y++) {
        uint8_t *row = araw + (size_t)y * ars;
        const int is_day = (y < ah / 2U);
        const uint16_t r10 = is_day ? (64U + 200U) : (64U + 80U);
        const uint16_t g10 = is_day ? (64U + 400U) : (64U + 520U);
        const uint16_t b10 = is_day ? (64U + 240U) : (64U + 80U);
        for (uint32_t x = 0U; x < aw; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; i++) {
                const uint32_t phase = ((y & 1U) << 1) | ((x + i) & 1U);
                p[i] = (phase == 0U) ? b10 : (phase == 3U) ? r10 : g10;
            }
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }
    assert(qcom_cam_isp_collect_stats_raw10(araw, aw, ah, ars, &cfg, &st) == 0);
    QcomCamAwbState awb_dist;
    qcom_cam_awb_init(&awb_dist, QCOM_CAM_REAR_MAIN);
    qcom_cam_isp_awb_step(&awb_dist, &cfg, &st);
    assert(awb_dist.cct_k >= 4400U && awb_dist.cct_k <= 6000U);

    /* 5. temporalAWBV1 IIR smooth convergence from daylight (~5000K) to warm indoor (~2850K) */
    fill_solid_bayer(araw, aw, ah, ars, cfg.bayer_fmt, 64U + 360U, 64U + 400U, 64U + 135U);
    cfg.lux_idx = 380U;
    assert(qcom_cam_isp_collect_stats_raw10(araw, aw, ah, ars, &cfg, &st) == 0);
    uint32_t prev_cct = awb.cct_k;
    for (int f = 0; f < 16; f++) {
        qcom_cam_isp_awb_step(&awb, &cfg, &st);
        assert(awb.cct_k <= prev_cct + 20U); /* Smooth monotonic drop, zero oscillation */
        prev_cct = awb.cct_k;
    }
    assert(awb.cct_k <= 3300U);

    /* 6. AWB Lock freezes gains & CCT completely across sudden cool shade shift */
    qcom_cam_awb_set_lock(&awb, 1);
    const uint32_t lock_cct = awb.cct_k;
    const uint32_t lock_r = awb.gain_r_q12, lock_b = awb.gain_b_q12;
    fill_solid_bayer(araw, aw, ah, ars, cfg.bayer_fmt, 64U + 140U, 64U + 400U, 64U + 330U);
    assert(qcom_cam_isp_collect_stats_raw10(araw, aw, ah, ars, &cfg, &st) == 0);
    qcom_cam_isp_awb_step(&awb, &cfg, &st);
    assert(awb.locked == 1U && awb.cct_k == lock_cct);
    assert(awb.gain_r_q12 == lock_r && awb.gain_b_q12 == lock_b);

    /* 7. Manual WB gains applied verbatim */
    qcom_cam_awb_set_lock(&awb, 0);
    qcom_cam_awb_set_manual_gains(&awb, 7000U, 4096U, 5200U);
    qcom_cam_isp_awb_step(&awb, &cfg, &st);
    assert(awb.manual_gains == 1U);
    assert(awb.gain_r_q12 == 7000U && awb.gain_g_q12 == 4096U && awb.gain_b_q12 == 5200U);
    free(araw);
}

int main(void)
{
    /* 1. Gamma LUT monotonicity and endpoints */
    const uint8_t *lut = qcom_cam_gamma_lut();
    assert(lut[0] == 0U && lut[255] == 255U);
    for (int i = 1; i < 256; i++) assert(lut[i] >= lut[i - 1]);

    /* 2. NV12 size calculation */
    assert(qcom_cam_nv12_bytes(0U, 100U) == 0U);
    assert(qcom_cam_nv12_bytes(101U, 100U) == 0U);
    assert(qcom_cam_nv12_bytes(100U, 101U) == 0U);
    assert(qcom_cam_nv12_bytes(64U, 48U) == 64U * 48U * 3U / 2U);

    /* 3. RAW10 pack / unpack round-trip across all 4 lanes */
    uint8_t pk[5];
    qcom_cam_raw10_pack4(pk, 0x001U, 0x15AU, 0x2ABU, 0x3FFU);
    assert(qcom_cam_raw10_px10(pk, 0U) == 0x001U);
    assert(qcom_cam_raw10_px10(pk, 1U) == 0x15AU);
    assert(qcom_cam_raw10_px10(pk, 2U) == 0x2ABU);
    assert(qcom_cam_raw10_px10(pk, 3U) == 0x3FFU);
    assert(qcom_cam_raw10_px8(pk, 0U) == 0x00U);
    assert(qcom_cam_raw10_px8(pk, 1U) == 0x56U);
    assert(qcom_cam_raw10_px8(pk, 2U) == 0xAAU);
    assert(qcom_cam_raw10_px8(pk, 3U) == 0xFFU);

    /* 4. Error handling */
    uint8_t dummy_raw[128] = {0};
    uint8_t dummy_dst[128] = {0};
    assert(qcom_cam_debayer_raw10_to_nv12(NULL, 16, 16, 20, QCOM_CAM_BAYER_GRBG, dummy_dst, 8, 8) == -1);
    assert(qcom_cam_debayer_raw10_to_nv12(dummy_raw, 16, 16, 20, QCOM_CAM_BAYER_GRBG, dummy_dst, 7, 8) == -1);
    assert(qcom_cam_debayer_raw10_to_nv12(dummy_raw, 16, 16, 16, QCOM_CAM_BAYER_GRBG, dummy_dst, 8, 8) == -2);

    /* 5. Neutral gray frame -> UV centered at ~128, Y within limited BT.601 range */
    const uint32_t rw = 64U, rh = 48U, rs = 80U, dw = 32U, dh = 24U;
    const size_t raw_sz = (size_t)rs * rh;
    const size_t nv12_sz = qcom_cam_nv12_bytes(dw, dh);
    uint8_t *raw  = (uint8_t *)calloc(1, raw_sz);
    uint8_t *nv12 = (uint8_t *)calloc(1, nv12_sz);
    assert(raw && nv12);

    QcomCamBayerFmt fmts[4] = {
        QCOM_CAM_BAYER_GRBG, QCOM_CAM_BAYER_BGGR, QCOM_CAM_BAYER_RGGB, QCOM_CAM_BAYER_GBRG
    };
    for (int f = 0; f < 4; f++) {
        fill_solid_bayer(raw, rw, rh, rs, fmts[f], 320U, 320U, 320U);
        assert(qcom_cam_debayer_raw10_to_nv12(raw, rw, rh, rs, fmts[f], nv12, dw, dh) == 0);
        uint8_t y0 = nv12[0];
        uint8_t u0 = nv12[dw * dh];
        uint8_t v0 = nv12[dw * dh + 1U];
        assert(y0 > 80U && y0 < 180U);
        assert(u0 >= 126U && u0 <= 130U);
        assert(v0 >= 126U && v0 <= 130U);
    }

    /* 6. Red-dominant frame -> V > 128 and U < 128 across GRBG & BGGR (IMX800/OV32C) */
    fill_solid_bayer(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, 900U, 200U, 100U);
    assert(qcom_cam_debayer_raw10_to_nv12(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, nv12, dw, dh) == 0);
    /* Gray-world balances uniform tint somewhat, check extreme tint still pushes V > U */
    assert(nv12[dw * dh + 1U] > nv12[dw * dh]);

    fill_solid_bayer(raw, rw, rh, rs, QCOM_CAM_BAYER_BGGR, 100U, 200U, 900U);
    assert(qcom_cam_debayer_raw10_to_nv12(raw, rw, rh, rs, QCOM_CAM_BAYER_BGGR, nv12, dw, dh) == 0);
    /* Blue-dominant frame -> U > V */
    assert(nv12[dw * dh] > nv12[dw * dh + 1U]);

    /* 7. Black frame (below black level 64 in 10-bit) -> Y=16, U=128, V=128 */
    fill_solid_bayer(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, 40U, 40U, 40U);
    assert(qcom_cam_debayer_raw10_to_nv12(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, nv12, dw, dh) == 0);
    assert(nv12[0] == 16U && nv12[dw * dh] == 128U && nv12[dw * dh + 1U] == 128U);

    /* 8. Direct RAW10 -> YUY2 4:2:2 validation */
    assert(qcom_cam_yuy2_bytes(1280U, 720U) == 1843200U);
    assert(qcom_cam_yuy2_bytes(0U, 720U) == 0U);
    assert(qcom_cam_yuy2_bytes(1279U, 720U) == 0U);
    uint8_t *yuy2 = (uint8_t *)malloc(qcom_cam_yuy2_bytes(dw, dh));
    assert(yuy2 != NULL);
    assert(qcom_cam_debayer_raw10_to_yuy2(NULL, rw, rh, rs, QCOM_CAM_BAYER_GRBG, yuy2, dw, dh) < 0);
    assert(qcom_cam_debayer_raw10_to_yuy2(raw, rw, rh, rs - 1U, QCOM_CAM_BAYER_GRBG, yuy2, dw, dh) == -2);

    /* Black frame -> [Y0=16, U=128, Y1=16, V=128] */
    assert(qcom_cam_debayer_raw10_to_yuy2(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, yuy2, dw, dh) == 0);
    assert(yuy2[0] == 16U && yuy2[1] == 128U && yuy2[2] == 16U && yuy2[3] == 128U);

    /* Neutral gray frame across all Bayer orders -> U/V near 128 */
    for (size_t f = 0; f < 4U; f++) {
        fill_solid_bayer(raw, rw, rh, rs, fmts[f], 512U, 512U, 512U);
        assert(qcom_cam_debayer_raw10_to_yuy2(raw, rw, rh, rs, fmts[f], yuy2, dw, dh) == 0);
        assert(yuy2[0] > 80U && yuy2[0] < 180U);
        assert(yuy2[2] == yuy2[0]);
        assert(yuy2[1] >= 126U && yuy2[1] <= 130U);
        assert(yuy2[3] >= 126U && yuy2[3] <= 130U);
    }

    /* Red-dominant (GRBG) -> V > U; Blue-dominant (BGGR) -> U > V */
    fill_solid_bayer(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, 900U, 200U, 100U);
    assert(qcom_cam_debayer_raw10_to_yuy2(raw, rw, rh, rs, QCOM_CAM_BAYER_GRBG, yuy2, dw, dh) == 0);
    assert(yuy2[3] > yuy2[1]);
    fill_solid_bayer(raw, rw, rh, rs, QCOM_CAM_BAYER_BGGR, 100U, 200U, 900U);
    assert(qcom_cam_debayer_raw10_to_yuy2(raw, rw, rh, rs, QCOM_CAM_BAYER_BGGR, yuy2, dw, dh) == 0);
    assert(yuy2[1] > yuy2[3]);

    /* 9. Official Chromatix color science checks across all 4 Xiaomi 13 sensors */
    for (uint32_t sid = 0U; sid < QCOM_CAM_SENSOR_COUNT; sid++) {
        const QcomCamSensorId s = (QcomCamSensorId)sid;
        /* Per-sensor 10-bit black level (exact Xiaomi 13 Chromatix V3.5.1 BLS: OV32C == 2!) */
        const uint16_t bl = qcom_cam_isp_black_level10(s);
        if (s == QCOM_CAM_REAR_MAIN)       assert(bl == 64U);
        else if (s == QCOM_CAM_FRONT)      assert(bl == 2U);
        else if (s == QCOM_CAM_REAR_ULTRA) assert(bl == 65U);
        else if (s == QCOM_CAM_REAR_TELE)  assert(bl == 64U);

        /* Per-sensor 257-knot Chromatix gamma15_ipe_v2 monotonicity & endpoints */
        const uint8_t *glut = qcom_cam_isp_sensor_gamma_lut(s);
        assert(glut[0] == 0U && glut[256] == 255U);
        for (uint32_t i = 1U; i < 257U; i++) assert(glut[i] >= glut[i - 1U]);

        /* Per-sensor cc14_ipe_v2 3x3 CCM exact row-sum == 1024 across full CCT sweep */
        const uint32_t ccts[] = { 1900U, 2500U, 3000U, 3500U, 4000U, 4500U, 5000U, 5800U, 6500U, 8000U };
        for (size_t c = 0U; c < sizeof(ccts) / sizeof(ccts[0]); c++) {
            int16_t m[9];
            qcom_cam_isp_interp_ccm(s, ccts[c], m);
            for (int r = 0; r < 3; r++) {
                const int sum = (int)m[r * 3 + 0] + (int)m[r * 3 + 1] + (int)m[r * 3 + 2];
                assert(sum == 1024);
            }
            /* Diagonal elements must be strictly positive (color-preserving matrix) */
            assert(m[0] > 900 && m[4] > 900 && m[8] > 1200);
        }

        /* refPtV1 CCT estimation separates warm tungsten (high R/G, low B/G) from cool shade (low R/G, high B/G) */
        const uint32_t cct_cool = qcom_cam_isp_estimate_cct(s, 230U, 1050U);
        const uint32_t cct_warm = qcom_cam_isp_estimate_cct(s, 1100U, 320U);
        assert(cct_cool >= 6500U && cct_warm <= 2850U && cct_cool > cct_warm);

        /* Golden D50 reference from refPtV1[3] is valid and non-zero */
        uint16_t grg = 0U, gbg = 0U;
        qcom_cam_isp_golden_d50(s, &grg, &gbg);
        assert(grg >= 400U && grg <= 700U && gbg >= 500U && gbg <= 750U);

        /* Unit-vector check through D50 CCM: pure R/G/B inputs keep dominant channel strictly maximal */
        int16_t m50[9];
        qcom_cam_isp_interp_ccm(s, 5000U, m50);
        assert(m50[0] > m50[3] && m50[0] > m50[6]);
        assert(m50[4] > m50[1] && m50[4] > m50[7]);
        assert(m50[8] > m50[2] && m50[8] > m50[5]);
    }

    /* 10. Full Chromatix ISP pipeline: BT.709, full-range, manual WB, BGRA32, and EEPROM ratio */
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    QcomCamIspMetrics met;
    fill_solid_bayer(raw, rw, rh, rs, cfg.bayer_fmt, 400U, 400U, 400U);

    /* EEPROM module-to-golden AWB calibration shifts channel gains proportionally */
    QcomCamIspMetrics met_uncal, met_cal;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, nv12, dw, dh, &met_uncal) == 0);
    qcom_cam_isp_golden_d50(QCOM_CAM_REAR_MAIN, &cfg.golden_rg_q10, &cfg.golden_bg_q10);
    cfg.eeprom_rg_q10 = (uint16_t)(cfg.golden_rg_q10 - 50U); /* Module 10% low in R -> boost R gain */
    cfg.eeprom_bg_q10 = (uint16_t)(cfg.golden_bg_q10 + 50U); /* Module ~9% high in B -> reduce B gain */
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, nv12, dw, dh, &met_cal) == 0);
    assert(met_cal.gain_r_q8 > met_uncal.gain_r_q8);
    assert(met_cal.gain_b_q8 < met_uncal.gain_b_q8);
    cfg.eeprom_rg_q10 = cfg.eeprom_bg_q10 = cfg.golden_rg_q10 = cfg.golden_bg_q10 = 0U;

    /* Neutral gray stays neutral through Chromatix CCM + gamma in BT.709 full-range NV12 */
    cfg.use_bt709  = 1U;
    cfg.full_range = 1U;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, nv12, dw, dh, &met) == 0);
    assert(nv12[dw * dh] >= 127U && nv12[dw * dh] <= 129U);
    assert(nv12[dw * dh + 1U] >= 127U && nv12[dw * dh + 1U] <= 129U);

    /* BGRA32 output: neutral gray -> B == G == R and alpha == 0xFF */
    assert(qcom_cam_bgra_bytes(dw, dh) == (size_t)dw * dh * 4U);
    uint8_t *bgra = (uint8_t *)calloc(1U, qcom_cam_bgra_bytes(dw, dh));
    assert(bgra != NULL);
    assert(qcom_cam_isp_process_raw10_to_bgra(raw, rw, rh, rs, &cfg, bgra, dw, dh, &met) == 0);
    assert(bgra[3] == 0xFFU);
    assert(bgra[0] == bgra[1] && bgra[1] == bgra[2] && bgra[0] > 80U);

    /* Manual WB: warm 2850K boosts B gain relative to cool 6500K */
    cfg.wb_auto = 0U;
    cfg.wb_temp_k = 2850U;
    QcomCamIspMetrics met_warm, met_cool;
    assert(qcom_cam_isp_process_raw10_to_yuy2(raw, rw, rh, rs, &cfg, yuy2, dw, dh, &met_warm) == 0);
    cfg.wb_temp_k = 6500U;
    assert(qcom_cam_isp_process_raw10_to_yuy2(raw, rw, rh, rs, &cfg, yuy2, dw, dh, &met_cool) == 0);
    assert(met_warm.est_cct_k == 2850U && met_cool.est_cct_k == 6500U);
    assert(met_warm.gain_b_q8 > met_cool.gain_b_q8);
    assert(met_cool.gain_r_q8 > met_warm.gain_r_q8);

    /* Brightness offset shifts Y cleanly */
    cfg.wb_auto = 1U;
    cfg.brightness_offset = 0;
    assert(qcom_cam_isp_process_raw10_to_yuy2(raw, rw, rh, rs, &cfg, yuy2, dw, dh, NULL) == 0);
    const uint8_t y_base = yuy2[0];
    cfg.brightness_offset = 20;
    assert(qcom_cam_isp_process_raw10_to_yuy2(raw, rw, rh, rs, &cfg, yuy2, dw, dh, NULL) == 0);
    assert(yuy2[0] >= y_base + 18U);
    cfg.brightness_offset = 0;

    /* 11. Bilinear 17x13 LSC lifts corner pixels while preserving center pixel identically */
    QcomCamLscTable lsc;
    memset(&lsc, 0, sizeof(lsc));
    lsc.valid = 1U;
    for (uint32_t r = 0U; r < FUXI_EEPROM_LSC_H; r++) {
        for (uint32_t c = 0U; c < FUXI_EEPROM_LSC_W; c++) {
            const uint32_t idx = r * FUXI_EEPROM_LSC_W + c;
            const int32_t dr = (int32_t)r - 6;
            const int32_t dc = (int32_t)c - 8;
            const uint16_t g = (uint16_t)(1024 + (dr * dr + dc * dc) * 10);
            for (uint32_t ch = 0U; ch < 4U; ch++) lsc.gain_q10[ch][idx] = g;
        }
    }
    fill_solid_bayer(raw, rw, rh, rs, cfg.bayer_fmt, 260U, 260U, 260U);
    cfg.ae_auto = 0U;
    cfg.digital_gain_q8 = 256U;
    cfg.lsc = NULL;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, nv12, dw, dh, NULL) == 0);
    const uint8_t y_corner_nolsc = nv12[0];
    const uint8_t y_center_nolsc = nv12[(dh / 2U) * dw + (dw / 2U)];
    cfg.lsc = &lsc;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, nv12, dw, dh, NULL) == 0);
    const uint8_t y_corner_lsc = nv12[0];
    const uint8_t y_center_lsc = nv12[(dh / 2U) * dw + (dw / 2U)];
    assert(y_corner_lsc > y_corner_nolsc + 15U);
    assert(y_center_lsc >= y_center_nolsc && y_center_lsc <= y_center_nolsc + 2U);

    free(bgra);
    free(yuy2);
    free(raw);
    free(nv12);

    /* 12. SWAR RAW10 unpack, gain-adaptive BLS, BPC, 5x5 vs 2x2, remosaic, ANR/TNR, LTM/ASF,
     *     32x32 cache-blocked rotation, bit-exact 4-band parallel workers, and 64x48 AWB */
    test_swar_unpack_and_gain_adaptive_bls();
    test_bpc_demosaic_remosaic_anr_tnr_ltm_asf();
    test_orientation_rotation_and_4band_bit_exact();
    test_multizone_chromatix_awb();

    printf("PASS cam_isp_host\n");
    return 0;
}
