#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "QcomCamIsp.h"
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
        /* Per-sensor 10-bit black level */
        const uint16_t bl = qcom_cam_isp_black_level10(s);
        assert(bl == 64U || bl == 65U);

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
    printf("PASS cam_isp_host\n");
    return 0;
}
