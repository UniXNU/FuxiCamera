/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_camin_abi_host.c - Host ASan+UBSan tests for FuxiAppleH16Abi.
 */
#include "FuxiAppleH16Abi.h"
#include "QcomCamIsp.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_selector_table(void)
{
    assert(fuxi_h16_selector_spec(FUXI_H16_SELECTOR_COUNT) == NULL);

    /* Key verified V57AP (24A446) selectors */
    const FuxiH16SelectorSpec *s3 = fuxi_h16_selector_spec(3U);
    assert(s3 != NULL && s3->in_scalars == 1U && s3->out_scalars == 0U);

    const FuxiH16SelectorSpec *s6 = fuxi_h16_selector_spec(6U);
    assert(s6 != NULL && s6->in_struct_size == FUXI_H16_VAR_STRUCT &&
           (s6->flags & FUXI_H16_SEL_FLAG_ASYNC) != 0U);

    const FuxiH16SelectorSpec *s10 = fuxi_h16_selector_spec(10U);
    assert(s10 != NULL && s10->in_scalars == 4U && s10->out_scalars == 0U);

    const FuxiH16SelectorSpec *s14 = fuxi_h16_selector_spec(14U);
    assert(s14 != NULL && s14->in_scalars == 1U && s14->out_struct_size == 156U);

    const FuxiH16SelectorSpec *s15 = fuxi_h16_selector_spec(15U);
    assert(s15 != NULL && s15->out_struct_size == 24U);

    const FuxiH16SelectorSpec *s28 = fuxi_h16_selector_spec(28U);
    assert(s28 != NULL && s28->in_scalars == 2U && s28->out_struct_size == 212U);

    const FuxiH16SelectorSpec *s88 = fuxi_h16_selector_spec(88U);
    assert(s88 != NULL && (s88->flags & FUXI_H16_SEL_FLAG_UNSUPPORTED) != 0U);

    const FuxiH16SelectorSpec *s91 = fuxi_h16_selector_spec(91U);
    const FuxiH16SelectorSpec *s92 = fuxi_h16_selector_spec(92U);
    assert(s91 != NULL && s91->out_scalars == 1U);
    assert(s92 != NULL && s92->out_scalars == 1U);

    const FuxiH16SelectorSpec *s95 = fuxi_h16_selector_spec(95U);
    assert(s95 != NULL && s95->in_scalars == 2U && s95->out_struct_size == 8476U);

    const FuxiH16SelectorSpec *s104 = fuxi_h16_selector_spec(104U);
    assert(s104 != NULL && s104->out_scalars == 2U);

    const FuxiH16SelectorSpec *s116 = fuxi_h16_selector_spec(116U);
    assert(s116 != NULL && s116->out_scalars == 1U);
}

static void test_channel_mapping_and_info(void)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    uint32_t stream = 99U;

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_WIDE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_MAIN && stream == 0U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_TELE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_TELE && stream == 0U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_FRONT, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_FRONT && stream == 1U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_ULTRAWIDE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_ULTRA && stream == 0U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_FIRC, &sid, &stream) == 0);
    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_LIDAR, &sid, &stream) == 0);

    QcomCamEepromCal cal;
    memset(&cal, 0, sizeof(cal));
    cal.present    = 1U;
    cal.af_valid   = 1U;
    cal.awb_valid  = 1U;
    cal.af_inf_dac = 210U;
    cal.af_macro_dac = 790U;
    cal.awb_rg_q10 = 0x024AU;
    cal.awb_bg_q10 = 0x028BU;

    FuxiH16ChannelInfo wide;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_REAR_WIDE, 1U, 0x0800U, &cal, &wide) == 1);
    assert(wide.valid == 1U);
    assert(wide.sensor_id == 0x0800U);
    assert(wide.has_focus_actuator == 1U);
    assert(wide.focus_actuator_id == FUXI_VCM_AK7314_ADDR7);
    assert(strncmp(wide.module_sn, "FUXI-CH0-0800-024A", 18U) == 0);
    assert(wide.nvm_prefix[0] == 0x08U && wide.nvm_prefix[1] == 0x00U);

    FuxiH16ChannelInfo front;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_FRONT, 1U, 0x563243U, NULL, &front) == 1);
    assert(front.valid == 1U);
    assert(front.sensor_id == 0x3243U);
    assert(front.has_focus_actuator == 0U);
    assert(front.focus_actuator_id == 0U);

    FuxiH16ChannelInfo absent;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_FIRC, 1U, 0x1234U, NULL, &absent) == 0);
    assert(absent.valid == 0U);
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_REAR_WIDE, 0U, 0x0800U, NULL, &absent) == 0);
    assert(fuxi_h16_channel_num_configs(FUXI_H16_CH_REAR_WIDE, 1U) == QCOM_CAM_MODE_COUNT);
    assert(fuxi_h16_channel_num_configs(FUXI_H16_CH_FIRC, 1U) == 0U);
}

static void test_sensor_configs_and_pools(void)
{
    FuxiH16SensorConfig sc;
    assert(fuxi_h16_fill_sensor_config(FUXI_H16_CH_REAR_WIDE, 0U, &sc) == 1);
    assert(sc.words[1] == IMX800_RAW_WIDTH);
    assert(sc.words[2] == IMX800_RAW_HEIGHT);
    assert(sc.words[3] == (30U << 8));
    assert(fuxi_h16_fill_sensor_config(FUXI_H16_CH_FRONT, 0U, &sc) == 1);
    assert(sc.words[1] == OV32C_RAW_WIDTH);
    assert(fuxi_h16_fill_sensor_config(FUXI_H16_CH_FIRC, 0U, &sc) == 0);
    assert(fuxi_h16_fill_sensor_config(FUXI_H16_CH_REAR_WIDE, QCOM_CAM_MODE_COUNT, &sc) == 0);

    FuxiH16PoolEntry pools[8];
    const uint32_t n = fuxi_h16_build_pool_reply(FUXI_H16_CH_REAR_WIDE, pools, 8U);
    assert(n == 4U);
    assert(pools[0].pool_type == FUXI_H16_POOL_TYPE_META);
    assert(FUXI_H16_POOL_CH(pools[0].pool_id) == FUXI_H16_CH_REAR_WIDE);
    assert(FUXI_H16_POOL_TYPE(pools[0].pool_id) == FUXI_H16_POOL_TYPE_META);
    assert(pools[1].pool_type == FUXI_H16_POOL_TYPE_VIDEO);
    assert(pools[3].pool_type == FUXI_H16_POOL_TYPE_STILL_META);
}

static void test_platform_isp_ver_rev(void)
{
    uint32_t ver = 0U, rev = 0U;

    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_V57_PRO, &ver, &rev);
    assert(ver == 0x12U && rev == 0x18AU);
    fuxi_h16_platform_isp_ver_rev(0x62U, &ver, &rev);
    assert(ver == 0x12U && rev == 0x18AU);
    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_V57, &ver, &rev);
    assert(ver == 0x12U && rev == 0x18AU);

    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_16PRO, &ver, &rev);
    assert(ver == 0x11U && rev == 0x17AU);
    fuxi_h16_platform_isp_ver_rev(0x46U, &ver, &rev);
    assert(ver == 0x11U && rev == 0x17AU);

    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_15PRO, &ver, &rev);
    assert(ver == 0x10U && rev == 0x16AU);
    fuxi_h16_platform_isp_ver_rev(0x43U, &ver, &rev);
    assert(ver == 0x10U && rev == 0x16AU);

    /* Unknown platform falls back to V57AP (0x12, 0x18a) and tolerates NULL outputs. */
    fuxi_h16_platform_isp_ver_rev(0x9999U, &ver, &rev);
    assert(ver == 0x12U && rev == 0x18AU);
    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_15PRO, &ver, NULL);
    assert(ver == 0x10U);
    fuxi_h16_platform_isp_ver_rev(FUXI_H16_PLATFORM_16PRO, NULL, &rev);
    assert(rev == 0x17AU);
}

static void test_lsc_poly_and_ch_info_010d(void)
{
    uint8_t lsc[72];
    memset(lsc, 0xA5, sizeof(lsc));

    /* Absent channel or unprobed or out-of-range cfg returns 0 and zeroes all 72 bytes. */
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_FIRC, 0U, 1U, lsc) == 0);
    for (size_t i = 0U; i < sizeof(lsc); ++i) assert(lsc[i] == 0U);

    memset(lsc, 0xA5, sizeof(lsc));
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_REAR_WIDE, 0U, 0U, lsc) == 0);
    for (size_t i = 0U; i < sizeof(lsc); ++i) assert(lsc[i] == 0U);

    memset(lsc, 0xA5, sizeof(lsc));
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_REAR_WIDE, QCOM_CAM_MODE_COUNT, 1U, lsc) == 0);
    for (size_t i = 0U; i < sizeof(lsc); ++i) assert(lsc[i] == 0U);

    /* Valid probed channel populates header + identity poly (c0 = 1.0f at +0x10). */
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_REAR_ULTRAWIDE, 2U, 1U, lsc) == 1);
    uint16_t op = 0U, st = 0xFFFFU;
    uint32_t out_ch = 0U, out_cfg = 0U, c0 = 0U;
    memcpy(&op, lsc + 0x04U, sizeof(op));
    memcpy(&st, lsc + 0x06U, sizeof(st));
    memcpy(&out_ch, lsc + 0x08U, sizeof(out_ch));
    memcpy(&out_cfg, lsc + 0x0CU, sizeof(out_cfg));
    memcpy(&c0, lsc + 0x10U, sizeof(c0));
    assert(op == FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET);
    assert(st == FUXI_H16_CISP_STATUS_OK);
    assert(out_ch == FUXI_H16_CH_REAR_ULTRAWIDE);
    assert(out_cfg == 2U);
    assert(c0 == 0x3F800000U);
    for (size_t i = 0x14U; i < sizeof(lsc); ++i) assert(lsc[i] == 0U);

    /* CISP_CMD 0x010d on absent channel (ch3 FIRC) MUST keep status=OK, zero buf[12..400], numConfigs=0 at +0x60. */
    uint8_t cmd_buf[400];
    memset(cmd_buf, 0xCC, sizeof(cmd_buf));
    const uint32_t ch3 = FUXI_H16_CH_FIRC;
    memcpy(cmd_buf + 8U, &ch3, sizeof(ch3));
    assert(fuxi_h16_fill_ch_info_cmd(ch3, 0U, 0U, NULL, cmd_buf, sizeof(cmd_buf)) == FUXI_H16_CISP_STATUS_OK);
    uint32_t ch_echo = 0U, ncfg = 0xDEADBEEFU;
    memcpy(&ch_echo, cmd_buf + 8U, sizeof(ch_echo));
    memcpy(&ncfg, cmd_buf + 0x60U, sizeof(ncfg));
    assert(ch_echo == ch3);
    assert(ncfg == 0U);
    for (size_t i = 12U; i < sizeof(cmd_buf); ++i) assert(cmd_buf[i] == 0U);

    /* CISP_CMD 0x010d on probed channel writes nvmSize=16 at +0x28 and numConfigs=4 at +0x60. */
    memset(cmd_buf, 0xCC, sizeof(cmd_buf));
    const uint32_t ch0 = FUXI_H16_CH_REAR_WIDE;
    memcpy(cmd_buf + 8U, &ch0, sizeof(ch0));
    assert(fuxi_h16_fill_ch_info_cmd(ch0, 1U, 0x0800U, NULL, cmd_buf, sizeof(cmd_buf)) == FUXI_H16_CISP_STATUS_OK);
    uint16_t sid16 = 0U;
    uint32_t nvm_sz = 0U;
    memcpy(&sid16, cmd_buf + 0x20U, sizeof(sid16));
    memcpy(&nvm_sz, cmd_buf + 0x28U, sizeof(nvm_sz));
    memcpy(&ncfg, cmd_buf + 0x60U, sizeof(ncfg));
    assert(sid16 == 0x0800U);
    assert(nvm_sz == 16U);
    assert(ncfg == QCOM_CAM_MODE_COUNT);
    assert(FUXI_CISP_CMD_PEARL_AUTH_061D == 0x061DU);
}

static void fill_bayer_raw10(uint8_t *raw, uint32_t w, uint32_t h, uint32_t stride,
                             QcomCamBayerFmt fmt, uint16_t r10, uint16_t g10, uint16_t b10)
{
    for (uint32_t y = 0U; y < h; ++y) {
        uint8_t *row = raw + (size_t)y * (size_t)stride;
        for (uint32_t x = 0U; x < w; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; ++i) {
                const uint32_t phase = ((y & 1U) << 1) | ((x + i) & 1U);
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
            qcom_cam_raw10_pack4(row + (size_t)(x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }
}

static void test_strided_nv12_and_bgra_isp(void)
{
    const uint32_t rw = 64U, rh = 48U, rs = 80U;
    const uint32_t dw = 32U, dh = 24U;
    uint8_t *raw = (uint8_t *)calloc(1U, (size_t)rs * (size_t)rh);
    assert(raw != NULL);

    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.use_bt709 = 1U;
    cfg.full_range = 1U;
    fill_bayer_raw10(raw, rw, rh, rs, cfg.bayer_fmt, 420U, 420U, 420U);

    /* Non-contiguous NV12 surface: Y stride 64 (32B padding/row), 16 KiB-aligned UV plane offset, UV stride 96. */
    const uint32_t y_stride  = 64U;
    const uint32_t uv_stride = 96U;
    const size_t   uv_offset = 16384U;
    const size_t   surf_sz   = uv_offset + (size_t)uv_stride * (size_t)(dh / 2U) + 64U;
    uint8_t *surf = (uint8_t *)malloc(surf_sz);
    uint8_t *tight = (uint8_t *)calloc(1U, qcom_cam_nv12_bytes(dw, dh));
    assert(surf != NULL && tight != NULL);
    memset(surf, 0x5AU, surf_sz);

    QcomCamIspMetrics m_tight, m_strided;
    assert(qcom_cam_isp_process_raw10_to_nv12(raw, rw, rh, rs, &cfg, tight, dw, dh, &m_tight) == 0);
    assert(qcom_cam_isp_process_raw10_to_nv12_strided(
               raw, rw, rh, rs, &cfg,
               surf, y_stride,
               surf + uv_offset, uv_stride,
               dw, dh, &m_strided) == 0);
    assert(m_tight.avg_luma10 == m_strided.avg_luma10);
    assert(m_tight.est_cct_k == m_strided.est_cct_k);

    /* Verify every Y and UV pixel matches tight output AND row-padding/gap guard bytes are untouched. */
    for (uint32_t y = 0U; y < dh; ++y) {
        assert(memcmp(surf + (size_t)y * y_stride, tight + (size_t)y * dw, dw) == 0);
        for (uint32_t x = dw; x < y_stride; ++x) {
            assert(surf[(size_t)y * y_stride + x] == 0x5AU);
        }
    }
    for (size_t i = (size_t)dh * y_stride; i < uv_offset; ++i) {
        assert(surf[i] == 0x5AU);
    }
    const uint8_t *tight_uv = tight + (size_t)dw * dh;
    for (uint32_t y = 0U; y < dh / 2U; ++y) {
        assert(memcmp(surf + uv_offset + (size_t)y * uv_stride, tight_uv + (size_t)y * dw, dw) == 0);
        for (uint32_t x = dw; x < uv_stride; ++x) {
            assert(surf[uv_offset + (size_t)y * uv_stride + x] == 0x5AU);
        }
    }
    for (size_t i = uv_offset + (size_t)(dh / 2U) * uv_stride; i < surf_sz; ++i) {
        assert(surf[i] == 0x5AU);
    }

    /* Stride validation rejects undersized Y or UV stride cleanly. */
    assert(qcom_cam_isp_process_raw10_to_nv12_strided(
               raw, rw, rh, rs, &cfg, surf, dw - 2U, surf + uv_offset, uv_stride, dw, dh, NULL) < 0);
    assert(qcom_cam_isp_process_raw10_to_nv12_strided(
               raw, rw, rh, rs, &cfg, surf, y_stride, surf + uv_offset, dw - 2U, dw, dh, NULL) < 0);

    /* Strided BGRA into padded rows (stride = dw*4 + 64) preserves guard bytes and matches tight BGRA. */
    const uint32_t bgra_stride = dw * 4U + 64U;
    const size_t   bgra_surf_sz = (size_t)bgra_stride * dh + 32U;
    uint8_t *bgra_surf  = (uint8_t *)malloc(bgra_surf_sz);
    uint8_t *bgra_tight = (uint8_t *)calloc(1U, qcom_cam_bgra_bytes(dw, dh));
    assert(bgra_surf != NULL && bgra_tight != NULL);
    memset(bgra_surf, 0xA5U, bgra_surf_sz);

    assert(qcom_cam_isp_process_raw10_to_bgra(raw, rw, rh, rs, &cfg, bgra_tight, dw, dh, NULL) == 0);
    assert(qcom_cam_isp_process_raw10_to_bgra_strided(raw, rw, rh, rs, &cfg, bgra_surf, bgra_stride, dw, dh, NULL) == 0);
    for (uint32_t y = 0U; y < dh; ++y) {
        assert(memcmp(bgra_surf + (size_t)y * bgra_stride, bgra_tight + (size_t)y * dw * 4U, dw * 4U) == 0);
        for (uint32_t x = dw * 4U; x < bgra_stride; ++x) {
            assert(bgra_surf[(size_t)y * bgra_stride + x] == 0xA5U);
        }
    }
    for (size_t i = (size_t)dh * bgra_stride; i < bgra_surf_sz; ++i) {
        assert(bgra_surf[i] == 0xA5U);
    }
    assert(qcom_cam_isp_process_raw10_to_bgra_strided(raw, rw, rh, rs, &cfg, bgra_surf, dw * 4U - 4U, dw, dh, NULL) < 0);

    free(bgra_tight);
    free(bgra_surf);
    free(tight);
    free(surf);
    free(raw);
}

int main(void)
{
    test_selector_table();
    test_channel_mapping_and_info();
    test_sensor_configs_and_pools();
    test_platform_isp_ver_rev();
    test_lsc_poly_and_ch_info_010d();
    test_strided_nv12_and_bgra_isp();
    printf("h16_camin_abi_host: ALL PASSED\n");
    return 0;
}
