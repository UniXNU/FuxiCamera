/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_camin_abi_host.c - Host ASan+UBSan tests for V57AP FuxiAppleH16Abi:
 *   - 117-entry selector table & independent 1:1 4-cam stream mapping
 *   - Authentic V57AP Apple sensor IDs (0x0904/0x0914/0x0972/0x0973/0x0903)
 *   - Complete 16-field 0x010d -> SEL 14 consistency & st2.2s interleave
 *   - Full 212 B SensorConfig + 60 B zeroed ExclaveConfig (0x0106)
 *   - SEL 95 8,476 B LSC Calibration NVM from 17x13 EEPROM mesh
 *   - SEL 102 / 0x0142 7x int64_t signed Q7.56 LSC polynomial (unity & radial fit)
 *   - SEL 68/69 MultiCam 0x3400/0x3401 & SphereMode -> OIS mapping
 *   - Authentic 79-slot V57AP META / STILL_META writer & bounds checks
 *   - 64-entry diagnostic ring wrap-around & strided ISP regression
 */
#include "FuxiAppleH16Abi.h"
#include "QcomCamIsp.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint16_t rd16(const uint8_t *p, size_t off)
{
    uint16_t v = 0U;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static int16_t rdi16(const uint8_t *p, size_t off)
{
    int16_t v = 0;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static uint32_t rd32(const uint8_t *p, size_t off)
{
    uint32_t v = 0U;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static int32_t rdi32(const uint8_t *p, size_t off)
{
    int32_t v = 0;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static uint64_t rd64(const uint8_t *p, size_t off)
{
    uint64_t v = 0ULL;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static int64_t rdi64(const uint8_t *p, size_t off)
{
    int64_t v = 0LL;
    memcpy(&v, p + off, sizeof(v));
    return v;
}

static void wr_u16(uint8_t *p, size_t off, uint16_t v)
{
    memcpy(p + off, &v, sizeof(v));
}

static void wr_u32(uint8_t *p, size_t off, uint32_t v)
{
    memcpy(p + off, &v, sizeof(v));
}

static void test_selector_table(void)
{
    assert(fuxi_h16_selector_spec(FUXI_H16_SELECTOR_COUNT) == NULL);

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

    const FuxiH16SelectorSpec *s40 = fuxi_h16_selector_spec(40U);
    assert(s40 != NULL && s40->in_struct_size == 24U);

    const FuxiH16SelectorSpec *s68 = fuxi_h16_selector_spec(68U);
    const FuxiH16SelectorSpec *s69 = fuxi_h16_selector_spec(69U);
    assert(s68 != NULL && s68->in_struct_size == 52U);
    assert(s69 != NULL && s69->in_scalars == 0U && s69->in_struct_size == 0U);

    const FuxiH16SelectorSpec *s83 = fuxi_h16_selector_spec(83U);
    assert(s83 != NULL && s83->out_scalars == 1U);

    const FuxiH16SelectorSpec *s88 = fuxi_h16_selector_spec(88U);
    assert(s88 != NULL && (s88->flags & FUXI_H16_SEL_FLAG_UNSUPPORTED) != 0U);

    const FuxiH16SelectorSpec *s91 = fuxi_h16_selector_spec(91U);
    const FuxiH16SelectorSpec *s92 = fuxi_h16_selector_spec(92U);
    assert(s91 != NULL && s91->out_scalars == 1U);
    assert(s92 != NULL && s92->out_scalars == 1U);

    const FuxiH16SelectorSpec *s95 = fuxi_h16_selector_spec(95U);
    assert(s95 != NULL && s95->in_scalars == 2U && s95->out_struct_size == 8476U);

    const FuxiH16SelectorSpec *s102 = fuxi_h16_selector_spec(102U);
    assert(s102 != NULL && s102->in_scalars == 2U && s102->out_struct_size == 72U);

    const FuxiH16SelectorSpec *s104 = fuxi_h16_selector_spec(104U);
    assert(s104 != NULL && s104->out_scalars == 2U);

    const FuxiH16SelectorSpec *s115 = fuxi_h16_selector_spec(115U);
    assert(s115 != NULL && (s115->flags & FUXI_H16_SEL_FLAG_UNSUPPORTED) != 0U);

    const FuxiH16SelectorSpec *s116 = fuxi_h16_selector_spec(116U);
    assert(s116 != NULL && s116->out_scalars == 1U);

    /* Exact V57AP opcode fixes & geometry/boot opcodes */
    assert(FUXI_CISP_CMD_CH_SCALE_0814 == 0x0814U);
    assert(FUXI_CISP_CMD_CH_BUFFER_LIMIT_0D02 == 0x0D02U);
    assert(FUXI_CISP_CMD_AMBIENT_VIEWING_LEVEL_GET == 0x200BU);
    assert(FUXI_CISP_CMD_MULTICAM_SESSION_CREATE == 0x3400U);
    assert(FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY == 0x3401U);
    assert(FUXI_CISP_CMD_PEARL_AUTH_061D == 0x061DU);
    assert(FUXI_CISP_CMD_GDC_CALIBRATION_GET == 0x7002U);
    assert(FUXI_CISP_CMD_CAMERA_VIEW_MATRIX_GET == 0x7005U);
}

static void test_channel_mapping_ids_and_16_fields(void)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    uint32_t stream = 99U;

    /* Independent 1:1 stream mapping (ZERO rear-channel eviction!) */
    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_WIDE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_MAIN && stream == 0U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_FRONT, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_FRONT && stream == 1U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_ULTRAWIDE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_ULTRA && stream == 2U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_REAR_TELE, &sid, &stream) == 1);
    assert(sid == QCOM_CAM_REAR_TELE && stream == 3U);

    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_FIRC, &sid, &stream) == 0);
    assert(fuxi_h16_channel_to_sensor(FUXI_H16_CH_LIDAR, &sid, &stream) == 0);

    /* Authentic V57AP & Pro Apple sensor IDs and platform default tele flag */
    assert(fuxi_h16_platform_default_tele(FUXI_H16_PLATFORM_V57) == 0U);
    assert(fuxi_h16_platform_default_tele(FUXI_H16_PLATFORM_V57_PRO) == 1U);
    assert(fuxi_h16_platform_default_tele(FUXI_H16_PLATFORM_V57_PM) == 1U);
    assert(fuxi_h16_platform_default_tele(FUXI_H16_PLATFORM_16PRO) == 1U);

    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57, FUXI_H16_CH_REAR_WIDE) == 0x0904U);
    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57, FUXI_H16_CH_FRONT) == 0x0914U);
    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57, FUXI_H16_CH_REAR_ULTRAWIDE) == 0x0972U);
    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57, FUXI_H16_CH_REAR_TELE) == 0x0973U);
    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57_PRO, FUXI_H16_CH_REAR_WIDE) == 0x0903U);
    assert(fuxi_h16_apple_sensor_id(FUXI_H16_PLATFORM_V57_PM, FUXI_H16_CH_REAR_WIDE) == 0x0903U);

    QcomCamEepromCal cal;
    memset(&cal, 0, sizeof(cal));
    cal.present       = 1U;
    cal.vendor_id     = FUXI_VENDOR_ID_SEMCO;
    cal.af_valid      = 1U;
    cal.awb_valid     = 1U;
    cal.ois_cal.valid = 1U;
    cal.af_inf_dac    = 210U;
    cal.af_macro_dac  = 790U;
    cal.awb_rg_q10    = 0x024AU;
    cal.awb_bg_q10    = 0x028BU;

    /* Verify ALL 16 fields match between SEL 14 (156 B) and CISP 0x010d (400 B) including st2.2s interleave! */
    FuxiH16ChannelInfo wide;
    uint8_t cmd010d[400];
    memset(cmd010d, 0xCC, sizeof(cmd010d));
    const uint32_t ch0 = FUXI_H16_CH_REAR_WIDE;
    memcpy(cmd010d + 8U, &ch0, sizeof(ch0));

    assert(fuxi_h16_fill_channel_info(ch0, 1U, 0x0800U, &cal, &wide) == 1);
    assert(fuxi_h16_fill_ch_info_cmd(ch0, 1U, 0x0800U, &cal, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);

    assert(wide.valid == 1U);
    assert(wide.sensor_id == 0x0904U);
    assert(rd16(cmd010d, 0x20U) == wide.sensor_id);
    assert(rd16(cmd010d, 0x14U) == wide.field08);
    assert(rd16(cmd010d, 0x18U) == wide.field0a);
    assert(cmd010d[0x1AU] == wide.field5f && wide.field5f == FUXI_VENDOR_ID_SEMCO);
    assert(rd32(cmd010d, 0x34U) == wide.field60 && wide.field60 != 0U);
    assert(cmd010d[0x1BU] == wide.focus_actuator_id && wide.focus_actuator_id == FUXI_VENDOR_ID_SEMCO);
    assert(wide.field66 != 0U);
    assert(rd32(cmd010d, 0x30U) == 0x5U); /* bit0=has_focus_actuator, bit2=APSMode */
    assert((rd32(cmd010d, 0x30U) & 1U) == wide.has_focus_actuator && wide.has_focus_actuator == 1U);
    assert((uint32_t)cmd010d[0x3CU] == wide.field70);
    assert(rd16(cmd010d, 0xD0U) == wide.field74 && wide.field74 == IMX800_50M_RAW_WIDTH);
    assert(rd32(cmd010d, 0xD4U) == wide.field78 && wide.field78 == IMX800_50M_RAW_HEIGHT);
    assert(rd32(cmd010d, 0x2CU) == wide.field7c && wide.field7c != 0U);
    assert((int32_t)(int8_t)cmd010d[0xFCU] == wide.field80 && wide.field80 == 1);
    assert(rd16(cmd010d, 0x9CU) == wide.field84 && wide.field84 == 10U);
    assert(rd16(cmd010d, 0x118U) == wide.field86 && wide.field86 == 3U);
    assert(cmd010d[0x163U] == wide.field88 && wide.field88 == 1U);
    /* Exact st2.2s interleave: 0x010d +0x168=[fnum,pixel,focal,0] -> SEL 14 +0x8c=[fnum,focal,pixel,0] */
    assert(wide.field8c[0] == FUXI_H16_F32_1_8);   /* 1.8f LensFNumber */
    assert(wide.field8c[1] == FUXI_H16_F32_5_43); /* 5.43f FocalLength_mm */
    assert(wide.field8c[2] == FUXI_H16_F32_1_0);   /* 1.0f PixelSize_um */
    assert(wide.field8c[3] == 0U);
    assert(rd32(cmd010d, 0x168U) == wide.field8c[0]);
    assert(rd32(cmd010d, 0x16CU) == wide.field8c[2]);
    assert(rd32(cmd010d, 0x170U) == wide.field8c[1]);
    assert(rd32(cmd010d, 0x174U) == wide.field8c[3]);
    /* V57 scaler limits, GDC/OpticalCenter, SensorDimensions (+0x132/+0x134), ANST v2.1 (+0x13c),
     * and authentic 0x010d metadata pool IDs & sizes (+0x64/+0x68/+0x74/+0xc4/+0x108/+0x10c/+0x140/+0x144). */
    assert(rd32(cmd010d, 0x64U) == FUXI_H16_MAKE_POOL_ID(ch0, FUXI_H16_POOL_TYPE_META));
    assert(rd32(cmd010d, 0x68U) == FUXI_H16_META_BUF_SIZE && FUXI_H16_META_BUF_SIZE == 0x16000U);
    assert(rd32(cmd010d, 0x74U) == 0xFFFFFFFFU);
    assert(rd32(cmd010d, 0xC4U) == FUXI_H16_MAKE_POOL_ID(ch0, FUXI_H16_POOL_TYPE_STILL_META));
    assert(rd32(cmd010d, 0x100U) == 8448U);
    assert(rd32(cmd010d, 0x108U) == FUXI_H16_MAKE_POOL_ID(ch0, FUXI_H16_POOL_TYPE_PDE_META));
    assert(rd32(cmd010d, 0x10CU) == FUXI_H16_AUX_META_BUF_SIZE && FUXI_H16_AUX_META_BUF_SIZE == 0x4000U);
    assert(rd32(cmd010d, 0x110U) == 2U && rd32(cmd010d, 0x114U) == 2U);
    assert(rd16(cmd010d, 0x11BU) == 0x0001U);
    assert(rd16(cmd010d, 0x132U) == 4224U && rd16(cmd010d, 0x134U) == 3024U);
    assert(cmd010d[0x138U] == 1U);
    assert(rd32(cmd010d, 0x13CU) == FUXI_H16_ANST_VERSION_2_1);
    assert(rd32(cmd010d, 0x140U) == FUXI_H16_MAKE_POOL_ID(ch0, FUXI_H16_POOL_TYPE_AUX_META));
    assert(rd32(cmd010d, 0x144U) == FUXI_H16_AUX_META_BUF_SIZE);
    assert(cmd010d[0x179U] == 0U);
    assert(rd32(cmd010d, 0x28U) == 16U);
    assert(rd32(cmd010d, 0x60U) == 16U && rd32(cmd010d, 0x60U) == fuxi_h16_channel_num_configs(ch0, 1U));
    assert(strncmp(wide.module_sn, "FUXI-CH0-0904-024A", 18U) == 0);
    assert(wide.nvm_prefix[0] == 0x08U && wide.nvm_prefix[1] == 0x00U);

    FuxiH16ChannelInfo front;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_FRONT, 1U, 0x563243U, NULL, &front) == 1);
    assert(front.valid == 1U && front.sensor_id == 0x0914U);
    assert(front.has_focus_actuator == 0U && front.field5f == 1U && front.focus_actuator_id == 1U && front.field80 == -1);
    assert(front.field8c[0] == FUXI_H16_F32_2_0 && front.field8c[1] == FUXI_H16_F32_2_83 &&
           front.field8c[2] == FUXI_H16_F32_0_702 && front.field8c[3] == 0U);
    memset(cmd010d, 0xCC, sizeof(cmd010d));
    assert(fuxi_h16_fill_ch_info_cmd(FUXI_H16_CH_FRONT, 1U, 0x563243U, NULL, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);
    assert(cmd010d[0x1AU] == 1U && cmd010d[0x1BU] == 1U && rd32(cmd010d, 0x30U) == 0U);
    assert(rd32(cmd010d, 0x60U) == 13U);
    assert(rd32(cmd010d, 0x100U) == 4896U && rd32(cmd010d, 0x110U) == 2U && rd32(cmd010d, 0x114U) == 2U);
    assert(rd16(cmd010d, 0x11BU) == 0x0001U && cmd010d[0x138U] == 1U && cmd010d[0x179U] == 0U);
    assert(rd16(cmd010d, 0x132U) == 4896U && rd16(cmd010d, 0x134U) == 4896U);
    assert(rd32(cmd010d, 0x13CU) == FUXI_H16_ANST_VERSION_2_1);
    assert(rd32(cmd010d, 0x168U) == FUXI_H16_F32_2_0 && rd32(cmd010d, 0x16CU) == FUXI_H16_F32_0_702 &&
           rd32(cmd010d, 0x170U) == FUXI_H16_F32_2_83 && rd32(cmd010d, 0x174U) == 0U);

    FuxiH16ChannelInfo ultra;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_REAR_ULTRAWIDE, 1U, 0x560D42U, NULL, &ultra) == 1);
    assert(ultra.valid == 1U && ultra.sensor_id == 0x0972U);
    assert(ultra.has_focus_actuator == 0U && ultra.field5f == 1U && ultra.focus_actuator_id == 1U);
    assert(ultra.field8c[0] == FUXI_H16_F32_2_2 && ultra.field8c[1] == FUXI_H16_F32_1_906 &&
           ultra.field8c[2] == FUXI_H16_F32_1_12 && ultra.field8c[3] == 0U);
    memset(cmd010d, 0xCC, sizeof(cmd010d));
    assert(fuxi_h16_fill_ch_info_cmd(FUXI_H16_CH_REAR_ULTRAWIDE, 1U, 0x560D42U, NULL, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);
    assert(cmd010d[0x1AU] == 1U && cmd010d[0x1BU] == 1U && rd32(cmd010d, 0x30U) == 0U);
    assert(rd32(cmd010d, 0x60U) == 18U);
    assert(rd32(cmd010d, 0x100U) == 8448U && rd32(cmd010d, 0x110U) == 2U && rd32(cmd010d, 0x114U) == 2U);
    assert(rd16(cmd010d, 0x11BU) == 0x0001U && cmd010d[0x138U] == 1U && cmd010d[0x179U] == 0U);
    assert(rd16(cmd010d, 0x132U) == 4224U && rd16(cmd010d, 0x134U) == 3024U);
    assert(rd32(cmd010d, 0x168U) == FUXI_H16_F32_2_2 && rd32(cmd010d, 0x16CU) == FUXI_H16_F32_1_12 &&
           rd32(cmd010d, 0x170U) == FUXI_H16_F32_1_906 && rd32(cmd010d, 0x174U) == 0U);

    FuxiH16ChannelInfo tele;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_REAR_TELE, 1U, 0x30B1U, NULL, &tele) == 1);
    assert(tele.valid == 1U && tele.sensor_id == 0x0973U && tele.has_focus_actuator == 1U && tele.focus_actuator_id == 1U);
    assert(tele.field8c[0] == FUXI_H16_F32_2_0 && tele.field8c[1] == FUXI_H16_F32_7_06 &&
           tele.field8c[2] == FUXI_H16_F32_1_0 && tele.field8c[3] == 0U);
    memset(cmd010d, 0xCC, sizeof(cmd010d));
    assert(fuxi_h16_fill_ch_info_cmd(FUXI_H16_CH_REAR_TELE, 1U, 0x30B1U, NULL, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);
    assert(rd32(cmd010d, 0x30U) == 0x5U && rd32(cmd010d, 0x60U) == 6U);
    assert(rd32(cmd010d, 0x100U) == S5K3K1_4X3_RAW_WIDTH && rd32(cmd010d, 0x110U) == 2U && rd32(cmd010d, 0x114U) == 2U);
    assert(rd16(cmd010d, 0x11BU) == 0x0001U && cmd010d[0x138U] == 1U && cmd010d[0x179U] == 0U);
    assert(rd16(cmd010d, 0x132U) == S5K3K1_4X3_RAW_WIDTH && rd16(cmd010d, 0x134U) == S5K3K1_4X3_RAW_HEIGHT);

    /* Absent channel ch3 (FIRC): SEL 14 returns 0, 0x010d keeps STATUS_OK + numConfigs=0 */
    FuxiH16ChannelInfo absent;
    assert(fuxi_h16_fill_channel_info(FUXI_H16_CH_FIRC, 1U, 0x1234U, NULL, &absent) == 0);
    assert(absent.valid == 0U);
    memset(cmd010d, 0xCC, sizeof(cmd010d));
    const uint32_t ch3 = FUXI_H16_CH_FIRC;
    memcpy(cmd010d + 8U, &ch3, sizeof(ch3));
    assert(fuxi_h16_fill_ch_info_cmd(ch3, 0U, 0U, NULL, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);
    assert(rd32(cmd010d, 0x60U) == 0U);
    for (size_t i = 12U; i < sizeof(cmd010d); ++i) assert(cmd010d[i] == 0U);
}

typedef struct ExpectedV57Cfg {
    uint16_t w, h, full_w, full_h, max_fps;
    uint8_t  bin_enum, sifr_en, sifr_bin, quadra;
    QcomCamModeId mode;
} ExpectedV57Cfg;

static void assert_v57_channel_table(uint32_t ch, QcomCamSensorId sid,
                                     const ExpectedV57Cfg *exp, uint32_t count)
{
    assert(fuxi_h16_channel_num_configs(ch, 1U) == count);
    for (uint32_t cfg = 0U; cfg < count; ++cfg) {
        QcomCamModeId mapped = QCOM_CAM_MODE_COUNT;
        assert(fuxi_h16_config_to_mode(ch, cfg, &mapped) == 1);
        assert(mapped == exp[cfg].mode);
        assert(qcom_cam_sensor_mode_desc(sid, mapped) != NULL);

        uint8_t cmd0106[288];
        memset(cmd0106, 0xAA, sizeof(cmd0106));
        assert(fuxi_h16_fill_sensor_config_cmd(ch, cfg, 1U, cmd0106, sizeof(cmd0106)) == FUXI_H16_CISP_STATUS_OK);
        const uint8_t *sc = cmd0106 + 0x10U;

        assert(rd16(sc, 0x00U) == exp[cfg].w);
        assert(rd16(sc, 0x02U) == exp[cfg].h);
        assert(rd16(sc, 0x04U) == exp[cfg].full_w && exp[cfg].full_w != 0U);
        assert(rd16(sc, 0x06U) == exp[cfg].full_h && exp[cfg].full_h != 0U);
        assert(rd16(sc, 0x08U) == exp[cfg].bin_enum);
        assert(rd16(sc, 0x0AU) == exp[cfg].bin_enum);
        assert(rd32(sc, 0x0CU) == ((uint32_t)exp[cfg].max_fps << 8));
        assert(rd32(sc, 0x10U) == (1U << 8)); /* VideoMinFrameRate Q24.8 */
        /* Authentic 0x0106 stream poolIDs (ZERO line_length_pclk / frame_length_lines clobber!) */
        assert(rd32(sc, 0x14U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_PRIMARY));
        assert(rd32(sc, 0x18U) == 0U);
        assert(rd32(sc, 0x3CU) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_RAW));
        assert(rd32(sc, 0x40U) == ((1U << count) - 1U)); /* NondisruptiveSwitchingConfigMask */
        assert(rd32(sc, 0x48U) == FUXI_H16_RAW_BIT_DEPTH_10); /* enum 1 = 10-bit */
        assert(rd32(sc, 0x54U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_INTERMEDIATE));
        assert(rd32(sc, 0x58U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_STILL));
        assert(sc[0x5CU] == 0U); /* SensorHDRMode == 0 */
        assert(rd32(sc, 0x60U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_SECONDARY));
        assert(rd32(sc, 0x64U) > rd32(sc, 0x68U) && rd32(sc, 0x68U) >= 10U);
        assert(rd32(sc, 0x6CU) == FUXI_H16_ISO_BASE_DEFAULT); /* plain integer 50U */
        assert(rd16(sc, 0x70U) >= 256U);
        assert(rd32(sc, 0x78U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_STILL_YCC));
        assert(sc[0x7CU] == 0U); /* no 2x horizontal width doubling */
        assert(rd32(sc, 0x88U) == exp[cfg].w);
        assert(rd32(sc, 0x8CU) == exp[cfg].h);
        assert(rd16(sc, 0x90U) == exp[cfg].sifr_en);
        assert(rd16(sc, 0x92U) == exp[cfg].sifr_bin);
        assert(rd32(sc, 0xA0U) == FUXI_H16_MAKE_POOL_ID(ch, FUXI_H16_POOL_TYPE_SIFR_AUX));
        assert(sc[0xA4U] == exp[cfg].quadra);
        assert(rd32(sc, 0xD0U) == 0U);

        /* 60 B ExclaveConfig (+0xe4..+0x11f) MUST be all zero when SEL 91 == 0! */
        for (size_t k = 0xE4U; k < sizeof(cmd0106); ++k) {
            assert(cmd0106[k] == 0U);
        }

        /* SEL 102 LSC poly also succeeds for every virtual V57 config index! */
        uint8_t poly[72];
        assert(fuxi_h16_fill_lsc_poly(ch, cfg, 1U, poly) == 1);
    }
    FuxiH16SensorConfig dummy;
    assert(fuxi_h16_fill_sensor_config(ch, count, &dummy) == 0);
    uint8_t poly[72];
    assert(fuxi_h16_fill_lsc_poly(ch, count, 1U, poly) == 0);
}

static void test_sensor_configs_288b_and_pools(void)
{
    /* Exact §4.1 ch0 BackWide (0x0904, 16 configs) */
    static const ExpectedV57Cfg kExpWide[16] = {
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 8448U, 6048U, 8448U, 6048U,  30U, 0U, 0U, 0U, 2U, QCOM_CAM_MODE_STILL_FULL_RES },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_4_3_BIN_30 },
        { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_4_3_BIN_30 },
        { 2112U, 1192U, 4224U, 2384U, 240U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_1080P_240 },
        { 2112U, 1192U, 4224U, 2384U, 120U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_1080P_120 },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_30 },
        { 4224U, 2376U, 4224U, 2376U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_4K_30 },
        { 4224U, 2376U, 4224U, 2376U, 120U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_1080P_120 },
        { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 2U, 0U, QCOM_CAM_MODE_VIDEO_4_3_BIN_30 },
        { 2112U, 1188U, 4224U, 2376U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
    };
    assert_v57_channel_table(FUXI_H16_CH_REAR_WIDE, QCOM_CAM_REAR_MAIN, kExpWide, 16U);

    /* Exact §4.2 ch4 BackSuperWide (0x0972, 18 configs) */
    static const ExpectedV57Cfg kExpUltra[18] = {
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 8448U, 6048U, 8448U, 6048U,  30U, 0U, 0U, 0U, 2U, QCOM_CAM_MODE_STILL_FULL_RES },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_4_3_BIN_30 },
        { 2112U, 1188U, 4224U, 2376U, 240U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 4224U, 2376U, 4224U, 2376U, 120U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 2640U, 4224U, 2640U,  30U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_VIDEO_16_9_30 },
        { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 2112U, 1512U, 4224U, 3024U,  60U, 1U, 1U, 2U, 0U, QCOM_CAM_MODE_VIDEO_4_3_BIN_30 },
        { 4224U, 3024U, 4224U, 3024U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_4K_30 },
        { 4224U, 2640U, 4224U, 2640U,  60U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_30 },
        { 4224U, 2640U, 4224U, 2640U,  30U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_16_9_30 },
        { 4224U, 3024U, 4224U, 3024U,  30U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 2112U, 1188U, 4224U, 2376U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
    };
    assert_v57_channel_table(FUXI_H16_CH_REAR_ULTRAWIDE, QCOM_CAM_REAR_ULTRA, kExpUltra, 18U);

    /* Exact §4.3 ch2 FrontSuperWide (0x0914, 13 configs) */
    static const ExpectedV57Cfg kExpFront[13] = {
        { 4896U, 4896U, 4896U, 4896U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4896U, 4896U, 4896U, 4896U,  30U, 0U, 1U, 1U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 4896U, 4896U, 4896U, 4896U,  30U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 2448U, 2448U, 4896U, 4896U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 3680U, 4896U, 3680U, 4896U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 3680U, 4896U, 3680U, 4896U,  30U, 0U, 1U, 2U, 0U, QCOM_CAM_MODE_STILL_4_3_30 },
        { 3072U, 4896U, 3072U, 4896U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 1392U, 2448U, 2784U, 4896U, 120U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_720P_120 },
        { 1392U, 2448U, 2784U, 4896U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 1840U, 2448U, 3680U, 4896U,  60U, 1U, 1U, 1U, 0U, QCOM_CAM_MODE_VIDEO_16_9_60 },
        { 2400U, 4224U, 2400U, 4224U,  60U, 0U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_4K_30 },
        { 2448U, 2448U, 4896U, 4896U,  30U, 1U, 1U, 4U, 0U, QCOM_CAM_MODE_VIDEO_16_9_30 },
        { 2448U, 1392U, 4896U, 2784U, 120U, 1U, 0U, 0U, 0U, QCOM_CAM_MODE_VIDEO_720P_120 },
    };
    assert_v57_channel_table(FUXI_H16_CH_FRONT, QCOM_CAM_FRONT, kExpFront, 13U);

    /* ch1 Rear Tele (0x0973, 6 configs, plain integer ISOBase = 100U, log2 bin = 0) */
    assert(fuxi_h16_channel_num_configs(FUXI_H16_CH_REAR_TELE, 1U) == 6U);
    for (uint32_t cfg = 0U; cfg < 6U; ++cfg) {
        uint8_t cmd0106[288];
        memset(cmd0106, 0xAA, sizeof(cmd0106));
        assert(fuxi_h16_fill_sensor_config_cmd(FUXI_H16_CH_REAR_TELE, cfg, 1U, cmd0106, sizeof(cmd0106)) == FUXI_H16_CISP_STATUS_OK);
        const uint8_t *sc = cmd0106 + 0x10U;
        assert(rd16(sc, 0x08U) == FUXI_H16_BIN_1X && rd16(sc, 0x0AU) == FUXI_H16_BIN_1X);
        assert(rd32(sc, 0x10U) == (1U << 8));
        assert(rd32(sc, 0x40U) == ((1U << 6) - 1U)); /* NondisruptiveSwitchingConfigMask (6 configs) */
        assert(rd32(sc, 0x48U) == FUXI_H16_RAW_BIT_DEPTH_10);
        assert(rd32(sc, 0x6CU) == FUXI_H16_ISO_BASE_TELE);
        assert(sc[0xA4U] == 0U);
        for (size_t k = 0xE4U; k < sizeof(cmd0106); ++k) assert(cmd0106[k] == 0U);
    }
    FuxiH16SensorConfig tele_oob;
    assert(fuxi_h16_fill_sensor_config(FUXI_H16_CH_REAR_TELE, 6U, &tele_oob) == 0);

    /* Verify ALL 11 poolIDs across 0x0106 (7 stream pools) + 0x010d (4 meta pools) are strictly unique
     * per channel and strictly disjoint across all active channels (ZERO AddPool collisions!). */
    {
        const uint32_t active_chs[4] = {
            FUXI_H16_CH_REAR_WIDE, FUXI_H16_CH_REAR_TELE, FUXI_H16_CH_FRONT, FUXI_H16_CH_REAR_ULTRAWIDE
        };
        uint32_t all_ids[4 * 11];
        uint32_t all_cnt = 0U;
        for (uint32_t c = 0U; c < 4U; ++c) {
            const uint32_t ch = active_chs[c];
            uint8_t cmd010d[400];
            uint8_t cmd0106[288];
            memset(cmd010d, 0, sizeof(cmd010d));
            memset(cmd0106, 0, sizeof(cmd0106));
            assert(fuxi_h16_fill_ch_info_cmd(ch, 1U, 0x0800U, NULL, cmd010d, sizeof(cmd010d)) == FUXI_H16_CISP_STATUS_OK);
            assert(fuxi_h16_fill_sensor_config_cmd(ch, 0U, 1U, cmd0106, sizeof(cmd0106)) == FUXI_H16_CISP_STATUS_OK);
            const uint8_t *sc = cmd0106 + 0x10U;
            assert(rd32(cmd010d, 0x68U) == 0x16000U);
            assert(rd32(cmd010d, 0x74U) == 0xFFFFFFFFU);
            assert(rd32(cmd010d, 0x10CU) == 0x4000U && rd32(cmd010d, 0x144U) == 0x4000U);
            const uint32_t ch_ids[11] = {
                rd32(cmd010d, 0x64U),  /* 0x00 META */
                rd32(sc, 0x14U),       /* 0x01 PrimaryScaler */
                rd32(sc, 0x3CU),       /* 0x03 RAW */
                rd32(sc, 0x54U),       /* 0x06 IntermediateTap */
                rd32(sc, 0x58U),       /* 0x07 StillImage */
                rd32(cmd010d, 0xC4U),  /* 0x08 StillMeta */
                rd32(sc, 0x60U),       /* 0x09 SecondaryScaler */
                rd32(sc, 0x78U),       /* 0x13 StillYCC */
                rd32(cmd010d, 0x108U), /* 0x19 PDE_META */
                rd32(sc, 0xA0U),       /* 0x1d SIFR/Aux */
                rd32(cmd010d, 0x140U), /* 0x26 Aux Meta */
            };
            for (uint32_t k = 0U; k < 11U; ++k) {
                assert(FUXI_H16_POOL_CH(ch_ids[k]) == ch);
                all_ids[all_cnt++] = ch_ids[k];
            }
        }
        assert(all_cnt == 44U);
        for (uint32_t i = 0U; i < all_cnt; ++i) {
            for (uint32_t j = i + 1U; j < all_cnt; ++j) {
                assert(all_ids[i] != all_ids[j]);
            }
        }
    }

    FuxiH16PoolEntry pools[32];
    const uint32_t n = fuxi_h16_build_pool_reply(FUXI_H16_CH_REAR_WIDE, pools, 32U);
    assert(n == 24U);
    assert(pools[0].pool_type == FUXI_H16_POOL_TYPE_META);
    assert(pools[1].pool_type == FUXI_H16_POOL_TYPE_PRIMARY);
    assert(pools[2].pool_type == FUXI_H16_POOL_TYPE_FD);
    assert(pools[3].pool_type == FUXI_H16_POOL_TYPE_RAW);
    assert(pools[4].pool_type == FUXI_H16_POOL_TYPE_INTERMEDIATE);
    assert(pools[5].pool_type == FUXI_H16_POOL_TYPE_STILL);
    assert(pools[6].pool_type == FUXI_H16_POOL_TYPE_STILL_META);
    assert(pools[7].pool_type == FUXI_H16_POOL_TYPE_SECONDARY);
    assert(pools[8].pool_type == FUXI_H16_POOL_TYPE_STILL_YCC);
    assert(pools[9].pool_type == FUXI_H16_POOL_TYPE_PDE_META);
    assert(FUXI_H16_POOL_CH(pools[0].pool_id) == FUXI_H16_CH_REAR_WIDE);
    assert(FUXI_H16_POOL_TYPE(pools[0].pool_id) == FUXI_H16_POOL_TYPE_META);
    assert(FUXI_H16_POOL_TYPE(pools[5].pool_id) == FUXI_H16_POOL_TYPE_STILL);
    assert(FUXI_H16_POOL_TYPE(pools[6].pool_id) == FUXI_H16_POOL_TYPE_STILL_META);
    assert(FUXI_H16_POOL_TYPE(pools[7].pool_id) == FUXI_H16_POOL_TYPE_SECONDARY);
    /* Verify META / STILL_META 0x0116 geometry matches 0x010d +0x68 = 0x16000 B (5633x8, stride=11328). */
    assert(rd16((const uint8_t *)&pools[0], 0x04U) == 8U);
    assert(rd16((const uint8_t *)&pools[0], 0x06U) == 5633U);
    assert(rd32((const uint8_t *)&pools[0], 0x08U) == 11328U);
    assert(rd32((const uint8_t *)&pools[0], 0x08U) * 8U >= FUXI_H16_META_BUF_SIZE);
    /* Verify every V57AP pool type has non-zero geometry and unique pool_id per channel. */
    int saw_deghost_a = 0, saw_deghost_b = 0, saw_ltm = 0, saw_wseg = 0, saw_21 = 0, saw_aux_meta = 0;
    for (uint32_t i = 0U; i < n; ++i) {
        const uint8_t *e = (const uint8_t *)&pools[i];
        const uint16_t h = (uint16_t)((uint16_t)e[0x04] | ((uint16_t)e[0x05] << 8));
        const uint16_t w = (uint16_t)((uint16_t)e[0x06] | ((uint16_t)e[0x07] << 8));
        const uint32_t f18 = (uint32_t)e[0x18] | ((uint32_t)e[0x19] << 8) |
                             ((uint32_t)e[0x1a] << 16) | ((uint32_t)e[0x1b] << 24);
        assert(w > 0U && h > 0U);
        assert(FUXI_H16_POOL_CH(pools[i].pool_id) == FUXI_H16_CH_REAR_WIDE);
        assert(FUXI_H16_POOL_TYPE(pools[i].pool_id) == pools[i].pool_type);
        for (uint32_t j = i + 1U; j < n; ++j) {
            assert(pools[i].pool_id != pools[j].pool_id);
        }
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_DEGHOST_A) saw_deghost_a = 1;
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_DEGHOST_B) saw_deghost_b = 1;
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_PREPOST_LTM_THUMB) saw_ltm = 1;
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_WSEG_THUMB) saw_wseg = 1;
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_AUX_META) saw_aux_meta = 1;
        if (pools[i].pool_type == FUXI_H16_POOL_TYPE_21) {
            assert(f18 == 0x23U);
            saw_21 = 1;
        }
    }
    assert(saw_deghost_a && saw_deghost_b && saw_ltm && saw_wseg && saw_21 && saw_aux_meta);
    FuxiH16PoolEntry pools_ch2[32];
    const uint32_t n2 = fuxi_h16_build_pool_reply(FUXI_H16_CH_REAR_ULTRAWIDE, pools_ch2, 32U);
    assert(n2 == 24U);
    assert(FUXI_H16_POOL_CH(pools_ch2[23].pool_id) == FUXI_H16_CH_REAR_ULTRAWIDE);
    assert(pools_ch2[23].pool_id != pools[23].pool_id);
    assert(fuxi_h16_build_pool_reply(FUXI_H16_CH_REAR_WIDE, pools, 4U) == 4U);
}

static void test_cal_nvm_sel95_and_lsc_poly_q56(void)
{
    /* Synthesize realistic 17x13 radial vignetting LSC table: g(r^2) = 1.0 + 0.5*r^2 + 0.25*r^4 */
    QcomCamLscTable lsc;
    memset(&lsc, 0, sizeof(lsc));
    lsc.valid = 1U;
    for (uint32_t y = 0U; y < FUXI_EEPROM_LSC_H; ++y) {
        const int32_t dy = (int32_t)y - 6;
        const uint32_t dy2 = ((uint32_t)(dy * dy) * 1024U) / 36U;
        for (uint32_t x = 0U; x < FUXI_EEPROM_LSC_W; ++x) {
            const int32_t dx = (int32_t)x - 8;
            const uint32_t dx2 = ((uint32_t)(dx * dx) * 1024U) / 64U;
            const uint32_t r2  = (dx2 + dy2) >> 1;
            const uint32_t r4  = (r2 * r2) >> 10;
            const uint16_t g   = (uint16_t)(1024U + (r2 >> 1) + (r4 >> 2));
            const uint32_t idx = y * FUXI_EEPROM_LSC_W + x;
            for (uint32_t c = 0U; c < 4U; ++c) {
                lsc.gain_q10[c][idx] = g;
            }
        }
    }

    /* SEL 95 type=1: 8,476 B LSC Calibration NVM */
    FuxiH16CalNvmLsc *nvm = (FuxiH16CalNvmLsc *)calloc(1U, sizeof(*nvm));
    assert(nvm != NULL);
    assert(fuxi_h16_fill_cal_nvm_lsc(FUXI_H16_CH_REAR_WIDE, 1U, &lsc, nvm) == 1);
    assert(nvm->num_x == 17U && nvm->num_y == 13U);
    assert(nvm->x_nodes[0] == 0U && nvm->x_nodes[16] == (IMX800_50M_RAW_WIDTH - 1U));
    assert(nvm->y_nodes[0] == 0U && nvm->y_nodes[12] == (IMX800_50M_RAW_HEIGHT - 1U));
    assert(nvm->data_len == 1768U && nvm->bit_depth == 10U && nvm->valid == 1U);
    assert(rd16(nvm->lsc_table, 0U) == lsc.gain_q10[0][0]);
    assert(fuxi_h16_fill_cal_nvm_lsc(FUXI_H16_CH_FIRC, 1U, &lsc, nvm) == 0);
    assert(nvm->valid == 0U);
    free(nvm);

    /* SEL 102 / 0x0142: 72 B -> 7 x int64_t signed Q7.56! */
    uint8_t poly[72];
    memset(poly, 0xA5, sizeof(poly));
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_REAR_ULTRAWIDE, 2U, 1U, poly) == 1);
    assert(rd16(poly, 0x04U) == FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET);
    assert(rd16(poly, 0x06U) == FUXI_H16_CISP_STATUS_OK);
    assert(rd32(poly, 0x08U) == FUXI_H16_CH_REAR_ULTRAWIDE);
    assert(rd32(poly, 0x0CU) == 2U);
    assert(rdi64(poly, 0x10U) == FUXI_H16_LSC_Q56_ONE);
    for (uint32_t i = 1U; i < 7U; ++i) {
        assert(rdi64(poly, 0x10U + (size_t)i * 8U) == 0LL);
    }

    /* Radial fit from factory 17x13 EEPROM LSC mesh -> non-zero c1, c2 in signed Q7.56 */
    assert(fuxi_h16_fill_lsc_poly_from_lsc(FUXI_H16_CH_REAR_WIDE, 0U, 1U, &lsc, poly) == 1);
    const int64_t c0 = rdi64(poly, 0x10U);
    const int64_t c1 = rdi64(poly, 0x18U);
    const int64_t c2 = rdi64(poly, 0x20U);
    assert(c0 == FUXI_H16_LSC_Q56_ONE);
    assert(c1 > 0LL && c2 > 0LL);
    assert(rdi64(poly, 0x28U) == 0LL && rdi64(poly, 0x40U) == 0LL);

    /* Absent/unprobed channel zeroes all 72 bytes and returns 0 */
    memset(poly, 0xA5, sizeof(poly));
    assert(fuxi_h16_fill_lsc_poly(FUXI_H16_CH_FIRC, 0U, 1U, poly) == 0);
    for (size_t i = 0U; i < sizeof(poly); ++i) assert(poly[i] == 0U);
}

static void test_multicam_and_sphere_mapping(void)
{
    FuxiH16MultiCamSessionIn in;
    memset(&in, 0, sizeof(in));
    in.num_groups = 2U;
    in.groups[0].ch_mask = (1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
    in.groups[0].field2  = 1U;
    in.groups[0].field4  = 0x1234U;
    in.groups[1].ch_mask = (1U << FUXI_H16_CH_FRONT);

    FuxiH16CispMultiCamCreate out;
    assert(fuxi_h16_build_multicam_create(&in, &out) == 1);
    assert(out.hdr.opcode == 0x3400U);
    assert(out.union_mask == 0x15U && out.total_channels == 3U);
    assert(out.num_groups == 2U);
    assert(out.groups[0].popcount == 2U && out.groups[0].mask == 0x11U && out.groups[0].field4 == 0x1234U);
    assert(out.groups[1].popcount == 1U && out.groups[1].mask == 0x04U);

    in.num_groups = 4U;
    assert(fuxi_h16_build_multicam_create(&in, &out) == 0);

    /* Exact V57AP 0x0743 SphereMode -> QcomCamOisMode mapping */
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_INACTIVE) == QCOM_CAM_OIS_MODE_OFF);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_OFF) == QCOM_CAM_OIS_MODE_OFF);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_ACTIVE) == QCOM_CAM_OIS_MODE_STILL);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_STILL_PREVIEW) == QCOM_CAM_OIS_MODE_STILL);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_LOCK) == QCOM_CAM_OIS_MODE_CENTER);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_CENTER_LOCK) == QCOM_CAM_OIS_MODE_CENTER);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_CENTER_SAG_LOCK) == QCOM_CAM_OIS_MODE_CENTER);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_VIDEO) == QCOM_CAM_OIS_MODE_MOVIE);
    assert(fuxi_h16_sphere_mode_to_ois(FUXI_H16_SPHERE_VIDEO_HIGH_RANGE) == QCOM_CAM_OIS_MODE_MOVIE);
}

static void test_79_slot_meta_and_diag_ring(void)
{
    FuxiH16MetaSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.channel           = FUXI_H16_CH_REAR_WIDE;
    snap.apple_sensor_id   = FUXI_H16_APPLE_SID_V57_WIDE;
    snap.is_still          = 1U;
    snap.capture_path      = (uint8_t)FUXI_H16_PATH_STILL;
    snap.bayer_phase       = 3U;
    snap.has_vcm           = 1U;
    snap.has_ois           = 1U;
    snap.flash_available   = 1U;
    snap.flash_fired       = 1U;
    snap.lsc_from_eeprom   = 1U;
    snap.pdaf_active       = 1U;
    snap.raw_width         = IMX800_4X3_RAW_WIDTH;
    snap.raw_height        = IMX800_4X3_RAW_HEIGHT;
    snap.raw_stride        = IMX800_4X3_RAW_STRIDE;
    snap.full_width        = IMX800_50M_RAW_WIDTH;
    snap.full_height       = IMX800_50M_RAW_HEIGHT;
    snap.out_width         = 4096U;
    snap.out_height        = 3072U;
    snap.zoom_q8           = 512U;
    snap.strobe_current_ma = 800U;
    snap.strobe_cct_k      = 4800U;
    snap.frame_seq         = 42U;
    snap.fps_q8            = 30U << 8;
    snap.sphere_mode       = FUXI_H16_SPHERE_ACTIVE;
    snap.sphere_status     = 1U;
    snap.capture_ts        = 0x1122334455667788ULL;
    snap.phys_sensor       = QCOM_CAM_REAR_MAIN;

    snap.t3a.shutter_ns      = 16667000ULL;
    snap.t3a.again_q8        = 512U;
    snap.t3a.sensor_dgain_q8 = 256U;
    snap.t3a.isp_dgain_q8    = 320U;
    snap.t3a.lux             = 500U;
    snap.t3a.ae_bias_q8      = 128;
    snap.t3a.ae_locked       = 1U;
    snap.t3a.ae_settled      = 1U;
    snap.t3a.cct_kelvin      = 5100U;
    snap.t3a.wb_gains_q12[0] = 6144U;
    snap.t3a.wb_gains_q12[1] = 4096U;
    snap.t3a.wb_gains_q12[2] = 5120U;
    snap.t3a.rg_gain_q14     = 24576U;
    snap.t3a.bg_gain_q14     = 20480U;
    snap.t3a.ccm_q12[0]      = 4600; snap.t3a.ccm_q12[1] = -400; snap.t3a.ccm_q12[2] = -104;
    snap.t3a.ccm_q12[3]      = -200; snap.t3a.ccm_q12[4] = 4496; snap.t3a.ccm_q12[5] = -200;
    snap.t3a.ccm_q12[6]      =  100; snap.t3a.ccm_q12[7] = -500; snap.t3a.ccm_q12[8] = 4496;
    snap.t3a.awb_locked      = 1U;

    snap.af.phase                 = QCOM_CAM_AF_LOCKED;
    snap.af.macro_dac             = 1023U;
    snap.af.cur_dac               = 420U;
    snap.af.best_dac              = 420U;
    snap.af.best_score            = 987654ULL;
    snap.af.last_pdaf.valid       = 1U;
    snap.af.last_pdaf.delta_dac   = -12;
    snap.af.last_pdaf.conf_q10    = 640U;

    snap.hall.count = 3U;
    for (uint32_t i = 0U; i < 3U; ++i) {
        snap.hall.samples[i].timestamp_ns = 1000000ULL + (uint64_t)i * FUXI_OIS_SAMPLE_PERIOD_NS;
        snap.hall.samples[i].hall_x       = (int16_t)(100 + (int)i * 50);
        snap.hall.samples[i].hall_y       = (int16_t)(-200 - (int)i * 25);
    }

    const size_t full_sz = 128U * 1024U;
    uint8_t *buf = (uint8_t *)malloc(full_sz);
    assert(buf != NULL);
    const size_t used = fuxi_h16_write_meta_buffer(buf, full_sz, &snap);
    assert(used > 0x14000U && used <= full_sz);

    /* Base header */
    assert(rd32(buf, 0x00U) == 1U);
    assert(rd64(buf, 0x04U) == 0x1122334455667788ULL);
    assert(rd32(buf, 0x0CU) == 42U);
    assert(rd32(buf, 0x10U) == 79U);

    const uint32_t off0  = rd32(buf, 0x14U + 0U * 4U);
    const uint32_t off1  = rd32(buf, 0x14U + 1U * 4U);
    const uint32_t off2  = rd32(buf, 0x14U + 2U * 4U);
    const uint32_t off3  = rd32(buf, 0x14U + 3U * 4U);
    const uint32_t off4  = rd32(buf, 0x14U + 4U * 4U);
    const uint32_t off13 = rd32(buf, 0x14U + 13U * 4U);
    const uint32_t off21 = rd32(buf, 0x14U + 21U * 4U);
    assert(off0 && off1 && off2 && off3 && off4 && off13 && off21);

    /* Slot 0: Shared Input */
    const uint8_t *s0 = buf + off0;
    assert(rd32(s0, 0x0000U) == 0x0904U);
    assert(s0[0x002AU] == 1U); /* flashCapture */
    assert(s0[0x002BU] == (uint8_t)FUXI_H16_PATH_STILL);
    assert(rd16(s0, 0x017EU) == 800U); /* strobeCurrentMain */
    assert(rd16(s0, 0x0180U) == 4800U); /* strobeCCTEstimate */
    assert(rd32(s0, 0x01ACU) == FUXI_H16_SPHERE_ACTIVE);
    assert(rdi32(s0, 0x0204U) == 420); /* apsPosition */

    /* Slot 1: Shared Output (non-overlapping 0x1320 B; bHistEnabled=0 prevents CMCapture GChannel NULL crash) */
    const uint8_t *s1 = buf + off1;
    assert(off1 - off0 >= FUXI_H16_META_SZ_INPUT);
    assert(off2 - off1 >= FUXI_H16_META_SZ_OUTPUT);
    assert(rd16(s1, FUXI_H16_META_OUT_OFF_WIDTH) == 4096U);
    assert(rd16(s1, FUXI_H16_META_OUT_OFF_HEIGHT) == 3072U);
    assert(s1[FUXI_H16_META_OUT_OFF_HIST_EN] == 0U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_LUX_U32) == 500U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_55_FB + 8U) == 4096U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_55_FB + 12U) == 3072U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_EE + 8U) == 4096U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_EE + 12U) == 3072U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_55_PRI + 8U) == 4096U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_55_PRI + 12U) == 3072U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_F9 + 8U) == 4096U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_F9 + 12U) == 3072U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_FA + 8U) == 4096U);
    assert(rd32(s1, FUXI_H16_META_OUT_OFF_RECT_FB + 8U) == 4096U);

    /* Slot 2: Shared AE (including ispDGain at +0x1484!) */
    const uint8_t *s2 = buf + off2;
    assert(rd32(s2, 0x0000U) == 16667U);
    assert(rd16(s2, 0x0004U) == 512U);
    assert(rd16(s2, 0x0008U) == 256U);
    assert(rd32(s2, 0x0024U) == 500U);
    assert(rdi16(s2, 0x024CU) == 128);
    assert(rd32(s2, 0x0690U) == 1U); /* AELocked */
    assert(rd32(s2, 0x1484U) == 320U); /* Exact V57AP ispDGain offset! */

    /* Slot 3: Shared AF */
    const uint8_t *s3 = buf + off3;
    assert(rd16(s3, 0x01A8U) == 0U); /* afFocusMoving */
    assert(rdi32(s3, 0x0AA8U) == 0); /* Stable focus */
    assert(rdi16(s3, 0x0AB8U) == -12); /* pdafDefocus */
    assert(rd16(s3, 0x0ABAU) == 640U); /* pdafConfidence */
    assert(rd16(s3, 0x0ACAU) == 105U); /* lastFocusedPosition */
    assert(rd16(s3, 0x0D3EU) == 105U); /* logicalOLPosFromCurrentDAC */

    /* Slot 4: Shared AWB */
    const uint8_t *s4 = buf + off4;
    assert(rd32(s4, 0x0008U) == 5100U);
    assert(rd16(s4, 0x000CU) == 6144U && rd16(s4, 0x000EU) == 4096U && rd16(s4, 0x0010U) == 5120U);
    assert(rdi16(s4, 0x0018U) == 4600 && rdi16(s4, 0x0028U) == 4496);
    assert(rd16(s4, 0x002AU) == 24576U && rd16(s4, 0x002CU) == 20480U);
    assert(rd32(s4, 0x0048U) == 1U); /* AWBLocked */

    /* Slot 13: Shared OIS (509.89 Hz Hall samples, stride 0x5c) */
    const uint8_t *s13 = buf + off13;
    assert(rd16(s13, 0x0000U) == 1U && rd16(s13, 0x0002U) == 3U);
    assert(rd64(s13, 0x0008U + 0U * 0x5CU) == 1000000ULL);
    assert(rd64(s13, 0x0008U + 2U * 0x5CU) == 1000000ULL + 2ULL * FUXI_OIS_SAMPLE_PERIOD_NS);

    /* Bounds safety on small META buffers (ASan catches any OOB!) */
    uint8_t small20k[20480];
    const size_t used20 = fuxi_h16_write_meta_buffer(small20k, sizeof(small20k), &snap);
    assert(used20 <= sizeof(small20k));
    assert(rd32(small20k, 0x14U + 0U * 4U) != 0U);
    assert(rd32(small20k, 0x14U + 4U * 4U) != 0U);
    assert(rd32(small20k, 0x14U + 13U * 4U) == 0U); /* Slot 13 (61 KiB) cleanly omitted! */
    uint8_t small16k[16384];
    assert(fuxi_h16_write_meta_buffer(small16k, sizeof(small16k), &snap) <= sizeof(small16k));

    uint8_t tiny[336];
    assert(fuxi_h16_write_meta_buffer(tiny, sizeof(tiny), &snap) <= sizeof(tiny));
    assert(rd32(tiny, 0x14U) == 0U);
    free(buf);

    /* 64-entry Diagnostic Ring wrap-around */
    FuxiH16DiagRing ring;
    memset(&ring, 0, sizeof(ring));
    for (uint32_t i = 0U; i < 100U; ++i) {
        fuxi_h16_diag_record(&ring, (uint16_t)(0x0100U + i), (uint8_t)(i % 6U), 1U, (int32_t)i);
    }
    FuxiH16DiagEntry out_e[FUXI_H16_DIAG_RING_SIZE];
    const uint32_t got = fuxi_h16_diag_snapshot(&ring, out_e, FUXI_H16_DIAG_RING_SIZE);
    assert(got == FUXI_H16_DIAG_RING_SIZE);
    assert(out_e[0].seq == 37U && out_e[0].sel_or_op == 0x0124U);
    assert(out_e[63].seq == 100U && out_e[63].sel_or_op == 0x0163U && out_e[63].rc == 99);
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
    for (uint32_t y = 0U; y < dh; ++y) {
        assert(memcmp(surf + (size_t)y * y_stride, tight + (size_t)y * dw, dw) == 0);
    }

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
    }

    free(bgra_tight);
    free(bgra_surf);
    free(tight);
    free(surf);
    free(raw);
}

static void test_color_cal_ccm_ops3_and_err_diag(void)
{
    FuxiH16Controller *ctrl = (FuxiH16Controller *)calloc(1U, sizeof(FuxiH16Controller));
    assert(ctrl != NULL);
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, NULL);
    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);

    /* 0x0808 CopyAbsoluteColorCalibrations across mapped and unmapped channels */
    uint8_t b0808[0x18];
    uint16_t st = 0xFFFFU;
    const uint32_t chs[4] = { 0U, 2U, 4U, 3U };
    for (uint32_t i = 0U; i < 4U; ++i) {
        memset(b0808, 0x55, sizeof(b0808));
        wr_u16(b0808, 0x04U, FUXI_CISP_CMD_ABS_COLOR_CAL_GET);
        wr_u32(b0808, 0x08U, chs[i]);
        assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0808, sizeof(b0808), &st) == FUXI_H16_RC_SUCCESS);
        assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
        assert(b0808[0x14U] == 1U);
        assert(rd16(b0808, 0x0CU) > 0U && rd16(b0808, 0x0EU) > 0U);
        assert(rd16(b0808, 0x10U) > 0U && rd16(b0808, 0x12U) > 0U);
    }
    assert(rd16(b0808, 0x0CU) == FUXI_H16_Q14_UNITY); /* ch3 fallback */

    /* Truncated 0x0808 */
    wr_u16(b0808, 0x04U, FUXI_CISP_CMD_ABS_COLOR_CAL_GET);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0808, 16U, &st) == FUXI_H16_RC_BAD_ARGUMENT);

    /* 0x831b CCM calibration */
    uint8_t b831b[0x5C];
    memset(b831b, 0, sizeof(b831b));
    wr_u16(b831b, 0x04U, FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET);
    wr_u32(b831b, 0x08U, 0U);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b831b, sizeof(b831b), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(rdi32(b831b, 0x14U) > 0 && rdi32(b831b, 0x38U) > 0);
    /* Unmapped channel returns Q12 identity */
    memset(b831b, 0xCC, sizeof(b831b));
    wr_u16(b831b, 0x04U, FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET);
    wr_u32(b831b, 0x08U, 5U);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b831b, sizeof(b831b), &st) == FUXI_H16_RC_SUCCESS);
    assert(rdi32(b831b, 0x14U) == FUXI_H16_Q12_UNITY && rdi32(b831b, 0x18U) == 0);
    assert(rdi32(b831b, 0x38U) == FUXI_H16_Q12_UNITY && rdi32(b831b, 0x3CU) == 0);

    /* Error dedup + cap at FUXI_H16_ERR_LIST_SIZE */
    for (uint16_t i = 0U; i < 12U; ++i) {
        fuxi_h16_record_cmd_err(ctrl, (uint16_t)(0x0200U + i), 16U, FUXI_H16_RC_BAD_ARGUMENT);
        fuxi_h16_record_sel_err(ctrl, (uint16_t)(10U + i), FUXI_H16_RC_UNSUPPORTED);
    }
    assert(ctrl->cmd_err_count == FUXI_H16_ERR_LIST_SIZE);
    assert(ctrl->sel_err_count == FUXI_H16_ERR_LIST_SIZE);

    char small[32];
    const uint32_t sn = fuxi_h16_format_cmd_errs(ctrl, small, sizeof(small));
    assert(sn > 0U && sn < sizeof(small));
    const uint32_t tn = fuxi_h16_format_sel_errs(ctrl, small, sizeof(small));
    assert(tn > 0U && tn < sizeof(small));

    free(ctrl);
}

static int mock_eeprom_awb_valid = 0;
static int mock_get_eeprom_cb(void *ctx, QcomCamSensorId sid, QcomCamEepromCal *out)
{
    (void)ctx;
    (void)sid;
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!mock_eeprom_awb_valid) return 0;
    out->awb_valid  = 1U;
    out->awb_rg_q10 = 612U;
    out->awb_bg_q10 = 540U;
    return 0;
}

static void test_color_cal_eeprom_awb_override(void)
{
    FuxiH16Controller *ctrl = (FuxiH16Controller *)calloc(1U, sizeof(*ctrl));
    assert(ctrl != NULL);
    FuxiH16Ops ops;
    memset(&ops, 0, sizeof(ops));
    ops.get_eeprom = mock_get_eeprom_cb;
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, &ops);
    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);

    const uint16_t cal_ops[3] = {
        FUXI_CISP_CMD_ABS_COLOR_CAL_0807_GET,
        FUXI_CISP_CMD_ABS_COLOR_CAL_GET,
        FUXI_CISP_CMD_ABS_COLOR_CAL_0817_GET,
    };
    uint8_t buf[0x18];
    uint16_t st = 0xFFFFU;

    /* Valid EEPROM AWB -> Q10 shifted left by 4 to Q14 across 0x0807/0x0808/0x0817 */
    mock_eeprom_awb_valid = 1;
    for (uint32_t i = 0U; i < 3U; ++i) {
        memset(buf, 0, sizeof(buf));
        wr_u16(buf, 0x04U, cal_ops[i]);
        wr_u32(buf, 0x08U, FUXI_H16_CH_REAR_WIDE);
        assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, buf, sizeof(buf), &st) == FUXI_H16_RC_SUCCESS);
        assert(st == FUXI_H16_CISP_STATUS_OK && buf[0x14U] == 1U);
        assert(rd16(buf, 0x0CU) == (612U << 4));
        assert(rd16(buf, 0x0EU) == (540U << 4));
        assert(rd16(buf, 0x10U) > 0U && rd16(buf, 0x12U) > 0U);
    }

    /* Invalid EEPROM AWB -> falls back cleanly to Chromatix Q14 gains */
    mock_eeprom_awb_valid = 0;
    uint32_t rg_q8 = 0U, bg_q8 = 0U;
    qcom_cam_isp_wb_gains_for_cct(QCOM_CAM_REAR_MAIN, 5000U, &rg_q8, &bg_q8);
    memset(buf, 0, sizeof(buf));
    wr_u16(buf, 0x04U, FUXI_CISP_CMD_ABS_COLOR_CAL_GET);
    wr_u32(buf, 0x08U, FUXI_H16_CH_REAR_WIDE);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, buf, sizeof(buf), &st) == FUXI_H16_RC_SUCCESS);
    assert(rd16(buf, 0x0CU) == (uint16_t)(rg_q8 << 6));
    assert(rd16(buf, 0x0EU) == (uint16_t)(bg_q8 << 6));

    free(ctrl);
}

static void test_ipe_upscaling_and_meta_budget(void)
{
    /* The ICA never enlarges, also not for a surface larger than the input */
    QcomCamIpeMultiOutCfg mo;
    memset(&mo, 0, sizeof(mo));
    mo.input_full.format = QCOM_CAM_ICP_FMT_UBWC_TP_10;
    mo.input_full.width  = 3264U;
    mo.input_full.height = 2448U;
    mo.disp_out.enabled  = 1U;
    mo.disp_out.format   = QCOM_CAM_ICP_FMT_LINEAR_NV12;
    mo.disp_out.width    = 4032U;
    mo.disp_out.height   = 4032U;
    mo.disp_out.y_stride = 4032U;
    mo.disp_out.uv_stride = 4032U;
    mo.disp_out.y_scanline = 4032U;
    mo.disp_out.uv_scanline = 2016U;
    QcomCamIpeConfigIo *cfg_io = (QcomCamIpeConfigIo *)calloc(1U, sizeof(*cfg_io));
    assert(cfg_io != NULL);
    assert(qcom_cam_ipe_build_config_io(&mo, cfg_io) == 0);
    assert(cfg_io->cmdData.icaMaxUpscalingQ16 == 0U);
    free(cfg_io);

    /* P1 #2: Verify IPE striping MNDS port 2 honors distinct SecondaryScaler video_width/height! */
    QcomCamStripingCfg scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.in_width     = 4096U;
    scfg.in_height    = 3072U;
    scfg.out_width    = 1920U;
    scfg.out_height   = 1440U;
    scfg.disp_width   = 1920U;
    scfg.disp_height  = 1440U;
    scfg.video_width  = 1280U;
    scfg.video_height = 960U;
    scfg.num_passes   = 1U;
    uint8_t *sbuf = (uint8_t *)calloc(1U, QCOM_CAM_ICPW_CAP_IPE_STRIPE);
    assert(sbuf != NULL);
    uint32_t sbytes = 0U, sstripes = 0U;
    assert(qcom_cam_ipe_build_striping_blob(&scfg, sbuf, QCOM_CAM_ICPW_CAP_IPE_STRIPE, &sbytes, &sstripes) == 0);
    /* P0-2 / P0-3: Verify authentic CAMERA_ICP.elf MNDS indices [1..6] (Disp Y/C, Video Y/C, App Y/C;
     * [0] unused!) and transposed DWARF lineRange[42][2] ports 20 (DISP), 21 (VIDEO), 30 (APP)! */
    const QcomCamIpeStripingOutMultiFrame *mf = (const QcomCamIpeStripingOutMultiFrame *)sbuf;
    assert(mf->frame.passes[0].mndsPass[0].en == 0U && mf->frame.passes[0].mndsPass[0].output_l == 0U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].output_l == 1440U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C].output_l == 720U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].en == 1U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].output_l == 960U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].en == 1U);
    assert(mf->frame.passes[0].mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].output_l == 480U);
    assert(mf->frame.passes[0].lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0]  == 0U);
    assert(mf->frame.passes[0].lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1]  == 1439U);
    assert(mf->frame.passes[0].lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0] == 0U);
    assert(mf->frame.passes[0].lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] == 959U);
    free(sbuf);

    /* P0 #2: Verify full 79-slot META fits cleanly inside FUXI_H16_META_BUF_SIZE (0x16000 B)! */
    FuxiH16MetaSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.channel         = FUXI_H16_CH_REAR_WIDE;
    snap.apple_sensor_id = FUXI_H16_APPLE_SID_V57_WIDE;
    snap.raw_width       = 4096U;
    snap.raw_height      = 3072U;
    snap.out_width       = 1920U;
    snap.out_height      = 1440U;
    snap.frame_seq       = 1U;
    snap.hall.count      = 4U;
    uint8_t *meta = (uint8_t *)calloc(1U, FUXI_H16_META_BUF_SIZE);
    assert(meta != NULL);
    const size_t wrote = fuxi_h16_write_meta_buffer(meta, FUXI_H16_META_BUF_SIZE, &snap);
    assert(wrote > 0x14000U && wrote <= FUXI_H16_META_BUF_SIZE);
    assert(rd32(meta, 0x14U + FUXI_H16_META_SLOT_MOTION_INFO * 4U) > 0U);
    assert(rd32(meta, 0x14U + FUXI_H16_META_SLOT_OIS * 4U) > 0U);
    free(meta);
}

static void test_gdc_rect_max_strength_and_af_mod(void)
{
    FuxiH16Controller *ctrl = (FuxiH16Controller *)calloc(1U, sizeof(*ctrl));
    assert(ctrl != NULL);
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, NULL);
    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);

    uint16_t st = 0xFFFFU;

    /* 1. 0x0b15 ISP_GetGDCBesOutputValidRect (84 B = 0x54): normal output dims */
    uint8_t b0b15[0x54];
    memset(b0b15, 0, sizeof(b0b15));
    wr_u16(b0b15, 0x04U, FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT);
    wr_u32(b0b15, 0x08U, FUXI_H16_CH_REAR_WIDE);
    wr_u32(b0b15, 0x0CU, 4224U); /* sensor_w */
    wr_u32(b0b15, 0x10U, 3024U); /* sensor_h */
    wr_u32(b0b15, 0x38U, 1920U); /* out_w */
    wr_u32(b0b15, 0x3CU, 1080U); /* out_h */
    wr_u32(b0b15, 0x40U, FUXI_H16_F32_1_0); /* zoomFactor = 1.0f */
    memset(b0b15 + 0x44U, 0xAA, 16U); /* poison output sCIspRect */
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, sizeof(b0b15), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(rdi32(b0b15, 0x44U) == 0 && rdi32(b0b15, 0x48U) == 0);
    assert(rd32(b0b15, 0x4CU) == 1920U && rd32(b0b15, 0x50U) == 1080U);
    assert(rd32(b0b15, 0x40U) == FUXI_H16_F32_1_0); /* input preserved */

    /* 0x0b15 fallback #1: out_w/out_h == 0 -> sensor_w/sensor_h */
    memset(b0b15, 0, sizeof(b0b15));
    wr_u16(b0b15, 0x04U, FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT);
    wr_u32(b0b15, 0x08U, FUXI_H16_CH_REAR_ULTRAWIDE);
    wr_u32(b0b15, 0x0CU, 4224U);
    wr_u32(b0b15, 0x10U, 2376U);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, sizeof(b0b15), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(rdi32(b0b15, 0x44U) == 0 && rdi32(b0b15, 0x48U) == 0);
    assert(rd32(b0b15, 0x4CU) == 4224U && rd32(b0b15, 0x50U) == 2376U);

    /* 0x0b15 fallback #2: out_w/h == 0 && sensor_w/h == 0 -> channel active out_w/out_h (from 0x0b01) */
    uint8_t b0b01[56];
    memset(b0b01, 0, sizeof(b0b01));
    wr_u16(b0b01, 0x04U, FUXI_CISP_CMD_OUTPUT_CONFIG_SET);
    wr_u32(b0b01, 0x08U, FUXI_H16_CH_REAR_WIDE);
    wr_u32(b0b01, 0x0CU, 3840U);
    wr_u32(b0b01, 0x10U, 2160U);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b01, sizeof(b0b01), &st) == FUXI_H16_RC_SUCCESS);
    memset(b0b15, 0, sizeof(b0b15));
    wr_u16(b0b15, 0x04U, FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT);
    wr_u32(b0b15, 0x08U, FUXI_H16_CH_REAR_WIDE);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, sizeof(b0b15), &st) == FUXI_H16_RC_SUCCESS);
    assert(rd32(b0b15, 0x4CU) == 3840U && rd32(b0b15, 0x50U) == 2160U);

    /* 0x0b15 fallback #3: out_w/h == 0, sensor_w/h == 0, cs->out_w/h == 0 -> active V57 config dims */
    memset(b0b15, 0, sizeof(b0b15));
    wr_u16(b0b15, 0x04U, FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT);
    wr_u32(b0b15, 0x08U, FUXI_H16_CH_FRONT);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, sizeof(b0b15), &st) == FUXI_H16_RC_SUCCESS);
    assert(rd32(b0b15, 0x4CU) == 4896U && rd32(b0b15, 0x50U) == 4896U);

    /* 0x0b15 error paths: truncated buffer & out-of-range channel */
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, 0x53U, &st) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(st == FUXI_H16_CISP_STATUS_ERROR);
    wr_u32(b0b15, 0x08U, FUXI_H16_MAX_CHANNELS);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0b15, sizeof(b0b15), &st) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(st == FUXI_H16_CISP_STATUS_ERROR);

    /* 2. 0x0a46 GetGDCMaxStrength (84 B = 0x54): +0x08 left zero by caller, output +0x50 f32 = 0.0f */
    uint8_t b0a46[0x54];
    memset(b0a46, 0, sizeof(b0a46));
    wr_u16(b0a46, 0x04U, FUXI_CISP_CMD_GDC_MAX_STRENGTH_GET);
    wr_u32(b0a46, 0x08U, 0U); /* H16ISP 0x24eba8048 leaves +0x08 == 0 */
    wr_u32(b0a46, 0x48U, 1920U); /* +0x40..+0x4f sCIspRect from 0x0b15 */
    wr_u32(b0a46, 0x4CU, 1080U);
    wr_u32(b0a46, 0x50U, FUXI_H16_F32_1_0); /* poison output float */
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0a46, sizeof(b0a46), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(rd32(b0a46, 0x50U) == 0x00000000U); /* 0.0f */
    assert(rd32(b0a46, 0x48U) == 1920U && rd32(b0a46, 0x4CU) == 1080U); /* +0x40..+0x4f preserved */

    /* 0x0a46 must NOT reject arbitrary +0x08 (non-channel command) */
    wr_u32(b0a46, 0x08U, 0xFFFFFFFFU);
    wr_u32(b0a46, 0x50U, 0xDEADBEEFU);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0a46, sizeof(b0a46), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U && rd32(b0a46, 0x50U) == 0U);

    /* 0x0a46 truncated buffer rejected */
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b0a46, 0x53U, &st) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(st == FUXI_H16_CISP_STATUS_ERROR);

    /* 3. 0x07ae GetAFMinimumObjectDistance (20 B = 0x14): sCIspChLCAFMOD {down, up} in Q24.8 cm */
    uint8_t b07ae[0x14];
    const struct {
        uint32_t ch;
        int32_t  expected_q8;
    } mod_cases[6] = {
        { FUXI_H16_CH_REAR_WIDE,      FUXI_H16_MIN_FOCUS_DIST_WIDE_Q8  },
        { FUXI_H16_CH_REAR_TELE,      FUXI_H16_MIN_FOCUS_DIST_TELE_Q8  },
        { FUXI_H16_CH_FRONT,          FUXI_H16_MIN_FOCUS_DIST_FRONT_Q8 },
        { FUXI_H16_CH_FIRC,           0                                },
        { FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_MIN_FOCUS_DIST_ULTRA_Q8 },
        { FUXI_H16_CH_LIDAR,          0                                },
    };
    for (size_t i = 0U; i < 6U; ++i) {
        memset(b07ae, 0xAA, sizeof(b07ae));
        wr_u32(b07ae, 0x00U, 0U);
        wr_u16(b07ae, 0x04U, FUXI_CISP_CMD_AF_MIN_OBJECT_DIST_GET);
        wr_u16(b07ae, 0x06U, 0U);
        wr_u32(b07ae, 0x08U, mod_cases[i].ch);
        assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b07ae, sizeof(b07ae), &st) == FUXI_H16_RC_SUCCESS);
        assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
        assert(rdi32(b07ae, 0x0CU) == mod_cases[i].expected_q8);
        assert(rdi32(b07ae, 0x10U) == mod_cases[i].expected_q8);
    }

    /* 0x07ae error paths: truncated buffer & out-of-range channel */
    wr_u32(b07ae, 0x08U, FUXI_H16_CH_REAR_WIDE);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b07ae, 0x13U, &st) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(st == FUXI_H16_CISP_STATUS_ERROR);
    wr_u32(b07ae, 0x08U, FUXI_H16_MAX_CHANNELS);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b07ae, sizeof(b07ae), &st) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(st == FUXI_H16_CISP_STATUS_ERROR);

    /* Verify none of 0x0b15, 0x0a46, 0x07ae carry the unhandled '*' marker in H16Ops! */
    char ops_buf[256];
    uint32_t next_idx = 0U;
    const uint32_t wlen = fuxi_h16_format_ops_chunk(ctrl, 0U, &next_idx, ops_buf, sizeof(ops_buf));
    assert(wlen > 0U && next_idx == ctrl->opcode_hist_count);
    assert(strstr(ops_buf, "0xb15:") != NULL && strstr(ops_buf, "0xb15:")[6] != '*');
    assert(strstr(ops_buf, "0xa46:") != NULL);
    assert(strstr(ops_buf, "0x7ae:") != NULL);
    assert(strchr(ops_buf, '*') == NULL);

    free(ctrl);
}

static void test_multicam_sync_meta_and_0x3406(void)
{
    FuxiH16Controller *ctrl = (FuxiH16Controller *)calloc(1U, sizeof(*ctrl));
    assert(ctrl != NULL);
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, NULL);
    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);

    /* Create multi-cam sync group {ch0 Wide, ch4 SuperWide} */
    FuxiH16MultiCamSessionIn mc;
    memset(&mc, 0, sizeof(mc));
    mc.num_groups = 1U;
    mc.groups[0].ch_mask = (1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
    assert(fuxi_h16_ctrl_create_multicam(ctrl, &mc) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->multicam_group_primary[0] == FUXI_H16_CH_REAR_WIDE);

    /* CISP 0x3406 SetGroupMasterConfiguration switches primary -> ch4, then back -> ch0 */
    uint8_t b3406[88];
    uint16_t st = 0xFFFFU;
    memset(b3406, 0, sizeof(b3406));
    wr_u16(b3406, 0x04U, FUXI_CISP_CMD_MULTICAM_GROUP_MASTER_CFG);
    wr_u32(b3406, 0x08U, 0x80000000U | FUXI_H16_CH_REAR_ULTRAWIDE);
    b3406[0x0CU] = (uint8_t)FUXI_H16_CH_REAR_ULTRAWIDE;
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b3406, sizeof(b3406), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(ctrl->multicam_group_primary[0] == FUXI_H16_CH_REAR_ULTRAWIDE);

    /* CISP 0x013a switches primary back -> ch0 */
    uint8_t b013a[16];
    memset(b013a, 0, sizeof(b013a));
    wr_u16(b013a, 0x04U, FUXI_CISP_CMD_SYNC_PRIMARY_013A);
    wr_u32(b013a, 0x08U, FUXI_H16_CH_REAR_WIDE);
    wr_u32(b013a, 0x0CU, FUXI_H16_CH_REAR_WIDE);
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, b013a, sizeof(b013a), &st) == FUXI_H16_RC_SUCCESS);
    assert(st == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(ctrl->multicam_group_primary[0] == FUXI_H16_CH_REAR_WIDE);

    /* Simulate ch0 & ch4 both streaming and verify paired Slot 0 +0x1F8 & +0x153 */
    ctrl->streaming_mask = (1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
    uint8_t *m0 = (uint8_t *)calloc(1U, FUXI_H16_META_BUF_SIZE);
    uint8_t *m4 = (uint8_t *)calloc(1U, FUXI_H16_META_BUF_SIZE);
    assert(m0 != NULL && m4 != NULL);

    for (uint32_t f = 1U; f <= 3U; ++f) {
        assert(fuxi_h16_ctrl_fill_meta(ctrl, FUXI_H16_CH_REAR_WIDE, f, 0U, 2304U, 1650U, 0U, 0U, 0ULL, m0, FUXI_H16_META_BUF_SIZE) > 0U);
        assert(fuxi_h16_ctrl_fill_meta(ctrl, FUXI_H16_CH_REAR_ULTRAWIDE, f, 0U, 2304U, 1650U, 0U, 0U, 0ULL, m4, FUXI_H16_META_BUF_SIZE) > 0U);
        const uint8_t *s0_w = m0 + rd32(m0, 0x14U);
        const uint8_t *s0_u = m4 + rd32(m4, 0x14U);
        const uint32_t sw_w = rd32(s0_w, 0x01F8U);
        const uint32_t sw_u = rd32(s0_u, 0x01F8U);
        assert((sw_w & 0x80000000U) != 0U && (sw_u & 0x80000000U) != 0U);
        assert(((sw_w >> 24) & 0xFU) == 2U && ((sw_u >> 24) & 0xFU) == 2U);
        assert((sw_w & 0x00FFFFFFU) == f && (sw_u & 0x00FFFFFFU) == f);
        assert(s0_w[0x0153U] == 1U && s0_u[0x0153U] == 0U);
        assert(s0_w[0x0390U] == 1U && rd16(s0_w, 0x0392U) == 0U);
        assert(s0_u[0x03ECU] == 1U && rd16(s0_u, 0x03EEU) == 0U);
    }

    /* Standalone front camera (ch2) outside sync group leaves Slot 0 +0x1F8 == 0 */
    assert(fuxi_h16_ctrl_fill_meta(ctrl, FUXI_H16_CH_FRONT, 1U, 0U, 1920U, 1440U, 0U, 0U, 0ULL, m0, FUXI_H16_META_BUF_SIZE) > 0U);
    assert(rd32(m0 + rd32(m0, 0x14U), 0x01F8U) == 0U);

    free(m0);
    free(m4);
    free(ctrl);
}

int main(void)
{
    test_selector_table();
    test_channel_mapping_ids_and_16_fields();
    test_sensor_configs_288b_and_pools();
    test_cal_nvm_sel95_and_lsc_poly_q56();
    test_multicam_and_sphere_mapping();
    test_79_slot_meta_and_diag_ring();
    test_strided_nv12_and_bgra_isp();
    test_color_cal_ccm_ops3_and_err_diag();
    test_color_cal_eeprom_awb_override();
    test_ipe_upscaling_and_meta_budget();
    test_gdc_rect_max_strength_and_af_mod();
    test_multicam_sync_meta_and_0x3406();
    printf("h16_camin_abi_host: ALL PASSED\n");
    return 0;
}
