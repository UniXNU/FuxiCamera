/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_camin_abi_host.c - Host ASan+UBSan tests for FuxiAppleH16Abi.
 */
#include "FuxiAppleH16Abi.h"
#include <assert.h>
#include <stdio.h>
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

int main(void)
{
    test_selector_table();
    test_channel_mapping_and_info();
    test_sensor_configs_and_pools();
    printf("h16_camin_abi_host: ALL PASSED\n");
    return 0;
}
