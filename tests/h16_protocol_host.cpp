/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_protocol_host.cpp - End-to-end ASan+UBSan+Werror integration test of the
 * full V57AP AppleH16CamIn protocol engine (FuxiAppleH16Abi.c) wired directly
 * into pure-hardware zero-copy QcomCameraDarwin.cpp + SM8550 Titan 780 pipeline:
 *   - SEL 10 kIOReturnNoPower (0xe00002e3) gate + cls=2 epoch gate
 *   - Authentic V57AP 47 SensorConfigs + 0x0814/0x0d02/0x200b/0x7005/0x7002
 *   - Multi-cam concurrency (Wide+Ultra+Front, SEL 68/69 0x3400/0x3401)
 *   - Seamless Xiaomi 13 ch0 zoom: 1x Wide -> 2x ISZ -> 2.8x Tele pre-warm -> 3.2x Tele -> 1x Wide
 *   - ALL AF/AE/AWB/OIS(0x0743)/EIS/Flash/Torch/FPS(0x0208)/Crop/Output/Still CISP opcodes
 *   - Full 0x0122 CH_PROPERTY_WRITE hardware dispatch (focus ROI, manual DAC, AF/AE/AWB lock,
 *     EV bias, OIS mode, EIS enable, torch, flash/strobe, wait_for_ae_still)
 *   - Pure-hardware zero-copy Path C BPS+IPE still capture + dual-LED strobe + 79-slot STILL_META
 *   - 64-entry diagnostic ring verification
 */
#include "Titan780HostMock.h"
#include "FuxiAppleH16Abi.h"

static int gStrobeProp = 0;
static int gLastEisEn[4] = { 0, 0, 0, 0 };
static QcomCamOisMode gLastOisMode[4]{};

static uint64_t gClockNs = 1000000000ULL;
static int mockChProbed(void *, uint32_t ch, uint32_t *out_id)
{
    switch (ch) {
    case FUXI_H16_CH_REAR_WIDE:      if (out_id) *out_id = 0x0800U; return 1;
    case FUXI_H16_CH_REAR_TELE:      if (out_id) *out_id = 0x30B1U; return 1;
    case FUXI_H16_CH_FRONT:          if (out_id) *out_id = 0x563243U; return 1;
    case FUXI_H16_CH_REAR_ULTRAWIDE: if (out_id) *out_id = 0x560D42U; return 1;
    default:                         if (out_id) *out_id = 0U; return 0;
    }
}
static int  mockTeleHwProbed(void *) { return 1; }
static int  mockGetEeprom(void *, QcomCamSensorId s, QcomCamEepromCal *o) { return qcom_camera_get_eeprom(s, o); }
static int  mockGetLsc(void *, QcomCamSensorId s, QcomCamLscTable *o)     { return qcom_camera_get_lsc(s, o); }
static int  mockStart(void *, uint32_t st, QcomCamModeId m)               { return qcom_camera_start_stream(st, m); }
static void mockStop(void *, uint32_t st)                                 { qcom_camera_stop_stream(st); }
static int  mockSetMode(void *, uint32_t st, QcomCamModeId m)             { return qcom_camera_set_mode(st, m); }
static int  mockSetAfAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_focus_auto(st, en); }
static int  mockSetAfDac(void *, uint32_t st, uint16_t d)                 { return qcom_camera_set_focus_dac(st, d); }
static int  mockSetAfRoi(void *, uint32_t st, const QcomCamAfRoi *r)      { return qcom_camera_set_af_roi(st, r); }
static int  mockSetFaceRoi(void *, uint32_t st, const QcomCamAfRoi *r, int p) { return qcom_camera_update_face_roi(st, r, p); }
static int  mockTrigAf(void *, uint32_t st)                               { return qcom_camera_trigger_af(st); }
static int  mockHintAf(void *, uint32_t st)                               { return qcom_camera_hint_af(st); }
static int  mockSetAeAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_ae_auto(st, en); }
static int  mockSetAeLock(void *, uint32_t st, int lk)                    { return qcom_camera_set_ae_lock(st, lk); }
static int  mockSetAeBias(void *, uint32_t st, int32_t b)                 { return qcom_camera_set_ae_bias(st, b); }
static int  mockSetAeRoi(void *, uint32_t st, const QcomCamAeRoi *r)      { return qcom_camera_set_ae_roi(st, r); }
static int  mockSetAeMeter(void *, uint32_t st, QcomCamAeMeterMode m)     { return qcom_camera_set_ae_metering(st, m); }
static int  mockSetAeMaxG(void *, uint32_t st, uint32_t c)                { return qcom_camera_set_ae_max_gain(st, c); }
static int  mockSetManAe(void *, uint32_t st, uint64_t ns, uint32_t g)    { return qcom_camera_set_manual_ae(st, ns, g); }
static int  mockSetAwbLock(void *, uint32_t st, int lk)                   { return qcom_camera_set_awb_lock(st, lk); }
static int  mockSetWbAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_wb_auto(st, en); }
static int  mockSetManAwb(void *, uint32_t st, uint32_t r, uint32_t g, uint32_t b) { return qcom_camera_set_manual_awb(st, r, g, b); }
static int  mockSetOisMode(void *, uint32_t st, QcomCamOisMode m) {
    if (st < 4U) gLastOisMode[st] = m;
    return qcom_camera_set_ois_mode(st, m);
}
static int  mockSetOisRole(void *, uint32_t st, int m)                    { return qcom_camera_set_ois_gyro_role(st, m); }
static int  mockReadHall(void *, uint32_t, QcomCamOisHallBatch *o) {
    memset(o, 0, sizeof(*o));
    o->count = 2U;
    o->samples[0] = { 120, -80, 1000000000ULL };
    o->samples[1] = { 140, -60, 1000000000ULL + FUXI_OIS_SAMPLE_PERIOD_NS };
    return 0;
}
static int  mockSetEisEn(void *, uint32_t st, int en) {
    if (st < 4U) gLastEisEn[st] = en;
    return qcom_camera_set_eis_enable(st, en);
}
static int  mockSetIspQ(void *, uint32_t st, QcomCamIspQuality q)         { return qcom_camera_set_isp_quality(st, q); }
static int  mockFlashAvail(void *)                                        { return qcom_camera_flash_available(); }
static int  mockSetFlash(void *, uint32_t st, uint32_t m)                 { return qcom_camera_set_flash_mode(st, static_cast<QcomCamFlashMode>(m)); }
static int  mockSetTorch(void *, uint32_t lvl, uint32_t warm)             { return qcom_camera_set_torch_cct(lvl, warm); }
static void mockNotifyStrobe(void *, int en)                              { gStrobeProp = en; }
static int  mockGet3a(void *, uint32_t st, QcomCamera3ATelemetry *o)      { return qcom_camera_get_3a_telemetry(st, o); }
static int  mockGetFocus(void *, uint32_t st, QcomCamAfState *o)          { return qcom_camera_get_focus_state(st, o); }
static int  mockGetPdaf(void *, uint32_t st, uint8_t *act) {
    QcomCamPdafTelemetry pt{};
    if (qcom_camera_get_pdaf_telemetry(st, &pt) == 0) { *act = pt.pd_active ? 1U : 0U; return 0; }
    *act = 0U; return -1;
}
static uint64_t mockNow(void *) { gClockNs += 1000000ULL; return gClockNs; }

static std::atomic<uint32_t> gProtoStillDone{0};
static void onProtoHwDone(void *, uint32_t, const QcomCamZeroCopyTarget *t, int status)
{
    if (t && t->job_cookie == 0x57115711ULL && status == 0) {
        gProtoStillDone.fetch_add(1U, std::memory_order_acq_rel);
    }
}

static int32_t sendCmd(FuxiH16Controller *ctrl, uint32_t cls, uint32_t epoch,
                       uint16_t op, uint32_t ch, uint8_t *buf, uint32_t sz)
{
    mockPutLe32(buf + 0U, 0U);
    mockPutLe16(buf + 4U, op);
    mockPutLe16(buf + 6U, 0U);
    if (sz >= 12U) mockPutLe32(buf + 8U, ch);
    uint16_t st = 0U;
    return fuxi_h16_ctrl_send_command(ctrl, cls, epoch, buf, sz, &st);
}

/* One IFE frame: the SOF worker pass arms the next TP10 slot, then the frame completes. */
static void mockIfeFrame()
{
    static uint64_t ticks = 19200000ULL * 60ULL;
    ticks += 640000ULL;
    mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, ticks);
    (void)qcom_camera_hw_process_pending();
    mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_VIDEO_FULL));
}

int main()
{
    initTitan780HardwareMocks();
    assert(qcom_camera_probe() == 0);
    qcom_camera_set_completion_cb(onProtoHwDone, nullptr);

    FuxiH16Ops ops{};
    ops.channel_probed     = mockChProbed;
    ops.tele_hw_probed     = mockTeleHwProbed;
    ops.get_eeprom         = mockGetEeprom;
    ops.get_lsc            = mockGetLsc;
    ops.start_stream       = mockStart;
    ops.stop_stream        = mockStop;
    ops.set_mode           = mockSetMode;
    ops.set_focus_auto     = mockSetAfAuto;
    ops.set_focus_dac      = mockSetAfDac;
    ops.set_af_roi         = mockSetAfRoi;
    ops.update_face_roi    = mockSetFaceRoi;
    ops.trigger_af         = mockTrigAf;
    ops.hint_af            = mockHintAf;
    ops.set_ae_auto        = mockSetAeAuto;
    ops.set_ae_lock        = mockSetAeLock;
    ops.set_ae_bias        = mockSetAeBias;
    ops.set_ae_roi         = mockSetAeRoi;
    ops.set_ae_metering    = mockSetAeMeter;
    ops.set_ae_max_gain    = mockSetAeMaxG;
    ops.set_manual_ae      = mockSetManAe;
    ops.set_awb_lock       = mockSetAwbLock;
    ops.set_wb_auto        = mockSetWbAuto;
    ops.set_manual_awb     = mockSetManAwb;
    ops.set_ois_mode       = mockSetOisMode;
    ops.set_ois_gyro_role  = mockSetOisRole;
    ops.read_ois_hall      = mockReadHall;
    ops.set_eis_enable     = mockSetEisEn;
    ops.set_isp_quality    = mockSetIspQ;
    ops.flash_available    = mockFlashAvail;
    ops.set_flash_mode     = mockSetFlash;
    ops.set_torch_cct      = mockSetTorch;
    ops.notify_strobe_prop = mockNotifyStrobe;
    ops.get_3a_telemetry   = mockGet3a;
    ops.get_focus_state    = mockGetFocus;
    ops.get_pdaf_telemetry = mockGetPdaf;
    ops.now_abs_ns         = mockNow;
    ops.now_cont_ns        = mockNow;

    auto *ctrl = static_cast<FuxiH16Controller *>(calloc(1U, sizeof(FuxiH16Controller)));
    assert(ctrl != nullptr);
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, &ops);
    assert(ctrl->platform_id == 0x63U && ctrl->isp_version == 0x12U && ctrl->isp_revision == 0x18AU);
    assert(ctrl->tele_enabled == 0U);

    /* 1. SEL 10 power gate & epoch gate */
    uint8_t cmd[2048]{};
    assert(sendCmd(ctrl, 3U, 0U, FUXI_CISP_CMD_PEARL_AUTH_061D, 3U, cmd, 104U) == FUXI_H16_RC_NO_POWER);
    assert(fuxi_h16_ctrl_destroy_multicam(ctrl) == FUXI_H16_RC_NO_POWER);

    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);
    assert(epoch == 1U);
    assert(sendCmd(ctrl, 2U, 0U, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_NO_POWER);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe32(cmd + 8U) == 24000000U); /* P0 #4: 24 MHz timeStampFrequency (clockScale == 1.0) */
    assert(mockGetLe32(cmd + 12U) == 6U);

    /* 2. Authentic V57AP discovery + 47 SensorConfigs + 0x0814/0x0d02/0x200b/0x7005/0x7002 */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 0U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe16(cmd + 0x20U) == 0x0904U && mockGetLe32(cmd + 0x60U) == 16U &&
           mockGetLe32(cmd + 0x30U) == 0x5U && mockGetLe32(cmd + 0x100U) == 8448U &&
           mockGetLe32(cmd + 0x110U) == 2U && mockGetLe32(cmd + 0x114U) == 2U &&
           mockGetLe16(cmd + 0x11BU) == 0x0001U && cmd[0x138U] == 1U && cmd[0x179U] == 0U &&
           cmd[0x1AU] != 0U && cmd[0x1BU] != 0U &&
           mockGetLe32(cmd + 0x13CU) == FUXI_H16_ANST_VERSION_2_1);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 2U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe16(cmd + 0x20U) == 0x0914U && mockGetLe32(cmd + 0x60U) == 13U &&
           mockGetLe32(cmd + 0x30U) == 0U && mockGetLe32(cmd + 0x100U) == 4896U &&
           cmd[0x138U] == 1U && cmd[0x1AU] != 0U && cmd[0x1BU] != 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 4U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe16(cmd + 0x20U) == 0x0972U && mockGetLe32(cmd + 0x60U) == 18U &&
           mockGetLe32(cmd + 0x30U) == 0U && mockGetLe32(cmd + 0x100U) == 8448U &&
           cmd[0x138U] == 1U && cmd[0x1AU] != 0U && cmd[0x1BU] != 0U);

    const uint32_t v57Chs[3]     = { FUXI_H16_CH_REAR_WIDE, FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_CH_FRONT };
    const uint32_t v57Counts[3]  = { 16U, 18U, 13U };
    const uint32_t v57Streams[3] = { 0U, 2U, 1U };
    uint32_t totalV57Cfgs = 0U;
    for (size_t ci = 0U; ci < 3U; ++ci) {
        const uint32_t ch = v57Chs[ci], ncfg = v57Counts[ci], st = v57Streams[ci];
        for (uint32_t cfg = 0U; cfg < ncfg; ++cfg) {
            memset(cmd, 0xAA, 288U);
            mockPutLe32(cmd + 12U, cfg);
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET, ch, cmd, 288U) == FUXI_H16_RC_SUCCESS);
            QcomCamModeId expMode = QCOM_CAM_MODE_COUNT;
            assert(fuxi_h16_config_to_mode(ch, cfg, &expMode) == 1);
            mockPutLe32(cmd + 12U, cfg);
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
            assert(qcom_camera_get_mode(st) == expMode);
            totalV57Cfgs++;
        }
    }
    assert(totalV57Cfgs == 47U);
    mockPutLe32(cmd + 12U, 11U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_REAR_WIDE, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    mockPutLe32(cmd + 12U, 15U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_REAR_ULTRAWIDE, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    mockPutLe32(cmd + 12U, 11U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_FRONT, cmd, 16U) == FUXI_H16_RC_SUCCESS);

    /* 3. Multi-cam session + concurrent start (Wide + Ultra + Front) */
    FuxiH16MultiCamSessionIn mc{};
    mc.num_groups = 2U;
    mc.groups[0].ch_mask = (1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
    mc.groups[1].ch_mask = (1U << FUXI_H16_CH_FRONT);
    assert(fuxi_h16_ctrl_create_multicam(ctrl, &mc) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_start_camera(ctrl, 0x15U) == FUXI_H16_RC_SUCCESS);
    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.ultra_streaming == 1U && info.front_streaming == 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY, 0U, cmd, 8U) == FUXI_H16_RC_NO_RESOURCES);
    assert(fuxi_h16_ctrl_stop_camera(ctrl, 0x14U) == FUXI_H16_RC_SUCCESS);

    /* 4. Seamless 1x Wide -> 2x ISZ -> 2.8x Tele pre-warm -> 3.2x S5K3K1 Tele -> 1x Wide! */
    mockPutLe16(cmd + 0x0CU, 512U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_mode(0U) == QCOM_CAM_MODE_STILL_2X_ISZ);
    mockPutLe16(cmd + 0x0CU, 716U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].tele_prewarmed == 1U);
    mockPutLe16(cmd + 0x0CU, 819U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 3U && ctrl->ch[0].tele_zoom_active == 1U);
    mockPutLe16(cmd + 0x0CU, 256U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 0U && ctrl->ch[0].tele_zoom_active == 0U);

    /* 5. PR #14: Full 0x0122 CH_PROPERTY_WRITE Hardware Dispatch Verification! */
    /* 5a. Focus ROI via 0x0122 (prop=0x841B) */
    memset(cmd, 0, 32U);
    mockPutLe32(cmd + 0x0CU, 0x841BU);
    mockPutLe16(cmd + 0x10U, 1000U); mockPutLe16(cmd + 0x12U, 800U);
    mockPutLe16(cmd + 0x14U, 600U);  mockPutLe16(cmd + 0x16U, 600U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    QcomCamAfState afSt{};
    assert(qcom_camera_get_focus_state(0U, &afSt) == 0 && afSt.roi.source == QCOM_CAM_AF_ROI_TOUCH);

    /* 5b. Manual Focus DAC (0x0702) & AF Lock (0x05DC) */
    memset(cmd, 0, 24U);
    mockPutLe32(cmd + 0x0CU, 0x0702U);
    mockPutLe32(cmd + 0x10U, 460U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_focus_dac(0U) == 460U);

    mockPutLe32(cmd + 0x0CU, 0x05DCU);
    mockPutLe32(cmd + 0x10U, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_focus_state(0U, &afSt) == 0 && afSt.auto_enabled == 0U);
    mockPutLe32(cmd + 0x10U, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_focus_state(0U, &afSt) == 0 && afSt.auto_enabled == 1U);

    /* 5c. AE Lock (0x0226), EV Bias (0x0204), AWB Lock (0x030F) */
    mockPutLe32(cmd + 0x0CU, 0x0204U);
    const int32_t evBias = 192; /* +0.75 EV */
    memcpy(cmd + 0x10U, &evBias, 4U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    mockPutLe32(cmd + 0x0CU, 0x0226U);
    mockPutLe32(cmd + 0x10U, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    mockPutLe32(cmd + 0x0CU, 0x030FU);
    mockPutLe32(cmd + 0x10U, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);

    QcomCamera3ATelemetry t3a{};
    assert(qcom_camera_get_3a_telemetry(0U, &t3a) == 0);
    assert(t3a.ae_bias_q8 == 192 && t3a.ae_locked == 1U && t3a.awb_locked == 1U);

    /* Unlock AE/AWB */
    mockPutLe32(cmd + 0x0CU, 0x0226U); mockPutLe32(cmd + 0x10U, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    mockPutLe32(cmd + 0x0CU, 0x030FU); mockPutLe32(cmd + 0x10U, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);

    /* 5d. OIS Mode (0x0743 & 0x0902) + EIS Enable (0x090A & 0x0809) */
    mockPutLe32(cmd + 0x0CU, 0x0743U); mockPutLe32(cmd + 0x10U, 5U); /* movieModeSettings */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_MOVIE);
    mockPutLe32(cmd + 0x0CU, 0x0902U); mockPutLe32(cmd + 0x10U, 1U); /* centeringOnSettings */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_CENTER);
    mockPutLe32(cmd + 0x0CU, 0x0902U); mockPutLe32(cmd + 0x10U, 2U); /* stillModeSettings */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_STILL);
    mockPutLe32(cmd + 0x0CU, 0x090AU); mockPutLe32(cmd + 0x10U, 509U); /* motion_rate -> EIS ON */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].motion_rate_hz == 509U && ctrl->ch[0].eis_enabled == 1U && gLastEisEn[0] == 1);
    mockPutLe32(cmd + 0x0CU, 0x0809U); mockPutLe32(cmd + 0x10U, 0U);   /* EIS OFF */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].eis_enabled == 0U && gLastEisEn[0] == 0);

    /* 5e. Torch (0x0603) & Flash/Strobe (0x0629) via 0x0122 */
    mockPutLe32(cmd + 0x0CU, 0x0603U); mockPutLe32(cmd + 0x10U, 500U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gTorchLastCh0Ma == 500U && gStrobeProp == 1);
    mockPutLe32(cmd + 0x0CU, 0x0603U); mockPutLe32(cmd + 0x10U, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gTorchLastCh0Ma == 0U && gStrobeProp == 0);
    mockPutLe32(cmd + 0x0CU, 0x0629U); mockPutLe32(cmd + 0x10U, 2U); /* FLASH_ON */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].strobe_armed == 1U);

    /* 5f. Torch kill regression + exact V57AP 0x0612 4x u8 LED packing & 0x0607 currents reply */
    const uint32_t offBeforeTorch = gFlashOffCalls;
    memset(cmd, 0, 16U);
    mockPutLe32(cmd + 0x0CU, 0x6C006C00U); /* Live V57AP {0, 0x6c, 0, 0x6c} -> cool=108, warm=108 */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_cool_current == 108U && ctrl->ch[0].torch_warm_current == 108U);
    assert(ctrl->ch[0].torch_level_milli == 424U && gTorchLastCh0Ma == 424U && gStrobeProp == 1);
    /* Verify 0x0607 returns exact cool/warm u16 currents at +0x0c/+0x0e */
    memset(cmd, 0, 16U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_CURRENTS_GET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(mockGetLe16(cmd + 0x0CU) == 108U && mockGetLe16(cmd + 0x0EU) == 108U);
    assert(qcom_camera_set_flash_mode(0U, QCOM_CAM_FLASH_AUTO) == 0);
    assert(qcom_camera_set_flash_mode(0U, QCOM_CAM_FLASH_ON) == 0);
    assert(gFlashOffCalls == offBeforeTorch && gTorchLastCh0Ma == 424U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_OFF, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_level_milli == 0U && gTorchLastCh0Ma == 0U && gFlashOffCalls == offBeforeTorch + 1U);
    memset(cmd, 0, 16U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_CURRENTS_GET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe16(cmd + 0x0CU) == 0U && mockGetLe16(cmd + 0x0EU) == 0U);

    /* Asymmetric 4 x u8 LED currents & full 2-LED max {0,255,0,255} */
    memset(cmd, 0, 16U);
    cmd[0x0CU] = 100U; cmd[0x0DU] = 0U; cmd[0x0EU] = 0U; cmd[0x0FU] = 50U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_cool_current == 100U && ctrl->ch[0].torch_warm_current == 50U);
    assert(ctrl->ch[0].torch_warm_permille == 333U && ctrl->ch[0].torch_level_milli == 294U);

    memset(cmd, 0, 16U);
    cmd[0x0CU] = 0U; cmd[0x0DU] = 255U; cmd[0x0EU] = 0U; cmd[0x0FU] = 255U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_cool_current == 255U && ctrl->ch[0].torch_warm_current == 255U);
    assert(ctrl->ch[0].torch_level_milli == 1000U && gTorchLastCh0Ma == 1000U);
    assert(qcom_camera_set_flash_mode(0U, QCOM_CAM_FLASH_OFF) == 0);
    assert(gFlashOffCalls == offBeforeTorch + 2U && gTorchLastCh0Ma == 0U);

    /* 0x0603 scalar + 0x0606 color syncs 0x0607 currents */
    memset(cmd, 0, 16U);
    mockPutLe32(cmd + 0x0CU, 500U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_cool_current + ctrl->ch[0].torch_warm_current == 255U);
    memset(cmd, 0, 16U);
    mockPutLe16(cmd + 0x0CU, 100U); /* 100% warm */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_COLOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].torch_cool_current == 0U && ctrl->ch[0].torch_warm_current == 255U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_OFF, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);

    /* 5g. Spec-exact V57AP opcodes: 0x820b, 0x0a4e, 0x07b3, 0x000c + short-packet checks */
    const uint32_t failsBeforeNew = ctrl->cmd_fail_count;
    memset(cmd, 0, 16U);
    mockPutLe32(cmd + 0x0CU, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_MATRIX_META_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].ae_matrix_meta_en == 1U);
    mockPutLe32(cmd + 0x0CU, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_MATRIX_META_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].ae_matrix_meta_en == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_MATRIX_META_SET, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 16U);
    mockPutLe16(cmd + 0x0CU, 100U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_LSC_IDEAL_PCT_SET, 4U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[4].lsc_ideal_pct == 100U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_LSC_IDEAL_PCT_SET, 4U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 232U);
    cmd[0x08U] = 1U; /* count=1, NOT channel! */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_DEVICE_IMPACTS, 1U, cmd, 232U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->last_cmd_ch == 0xFFU);
    cmd[0x08U] = 12U; /* 12 + 12*20 = 252 > 232 -> rejected! */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_DEVICE_IMPACTS, 12U, cmd, 232U) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_DEVICE_IMPACTS, 0U, cmd, 10U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 24U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SIDEBAND_TIME_SYNC, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->last_cmd_ch == 0xFFU);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SIDEBAND_TIME_SYNC, 0U, cmd, 16U) == FUXI_H16_RC_BAD_ARGUMENT);

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_CURRENTS_GET, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(ctrl->cmd_fail_count == failsBeforeNew + 7U);

    /* 5h. Unhandled CISP opcode flag tracking + bounded histogram formatter */
    assert(sendCmd(ctrl, 2U, epoch, 0x8299U, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 1U && ctrl->last_cmd_ch == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);

    char diagText[140]{};
    const uint32_t dlen = fuxi_h16_format_diag_summary(ctrl, diagText, sizeof(diagText));
    assert(dlen > 0U && dlen < sizeof(diagText));
    assert(strstr(diagText, "cf=") != nullptr && strstr(diagText, "0x8299*") != nullptr);

    char opsAll[1024]{};
    size_t opsPos = 0U;
    uint32_t opsNext = 0U;
    for (uint32_t c = 0U; c < 8U && opsNext < ctrl->opcode_hist_count; ++c) {
        char chunk[140]{};
        const uint32_t prev = opsNext;
        const uint32_t clen = fuxi_h16_format_ops_chunk(ctrl, prev, &opsNext, chunk, sizeof(chunk));
        assert(clen > 0U && clen < sizeof(chunk) && opsNext > prev);
        if (opsPos > 0U && opsPos + 1U < sizeof(opsAll)) opsAll[opsPos++] = ',';
        assert(opsPos + clen < sizeof(opsAll));
        memcpy(opsAll + opsPos, chunk, clen);
        opsPos += clen;
        opsAll[opsPos] = '\0';
    }
    assert(opsNext == ctrl->opcode_hist_count);
    assert(strstr(opsAll, "0x820b:") != nullptr && strstr(opsAll, "0x607:") != nullptr);
    assert(strstr(opsAll, "0x8299:1*") != nullptr);

    /* 6. Torch CCT + Still Trigger + Pure-Hardware Zero-Copy Still Capture -> 79-slot STILL_META! */
    mockPutLe16(cmd + 0x0CU, 70U); /* 70% warm -> 700 permille */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_COLOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    memset(cmd, 0, 100U);
    mockPutLe16(cmd + 0x0CU, 1U); mockPutLe16(cmd + 0x0EU, 1U); mockPutLe16(cmd + 0x10U, 0x77U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_FLASH_TRIGGER, 0U, cmd, 100U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_STILL);

    int useFlash = 0;
    uint32_t warmP = 0U;
    assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_STILL, &useFlash, &warmP) == 1);
    assert(useFlash == 1 && warmP == 700U);
    assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_STILL_YCC, &useFlash, &warmP) == 1);

    /* Pin zero-copy still IOSurface in SMMU NC-OS -> Path C BPS 680 -> IPE 680 STILL_OUT! */
    QcomCamSmmuSgSeg stillSeg = { 0x0000000320000000ULL, 1920ULL * 1088ULL + 1920ULL * 544ULL };
    stillSeg.len = (stillSeg.len + 16383ULL) & ~16383ULL;
    uint64_t stillIova = 0ULL, stillMapSz = 0ULL;
    assert(qcom_camera_smmu_map_surface(&stillSeg, 1U,
                                        QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                                        &stillIova, &stillMapSz) == 0);

    QcomCamZeroCopyTarget stillTgt{};
    stillTgt.y_iova        = stillIova;
    stillTgt.uv_iova       = stillIova + 1920ULL * 1088ULL;
    stillTgt.y_stride      = 1920U;
    stillTgt.uv_stride     = 1920U;
    stillTgt.width         = 1920U;
    stillTgt.height        = 1080U;
    stillTgt.pixel_format  = 0x34323066U;
    stillTgt.is_still      = 1U;
    stillTgt.use_flash     = static_cast<uint8_t>(useFlash);
    stillTgt.warm_permille = static_cast<uint16_t>(warmP);
    stillTgt.job_cookie    = 0x57115711ULL;

    uint32_t fired = 0U, sMa = 0U, sCct = 0U;
    assert(qcom_camera_capture_still_zero_copy(0U, &stillTgt, 120U, &fired, &sMa, &sCct) == 0);
    assert(fired == 1U && sMa == 800U && gStrobeCalls == 1U && gStrobeLastWarm == 700U);
    assert(gStrobeEndCalls == 0U); /* Async strobe remains armed until still completes */
    /* No RAW10 ring attached -> routed cleanly via Full IFE Path A instead of feeding NV12 scratch to BPS */
    assert(mockIcpPendingCount() == 0U);
    mockIfeFrame();
    (void)qcom_camera_hw_process_pending();
    assert(waitForMockIcpPending(1U));
    assert(mockIcpCompleteNextFrame(0U)); /* IPE done */
    for (int w = 0; w < 100 && gProtoStillDone.load(std::memory_order_acquire) == 0U; w++) {
        (void)qcom_camera_hw_process_pending();
        std::this_thread::yield();
    }
    assert(gProtoStillDone.load(std::memory_order_acquire) == 1U);
    assert(gStrobeEndCalls == 1U);
    assert(qcom_camera_smmu_unmap_surface(stillIova, stillMapSz,
                                          QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP) == 0);

    fuxi_h16_ctrl_record_still_result(ctrl, 0U, fired, sMa, sCct);

    auto *metaBuf = static_cast<uint8_t *>(calloc(1U, 128U * 1024U));
    assert(metaBuf != nullptr);
    const size_t mw = fuxi_h16_ctrl_fill_meta(ctrl, 0U, 99U, 1U, 4096U, 3072U, 0U, 0U, 0ULL, nullptr, metaBuf, 128U * 1024U);
    assert(mw > 0x14000U);
    const uint32_t off0  = mockGetLe32(metaBuf + 0x14U + 0U * 4U);
    const uint32_t off1  = mockGetLe32(metaBuf + 0x14U + 1U * 4U);
    const uint32_t off2  = mockGetLe32(metaBuf + 0x14U + 2U * 4U);
    const uint32_t off13 = mockGetLe32(metaBuf + 0x14U + 13U * 4U);
    assert(metaBuf[off0 + 0x2AU] == 1U);
    assert(mockGetLe16(metaBuf + off0 + 0x17EU) == 800U);
    assert(metaBuf[off1 + FUXI_H16_META_OUT_OFF_HIST_EN] == 0U && (off2 - off1) >= FUXI_H16_META_SZ_OUTPUT);
    assert(mockGetLe32(metaBuf + off2 + 0x1484U) >= 256U);
    assert(mockGetLe16(metaBuf + off13 + 0x0002U) == 2U);
    free(metaBuf);

    /* Stop Wide -> destroy multicam -> handshake opcodes & 0x3409 -> split ops diag -> power off */
    assert(fuxi_h16_ctrl_stop_camera(ctrl, 1U << FUXI_H16_CH_REAR_WIDE) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY, 0U, cmd, 8U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->multicam_active == 0U);

    /* V57AP 0x0126 (SetMetadataSectionEnabled -> reply u32 updated META_BUF_SIZE at +0x10;
     * H16ISP.mediacapture 0x24ebb590c..0x24ebb5920 overwrites cached 0x010d +0x68 with this size!) */
    memset(cmd, 0, 32U);
    cmd[0x0CU] = 5U; /* section 5 */
    cmd[0x0EU] = 1U; /* enable */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_META_SECTION_SET, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(mockGetLe32(cmd + 0x10U) == FUXI_H16_META_BUF_SIZE);
    assert(ctrl->ch[0].meta_section_mask == (1U << 5));
    cmd[0x0CU] = 2U;
    cmd[0x0EU] = 1U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_META_SECTION_SET, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe32(cmd + 0x10U) == FUXI_H16_META_BUF_SIZE);
    assert(ctrl->ch[0].meta_section_mask == ((1U << 5) | (1U << 2)));
    cmd[0x0CU] = 5U;
    cmd[0x0EU] = 0U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_META_SECTION_SET, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(mockGetLe32(cmd + 0x10U) == FUXI_H16_META_BUF_SIZE);
    assert(ctrl->ch[0].meta_section_mask == (1U << 2));
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_META_SECTION_SET, 0U, cmd, 16U) == FUXI_H16_RC_BAD_ARGUMENT);

    /* V57AP 0x013b (EnableSBS), 0x0157, 0x0165, 0x0166, 0x0a3b, 0x1005, 0x3408 */
    memset(cmd, 0, 64U);
    cmd[0x0CU] = 1U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_ENABLE_SBS, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].sbs_enabled == 1U);

    memset(cmd, 0, 64U);
    mockPutLe32(cmd + 0x0CU, 0x55AAU);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_STREAM_PREPARE_0157, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].stream_prep_0157 == 0x55AAU);

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PFL_STATE_SAVE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].pfl_saved == 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PFL_STATE_LOAD, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B, 0U, cmd, 32U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_MATRIX_SET_0A3B, 0U, cmd, 20U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 64U);
    mockPutLe32(cmd + 0x0CU, 7U);
    mockPutLe32(cmd + 0x10U, 9U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PARAM_1005, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].param_1005[0] == 7U && ctrl->ch[0].param_1005[1] == 9U);

    memset(cmd, 0, 64U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_POOL_CFG_3408, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);

    /* V57AP 0x200e..0x2011 PrePostLTM/WSeg thumbnail max dims + config */
    memset(cmd, 0xAA, 24U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PREPOST_LTM_MAX_DIMS_GET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(mockGetLe16(cmd + 0x0CU) == FUXI_H16_THUMB_MAX_W && mockGetLe16(cmd + 0x0EU) == FUXI_H16_THUMB_MAX_H);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PREPOST_LTM_MAX_DIMS_GET, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PREPOST_LTM_CFG_SET, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);

    memset(cmd, 0xAA, 24U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_WSEG_THUMB_MAX_DIMS_GET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(mockGetLe16(cmd + 0x0CU) == FUXI_H16_THUMB_MAX_W && mockGetLe16(cmd + 0x0EU) == FUXI_H16_THUMB_MAX_H);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_WSEG_THUMB_MAX_DIMS_GET, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_WSEG_THUMB_CFG_SET, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);

    /* V57AP H16Ops2 pure-SET opcodes: 0x010e, 0x010f, 0x0167, 0x0900, 0x0901, 0x0903, 0x8102 */
    memset(cmd, 0, 32U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CFG_010E, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CFG_010F, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CFG_0167, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FD_PARAMS_0900, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FD_PARAMS_0901, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FD_COORD_SPACE_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_META_CFG_8102, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FD_PARAMS_0900, 0U, cmd, 20U) == FUXI_H16_RC_BAD_ARGUMENT);

    /* V57AP 0x0808 (CopyAbsoluteColorCalibrations, 24 B = 0x18 GET) */
    uint8_t cmd0808[0x18]{};
    memset(cmd0808, 0xAA, sizeof(cmd0808));
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ABS_COLOR_CAL_GET, 0U, cmd0808, sizeof(cmd0808)) ==
           FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && cmd0808[0x14U] == 1U);
    assert(cmd0808[0x15U] == 0U && cmd0808[0x16U] == 0U && cmd0808[0x17U] == 0U);
    const uint16_t hiRg0 = mockGetLe16(cmd0808 + 0x0CU);
    const uint16_t hiBg0 = mockGetLe16(cmd0808 + 0x0EU);
    const uint16_t loRg0 = mockGetLe16(cmd0808 + 0x10U);
    const uint16_t loBg0 = mockGetLe16(cmd0808 + 0x12U);
    assert(hiRg0 > 0U && hiBg0 > 0U && loRg0 > 0U && loBg0 > 0U);
    assert(hiRg0 != loRg0 && hiBg0 != loBg0); /* Real per-sensor Chromatix 5000K vs 2850K gains */
    memset(cmd0808, 0, sizeof(cmd0808));
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ABS_COLOR_CAL_GET, 3U, cmd0808, sizeof(cmd0808)) ==
           FUXI_H16_RC_SUCCESS);
    assert(cmd0808[0x14U] == 1U && mockGetLe16(cmd0808 + 0x0CU) == FUXI_H16_Q14_UNITY);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ABS_COLOR_CAL_GET, 0U, cmd0808, 16U) ==
           FUXI_H16_RC_BAD_ARGUMENT);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ABS_COLOR_CAL_GET, 0U, cmd0808, 23U) ==
           FUXI_H16_RC_BAD_ARGUMENT);
    {
        char earlyErr[208]{};
        assert(fuxi_h16_format_cmd_errs(ctrl, earlyErr, sizeof(earlyErr)) > 0U);
        assert(strstr(earlyErr, "0x808:16:0xe00002c2") != nullptr);
        assert(strstr(earlyErr, "0x808:23:0xe00002c2") != nullptr);
    }

    /* V57AP 0x831b (92 B = 0x5c GET: 2x Q12 3x3 CCM calibration) */
    uint8_t cmd831b[0x5C]{};
    memset(cmd831b, 0xAA, sizeof(cmd831b));
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET, 0U, cmd831b, sizeof(cmd831b)) ==
           FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U);
    auto det3 = [](const uint8_t *p) -> int64_t {
        int64_t m[9];
        for (int k = 0; k < 9; ++k) {
            int32_t v = 0;
            memcpy(&v, p + k * 4, sizeof(v));
            m[k] = static_cast<int64_t>(v);
        }
        return m[0] * (m[4] * m[8] - m[5] * m[7])
             - m[1] * (m[3] * m[8] - m[5] * m[6])
             + m[2] * (m[3] * m[7] - m[4] * m[6]);
    };
    auto rowSumOk = [](const uint8_t *p) -> bool {
        for (int r = 0; r < 3; ++r) {
            int32_t s = 0;
            for (int c = 0; c < 3; ++c) {
                int32_t v = 0;
                memcpy(&v, p + (r * 3 + c) * 4, sizeof(v));
                s += v;
            }
            if (s != FUXI_H16_Q12_UNITY) return false;
        }
        return true;
    };
    assert(rowSumOk(cmd831b + 0x14U) && rowSumOk(cmd831b + 0x38U));
    assert(det3(cmd831b + 0x14U) != 0 && det3(cmd831b + 0x38U) != 0);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_MATRIX_CAL_GET, 0U, cmd831b, 0x5BU) ==
           FUXI_H16_RC_BAD_ARGUMENT);

    /* V57AP 6 remaining H16Ops2/H16Ops3 opcodes: 0x0a50, 0x016f, 0x0815, 0x0904, 0x011e, 0x011f */
    memset(cmd, 0, 64U);
    cmd[0x0CU] = 1U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_DESK_VIEW_ENABLED_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].desk_view_en == 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_DESK_VIEW_ENABLED_SET, 0U, cmd, 15U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 64U);
    mockPutLe32(cmd + 0x0CU, 3U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PRIMARY_FRAME_SKIP_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->ch[0].primary_frame_skip == 3U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PRIMARY_FRAME_SKIP_SET, 0U, cmd, 12U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 64U);
    mockPutLe16(cmd + 0x0CU, 10U);
    mockPutLe16(cmd + 0x0EU, 20U);
    mockPutLe16(cmd + 0x10U, 640U);
    mockPutLe16(cmd + 0x12U, 480U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_RECT_SET_0815, 0x80000000U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->last_cmd_ch == 0U);
    assert(ctrl->ch[0].rect_0815_flag == 1U && ctrl->ch[0].rect_0815[0] == 10U &&
           ctrl->ch[0].rect_0815[1] == 20U && ctrl->ch[0].rect_0815[2] == 640U &&
           ctrl->ch[0].rect_0815[3] == 480U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_RECT_SET_0815, 0U, cmd, 19U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0, 64U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CFG_0904, 0x00010000U, cmd, 44U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && ctrl->last_cmd_ch == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CFG_0904, 0U, cmd, 43U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0xAA, 64U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PAIRED_QUERY_011E, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && mockGetLe32(cmd + 0x0CU) == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PAIRED_QUERY_011E, 0U, cmd, 15U) == FUXI_H16_RC_BAD_ARGUMENT);

    memset(cmd, 0xAA, 64U);
    mockPutLe32(cmd + 0x0CU, 42U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PAIRED_QUERY_011F, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->last_cmd_unhandled == 0U && mockGetLe32(cmd + 0x10U) == 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_PAIRED_QUERY_011F, 0U, cmd, 19U) == FUXI_H16_RC_BAD_ARGUMENT);

    /* V57AP 0x3409 (GetSharedRawBufferPoolInfo, 0x34 B) */
    uint8_t cmd3409[0x34]{};
    cmd3409[0x08] = 0U; /* group_id = 0 */
    cmd3409[0x0A] = 0x05U; /* ch0 | ch2 */
    cmd3409[0x0C] = 1U; /* pool_type = 1 (sensor raw) */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET, 0U, cmd3409, sizeof(cmd3409)) ==
           FUXI_H16_RC_SUCCESS);
    /* Restore input header? sendCmd overwrote +0x08, so test fuxi_h16_fill_shared_raw_pool_info directly too! */
    memset(cmd3409, 0, sizeof(cmd3409));
    mockPutLe16(cmd3409 + 0x04U, FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET);
    mockPutLe16(cmd3409 + 0x08U, 0U);
    mockPutLe16(cmd3409 + 0x0AU, 0x05U);
    mockPutLe16(cmd3409 + 0x0CU, 1U);
    uint16_t st3409 = 0xFFFFU;
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, cmd3409, sizeof(cmd3409), &st3409) == FUXI_H16_RC_SUCCESS);
    assert(st3409 == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
    assert(mockGetLe32(cmd3409 + 0x24U) > 0U); /* width */
    assert(mockGetLe32(cmd3409 + 0x28U) > 0U); /* height */
    assert(mockGetLe16(cmd3409 + 0x20U) > 0U); /* stride */
    assert(mockGetLe16(cmd3409 + 0x2EU) == 0U); /* linear companding */
    assert(mockGetLe16(cmd3409 + 0x30U) == 0U); /* Bayer raw */
    assert(cmd3409[0x32U] == 1U);               /* 10-bit -> 'qb28' */
    assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, cmd3409, 0x20U, &st3409) == FUXI_H16_RC_BAD_ARGUMENT);

    /* Verify compact split opcode histogram formatter produces <= 140-char chunks with zero drops. */
    char opsChunk[140]{};
    uint32_t nextIdx = 0U;
    uint32_t chunks = 0U;
    while (nextIdx < ctrl->opcode_hist_count && chunks < 8U) {
        const uint32_t prev = nextIdx;
        const uint32_t wlen = fuxi_h16_format_ops_chunk(ctrl, prev, &nextIdx, opsChunk, sizeof(opsChunk));
        assert(wlen > 0U && wlen < sizeof(opsChunk) && nextIdx > prev);
        chunks++;
    }
    assert(nextIdx == ctrl->opcode_hist_count);
    char sumBuf[140]{};
    const uint32_t slen = fuxi_h16_format_diag_summary(ctrl, sumBuf, sizeof(sumBuf));
    assert(slen > 0U && slen < sizeof(sumBuf));

    /* Verify compact H16CmdErrs and H16SelErrs retain the 8 most recent unique errors. */
    char cmdErrBuf[208]{};
    const uint32_t celen = fuxi_h16_format_cmd_errs(ctrl, cmdErrBuf, sizeof(cmdErrBuf));
    assert(celen > 0U && celen < sizeof(cmdErrBuf));
    assert(strstr(cmdErrBuf, "0x831b:91:0xe00002c2") != nullptr);
    assert(strstr(cmdErrBuf, "0x11f:19:0xe00002c2") != nullptr);
    assert(strstr(cmdErrBuf, "0x3409:32:0xe00002c2") != nullptr);
    assert(ctrl->cmd_err_count == FUXI_H16_ERR_LIST_SIZE);

    fuxi_h16_record_sel_err(ctrl, 16U, FUXI_H16_RC_UNSUPPORTED);
    fuxi_h16_record_sel_err(ctrl, 16U, FUXI_H16_RC_UNSUPPORTED);
    fuxi_h16_record_sel_err(ctrl, 26U, FUXI_H16_RC_UNSUPPORTED);
    assert(ctrl->sel_err_count == 2U && ctrl->sel_errs[0].count == 2U);
    char selErrBuf[160]{};
    const uint32_t selen = fuxi_h16_format_sel_errs(ctrl, selErrBuf, sizeof(selErrBuf));
    assert(selen > 0U && selen < sizeof(selErrBuf));
    assert(strcmp(selErrBuf, "16:0xe00002c7,26:0xe00002c7") == 0);

    FuxiH16DiagEntry diagSnap[FUXI_H16_DIAG_RING_SIZE]{};
    const uint32_t dn = fuxi_h16_diag_snapshot(&ctrl->diag, diagSnap, FUXI_H16_DIAG_RING_SIZE);
    assert(dn > 20U && dn <= FUXI_H16_DIAG_RING_SIZE);
    assert(diagSnap[dn - 1U].sel_or_op == FUXI_CISP_CMD_MULTICAM_SHARED_POOL_GET);

    /* V57AP remaining P0/P1 & StreamStart GET opcodes: 0x051d, 0x0807, 0x0817, 0x07a6,
     * 0x080f, 0x0703, 0x0709, 0x0785, 0x0792, 0x8306 */
    {
        uint8_t cmd051d[0x78]{};
        memset(cmd051d, 0xAA, sizeof(cmd051d));
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CAL_FLOAT_INFO_GET, 0U, cmd051d, sizeof(cmd051d)) ==
               FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U);
        assert(mockGetLe32(cmd051d + 0x0CU) == 0U); /* version = 0 */
        assert(mockGetLe32(cmd051d + 0x10U) == 0U); /* valid = 0 -> caller returns -0x31ef */
        for (size_t i = 0x0CU; i < sizeof(cmd051d); ++i) {
            assert(cmd051d[i] == 0U);
        }
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CAL_FLOAT_INFO_GET, 0U, cmd051d, 0x77U) ==
               FUXI_H16_RC_BAD_ARGUMENT);

        const uint16_t colorCalTwins[2] = {
            FUXI_CISP_CMD_ABS_COLOR_CAL_0807_GET,
            FUXI_CISP_CMD_ABS_COLOR_CAL_0817_GET,
        };
        for (uint16_t op : colorCalTwins) {
            uint8_t cbuf[0x18]{};
            memset(cbuf, 0xAA, sizeof(cbuf));
            assert(sendCmd(ctrl, 2U, epoch, op, 0U, cbuf, sizeof(cbuf)) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->last_cmd_unhandled == 0U && cbuf[0x14U] == 1U);
            assert(cbuf[0x15U] == 0U && cbuf[0x16U] == 0U && cbuf[0x17U] == 0U);
            assert(mockGetLe16(cbuf + 0x0CU) == hiRg0 && mockGetLe16(cbuf + 0x0EU) == hiBg0);
            assert(mockGetLe16(cbuf + 0x10U) == loRg0 && mockGetLe16(cbuf + 0x12U) == loBg0);
            assert(sendCmd(ctrl, 2U, epoch, op, 3U, cbuf, sizeof(cbuf)) == FUXI_H16_RC_SUCCESS);
            assert(cbuf[0x14U] == 1U && mockGetLe16(cbuf + 0x0CU) == FUXI_H16_Q14_UNITY);
            assert(sendCmd(ctrl, 2U, epoch, op, 0U, cbuf, 0x17U) == FUXI_H16_RC_BAD_ARGUMENT);
        }

        uint8_t cmd07a6[0x58]{};
        memset(cmd07a6, 0xAA, sizeof(cmd07a6));
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_STARTUP_CAL_STATS_GET, 0U, cmd07a6, sizeof(cmd07a6)) ==
               FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U && cmd07a6[0x0EU] == 0U);
        for (size_t i = 0x0CU; i < sizeof(cmd07a6); ++i) {
            assert(cmd07a6[i] == 0U);
        }
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_STARTUP_CAL_STATS_GET, 0U, cmd07a6, 0x57U) ==
               FUXI_H16_RC_BAD_ARGUMENT);

        uint8_t cmd080f[0x10]{};
        memset(cmd080f, 0xAA, sizeof(cmd080f));
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SCALE_080F_GET, 0U, cmd080f, sizeof(cmd080f)) ==
               FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U);
        assert(mockGetLe16(cmd080f + 0x0CU) == FUXI_H16_UQ10_UNITY);
        assert(mockGetLe16(cmd080f + 0x0EU) == 0U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SCALE_080F_GET, 0U, cmd080f, 0x0FU) ==
               FUXI_H16_RC_BAD_ARGUMENT);

        const uint16_t zero16Gets[4] = {
            FUXI_CISP_CMD_CH_FOCUS_STATE_0703_GET,
            FUXI_CISP_CMD_CH_PARAM_0709_GET,
            FUXI_CISP_CMD_CH_PARAM_0792_GET,
            FUXI_CISP_CMD_AWB_SCHEME_GET,
        };
        for (uint16_t op : zero16Gets) {
            uint8_t gbuf[0x10]{};
            memset(gbuf, 0xAA, sizeof(gbuf));
            assert(sendCmd(ctrl, 2U, epoch, op, 0U, gbuf, sizeof(gbuf)) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->last_cmd_unhandled == 0U);
            assert(mockGetLe32(gbuf + 0x0CU) == 0U);
            assert(sendCmd(ctrl, 2U, epoch, op, 0U, gbuf, 0x0FU) == FUXI_H16_RC_BAD_ARGUMENT);
        }

        /* 0x0784 SetAPSMode / 0x0785 GetAPSMode stateful round-trip + per-channel defaults */
        uint8_t apsBuf[0x10]{};
        memset(apsBuf, 0xAA, sizeof(apsBuf));
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_GET, FUXI_H16_CH_REAR_WIDE, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U && mockGetLe32(apsBuf + 0x0CU) == FUXI_H16_APS_MODE_DEFAULT);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_GET, FUXI_H16_CH_FRONT, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(apsBuf + 0x0CU) == 0U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_GET, FUXI_H16_CH_REAR_ULTRAWIDE, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(apsBuf + 0x0CU) == 0U);
        mockPutLe32(apsBuf + 0x0CU, 3U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_SET, FUXI_H16_CH_REAR_WIDE, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U);
        mockPutLe32(apsBuf + 0x0CU, 0U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_GET, FUXI_H16_CH_REAR_WIDE, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(apsBuf + 0x0CU) == 3U);
        mockPutLe32(apsBuf + 0x0CU, 9U); /* Out of H16ISP 0..8 range */
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_SET, FUXI_H16_CH_REAR_WIDE, apsBuf, sizeof(apsBuf)) ==
               FUXI_H16_RC_BAD_ARGUMENT);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_SET, FUXI_H16_CH_REAR_WIDE, apsBuf, 0x0FU) ==
               FUXI_H16_RC_BAD_ARGUMENT);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_APS_MODE_GET, FUXI_H16_CH_REAR_WIDE, apsBuf, 0x0FU) ==
               FUXI_H16_RC_BAD_ARGUMENT);

        /* 0x7002 GDC / OpticalCenter per-channel geometry (Wide/Ultra, Front, Tele) */
        auto *gdcBuf = static_cast<uint8_t *>(calloc(1U, 0x1118U));
        assert(gdcBuf != nullptr);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_CALIBRATION_GET, FUXI_H16_CH_REAR_WIDE, gdcBuf, 0x1118U) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(gdcBuf + 0x10U) == FUXI_H16_GDC_VERSION_TAG);
        assert(mockGetLe32(gdcBuf + 0x890U) == FUXI_H16_GDC_CX_REAR_F32 &&
               mockGetLe32(gdcBuf + 0x894U) == FUXI_H16_GDC_CY_REAR_F32);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_CALIBRATION_GET, FUXI_H16_CH_FRONT, gdcBuf, 0x1118U) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(gdcBuf + 0x890U) == FUXI_H16_GDC_CXY_FRONT_F32 &&
               mockGetLe32(gdcBuf + 0x894U) == FUXI_H16_GDC_CXY_FRONT_F32);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_CALIBRATION_GET, FUXI_H16_CH_REAR_TELE, gdcBuf, 0x1118U) ==
               FUXI_H16_RC_SUCCESS);
        assert(mockGetLe32(gdcBuf + 0x890U) == FUXI_H16_GDC_CX_TELE_F32 &&
               mockGetLe32(gdcBuf + 0x894U) == FUXI_H16_GDC_CY_TELE_F32);
        free(gdcBuf);

        /* P0 #5: 0x0208 SetMaxFrameRate preserves 0x0107 4:3 Photo mode (STILL_4_3_30) at 30fps,
         * and switches cleanly to VIDEO_16_9_60 when fps exceeds cur->max_fps (60fps)! */
        for (size_t ci = 0U; ci < 3U; ++ci) {
            const uint32_t ch = v57Chs[ci];
            const uint32_t st = v57Streams[ci];
            mockPutLe32(cmd + 0x0CU, 0U); /* cfg[0] -> QCOM_CAM_MODE_STILL_4_3_30 on Wide/Ultra/Front */
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->ch[ch].base_mode == QCOM_CAM_MODE_STILL_4_3_30);
            assert(qcom_camera_get_mode(st) == QCOM_CAM_MODE_STILL_4_3_30);

            mockPutLe32(cmd + 0x0CU, 30U << 8); /* 30 fps <= STILL_4_3_30 max_fps(30) -> MUST preserve 4:3! */
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SET_MAX_FRAMERATE, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->ch[ch].base_mode == QCOM_CAM_MODE_STILL_4_3_30);
            assert(ctrl->ch[ch].active_mode == QCOM_CAM_MODE_STILL_4_3_30);
            assert(qcom_camera_get_mode(st) == QCOM_CAM_MODE_STILL_4_3_30);

            mockPutLe32(cmd + 0x0CU, 60U << 8); /* 60 fps > 30 -> switches to VIDEO_16_9_60! */
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SET_MAX_FRAMERATE, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->ch[ch].base_mode == QCOM_CAM_MODE_VIDEO_16_9_60);
            assert(ctrl->ch[ch].active_mode == QCOM_CAM_MODE_VIDEO_16_9_60);
            assert(qcom_camera_get_mode(st) == QCOM_CAM_MODE_VIDEO_16_9_60);
        }

        /* P0 #1: fuxi_h16_ctrl_ch_wants_still() uses authentic 0x07 (STILL) / 0x13 (STILL_YCC), NOT 0x03 (RAW)! */
        ctrl->ch[0].still_pending_frames = 0U;
        ctrl->ch[0].capture_path = static_cast<uint8_t>(FUXI_H16_PATH_PREVIEW);
        assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_PRIMARY, nullptr, nullptr) == 0);
        assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_SECONDARY, nullptr, nullptr) == 0);
        assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_RAW, nullptr, nullptr) == 0);
        assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_STILL, nullptr, nullptr) == 1);
        assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_STILL_YCC, nullptr, nullptr) == 1);

        /* V57AP CopyVideoOutputConfigurations + Focus distance opcodes: 0x0b15 -> 0x0a46 & 0x07ae */
        uint8_t cmd0b15[0x54]{};
        mockPutLe32(cmd0b15 + 0x0CU, 4224U);
        mockPutLe32(cmd0b15 + 0x10U, 3024U);
        mockPutLe32(cmd0b15 + 0x38U, 1920U);
        mockPutLe32(cmd0b15 + 0x3CU, 1440U);
        mockPutLe32(cmd0b15 + 0x40U, FUXI_H16_F32_1_0);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_BES_OUTPUT_VALID_RECT, FUXI_H16_CH_REAR_WIDE,
                       cmd0b15, sizeof(cmd0b15)) == FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U);
        assert(mockGetLe32(cmd0b15 + 0x44U) == 0U && mockGetLe32(cmd0b15 + 0x48U) == 0U);
        assert(mockGetLe32(cmd0b15 + 0x4CU) == 1920U && mockGetLe32(cmd0b15 + 0x50U) == 1440U);

        /* Exact H16ISP GetGDCMaxStrength (0x24eba8048) sequence: pipe 0x0b15 rect into 0x0a46 +0x40..+0x4f, +0x08 = 0 */
        uint8_t cmd0a46[0x54]{};
        mockPutLe16(cmd0a46 + 0x04U, FUXI_CISP_CMD_GDC_MAX_STRENGTH_GET);
        mockPutLe32(cmd0a46 + 0x0CU, 4224U);
        mockPutLe32(cmd0a46 + 0x10U, 3024U);
        mockPutLe32(cmd0a46 + 0x38U, 1920U);
        mockPutLe32(cmd0a46 + 0x3CU, 1440U);
        memcpy(cmd0a46 + 0x40U, cmd0b15 + 0x44U, 16U);
        mockPutLe32(cmd0a46 + 0x50U, FUXI_H16_F32_1_0);
        uint16_t st0a46 = 0xFFFFU;
        assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, cmd0a46, sizeof(cmd0a46), &st0a46) == FUXI_H16_RC_SUCCESS);
        assert(st0a46 == FUXI_H16_CISP_STATUS_OK && ctrl->last_cmd_unhandled == 0U);
        assert(mockGetLe32(cmd0a46 + 0x50U) == 0x00000000U);
        assert(fuxi_h16_ctrl_send_command(ctrl, 2U, epoch, cmd0a46, 0x53U, &st0a46) == FUXI_H16_RC_BAD_ARGUMENT);

        /* 0x07ae GetAFMinimumObjectDistance (20 B) across Wide, Front, UltraWide */
        uint8_t cmd07ae[0x14]{};
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_MIN_OBJECT_DIST_GET, FUXI_H16_CH_REAR_WIDE,
                       cmd07ae, sizeof(cmd07ae)) == FUXI_H16_RC_SUCCESS);
        assert(ctrl->last_cmd_unhandled == 0U);
        assert(mockGetLe32(cmd07ae + 0x0CU) == static_cast<uint32_t>(FUXI_H16_MIN_FOCUS_DIST_WIDE_Q8));
        assert(mockGetLe32(cmd07ae + 0x10U) == static_cast<uint32_t>(FUXI_H16_MIN_FOCUS_DIST_WIDE_Q8));
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_MIN_OBJECT_DIST_GET, FUXI_H16_CH_REAR_WIDE,
                       cmd07ae, 0x13U) == FUXI_H16_RC_BAD_ARGUMENT);
    }

    assert(fuxi_h16_ctrl_power_off(ctrl) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_NO_POWER);

    free(ctrl);
    qcom_camera_set_completion_cb(nullptr, nullptr);
    qcom_camera_idle();
    qcom_camera_shutdown();
    joinAllHostWorkers();
    freeAllHostRegions();
    printf("PASS h16_protocol_host (V57AP protocol + 0x0122 HW dispatch + pure-HW zero-copy still)\n");
    return 0;
}
