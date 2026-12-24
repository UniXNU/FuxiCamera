/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FuxiAppleH16Abi.c - Pure-C ABI table and struct builders for AppleH16CamIn on Xiaomi 13 (fuxi).
 */
#include "FuxiAppleH16Abi.h"
#include <string.h>

#if defined(__APPLE__) && defined(__MACH__)
#define FUXI_H16_FWDATA __attribute__((section("__DATA,__firmware")))
#else
#define FUXI_H16_FWDATA
#endif

/* Exact 117-entry V57AP (24A446) AppleH16CamInUserClient dispatch dimensions. */
static const FuxiH16SelectorSpec kFuxiH16Selectors[FUXI_H16_SELECTOR_COUNT] FUXI_H16_FWDATA = {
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
    /*  34 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetPlatformID */
    /*  35 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetBoardType */
    /*  36 */ { 0U, 0U,                  1U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* GetNumChannels */
    /*  37 */ { 4U, 0U,                  0U, 0U,                  FUXI_H16_SEL_FLAG_NONE }, /* LoadDataFile */
    /*  38 */ { 0U, 968U,                0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  39 */ { 0U, 1144U,               0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
    /*  40 */ { 0U, 24U,                 0U, 0U,                  FUXI_H16_SEL_FLAG_NONE },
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
    /*  88 */ { 0U, 20U,                 0U, 60U,                 FUXI_H16_SEL_FLAG_UNSUPPORTED }, /* SecureStreamConfig (legacy off) */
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

static const uint8_t kChSensorMap[FUXI_H16_MAX_CHANNELS] FUXI_H16_FWDATA = {
    (uint8_t)QCOM_CAM_REAR_MAIN,  /* ch0: Rear Wide (IMX800) */
    (uint8_t)QCOM_CAM_REAR_TELE,  /* ch1: Rear Tele (S5K3K1) */
    (uint8_t)QCOM_CAM_FRONT,      /* ch2: Front (OV32C) */
    0xFFU,                        /* ch3: Front IR (absent) */
    (uint8_t)QCOM_CAM_REAR_ULTRA, /* ch4: Rear Ultra-Wide (OV13B10) */
    0xFFU,                        /* ch5: LiDAR (absent) */
};

static const uint8_t kChStreamMap[FUXI_H16_MAX_CHANNELS] FUXI_H16_FWDATA = {
    0U, 0U, 1U, 0U, 0U, 0U,
};

int fuxi_h16_channel_to_sensor(uint32_t ch, QcomCamSensorId *out_sensor, uint32_t *out_stream_idx)
{
    if (ch >= FUXI_H16_MAX_CHANNELS) {
        return 0;
    }
    const uint8_t raw = kChSensorMap[ch];
    if (raw == 0xFFU) {
        return 0;
    }
    const QcomCamSensorId sensor = (QcomCamSensorId)raw;
    const uint32_t stream = (uint32_t)kChStreamMap[ch];

    if (out_sensor != NULL) {
        *out_sensor = sensor;
    }
    if (out_stream_idx != NULL) {
        *out_stream_idx = stream;
    }
    return 1;
}

uint32_t fuxi_h16_channel_num_configs(uint32_t ch, uint32_t probed)
{
    if (probed == 0U || !fuxi_h16_channel_to_sensor(ch, NULL, NULL)) {
        return 0U;
    }
    return (uint32_t)QCOM_CAM_MODE_COUNT;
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

    const uint16_t id16 = (uint16_t)(chip_id & 0xFFFFU);
    out->valid     = 1U;
    out->sensor_id = id16 ? id16 : (uint16_t)(0x0800U + ch);
    out->field08   = 1U;
    out->field0a   = 1U;

    /* Encode deterministic serials grounded in verified chip ID & factory EEPROM AWB/AF words. */
    const uint16_t rg  = (eeprom != NULL && eeprom->awb_valid) ? eeprom->awb_rg_q10 : (uint16_t)(0x0200U + ch);
    const uint16_t bg  = (eeprom != NULL && eeprom->awb_valid) ? eeprom->awb_bg_q10 : (uint16_t)(0x0240U + ch);
    const uint16_t inf = (eeprom != NULL && eeprom->af_valid) ? eeprom->af_inf_dac : FUXI_VCM_DEFAULT_INF_DAC;
    const uint16_t mac = (eeprom != NULL && eeprom->af_valid) ? eeprom->af_macro_dac : FUXI_VCM_DEFAULT_MACRO_DAC;

    out->nvm_prefix[0] = (uint8_t)(id16 >> 8);
    out->nvm_prefix[1] = (uint8_t)(id16 & 0xFFU);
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
    out->sensor_sn[3] = (uint8_t)(id16 >> 8);
    out->sensor_sn[4] = (uint8_t)(id16 & 0xFFU);
    out->sensor_sn[5] = (uint8_t)(rg & 0xFFU);
    out->sensor_sn[6] = (uint8_t)(bg & 0xFFU);
    out->sensor_sn[7] = (uint8_t)(inf & 0xFFU);

    /* "FUXI-CHx-xxxx-xxxx" module serial string (null-terminated within 32B). */
    out->module_sn[0]  = 'F'; out->module_sn[1]  = 'U'; out->module_sn[2]  = 'X';
    out->module_sn[3]  = 'I'; out->module_sn[4]  = '-'; out->module_sn[5]  = 'C';
    out->module_sn[6]  = 'H'; out->module_sn[7]  = (char)('0' + ch);
    out->module_sn[8]  = '-';
    write_hex_u16(&out->module_sn[9], id16);
    out->module_sn[13] = '-';
    write_hex_u16(&out->module_sn[14], rg);
    out->module_sn[18] = '\0';

    /* "FXCAM0xxxx0000xxxx" (18 chars + NUL = 19 bytes). */
    out->camera_snum[0] = 'F'; out->camera_snum[1] = 'X'; out->camera_snum[2] = 'C';
    out->camera_snum[3] = 'A'; out->camera_snum[4] = 'M';
    out->camera_snum[5] = (char)('0' + ch);
    write_hex_u16(&out->camera_snum[6], id16);
    write_hex_u16(&out->camera_snum[10], rg);
    write_hex_u16(&out->camera_snum[14], bg);
    out->camera_snum[18] = '\0';

    /* Wide (IMX800) and Tele (S5K3K1) have verified AK7314 VCM actuators. */
    if (sid == QCOM_CAM_REAR_MAIN || sid == QCOM_CAM_REAR_TELE) {
        out->has_focus_actuator = 1U;
        out->focus_actuator_id  = (uint8_t)FUXI_VCM_AK7314_ADDR7;
    } else {
        out->has_focus_actuator = 0U;
        out->focus_actuator_id  = 0U;
    }
    return 1;
}

int fuxi_h16_fill_sensor_config(uint32_t ch, uint32_t cfg_idx, FuxiH16SensorConfig *out)
{
    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
    if (out == NULL || cfg_idx >= (uint32_t)QCOM_CAM_MODE_COUNT) {
        return 0;
    }
    if (!fuxi_h16_channel_to_sensor(ch, &sid, NULL)) {
        return 0;
    }
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(sid, (QcomCamModeId)cfg_idx);
    if (m == NULL) {
        return 0;
    }
    memset(out, 0, sizeof(*out));
    out->words[0] = cfg_idx;
    out->words[1] = m->raw_width;
    out->words[2] = m->raw_height;
    /* Q8 FPS format matching AppleH16CamIn SEL 28 bit-7 rounding at offset +0x0c (words[3]). */
    out->words[3] = m->max_fps << 8;
    out->words[4] = m->line_length_pclk;
    out->words[5] = m->frame_length_lines;
    return 1;
}

uint32_t fuxi_h16_build_pool_reply(uint32_t ch, FuxiH16PoolEntry *entries, uint32_t max_entries)
{
    if (entries == NULL || max_entries == 0U || ch >= FUXI_H16_MAX_CHANNELS) {
        return 0U;
    }
    static const uint16_t kPoolTypes[4] FUXI_H16_FWDATA = {
        FUXI_H16_POOL_TYPE_META,
        FUXI_H16_POOL_TYPE_VIDEO,
        FUXI_H16_POOL_TYPE_PREVIEW,
        FUXI_H16_POOL_TYPE_STILL_META,
    };
    const uint32_t count = max_entries < 4U ? max_entries : 4U;
    for (uint32_t i = 0U; i < count; ++i) {
        memset(&entries[i], 0, sizeof(entries[i]));
        entries[i].pool_type = kPoolTypes[i];
        entries[i].pool_id   = FUXI_H16_MAKE_POOL_ID(ch, kPoolTypes[i]);
    }
    return count;
}
