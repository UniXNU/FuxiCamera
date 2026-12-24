/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FuxiAppleH16Abi.h - Pure-C binary ABI definitions for the V57AP iOS 27 (24A446)
 * AppleH16CamIn / AppleH16CamInUserClient pure-kernel camera bridge.
 *
 * Every selector count, struct size, field offset, and CISP_CMD_* opcode matches the
 * verified V57AP 24A446 AppleH16CamIn user-client contract.
 */
#ifndef FUXI_APPLE_H16_ABI_H
#define FUXI_APPLE_H16_ABI_H

#include <stddef.h>
#include <stdint.h>
#include "QcomCamSensor.h"
#include "QcomCamFocus.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FUXI_H16_SELECTOR_COUNT        117U
#define FUXI_H16_MAX_CHANNELS          6U
#define FUXI_H16_VAR_STRUCT            0xFFFFFFFFU

/* Platform IDs from V57AP AppleH16CamIn platform table (overridable via h16-plat= boot-arg). */
#define FUXI_H16_PLATFORM_V57          0x0063U /* V57AP DeviceTree /arm-io/isp sensor-type */
#define FUXI_H16_PLATFORM_V57_PRO      0x0061U /* V57 Pro platform */
#define FUXI_H16_PLATFORM_16PRO        0x0045U /* 6-channel legacy non-Exclave Pro platform */
#define FUXI_H16_PLATFORM_15PRO        0x0042U /* 15 Pro platform */

/* Standard Apple H16 ISP channel indices -> Xiaomi 13 (fuxi) verified physical sensors. */
#define FUXI_H16_CH_REAR_WIDE          0U      /* 'rear' -> Sony IMX800 (0x0800, CSIPHY2) */
#define FUXI_H16_CH_REAR_TELE          1U      /* 'retl' -> Samsung S5K3K1 (0x30B1, CSIPHY1) */
#define FUXI_H16_CH_FRONT              2U      /* 'frnt'/'frsw' -> OmniVision OV32C (0x563243, CSIPHY4) */
#define FUXI_H16_CH_FIRC               3U      /* 'firc' -> Front IR / FaceID (absent on fuxi) */
#define FUXI_H16_CH_REAR_ULTRAWIDE     4U      /* 'resw' -> OmniVision OV13B10 (0x560D42, CSIPHY0) */
#define FUXI_H16_CH_LIDAR              5U      /* 'jspr' -> Jasper / LiDAR (absent on fuxi) */

/* Selector flags */
#define FUXI_H16_SEL_FLAG_NONE         0U
#define FUXI_H16_SEL_FLAG_ASYNC        (1U << 0)
#define FUXI_H16_SEL_FLAG_UNSUPPORTED  (1U << 1)

/* CISP_CMD reply status field (+0x06) */
#define FUXI_H16_CISP_STATUS_OK          0U
#define FUXI_H16_CISP_STATUS_ERROR       1U
#define FUXI_H16_CISP_STATUS_UNSUPPORTED 2U

/* Verified host -> ISP CISP_CMD_* opcodes */
enum FuxiH16CispOpcode {
    FUXI_CISP_CMD_START                     = 0x0000U,
    FUXI_CISP_CMD_STOP                      = 0x0001U,
    FUXI_CISP_CMD_SYS_INFO_GET              = 0x0003U,
    FUXI_CISP_CMD_PRINT_ENABLE              = 0x0004U,
    FUXI_CISP_CMD_SHMEM_POOL_REGISTER       = 0x0005U,
    FUXI_CISP_CMD_FW_VERSION_GET            = 0x0006U,
    FUXI_CISP_CMD_POOL_INIT                 = 0x0009U,
    FUXI_CISP_CMD_POWER_DOWN                = 0x0010U,
    FUXI_CISP_CMD_RPC_ENABLE                = 0x0013U,
    FUXI_CISP_CMD_SHMEM_CONFIG              = 0x001EU,
    FUXI_CISP_CMD_SUSPEND                   = 0x0021U,
    FUXI_CISP_CMD_FLICKER_SENSOR_SET        = 0x0024U,
    FUXI_CISP_CMD_TUNABLE_APPLY             = 0x0025U,
    FUXI_CISP_CMD_CED_DISABLE               = 0x0026U,
    FUXI_CISP_CMD_ALS_SENSOR_POWER_SET      = 0x0027U,
    FUXI_CISP_CMD_CH_START                  = 0x0100U,
    FUXI_CISP_CMD_CH_STOP                   = 0x0101U,
    FUXI_CISP_CMD_CH_BUFFER_RETURN          = 0x0104U,
    FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET      = 0x0106U,
    FUXI_CISP_CMD_CH_SET_CONFIG             = 0x0107U,
    FUXI_CISP_CMD_CH_INFO_GET               = 0x010DU,
    FUXI_CISP_CMD_CH_SET_FILE_LOAD          = 0x0111U,
    FUXI_CISP_CMD_PROCESS_RAW_RELEASE       = 0x0113U,
    FUXI_CISP_CMD_CH_BUFFER_POOL_IDS_GET    = 0x0116U,
    FUXI_CISP_CMD_CH_DATA_FILE_LOAD         = 0x0118U,
    FUXI_CISP_CMD_CH_PROPERTY_WRITE         = 0x0122U,
    FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY  = 0x0134U,
    FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET    = 0x0142U,
    FUXI_CISP_CMD_CH_DATA_FILE_MULTI_LOAD   = 0x0153U,
    FUXI_CISP_CMD_ROMEO_STATUS_GET          = 0x0168U,
    FUXI_CISP_CMD_CH_NVM_READ               = 0x0501U,
    FUXI_CISP_CMD_CH_SENSOR_BOOT            = 0x0523U,
    FUXI_CISP_CMD_PEARL_AUTH_061D           = 0x061DU,
    FUXI_CISP_CMD_ISP_VERSION_REV_GET       = 0x0632U,
    FUXI_CISP_CMD_CH_EXTRA_INFO_GET         = 0x0701U,
    FUXI_CISP_CMD_CH_FACE_EXTRINSICS        = 0x0D0EU,
    FUXI_CISP_CMD_SCALAR_200D               = 0x200DU,
    FUXI_CISP_CMD_IPC_ENDPOINT_SET2         = 0x300CU,
};

/* Buffer pool types reported by CISP_CMD 0x0116 */
#define FUXI_H16_POOL_TYPE_META             0U
#define FUXI_H16_POOL_TYPE_VIDEO            1U
#define FUXI_H16_POOL_TYPE_PREVIEW          2U
#define FUXI_H16_POOL_TYPE_STILL_META       8U

/* Stable pool IDs assigned per channel (ch * 16 + type) */
#define FUXI_H16_MAKE_POOL_ID(ch, ptype)    ((uint16_t)(((ch) << 4) | ((ptype) & 0x0FU)))
#define FUXI_H16_POOL_CH(pool_id)           (((uint32_t)(pool_id) >> 4) & 0x0FU)
#define FUXI_H16_POOL_TYPE(pool_id)         ((uint32_t)(pool_id) & 0x0FU)

/* Selector specification entry (exact V57AP dispatch dimensions) */
typedef struct FuxiH16SelectorSpec {
    uint32_t in_scalars;
    uint32_t in_struct_size;
    uint32_t out_scalars;
    uint32_t out_struct_size;
    uint32_t flags;
} FuxiH16SelectorSpec;

/* SEL 13: GetClockInfo (16 bytes) */
typedef struct FuxiH16ClockInfo {
    uint64_t mach_absolute;
    uint64_t continuous_delta;
} FuxiH16ClockInfo;

/* SEL 14: GetChannelInfo (156 bytes, exact V57AP layout at pChannels[ch] + 0x13ac) */
typedef struct __attribute__((packed)) FuxiH16ChannelInfo {
    uint32_t reserved0;         /* +0x00 */
    uint8_t  valid;             /* +0x04: MUST be 1 or SEL 14 returns 0xe00002e4 */
    uint8_t  pad5;              /* +0x05 */
    uint16_t sensor_id;         /* +0x06: sensor ID from 0x010d +0x20 */
    uint16_t field08;           /* +0x08 */
    uint16_t field0a;           /* +0x0a */
    uint8_t  pad0c[8];          /* +0x0c..0x13 */
    uint8_t  nvm_prefix[16];    /* +0x14..0x23: first 16B of sensor EEPROM NVM */
    uint8_t  sensor_sn[8];      /* +0x24..0x2b */
    char     module_sn[32];     /* +0x2c..0x4b */
    char     camera_snum[19];   /* +0x4c..0x5e */
    uint8_t  field5f;           /* +0x5f */
    uint32_t field60;           /* +0x60 */
    uint8_t  focus_actuator_id; /* +0x64 */
    uint8_t  pad65;             /* +0x65 */
    uint32_t field66;           /* +0x66 (unaligned in wire format) */
    uint16_t pad6a;             /* +0x6a */
    uint32_t has_focus_actuator;/* +0x6c */
    uint32_t field70;           /* +0x70 */
    uint16_t field74;           /* +0x74 */
    uint16_t pad76;             /* +0x76 */
    uint32_t field78;           /* +0x78 */
    uint32_t field7c;           /* +0x7c */
    int32_t  field80;           /* +0x80 */
    uint16_t field84;           /* +0x84 */
    uint16_t field86;           /* +0x86 */
    uint8_t  field88;           /* +0x88 */
    uint8_t  pad89[3];          /* +0x89..0x8b */
    uint32_t field8c[4];        /* +0x8c..0x9b */
} FuxiH16ChannelInfo;

/* SEL 15: GetISPInfo (24 bytes) */
typedef struct FuxiH16IspInfo {
    uint32_t total_buffers_sent;
    uint32_t total_buffers_returned;
    uint16_t reserved8;
    uint8_t  pearl_cam_present;
    uint8_t  reserved_b;
    uint32_t shmem_region1_size;
    uint32_t shmem_region0_size;
    uint8_t  flag18f;
    uint8_t  pad[3];
} FuxiH16IspInfo;

/* SEL 28: SensorConfig (212 bytes, opaque firmware struct copied from 0x0106 +0x10..+0xe3) */
typedef struct FuxiH16SensorConfig {
    uint32_t words[53];
} FuxiH16SensorConfig;

/* SEL 6: ISP_SendBuffers_gated item (56 bytes, array of 1..128 items) */
typedef struct FuxiH16SendBufferItem {
    uint64_t callback;          /* +0x00: userspace IOAsyncCallback64 */
    uint64_t refcon;            /* +0x08: userspace callback context */
    uint32_t surface_id;        /* +0x10: IOSurfaceID */
    uint32_t field14;           /* +0x14 */
    uint32_t field18;           /* +0x18 */
    uint32_t field1c;           /* +0x1c */
    uint32_t pool_id;           /* +0x20: buffer pool ID */
    uint32_t pad24;             /* +0x24 */
    uint64_t kernel_surface_ptr;/* +0x28: 0 from userspace */
    uint32_t flags;             /* +0x30 */
    uint32_t pad34;             /* +0x34 */
} FuxiH16SendBufferItem;

/* SEL 10: CISP_CMD header (8 bytes, bidirectional in-place) */
typedef struct FuxiH16CispCmdHeader {
    uint32_t reserved0;         /* +0x00 */
    uint16_t opcode;            /* +0x04 */
    uint16_t status;            /* +0x06 */
} FuxiH16CispCmdHeader;

/* CISP_CMD 0x0116 pool ID descriptor (32 bytes each, starting at reply +0x10) */
typedef struct FuxiH16PoolEntry {
    uint16_t pool_type;         /* +0x00: 0=meta, 1=video, 2=preview, 8=stillMeta */
    uint16_t pool_id;           /* +0x02 */
    uint32_t words[7];          /* +0x04..0x1f */
} FuxiH16PoolEntry;

#ifdef __cplusplus
#define FUXI_H16_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#else
#define FUXI_H16_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16ClockInfo) == 16U, "FuxiH16ClockInfo must be 16 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16ChannelInfo) == 156U, "FuxiH16ChannelInfo must be 156 bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, valid) == 0x04U, "ChannelInfo.valid offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, sensor_id) == 0x06U, "ChannelInfo.sensor_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, nvm_prefix) == 0x14U, "ChannelInfo.nvm_prefix offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, sensor_sn) == 0x24U, "ChannelInfo.sensor_sn offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, module_sn) == 0x2CU, "ChannelInfo.module_sn offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, camera_snum) == 0x4CU, "ChannelInfo.camera_snum offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, focus_actuator_id) == 0x64U, "ChannelInfo.focus_actuator_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field66) == 0x66U, "ChannelInfo.field66 offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, has_focus_actuator) == 0x6CU, "ChannelInfo.has_focus_actuator offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16ChannelInfo, field8c) == 0x8CU, "ChannelInfo.field8c offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16IspInfo) == 24U, "FuxiH16IspInfo must be 24 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16SensorConfig) == 212U, "FuxiH16SensorConfig must be 212 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16SendBufferItem) == 56U, "FuxiH16SendBufferItem must be 56 bytes");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, surface_id) == 0x10U, "SendBufferItem.surface_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, pool_id) == 0x20U, "SendBufferItem.pool_id offset");
FUXI_H16_STATIC_ASSERT(offsetof(FuxiH16SendBufferItem, flags) == 0x30U, "SendBufferItem.flags offset");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16CispCmdHeader) == 8U, "FuxiH16CispCmdHeader must be 8 bytes");
FUXI_H16_STATIC_ASSERT(sizeof(FuxiH16PoolEntry) == 32U, "FuxiH16PoolEntry must be 32 bytes");

/* Pure-C ABI helpers (tested on host with ASan+UBSan and linked into kernel). */
const FuxiH16SelectorSpec *fuxi_h16_selector_spec(uint32_t selector);

/* Map H16 channel (0..5) to Xiaomi 13 physical sensor + active stream slot (0=rear, 1=front).
 * Returns 1 if the channel corresponds to a physical sensor on Xiaomi 13, 0 otherwise. */
int fuxi_h16_channel_to_sensor(uint32_t ch, QcomCamSensorId *out_sensor, uint32_t *out_stream_idx);

/* Populate 156-byte SEL 14 FuxiH16ChannelInfo from verified sensor chip ID & EEPROM data.
 * Returns 1 if channel is present and populated (valid=1), 0 if absent. */
int fuxi_h16_fill_channel_info(uint32_t ch, uint32_t probed, uint32_t chip_id,
                               const QcomCamEepromCal *eeprom, FuxiH16ChannelInfo *out);

/* Populate 212-byte SEL 28 FuxiH16SensorConfig for a channel and config index (0..3).
 * Returns 1 on success, 0 if channel or config index is out of range. */
int fuxi_h16_fill_sensor_config(uint32_t ch, uint32_t cfg_idx, FuxiH16SensorConfig *out);

/* Populate CISP_CMD 0x0116 buffer pool ID reply payload (up to max_entries).
 * Returns the number of pool entries written. */
uint32_t fuxi_h16_build_pool_reply(uint32_t ch, FuxiH16PoolEntry *entries, uint32_t max_entries);

/* Return number of supported sensor configs for channel ch (4 for physical sensors, 0 for absent). */
uint32_t fuxi_h16_channel_num_configs(uint32_t ch, uint32_t probed);

/* Map Apple H16 platform ID to verified V57AP ISP (version, revision) pair. */
void fuxi_h16_platform_isp_ver_rev(uint32_t plat_id, uint32_t *out_ver, uint32_t *out_rev);

/* Populate 72-byte CISP_CMD 0x0142 / SEL 102 LSC polynomial reply (identity curve).
 * Returns 1 if channel is probed and cfg_idx < QCOM_CAM_MODE_COUNT, 0 otherwise. */
int fuxi_h16_fill_lsc_poly(uint32_t ch, uint32_t cfg_idx, uint32_t probed, uint8_t out_72[72]);

/* Populate CISP_CMD 0x010d (CH_INFO_GET) bidirectional command buffer (>= 400B).
 * Zeroes buf[12..size] first; absent channels keep STATUS_OK with numConfigs=0 at +0x60. */
uint16_t fuxi_h16_fill_ch_info_cmd(uint32_t ch, uint32_t probed, uint32_t chip_id,
                                   const QcomCamEepromCal *eeprom, uint8_t *buf, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* FUXI_APPLE_H16_ABI_H */
