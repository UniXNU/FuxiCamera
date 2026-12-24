// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * FuxiAppleH16CamIn.cpp - Pure-kernel AppleH16CamIn + AppleH16CamInUserClient bridge
 * for Xiaomi 13 (fuxi, SM8550) on V57AP iOS 27 (24A446).
 *
 * Architecture:
 *   - Subclasses built-in XNU IOService and IOUserClient directly (zero external kext vtable
 *     patching; late OSMetaClass registration via strip_mod_init(), matching QcomPmicFlashService).
 *   - Attaches to IODeviceTree:/arm-io/isp (IOService nub) and registers as "AppleH16CamIn"
 *     with IOUserClientClass = "AppleH16CamInUserClient".
 *   - Operates in clean legacy non-Exclave mode (SEL 91 = 0, SEL 92 = 0, SEL 88 = Unsupported,
 *     SEL 89 = Error), so cameracaptured / H16ISPServices uses standard IOSurface submission
 *     (SEL 81/82 + SEL 6 + IOUserClient::sendAsyncResult64).
 *   - Backed directly by QcomCameraDarwin (Titan 780 CAMSS + IMX800/OV13B10/S5K3K1/OV32C)
 *     and weak QcomPmicFlash (PM8550 MVFLASH) with zero extra userspace daemons.
 */
#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)

#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
#include "FuxiAppleH16Abi.h"
#include "FuxiAppleH16CamIn.h"
#include "QcomCameraDarwin.h"

extern kmod_info_t g_kernel_kmod_info;
void fuxi_apple_h16_camin_static_init(void) __asm__("__GLOBAL__sub_I_FuxiAppleH16CamIn.cpp");

extern uint64_t mach_absolute_time(void);
extern uint64_t mach_continuous_time(void);
extern void     flush_dcache64(addr64_t addr, unsigned count, int phys);
extern void     proc_selfname(char *buf, int size);

/* Bound from com.apple.iokit.IOSurface via board legacy-display ABI fixture. */
extern OSObject *native_legacy_surface_lookup(OSObject *root, uint32_t surface_id, task_t task);
extern IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface);
extern uint64_t native_legacy_surface_width(OSObject *surface);
extern uint64_t native_legacy_surface_height(OSObject *surface);
extern uint64_t native_legacy_surface_stride(OSObject *surface);
extern uint32_t native_legacy_surface_format(OSObject *surface);
extern uint32_t native_legacy_surface_planes(OSObject *surface);

/* Optional V57AP planar IOSurface getters (strong bindings supplied by board fixture when present).
 * Weak definitions returning 0 keep arm64e static kernel links clean when bindings are absent,
 * while strong symbols in the board fixture override them cleanly. */
__attribute__((weak, noinline)) uint64_t fuxi_surface_plane_offset(OSObject *surface, uint32_t plane)
{
    (void)surface;
    (void)plane;
    return 0ULL;
}
__attribute__((weak, noinline)) uint64_t fuxi_surface_plane_stride(OSObject *surface, uint32_t plane)
{
    (void)surface;
    (void)plane;
    return 0ULL;
}
__attribute__((weak, noinline)) uint64_t fuxi_surface_plane_width(OSObject *surface, uint32_t plane)
{
    (void)surface;
    (void)plane;
    return 0ULL;
}
__attribute__((weak, noinline)) uint64_t fuxi_surface_plane_height(OSObject *surface, uint32_t plane)
{
    (void)surface;
    (void)plane;
    return 0ULL;
}
__attribute__((weak, noinline)) uint64_t fuxi_surface_plane_size(OSObject *surface, uint32_t plane)
{
    (void)surface;
    (void)plane;
    return 0ULL;
}

/* Optional weak hooks into QcomPmicFlash (PM8550 MVFLASH). */
bool qcom_pmic_flash_available(void) __attribute__((weak_import));
int  qcom_pmic_flash_set_torch(uint32_t level_milli) __attribute__((weak_import));
int  qcom_pmic_flash_set_torch_cct(uint32_t level_milli, uint32_t warm_permille) __attribute__((weak_import));
int  qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms) __attribute__((weak_import));
int  qcom_pmic_flash_off(void) __attribute__((weak_import));

volatile int32_t native_h16_stats[16];
}

class AppleH16CamIn;
class AppleH16CamInUserClient;

/* Thin accessor for IOUserClient protected static async helpers. */
struct H16AsyncHelper : public IOUserClient {
    static void setRef(OSAsyncReference64 ref, mach_port_t wake,
                       mach_vm_address_t cb, io_user_reference_t refcon) {
        IOUserClient::setAsyncReference64(ref, wake, cb, refcon);
    }
    static IOReturn sendResult(OSAsyncReference64 ref, IOReturn status,
                               io_user_reference_t *args, UInt32 count) {
        return IOUserClient::sendAsyncResult64(ref, status, args, count);
    }
};

namespace {

constexpr uint32_t kPreMapCap       = 256U;
constexpr uint32_t kPendingBufCap   = 128U;
constexpr uint32_t kMaxSendItems    = 128U;
constexpr uint32_t kMaxCmdBytes     = 8192U;
constexpr uint32_t kMaxLogCmds      = 512U;
constexpr uint32_t kMaxLogSels      = 512U;
constexpr uint32_t kMaxLogBufs      = 96U;

constexpr uint32_t kFmt420f         = 0x34323066U; /* '420f' NV12 full-range */
constexpr uint32_t kFmt420v         = 0x34323076U; /* '420v' NV12 video-range */
constexpr uint32_t kFmtBgra         = 0x42475241U; /* 'BGRA' */

inline bool isRaw10Format(uint32_t fmt)
{
    return fmt == 0x62703130U /* 'bp10' */ ||
           fmt == 0x52473130U /* 'RG10' */ ||
           fmt == 0x42473130U /* 'BG10' */ ||
           fmt == 0x47423130U /* 'GB10' */ ||
           fmt == 0x47523130U /* 'GR10' */ ||
           fmt == 0x62313072U /* 'b10r' */ ||
           fmt == 0x62313067U /* 'b10g' */ ||
           fmt == 0x62313062U /* 'b10b' */ ||
           fmt == 0x72313062U /* 'r10b' */ ||
           fmt == 0x72676734U /* 'rgg4' */ ||
           fmt == 0x67726234U /* 'grb4' */ ||
           fmt == 0x67627234U /* 'gbr4' */ ||
           fmt == 0x62676734U /* 'bgg4' */;
}

struct PreMappedSurface {
    bool      in_use;
    uint32_t  surface_id;
    task_t    owner_task;
    OSObject *surface; /* +1 retained */
};

struct QueuedBuffer {
    bool                     valid;
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 surface_id;
    uint32_t                 pool_id;
    uint32_t                 flags;
    uint32_t                 channel;
    bool                     is_premapped;
    OSObject                *surface; /* +1 retained when !is_premapped; borrowed when premapped */
    OSAsyncReference64       async_ref;
};

AppleH16CamIn *volatile gH16Service = nullptr;

inline bool clientHasCameraAccess(task_t task)
{
    if (!task) return false;
    if (IOUserClient::clientHasPrivilege(task, kIOClientPrivilegeAdministrator) == kIOReturnSuccess) {
        return true;
    }
    OSObject *ent = IOUserClient::copyClientEntitlement(task, "com.apple.camera.iokit-user-access");
    const bool ok = (ent == kOSBooleanTrue);
    OSSafeReleaseNULL(ent);
    return ok;
}

inline uint32_t classifyClientProc(const char *name)
{
    if (!name || !name[0]) return 0U;
    if (strcmp(name, "h16isp") == 0) return 1U;
    if (strcmp(name, "mediaserverd") == 0 || strcmp(name, "cameracaptured") == 0) return 2U;
    if (strcmp(name, "appleh16camerad") == 0 ||
        strcmp(name, "appleh16darwincamerad") == 0 ||
        strcmp(name, "dietappleh16camerad") == 0) {
        return 3U;
    }
    return 0U;
}

IOReturn readArgsStructIn(const IOExternalMethodArguments *args, void *dst, uint32_t max_bytes, uint32_t *out_bytes)
{
    if (!args || !dst || !out_bytes) return kIOReturnBadArgument;
    if (args->structureInput && args->structureInputSize > 0U) {
        const uint32_t n = args->structureInputSize;
        if (n > max_bytes) return kIOReturnBadArgument;
        memcpy(dst, args->structureInput, n);
        *out_bytes = n;
        return kIOReturnSuccess;
    }
    if (args->structureInputDescriptor) {
        const IOByteCount len = args->structureInputDescriptor->getLength();
        if (len == 0U || len > max_bytes) return kIOReturnBadArgument;
        IOReturn pr = args->structureInputDescriptor->prepare(kIODirectionOut);
        if (pr != kIOReturnSuccess) return pr;
        const IOByteCount got = args->structureInputDescriptor->readBytes(0U, dst, len);
        args->structureInputDescriptor->complete(kIODirectionOut);
        if (got != len) return kIOReturnIOError;
        *out_bytes = static_cast<uint32_t>(len);
        return kIOReturnSuccess;
    }
    *out_bytes = 0U;
    return kIOReturnBadArgument;
}

IOReturn writeArgsStructOut(IOExternalMethodArguments *args, const void *src, uint32_t bytes)
{
    if (!args || !src) return kIOReturnBadArgument;
    if (args->structureOutput && args->structureOutputSize >= bytes) {
        memcpy(args->structureOutput, src, bytes);
        args->structureOutputSize = bytes;
        return kIOReturnSuccess;
    }
    if (args->structureOutputDescriptor) {
        const IOByteCount len = args->structureOutputDescriptor->getLength();
        if (len < bytes) return kIOReturnBadArgument;
        IOReturn pr = args->structureOutputDescriptor->prepare(kIODirectionIn);
        if (pr != kIOReturnSuccess) return pr;
        const IOByteCount wrote = args->structureOutputDescriptor->writeBytes(0U, src, bytes);
        args->structureOutputDescriptor->complete(kIODirectionIn);
        if (wrote != bytes) return kIOReturnIOError;
        args->structureOutputDescriptorSize = bytes;
        return kIOReturnSuccess;
    }
    return kIOReturnBadArgument;
}

void setCStringDataProp(IORegistryEntry *entry, const char *key, const void *bytes, uint32_t len)
{
    if (!entry || !key || !bytes || len == 0U) return;
    if (OSData *d = OSData::withBytes(bytes, len)) {
        entry->setProperty(key, d);
        d->release();
    }
}

/* Fill a locked IOSurface with live camera pixels (NV12, BGRA, RAW10) or frame metadata. */
bool fillSurfaceBuffer(OSObject *surface, uint32_t stream_idx, bool is_meta,
                       uint32_t frame_seq, uint32_t *last_seq_io)
{
    if (!surface) return false;
    IOMemoryDescriptor *md = native_legacy_surface_descriptor(surface);
    if (!md) return false;

    const IOByteCount total_bytes = md->getLength();
    if (total_bytes == 0U || total_bytes > (64ULL << 20)) return false;

    IOMemoryMap *map = md->map(kIOMapAnywhere);
    if (!map) return false;

    uint8_t *va = reinterpret_cast<uint8_t *>(map->getVirtualAddress());
    const IOByteCount map_len = map->getLength();
    if (!va || map_len == 0U) {
        map->release();
        return false;
    }

    bool filled = false;
    if (is_meta) {
        const size_t clear_n = map_len < 4096U ? static_cast<size_t>(map_len) : 4096U;
        memset(va, 0, clear_n);
        if (map_len >= 16U) {
            const uint64_t pts = mach_continuous_time();
            memcpy(va + 0U, &pts, sizeof(pts));
            memcpy(va + 8U, &frame_seq, sizeof(frame_seq));
        }
        QcomCameraStreamTelemetry tel{};
        if (qcom_camera_get_stream_telemetry(stream_idx, &tel) == 0 &&
            map_len >= (16U + sizeof(tel))) {
            memcpy(va + 16U, &tel, sizeof(tel));
        }
        filled = true;
    } else {
        const uint32_t w      = static_cast<uint32_t>(native_legacy_surface_width(surface));
        const uint32_t h      = static_cast<uint32_t>(native_legacy_surface_height(surface));
        const uint32_t stride = static_cast<uint32_t>(native_legacy_surface_stride(surface));
        const uint32_t fmt    = native_legacy_surface_format(surface);
        const uint32_t planes = native_legacy_surface_planes(surface);

        if (w >= 64U && h >= 64U && w <= 4384U && h <= 3072U) {
            if (fmt == kFmtBgra && planes <= 1U) {
                const uint32_t bgra_stride = (stride != 0U) ? stride : (w * 4U);
                if (bgra_stride >= w * 4U &&
                    static_cast<uint64_t>(bgra_stride) * static_cast<uint64_t>(h) <= map_len) {
                    filled = (qcom_camera_grab_bgra_strided(
                                  stream_idx, va, bgra_stride, w, h, last_seq_io, 40U) >= 0);
                }
            } else if (fmt == kFmt420f || fmt == kFmt420v || planes == 2U) {
                uint64_t p0_off = 0ULL;
                uint64_t p0_str = 0ULL;
                uint64_t p0_w   = 0ULL;
                uint64_t p0_h   = 0ULL;
                uint64_t p0_sz  = 0ULL;
                uint64_t p1_off = 0ULL;
                uint64_t p1_str = 0ULL;
                uint64_t p1_h   = 0ULL;
                uint64_t p1_sz  = 0ULL;

                if (planes >= 2U) {
                    p0_off = fuxi_surface_plane_offset(surface, 0U);
                    p0_str = fuxi_surface_plane_stride(surface, 0U);
                    p0_w   = fuxi_surface_plane_width(surface, 0U);
                    p0_h   = fuxi_surface_plane_height(surface, 0U);
                    p0_sz  = fuxi_surface_plane_size(surface, 0U);
                    p1_off = fuxi_surface_plane_offset(surface, 1U);
                    p1_str = fuxi_surface_plane_stride(surface, 1U);
                    p1_h   = fuxi_surface_plane_height(surface, 1U);
                    p1_sz  = fuxi_surface_plane_size(surface, 1U);
                }

                const uint32_t dst_w = (p0_w >= 64ULL && p0_w <= 4384ULL) ? static_cast<uint32_t>(p0_w) : w;
                const uint32_t dst_h = (p0_h >= 64ULL && p0_h <= 3072ULL) ? static_cast<uint32_t>(p0_h) : h;
                const uint32_t fallback_stride = (stride != 0U) ? stride : dst_w;
                const uint32_t y_stride  = (p0_str >= dst_w && p0_str <= 0xFFFFFFFFULL)
                                               ? static_cast<uint32_t>(p0_str)
                                               : fallback_stride;
                const uint32_t uv_stride = (p1_str >= dst_w && p1_str <= 0xFFFFFFFFULL)
                                               ? static_cast<uint32_t>(p1_str)
                                               : y_stride;
                const uint64_t y_off  = (planes >= 2U && p0_str != 0ULL) ? p0_off : 0ULL;
                const uint64_t uv_off = (planes >= 2U && p1_off != 0ULL)
                                            ? p1_off
                                            : (y_off + static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(dst_h));
                const uint64_t y_bytes  = static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(dst_h);
                const uint64_t uv_bytes = static_cast<uint64_t>(uv_stride) * static_cast<uint64_t>(dst_h / 2U);
                const bool even_dims = ((dst_w & 1U) == 0U) && ((dst_h & 1U) == 0U);
                const bool y_ok  = (y_stride >= dst_w) &&
                                   (y_off <= map_len) && (y_bytes <= map_len - y_off) &&
                                   (p0_sz == 0ULL || y_bytes <= p0_sz);
                const bool uv_ok = (uv_stride >= dst_w) &&
                                   (uv_off <= map_len) && (uv_bytes <= map_len - uv_off) &&
                                   (p1_sz == 0ULL || uv_bytes <= p1_sz) &&
                                   (p1_h == 0ULL || p1_h >= (dst_h / 2U));

                if (even_dims && y_ok && uv_ok) {
                    (void)qcom_camera_set_color_space(stream_idx, 1, (fmt == kFmt420f) ? 1 : 0);
                    filled = (qcom_camera_grab_nv12_strided(
                                  stream_idx,
                                  va + y_off, y_stride,
                                  va + uv_off, uv_stride,
                                  dst_w, dst_h, last_seq_io, 40U) >= 0);
                }
            } else if (isRaw10Format(fmt)) {
                const uint32_t min_raw_stride = ((w + 3U) / 4U) * 5U;
                const uint32_t raw_stride = (stride != 0U) ? stride : min_raw_stride;
                if (raw_stride >= min_raw_stride) {
                    filled = (qcom_camera_copy_raw10(
                                  stream_idx, va, raw_stride, h,
                                  static_cast<size_t>(map_len)) == 0);
                }
            }
        }
    }

    flush_dcache64(reinterpret_cast<addr64_t>(va),
                   static_cast<unsigned>(map_len > 0xFFFFFFFFULL ? 0xFFFFFFFFU : map_len), 0);
    map->release();
    return filled;
}

}  // namespace

class AppleH16CamIn : public IOService {
    OSDeclareDefaultStructors(AppleH16CamIn)

    friend class AppleH16CamInUserClient;

    IOLock   *fLock = nullptr;
    OSObject *fSurfaceRoot = nullptr;
    uint32_t  fPlatformID = FUXI_H16_PLATFORM_V57;
    uint32_t  fIspVersion = 0x12U;
    uint32_t  fIspRevision = 0x18AU;
    uint32_t  fBoardType = 1U;
    uint32_t  fNumChannels = FUXI_H16_MAX_CHANNELS;
    bool      fTeleEnabled = true;

    bool      fFirmwareLoaded = true;
    bool      fStrobeState = false;
    bool      fLidarState = false;
    bool      fPoweredOn = false;
    uint32_t  fPowerRefCount = 0U;
    uint32_t  fPowerUpCount = 0U;
    uint64_t  fPowerOnTimeNs = 0ULL;

    uint32_t  fActiveSensorMask = 0U;
    uint32_t  fStreamingMask = 0U;
    uint32_t  fReservedMask = 0U;
    uint32_t  fSelectedConfig[FUXI_H16_MAX_CHANNELS]{};
    uint32_t  fSetfileSize[FUXI_H16_MAX_CHANNELS]{};
    uint64_t  fStreamStartAbs[FUXI_H16_MAX_CHANNELS]{};
    uint64_t  fStreamTotalAbs[FUXI_H16_MAX_CHANNELS]{};
    uint32_t  fFaceExtrinsics[3]{};

    uint32_t  fTotalBufsSent = 0U;
    uint32_t  fTotalBufsReturned = 0U;
    uint32_t  fLogCmdCount = 0U;
    uint32_t  fLogSelCount = 0U;
    uint32_t  fLogBufCount = 0U;

    PreMappedSurface *fPreMapped = nullptr;
    QueuedBuffer     *fQueue = nullptr;
    uint32_t         fQueueHead = 0U;
    uint32_t         fQueueTail = 0U;
    uint32_t         fQueueCount = 0U;

    bool             fPumpStop = false;
    bool             fPumpStarted = false;
    uint32_t         fPumpSeq[QCOM_CAM_ACTIVE_STREAMS]{};
    uint32_t         fPumpFrameCount = 0U;

    static void pumpThreadEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "fuxi-h16-pump");
        static_cast<AppleH16CamIn *>(arg)->pumpLoop();
        thread_terminate(current_thread());
    }

    void wakePumpLocked() {
        thread_wakeup(static_cast<event_t>(&fQueueCount));
    }

    void resolveSurfaceRoot() {
        if (fSurfaceRoot) return;
        OSDictionary *matching = OSDictionary::withCapacity(1);
        const OSObject *names[2] = {
            OSString::withCString("IOCoreSurfaceRoot"),
            OSString::withCString("IOSurfaceRoot"),
        };
        OSArray *list = (names[0] && names[1]) ? OSArray::withObjects(names, 2) : nullptr;
        if (matching && list && matching->setObject(gIONameMatchKey, list)) {
            IOService *svc = IOService::waitForMatchingService(matching, 5000000000ULL);
            fSurfaceRoot = svc;
            native_h16_stats[15] = (svc != nullptr) ? 1 : 0;
        }
        OSSafeReleaseNULL(list);
        OSSafeReleaseNULL(matching);
        for (const OSObject *n : names) {
            if (n) n->release();
        }
    }

    bool channelProbed(uint32_t ch, uint32_t *out_chip_id) const {
        QcomCameraInfo info{};
        qcom_camera_get_info(&info);
        switch (ch) {
        case FUXI_H16_CH_REAR_WIDE:
            if (out_chip_id) *out_chip_id = info.rear_chip_id;
            return info.rear_probed != 0U;
        case FUXI_H16_CH_REAR_TELE:
            if (!fTeleEnabled) {
                if (out_chip_id) *out_chip_id = 0U;
                return false;
            }
            if (out_chip_id) *out_chip_id = info.tele_chip_id;
            return info.tele_probed != 0U;
        case FUXI_H16_CH_FRONT:
            if (out_chip_id) *out_chip_id = info.front_chip_id;
            return info.front_probed != 0U;
        case FUXI_H16_CH_REAR_ULTRAWIDE:
            if (out_chip_id) *out_chip_id = info.ultra_chip_id;
            return info.ultra_probed != 0U;
        default:
            if (out_chip_id) *out_chip_id = 0U;
            return false;
        }
    }

    void publishChannelProperties() {
        QcomCameraInfo info{};
        qcom_camera_get_info(&info);

        struct ChPropMap {
            uint32_t    ch;
            const char *snum_key;
            const char *mod_sn_key;
            const char *act_key;
        };
        static const ChPropMap kMaps[4] = {
            { FUXI_H16_CH_REAR_WIDE,      "BackCameraSNUM",          "BackCameraModuleSerialNumString",          "BackCameraModuleFocusActuatorID" },
            { FUXI_H16_CH_REAR_TELE,      "BackTeleCameraSNUM",      "BackTeleCameraModuleSerialNumString",      "BackTeleCameraModuleFocusActuatorID" },
            { FUXI_H16_CH_FRONT,          nullptr,                   "FrontCameraModuleSerialNumString",         "FrontCameraModuleFocusActuatorID" },
            { FUXI_H16_CH_REAR_ULTRAWIDE, "BackSuperWideCameraSNUM", "BackSuperWideCameraModuleSerialNumString", "BackSuperWideCameraModuleFocusActuatorID" },
        };

        for (unsigned i = 0; i < 4U; ++i) {
            uint32_t chip_id = 0U;
            const bool ok = channelProbed(kMaps[i].ch, &chip_id);
            if (!ok) continue;

            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            (void)fuxi_h16_channel_to_sensor(kMaps[i].ch, &sid, nullptr);
            QcomCamEepromCal cal{};
            const bool has_cal = (qcom_camera_get_eeprom(sid, &cal) == 0);

            FuxiH16ChannelInfo ci{};
            if (!fuxi_h16_fill_channel_info(kMaps[i].ch, 1U, chip_id, has_cal ? &cal : nullptr, &ci)) {
                continue;
            }
            if (kMaps[i].snum_key) {
                setProperty(kMaps[i].snum_key, ci.camera_snum);
            }
            if (kMaps[i].mod_sn_key) {
                setProperty(kMaps[i].mod_sn_key, ci.module_sn);
            }
            if (kMaps[i].act_key && ci.has_focus_actuator) {
                setProperty(kMaps[i].act_key, ci.focus_actuator_id, 8);
            }
        }
        /* Match AppleH16CamIn behavior when FaceID IR sensor is absent. */
        setProperty("FrontIRStructuredLightProjectorSerialNumString", "XXXXXXXX");
    }

    OSObject *findPreMappedLocked(uint32_t surface_id, task_t task) const {
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                return fPreMapped[i].surface;
            }
        }
        return nullptr;
    }

    IOReturn preMapSurface(uint32_t surface_id, task_t task) {
        if (surface_id == 0U || !task) return kIOReturnBadArgument;
        resolveSurfaceRoot();
        if (!fSurfaceRoot) return kIOReturnNotReady;

        IOLockLock(fLock);
        if (findPreMappedLocked(surface_id, task) != nullptr) {
            IOLockUnlock(fLock);
            return kIOReturnSuccess;
        }
        IOLockUnlock(fLock);

        OSObject *surf = native_legacy_surface_lookup(fSurfaceRoot, surface_id, task);
        if (!surf) return kIOReturnBadArgument;

        IOLockLock(fLock);
        int free_slot = -1;
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                IOLockUnlock(fLock);
                surf->release();
                return kIOReturnSuccess;
            }
            if (!fPreMapped[i].in_use && free_slot < 0) {
                free_slot = static_cast<int>(i);
            }
        }
        if (free_slot < 0) {
            IOLockUnlock(fLock);
            surf->release();
            return kIOReturnNoResources;
        }
        fPreMapped[free_slot].in_use = true;
        fPreMapped[free_slot].surface_id = surface_id;
        fPreMapped[free_slot].owner_task = task;
        fPreMapped[free_slot].surface = surf;
        __atomic_add_fetch(&native_h16_stats[10], 1, __ATOMIC_RELAXED);
        IOLockUnlock(fLock);
        return kIOReturnSuccess;
    }

    IOReturn releasePreMappedSurface(uint32_t surface_id, task_t task) {
        OSObject *to_release = nullptr;
        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                to_release = fPreMapped[i].surface;
                fPreMapped[i].in_use = false;
                fPreMapped[i].surface_id = 0U;
                fPreMapped[i].owner_task = nullptr;
                fPreMapped[i].surface = nullptr;
                break;
            }
        }
        IOLockUnlock(fLock);
        if (to_release) {
            to_release->release();
        }
        return kIOReturnSuccess;
    }

    void cleanupClientResources(AppleH16CamInUserClient *client, task_t task) {
        for (;;) {
            OSObject *batch[16]{};
            uint32_t batch_n = 0U;

            IOLockLock(fLock);
            for (uint32_t i = 0U; i < kPreMapCap && batch_n < 16U; ++i) {
                if (fPreMapped[i].in_use && fPreMapped[i].owner_task == task) {
                    if (fPreMapped[i].surface) {
                        batch[batch_n++] = fPreMapped[i].surface;
                    }
                    fPreMapped[i].in_use = false;
                    fPreMapped[i].surface_id = 0U;
                    fPreMapped[i].owner_task = nullptr;
                    fPreMapped[i].surface = nullptr;
                }
            }
            for (uint32_t i = 0U; i < kPendingBufCap && batch_n < 16U; ++i) {
                if (fQueue[i].valid && fQueue[i].owner == client) {
                    if (!fQueue[i].is_premapped && fQueue[i].surface) {
                        batch[batch_n++] = fQueue[i].surface;
                    }
                    fQueue[i].valid = false;
                    fQueue[i].surface = nullptr;
                    fQueue[i].owner = nullptr;
                }
            }
            IOLockUnlock(fLock);

            if (batch_n == 0U) break;
            for (uint32_t i = 0U; i < batch_n; ++i) {
                batch[i]->release();
            }
        }
    }

    void flushChannelBuffers(uint32_t ch, IOReturn status) {
        for (uint32_t iter = 0U; iter < kPendingBufCap; ++iter) {
            QueuedBuffer one{};
            bool found = false;

            IOLockLock(fLock);
            for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
                if (fQueue[i].valid && (ch == 0xFFFFFFFFU || fQueue[i].channel == ch)) {
                    one = fQueue[i];
                    fQueue[i].valid = false;
                    fQueue[i].surface = nullptr;
                    fQueue[i].owner = nullptr;
                    found = true;
                    break;
                }
            }
            IOLockUnlock(fLock);

            if (!found) break;
            io_user_reference_t args[4] = { 0ULL, 0ULL, one.surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(one.async_ref, status, args, 3U);
            if (!one.is_premapped && one.surface) {
                one.surface->release();
            }
            __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
        }
    }

    void pumpLoop() {
        while (!__atomic_load_n(&fPumpStop, __ATOMIC_ACQUIRE)) {
            QueuedBuffer job{};
            bool have_job = false;
            uint32_t stream_mask = 0U;

            IOLockLock(fLock);
            stream_mask = fStreamingMask;
            while (fQueueCount > 0U) {
                QueuedBuffer &slot = fQueue[fQueueHead];
                fQueueHead = (fQueueHead + 1U) % kPendingBufCap;
                fQueueCount--;
                if (!slot.valid) {
                    continue;
                }
                job = slot;
                slot.valid = false;
                slot.surface = nullptr;
                slot.owner = nullptr;
                if (job.is_premapped && job.surface) {
                    job.surface->retain();
                }
                have_job = true;
                break;
            }
            if (!have_job) {
                assert_wait_timeout(static_cast<event_t>(&fQueueCount), THREAD_UNINT, 50U, 1000000U);
                IOLockUnlock(fLock);
                thread_block(THREAD_CONTINUE_NULL);
                continue;
            }
            IOLockUnlock(fLock);

            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            uint32_t stream_idx = 0U;
            if (!fuxi_h16_channel_to_sensor(job.channel, &sid, &stream_idx)) {
                stream_idx = (stream_mask & (1U << FUXI_H16_CH_FRONT)) ? 1U : 0U;
            }
            const uint32_t ptype = FUXI_H16_POOL_TYPE(job.pool_id);
            const bool is_meta = (ptype == FUXI_H16_POOL_TYPE_META || ptype == FUXI_H16_POOL_TYPE_STILL_META);

            if (job.surface) {
                const uint32_t seq = ++fPumpFrameCount;
                (void)fillSurfaceBuffer(job.surface, stream_idx, is_meta, seq, &fPumpSeq[stream_idx]);
                job.surface->release();
            }

            io_user_reference_t async_args[4] = { 0ULL, 0ULL, job.surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(job.async_ref, kIOReturnSuccess, async_args, 3U);
            __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
        }
    }

public:
    void free() override {
        if (fPreMapped) {
            IOFree(fPreMapped, kPreMapCap * sizeof(PreMappedSurface));
            fPreMapped = nullptr;
        }
        if (fQueue) {
            IOFree(fQueue, kPendingBufCap * sizeof(QueuedBuffer));
            fQueue = nullptr;
        }
        OSSafeReleaseNULL(fSurfaceRoot);
        if (fLock) {
            IOLockFree(fLock);
            fLock = nullptr;
        }
        IOService::free();
    }

    bool startH16Service(IORegistryEntry *ispNub) {
        fLock = IOLockAlloc();
        fPreMapped = static_cast<PreMappedSurface *>(IOMalloc(kPreMapCap * sizeof(PreMappedSurface)));
        fQueue = static_cast<QueuedBuffer *>(IOMalloc(kPendingBufCap * sizeof(QueuedBuffer)));
        if (!fLock || !fPreMapped || !fQueue) {
            native_h16_stats[0] = -2;
            return false;
        }
        memset(fPreMapped, 0, kPreMapCap * sizeof(PreMappedSurface));
        memset(fQueue, 0, kPendingBufCap * sizeof(QueuedBuffer));

        unsigned plat_arg = FUXI_H16_PLATFORM_V57;
        if (PE_parse_boot_argn("h16-plat", &plat_arg, sizeof(plat_arg)) ||
            PE_parse_boot_argn("camPlatform", &plat_arg, sizeof(plat_arg))) {
            fPlatformID = plat_arg;
        } else if (ispNub) {
            if (OSData *d = OSDynamicCast(OSData, ispNub->getProperty("sensor-type"))) {
                if (d->getLength() >= sizeof(uint32_t)) {
                    memcpy(&fPlatformID, d->getBytesNoCopy(), sizeof(uint32_t));
                }
            }
        }
        fuxi_h16_platform_isp_ver_rev(fPlatformID, &fIspVersion, &fIspRevision);

        unsigned tele_arg = 1U;
        if (PE_parse_boot_argn("h16-tele", &tele_arg, sizeof(tele_arg))) {
            fTeleEnabled = (tele_arg != 0U);
        }
        native_h16_stats[1] = static_cast<int32_t>(fPlatformID);

        setName("AppleH16CamIn");
        setProperty(kIOUserClientClassKey, "AppleH16CamInUserClient");
        setProperty("NativeSandboxGrantProcess",
                    "cameracaptured,mediaserverd,appleh16camerad,SpringBoard,backboardd");
        setProperty("FirmwareLoaded", kOSBooleanTrue);
        setProperty("StrobeState", kOSBooleanFalse);
        setProperty("LidarState", kOSBooleanFalse);
        setProperty("RestoreMode", kOSBooleanFalse);
        setProperty("RomeoStatus", "Valid");
        setProperty("CmClValidationStatus", "Valid");
        setProperty("FCClValidationStatus", "Valid");
        setProperty("CmPMValidationStatus", "Valid");
        setProperty("ISPFirmwareVersion", "Fuxi-SM8550-Titan780-1.0");
        setProperty("ISPFirmwareLinkDate", "2026-12-24");

        publishChannelProperties();
        resolveSurfaceRoot();

        thread_t th = nullptr;
        if (kernel_thread_start(pumpThreadEntry, this, &th) == KERN_SUCCESS) {
            fPumpStarted = true;
            thread_deallocate(th);
        }

        __atomic_store_n(&gH16Service, this, __ATOMIC_RELEASE);
        native_h16_stats[0] = 1;
        registerService();
        IOLog("[fuxi-h16] AppleH16CamIn registered plat=%#x ver=%#x rev=%#x ch=%u tele=%u surfRoot=%d\n",
              fPlatformID, fIspVersion, fIspRevision, fNumChannels,
              fTeleEnabled ? 1U : 0U, native_h16_stats[15]);
        return true;
    }

    IOReturn handlePowerOn(uint32_t *out_epoch) {
        IOLockLock(fLock);
        if (fPowerRefCount == 0U) {
            fPoweredOn = true;
            fPowerUpCount++;
            fPowerOnTimeNs = mach_absolute_time();
        }
        fPowerRefCount++;
        const uint32_t epoch = fPowerUpCount;
        native_h16_stats[3] = static_cast<int32_t>(epoch);
        IOLockUnlock(fLock);
        if (out_epoch) *out_epoch = epoch;
        return kIOReturnSuccess;
    }

    IOReturn handlePowerOff() {
        bool stop_all = false;
        bool clear_strobe_prop = false;
        IOLockLock(fLock);
        if (fPowerRefCount > 0U) {
            fPowerRefCount--;
            if (fPowerRefCount == 0U) {
                fPoweredOn = false;
                stop_all = true;
                if (fStrobeState) {
                    fStrobeState = false;
                    clear_strobe_prop = true;
                }
            }
        }
        IOLockUnlock(fLock);
        if (stop_all) {
            (void)handleStopCamera(0x3FU);
            if (clear_strobe_prop) {
                setProperty("StrobeState", kOSBooleanFalse);
            }
            if (&qcom_pmic_flash_off != nullptr) {
                (void)qcom_pmic_flash_off();
            }
        }
        return kIOReturnSuccess;
    }

    IOReturn handleStartCamera(uint32_t ch_mask) {
        if (ch_mask == 0U || (ch_mask & ~0x3FU) != 0U || (ch_mask & (ch_mask - 1U)) != 0U) {
            return kIOReturnBadArgument;
        }
        __atomic_add_fetch(&native_h16_stats[8], 1, __ATOMIC_RELAXED);

        uint32_t ch = 0U;
        while (ch < FUXI_H16_MAX_CHANNELS && (ch_mask & (1U << ch)) == 0U) {
            ++ch;
        }
        if (ch >= fNumChannels) return kIOReturnNoResources;

        QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
        uint32_t stream_idx = 0U;
        if (!fuxi_h16_channel_to_sensor(ch, &sid, &stream_idx) || !channelProbed(ch, nullptr)) {
            return kIOReturnUnsupported;
        }

        uint32_t prev_rear_mask = 0U;
        uint32_t cfg_idx = 0U;
        bool already_streaming = false;
        const uint64_t now = mach_absolute_time();

        IOLockLock(fLock);
        cfg_idx = fSelectedConfig[ch];
        if (cfg_idx >= static_cast<uint32_t>(QCOM_CAM_MODE_COUNT)) {
            cfg_idx = 0U;
        }
        already_streaming = ((fStreamingMask & (1U << ch)) != 0U);
        if (stream_idx == 0U) {
            for (uint32_t other = 0U; other < FUXI_H16_MAX_CHANNELS; ++other) {
                if (other == ch || (fStreamingMask & (1U << other)) == 0U) continue;
                uint32_t other_stream = 0U;
                if (fuxi_h16_channel_to_sensor(other, nullptr, &other_stream) && other_stream == 0U) {
                    prev_rear_mask |= (1U << other);
                    fStreamingMask &= ~(1U << other);
                    if (now >= fStreamStartAbs[other]) {
                        fStreamTotalAbs[other] += (now - fStreamStartAbs[other]);
                    }
                }
            }
            if (prev_rear_mask != 0U) {
                native_h16_stats[14] = static_cast<int32_t>(fStreamingMask);
            }
        }
        IOLockUnlock(fLock);

        if (prev_rear_mask != 0U) {
            qcom_camera_stop(0U);
            for (uint32_t other = 0U; other < FUXI_H16_MAX_CHANNELS; ++other) {
                if ((prev_rear_mask & (1U << other)) != 0U) {
                    flushChannelBuffers(other, kIOReturnAborted);
                    IOLog("[fuxi-h16] StartCamera preempted rear ch=%u before ch=%u\n", other, ch);
                }
            }
        }

        if (!already_streaming) {
            if (stream_idx == 0U) {
                (void)qcom_camera_select_rear(sid);
            }
            (void)qcom_camera_set_mode(stream_idx, static_cast<QcomCamModeId>(cfg_idx));
            const int rc = qcom_camera_start(stream_idx);
            IOLog("[fuxi-h16] StartCamera ch=%u sid=%u cfg=%u stream=%u rc=%d\n",
                  ch, static_cast<unsigned>(sid), cfg_idx, stream_idx, rc);
            if (rc != 0) {
                return kIOReturnIOError;
            }
        }

        IOLockLock(fLock);
        if ((fStreamingMask & (1U << ch)) == 0U) {
            fStreamingMask |= (1U << ch);
            fStreamStartAbs[ch] = mach_absolute_time();
        }
        native_h16_stats[14] = static_cast<int32_t>(fStreamingMask);
        wakePumpLocked();
        IOLockUnlock(fLock);
        return kIOReturnSuccess;
    }

    IOReturn handleStopCamera(uint32_t ch_mask) {
        if (ch_mask == 0U || (ch_mask & ~0x3FU) != 0U) return kIOReturnBadArgument;
        __atomic_add_fetch(&native_h16_stats[9], 1, __ATOMIC_RELAXED);

        const uint64_t now = mach_absolute_time();
        for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
            if ((ch_mask & (1U << ch)) == 0U) continue;
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            uint32_t stream_idx = 0U;
            const bool has_sensor = (fuxi_h16_channel_to_sensor(ch, &sid, &stream_idx) != 0);
            bool was_streaming = false;
            bool turn_flash_off = false;
            IOLockLock(fLock);
            if ((fStreamingMask & (1U << ch)) != 0U) {
                was_streaming = true;
                fStreamingMask &= ~(1U << ch);
                if (now >= fStreamStartAbs[ch]) {
                    fStreamTotalAbs[ch] += (now - fStreamStartAbs[ch]);
                }
                native_h16_stats[14] = static_cast<int32_t>(fStreamingMask);
            }
            if (has_sensor && stream_idx == 0U && fStrobeState) {
                fStrobeState = false;
                turn_flash_off = true;
            }
            IOLockUnlock(fLock);
            if (turn_flash_off) {
                setProperty("StrobeState", kOSBooleanFalse);
                if (&qcom_pmic_flash_off != nullptr) {
                    (void)qcom_pmic_flash_off();
                }
            }
            if (was_streaming && has_sensor) {
                qcom_camera_stop(stream_idx);
                IOLog("[fuxi-h16] StopCamera ch=%u stream=%u\n", ch, stream_idx);
            }
            flushChannelBuffers(ch, kIOReturnAborted);
        }
        return kIOReturnSuccess;
    }

    IOReturn handleSendCommand(task_t task, const char *proc_name, uint64_t user_va, uint32_t size,
                               uint32_t queue_idx, uint32_t timeout_sec) {
        if (!task || user_va == 0ULL || size < sizeof(FuxiH16CispCmdHeader) || size > kMaxCmdBytes) {
            return kIOReturnBadArgument;
        }
        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            user_va, size, kIODirectionInOut, task);
        if (!md) return kIOReturnNoMemory;
        IOReturn pr = md->prepare(kIODirectionInOut);
        if (pr != kIOReturnSuccess) {
            md->release();
            return pr;
        }

        uint8_t *buf = static_cast<uint8_t *>(IOMalloc(size));
        if (!buf) {
            md->complete(kIODirectionInOut);
            md->release();
            return kIOReturnNoMemory;
        }
        if (md->readBytes(0U, buf, size) != size) {
            IOFree(buf, size);
            md->complete(kIODirectionInOut);
            md->release();
            return kIOReturnVMError;
        }

        FuxiH16CispCmdHeader hdr{};
        memcpy(&hdr, buf, sizeof(hdr));
        const uint16_t opcode = hdr.opcode;
        const uint32_t ch = (size >= 12U) ? *reinterpret_cast<const uint32_t *>(buf + 8U) : 0U;

        const int32_t cmd_seq = __atomic_add_fetch(&native_h16_stats[5], 1, __ATOMIC_RELAXED);
        __atomic_store_n(&native_h16_stats[12], static_cast<int32_t>(opcode), __ATOMIC_RELAXED);

        const uint32_t log_idx = __atomic_fetch_add(&fLogCmdCount, 1U, __ATOMIC_RELAXED);
        if (log_idx < kMaxLogCmds) {
            uint32_t w[8] = { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
            for (uint32_t i = 0U; i < 8U && (8U + (i + 1U) * 4U) <= size; ++i) {
                memcpy(&w[i], buf + 8U + i * 4U, 4U);
            }
            IOLog("[fuxi-h16] cmd#%d proc=%s pwr=%u op=%#06x sz=%u q=%u to=%u w=[%#x %#x %#x %#x %#x %#x %#x %#x]\n",
                  cmd_seq, proc_name ? proc_name : "?", fPoweredOn ? 1U : 0U,
                  opcode, size, queue_idx, timeout_sec,
                  w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
        }

        uint16_t cisp_status = FUXI_H16_CISP_STATUS_OK;
        IOReturn cmd_ret = kIOReturnSuccess;
        switch (opcode) {
        case FUXI_CISP_CMD_SYS_INFO_GET:
            if (size >= 16U) {
                const uint32_t clk_hz = 600000000U;
                const uint32_t nch = fNumChannels;
                memcpy(buf + 8U, &clk_hz, 4U);
                memcpy(buf + 12U, &nch, 4U);
            }
            break;
        case FUXI_CISP_CMD_FW_VERSION_GET:
            if (size >= 0x68U) {
                memset(buf + 0x28U, 0, 64U);
                memcpy(buf + 0x28U, "2026-12-24", 11U);
                memcpy(buf + 0x48U, "Fuxi-SM8550-Titan780-1.0", 25U);
            }
            break;
        case FUXI_CISP_CMD_CH_START:
            if (ch >= fNumChannels || handleStartCamera(1U << ch) != kIOReturnSuccess) {
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
            }
            break;
        case FUXI_CISP_CMD_CH_STOP: {
            const uint32_t mask = (ch & 0x80000000U) ? ((ch >> 16) & 0x3FU)
                                                     : ((ch < fNumChannels) ? (1U << ch) : 0U);
            if (mask != 0U) {
                (void)handleStopCamera(mask);
            }
            break;
        }
        case FUXI_CISP_CMD_CH_BUFFER_RETURN:
            flushChannelBuffers(ch < FUXI_H16_MAX_CHANNELS ? ch : 0xFFFFFFFFU, kIOReturnAborted);
            break;
        case FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET:
            if (size >= (0x10U + sizeof(FuxiH16SensorConfig))) {
                uint32_t cfg_idx = 0U;
                memcpy(&cfg_idx, buf + 12U, 4U);
                FuxiH16SensorConfig sc{};
                if (ch < fNumChannels && channelProbed(ch, nullptr) &&
                    fuxi_h16_fill_sensor_config(ch, cfg_idx, &sc)) {
                    memcpy(buf + 0x10U, &sc, sizeof(sc));
                } else {
                    cisp_status = FUXI_H16_CISP_STATUS_UNSUPPORTED;
                }
            }
            break;
        case FUXI_CISP_CMD_CH_SET_CONFIG:
            if (ch < fNumChannels && size >= 16U) {
                uint32_t cfg_idx = 0U;
                memcpy(&cfg_idx, buf + 12U, 4U);
                if (cfg_idx >= static_cast<uint32_t>(QCOM_CAM_MODE_COUNT)) {
                    cfg_idx = static_cast<uint32_t>(QCOM_CAM_MODE_COUNT) - 1U;
                }
                QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                uint32_t stream_idx = 0U;
                const bool mapped = (fuxi_h16_channel_to_sensor(ch, &sid, &stream_idx) != 0);
                bool slot_streaming = false;
                IOLockLock(fLock);
                fSelectedConfig[ch] = cfg_idx;
                if (mapped) {
                    const uint32_t slot_mask = (stream_idx == 1U)
                        ? (1U << FUXI_H16_CH_FRONT)
                        : ((1U << FUXI_H16_CH_REAR_WIDE) |
                           (1U << FUXI_H16_CH_REAR_TELE) |
                           (1U << FUXI_H16_CH_REAR_ULTRAWIDE));
                    slot_streaming = ((fStreamingMask & slot_mask) != 0U);
                }
                IOLockUnlock(fLock);
                if (mapped && !slot_streaming) {
                    (void)qcom_camera_set_mode(stream_idx, static_cast<QcomCamModeId>(cfg_idx));
                }
            }
            break;
        case FUXI_CISP_CMD_CH_INFO_GET:
            if (size >= 12U) {
                uint32_t chip_id = 0U;
                const bool ok = (ch < fNumChannels) && channelProbed(ch, &chip_id);
                QcomCamEepromCal cal{};
                const QcomCamEepromCal *cal_ptr = nullptr;
                if (ok) {
                    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                    if (fuxi_h16_channel_to_sensor(ch, &sid, nullptr) &&
                        qcom_camera_get_eeprom(sid, &cal) == 0) {
                        cal_ptr = &cal;
                    }
                }
                cisp_status = fuxi_h16_fill_ch_info_cmd(ch, ok ? 1U : 0U, chip_id, cal_ptr, buf, size);
            }
            break;
        case FUXI_CISP_CMD_CH_BUFFER_POOL_IDS_GET:
            if (size >= (0x10U + sizeof(FuxiH16PoolEntry))) {
                uint32_t max_cnt = 0U;
                memcpy(&max_cnt, buf + 12U, 4U);
                const uint32_t cap = (size - 0x10U) / static_cast<uint32_t>(sizeof(FuxiH16PoolEntry));
                if (max_cnt == 0U || max_cnt > cap) max_cnt = cap;
                const uint32_t written = fuxi_h16_build_pool_reply(
                    ch, reinterpret_cast<FuxiH16PoolEntry *>(buf + 0x10U), max_cnt);
                memcpy(buf + 12U, &written, 4U);
            }
            break;
        case FUXI_CISP_CMD_CH_LSC_POLY_COEFFS_GET:
            if (ch >= fNumChannels) {
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                cmd_ret = kIOReturnNoResources;
            } else if (size < 72U) {
                cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                cmd_ret = kIOReturnBadArgument;
            } else {
                uint32_t cfg_idx = 0U;
                memcpy(&cfg_idx, buf + 12U, 4U);
                const uint32_t probed = channelProbed(ch, nullptr) ? 1U : 0U;
                uint8_t lsc[72]{};
                if (fuxi_h16_fill_lsc_poly(ch, cfg_idx, probed, lsc)) {
                    memcpy(buf, lsc, 72U);
                } else {
                    if (size > 16U) {
                        memset(buf + 16U, 0, size - 16U);
                    }
                    cisp_status = FUXI_H16_CISP_STATUS_ERROR;
                    cmd_ret = kIOReturnBadArgument;
                }
            }
            break;
        case FUXI_CISP_CMD_CH_PROPERTY_WRITE:
            /* Logged with 8 payload words above and acknowledged so H16ISPServices proceeds cleanly. */
            break;
        case FUXI_CISP_CMD_CH_NVM_READ:
            if (size >= 20U) {
                uint32_t off = 0U, len = 0U;
                memcpy(&off, buf + 12U, 4U);
                memcpy(&len, buf + 16U, 4U);
                if (len > (size - 20U)) len = size - 20U;
                memset(buf + 20U, 0, len);
                uint32_t chip_id = 0U;
                if (channelProbed(ch, &chip_id) && off == 0U && len > 0U) {
                    QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                    (void)fuxi_h16_channel_to_sensor(ch, &sid, nullptr);
                    QcomCamEepromCal cal{};
                    const bool has_cal = (qcom_camera_get_eeprom(sid, &cal) == 0);
                    FuxiH16ChannelInfo ci{};
                    (void)fuxi_h16_fill_channel_info(ch, 1U, chip_id, has_cal ? &cal : nullptr, &ci);
                    const uint32_t cp = len < sizeof(ci.nvm_prefix) ? len : static_cast<uint32_t>(sizeof(ci.nvm_prefix));
                    memcpy(buf + 20U, ci.nvm_prefix, cp);
                }
            }
            break;
        case FUXI_CISP_CMD_ISP_VERSION_REV_GET:
            if (size >= 16U) {
                const uint16_t rev = static_cast<uint16_t>(fIspRevision & 0xFFFFU);
                const uint16_t ver = static_cast<uint16_t>(fIspVersion & 0xFFFFU);
                memcpy(buf + 0x0CU, &rev, 2U);
                memcpy(buf + 0x0EU, &ver, 2U);
            }
            break;
        case FUXI_CISP_CMD_START:
        case FUXI_CISP_CMD_STOP:
        case FUXI_CISP_CMD_PRINT_ENABLE:
        case FUXI_CISP_CMD_SHMEM_POOL_REGISTER:
        case FUXI_CISP_CMD_POOL_INIT:
        case FUXI_CISP_CMD_POWER_DOWN:
        case FUXI_CISP_CMD_RPC_ENABLE:
        case FUXI_CISP_CMD_SHMEM_CONFIG:
        case FUXI_CISP_CMD_SUSPEND:
        case FUXI_CISP_CMD_FLICKER_SENSOR_SET:
        case FUXI_CISP_CMD_TUNABLE_APPLY:
        case FUXI_CISP_CMD_CED_DISABLE:
        case FUXI_CISP_CMD_ALS_SENSOR_POWER_SET:
        case FUXI_CISP_CMD_CH_SET_FILE_LOAD:
        case FUXI_CISP_CMD_PROCESS_RAW_RELEASE:
        case FUXI_CISP_CMD_CH_DATA_FILE_LOAD:
        case FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY:
        case FUXI_CISP_CMD_CH_DATA_FILE_MULTI_LOAD:
        case FUXI_CISP_CMD_ROMEO_STATUS_GET:
        case FUXI_CISP_CMD_CH_SENSOR_BOOT:
        case FUXI_CISP_CMD_PEARL_AUTH_061D:
        case FUXI_CISP_CMD_CH_EXTRA_INFO_GET:
        case FUXI_CISP_CMD_CH_FACE_EXTRINSICS:
        case FUXI_CISP_CMD_SCALAR_200D:
        case FUXI_CISP_CMD_IPC_ENDPOINT_SET2:
        default:
            /* Acknowledge remaining opcodes with status=0 after logging full header/payload. */
            cisp_status = FUXI_H16_CISP_STATUS_OK;
            break;
        }

        hdr.status = cisp_status;
        memcpy(buf, &hdr, sizeof(hdr));
        (void)md->writeBytes(0U, buf, size);

        IOFree(buf, size);
        md->complete(kIODirectionInOut);
        md->release();

        if (cmd_ret != kIOReturnSuccess) return cmd_ret;
        if (cisp_status == FUXI_H16_CISP_STATUS_OK) return kIOReturnSuccess;
        if (cisp_status == FUXI_H16_CISP_STATUS_UNSUPPORTED) return kIOReturnUnsupported;
        return kIOReturnError;
    }

    IOReturn handleSendBuffers(AppleH16CamInUserClient *client, task_t task,
                               IOExternalMethodArguments *args) {
        if (!client || !task || !args || !args->asyncWakePort) return kIOReturnBadArgument;

        const uint32_t max_bytes = kMaxSendItems * static_cast<uint32_t>(sizeof(FuxiH16SendBufferItem));
        FuxiH16SendBufferItem *items = static_cast<FuxiH16SendBufferItem *>(IOMalloc(max_bytes));
        if (!items) return kIOReturnNoMemory;

        uint32_t raw_bytes = 0U;
        IOReturn rr = readArgsStructIn(args, items, max_bytes, &raw_bytes);
        if (rr != kIOReturnSuccess || raw_bytes == 0U ||
            (raw_bytes % sizeof(FuxiH16SendBufferItem)) != 0U) {
            IOFree(items, max_bytes);
            return (rr != kIOReturnSuccess) ? rr : kIOReturnBadArgument;
        }
        const uint32_t count = raw_bytes / static_cast<uint32_t>(sizeof(FuxiH16SendBufferItem));
        if (count == 0U || count > kMaxSendItems) {
            IOFree(items, max_bytes);
            return kIOReturnBadArgument;
        }

        resolveSurfaceRoot();

        IOReturn result = kIOReturnSuccess;
        for (uint32_t i = 0U; i < count; ++i) {
            const FuxiH16SendBufferItem &it = items[i];
            OSObject *surf = nullptr;
            bool is_pre = false;

            IOLockLock(fLock);
            surf = findPreMappedLocked(it.surface_id, task);
            if (surf) is_pre = true;
            IOLockUnlock(fLock);

            if (!surf && fSurfaceRoot && it.surface_id != 0U) {
                surf = native_legacy_surface_lookup(fSurfaceRoot, it.surface_id, task);
            }

            const uint32_t blog = __atomic_fetch_add(&fLogBufCount, 1U, __ATOMIC_RELAXED);
            if (blog < kMaxLogBufs) {
                const uint32_t w = surf ? static_cast<uint32_t>(native_legacy_surface_width(surf)) : 0U;
                const uint32_t h = surf ? static_cast<uint32_t>(native_legacy_surface_height(surf)) : 0U;
                const uint32_t fmt = surf ? native_legacy_surface_format(surf) : 0U;
                const uint32_t pl = surf ? native_legacy_surface_planes(surf) : 0U;
                const uint64_t p0o = (surf && pl >= 2U) ? fuxi_surface_plane_offset(surf, 0U) : 0ULL;
                const uint64_t p0s = (surf && pl >= 2U) ? fuxi_surface_plane_stride(surf, 0U)
                                                        : (surf ? native_legacy_surface_stride(surf) : 0ULL);
                const uint64_t p1o = (surf && pl >= 2U) ? fuxi_surface_plane_offset(surf, 1U) : 0ULL;
                const uint64_t p1s = (surf && pl >= 2U) ? fuxi_surface_plane_stride(surf, 1U) : 0ULL;
                IOLog("[fuxi-h16] sendBuf#%u sid=%u pool=%#x flags=%#x pre=%u %ux%u fmt=%#x pl=%u p0=(%#llx,%llu) p1=(%#llx,%llu)\n",
                      blog, it.surface_id, it.pool_id, it.flags, is_pre ? 1U : 0U, w, h, fmt, pl,
                      static_cast<unsigned long long>(p0o), static_cast<unsigned long long>(p0s),
                      static_cast<unsigned long long>(p1o), static_cast<unsigned long long>(p1s));
            }

            QueuedBuffer qb{};
            qb.valid = true;
            qb.owner = client;
            qb.owner_task = task;
            qb.surface_id = it.surface_id;
            qb.pool_id = it.pool_id;
            qb.flags = it.flags;
            qb.channel = FUXI_H16_POOL_CH(it.pool_id);
            qb.is_premapped = is_pre;
            qb.surface = surf;
            H16AsyncHelper::setRef(qb.async_ref, args->asyncWakePort, it.callback, it.refcon);

            IOLockLock(fLock);
            if (fQueueCount >= kPendingBufCap) {
                IOLockUnlock(fLock);
                if (!is_pre && surf) surf->release();
                result = kIOReturnNoResources;
                break;
            }
            fQueue[fQueueTail] = qb;
            fQueueTail = (fQueueTail + 1U) % kPendingBufCap;
            fQueueCount++;
            __atomic_add_fetch(&fTotalBufsSent, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[6], 1, __ATOMIC_RELAXED);
            wakePumpLocked();
            IOLockUnlock(fLock);
        }
        IOFree(items, max_bytes);
        return result;
    }

    IOReturn handleSetStrobeState(bool enabled) {
        __atomic_add_fetch(&native_h16_stats[11], 1, __ATOMIC_RELAXED);
        IOLockLock(fLock);
        fStrobeState = enabled;
        IOLockUnlock(fLock);
        setProperty("StrobeState", enabled ? kOSBooleanTrue : kOSBooleanFalse);
        IOLog("[fuxi-h16] SetStrobeState=%u\n", enabled ? 1U : 0U);
        if (!enabled && &qcom_pmic_flash_off != nullptr) {
            (void)qcom_pmic_flash_off();
        }
        return kIOReturnSuccess;
    }

    IOReturn handlePublishInfoToRegistry(task_t task, uint64_t name_va, uint32_t name_len,
                                         uint64_t data_va, uint32_t data_len) {
        if (!task || !name_va || name_len == 0U || name_len > 128U || data_len > 4096U) {
            return kIOReturnBadArgument;
        }
        char key[130]{};
        IOMemoryDescriptor *nmd = IOMemoryDescriptor::withAddressRange(name_va, name_len, kIODirectionOut, task);
        if (!nmd) return kIOReturnNoMemory;
        if (nmd->prepare(kIODirectionOut) != kIOReturnSuccess) {
            nmd->release();
            return kIOReturnVMError;
        }
        const IOByteCount ngot = nmd->readBytes(0U, key, name_len);
        nmd->complete(kIODirectionOut);
        nmd->release();
        if (ngot != name_len) return kIOReturnVMError;
        key[name_len] = '\0';

        if (data_va && data_len > 0U) {
            uint8_t *dbuf = static_cast<uint8_t *>(IOMalloc(data_len));
            if (!dbuf) return kIOReturnNoMemory;
            IOMemoryDescriptor *dmd = IOMemoryDescriptor::withAddressRange(data_va, data_len, kIODirectionOut, task);
            if (!dmd || dmd->prepare(kIODirectionOut) != kIOReturnSuccess) {
                OSSafeReleaseNULL(dmd);
                IOFree(dbuf, data_len);
                return kIOReturnVMError;
            }
            const IOByteCount dgot = dmd->readBytes(0U, dbuf, data_len);
            dmd->complete(kIODirectionOut);
            dmd->release();
            if (dgot == data_len) {
                setCStringDataProp(this, key, dbuf, data_len);
            }
            IOFree(dbuf, data_len);
        }
        return kIOReturnSuccess;
    }
};

class AppleH16CamInUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleH16CamInUserClient)

    AppleH16CamIn *fProvider = nullptr;
    task_t         fTask = nullptr;
    bool           fIsOpen = false;
    uint32_t       fClientType = 0U;
    uint32_t       fSyncEpoch = 0U;
    char           fProcName[32]{};

public:
    bool initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties) override {
        if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) return false;
        if (!clientHasCameraAccess(owningTask)) {
            IOLog("[fuxi-h16] client denied (missing entitlement)\n");
            return false;
        }
        fTask = owningTask;
        proc_selfname(fProcName, sizeof(fProcName));
        fClientType = classifyClientProc(fProcName);
        __atomic_add_fetch(&native_h16_stats[2], 1, __ATOMIC_RELAXED);
        IOLog("[fuxi-h16] client open proc=%s cls=%u type=%u\n",
              fProcName, fClientType, static_cast<unsigned>(type));
        return true;
    }

    bool start(IOService *provider) override {
        fProvider = OSDynamicCast(AppleH16CamIn, provider);
        if (!fProvider) return false;
        return IOUserClient::start(provider);
    }

    void stop(IOService *provider) override {
        if (fProvider) {
            fProvider->cleanupClientResources(this, fTask);
        }
        IOUserClient::stop(provider);
    }

    IOReturn clientClose() override {
        if (fProvider) {
            fProvider->cleanupClientResources(this, fTask);
            if (fIsOpen) {
                fIsOpen = false;
            }
        }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientDied() override {
        return clientClose();
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        if (!args || !fProvider || selector >= FUXI_H16_SELECTOR_COUNT) {
            return kIOReturnBadArgument;
        }

        const FuxiH16SelectorSpec *spec = fuxi_h16_selector_spec(selector);
        if (!spec) return kIOReturnBadArgument;

        __atomic_add_fetch(&native_h16_stats[4], 1, __ATOMIC_RELAXED);
        __atomic_store_n(&native_h16_stats[13], static_cast<int32_t>(selector), __ATOMIC_RELAXED);

        if (selector != 5U && selector != 6U && selector != 10U && selector != 13U) {
            const uint32_t lidx = __atomic_fetch_add(&fProvider->fLogSelCount, 1U, __ATOMIC_RELAXED);
            if (lidx < kMaxLogSels) {
                const uint64_t a0 = (args->scalarInput && args->scalarInputCount > 0U) ? args->scalarInput[0] : 0ULL;
                const uint64_t a1 = (args->scalarInput && args->scalarInputCount > 1U) ? args->scalarInput[1] : 0ULL;
                IOLog("[fuxi-h16] sel=%u proc=%s inSc=%u(%#llx,%#llx) inSt=%u outSc=%u outSt=%u\n",
                      selector, fProcName, args->scalarInputCount,
                      static_cast<unsigned long long>(a0), static_cast<unsigned long long>(a1),
                      args->structureInputSize, args->scalarOutputCount, args->structureOutputSize);
            }
        }

        if ((spec->flags & FUXI_H16_SEL_FLAG_UNSUPPORTED) != 0U) {
            return kIOReturnUnsupported;
        }

        if (args->scalarInputCount != spec->in_scalars ||
            args->scalarOutputCount != spec->out_scalars) {
            return kIOReturnBadArgument;
        }

        switch (selector) {
        case 3U: /* Open(type) */
            fIsOpen = true;
            return kIOReturnSuccess;
        case 4U: /* Close() */
            if (!fIsOpen) return kIOReturnNotPermitted;
            fIsOpen = false;
            return kIOReturnSuccess;
        case 5U: /* GetPoweredOnAndSyncEpoch() -> outSc[0] */
            IOLockLock(fProvider->fLock);
            fSyncEpoch = fProvider->fPowerUpCount;
            args->scalarOutput[0] = fProvider->fPoweredOn ? 1ULL : 0ULL;
            IOLockUnlock(fProvider->fLock);
            return kIOReturnSuccess;
        case 6U: /* ISP_SendBuffers_gated (ASYNC) */
            return fProvider->handleSendBuffers(this, fTask, args);
        case 7U: /* LoadFirmware */
            fProvider->fFirmwareLoaded = true;
            fProvider->setProperty("FirmwareLoaded", kOSBooleanTrue);
            return kIOReturnSuccess;
        case 8U: /* LoadSetfile(chan, userVA, size) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t sz = static_cast<uint32_t>(args->scalarInput[2]);
            if (ch < FUXI_H16_MAX_CHANNELS) {
                fProvider->fSetfileSize[ch] = sz;
            }
            return kIOReturnSuccess;
        }
        case 9U: /* ForgetFirmware */
            fProvider->fFirmwareLoaded = false;
            fProvider->setProperty("FirmwareLoaded", kOSBooleanFalse);
            return kIOReturnSuccess;
        case 10U: /* ISP_SendCommand_gated(userVA, size, queue, timeoutSec) */
            return fProvider->handleSendCommand(
                fTask,
                fProcName,
                args->scalarInput[0],
                static_cast<uint32_t>(args->scalarInput[1]),
                static_cast<uint32_t>(args->scalarInput[2]),
                static_cast<uint32_t>(args->scalarInput[3]));
        case 11U: /* PowerOnCamera */
            return fProvider->handlePowerOn(&fSyncEpoch);
        case 12U: /* PowerOffCamera */
            return fProvider->handlePowerOff();
        case 13U: /* GetClockInfo -> 16B */ {
            if (!fProvider->fPoweredOn) return kIOReturnNoPower;
            FuxiH16ClockInfo clk{};
            clk.mach_absolute = mach_absolute_time();
            const uint64_t cont = mach_continuous_time();
            clk.continuous_delta = cont >= clk.mach_absolute ? (cont - clk.mach_absolute) : 0ULL;
            return writeArgsStructOut(args, &clk, sizeof(clk));
        }
        case 14U: /* GetChannelInfo(chan) -> 156B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= fProvider->fNumChannels) {
                return kIOReturnNoResources;
            }
            uint32_t chip_id = 0U;
            if (!fProvider->channelProbed(ch, &chip_id)) {
                return kIOReturnNoMedia; /* 0xe00002e4 when channel absent / valid==0 */
            }
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            (void)fuxi_h16_channel_to_sensor(ch, &sid, nullptr);
            QcomCamEepromCal cal{};
            const bool has_cal = (qcom_camera_get_eeprom(sid, &cal) == 0);
            FuxiH16ChannelInfo ci{};
            if (!fuxi_h16_fill_channel_info(ch, 1U, chip_id, has_cal ? &cal : nullptr, &ci)) {
                return kIOReturnNoMedia;
            }
            return writeArgsStructOut(args, &ci, sizeof(ci));
        }
        case 15U: /* GetISPInfo -> 24B */ {
            FuxiH16IspInfo info{};
            info.total_buffers_sent = __atomic_load_n(&fProvider->fTotalBufsSent, __ATOMIC_RELAXED);
            info.total_buffers_returned = __atomic_load_n(&fProvider->fTotalBufsReturned, __ATOMIC_RELAXED);
            info.pearl_cam_present = 0U;
            info.shmem_region1_size = 0x100000U;
            info.shmem_region0_size = 0x100000U;
            return writeArgsStructOut(args, &info, sizeof(info));
        }
        case 20U: /* GetSetfileSize(chan) -> outSc[0] */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            args->scalarOutput[0] = (ch < FUXI_H16_MAX_CHANNELS) ? fProvider->fSetfileSize[ch] : 0ULL;
            return kIOReturnSuccess;
        }
        case 21U: /* Enable/DisableSensor(chan, enable, opt) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const bool en = (args->scalarInput[1] != 0ULL);
            if (ch < FUXI_H16_MAX_CHANNELS) {
                IOLockLock(fProvider->fLock);
                if (en) fProvider->fActiveSensorMask |= (1U << ch);
                else fProvider->fActiveSensorMask &= ~(1U << ch);
                IOLockUnlock(fProvider->fLock);
            }
            return kIOReturnSuccess;
        }
        case 24U: /* SelectBestMIPIFrequencyIndex */
        case 44U: /* SelectBestChargePumpFrequencyIndex */
        case 59U: /* SelectBestPixClockFrequencyIndex */
        case 70U: /* Channel/ToF state query */
            args->scalarOutput[0] = 0ULL;
            return kIOReturnSuccess;
        case 28U: /* GetChannelSensorConfig(chan, cfgIdx) -> 212B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cfg = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= fProvider->fNumChannels) {
                return kIOReturnNoResources;
            }
            if (!fProvider->channelProbed(ch, nullptr)) {
                return kIOReturnNoDevice;
            }
            if (cfg >= static_cast<uint32_t>(QCOM_CAM_MODE_COUNT)) {
                return kIOReturnBadArgument;
            }
            FuxiH16SensorConfig sc{};
            if (!fuxi_h16_fill_sensor_config(ch, cfg, &sc)) {
                return kIOReturnBadArgument;
            }
            return writeArgsStructOut(args, &sc, sizeof(sc));
        }
        case 34U: /* GetISPVersion */
            args->scalarOutput[0] = fProvider->fIspVersion;
            return kIOReturnSuccess;
        case 35U: /* GetISPRevision */
            args->scalarOutput[0] = fProvider->fIspRevision;
            return kIOReturnSuccess;
        case 36U: /* GetNumChannels */
            args->scalarOutput[0] = fProvider->fNumChannels;
            return kIOReturnSuccess;
        case 48U: /* ReserveChannel(chan, flags) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= FUXI_H16_MAX_CHANNELS) return kIOReturnBadArgument;
            IOLockLock(fProvider->fLock);
            fProvider->fReservedMask |= (1U << ch);
            IOLockUnlock(fProvider->fLock);
            return kIOReturnSuccess;
        }
        case 49U: /* ReleaseChannel(chan) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= FUXI_H16_MAX_CHANNELS) return kIOReturnBadArgument;
            IOLockLock(fProvider->fLock);
            fProvider->fReservedMask &= ~(1U << ch);
            IOLockUnlock(fProvider->fLock);
            return kIOReturnSuccess;
        }
        case 52U: /* PPMAdmissionCheck(clientIdx, subClientID, budgetReq) -> budgetAlloc */
            args->scalarOutput[0] = args->scalarInput[2];
            return kIOReturnSuccess;
        case 54U: /* StartCamera(channelMask) */
            return fProvider->handleStartCamera(static_cast<uint32_t>(args->scalarInput[0]));
        case 55U: /* StopCamera(channelMask) */
            return fProvider->handleStopCamera(static_cast<uint32_t>(args->scalarInput[0]));
        case 57U: /* GetFlagCCD */
        case 83U: /* GetFrontAutoFocus (OV32C is fixed-focus on Xiaomi 13) */
        case 91U: /* GetExclaveEnablementStatus = 0 (clean legacy non-Exclave mode!) */
        case 92U: /* GetExclaveEnabledPlatform = 0 */
        case 93U: /* GetExclaveFinalCleanupDone */
        case 108U:/* GetFlag194 */
        case 116U:/* Kernel Exclave cap bit = 0 */
            args->scalarOutput[0] = 0ULL;
            return kIOReturnSuccess;
        case 81U: /* PreMapClientSurface(surfaceID) */
            return fProvider->preMapSurface(static_cast<uint32_t>(args->scalarInput[0]), fTask);
        case 82U: /* ReleasePreMappedClientSurface(surfaceID) */
            return fProvider->releasePreMappedSurface(static_cast<uint32_t>(args->scalarInput[0]), fTask);
        case 86U: /* SetFaceDetectionCameraExtrinsics (12B) */ {
            uint32_t got = 0U;
            return readArgsStructIn(args, fProvider->fFaceExtrinsics, sizeof(fProvider->fFaceExtrinsics), &got);
        }
        case 89U: /* RegisterExclaveChannelNotification -> Error in legacy non-Exclave mode */
            return kIOReturnError;
        case 94U: /* GetFrontIRPDPConfig (firc absent) */
            return kIOReturnUnsupported;
        case 95U: /* GetChannelCalibrationNVM(chan, type) -> 8476B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cal_type = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= fProvider->fNumChannels) {
                return kIOReturnNoResources;
            }
            if (cal_type > 3U) {
                return kIOReturnBadArgument;
            }
            static constexpr uint32_t kCalNvmBytes = 8476U;
            uint8_t *zeros = static_cast<uint8_t *>(IOMalloc(kCalNvmBytes));
            if (!zeros) return kIOReturnNoMemory;
            memset(zeros, 0, kCalNvmBytes);
            (void)writeArgsStructOut(args, zeros, kCalNvmBytes);
            IOFree(zeros, kCalNvmBytes);
            return kIOReturnNoMedia;
        }
        case 96U: /* SetStrobeState(bool) */
            return fProvider->handleSetStrobeState(args->scalarInput[0] != 0ULL);
        case 97U: /* SetLidarState(bool) */
            fProvider->fLidarState = (args->scalarInput[0] != 0ULL);
            fProvider->setProperty("LidarState", fProvider->fLidarState ? kOSBooleanTrue : kOSBooleanFalse);
            return kIOReturnSuccess;
        case 99U: /* GetChannelStreamStats(chan) -> 8B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= fProvider->fNumChannels) {
                return kIOReturnNoResources;
            }
            uint64_t total = 0ULL;
            IOLockLock(fProvider->fLock);
            total = fProvider->fStreamTotalAbs[ch];
            fProvider->fStreamTotalAbs[ch] = 0ULL;
            IOLockUnlock(fProvider->fLock);
            return writeArgsStructOut(args, &total, sizeof(total));
        }
        case 100U: /* GetPowerTimeStats -> 16B */ {
            uint64_t times[2] = { fProvider->fPowerOnTimeNs, mach_absolute_time() };
            return writeArgsStructOut(args, times, sizeof(times));
        }
        case 101U: /* PublishInfoToRegistry(namePtr, nameLen, dataPtr, dataLen) */
            return fProvider->handlePublishInfoToRegistry(
                fTask,
                args->scalarInput[0],
                static_cast<uint32_t>(args->scalarInput[1]),
                args->scalarInput[2],
                static_cast<uint32_t>(args->scalarInput[3]));
        case 102U: /* GetChannelLSCPolyCoeffs(chan, cfgIdx) -> 72B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cfg = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= fProvider->fNumChannels) {
                return kIOReturnNoResources;
            }
            uint8_t lsc[72]{};
            const uint32_t probed = fProvider->channelProbed(ch, nullptr) ? 1U : 0U;
            if (!fuxi_h16_fill_lsc_poly(ch, cfg, probed, lsc)) {
                return kIOReturnBadArgument;
            }
            return writeArgsStructOut(args, lsc, sizeof(lsc));
        }
        case 104U: /* GetISPVersionRev -> {ver, rev} */
            args->scalarOutput[0] = fProvider->fIspVersion;
            args->scalarOutput[1] = fProvider->fIspRevision;
            return kIOReturnSuccess;
        case 105U: /* IsISPPoweredOffAndIdle */
            args->scalarOutput[0] = (!fProvider->fPoweredOn && fProvider->fStreamingMask == 0U) ? 1ULL : 0ULL;
            return kIOReturnSuccess;
        default: {
            /* Zero-fill any fixed-size diagnostic struct outputs cleanly so callers see valid buffers. */
            if (spec->out_struct_size > 0U && spec->out_struct_size != FUXI_H16_VAR_STRUCT &&
                spec->out_struct_size <= 8192U) {
                uint8_t *z = static_cast<uint8_t *>(IOMalloc(spec->out_struct_size));
                if (!z) return kIOReturnNoMemory;
                memset(z, 0, spec->out_struct_size);
                IOReturn wr = writeArgsStructOut(args, z, spec->out_struct_size);
                IOFree(z, spec->out_struct_size);
                return wr;
            }
            return kIOReturnSuccess;
        }
        }
    }
};

OSDefineMetaClassAndStructors(AppleH16CamIn, IOService)
OSDefineMetaClassAndStructors(AppleH16CamInUserClient, IOUserClient)
static_assert(sizeof(AppleH16CamIn) <= 4096U, "AppleH16CamIn instance must fit well below 16 KiB OSMetaClass limit");
static_assert(sizeof(AppleH16CamInUserClient) <= 4096U, "AppleH16CamInUserClient instance must fit well below 16 KiB OSMetaClass limit");

extern "C" void fuxi_apple_h16_camin_start(void)
{
    static bool started = false;
    if (started) return;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        native_h16_stats[0] = -10;
        return;
    }
    fuxi_apple_h16_camin_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        native_h16_stats[0] = -11;
        return;
    }

    /* Prefer the /arm-io/isp IOService nub created by CameraProbe; fall back to platform. */
    IOService *parent = nullptr;
    IORegistryEntry *ispEntry = IORegistryEntry::fromPath("/arm-io/isp", gIODTPlane);
    if (ispEntry) {
        parent = OSDynamicCast(IOService, ispEntry);
    }
    if (!parent) {
        parent = IOService::getPlatform();
    }
    if (!parent) {
        OSSafeReleaseNULL(ispEntry);
        native_h16_stats[0] = -12;
        return;
    }

    AppleH16CamIn *svc = OSTypeAlloc(AppleH16CamIn);
    if (!svc || !svc->init() || !svc->attach(parent) || !svc->startH16Service(ispEntry)) {
        if (svc) svc->release();
        OSSafeReleaseNULL(ispEntry);
        return;
    }
    svc->release();
    OSSafeReleaseNULL(ispEntry);
    started = true;
}

#endif  // KERNEL || XNU_KERNEL_PRIVATE
