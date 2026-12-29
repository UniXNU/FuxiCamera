// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * FuxiAppleH16CamIn.cpp - Pure-kernel V57AP iOS 27.0.1 (24A446) AppleH16CamIn +
 * AppleH16CamInUserClient bridge for Xiaomi 13 (fuxi, SM8550).
 *
 * Architecture:
 *   - Subclasses built-in XNU IOService and IOUserClient directly (zero external kext
 *     vtable patching; late OSMetaClass registration via strip_mod_init()).
 *   - Operates in clean non-Exclave IOSurface streaming mode (plat=0x63, ver=0x12,
 *     rev=0x18a, SEL 91=0, SEL 92=0, SEL 88=Unsupported, SEL 89=Error).
 *   - Delegates all V57AP protocol state, authentic Apple sensor IDs (0x0904/0x0914/
 *     0x0972/0x0973), the telephoto as channel 1 on platform 0x61 (h16-plat=0x61),
 *     212 B SensorConfig, 16-field 0x010d/SEL 14, 8,476 B SEL 95 LSC NVM, 7x int64 Q7.56
 *     SEL 102 LSC poly, 79-slot META/STILL_META writer, and 64-entry diag ring to the
 *     pure-C heap-allocated FuxiH16Controller so sizeof(AppleH16CamIn) stays << 4 KiB.
 *   - 100% pure-hardware zero-copy DMA: SEL 81 pins scatter-gather 16 KiB IOSurface pages
 *     once via IOMemoryDescriptor::getPhysicalSegment() into SM8550 APPS SMMU CB_IFE | CB_ICP
 *     (NC-OS 0x44, SH=2) with one-time kIOMemoryIncoherentIOFlush and ZERO CPU IOMemoryMap*
 *     for YUV pixel surfaces (only small META/STILL_META surfaces use CPU VA for the 79-slot
 *     metadata struct). SEL 6 submits pinned IOVAs directly to Titan 780 IFE/IPE/BPS hardware
 *     with ZERO CPU pixel computation; SEL 82 enforces in_flight_dma == 0 before TLBIVAL+TLBSYNC
 *     unmap so hardware DMA never faults on torn-down PTEs.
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
extern void nanoseconds_to_absolutetime(uint64_t nanoseconds, uint64_t *result);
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

/* IOSurface's call after a device has written a surface: it advances the seed that the surface's users compare
 * (IOSurfaceGetSeed) unless options has bit 0. AppleH16CameraInterface makes it for its buffers in 24A446
 * (0xfffffe000a336048). The board's binding overrides this. */
__attribute__((weak, noinline)) IOReturn native_legacy_surface_device_unlock(OSObject *surface, uint32_t options)
{
    (void)surface; (void)options;
    return kIOReturnUnsupported;
}

/* Optional V57AP planar IOSurface getters (overridden by strong board fixture symbols). */
#ifndef QCOM_CAM_HOST_PLANE_GETTERS_DEFINED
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
#endif

volatile int32_t native_h16_stats[16];
}

class AppleH16CamIn;
class AppleH16CamInUserClient;

/* Thin accessor for IOUserClient protected static async helpers. */
struct H16AsyncHelper : public IOUserClient {
    /* MUST use the 5-arg overload passing client task so XNU sets kIOUCAsync64Flag (bit 0 of ref[0])!
     * The 4-arg overload preserves ref[0]&3 (0 on zero-init), causing _sendAsyncResult64 to emit a
     * 32-bit OSNotificationHeader that truncates arm64e PACIZA callback pointers and crashes
     * cameracaptured with EXC_ARM_PAC_FAIL in IODispatchCalloutFromCFMessage + 276. */
    static void setRef(OSAsyncReference64 ref, mach_port_t wake,
                       mach_vm_address_t cb, io_user_reference_t refcon, task_t task) {
        IOUserClient::setAsyncReference64(ref, wake, cb, refcon, task);
    }
    static IOReturn sendResult(OSAsyncReference64 ref, IOReturn status,
                               io_user_reference_t *args, UInt32 count) {
        return IOUserClient::sendAsyncResult64(ref, status, args, count);
    }
};

namespace {

constexpr uint32_t kPreMapCap       = 256U;
constexpr uint32_t kPendingBufCap   = 256U; /* >= 4 streams * QCOM_CAM_ZC_QUEUE_CAP (64) */
constexpr uint32_t kPendingMetaCap  = 64U;  /* Per-channel primed META / STILL_META / AuxMeta FIFO */
constexpr uint32_t kPendingSecCap   = 64U;  /* Per-channel pending SecondaryScaler FIFO */
constexpr uint32_t kMaxSendItems    = 128U;
constexpr uint32_t kMaxCmdBytes     = 65536U;
constexpr uint32_t kMaxLogCmds      = 512U;
constexpr uint32_t kMaxLogSels      = 512U;
constexpr uint32_t kMaxLogBufs      = 96U;
constexpr uint32_t kMaxSeenUnhandled = 32U;
constexpr uint32_t kMaxSeenErrSel   = 32U;
constexpr uint32_t kMaxSgRunsCap    = 65536U;
constexpr uint64_t kMaxMetaBytes    = (512ULL << 10);
constexpr uint64_t kMaxPhysAddr40   = (1ULL << 40);

/* Full 27-mode surface caps (50MP IMX800 = 8192x6144, 32MP OV32C = 6560x4928, 8K = 7680x4320). */
constexpr uint32_t kMaxSurfaceW     = 8192U;
constexpr uint32_t kMaxSurfaceH     = 6144U;
constexpr uint64_t kMaxSurfaceBytes = (256ULL << 20);

constexpr uint32_t kFmt420f         = 0x34323066U; /* '420f' linear NV12 full-range */
constexpr uint32_t kFmt420v         = 0x34323076U; /* '420v' linear NV12 video-range */
constexpr uint32_t kFmtBgra         = 0x42475241U; /* 'BGRA' linear 32bpp */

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

/* Two-plane 4:2:0 formats the IPE writes without a copy */
inline bool isDirectFormat(uint32_t fmt)
{
    return qcom_cam_px_is_nv12(fmt) || qcom_cam_px_is_p010(fmt) || qcom_cam_px_is_tp10(fmt);
}

inline bool isPixelSurface(uint32_t fmt, uint32_t planes, uint32_t w, uint32_t h)
{
    if (fmt == kFmt420f || fmt == kFmt420v || fmt == kFmtBgra || isRaw10Format(fmt)) {
        return true;
    }
    return (planes >= 2U && w >= 64U && h >= 64U);
}

/* Flush CPU-written 79-slot META/STILL_META struct only (NEVER called on pixel surfaces!). */
inline void flushMetaForClient(const void *va, uint64_t bytes)
{
    if (!va || bytes == 0ULL) return;
    const uint8_t *p = static_cast<const uint8_t *>(va);
    uint64_t rem = bytes;
    while (rem > 0ULL) {
        const uint32_t chunk = (rem > 0x7FFFFFFFULL) ? 0x7FFFFFFFU : static_cast<uint32_t>(rem);
        flush_dcache64(reinterpret_cast<addr64_t>(p), chunk, 0);
        p += chunk;
        rem -= chunk;
    }
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

/* Zero-copy SEL 81 / SEL 82 pre-mapped IOSurface record (zero_copy_smmu_iosurface_spec §1.3.3). */
struct PreMappedSurface {
    bool                in_use;
    bool                is_meta_surface;
    bool                pending_unmap;
    bool                hw_direct_ok;
    uint32_t            surface_id;
    task_t              owner_task;
    OSObject           *surface;         /* +1 retained */
    /* Pixel surfaces: SMMU NC-OS IOVA pinned once at SEL 81 (ZERO CPU IOMemoryMap*!) */
    IOMemoryDescriptor *desc;            /* +1 retained & prepared(kIODirectionInOut) */
    uint64_t            iova_base;       /* 4 KiB-aligned contiguous CAMSS IOVA */
    uint64_t            iova_bytes;
    uint32_t            mapped_cb_mask;  /* QCOM_CAM_SMMU_CB_MASK_IFE | CB_MASK_ICP */
    uint32_t            p0_off, p0_str, p0_w, p0_h, p0_sz;
    uint32_t            p1_off, p1_str, p1_h, p1_sz;
    uint32_t            pixel_format;
    volatile uint32_t   in_flight_dma;   /* >0 while programmed into IFE/IPE/BPS hardware */
    /* Small META/STILL_META surfaces ONLY: CPU map for writing 79-slot metadata struct */
    IOMemoryMap        *meta_map;        /* +1 retained (nullptr for all pixel surfaces!) */
    uint8_t            *meta_va;
    IOByteCount         meta_len;
};

struct DetachedSurface {
    OSObject           *surface;
    IOMemoryDescriptor *desc;
    IOMemoryMap        *meta_map;
    uint64_t            iova_base;
    uint64_t            iova_bytes;
    uint32_t            mapped_cb_mask;
    bool                is_meta;
};

inline void teardownDetachedSurface(const DetachedSurface &d)
{
    if (!d.is_meta && d.iova_base != 0ULL && d.iova_bytes != 0ULL) {
        (void)qcom_camera_smmu_unmap_surface(d.iova_base, d.iova_bytes, d.mapped_cb_mask);
    }
    if (d.meta_map) {
        d.meta_map->release();
    }
    if (d.desc) {
        (void)d.desc->complete(kIODirectionInOut);
        d.desc->release();
    }
    if (d.surface) {
        d.surface->release();
    }
}

/* Queued standalone META / STILL_META / AuxMeta item awaiting pixel pairing (NEVER completed early!). */
struct PendingMetaItem {
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 surface_id;
    uint32_t                 pool_id;
    OSObject                *surface;     /* +1 retained */
    IOMemoryMap             *map;         /* +1 retained (may be nullptr) */
    uint8_t                 *va;
    IOByteCount              len;
    uint64_t                 batch_tag;   /* Non-zero while owned by in-progress SEL 6 batch for rollback */
    uint64_t                 callback;
    uint64_t                 refcon;
    mach_port_t              wake_port;
    OSAsyncReference64       async_ref;
};

/* Queued SecondaryScaler (pt = 0x09) item awaiting dual-scaler pairing onto IPE VIDEO_OUT. */
struct PendingSecItem {
    bool                     attaching;      /* Guard while qcom_camera_attach_zero_copy_video is in flight */
    bool                     flush_pending;  /* Set by drainChannelPendingQueues if flushed while attaching */
    uint8_t                  pad0[2];
    IOReturn                 flush_status;   /* Completion status when flush_pending == true */
    uint32_t                 surface_id;
    uint64_t                 cookie;
    uint64_t                 batch_tag;      /* Non-zero while owned by in-progress SEL 6 batch for rollback */
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 pool_id;
    uint32_t                 premap_idx;  /* in_flight_dma incremented while queued / in-flight */
    uint32_t                 pixel_format;
    uint32_t                 y_stride;
    uint32_t                 uv_stride;
    uint16_t                 w;
    uint16_t                 h;
    uint64_t                 y_iova;
    uint64_t                 uv_iova;
    uint64_t                 callback;
    uint64_t                 refcon;
    mach_port_t              wake_port;
    OSAsyncReference64       async_ref;
};

struct MetaFifo {
    PendingMetaItem items[kPendingMetaCap];
    uint32_t        head;
    uint32_t        tail;
    uint32_t        count;
};

struct SecFifo {
    PendingSecItem  items[kPendingSecCap];
    uint32_t        head;
    uint32_t        tail;
    uint32_t        count;
};

struct ChannelQueues {
    MetaFifo meta;       /* pt = 0x00 (META) */
    MetaFifo still_meta; /* pt = 0x08 (STILL_META) */
    MetaFifo aux_meta;   /* pt = 0x19 (PDE_META) / 0x26 (AUX_META) */
    SecFifo  secondary;  /* pt = 0x09 (SecondaryScaler) */
};

/* Tracks a live hardware DMA job submitted to Titan 780 IFE/IPE/BPS until hardware completion. */
struct InflightHwJob {
    bool                     valid;
    bool                     has_meta;
    bool                     has_sec;
    bool                     is_still;
    uint64_t                 cookie;
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 channel;
    uint32_t                 stream_idx;
    /* Pinned primary pixel surface reference (in_flight_dma incremented at submit, decremented on HW done) */
    uint32_t                 px_surface_id;
    uint32_t                 px_pool_id;
    uint32_t                 px_premap_idx;
    uint16_t                 px_w;
    uint16_t                 px_h;
    uint64_t                 px_callback;
    uint64_t                 px_refcon;
    mach_port_t              px_wake_port;
    OSAsyncReference64       px_async_ref;
    /* Optional paired SecondaryScaler (pt = 0x09) surface rendered in parallel via IPE VIDEO_OUT */
    uint64_t                 sec_cookie;
    uint32_t                 sec_surface_id;
    uint32_t                 sec_pool_id;
    uint32_t                 sec_premap_idx;
    uint16_t                 sec_w;
    uint16_t                 sec_h;
    uint64_t                 sec_callback;
    uint64_t                 sec_refcon;
    mach_port_t              sec_wake_port;
    OSAsyncReference64       sec_async_ref;
    /* Optional paired 79-slot META/STILL_META surface (CPU-written on HW completion) */
    uint32_t                 meta_surface_id;
    uint32_t                 meta_pool_id;
    uint64_t                 meta_batch_tag;
    OSObject                *meta_surface; /* +1 retained */
    IOMemoryMap             *meta_map;     /* +1 retained */
    uint8_t                 *meta_va;
    IOByteCount              meta_len;
    uint64_t                 meta_callback;
    uint64_t                 meta_refcon;
    mach_port_t              meta_wake_port;
    OSAsyncReference64       meta_async_ref;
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

uint32_t readDtBoolOrU32(IORegistryEntry *entry, const char *key, uint32_t def_val)
{
    if (!entry || !key) return def_val;
    OSObject *obj = entry->getProperty(key);
    if (!obj) return def_val;
    if (OSData *d = OSDynamicCast(OSData, obj)) {
        const unsigned len = d->getLength();
        if (len >= 4U) {
            uint32_t v = 0U;
            memcpy(&v, d->getBytesNoCopy(), 4U);
            return v ? 1U : 0U;
        }
        if (len >= 1U) {
            uint8_t b = 0U;
            memcpy(&b, d->getBytesNoCopy(), 1U);
            return b ? 1U : 0U;
        }
    } else if (OSNumber *n = OSDynamicCast(OSNumber, obj)) {
        return n->unsigned32BitValue() ? 1U : 0U;
    } else if (OSBoolean *b = OSDynamicCast(OSBoolean, obj)) {
        return b->getValue() ? 1U : 0U;
    }
    return def_val;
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

/* ---- FuxiH16Ops bridge callbacks -> QcomCameraDarwin ---- */
int opsChannelProbed(void *, uint32_t ch, uint32_t *out_chip_id)
{
    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    switch (ch) {
    case FUXI_H16_CH_REAR_WIDE:
        if (out_chip_id) *out_chip_id = info.rear_chip_id;
        return info.rear_probed ? 1 : 0;
    case FUXI_H16_CH_REAR_TELE:
        if (out_chip_id) *out_chip_id = info.tele_chip_id;
        return info.tele_probed ? 1 : 0;
    case FUXI_H16_CH_FRONT:
        if (out_chip_id) *out_chip_id = info.front_chip_id;
        return info.front_probed ? 1 : 0;
    case FUXI_H16_CH_REAR_ULTRAWIDE:
        if (out_chip_id) *out_chip_id = info.ultra_chip_id;
        return info.ultra_probed ? 1 : 0;
    default:
        if (out_chip_id) *out_chip_id = 0U;
        return 0;
    }
}

int opsGetEeprom(void *, QcomCamSensorId sid, QcomCamEepromCal *out) { return qcom_camera_get_eeprom(sid, out); }
int opsGetLsc(void *, QcomCamSensorId sid, QcomCamLscTable *out)     { return qcom_camera_get_lsc(sid, out); }
int opsStartStream(void *, uint32_t st, QcomCamModeId mode)          { return qcom_camera_start_stream(st, mode); }
void opsStopStream(void *, uint32_t st)                              { qcom_camera_stop_stream(st); }
int opsSetMode(void *, uint32_t st, QcomCamModeId mode)              { return qcom_camera_set_mode(st, mode); }
int opsSetFocusAuto(void *, uint32_t st, int en)                     { return qcom_camera_set_focus_auto(st, en); }
int opsSetFocusDac(void *, uint32_t st, uint16_t dac)                { return qcom_camera_set_focus_dac(st, dac); }
int opsSetAfRoi(void *, uint32_t st, const QcomCamAfRoi *roi)        { return qcom_camera_set_af_roi(st, roi); }
int opsUpdateFaceRoi(void *, uint32_t st, const QcomCamAfRoi *roi, int p) { return qcom_camera_update_face_roi(st, roi, p); }
int opsTriggerAf(void *, uint32_t st)                                { return qcom_camera_trigger_af(st); }
int opsHintAf(void *, uint32_t st)                                   { return qcom_camera_hint_af(st); }
int opsCaptureStills(void *, uint32_t st, const QcomCamStillFrame *f, uint32_t n)
{
    const int rc = qcom_camera_capture_stills(st, f, n);
    for (uint32_t i = 0U; i < n; ++i) {
        IOLog("[fuxi-h16] still st=%u %u/%u bias=%d manual=%u gain=%u time=%u us rc=%d\n", st, i + 1U, n,
              static_cast<int>(f[i].bias_q8), f[i].manual, f[i].gain_q8, f[i].time_us, rc);
    }
    return rc;
}
int opsFrameExposure(void *, uint32_t st, uint64_t sof, QcomCamAePending *out) { return qcom_camera_frame_exposure(st, sof, out); }
int opsSetAeAuto(void *, uint32_t st, int en)                        { return qcom_camera_set_ae_auto(st, en); }
int opsSetAeLock(void *, uint32_t st, int lk)                        { return qcom_camera_set_ae_lock(st, lk); }
int opsSetAeBias(void *, uint32_t st, int32_t bias)                  { return qcom_camera_set_ae_bias(st, bias); }
int opsSetAeRoi(void *, uint32_t st, const QcomCamAeRoi *roi)        { return qcom_camera_set_ae_roi(st, roi); }
int opsSetAeMetering(void *, uint32_t st, QcomCamAeMeterMode m)      { return qcom_camera_set_ae_metering(st, m); }
int opsSetAeMaxGain(void *, uint32_t st, uint32_t cap)               { return qcom_camera_set_ae_max_gain(st, cap); }
int opsSetManualAe(void *, uint32_t st, uint64_t ns, uint32_t g)     { return qcom_camera_set_manual_ae(st, ns, g); }
int opsSetAwbLock(void *, uint32_t st, int lk)                       { return qcom_camera_set_awb_lock(st, lk); }
int opsSetWbAuto(void *, uint32_t st, int en)                        { return qcom_camera_set_wb_auto(st, en); }
int opsSetManualAwb(void *, uint32_t st, uint32_t r, uint32_t g, uint32_t b) { return qcom_camera_set_manual_awb(st, r, g, b); }
int opsSetOisMode(void *, uint32_t st, QcomCamOisMode m)             { return qcom_camera_set_ois_mode(st, m); }
int opsSetOisGyroRole(void *, uint32_t st, int master)               { return qcom_camera_set_ois_gyro_role(st, master); }
int opsReadOisHall(void *, uint32_t st, QcomCamOisHallBatch *o)     { return qcom_camera_read_ois_hall(st, o); }
int opsReadMotion(void *, uint32_t st, QcomCamMotionBatch *o)       { return qcom_camera_read_motion(st, o); }
int opsSetEisEnable(void *, uint32_t st, int en)                     { return qcom_camera_set_eis_enable(st, en); }
int opsSetFrameSkip(void *, uint32_t st, uint32_t ratio)              { return qcom_camera_set_frame_skip(st, ratio); }
int opsSetFpsLimit(void *, uint32_t st, uint32_t fps_q8)              { return qcom_camera_set_fps_limit(st, fps_q8); }
int opsSetIspQuality(void *, uint32_t st, QcomCamIspQuality q)       { return qcom_camera_set_isp_quality(st, q); }
int opsFlashAvail(void *)                                            { return qcom_camera_flash_available(); }
int opsSetFlashMode(void *, uint32_t st, uint32_t m)                 { return qcom_camera_set_flash_mode(st, static_cast<QcomCamFlashMode>(m)); }
int opsSetTorchCct(void *, uint32_t lvl, uint32_t warm)              { return qcom_camera_set_torch_cct(lvl, warm); }
int opsGet3a(void *, uint32_t st, QcomCamera3ATelemetry *out)        { return qcom_camera_get_3a_telemetry(st, out); }
int opsGetFocus(void *, uint32_t st, QcomCamAfState *out)            { return qcom_camera_get_focus_state(st, out); }
int opsGetPdafActive(void *, uint32_t st, uint8_t *out_active)
{
    QcomCamPdafTelemetry pt{};
    if (qcom_camera_get_pdaf_telemetry(st, &pt) == 0) {
        if (out_active) *out_active = pt.pd_active ? 1U : 0U;
        return 0;
    }
    if (out_active) *out_active = 0U;
    return -1;
}
uint64_t opsNowAbs(void *)  { return mach_absolute_time(); }
/* The system counter and mach time run at different rates, so convert the age of the event. */
uint64_t opsQtimerNsToAbs(void *, uint64_t qtimer_ns)
{
    const uint64_t now_ns = qcom_cam_csid_qtimer_to_ns(qcom_camera_qtimer_ticks());
    const uint64_t now    = mach_absolute_time();
    uint64_t delta = 0ULL;
    if (qtimer_ns <= now_ns) {
        nanoseconds_to_absolutetime(now_ns - qtimer_ns, &delta);
        return now - delta;
    }
    nanoseconds_to_absolutetime(qtimer_ns - now_ns, &delta);
    return now + delta;
}
uint64_t opsNowCont(void *) { return mach_continuous_time(); }

}  // namespace


/* TMP_CAMDBG: live H16 ABI inspection & Slot 0/1/metaBuf hot-patch state (remove in Phase C) */
namespace {
struct H16DbgMetaPoke {
    uint8_t  valid;
    uint8_t  slot;
    uint8_t  width;
    uint8_t  pad;
    uint32_t off;
    uint32_t val;
};
struct H16DbgCispRec {
    uint16_t op;
    uint16_t sz;
    uint8_t  ch;
    uint8_t  unh;
    uint16_t st;
    int32_t  rc;
    uint32_t w[4];
    uint32_t r[4];
};
struct H16DbgMetaRec {
    uint32_t valid;
    uint32_t ch;
    uint32_t seq;
    uint32_t has_meta;
    uint32_t meta_len;
    uint32_t wrote;
    uint16_t px_w, px_h;
    uint16_t is_still;
    uint16_t snap_len;
};
constexpr uint32_t kH16DbgMaxPokes = 16U;
constexpr uint32_t kH16DbgCispCap  = 48U;
constexpr uint32_t kH16DbgSnapMax  = 0x5800U;
H16DbgMetaPoke gH16DbgPokes[kH16DbgMaxPokes];
H16DbgCispRec  gH16DbgCisp[kH16DbgCispCap];
uint32_t       gH16DbgCispWr = 0U;
struct H16DbgOpRec {
    uint32_t key;   /* op << 8 | ch, 0 = free */
    uint32_t count;
    uint32_t last;  /* gH16DbgCispWr at the last use */
    uint32_t w[10];
};
constexpr uint32_t kH16DbgOpCap = 640U;
H16DbgOpRec    gH16DbgOps[kH16DbgOpCap];
H16DbgMetaRec  gH16DbgLastMeta;
uint8_t        gH16DbgMetaSnap[kH16DbgSnapMax];
uint32_t       gH16DbgPokeLock = 0U;
}

class AppleH16CamIn : public IOService {
    OSDeclareDefaultStructors(AppleH16CamIn)

    friend class AppleH16CamInUserClient;

    /* Lock hierarchy: fCtrlLock (outer) -> fLock (inner leaf, premap/inflight table only).
     * NEVER hold fLock across qcom_camera_smmu_*(), qcom_camera_submit_zero_copy_job(), or sendAsyncResult64()! */
    IOLock            *fCtrlLock = nullptr;
    thread_t volatile  fCtrlLockOwner = nullptr;
    IOLock            *fLock = nullptr;

    struct CtrlLockGuard {
        AppleH16CamIn *self;
        bool           acquired;
        explicit CtrlLockGuard(AppleH16CamIn *s) : self(s), acquired(false) {
            thread_t me = current_thread();
            if (__atomic_load_n(&self->fCtrlLockOwner, __ATOMIC_ACQUIRE) != me) {
                IOLockLock(self->fCtrlLock);
                __atomic_store_n(&self->fCtrlLockOwner, me, __ATOMIC_RELEASE);
                acquired = true;
            }
        }
        ~CtrlLockGuard() {
            if (acquired) {
                __atomic_store_n(&self->fCtrlLockOwner, nullptr, __ATOMIC_RELEASE);
                IOLockUnlock(self->fCtrlLock);
            }
        }
    };
    OSObject          *fSurfaceRoot = nullptr;
    FuxiH16Controller *fCtrl = nullptr; /* Heap-allocated so sizeof(AppleH16CamIn) << 4 KiB */
    uint8_t           *fSetfileBuf[FUXI_H16_MAX_CHANNELS]{};
    uint32_t           fSetfileSize[FUXI_H16_MAX_CHANNELS]{};

    uint32_t           fTotalBufsSent = 0U;
    uint32_t           fTotalBufsReturned = 0U;
    uint32_t           fSel6FailCount = 0U;
    uint32_t           fSel13FailCount = 0U;
    int32_t            fLastStartRc = 0;
    uint32_t           fLastS54Mask = 0U;
    int32_t            fLastZcRc = 0;
    uint32_t           fLogCmdCount = 0U;
    uint32_t           fLogSelCount = 0U;
    uint32_t           fLogBufCount = 0U;
    uint32_t           fSeenUnhandledKeys[kMaxSeenUnhandled]{};
    uint32_t           fSeenUnhandledCount = 0U;
    uint32_t           fSeenErrSelKeys[kMaxSeenErrSel]{};
    uint32_t           fSeenErrSelCount = 0U;
    uint32_t           fLastDiagPubFail = 0U;
    uint32_t           fLastDiagPubUnique = 0U;

    PreMappedSurface  *fPreMapped = nullptr;
    InflightHwJob     *fInflightJobs = nullptr;
    ChannelQueues     *fChQueues = nullptr;
    uint64_t           fNextJobCookie = 1ULL;
    uint32_t           fChannelSeq[FUXI_H16_MAX_CHANNELS]{};

    static void opsNotifyStrobeProp(void *ctx, int enabled) {
        if (auto *self = static_cast<AppleH16CamIn *>(ctx)) {
            self->setProperty("StrobeState", enabled ? kOSBooleanTrue : kOSBooleanFalse);
        }
    }

    static void onHwFrameCompleteThunk(void *ctx, uint32_t stream_idx,
                                       const QcomCamZeroCopyTarget *target, int status) {
        if (auto *self = static_cast<AppleH16CamIn *>(ctx)) {
            self->onHwFrameComplete(stream_idx, target, status);
        }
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

    void publishChannelProperties() {
        for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
            uint32_t chip_id = 0U;
            if (ch == FUXI_H16_CH_REAR_TELE && !fCtrl->tele_enabled) continue;
            if (!opsChannelProbed(nullptr, ch, &chip_id)) continue;

            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            if (!fuxi_h16_channel_to_sensor(ch, &sid, nullptr)) continue;
            QcomCamEepromCal cal{};
            const bool has_cal = (qcom_camera_get_eeprom(sid, &cal) == 0);

            FuxiH16ChannelInfo ci{};
            if (!fuxi_h16_fill_channel_info(ch, 1U, chip_id,
                                                 has_cal ? &cal : nullptr, &ci)) {
                continue;
            }
            const char *snum_key = nullptr;
            const char *mod_key  = nullptr;
            const char *act_key  = nullptr;
            if (ch == FUXI_H16_CH_REAR_WIDE) {
                snum_key = "BackCameraSNUM";
                mod_key  = "BackCameraModuleSerialNumString";
                act_key  = "BackCameraModuleFocusActuatorID";
            } else if (ch == FUXI_H16_CH_REAR_TELE) {
                snum_key = "BackTeleCameraSNUM";
                mod_key  = "BackTeleCameraModuleSerialNumString";
                act_key  = "BackTeleCameraModuleFocusActuatorID";
            } else if (ch == FUXI_H16_CH_FRONT) {
                mod_key  = "FrontCameraModuleSerialNumString";
                act_key  = "FrontCameraModuleFocusActuatorID";
            } else if (ch == FUXI_H16_CH_REAR_ULTRAWIDE) {
                snum_key = "BackSuperWideCameraSNUM";
                mod_key  = "BackSuperWideCameraModuleSerialNumString";
                act_key  = "BackSuperWideCameraModuleFocusActuatorID";
            }
            if (snum_key) setProperty(snum_key, ci.camera_snum);
            if (mod_key)  setProperty(mod_key, ci.module_sn);
            if (act_key && ci.has_focus_actuator) {
                setProperty(act_key, ci.focus_actuator_id, 8);
            }
        }
        setProperty("FrontIRStructuredLightProjectorSerialNumString", "XXXXXXXX");
    }

    PreMappedSurface *findPreMappedLocked(uint32_t surface_id, task_t task, uint32_t *out_idx = nullptr) {
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                if (out_idx) *out_idx = i;
                return &fPreMapped[i];
            }
        }
        return nullptr;
    }

    static DetachedSurface detachPreMappedLocked(PreMappedSurface &pm) {
        DetachedSurface det{};
        det.surface        = pm.surface;
        det.desc           = pm.desc;
        det.meta_map       = pm.meta_map;
        det.iova_base      = pm.iova_base;
        det.iova_bytes     = pm.iova_bytes;
        det.mapped_cb_mask = pm.mapped_cb_mask;
        det.is_meta        = pm.is_meta_surface;
        memset(&pm, 0, sizeof(pm));
        return det;
    }

    /*
     * SEL 81: Zero-Copy Scatter-Gather IOSurface SMMU Pinning (zero_copy_smmu_iosurface_spec §1.3.3).
     *   - Pixel surfaces ('420f'/'420v'/RAW10/2-plane): ZERO CPU IOMemoryMap*!
     *     Wire once via desc->prepare(kIODirectionInOut), perform ONE-TIME
     *     desc->performOperation(kIOMemoryIncoherentIOFlush, 0, total_bytes), walk
     *     desc->getPhysicalSegment(off, &seg_len, kIOMemoryMapperNone), coalesce contiguous
     *     4 KiB runs, and batch-map NC-OS (0x44, SH=2) into CB_IFE | CB_ICP!
     *   - Small META/STILL_META surfaces ONLY: CPU-map once for writing the 79-slot metadata struct.
     */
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

        IOMemoryDescriptor *md = native_legacy_surface_descriptor(surf);
        if (!md) {
            surf->release();
            return kIOReturnBadArgument;
        }
        const IOByteCount total_bytes = md->getLength();
        if (total_bytes == 0U || total_bytes > kMaxSurfaceBytes) {
            surf->release();
            return kIOReturnBadArgument;
        }

        const uint32_t w      = static_cast<uint32_t>(native_legacy_surface_width(surf));
        const uint32_t h      = static_cast<uint32_t>(native_legacy_surface_height(surf));
        const uint32_t stride = static_cast<uint32_t>(native_legacy_surface_stride(surf));
        const uint32_t fmt    = native_legacy_surface_format(surf);
        const uint32_t planes = native_legacy_surface_planes(surf);
        const bool is_pixel   = isPixelSurface(fmt, planes, w, h);

        PreMappedSurface staged{};
        staged.in_use          = true;
        staged.is_meta_surface = !is_pixel;
        staged.surface_id      = surface_id;
        staged.owner_task      = task;
        staged.surface         = surf;
        staged.pixel_format    = fmt;

        if (!is_pixel) {
            /* Metadata surface (79-slot META/STILL_META): CPU-mapped only, no SMMU map required. */
            if (total_bytes > kMaxMetaBytes) {
                surf->release();
                return kIOReturnBadArgument;
            }
            IOMemoryMap *mmap = md->map(kIOMapAnywhere);
            if (!mmap) {
                surf->release();
                return kIOReturnVMError;
            }
            uint8_t *mva = reinterpret_cast<uint8_t *>(mmap->getVirtualAddress());
            IOByteCount mlen = mmap->getLength();
            if (!mva || mlen == 0U) {
                mmap->release();
                surf->release();
                return kIOReturnVMError;
            }
            staged.meta_map = mmap;
            staged.meta_va  = mva;
            staged.meta_len = mlen;
        } else {
            /* Pixel surface: STRICTLY ZERO CPU IOMemoryMap*! Pin scatter-gather into SMMU NC-OS. */
            if ((total_bytes & 0xFFFULL) != 0ULL) {
                surf->release();
                return kIOReturnBadArgument;
            }
            md->retain();
            const IOReturn pr = md->prepare(kIODirectionInOut);
            if (pr != kIOReturnSuccess) {
                md->release();
                surf->release();
                return pr;
            }
            /* ONE-TIME cache eviction of stale CPU dirty lines (ZERO per-frame flush!) */
            (void)md->performOperation(kIOMemoryIncoherentIOFlush, 0U, total_bytes);

            const uint64_t pages = (static_cast<uint64_t>(total_bytes) + 4095ULL) >> 12;
            const uint32_t max_runs = (pages > kMaxSgRunsCap) ? kMaxSgRunsCap
                                                              : static_cast<uint32_t>(pages ? pages : 1ULL);
            const size_t seg_alloc_bytes = static_cast<size_t>(max_runs) * sizeof(QcomCamSmmuSgSeg);
            auto *segs = static_cast<QcomCamSmmuSgSeg *>(IOMalloc(seg_alloc_bytes));
            if (!segs) {
                (void)md->complete(kIODirectionInOut);
                md->release();
                surf->release();
                return kIOReturnNoMemory;
            }

            IOByteCount off = 0U;
            size_t run_cnt = 0U;
            bool sg_ok = true;
            while (off < total_bytes) {
                IOByteCount seg_len = 0U;
                const addr64_t pa = md->getPhysicalSegment(off, &seg_len, kIOMemoryMapperNone);
                if (pa == 0ULL || seg_len == 0U ||
                    (pa & 0xFFFULL) != 0ULL || (seg_len & 0xFFFULL) != 0ULL ||
                    pa + static_cast<uint64_t>(seg_len) > kMaxPhysAddr40) {
                    sg_ok = false;
                    break;
                }
                if (off + seg_len > total_bytes) {
                    seg_len = total_bytes - off;
                }
                if (run_cnt > 0U &&
                    segs[run_cnt - 1U].pa + segs[run_cnt - 1U].len == pa) {
                    segs[run_cnt - 1U].len += static_cast<uint64_t>(seg_len);
                } else {
                    if (run_cnt >= max_runs) {
                        sg_ok = false;
                        break;
                    }
                    segs[run_cnt].pa  = pa;
                    segs[run_cnt].len = static_cast<uint64_t>(seg_len);
                    run_cnt++;
                }
                off += seg_len;
            }

            uint64_t iova_base = 0ULL, iova_bytes = 0ULL;
            const uint32_t cb_mask = QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP;
            const int mrc = (sg_ok && run_cnt > 0U)
                                ? qcom_camera_smmu_map_surface(segs, run_cnt, cb_mask, &iova_base, &iova_bytes)
                                : -1;
            IOFree(segs, seg_alloc_bytes);
            if (mrc != 0 || iova_base == 0ULL || iova_bytes < static_cast<uint64_t>(total_bytes)) {
                (void)md->complete(kIODirectionInOut);
                md->release();
                surf->release();
                return kIOReturnNoResources;
            }

            /* Extract planar NV12 / RAW10 geometry for zero-copy IFE/IPE/BPS DMA programming. */
            uint64_t p0_off = 0ULL, p0_str = 0ULL, p0_w = 0ULL, p0_h = 0ULL, p0_sz = 0ULL;
            uint64_t p1_off = 0ULL, p1_str = 0ULL, p1_h = 0ULL, p1_sz = 0ULL;
            if (planes >= 2U) {
                p0_off = fuxi_surface_plane_offset(surf, 0U);
                p0_str = fuxi_surface_plane_stride(surf, 0U);
                p0_w   = fuxi_surface_plane_width(surf, 0U);
                p0_h   = fuxi_surface_plane_height(surf, 0U);
                p0_sz  = fuxi_surface_plane_size(surf, 0U);
                p1_off = fuxi_surface_plane_offset(surf, 1U);
                p1_str = fuxi_surface_plane_stride(surf, 1U);
                p1_h   = fuxi_surface_plane_height(surf, 1U);
                p1_sz  = fuxi_surface_plane_size(surf, 1U);
            }
            const uint32_t dst_w = (p0_w >= 64ULL && p0_w <= kMaxSurfaceW) ? static_cast<uint32_t>(p0_w) : w;
            const uint32_t dst_h = (p0_h >= 64ULL && p0_h <= kMaxSurfaceH) ? static_cast<uint32_t>(p0_h) : h;
            const uint32_t fb_str = (stride != 0U) ? stride : dst_w;
            const uint32_t y_str  = (p0_str >= dst_w && p0_str <= 0xFFFFFFFFULL)
                                        ? static_cast<uint32_t>(p0_str) : fb_str;
            const uint32_t uv_str = (p1_str >= dst_w && p1_str <= 0xFFFFFFFFULL)
                                        ? static_cast<uint32_t>(p1_str) : y_str;
            const uint32_t y_off  = (planes >= 2U && p0_str != 0ULL) ? static_cast<uint32_t>(p0_off) : 0U;
            const uint32_t uv_h   = (p1_h != 0ULL) ? static_cast<uint32_t>(p1_h) : (dst_h / 2U);
            const uint64_t uv_off_u64 = (planes >= 2U && p1_off != 0ULL)
                                            ? p1_off
                                            : (static_cast<uint64_t>(y_off) +
                                               static_cast<uint64_t>(y_str) * static_cast<uint64_t>(dst_h));
            const uint32_t uv_off = (uv_off_u64 <= 0xFFFFFFFFULL) ? static_cast<uint32_t>(uv_off_u64) : 0U;

            staged.desc           = md;
            staged.iova_base      = iova_base;
            staged.iova_bytes     = iova_bytes;
            staged.mapped_cb_mask = cb_mask;
            staged.p0_off         = y_off;
            staged.p0_str         = y_str;
            staged.p0_w           = dst_w;
            staged.p0_h           = dst_h;
            staged.p0_sz          = static_cast<uint32_t>(p0_sz ? p0_sz : static_cast<uint64_t>(y_str) * dst_h);
            staged.p1_off         = uv_off;
            staged.p1_str         = uv_str;
            staged.p1_h           = uv_h;
            staged.p1_sz          = static_cast<uint32_t>(p1_sz ? p1_sz : static_cast<uint64_t>(uv_str) * uv_h);
            const uint32_t min_str = qcom_cam_px_min_stride(fmt, dst_w);
            staged.hw_direct_ok   =
                isDirectFormat(fmt) &&
                dst_w >= 64U && dst_h >= 64U && dst_w <= kMaxSurfaceW && dst_h <= kMaxSurfaceH &&
                ((dst_w & 1U) == 0U) && ((dst_h & 1U) == 0U) &&
                (y_str >= min_str) && ((y_str & 15U) == 0U) &&
                (uv_str >= min_str) && ((uv_str & 15U) == 0U) &&
                ((y_off & 63U) == 0U) && ((uv_off & 63U) == 0U) &&
                (static_cast<uint64_t>(uv_off) >= static_cast<uint64_t>(y_off) +
                                                  static_cast<uint64_t>(dst_h) * static_cast<uint64_t>(y_str)) &&
                (static_cast<uint64_t>(uv_off) + static_cast<uint64_t>(uv_h) * static_cast<uint64_t>(uv_str) <= iova_bytes);
        }

        IOLockLock(fLock);
        int free_slot = -1;
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                IOLockUnlock(fLock);
                DetachedSurface dup = detachPreMappedLocked(staged);
                teardownDetachedSurface(dup);
                return kIOReturnSuccess;
            }
            if (!fPreMapped[i].in_use && free_slot < 0) {
                free_slot = static_cast<int>(i);
            }
        }
        if (free_slot < 0) {
            IOLockUnlock(fLock);
            DetachedSurface rej = detachPreMappedLocked(staged);
            teardownDetachedSurface(rej);
            return kIOReturnNoResources;
        }
        fPreMapped[free_slot] = staged;
        __atomic_add_fetch(&native_h16_stats[10], 1, __ATOMIC_RELAXED);
        IOLockUnlock(fLock);
        return kIOReturnSuccess;
    }

    /*
     * SEL 82: ReleasePreMappedClientSurface — enforces in_flight_dma == 0 before SMMU TLBIVAL+TLBSYNC!
     * If hardware DMA is still in flight, sets pending_unmap=true and waits boundedly (<= 2 frame
     * periods, 68 ms); if still > 0 after wait, leaves teardown deferred to the final 1->0 decrement
     * in onHwFrameComplete() so PTEs are NEVER torn down under active hardware DMA.
     */
    IOReturn releasePreMappedSurface(uint32_t surface_id, task_t task) {
        DetachedSurface det{};
        bool do_teardown = false;

        IOLockLock(fLock);
        PreMappedSurface *pm = findPreMappedLocked(surface_id, task);
        if (pm) {
            pm->pending_unmap = true;
            if (__atomic_load_n(&pm->in_flight_dma, __ATOMIC_ACQUIRE) > 0U) {
                event_t ev = reinterpret_cast<event_t>(const_cast<uint32_t *>(&pm->in_flight_dma));
                (void)assert_wait_timeout(ev, THREAD_UNINT, 68U, 1000000U);
                IOLockUnlock(fLock);
                (void)thread_block(THREAD_CONTINUE_NULL);
                IOLockLock(fLock);
                pm = findPreMappedLocked(surface_id, task);
            }
            if (pm && __atomic_load_n(&pm->in_flight_dma, __ATOMIC_ACQUIRE) == 0U) {
                det = detachPreMappedLocked(*pm);
                do_teardown = true;
            }
        }
        IOLockUnlock(fLock);

        if (do_teardown) {
            teardownDetachedSurface(det);
        }
        return kIOReturnSuccess;
    }

    static bool metaFifoPushLocked(MetaFifo &q, const PendingMetaItem &item) {
        if (q.count >= kPendingMetaCap) return false;
        q.items[q.tail] = item;
        q.tail = (q.tail + 1U) % kPendingMetaCap;
        q.count++;
        return true;
    }

    static bool metaFifoPopLocked(MetaFifo &q, AppleH16CamInUserClient *owner, PendingMetaItem *out) {
        if (q.count == 0U) return false;
        for (uint32_t k = 0U; k < q.count; ++k) {
            const uint32_t idx = (q.head + k) % kPendingMetaCap;
            if (owner == nullptr || q.items[idx].owner == owner) {
                *out = q.items[idx];
                /* Shift preceding items forward by 1 slot to preserve strict FIFO order. */
                for (uint32_t s = k; s > 0U; --s) {
                    const uint32_t dst = (q.head + s) % kPendingMetaCap;
                    const uint32_t src = (q.head + s - 1U) % kPendingMetaCap;
                    q.items[dst] = q.items[src];
                }
                memset(&q.items[q.head], 0, sizeof(q.items[q.head]));
                q.head = (q.head + 1U) % kPendingMetaCap;
                q.count--;
                return true;
            }
        }
        return false;
    }

    static bool metaFifoPushFrontLocked(MetaFifo &q, const PendingMetaItem &item) {
        if (q.count >= kPendingMetaCap) return false;
        q.head = (q.head + kPendingMetaCap - 1U) % kPendingMetaCap;
        q.items[q.head] = item;
        q.count++;
        return true;
    }

    static bool metaFifoPopByBatchTagLocked(MetaFifo &q, uint64_t batch_tag, PendingMetaItem *out) {
        if (q.count == 0U || batch_tag == 0ULL) return false;
        for (uint32_t k = 0U; k < q.count; ++k) {
            const uint32_t idx = (q.head + k) % kPendingMetaCap;
            if (q.items[idx].batch_tag == batch_tag) {
                *out = q.items[idx];
                for (uint32_t s = k; s > 0U; --s) {
                    const uint32_t dst = (q.head + s) % kPendingMetaCap;
                    const uint32_t src = (q.head + s - 1U) % kPendingMetaCap;
                    q.items[dst] = q.items[src];
                }
                memset(&q.items[q.head], 0, sizeof(q.items[q.head]));
                q.head = (q.head + 1U) % kPendingMetaCap;
                q.count--;
                return true;
            }
        }
        return false;
    }

    static bool secFifoPushLocked(SecFifo &q, const PendingSecItem &item) {
        if (q.count >= kPendingSecCap) return false;
        q.items[q.tail] = item;
        q.tail = (q.tail + 1U) % kPendingSecCap;
        q.count++;
        return true;
    }

    static bool secFifoPushFrontLocked(SecFifo &q, const PendingSecItem &item) {
        if (q.count >= kPendingSecCap) return false;
        q.head = (q.head + kPendingSecCap - 1U) % kPendingSecCap;
        q.items[q.head] = item;
        q.count++;
        return true;
    }

    static bool secFifoPopByBatchTagLocked(SecFifo &q, uint64_t batch_tag, PendingSecItem *out) {
        if (q.count == 0U || batch_tag == 0ULL) return false;
        for (uint32_t k = 0U; k < q.count; ++k) {
            const uint32_t idx = (q.head + k) % kPendingSecCap;
            if (!q.items[idx].attaching && q.items[idx].batch_tag == batch_tag) {
                *out = q.items[idx];
                for (uint32_t s = k; s > 0U; --s) {
                    const uint32_t dst = (q.head + s) % kPendingSecCap;
                    const uint32_t src = (q.head + s - 1U) % kPendingSecCap;
                    q.items[dst] = q.items[src];
                }
                memset(&q.items[q.head], 0, sizeof(q.items[q.head]));
                q.head = (q.head + 1U) % kPendingSecCap;
                q.count--;
                return true;
            }
        }
        return false;
    }

    static bool secFifoPopLocked(SecFifo &q, AppleH16CamInUserClient *owner, bool skip_attaching,
                                 PendingSecItem *out) {
        if (q.count == 0U) return false;
        for (uint32_t k = 0U; k < q.count; ++k) {
            const uint32_t idx = (q.head + k) % kPendingSecCap;
            if (skip_attaching && q.items[idx].attaching) continue;
            if (owner == nullptr || q.items[idx].owner == owner) {
                *out = q.items[idx];
                for (uint32_t s = k; s > 0U; --s) {
                    const uint32_t dst = (q.head + s) % kPendingSecCap;
                    const uint32_t src = (q.head + s - 1U) % kPendingSecCap;
                    q.items[dst] = q.items[src];
                }
                memset(&q.items[q.head], 0, sizeof(q.items[q.head]));
                q.head = (q.head + 1U) % kPendingSecCap;
                q.count--;
                return true;
            }
        }
        return false;
    }

    static bool secFifoPopByCookieLocked(SecFifo &q, uint64_t cookie, PendingSecItem *out) {
        if (q.count == 0U || cookie == 0ULL) return false;
        for (uint32_t k = 0U; k < q.count; ++k) {
            const uint32_t idx = (q.head + k) % kPendingSecCap;
            if (q.items[idx].cookie == cookie) {
                *out = q.items[idx];
                for (uint32_t s = k; s > 0U; --s) {
                    const uint32_t dst = (q.head + s) % kPendingSecCap;
                    const uint32_t src = (q.head + s - 1U) % kPendingSecCap;
                    q.items[dst] = q.items[src];
                }
                memset(&q.items[q.head], 0, sizeof(q.items[q.head]));
                q.head = (q.head + 1U) % kPendingSecCap;
                q.count--;
                return true;
            }
        }
        return false;
    }

    OSObject *retainWrittenLocked(uint32_t pm_idx, uint32_t surface_id, task_t task) {
        if (pm_idx >= kPreMapCap) return nullptr;
        PreMappedSurface &pm = fPreMapped[pm_idx];
        if (!pm.in_use || pm.surface_id != surface_id || pm.owner_task != task || !pm.surface) return nullptr;
        pm.surface->retain();
        return pm.surface;
    }

    bool releasePreMapDmaLocked(uint32_t pm_idx, uint32_t surface_id, task_t task, DetachedSurface *out_det) {
        if (pm_idx >= kPreMapCap) return false;
        PreMappedSurface &pm = fPreMapped[pm_idx];
        if (pm.in_use && pm.surface_id == surface_id && pm.owner_task == task) {
            const uint32_t prev = __atomic_load_n(&pm.in_flight_dma, __ATOMIC_ACQUIRE);
            const uint32_t rem  = (prev > 0U) ? __atomic_sub_fetch(&pm.in_flight_dma, 1U, __ATOMIC_ACQ_REL) : 0U;
            if (rem == 0U) {
                thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&pm.in_flight_dma)));
                if (pm.pending_unmap) {
                    *out_det = detachPreMappedLocked(pm);
                    return true;
                }
            }
        }
        return false;
    }

    void drainChannelPendingQueues(uint32_t ch_filter, AppleH16CamInUserClient *owner_filter, IOReturn status) {
        if (!fChQueues) return;
        const uint32_t c_lo = (ch_filter < FUXI_H16_MAX_CHANNELS) ? ch_filter : 0U;
        const uint32_t c_hi = (ch_filter < FUXI_H16_MAX_CHANNELS) ? (ch_filter + 1U) : FUXI_H16_MAX_CHANNELS;

        for (uint32_t c = c_lo; c < c_hi; ++c) {
            /* 1. Drain pending META / STILL_META / AuxMeta items cleanly outside fLock. */
            for (;;) {
                PendingMetaItem mbatch[16]{};
                uint32_t mn = 0U;
                IOLockLock(fLock);
                while (mn < 16U && metaFifoPopLocked(fChQueues[c].meta, owner_filter, &mbatch[mn])) mn++;
                while (mn < 16U && metaFifoPopLocked(fChQueues[c].still_meta, owner_filter, &mbatch[mn])) mn++;
                while (mn < 16U && metaFifoPopLocked(fChQueues[c].aux_meta, owner_filter, &mbatch[mn])) mn++;
                IOLockUnlock(fLock);
                if (mn == 0U) break;
                for (uint32_t i = 0U; i < mn; ++i) {
                    if (mbatch[i].map)     mbatch[i].map->release();
                    if (mbatch[i].surface) mbatch[i].surface->release();
                    io_user_reference_t a[4] = { 0ULL, 0ULL, mbatch[i].surface_id, 0ULL };
                    (void)H16AsyncHelper::sendResult(mbatch[i].async_ref, status, a, 3U);
                }
                __atomic_add_fetch(&fTotalBufsReturned, mn, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[7], static_cast<int32_t>(mn), __ATOMIC_RELAXED);
            }

            /* 2. Drain pending SecondaryScaler items, decrementing in_flight_dma & running deferred unmaps. */
            for (;;) {
                PendingSecItem  sbatch[16]{};
                DetachedSurface dbatch[16]{};
                uint32_t sn = 0U;
                uint32_t dn = 0U;
                IOLockLock(fLock);
                while (sn < 16U && secFifoPopLocked(fChQueues[c].secondary, owner_filter, true, &sbatch[sn])) {
                    DetachedSurface det{};
                    if (releasePreMapDmaLocked(sbatch[sn].premap_idx, sbatch[sn].surface_id,
                                               sbatch[sn].owner_task, &det)) {
                        dbatch[dn++] = det;
                    }
                    sn++;
                }
                if (sn == 0U) {
                    /* Mark any SecondaryScaler currently inside unlocked qcom_camera_attach_zero_copy_video()
                     * so Pass 2 immediately aborts, releases in_flight_dma, and runs deferred SEL 82 unmap
                     * upon re-acquiring fLock (and never dereferences a dying owner during client teardown!). */
                    SecFifo &sq = fChQueues[c].secondary;
                    for (uint32_t k = 0U; k < sq.count; ++k) {
                        const uint32_t pos = (sq.head + k) % kPendingSecCap;
                        if (sq.items[pos].attaching &&
                            (owner_filter == nullptr || sq.items[pos].owner == owner_filter)) {
                            sq.items[pos].flush_pending = true;
                            sq.items[pos].flush_status  = status;
                            if (owner_filter != nullptr) {
                                sq.items[pos].owner = nullptr;
                            }
                        }
                    }
                }
                IOLockUnlock(fLock);
                if (sn == 0U) break;
                for (uint32_t i = 0U; i < sn; ++i) {
                    io_user_reference_t a[4] = { 0ULL, 0ULL, sbatch[i].surface_id, 0ULL };
                    (void)H16AsyncHelper::sendResult(sbatch[i].async_ref, status, a, 3U);
                }
                __atomic_add_fetch(&fTotalBufsReturned, sn, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[7], static_cast<int32_t>(sn), __ATOMIC_RELAXED);
                for (uint32_t i = 0U; i < dn; ++i) {
                    teardownDetachedSurface(dbatch[i]);
                }
            }
        }
    }

    void cleanupClientResources(AppleH16CamInUserClient *client, task_t task) {
        /* First flush any queued zero-copy jobs on streams owned by this client. */
        uint32_t stream_mask = 0U;
        uint32_t ch_mask = 0U;
        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
            if (fInflightJobs[i].valid && fInflightJobs[i].owner == client) {
                if (fInflightJobs[i].stream_idx < QCOM_CAM_ACTIVE_STREAMS) {
                    stream_mask |= (1U << fInflightJobs[i].stream_idx);
                }
                if (fInflightJobs[i].channel < FUXI_H16_MAX_CHANNELS) {
                    ch_mask |= (1U << fInflightJobs[i].channel);
                }
            }
        }
        if (fChQueues) {
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                for (uint32_t k = 0U; k < fChQueues[c].meta.count; ++k) {
                    if (fChQueues[c].meta.items[(fChQueues[c].meta.head + k) % kPendingMetaCap].owner == client) {
                        ch_mask |= (1U << c);
                        break;
                    }
                }
                for (uint32_t k = 0U; k < fChQueues[c].secondary.count; ++k) {
                    if (fChQueues[c].secondary.items[(fChQueues[c].secondary.head + k) % kPendingSecCap].owner == client) {
                        ch_mask |= (1U << c);
                        break;
                    }
                }
            }
        }
        IOLockUnlock(fLock);

        for (uint32_t st = 0U; st < QCOM_CAM_ACTIVE_STREAMS; ++st) {
            if ((stream_mask & (1U << st)) != 0U) {
                qcom_camera_flush_zero_copy_jobs(st, static_cast<int>(kIOReturnAborted));
            }
        }

        /* Drain all queued META / STILL_META / AuxMeta / SecondaryScaler items owned by this client. */
        drainChannelPendingQueues(0xFFFFFFFFU, client, kIOReturnAborted);
        for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
            if ((ch_mask & (1U << c)) != 0U) {
                __atomic_store_n(&fChannelSeq[c], 0U, __ATOMIC_RELAXED);
            }
        }

        /* Release all idle pre-mapped surfaces for this client task (defer any still in-flight). */
        for (;;) {
            DetachedSurface batch[16]{};
            uint32_t b_n = 0U;

            IOLockLock(fLock);
            for (uint32_t i = 0U; i < kPreMapCap && b_n < 16U; ++i) {
                if (fPreMapped[i].in_use && fPreMapped[i].owner_task == task) {
                    fPreMapped[i].pending_unmap = true;
                    if (__atomic_load_n(&fPreMapped[i].in_flight_dma, __ATOMIC_ACQUIRE) == 0U) {
                        batch[b_n++] = detachPreMappedLocked(fPreMapped[i]);
                    }
                }
            }
            IOLockUnlock(fLock);

            if (b_n == 0U) break;
            for (uint32_t i = 0U; i < b_n; ++i) {
                teardownDetachedSurface(batch[i]);
            }
        }
    }

    void flushChannelBuffers(uint32_t ch, IOReturn status) {
        if (ch == 0xFFFFFFFFU) {
            for (uint32_t st = 0U; st < QCOM_CAM_ACTIVE_STREAMS; ++st) {
                qcom_camera_flush_zero_copy_jobs(st, static_cast<int>(status));
            }
            drainChannelPendingQueues(0xFFFFFFFFU, nullptr, status);
            return;
        }
        IOLockLock(fCtrlLock);
        const uint32_t st = fuxi_h16_ctrl_active_stream(fCtrl, ch);
        IOLockUnlock(fCtrlLock);
        if (st < QCOM_CAM_ACTIVE_STREAMS) {
            qcom_camera_flush_zero_copy_jobs(st, static_cast<int>(status));
        }
        drainChannelPendingQueues(ch, nullptr, status);
    }

    static bool isPrimaryMetaPool(uint32_t pool_id) {
        const uint32_t pt = FUXI_H16_POOL_TYPE(pool_id);
        return (pt == FUXI_H16_POOL_TYPE_META || pt == FUXI_H16_POOL_TYPE_STILL_META);
    }

    static bool isAuxMetaPool(uint32_t pool_id) {
        const uint32_t pt = FUXI_H16_POOL_TYPE(pool_id);
        return (pt == FUXI_H16_POOL_TYPE_PDE_META || pt == FUXI_H16_POOL_TYPE_AUX_META);
    }

    static bool isSecondaryScalerPool(uint32_t pool_id) {
        return (FUXI_H16_POOL_TYPE(pool_id) == FUXI_H16_POOL_TYPE_SECONDARY);
    }

    /* Populate a small 79-slot V57AP META / STILL_META buffer on CPU & flush ONLY metadata bytes. */
    void fillMetaSurface(uint32_t ch, uint32_t frame_seq, bool is_still,
                         uint16_t paired_w, uint16_t paired_h, uint16_t sec_w, uint16_t sec_h,
                         const QcomCamZeroCopyTarget *target, OSObject *surf, uint8_t *va, IOByteCount len) {
        if (!surf) return;
        IOMemoryMap *tmp_map = nullptr;
        if (!va || len == 0U) {
            IOMemoryDescriptor *md = native_legacy_surface_descriptor(surf);
            if (!md) return;
            const IOByteCount total = md->getLength();
            if (total == 0U || total > kMaxMetaBytes) return;
            tmp_map = md->map(kIOMapAnywhere);
            if (!tmp_map) return;
            va  = reinterpret_cast<uint8_t *>(tmp_map->getVirtualAddress());
            len = tmp_map->getLength();
        }
        if (va && len > 0U) {
            size_t wrote = 0U;
            const FuxiH16StillColor color = { target->tone, target->gamut, target->lux_idx, target->cct_k, target->adrc_q8 };
            {
                CtrlLockGuard cg(this);
                wrote = fuxi_h16_ctrl_fill_meta(
                    fCtrl, ch, frame_seq, is_still ? 1U : 0U,
                    paired_w, paired_h, sec_w, sec_h, target->sof_qtimer, &color, va, static_cast<size_t>(len));
            }
            if (wrote > 0U) {
                if (__atomic_load_n(&gH16DbgPokeLock, __ATOMIC_ACQUIRE) == 0U && wrote >= 0x150U) {
                    for (uint32_t i = 0U; i < kH16DbgMaxPokes; ++i) {
                        if (!gH16DbgPokes[i].valid) continue;
                        uint32_t base = 0U;
                        if (gH16DbgPokes[i].slot < FUXI_H16_META_MAX_SLOTS) {
                            memcpy(&base, va + 0x14U + gH16DbgPokes[i].slot * 4U, 4U);
                        }
                        if (base > 0U && base + gH16DbgPokes[i].off + gH16DbgPokes[i].width <= len) {
                            uint8_t *dst = va + base + gH16DbgPokes[i].off;
                            if (gH16DbgPokes[i].width == 1U) {
                                uint8_t v = static_cast<uint8_t>(gH16DbgPokes[i].val);
                                memcpy(dst, &v, 1U);
                            } else if (gH16DbgPokes[i].width == 2U) {
                                uint16_t v = static_cast<uint16_t>(gH16DbgPokes[i].val);
                                memcpy(dst, &v, 2U);
                            } else {
                                uint32_t v = gH16DbgPokes[i].val;
                                memcpy(dst, &v, 4U);
                            }
                        }
                    }
                }
                const uint32_t snap = static_cast<uint32_t>(wrote > kH16DbgSnapMax ? kH16DbgSnapMax : wrote);
                memcpy(gH16DbgMetaSnap, va, snap);
                gH16DbgLastMeta.valid    = 1U;
                gH16DbgLastMeta.ch       = ch;
                gH16DbgLastMeta.seq      = frame_seq;
                gH16DbgLastMeta.has_meta = 1U;
                gH16DbgLastMeta.meta_len = static_cast<uint32_t>(len);
                gH16DbgLastMeta.wrote    = static_cast<uint32_t>(wrote);
                gH16DbgLastMeta.px_w     = paired_w;
                gH16DbgLastMeta.px_h     = paired_h;
                gH16DbgLastMeta.is_still = is_still ? 1U : 0U;
                gH16DbgLastMeta.snap_len = static_cast<uint16_t>(snap);
                if (is_still && wrote > 0x1900U) {
                    uint32_t so[3] = { 0U, 0U, 0U };
                    memcpy(so, va + 0x14U, sizeof(so));
                    uint32_t w[4] = { 0U, 0U, 0U, 0U };
                    memcpy(w, va + so[2], sizeof(w));
                    IOLog("[fuxi-h16] still meta ch=%u seq=%u wrote=%lu slots=%#x/%#x/%#x ae=%08x %08x %08x %08x va=%p\n", ch, frame_seq,
                          static_cast<unsigned long>(wrote), so[0], so[1], so[2], w[0], w[1], w[2], w[3], va);
                }
                if ((frame_seq % 60U) == 1U && !is_still && wrote > 0x13000U) {
                    uint32_t o13 = 0U; uint64_t cap_ts = 0ULL, t0 = 0ULL, t1 = 0ULL; uint16_t hc = 0U, mc = 0U;
                    memcpy(&o13, va + 0x14U + 13U * 4U, 4U); memcpy(&cap_ts, va + 4U, 8U);
                    memcpy(&hc, va + o13 + 2U, 2U); memcpy(&mc, va + o13 + 4U, 2U);
                    if (mc != 0U && mc < 142U) {
                        memcpy(&t0, va + o13 + 0xB750U + 8U, 8U); memcpy(&t1, va + o13 + 0xB750U + 100U * (mc - 1U) + 8U, 8U);
                    }
                    IOLog("[fuxi-h16] motion ch=%u seq=%u off=%#x hall=%u motion=%u cap=%llu first=%lld last=%lld\n", ch, frame_seq, o13, hc, mc, cap_ts,
                          static_cast<long long>(t0 - cap_ts), static_cast<long long>(t1 - cap_ts));
                }
                flushMetaForClient(va, static_cast<uint64_t>(wrote));
            }
        }
        if (tmp_map) tmp_map->release();
    }

    /*
     * Pure-Hardware Completion Bridge (invoked from RT hardware completion worker on
     * IPE FRAME_PROCESS_DONE or Path B IFE DISPLAY_FULL BUF_DONE — ZERO CPU pixel work!).
     */
    void onHwFrameComplete(uint32_t stream_idx, const QcomCamZeroCopyTarget *target, int status) {
        (void)stream_idx;
        if (!target || target->job_cookie == 0ULL) return;
        if (target->is_still != 0U) {
            const uint32_t f = target->pixel_format;
            IOLog("[fuxi-h16] still done st=%u rc=%d fmt=%c%c%c%c in=%ux%u out=%ux%u tone=%#x why=%u\n", stream_idx, status,
                  static_cast<char>(f >> 24), static_cast<char>(f >> 16), static_cast<char>(f >> 8), static_cast<char>(f),
                  target->ipe_in_w, target->ipe_in_h, target->width, target->height, target->tone, target->tone_reason);
        }

        InflightHwJob job{};
        bool found = false;
        DetachedSurface deferred_det[2]{};
        uint32_t deferred_cnt = 0U;
        OSObject *written[2]{};

        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
            if (fInflightJobs[i].valid && fInflightJobs[i].cookie == target->job_cookie) {
                job = fInflightJobs[i];
                memset(&fInflightJobs[i], 0, sizeof(fInflightJobs[i]));
                found = true;
                break;
            }
        }
        if (found) {
            /* If a SecondaryScaler was late-attached into zc_queue right before completion, claim it now. */
            if (!job.has_sec && target->video_job_cookie != 0ULL &&
                fChQueues && job.channel < FUXI_H16_MAX_CHANNELS) {
                PendingSecItem sec{};
                if (secFifoPopByCookieLocked(fChQueues[job.channel].secondary,
                                             target->video_job_cookie, &sec)) {
                    job.has_sec        = true;
                    job.sec_cookie     = sec.cookie;
                    job.sec_surface_id = sec.surface_id;
                    job.sec_pool_id    = sec.pool_id;
                    job.sec_premap_idx = sec.premap_idx;
                    job.sec_w          = sec.w;
                    job.sec_h          = sec.h;
                    job.sec_callback   = sec.callback;
                    job.sec_refcon     = sec.refcon;
                    job.sec_wake_port  = sec.wake_port;
                    memcpy(job.sec_async_ref, sec.async_ref, sizeof(job.sec_async_ref));
                }
            }
            /* Fallback META pairing if META arrived between pixel submission and hardware completion. */
            if (!job.has_meta && status == 0 && fChQueues && job.channel < FUXI_H16_MAX_CHANNELS) {
                PendingMetaItem mi{};
                bool popped = metaFifoPopLocked(
                    job.is_still ? fChQueues[job.channel].still_meta : fChQueues[job.channel].meta,
                    job.owner, &mi);
                if (!popped && job.is_still &&
                    FUXI_H16_POOL_TYPE(job.px_pool_id) == FUXI_H16_POOL_TYPE_PRIMARY) {
                    popped = metaFifoPopLocked(fChQueues[job.channel].meta, job.owner, &mi);
                }
                if (popped) {
                    job.has_meta        = true;
                    job.meta_surface_id = mi.surface_id;
                    job.meta_pool_id    = mi.pool_id;
                    job.meta_surface    = mi.surface;
                    job.meta_map        = mi.map;
                    job.meta_va         = mi.va;
                    job.meta_len        = mi.len;
                    job.meta_callback   = mi.callback;
                    job.meta_refcon     = mi.refcon;
                    job.meta_wake_port  = mi.wake_port;
                    memcpy(job.meta_async_ref, mi.async_ref, sizeof(job.meta_async_ref));
                }
            }
            if (status == 0) {
                written[0] = retainWrittenLocked(job.px_premap_idx, job.px_surface_id, job.owner_task);
                if (job.has_sec) written[1] = retainWrittenLocked(job.sec_premap_idx, job.sec_surface_id, job.owner_task);
            }
            if (releasePreMapDmaLocked(job.px_premap_idx, job.px_surface_id,
                                       job.owner_task, &deferred_det[deferred_cnt])) {
                deferred_cnt++;
            }
            if (job.has_sec &&
                releasePreMapDmaLocked(job.sec_premap_idx, job.sec_surface_id,
                                       job.owner_task, &deferred_det[deferred_cnt])) {
                deferred_cnt++;
            }
        }
        IOLockUnlock(fLock);

        if (!found) return;

        /* The client hears of the frame below: by then the surfaces say that their content is new. */
        for (OSObject *surface : written) {
            if (!surface) continue;
            (void)native_legacy_surface_device_unlock(surface, 0U);
            surface->release();
        }

        const IOReturn io_st = (status == 0) ? kIOReturnSuccess : kIOReturnAborted;
        /* Per-channel monotonic sequence counter (H16ISP FrameDoneMetaHelper 0x24ebfe4ec:
         * checks meta_hdr.frameCounter == prev_seq + 1 per channel!). */
        const uint32_t seq   = (status == 0 && job.channel < FUXI_H16_MAX_CHANNELS)
                                   ? __atomic_add_fetch(&fChannelSeq[job.channel], 1U, __ATOMIC_RELAXED)
                                   : 0U;

        /* Fill paired 79-slot META/STILL_META (small CPU struct ONLY — ZERO pixel touches!). */
        if (job.is_still) {
            IOLog("[fuxi-h16] still done status=%d seq=%u meta=%d surf=%d va=%d len=%llu id=%u pool=%#x px=%ux%u pool=%#x\n", status, seq,
                  job.has_meta, job.meta_surface != nullptr, job.meta_va != nullptr, static_cast<unsigned long long>(job.meta_len),
                  job.meta_surface_id, job.meta_pool_id, job.px_w, job.px_h, job.px_pool_id);
        }
        if (job.has_meta && job.meta_surface) {
            if (status == 0) {
                fillMetaSurface(job.channel, seq, job.is_still, job.px_w, job.px_h,
                                job.has_sec ? job.sec_w : uint16_t{0}, job.has_sec ? job.sec_h : uint16_t{0}, target,
                                job.meta_surface, job.meta_va, job.meta_len);
            }
            if (job.meta_map) job.meta_map->release();
            job.meta_surface->release();
        }

        /* Deliver authentic V57AP completion notification:
         *   - Dual-scaler + META: count=5 {0, 0, pri_sid, sec_sid, meta_sid}
         *   - Single-scaler + META: count=4 {0, 0, px_sid, meta_sid} */
        const bool sec_match  = job.has_sec &&
                                job.px_wake_port == job.sec_wake_port &&
                                job.px_callback  == job.sec_callback &&
                                job.px_refcon    == job.sec_refcon;
        const bool meta_match = job.has_meta &&
                                job.px_wake_port == job.meta_wake_port &&
                                job.px_callback  == job.meta_callback &&
                                job.px_refcon    == job.meta_refcon;

        io_user_reference_t px_args[5] = { 0ULL, 0ULL, job.px_surface_id, 0ULL, 0ULL };
        UInt32 px_cnt = 3U;
        uint32_t returned = 1U;
        if (sec_match) {
            px_args[px_cnt++] = job.sec_surface_id;
            returned++;
        }
        if (meta_match) {
            px_args[px_cnt++] = job.meta_surface_id;
            returned++;
        }
        (void)H16AsyncHelper::sendResult(job.px_async_ref, io_st, px_args, px_cnt);

        if (job.has_sec && !sec_match) {
            io_user_reference_t sa[4] = { 0ULL, 0ULL, job.sec_surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(job.sec_async_ref, io_st, sa, 3U);
            returned++;
        }
        if (job.has_meta && !meta_match) {
            io_user_reference_t ma[4] = { 0ULL, 0ULL, job.meta_surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(job.meta_async_ref, io_st, ma, 3U);
            returned++;
        }
        __atomic_add_fetch(&fTotalBufsReturned, returned, __ATOMIC_RELAXED);
        __atomic_add_fetch(&native_h16_stats[7], static_cast<int32_t>(returned), __ATOMIC_RELAXED);

        /* Execute deferred SEL 82 SMMU TLBIVAL+TLBSYNC unmaps cleanly outside fLock! */
        for (uint32_t k = 0U; k < deferred_cnt; ++k) {
            teardownDetachedSurface(deferred_det[k]);
        }
    }

public:
    void free() override {
        qcom_camera_set_completion_cb(nullptr, nullptr);
        if (fChQueues) {
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                PendingMetaItem mi{};
                while (metaFifoPopLocked(fChQueues[c].meta, nullptr, &mi)) {
                    if (mi.map)     mi.map->release();
                    if (mi.surface) mi.surface->release();
                }
                while (metaFifoPopLocked(fChQueues[c].still_meta, nullptr, &mi)) {
                    if (mi.map)     mi.map->release();
                    if (mi.surface) mi.surface->release();
                }
                while (metaFifoPopLocked(fChQueues[c].aux_meta, nullptr, &mi)) {
                    if (mi.map)     mi.map->release();
                    if (mi.surface) mi.surface->release();
                }
            }
            IOFree(fChQueues, FUXI_H16_MAX_CHANNELS * sizeof(ChannelQueues));
            fChQueues = nullptr;
        }
        if (fInflightJobs) {
            for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
                if (fInflightJobs[i].valid) {
                    if (fInflightJobs[i].meta_map)     fInflightJobs[i].meta_map->release();
                    if (fInflightJobs[i].meta_surface) fInflightJobs[i].meta_surface->release();
                }
            }
            IOFree(fInflightJobs, kPendingBufCap * sizeof(InflightHwJob));
            fInflightJobs = nullptr;
        }
        if (fPreMapped) {
            for (uint32_t i = 0U; i < kPreMapCap; ++i) {
                if (fPreMapped[i].in_use) {
                    DetachedSurface det = detachPreMappedLocked(fPreMapped[i]);
                    teardownDetachedSurface(det);
                }
            }
            IOFree(fPreMapped, kPreMapCap * sizeof(PreMappedSurface));
            fPreMapped = nullptr;
        }
        for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
            if (fSetfileBuf[ch]) {
                IOFree(fSetfileBuf[ch], fSetfileSize[ch]);
                fSetfileBuf[ch] = nullptr;
                fSetfileSize[ch] = 0U;
            }
        }
        if (fCtrl) {
            IOFree(fCtrl, sizeof(FuxiH16Controller));
            fCtrl = nullptr;
        }
        OSSafeReleaseNULL(fSurfaceRoot);
        if (fLock) {
            IOLockFree(fLock);
            fLock = nullptr;
        }
        if (fCtrlLock) {
            IOLockFree(fCtrlLock);
            fCtrlLock = nullptr;
        }
        IOService::free();
    }

    bool startH16Service(IORegistryEntry *ispNub) {
        fCtrlLock     = IOLockAlloc();
        fLock         = IOLockAlloc();
        fPreMapped    = static_cast<PreMappedSurface *>(IOMalloc(kPreMapCap * sizeof(PreMappedSurface)));
        fInflightJobs = static_cast<InflightHwJob *>(IOMalloc(kPendingBufCap * sizeof(InflightHwJob)));
        fChQueues     = static_cast<ChannelQueues *>(IOMalloc(FUXI_H16_MAX_CHANNELS * sizeof(ChannelQueues)));
        fCtrl         = static_cast<FuxiH16Controller *>(IOMalloc(sizeof(FuxiH16Controller)));
        if (!fCtrlLock || !fLock || !fPreMapped || !fInflightJobs || !fChQueues || !fCtrl) {
            native_h16_stats[0] = -2;
            return false;
        }
        memset(fPreMapped, 0, kPreMapCap * sizeof(PreMappedSurface));
        memset(fInflightJobs, 0, kPendingBufCap * sizeof(InflightHwJob));
        memset(fChQueues, 0, FUXI_H16_MAX_CHANNELS * sizeof(ChannelQueues));
        memset(fChannelSeq, 0, sizeof(fChannelSeq));

        uint32_t plat_id = FUXI_H16_PLATFORM_V57;
        unsigned plat_arg = FUXI_H16_PLATFORM_V57;
        if (PE_parse_boot_argn("h16-plat", &plat_arg, sizeof(plat_arg)) ||
            PE_parse_boot_argn("camPlatform", &plat_arg, sizeof(plat_arg))) {
            plat_id = plat_arg;
        } else if (ispNub) {
            if (OSData *d = OSDynamicCast(OSData, ispNub->getProperty("sensor-type"))) {
                if (d->getLength() >= sizeof(uint32_t)) {
                    memcpy(&plat_id, d->getBytesNoCopy(), sizeof(uint32_t));
                }
            }
        }

        int tele_override = -1; /* Default: 0 on plat=0x63 V57AP, 1 on 0x61/0x62/0x45/0x42 */
        unsigned tele_arg = 0U;
        if (PE_parse_boot_argn("h16-tele", &tele_arg, sizeof(tele_arg))) {
            tele_override = (tele_arg != 0U) ? 1 : 0;
        }

        FuxiH16Ops ops{};
        ops.ctx                = this;
        ops.channel_probed     = opsChannelProbed;
        ops.get_eeprom         = opsGetEeprom;
        ops.get_lsc            = opsGetLsc;
        ops.start_stream       = opsStartStream;
        ops.stop_stream        = opsStopStream;
        ops.set_mode           = opsSetMode;
        ops.set_focus_auto     = opsSetFocusAuto;
        ops.set_focus_dac      = opsSetFocusDac;
        ops.set_af_roi         = opsSetAfRoi;
        ops.update_face_roi    = opsUpdateFaceRoi;
        ops.trigger_af         = opsTriggerAf;
        ops.hint_af            = opsHintAf;
        ops.capture_stills     = opsCaptureStills;
        ops.frame_exposure     = opsFrameExposure;
        ops.set_ae_auto        = opsSetAeAuto;
        ops.set_ae_lock        = opsSetAeLock;
        ops.set_ae_bias        = opsSetAeBias;
        ops.set_ae_roi         = opsSetAeRoi;
        ops.set_ae_metering    = opsSetAeMetering;
        ops.set_ae_max_gain    = opsSetAeMaxGain;
        ops.set_manual_ae      = opsSetManualAe;
        ops.set_awb_lock       = opsSetAwbLock;
        ops.set_wb_auto        = opsSetWbAuto;
        ops.set_manual_awb     = opsSetManualAwb;
        ops.set_ois_mode       = opsSetOisMode;
        ops.set_ois_gyro_role  = opsSetOisGyroRole;
        ops.read_ois_hall      = opsReadOisHall;
        ops.set_eis_enable     = opsSetEisEnable;
        ops.set_isp_quality    = opsSetIspQuality;
        ops.set_frame_skip     = opsSetFrameSkip;
        ops.set_fps_limit      = opsSetFpsLimit;
        ops.flash_available    = opsFlashAvail;
        ops.set_flash_mode     = opsSetFlashMode;
        ops.set_torch_cct      = opsSetTorchCct;
        ops.notify_strobe_prop = opsNotifyStrobeProp;
        ops.get_3a_telemetry   = opsGet3a;
        ops.get_focus_state    = opsGetFocus;
        ops.get_pdaf_telemetry = opsGetPdafActive;
        ops.now_abs_ns         = opsNowAbs;
        ops.now_cont_ns        = opsNowCont;
        ops.qtimer_ns_to_abs   = opsQtimerNsToAbs;
        ops.read_motion        = opsReadMotion;

        fuxi_h16_ctrl_init(fCtrl, plat_id, tele_override, &ops);

        /* SEL 15 +0x14 DT "pre-loaded" and SEL 83 DT "/product/camera/front-auto-focus". */
        fCtrl->preloaded_dt = static_cast<uint8_t>(readDtBoolOrU32(ispNub, "pre-loaded", 0U));
        if (IORegistryEntry *prodCam = IORegistryEntry::fromPath("/product/camera", gIODTPlane)) {
            fCtrl->front_af_dt = static_cast<uint8_t>(readDtBoolOrU32(prodCam, "front-auto-focus", 0U));
            prodCam->release();
        }

        native_h16_stats[1] = static_cast<int32_t>(fCtrl->platform_id);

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

        /* Register direct Titan 780 hardware completion callback (ZERO CPU pixel pump thread!) */
        qcom_camera_set_completion_cb(onHwFrameCompleteThunk, this);
        qcom_camera_set_three_rear(fCtrl->tele_enabled != 0U);

        __atomic_store_n(&gH16Service, this, __ATOMIC_RELEASE);
        native_h16_stats[0] = 1;
        publishDiagProperties();
        registerService();
        IOLog("[fuxi-h16] AppleH16CamIn registered plat=%#x ver=%#x rev=%#x ch=%u tele=%u frontAF=%u surfRoot=%d\n",
              fCtrl->platform_id, fCtrl->isp_version, fCtrl->isp_revision, fCtrl->num_channels,
              static_cast<unsigned>(fCtrl->tele_enabled), static_cast<unsigned>(fCtrl->front_af_dt),
              native_h16_stats[15]);
        return true;
    }

    uint32_t formatDiagSummary(char *out, uint32_t max_len) {
        if (!fCtrl || !out || max_len == 0U) return 0U;
        IOLockLock(fCtrlLock);
        const uint32_t n = fuxi_h16_format_diag_summary(fCtrl, out, max_len);
        IOLockUnlock(fCtrlLock);
        return n;
    }

    static size_t appendStr(char *dst, size_t cap, size_t pos, const char *s) {
        if (!dst || !s || cap == 0U) return pos;
        while (*s && pos + 1U < cap) dst[pos++] = *s++;
        dst[pos < cap ? pos : cap - 1U] = '\0';
        return pos;
    }

    static size_t appendU32(char *dst, size_t cap, size_t pos, uint32_t v) {
        if (!dst || cap == 0U) return pos;
        char tmp[12];
        size_t n = 0U;
        do { tmp[n++] = static_cast<char>('0' + (v % 10U)); v /= 10U; } while (v != 0U && n < sizeof(tmp));
        while (n > 0U && pos + 1U < cap) dst[pos++] = tmp[--n];
        dst[pos < cap ? pos : cap - 1U] = '\0';
        return pos;
    }

    static size_t appendI32(char *dst, size_t cap, size_t pos, int32_t v) {
        if (v < 0) {
            if (pos + 1U < cap) dst[pos++] = '-';
            const uint32_t mag = static_cast<uint32_t>(0U - static_cast<uint32_t>(v));
            return appendU32(dst, cap, pos, mag);
        }
        return appendU32(dst, cap, pos, static_cast<uint32_t>(v));
    }

    static size_t appendHex32(char *dst, size_t cap, size_t pos, uint32_t v) {
        pos = appendStr(dst, cap, pos, "0x");
        bool started = false;
        for (int s = 28; s >= 0; s -= 4) {
            const uint32_t nib = (v >> s) & 0xFU;
            if (nib != 0U || started || s == 0) {
                started = true;
                if (pos + 1U < cap) {
                    dst[pos++] = static_cast<char>((nib < 10U) ? ('0' + nib) : ('a' + nib - 10U));
                }
            }
        }
        dst[pos < cap ? pos : cap - 1U] = '\0';
        return pos;
    }

    static size_t appendHex64(char *dst, size_t cap, size_t pos, uint64_t v) {
        pos = appendStr(dst, cap, pos, "0x");
        bool started = false;
        for (int s = 60; s >= 0; s -= 4) {
            const uint32_t nib = static_cast<uint32_t>((v >> s) & 0xFULL);
            if (nib != 0U || started || s == 0) {
                started = true;
                if (pos + 1U < cap) {
                    dst[pos++] = static_cast<char>((nib < 10U) ? ('0' + nib) : ('a' + nib - 10U));
                }
            }
        }
        dst[pos < cap ? pos : cap - 1U] = '\0';
        return pos;
    }

    void publishDiagProperties() {
        if (!fCtrl) return;
        static constexpr size_t kShortBuf = 140U;
        char buf[kShortBuf];
        char ops[4][kShortBuf];
        char cmd_errs[208];
        char sel_errs[160];
        char crops[208];
        crops[0] = '\0';

        uint32_t pwr = 0U, smask = 0U;
        {
            IOLockLock(fCtrlLock);
            const uint32_t fail_total = fCtrl->cmd_fail_count + fCtrl->ext_fail_count;
            const uint32_t uniq_total = fCtrl->opcode_hist_count;
            fLastDiagPubFail   = fail_total;
            fLastDiagPubUnique = uniq_total;
            pwr   = fCtrl->powered_on;
            smask = fCtrl->streaming_mask;
            (void)fuxi_h16_format_diag_summary(fCtrl, buf, sizeof(buf));
            uint32_t next_idx = 0U;
            for (uint32_t c = 0U; c < 4U; ++c) {
                (void)fuxi_h16_format_ops_chunk(fCtrl, next_idx, &next_idx, ops[c], sizeof(ops[c]));
            }
            (void)fuxi_h16_format_cmd_errs(fCtrl, cmd_errs, sizeof(cmd_errs));
            (void)fuxi_h16_format_sel_errs(fCtrl, sel_errs, sizeof(sel_errs));
            size_t cp = 0U;
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) { /* format, 0x0801 crop and output size per channel */
                const FuxiH16ChState &cs = fCtrl->ch[c];
                if (cs.crop[2] == 0U) continue;
                const uint32_t v[7] = { cs.selected_cfg, cs.crop[0], cs.crop[1], cs.crop[2], cs.crop[3], cs.out_w, cs.out_h };
                cp = appendStr(crops, sizeof(crops), cp, "ch");
                cp = appendU32(crops, sizeof(crops), cp, c);
                for (uint32_t k = 0U; k < 7U; ++k) {
                    cp = appendStr(crops, sizeof(crops), cp, (k == 0U) ? " cfg=" : ((k == 1U) ? " crop=" : ((k == 5U) ? " out=" : ",")));
                    cp = appendU32(crops, sizeof(crops), cp, v[k]);
                }
                cp = appendStr(crops, sizeof(crops), cp, "; ");
            }
            IOLockUnlock(fCtrlLock);
        }
        setProperty("H16DiagSummary", buf);
        setProperty("H16Crops", crops);
        setProperty("H16Ops0", ops[0]);
        setProperty("H16Ops1", ops[1]);
        setProperty("H16Ops2", ops[2]);
        setProperty("H16Ops3", ops[3]);
        setProperty("H16CmdErrs", cmd_errs);
        setProperty("H16SelErrs", sel_errs);

        uint32_t mapped = 0U;
        IOLockLock(fLock);
        for (uint32_t i = 0U; fPreMapped && i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use) mapped++;
        }
        IOLockUnlock(fLock);

        char stats_buf[kShortBuf];
        stats_buf[0] = '\0';
        size_t sp = 0U;
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, "open=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, static_cast<uint32_t>(__atomic_load_n(&native_h16_stats[2], __ATOMIC_RELAXED)));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " pwr=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, pwr);
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " s54=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, static_cast<uint32_t>(__atomic_load_n(&native_h16_stats[8], __ATOMIC_RELAXED)));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " s55=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, static_cast<uint32_t>(__atomic_load_n(&native_h16_stats[9], __ATOMIC_RELAXED)));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " bs=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, __atomic_load_n(&fTotalBufsSent, __ATOMIC_RELAXED));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " br=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, __atomic_load_n(&fTotalBufsReturned, __ATOMIC_RELAXED));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " map=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, mapped);
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " sm=");
        sp = appendHex32(stats_buf, sizeof(stats_buf), sp, smask);
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " sr=");
        sp = appendI32(stats_buf, sizeof(stats_buf), sp, __atomic_load_n(&native_h16_stats[15], __ATOMIC_RELAXED));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " s6f=");
        sp = appendU32(stats_buf, sizeof(stats_buf), sp, __atomic_load_n(&fSel6FailCount, __ATOMIC_RELAXED));
        sp = appendStr(stats_buf, sizeof(stats_buf), sp, " s13f=");
        (void)appendU32(stats_buf, sizeof(stats_buf), sp, __atomic_load_n(&fSel13FailCount, __ATOMIC_RELAXED));
        setProperty("H16Stats", stats_buf);

        QcomCamHwTelemetry hw{};
        qcom_camera_get_hw_telemetry(&hw);
        char hw_buf[kShortBuf];
        hw_buf[0] = '\0';
        size_t hp = 0U;
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, "st=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.hw_mode);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " smmu=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.smmu_ready);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " cdm=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.cdm_submits);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " icp=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.icp_ready);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " fr=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.ife_frames);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, "/");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.ipe_frames);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, "/");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.bps_frames);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " zc=");
        hp = appendU32(hw_buf, sizeof(hw_buf), hp, hw.zero_copy_done);
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " src=");
        hp = appendI32(hw_buf, sizeof(hw_buf), hp, __atomic_load_n(&fLastStartRc, __ATOMIC_RELAXED));
        hp = appendStr(hw_buf, sizeof(hw_buf), hp, " zrc=");
        (void)appendI32(hw_buf, sizeof(hw_buf), hp, __atomic_load_n(&fLastZcRc, __ATOMIC_RELAXED));
        setProperty("H16CamHw", hw_buf);

        QcomCamHwDebug hd{};
        uint32_t isr_k[4]{};
        qcom_camera_get_hw_debug(&hd, isr_k);
        char dbg_buf[220];
        dbg_buf[0] = '\0';
        size_t dp = 0U;
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "irc=");
        dp = appendI32(dbg_buf, sizeof(dbg_buf), dp, hd.icp_boot_rc);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " gp3=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.icp_gp3_last);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " sys=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.icp_sys_init);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " sfr=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.icp_sfr_len);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " m=");
        dp = appendHex32(dbg_buf, sizeof(dbg_buf), dp, __atomic_load_n(&fLastS54Mask, __ATOMIC_RELAXED));
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " dual=");
        dp = appendHex32(dbg_buf, sizeof(dbg_buf), dp, hd.dual_mask);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " isr=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, isr_k[0]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, isr_k[1]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, isr_k[2]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, isr_k[3]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " sof=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.csid_sof_cnt);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " d/v=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.ife_disp_cnt);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.ife_vid_cnt);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " cerr=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.cdm_err_cnt);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " ovf=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.vfe_ovf_cnt);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " vst0=");
        dp = appendHex32(dbg_buf, sizeof(dbg_buf), dp, hd.last_vfe_st0);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " sw0=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.sensor_wr_ok[0]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.sensor_wr_err[0]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " sw2=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.sensor_wr_ok[2]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.sensor_wr_err[2]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, " md=");
        dp = appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.mode_id[0]);
        dp = appendStr(dbg_buf, sizeof(dbg_buf), dp, "/");
        (void)appendU32(dbg_buf, sizeof(dbg_buf), dp, hd.mode_id[2]);
        setProperty("H16CamHw2", dbg_buf);

        QcomCamHwFaultDiag hf{};
        qcom_camera_get_hw_fault(&hf);
        char f3[320];
        f3[0] = '\0';
        size_t p3 = 0U;
        p3 = appendStr(f3, sizeof(f3), p3, "icp=");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_snap_valid);
        p3 = appendStr(f3, sizeof(f3), p3, " ob=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.icp_ob_status);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.icp_ob_mask);
        p3 = appendStr(f3, sizeof(f3), p3, " h2i=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.icp_h2i_status);
        p3 = appendStr(f3, sizeof(f3), p3, " gp9=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.icp_gp9);
        p3 = appendStr(f3, sizeof(f3), p3, " q=");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_r[0]);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_w[0]);
        p3 = appendStr(f3, sizeof(f3), p3, ",");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_r[1]);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_w[1]);
        p3 = appendStr(f3, sizeof(f3), p3, ",");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_r[2]);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendU32(f3, sizeof(f3), p3, hf.icp_q_w[2]);
        p3 = appendStr(f3, sizeof(f3), p3, " cdm=");
        p3 = appendU32(f3, sizeof(f3), p3, hf.cdm_snap_valid);
        p3 = appendStr(f3, sizeof(f3), p3, " prb=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_pend_rb0);
        p3 = appendStr(f3, sizeof(f3), p3, " ist=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_irq_st0);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_irq_mask0);
        p3 = appendStr(f3, sizeof(f3), p3, " dbg=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_dbg_st);
        p3 = appendStr(f3, sizeof(f3), p3, " bl=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_cur_bl_base);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_cur_bl_len);
        p3 = appendStr(f3, sizeof(f3), p3, " ahb=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_last_ahb_addr);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_bad_ahb_addr);
        p3 = appendStr(f3, sizeof(f3), p3, " cen=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_core_en);
        p3 = appendStr(f3, sizeof(f3), p3, " wst=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.cdm_wait_st);
        p3 = appendStr(f3, sizeof(f3), p3, " vfe=");
        p3 = appendHex32(f3, sizeof(f3), p3, hf.vfe_bus_st0);
        p3 = appendStr(f3, sizeof(f3), p3, "/");
        (void)appendHex32(f3, sizeof(f3), p3, hf.vfe_bus_st1);
        setProperty("H16CamHw3", f3);

        char f4[260];
        f4[0] = '\0';
        size_t p4 = 0U;
        for (uint32_t cb = 0U; cb < 4U; cb++) {
            if (cb > 0U) p4 = appendStr(f4, sizeof(f4), p4, " ");
            p4 = appendStr(f4, sizeof(f4), p4, (cb == 0U) ? "ife:" : (cb == 1U) ? "icp:" : (cb == 2U) ? "cdm:" : "jpg:");
            p4 = appendHex32(f4, sizeof(f4), p4, hf.smmu_fsr[cb]);
            p4 = appendStr(f4, sizeof(f4), p4, "/");
            p4 = appendHex32(f4, sizeof(f4), p4, hf.smmu_fsynr0[cb]);
            p4 = appendStr(f4, sizeof(f4), p4, "/");
            p4 = appendHex64(f4, sizeof(f4), p4, hf.smmu_far[cb]);
        }
        setProperty("H16CamHw4", f4);

        char f5[300];
        f5[0] = '\0';
        size_t p5 = 0U;
        p5 = appendStr(f5, sizeof(f5), p5, "ab=");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.cdm_ahb_base);
        p5 = appendStr(f5, sizeof(f5), p5, " icl=");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.cdm_icl_st);
        p5 = appendStr(f5, sizeof(f5), p5, "/");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.cdm_icl_d[0]);
        p5 = appendStr(f5, sizeof(f5), p5, " vrst=");
        p5 = appendI32(f5, sizeof(f5), p5, hf.vfe_rst_rc);
        p5 = appendStr(f5, sizeof(f5), p5, " vc0=");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.vfe_core_cfg0);
        p5 = appendStr(f5, sizeof(f5), p5, " vv=");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.vfe_img_sz_viol);
        p5 = appendStr(f5, sizeof(f5), p5, "/");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.vfe_bus_ovf);
        p5 = appendStr(f5, sizeof(f5), p5, "/");
        p5 = appendHex32(f5, sizeof(f5), p5, hf.vfe_cons_viol);
        p5 = appendStr(f5, sizeof(f5), p5, " q2=");
        p5 = appendStr(f5, sizeof(f5), p5, hf.icp_q2_text);
        setProperty("H16CamHw5", f5);

        char f6[300];
        f6[0] = '\0';
        size_t qlen = 0U;
        while (qlen < sizeof(hf.icp_q2_text) && hf.icp_q2_text[qlen] != '\0') qlen++;
        const char *qtail = (qlen > 180U) ? &hf.icp_q2_text[180] : "";
        size_t p6 = 0U;
        p6 = appendStr(f6, sizeof(f6), p6, "len=");
        p6 = appendU32(f6, sizeof(f6), p6, static_cast<uint32_t>(qlen));
        p6 = appendStr(f6, sizeof(f6), p6, " q2b=");
        p6 = appendStr(f6, sizeof(f6), p6, qtail);
        setProperty("H16CamHw6", f6);

        char f7[300];
        f7[0] = '\0';
        size_t p7 = 0U;
        p7 = appendStr(f7, sizeof(f7), p7, "vhw=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.vfe_hw_ver);
        p7 = appendStr(f7, sizeof(f7), p7, " tr=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.vfe_top_st0_rst);
        p7 = appendStr(f7, sizeof(f7), p7, " bcr=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_ife0_bcr);
        p7 = appendStr(f7, sizeof(f7), p7, " gd=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_ife0_gdscr);
        p7 = appendStr(f7, sizeof(f7), p7, " cb=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_ife0_cbcr);
        p7 = appendStr(f7, sizeof(f7), p7, "/");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_ife0_cpas);
        p7 = appendStr(f7, sizeof(f7), p7, "/");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_ife0_ahb);
        p7 = appendStr(f7, sizeof(f7), p7, " pll3=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.camcc_pll3_mode);
        p7 = appendStr(f7, sizeof(f7), p7, " cw=");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.cdm0_w[0]);
        p7 = appendStr(f7, sizeof(f7), p7, "/");
        p7 = appendHex32(f7, sizeof(f7), p7, hf.cdm0_w[1]);
        p7 = appendStr(f7, sizeof(f7), p7, " wk=");
        p7 = appendI32(f7, sizeof(f7), p7, hf.cdm0_walk_rc);
        p7 = appendStr(f7, sizeof(f7), p7, "/");
        p7 = appendHex64(f7, sizeof(f7), p7, hf.cdm0_walk_pa);
        p7 = appendStr(f7, sizeof(f7), p7, " pa=");
        (void)appendHex64(f7, sizeof(f7), p7, hf.cdm0_pa);
        setProperty("H16CamHw7", f7);

        char f8[300];
        f8[0] = '\0';
        size_t p8 = 0U;
        p8 = appendStr(f8, sizeof(f8), p8, "gfs=");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.smmu_gfsr);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.smmu_gfsynr0);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex64(f8, sizeof(f8), p8, hf.smmu_gfar);
        p8 = appendStr(f8, sizeof(f8), p8, " cb=");
        p8 = appendU32(f8, sizeof(f8), p8, hf.cdm_cb_idx);
        p8 = appendStr(f8, sizeof(f8), p8, " sct=");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_cb_sctlr);
        p8 = appendStr(f8, sizeof(f8), p8, " tcr=");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_cb_tcr);
        p8 = appendStr(f8, sizeof(f8), p8, " smr=");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_sid_smr);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_sid_s2cr);
        p8 = appendStr(f8, sizeof(f8), p8, " cfg=");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_core_cfg);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_fe_cfg);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_fifo_cfg0);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        p8 = appendHex32(f8, sizeof(f8), p8, hf.cdm_cgc_cfg);
        p8 = appendStr(f8, sizeof(f8), p8, " par=");
        p8 = appendHex64(f8, sizeof(f8), p8, hf.cdm0_par);
        p8 = appendStr(f8, sizeof(f8), p8, "/");
        (void)appendHex64(f8, sizeof(f8), p8, hf.icp_hfi_par);
        setProperty("H16CamHw8", f8);

        char f9[300];
        f9[0] = '\0';
        size_t p9 = 0U;
        p9 = appendStr(f9, sizeof(f9), p9, "h2i0=");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_h2i_imm);
        p9 = appendStr(f9, sizeof(f9), p9, " cirq=");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_c120);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_c40);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_c44);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_c80);
        p9 = appendStr(f9, sizeof(f9), p9, " c600=");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_c600);
        p9 = appendStr(f9, sizeof(f9), p9, " q0h=");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[0]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[1]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[2]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[3]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[4]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_hdr[5]);
        p9 = appendStr(f9, sizeof(f9), p9, " w=");
        p9 = appendHex32(f9, sizeof(f9), p9, hf.icp_q0_w[0]);
        p9 = appendStr(f9, sizeof(f9), p9, "/");
        (void)appendHex32(f9, sizeof(f9), p9, hf.icp_q0_w[1]);
        setProperty("H16CamHw9", f9);

        char f10[320];
        f10[0] = '\0';
        size_t p10 = 0U;
        p10 = appendStr(f10, sizeof(f10), p10, "scr=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.smmu_scr0);
        p10 = appendStr(f10, sizeof(f10), p10, " cb10=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_cb_cbar);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_cb_cba2r);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_cb_tcr2);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_cb_mair0);
        p10 = appendStr(f10, sizeof(f10), p10, " pte=");
        p10 = appendHex64(f10, sizeof(f10), p10, hf.cdm0_walk_pte);
        p10 = appendStr(f10, sizeof(f10), p10, " clk=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_cpas_ahb);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_cpas_fast_ahb);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_camnoc_axi);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_core_ahb);
        p10 = appendStr(f10, sizeof(f10), p10, " rcg=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_camnoc_rcgr);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.camcc_fast_ahb_rcgr);
        p10 = appendStr(f10, sizeof(f10), p10, " cd=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_titan_ver);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_core_dbug);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_comp_wait0);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_comp_wait1);
        p10 = appendStr(f10, sizeof(f10), p10, " rb=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_fifo_base_rb);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cdm_fifo_len_rb);
        p10 = appendStr(f10, sizeof(f10), p10, " qc=");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cpas_qchan_ctrl);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        p10 = appendHex32(f10, sizeof(f10), p10, hf.cpas_qchan_status);
        p10 = appendStr(f10, sizeof(f10), p10, "/");
        (void)appendHex32(f10, sizeof(f10), p10, hf.camnoc_sbm_st);
        setProperty("H16CamHw10", f10);

        char f11[320];
        f11[0] = '\0';
        size_t p11 = 0U;
        p11 = appendStr(f11, sizeof(f11), p11, "i50=");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c50_imm);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c54_imm);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c80_imm);
        p11 = appendStr(f11, sizeof(f11), p11, " e50=");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c50_end);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c54_end);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_c124_end);
        p11 = appendStr(f11, sizeof(f11), p11, " gp=");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_gp[0]);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_gp[1]);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        p11 = appendHex32(f11, sizeof(f11), p11, hf.icp_gp[2]);
        p11 = appendStr(f11, sizeof(f11), p11, "/");
        (void)appendHex32(f11, sizeof(f11), p11, hf.icp_gp[3]);
        setProperty("H16CamHw11", f11);

        char f12[320];
        f12[0] = '\0';
        size_t p12 = 0U;
        p12 = appendStr(f12, sizeof(f12), p12, "csr=");
        for (uint32_t k = 0U; k < 8U; ++k) {
            if (k > 0U) p12 = appendStr(f12, sizeof(f12), p12, "/");
            p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_csr[k]);
        }
        p12 = appendStr(f12, sizeof(f12), p12, " c70=");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c70);
        p12 = appendStr(f12, sizeof(f12), p12, "/");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c74);
        p12 = appendStr(f12, sizeof(f12), p12, " c84=");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c84);
        p12 = appendStr(f12, sizeof(f12), p12, "/");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c88);
        p12 = appendStr(f12, sizeof(f12), p12, "/");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c8c);
        p12 = appendStr(f12, sizeof(f12), p12, "/");
        p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_c90);
        p12 = appendStr(f12, sizeof(f12), p12, " wd=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p12 = appendStr(f12, sizeof(f12), p12, "/");
            p12 = appendHex32(f12, sizeof(f12), p12, hf.icp_wd[k]);
        }
        setProperty("H16CamHw12", f12);

        char f13[320];
        f13[0] = '\0';
        size_t p13 = 0U;
        p13 = appendStr(f13, sizeof(f13), p13, "gcc=");
        for (uint32_t k = 0U; k < 7U; ++k) {
            if (k > 0U) p13 = appendStr(f13, sizeof(f13), p13, "/");
            p13 = appendHex32(f13, sizeof(f13), p13, hf.gcc_cam[k]);
        }
        p13 = appendStr(f13, sizeof(f13), p13, " icpc=");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_icp_rcgr);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_icp_cbcr);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_icp_ahb);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_drv_ahb);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_slow_rcgr);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_slow_cfg);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_fast_cfg);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_camnoc_cfg);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.camcc_core_ahb_rb);
        p13 = appendStr(f13, sizeof(f13), p13, " csid=");
        p13 = appendU32(f13, sizeof(f13), p13, hf.csid_last_reg);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.csid_last_top);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.csid_last_rx);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.csid_last_ipp);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.csid_last_rdi);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        p13 = appendHex32(f13, sizeof(f13), p13, hf.csid_last_bd);
        p13 = appendStr(f13, sizeof(f13), p13, "/");
        (void)appendU32(f13, sizeof(f13), p13, hf.csid_nonsof_cnt);
        setProperty("H16CamHw13", f13);

        char f14[300];
        f14[0] = '\0';
        size_t p14 = 0U;
        p14 = appendStr(f14, sizeof(f14), p14, "cs0=");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_cfg0);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_ctrl);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_cfg1);
        p14 = appendStr(f14, sizeof(f14), p14, " dbg=");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_dbg0);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_dbg1);
        p14 = appendStr(f14, sizeof(f14), p14, " rxp=");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.csid0_rx_pkts);
        p14 = appendStr(f14, sizeof(f14), p14, " vfe=");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_top_st0_seen);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_top_st1);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_ipp_viol);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_diag_fc);
        p14 = appendStr(f14, sizeof(f14), p14, " wm0=");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_wm0_cfg);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        p14 = appendHex32(f14, sizeof(f14), p14, hf.vfe0_wm0_dbg0);
        p14 = appendStr(f14, sizeof(f14), p14, "/");
        (void)appendHex32(f14, sizeof(f14), p14, hf.vfe0_wm0_dbg1);
        setProperty("H16CamHw14", f14);

        char f15[300];
        f15[0] = '\0';
        size_t p15 = 0U;
        p15 = appendStr(f15, sizeof(f15), p15, "bst=");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_bus_st0_seen);
        p15 = appendStr(f15, sizeof(f15), p15, "/");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_bus_dbg_top);
        p15 = appendStr(f15, sizeof(f15), p15, " cip=");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.csid0_ipp_seen);
        p15 = appendStr(f15, sizeof(f15), p15, " w0=");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_wm0_img0);
        p15 = appendStr(f15, sizeof(f15), p15, "/");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_wm0_addr);
        p15 = appendStr(f15, sizeof(f15), p15, "/");
        p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_wm0_ubwc);
        p15 = appendStr(f15, sizeof(f15), p15, " td=");
        for (uint32_t k = 0U; k < 9U; ++k) {
            if (k > 0U) p15 = appendStr(f15, sizeof(f15), p15, "/");
            p15 = appendHex32(f15, sizeof(f15), p15, hf.vfe0_top_dbg[k]);
        }
        setProperty("H16CamHw15", f15);

        char f16[340];
        f16[0] = '\0';
        size_t p16 = 0U;
        p16 = appendStr(f16, sizeof(f16), p16, "bs=");
        p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe_bus_st1);
        p16 = appendStr(f16, sizeof(f16), p16, "/");
        p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe0_bus_ubwc_static);
        p16 = appendStr(f16, sizeof(f16), p16, " w0=");
        for (uint32_t k = 0U; k < 5U; ++k) {
            if (k > 0U) p16 = appendStr(f16, sizeof(f16), p16, "/");
            p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe0_wm0_extra[k]);
        }
        p16 = appendStr(f16, sizeof(f16), p16, " w1=");
        for (uint32_t k = 0U; k < 5U; ++k) {
            if (k > 0U) p16 = appendStr(f16, sizeof(f16), p16, "/");
            p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe0_wm1_extra[k]);
        }
        p16 = appendStr(f16, sizeof(f16), p16, " w8=");
        for (uint32_t k = 0U; k < 6U; ++k) {
            if (k > 0U) p16 = appendStr(f16, sizeof(f16), p16, "/");
            p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe0_wm8_extra[k]);
        }
        p16 = appendStr(f16, sizeof(f16), p16, " w11=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p16 = appendStr(f16, sizeof(f16), p16, "/");
            p16 = appendHex32(f16, sizeof(f16), p16, hf.vfe0_wm11_extra[k]);
        }
        setProperty("H16CamHw16", f16);

        char f17[340];
        f17[0] = '\0';
        size_t p17 = 0U;
        p17 = appendStr(f17, sizeof(f17), p17, "mod=");
        for (uint32_t k = 0U; k < 6U; ++k) {
            if (k > 0U) p17 = appendStr(f17, sizeof(f17), p17, "/");
            p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_mod_rb[k]);
        }
        p17 = appendStr(f17, sizeof(f17), p17, " vid=");
        for (uint32_t k = 0U; k < 6U; ++k) {
            if (k > 0U) p17 = appendStr(f17, sizeof(f17), p17, "/");
            p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_vid_rb[k]);
        }
        p17 = appendStr(f17, sizeof(f17), p17, " fd=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p17 = appendStr(f17, sizeof(f17), p17, "/");
            p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_fd_rb[k]);
        }
        p17 = appendStr(f17, sizeof(f17), p17, " ds=");
        p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_diag_s[0]);
        p17 = appendStr(f17, sizeof(f17), p17, "/");
        p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_diag_s[1]);
        p17 = appendStr(f17, sizeof(f17), p17, " st=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p17 = appendStr(f17, sizeof(f17), p17, "/");
            p17 = appendHex32(f17, sizeof(f17), p17, hf.vfe0_stats_w[k]);
        }
        setProperty("H16CamHw17", f17);

        char f18[360];
        f18[0] = '\0';
        size_t p18 = 0U;
        p18 = appendStr(f18, sizeof(f18), p18, "w19=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p18 = appendStr(f18, sizeof(f18), p18, "/");
            p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_wm19[k]);
        }
        p18 = appendStr(f18, sizeof(f18), p18, " ih=");
        p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_ihist_w[0]);
        p18 = appendStr(f18, sizeof(f18), p18, "/");
        p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_ihist_w[1]);
        p18 = appendStr(f18, sizeof(f18), p18, " tm=");
        for (uint32_t k = 0U; k < 7U; ++k) {
            if (k > 0U) p18 = appendStr(f18, sizeof(f18), p18, "/");
            p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_top_misc[k]);
        }
        p18 = appendStr(f18, sizeof(f18), p18, " pm=");
        for (uint32_t k = 0U; k < 5U; ++k) {
            if (k > 0U) p18 = appendStr(f18, sizeof(f18), p18, "/");
            p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_pre_mod[k]);
        }
        p18 = appendStr(f18, sizeof(f18), p18, " td=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p18 = appendStr(f18, sizeof(f18), p18, "/");
            p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_td_extra[k]);
        }
        p18 = appendStr(f18, sizeof(f18), p18, " w0m=");
        for (uint32_t k = 0U; k < 6U; ++k) {
            if (k > 0U) p18 = appendStr(f18, sizeof(f18), p18, "/");
            p18 = appendHex32(f18, sizeof(f18), p18, hf.vfe0_wm0_more[k]);
        }
        setProperty("H16CamHw18", f18);

        char f19[360];
        f19[0] = '\0';
        size_t p19 = 0U;
        p19 = appendStr(f19, sizeof(f19), p19, "rup=");
        p19 = appendHex32(f19, sizeof(f19), p19, hf.csid0_rup_aup);
        p19 = appendStr(f19, sizeof(f19), p19, "/");
        p19 = appendHex32(f19, sizeof(f19), p19, hf.csid0_fdrop_per);
        p19 = appendStr(f19, sizeof(f19), p19, " fm=");
        for (uint32_t k = 0U; k < 3U; ++k) {
            if (k > 0U) p19 = appendStr(f19, sizeof(f19), p19, "/");
            p19 = appendHex32(f19, sizeof(f19), p19, hf.csid0_fmt_meas[k]);
        }
        p19 = appendStr(f19, sizeof(f19), p19, " fc1=");
        p19 = appendHex32(f19, sizeof(f19), p19, hf.vfe0_diag_fc1);
        p19 = appendStr(f19, sizeof(f19), p19, " w148=");
        p19 = appendHex32(f19, sizeof(f19), p19, hf.vfe0_wm14_18[0]);
        p19 = appendStr(f19, sizeof(f19), p19, "/");
        p19 = appendHex32(f19, sizeof(f19), p19, hf.vfe0_wm14_18[1]);
        p19 = appendStr(f19, sizeof(f19), p19, " lsc=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p19 = appendStr(f19, sizeof(f19), p19, "/");
            p19 = appendHex32(f19, sizeof(f19), p19, hf.vfe0_lsc_rb[k]);
        }
        p19 = appendStr(f19, sizeof(f19), p19, " mn=");
        for (uint32_t k = 0U; k < 4U; ++k) {
            if (k > 0U) p19 = appendStr(f19, sizeof(f19), p19, "/");
            p19 = appendHex32(f19, sizeof(f19), p19, hf.vfe0_mnds_rb[k]);
        }
        setProperty("H16CamHw19", f19);
    }

    void noteCmdFail(uint16_t opcode, uint32_t size, int32_t rc) {
        if (!fCtrl) return;
        bool pub = false;
        IOLockLock(fCtrlLock);
        fCtrl->cmd_fail_count++;
        fuxi_h16_record_cmd_err(fCtrl, opcode, size, rc);
        if (fCtrl->cmd_fail_count <= 32U) {
            pub = true;
        }
        IOLockUnlock(fCtrlLock);
        if (pub) publishDiagProperties();
    }

    uint32_t copyDiagSnapshot(FuxiH16DiagEntry *out, uint32_t max_entries) {
        if (!fCtrl || !out || max_entries == 0U) return 0U;
        IOLockLock(fCtrlLock);
        const uint32_t n = fuxi_h16_diag_snapshot(&fCtrl->diag, out, max_entries);
        IOLockUnlock(fCtrlLock);
        return n;
    }

    IOReturn handlePowerOn(uint32_t *out_epoch) {
        IOLockLock(fCtrlLock);
        uint32_t epoch = 0U;
        const int32_t rc = fuxi_h16_ctrl_power_on(fCtrl, &epoch);
        native_h16_stats[3] = static_cast<int32_t>(epoch);
        IOLockUnlock(fCtrlLock);
        publishDiagProperties();
        if (out_epoch) *out_epoch = epoch;
        return static_cast<IOReturn>(rc);
    }

    IOReturn handlePowerOff() {
        int32_t rc = 0;
        bool went_off = false;
        {
            CtrlLockGuard cg(this);
            rc = fuxi_h16_ctrl_power_off(fCtrl);
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
            went_off = (fCtrl->powered_on == 0U);
        }
        if (went_off) {
            flushChannelBuffers(0xFFFFFFFFU, kIOReturnAborted);
            for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                __atomic_store_n(&fChannelSeq[c], 0U, __ATOMIC_RELAXED);
            }
        }
        publishDiagProperties();
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleLoadSetfile(task_t task, uint64_t user_va, uint32_t size, uint32_t ch) {
        static constexpr uint32_t kMaxSetfileBytes = 4U * 1024U * 1024U;
        if (!task || ch >= FUXI_H16_MAX_CHANNELS) return kIOReturnBadArgument;
        if (user_va == 0ULL || size == 0U || size > kMaxSetfileBytes) return kIOReturnBadArgument;

        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            user_va, size, kIODirectionOut, task);
        if (!md) return kIOReturnNoMemory;
        IOReturn pr = md->prepare(kIODirectionOut);
        if (pr != kIOReturnSuccess) {
            md->release();
            return pr;
        }
        uint8_t *buf = static_cast<uint8_t *>(IOMalloc(size));
        if (!buf) {
            md->complete(kIODirectionOut);
            md->release();
            return kIOReturnNoMemory;
        }
        const IOByteCount got = md->readBytes(0U, buf, size);
        md->complete(kIODirectionOut);
        md->release();
        if (got != size) {
            IOFree(buf, size);
            return kIOReturnVMError;
        }

        uint8_t *old_buf = nullptr;
        uint32_t old_sz  = 0U;
        {
            CtrlLockGuard cg(this);
            old_buf = fSetfileBuf[ch];
            old_sz  = fSetfileSize[ch];
            fSetfileBuf[ch]  = buf;
            fSetfileSize[ch] = size;
            fCtrl->ch[ch].setfile_size = size;
        }
        if (old_buf && old_sz > 0U) {
            IOFree(old_buf, old_sz);
        }
        IOLog("[fuxi-h16] loadSetfile ch=%u sz=%u\n", ch, size);
        return kIOReturnSuccess;
    }

    IOReturn handleCopySetfile(task_t task, uint64_t user_va, uint32_t size, uint32_t ch) {
        if (!task || ch >= FUXI_H16_MAX_CHANNELS || user_va == 0ULL || size == 0U) {
            return kIOReturnBadArgument;
        }
        uint8_t *tmp = nullptr;
        uint32_t copy_len = 0U;
        {
            CtrlLockGuard cg(this);
            if (!fSetfileBuf[ch] || fSetfileSize[ch] == 0U) {
                return kIOReturnNoMedia;
            }
            copy_len = (size < fSetfileSize[ch]) ? size : fSetfileSize[ch];
            tmp = static_cast<uint8_t *>(IOMalloc(copy_len));
            if (!tmp) return kIOReturnNoMemory;
            memcpy(tmp, fSetfileBuf[ch], copy_len);
        }

        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            user_va, copy_len, kIODirectionIn, task);
        if (!md) {
            IOFree(tmp, copy_len);
            return kIOReturnNoMemory;
        }
        IOReturn pr = md->prepare(kIODirectionIn);
        if (pr != kIOReturnSuccess) {
            md->release();
            IOFree(tmp, copy_len);
            return pr;
        }
        const IOByteCount wrote = md->writeBytes(0U, tmp, copy_len);
        md->complete(kIODirectionIn);
        md->release();
        IOFree(tmp, copy_len);
        return (wrote == copy_len) ? kIOReturnSuccess : kIOReturnVMError;
    }

    IOReturn handleStartCamera(uint32_t ch_mask) {
        __atomic_add_fetch(&native_h16_stats[8], 1, __ATOMIC_RELAXED);
        __atomic_store_n(&fLastS54Mask, ch_mask, __ATOMIC_RELAXED);
        int32_t rc = 0;
        uint32_t newly_started = 0U;
        {
            CtrlLockGuard cg(this);
            const uint32_t prev_mask = fCtrl->streaming_mask;
            rc = fuxi_h16_ctrl_start_camera(fCtrl, ch_mask);
            newly_started = fCtrl->streaming_mask & ~prev_mask;
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        }
        for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
            if ((newly_started & (1U << c)) != 0U) {
                __atomic_store_n(&fChannelSeq[c], 0U, __ATOMIC_RELAXED);
            }
        }
        __atomic_store_n(&fLastStartRc, rc, __ATOMIC_RELAXED);
        publishDiagProperties();
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleStopCamera(uint32_t ch_mask) {
        __atomic_add_fetch(&native_h16_stats[9], 1, __ATOMIC_RELAXED);
        int32_t rc = 0;
        {
            CtrlLockGuard cg(this);
            rc = fuxi_h16_ctrl_stop_camera(fCtrl, ch_mask);
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        }
        if (rc == FUXI_H16_RC_SUCCESS) {
            for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
                if ((ch_mask & (1U << ch)) != 0U) {
                    __atomic_store_n(&fChannelSeq[ch], 0U, __ATOMIC_RELAXED);
                    flushChannelBuffers(ch, kIOReturnAborted);
                }
            }
        }
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleSendCommand(task_t task, const char *proc_name, uint32_t client_type,
                               uint32_t sync_epoch, uint64_t user_va, uint32_t size,
                               uint32_t queue_idx, uint32_t timeout_sec) {
        if (!task || user_va == 0ULL || size < sizeof(FuxiH16CispCmdHeader) || size > kMaxCmdBytes) {
            noteCmdFail(0U, size, FUXI_H16_RC_BAD_ARGUMENT);
            return kIOReturnBadArgument;
        }

        /* Fast power gate before even touching user memory if powered off. */
        IOLockLock(fCtrlLock);
        const bool pwr = (fCtrl->powered_on != 0U);
        const uint32_t cur_epoch = fCtrl->power_up_count;
        IOLockUnlock(fCtrlLock);
        if (!pwr || (client_type == 2U && sync_epoch != cur_epoch)) {
            uint16_t err_op = 10U;
            IOMemoryDescriptor *hmd = IOMemoryDescriptor::withAddressRange(
                user_va, sizeof(FuxiH16CispCmdHeader), kIODirectionIn, task);
            if (hmd) {
                if (hmd->prepare(kIODirectionIn) == kIOReturnSuccess) {
                    FuxiH16CispCmdHeader peek{};
                    if (hmd->readBytes(0U, &peek, sizeof(peek)) == sizeof(peek)) {
                        err_op = peek.opcode;
                    }
                    hmd->complete(kIODirectionIn);
                }
                hmd->release();
            }
            IOLockLock(fCtrlLock);
            fCtrl->cmd_fail_count++;
            fuxi_h16_record_cmd_err(fCtrl, err_op, size, FUXI_H16_RC_NO_POWER);
            fuxi_h16_diag_record(&fCtrl->diag, err_op, 0xFFU, 0U, FUXI_H16_RC_NO_POWER);
            IOLockUnlock(fCtrlLock);
            return kIOReturnNoPower;
        }

        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            user_va, size, kIODirectionInOut, task);
        if (!md) {
            noteCmdFail(10U, size, FUXI_H16_RC_ERROR);
            return kIOReturnNoMemory;
        }
        IOReturn pr = md->prepare(kIODirectionInOut);
        if (pr != kIOReturnSuccess) {
            md->release();
            noteCmdFail(10U, size, static_cast<int32_t>(pr));
            return pr;
        }

        uint8_t *buf = static_cast<uint8_t *>(IOMalloc(size));
        if (!buf) {
            md->complete(kIODirectionInOut);
            md->release();
            noteCmdFail(10U, size, FUXI_H16_RC_ERROR);
            return kIOReturnNoMemory;
        }
        if (md->readBytes(0U, buf, size) != size) {
            IOFree(buf, size);
            md->complete(kIODirectionInOut);
            md->release();
            noteCmdFail(10U, size, static_cast<int32_t>(kIOReturnVMError));
            return kIOReturnVMError;
        }

        FuxiH16CispCmdHeader hdr{};
        memcpy(&hdr, buf, sizeof(hdr));
        const uint16_t opcode = hdr.opcode;
        uint32_t w0 = 0U;
        if (size >= 12U) memcpy(&w0, buf + 8U, 4U);

        const int32_t cmd_seq = __atomic_add_fetch(&native_h16_stats[5], 1, __ATOMIC_RELAXED);
        __atomic_store_n(&native_h16_stats[12], static_cast<int32_t>(opcode), __ATOMIC_RELAXED);

        const uint32_t log_idx = __atomic_fetch_add(&fLogCmdCount, 1U, __ATOMIC_RELAXED);
        if (log_idx < kMaxLogCmds) {
            uint32_t w[8] = { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
            for (uint32_t i = 0U; i < 8U && (8U + (i + 1U) * 4U) <= size; ++i) {
                memcpy(&w[i], buf + 8U + i * 4U, 4U);
            }
            IOLog("[fuxi-h16] cmd#%d proc=%s op=%#06x sz=%u q=%u to=%u w=[%#x %#x %#x %#x %#x %#x %#x %#x]\n",
                  cmd_seq, proc_name ? proc_name : "?", opcode, size, queue_idx, timeout_sec,
                  w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
        }

        uint32_t dbg_in_w[4] = { 0U, 0U, 0U, 0U };
        for (uint32_t i = 0U; i < 4U && (8U + (i + 1U) * 4U) <= size; ++i) {
            memcpy(&dbg_in_w[i], buf + 8U + i * 4U, 4U);
        }
        uint16_t cisp_status = FUXI_H16_CISP_STATUS_OK;
        int32_t rc = 0;
        bool log_unhandled = false;
        bool pub_diag = false;
        uint8_t unhandled_ch = 0xFFU;
        uint8_t dbg_unh = 0U;
        uint32_t newly_started_mask = 0U;
        {
            CtrlLockGuard cg(this);
            const uint32_t prev_stream_mask = fCtrl->streaming_mask;
            rc = fuxi_h16_ctrl_send_command(
                fCtrl, client_type, sync_epoch, buf, size, &cisp_status);
            newly_started_mask = fCtrl->streaming_mask & ~prev_stream_mask;
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
            const uint32_t fail_total = fCtrl->cmd_fail_count + fCtrl->ext_fail_count;
            if (fCtrl->opcode_hist_count != fLastDiagPubUnique ||
                (fail_total != fLastDiagPubFail && fail_total <= 32U) ||
                ((cmd_seq & 63) == 0)) {
                pub_diag = true;
            }
            dbg_unh = fCtrl->last_cmd_unhandled;
            unhandled_ch = fCtrl->last_cmd_ch;
            if (fCtrl->last_cmd_unhandled != 0U) {
                const uint32_t key = (static_cast<uint32_t>(opcode) << 8) | static_cast<uint32_t>(unhandled_ch);
                bool seen = false;
                for (uint32_t i = 0U; i < fSeenUnhandledCount; ++i) {
                    if (fSeenUnhandledKeys[i] == key) {
                        seen = true;
                        break;
                    }
                }
                if (!seen && fSeenUnhandledCount < kMaxSeenUnhandled) {
                    fSeenUnhandledKeys[fSeenUnhandledCount++] = key;
                    log_unhandled = true;
                }
            }
        }
        {
            const uint32_t dslot = __atomic_fetch_add(&gH16DbgCispWr, 1U, __ATOMIC_RELAXED) % kH16DbgCispCap;
            H16DbgCispRec &dr = gH16DbgCisp[dslot];
            dr.op  = opcode;
            dr.sz  = static_cast<uint16_t>(size > 0xFFFFU ? 0xFFFFU : size);
            dr.ch  = unhandled_ch;
            dr.unh = dbg_unh;
            dr.st  = cisp_status;
            dr.rc  = rc;
            memcpy(dr.w, dbg_in_w, sizeof(dr.w));
            memset(dr.r, 0, sizeof(dr.r));
            for (uint32_t i = 0U; i < 4U && (8U + (i + 1U) * 4U) <= size; ++i) {
                memcpy(&dr.r[i], buf + 8U + i * 4U, 4U);
            }
            const uint32_t okey = (static_cast<uint32_t>(opcode) << 8) | static_cast<uint32_t>(unhandled_ch);
            for (uint32_t k = 0U; k < kH16DbgOpCap; ++k) {
                H16DbgOpRec &o = gH16DbgOps[k];
                uint32_t expect = 0U;
                if (o.key != okey &&
                    !__atomic_compare_exchange_n(&o.key, &expect, okey, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) &&
                    expect != okey) continue;
                __atomic_fetch_add(&o.count, 1U, __ATOMIC_RELAXED);
                o.last = gH16DbgCispWr;
                for (uint32_t i = 0U; i < 10U && (8U + (i + 1U) * 4U) <= size; ++i) {
                    memcpy(&o.w[i], buf + 8U + i * 4U, 4U);
                }
                break;
            }
        }
        if (log_unhandled) {
            uint32_t uw[4] = { 0U, 0U, 0U, 0U };
            for (uint32_t i = 0U; i < 4U && (8U + (i + 1U) * 4U) <= size; ++i) {
                memcpy(&uw[i], buf + 8U + i * 4U, 4U);
            }
            IOLog("[fuxi-h16] unhandled op=%#x ch=%u sz=%u w=[%#x %#x %#x %#x]\n",
                  static_cast<unsigned>(opcode), static_cast<unsigned>(unhandled_ch),
                  size, uw[0], uw[1], uw[2], uw[3]);
        }

        /* Handle channel start seq resets & buffer return / stop flushes outside fCtrlLock. */
        if (opcode == FUXI_CISP_CMD_CH_START && newly_started_mask != 0U) {
            for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
                if ((newly_started_mask & (1U << ch)) != 0U) {
                    __atomic_store_n(&fChannelSeq[ch], 0U, __ATOMIC_RELAXED);
                }
            }
        } else if (opcode == FUXI_CISP_CMD_CH_BUFFER_RETURN) {
            flushChannelBuffers(w0 < FUXI_H16_MAX_CHANNELS ? w0 : 0xFFFFFFFFU, kIOReturnAborted);
        } else if (opcode == FUXI_CISP_CMD_CH_STOP) {
            const uint32_t mask = (w0 & 0x80000000U) ? ((w0 >> 16) & 0x3FU)
                                                     : ((w0 < FUXI_H16_MAX_CHANNELS) ? (1U << w0) : 0U);
            for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
                if ((mask & (1U << ch)) != 0U) {
                    __atomic_store_n(&fChannelSeq[ch], 0U, __ATOMIC_RELAXED);
                    flushChannelBuffers(ch, kIOReturnAborted);
                }
            }
        }

        if (rc != FUXI_H16_RC_NO_POWER) {
            (void)md->writeBytes(0U, buf, size);
        }
        IOFree(buf, size);
        md->complete(kIODirectionInOut);
        md->release();
        if (pub_diag) {
            publishDiagProperties();
        }
        return static_cast<IOReturn>(rc);
    }

    void acquireMetaSurface(uint32_t surface_id, task_t task,
                            OSObject **out_surf, IOMemoryMap **out_map,
                            uint8_t **out_va, IOByteCount *out_len) {
        *out_surf = nullptr;
        *out_map  = nullptr;
        *out_va   = nullptr;
        *out_len  = 0U;

        IOLockLock(fLock);
        if (PreMappedSurface *pm = findPreMappedLocked(surface_id, task)) {
            if (pm->is_meta_surface) {
                if (pm->surface) { pm->surface->retain(); *out_surf = pm->surface; }
                if (pm->meta_map) { pm->meta_map->retain(); *out_map = pm->meta_map; }
                *out_va  = pm->meta_va;
                *out_len = pm->meta_len;
            }
        }
        IOLockUnlock(fLock);

        if (!*out_surf && fSurfaceRoot && surface_id != 0U) {
            *out_surf = native_legacy_surface_lookup(fSurfaceRoot, surface_id, task);
        }
    }

    /*
     * SEL 6: Pure-Hardware Zero-Copy Buffer Submission (ZERO CPU pixel touching!).
     * 3-pass batching handles BOTH separate-batch priming (H16ISP sendInitialBuffersToFirmware
     * 0x24ebd4a38 primes >= 19 META buffers before pixel buffers) AND same-batch submissions:
     *   Pass 1: META (0x00), STILL_META (0x08), and AuxMeta (0x19/0x26) — NEVER completed early!
     *           Attach to oldest un-paired in-flight pixel job or push into per-channel FIFO.
     *   Pass 2: SecondaryScaler (0x09) — pin in SMMU, late-attach to a queued PrimaryScaler in
     *           zc_queue if one is waiting, or push into per-channel secondary FIFO for pairing.
     *   Pass 3: PrimaryScaler (0x01) / StillImage (0x07) / StillYCC (0x13) — pair queued META
     *           and optional SecondaryScaler, then dispatch directly to Titan 780 IFE/IPE/BPS!
     */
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

        auto rollbackBatch = [&](uint64_t batch_tag) {
            if (batch_tag == 0ULL) return;
            for (;;) {
                PendingMetaItem mbatch[16]{};
                DetachedSurface dbatch[16]{};
                uint32_t mn = 0U, sn = 0U, dn = 0U;
                IOLockLock(fLock);
                for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS && mn < 16U; ++c) {
                    while (mn < 16U && metaFifoPopByBatchTagLocked(fChQueues[c].meta, batch_tag, &mbatch[mn])) mn++;
                    while (mn < 16U && metaFifoPopByBatchTagLocked(fChQueues[c].still_meta, batch_tag, &mbatch[mn])) mn++;
                    while (mn < 16U && metaFifoPopByBatchTagLocked(fChQueues[c].aux_meta, batch_tag, &mbatch[mn])) mn++;
                }
                for (uint32_t j = 0U; j < kPendingBufCap && mn < 16U; ++j) {
                    if (fInflightJobs[j].valid && fInflightJobs[j].has_meta &&
                        fInflightJobs[j].meta_batch_tag == batch_tag) {
                        mbatch[mn].surface            = fInflightJobs[j].meta_surface;
                        mbatch[mn].map                = fInflightJobs[j].meta_map;
                        fInflightJobs[j].has_meta       = false;
                        fInflightJobs[j].meta_batch_tag = 0ULL;
                        fInflightJobs[j].meta_surface   = nullptr;
                        fInflightJobs[j].meta_map       = nullptr;
                        fInflightJobs[j].meta_va        = nullptr;
                        fInflightJobs[j].meta_len       = 0U;
                        mn++;
                    }
                }
                for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS && sn < 16U; ++c) {
                    PendingSecItem s{};
                    while (sn < 16U && secFifoPopByBatchTagLocked(fChQueues[c].secondary, batch_tag, &s)) {
                        DetachedSurface det{};
                        if (releasePreMapDmaLocked(s.premap_idx, s.surface_id, s.owner_task, &det)) {
                            dbatch[dn++] = det;
                        }
                        sn++;
                    }
                }
                IOLockUnlock(fLock);
                if (mn == 0U && sn == 0U) break;
                const uint32_t undone = mn + sn;
                __atomic_sub_fetch(&fTotalBufsSent, undone, __ATOMIC_RELAXED);
                __atomic_sub_fetch(&native_h16_stats[6], static_cast<int32_t>(undone), __ATOMIC_RELAXED);
                for (uint32_t i = 0U; i < mn; ++i) {
                    if (mbatch[i].map)     mbatch[i].map->release();
                    if (mbatch[i].surface) mbatch[i].surface->release();
                }
                for (uint32_t i = 0U; i < dn; ++i) {
                    teardownDetachedSurface(dbatch[i]);
                }
            }
        };

        /* Phase 0: Validate ALL channels, pre-map ALL pixel surfaces, verify hw_direct_ok & FIFO/slot
         * headroom BEFORE mutating any queue or submitting HW jobs (prevents partial-batch deque desync!). */
        uint32_t need_meta[FUXI_H16_MAX_CHANNELS]{};
        uint32_t need_still_meta[FUXI_H16_MAX_CHANNELS]{};
        uint32_t need_aux_meta[FUXI_H16_MAX_CHANNELS]{};
        uint32_t need_sec[FUXI_H16_MAX_CHANNELS]{};
        uint32_t need_pri = 0U;

        IOReturn result = kIOReturnSuccess;
        for (uint32_t idx = 0U; idx < count; ++idx) {
            const FuxiH16SendBufferItem &it = items[idx];
            const uint32_t ch = FUXI_H16_POOL_CH(it.pool_id);
            if (ch >= FUXI_H16_MAX_CHANNELS) {
                result = kIOReturnBadArgument;
                break;
            }
            if (isPrimaryMetaPool(it.pool_id)) {
                if (FUXI_H16_POOL_TYPE(it.pool_id) == FUXI_H16_POOL_TYPE_STILL_META) {
                    need_still_meta[ch]++;
                } else {
                    need_meta[ch]++;
                }
            } else if (isAuxMetaPool(it.pool_id)) {
                need_aux_meta[ch]++;
            } else {
                if (isSecondaryScalerPool(it.pool_id)) {
                    need_sec[ch]++;
                } else {
                    need_pri++;
                }
                uint32_t pm_idx = kPreMapCap;
                IOLockLock(fLock);
                PreMappedSurface *pm = findPreMappedLocked(it.surface_id, task, &pm_idx);
                IOLockUnlock(fLock);
                if (!pm) {
                    const IOReturn pm_rc = preMapSurface(it.surface_id, task);
                    if (pm_rc != kIOReturnSuccess) {
                        IOLog("[fuxi-h16] sendBuffers: pool %#x surface %u cannot be mapped, rc %#x\n",
                              it.pool_id, it.surface_id, pm_rc);
                        result = pm_rc;
                        break;
                    }
                }
            }
        }

        struct RejectedBuf { uint32_t pool, fmt, w, h, y_str, uv_str; } rejected{};
        uint64_t batch_tag = 0ULL;
        if (result == kIOReturnSuccess) {
            IOLockLock(fLock);
            for (uint32_t idx = 0U; idx < count; ++idx) {
                const FuxiH16SendBufferItem &it = items[idx];
                if (isPrimaryMetaPool(it.pool_id) || isAuxMetaPool(it.pool_id)) continue;
                uint32_t pm_idx = kPreMapCap;
                PreMappedSurface *pm = findPreMappedLocked(it.surface_id, task, &pm_idx);
                if (!pm || pm->is_meta_surface || pm->iova_base == 0ULL || pm->pending_unmap) {
                    rejected = { it.pool_id, pm ? pm->pixel_format : 1U, 0U, 0U, pm ? pm->is_meta_surface : 0U,
                                 pm ? pm->pending_unmap : 0U };
                    result = kIOReturnNoResources;
                    break;
                }
                if (!pm->hw_direct_ok) {
                    result = !isDirectFormat(pm->pixel_format)
                                 ? kIOReturnUnsupported
                                 : kIOReturnBadArgument;
                    __atomic_store_n(&fLastZcRc, -4, __ATOMIC_RELAXED);
                    rejected = { it.pool_id, pm->pixel_format, pm->p0_w, pm->p0_h, pm->p0_str, pm->p1_str };
                    break;
                }
            }
            if (result == kIOReturnSuccess) {
                uint32_t free_inflight = 0U;
                uint32_t unpaired_meta[FUXI_H16_MAX_CHANNELS]{};
                uint32_t unpaired_still_meta[FUXI_H16_MAX_CHANNELS]{};
                for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                    if (!fInflightJobs[j].valid) {
                        free_inflight++;
                    } else if (!fInflightJobs[j].has_meta && fInflightJobs[j].owner == client &&
                               fInflightJobs[j].channel < FUXI_H16_MAX_CHANNELS) {
                        if (fInflightJobs[j].is_still) {
                            unpaired_still_meta[fInflightJobs[j].channel]++;
                        } else {
                            unpaired_meta[fInflightJobs[j].channel]++;
                        }
                    }
                }
                if (free_inflight < need_pri) {
                    result = kIOReturnNoResources;
                } else {
                    for (uint32_t c = 0U; c < FUXI_H16_MAX_CHANNELS; ++c) {
                        if (fChQueues[c].meta.count + need_meta[c] > kPendingMetaCap + unpaired_meta[c] ||
                            fChQueues[c].still_meta.count + need_still_meta[c] > kPendingMetaCap + unpaired_still_meta[c] ||
                            fChQueues[c].aux_meta.count + need_aux_meta[c] > kPendingMetaCap ||
                            fChQueues[c].secondary.count + need_sec[c] > kPendingSecCap) {
                            result = kIOReturnNoResources;
                            break;
                        }
                    }
                }
            }
            if (result == kIOReturnSuccess) {
                batch_tag = fNextJobCookie++;
                if (batch_tag == 0ULL) batch_tag = fNextJobCookie++;
            }
            IOLockUnlock(fLock);
        }

        if (result != kIOReturnSuccess) {
            if (rejected.fmt != 0U) {
                IOLog("[fuxi-h16] sendBuffers: pool %#x of %u items has fmt %#x %ux%u stride %u/%u, not a direct target\n",
                      rejected.pool, count, rejected.fmt, rejected.w, rejected.h, rejected.y_str, rejected.uv_str);
            }
            IOFree(items, max_bytes);
            return result;
        }

        /* Pass 1: Enqueue / attach ALL META, STILL_META, and AuxMeta items first (NO early completion!). */
        for (uint32_t idx = 0U; idx < count; ++idx) {
            const FuxiH16SendBufferItem &it = items[idx];
            const bool is_pri_meta = isPrimaryMetaPool(it.pool_id);
            const bool is_aux_meta = isAuxMetaPool(it.pool_id);
            if (!is_pri_meta && !is_aux_meta) continue;

            const uint32_t mch = FUXI_H16_POOL_CH(it.pool_id);
            if (mch >= FUXI_H16_MAX_CHANNELS) {
                result = kIOReturnBadArgument;
                break;
            }

            OSObject    *msurf = nullptr;
            IOMemoryMap *mmap  = nullptr;
            uint8_t     *mva   = nullptr;
            IOByteCount  mlen  = 0U;
            acquireMetaSurface(it.surface_id, task, &msurf, &mmap, &mva, &mlen);

            PendingMetaItem mi{};
            mi.owner      = client;
            mi.owner_task = task;
            mi.surface_id = it.surface_id;
            mi.pool_id    = it.pool_id;
            mi.surface    = msurf;
            mi.map        = mmap;
            mi.va         = mva;
            mi.len        = mlen;
            mi.batch_tag  = batch_tag;
            mi.callback   = it.callback;
            mi.refcon     = it.refcon;
            mi.wake_port  = args->asyncWakePort;
            H16AsyncHelper::setRef(mi.async_ref, args->asyncWakePort, it.callback, it.refcon, task);

            bool accepted = false;
            IOLockLock(fLock);
            if (is_aux_meta) {
                accepted = metaFifoPushLocked(fChQueues[mch].aux_meta, mi);
            } else {
                const bool m_still = (FUXI_H16_POOL_TYPE(it.pool_id) == FUXI_H16_POOL_TYPE_STILL_META);
                /* Attach to oldest (smallest cookie) un-paired in-flight pixel job on (mch, m_still, client). */
                int best_j = -1;
                uint64_t best_cookie = 0xFFFFFFFFFFFFFFFFULL;
                for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                    if (fInflightJobs[j].valid && !fInflightJobs[j].has_meta &&
                        fInflightJobs[j].channel == mch && fInflightJobs[j].owner == client &&
                        fInflightJobs[j].is_still == m_still &&
                        fInflightJobs[j].cookie < best_cookie) {
                        best_j = static_cast<int>(j);
                        best_cookie = fInflightJobs[j].cookie;
                    }
                }
                if (best_j >= 0) {
                    InflightHwJob &jb  = fInflightJobs[best_j];
                    jb.has_meta        = true;
                    jb.meta_surface_id = mi.surface_id;
                    jb.meta_pool_id    = mi.pool_id;
                    jb.meta_batch_tag  = batch_tag;
                    jb.meta_surface    = mi.surface;
                    jb.meta_map        = mi.map;
                    jb.meta_va         = mi.va;
                    jb.meta_len        = mi.len;
                    jb.meta_callback   = mi.callback;
                    jb.meta_refcon     = mi.refcon;
                    jb.meta_wake_port  = mi.wake_port;
                    memcpy(jb.meta_async_ref, mi.async_ref, sizeof(jb.meta_async_ref));
                    accepted = true;
                } else {
                    accepted = metaFifoPushLocked(
                        m_still ? fChQueues[mch].still_meta : fChQueues[mch].meta, mi);
                }
            }
            IOLockUnlock(fLock);

            if (!accepted) {
                if (mmap)  mmap->release();
                if (msurf) msurf->release();
                result = kIOReturnNoResources;
                break;
            }
            __atomic_add_fetch(&fTotalBufsSent, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[6], 1, __ATOMIC_RELAXED);
        }

        /* Pass 2: Pin & enqueue ALL SecondaryScaler (pt = 0x09) items into per-channel FIFO.
         * Late-attach onto pre-existing Primary jobs is deferred to Pass 4 (ONLY after Pass 3 succeeds)
         * so a Pass 3 HW submission failure can roll back the entire batch atomically! */
        uint32_t pass2_sec_ch[kMaxSendItems]{};
        uint64_t pass2_sec_cookie[kMaxSendItems]{};
        uint32_t pass2_sec_cnt = 0U;

        for (uint32_t idx = 0U; idx < count && result == kIOReturnSuccess; ++idx) {
            const FuxiH16SendBufferItem &it = items[idx];
            if (!isSecondaryScalerPool(it.pool_id)) continue;

            const uint32_t ch = FUXI_H16_POOL_CH(it.pool_id);
            if (ch >= FUXI_H16_MAX_CHANNELS) {
                result = kIOReturnBadArgument;
                break;
            }

            uint32_t pm_idx = kPreMapCap;
            PendingSecItem sec{};
            IOReturn reject_rc = kIOReturnNoResources;
            bool queued = false;

            IOLockLock(fLock);
            PreMappedSurface *pm = findPreMappedLocked(it.surface_id, task, &pm_idx);
            if (pm && !pm->is_meta_surface && pm->iova_base != 0ULL && !pm->pending_unmap) {
                if (!pm->hw_direct_ok) {
                    reject_rc = !isDirectFormat(pm->pixel_format)
                                    ? kIOReturnUnsupported
                                    : kIOReturnBadArgument;
                    __atomic_store_n(&fLastZcRc, -4, __ATOMIC_RELAXED);
                } else if (fChQueues[ch].secondary.count < kPendingSecCap) {
                    uint64_t sc = fNextJobCookie++;
                    if (sc == 0ULL) sc = fNextJobCookie++;

                    __atomic_add_fetch(&pm->in_flight_dma, 1U, __ATOMIC_ACQ_REL);
                    sec.attaching     = false;
                    sec.flush_pending = false;
                    sec.flush_status  = kIOReturnSuccess;
                    sec.surface_id    = it.surface_id;
                    sec.cookie        = sc;
                    sec.batch_tag     = batch_tag;
                    sec.owner         = client;
                    sec.owner_task    = task;
                    sec.pool_id       = it.pool_id;
                    sec.premap_idx    = pm_idx;
                    sec.pixel_format  = pm->pixel_format;
                    sec.y_stride      = pm->p0_str;
                    sec.uv_stride     = pm->p1_str;
                    sec.w             = static_cast<uint16_t>(pm->p0_w);
                    sec.h             = static_cast<uint16_t>(pm->p0_h);
                    sec.y_iova        = pm->iova_base + static_cast<uint64_t>(pm->p0_off);
                    sec.uv_iova       = pm->iova_base + static_cast<uint64_t>(pm->p1_off);
                    sec.callback      = it.callback;
                    sec.refcon        = it.refcon;
                    sec.wake_port     = args->asyncWakePort;
                    H16AsyncHelper::setRef(sec.async_ref, args->asyncWakePort, it.callback, it.refcon, task);
                    queued = secFifoPushLocked(fChQueues[ch].secondary, sec);
                }
            }
            IOLockUnlock(fLock);

            if (!queued) {
                result = reject_rc;
                break;
            }
            if (pass2_sec_cnt < kMaxSendItems) {
                pass2_sec_ch[pass2_sec_cnt]     = ch;
                pass2_sec_cookie[pass2_sec_cnt] = sec.cookie;
                pass2_sec_cnt++;
            }
            __atomic_add_fetch(&fTotalBufsSent, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[6], 1, __ATOMIC_RELAXED);
        }

        /* Pass 3: Pin & dispatch PrimaryScaler / StillImage / StillYCC pixel items with paired META + SecondaryScaler. */
        for (uint32_t idx = 0U; idx < count && result == kIOReturnSuccess; ++idx) {
            const FuxiH16SendBufferItem &px_it = items[idx];
            if (isPrimaryMetaPool(px_it.pool_id) || isAuxMetaPool(px_it.pool_id) ||
                isSecondaryScalerPool(px_it.pool_id)) {
                continue;
            }

            const uint32_t ch    = FUXI_H16_POOL_CH(px_it.pool_id);
            const uint32_t ptype = FUXI_H16_POOL_TYPE(px_it.pool_id);
            if (ch >= FUXI_H16_MAX_CHANNELS) {
                result = kIOReturnBadArgument;
                break;
            }

            IOLockLock(fCtrlLock);
            uint32_t stream_idx = fuxi_h16_ctrl_active_stream(fCtrl, ch);
            int use_flash = 0;
            uint32_t warm_permille = 500U;
            const int wants_still = fuxi_h16_ctrl_ch_wants_still(fCtrl, ch, ptype, &use_flash, &warm_permille);
            IOLockUnlock(fCtrlLock);
            if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) stream_idx = 0U;

            QcomCamZeroCopyTarget tgt{};
            int job_slot = -1;
            uint64_t cookie = 0ULL;
            uint32_t px_fmt = 0U;
            uint32_t pm_idx = kPreMapCap;
            PendingMetaItem popped_mi{};
            bool has_mi = false;
            bool popped_mi_from_still = false;
            PendingSecItem popped_sec{};
            bool has_sec = false;

            IOLockLock(fLock);
            PreMappedSurface *pm = findPreMappedLocked(px_it.surface_id, task, &pm_idx);
            IOReturn reject_rc = kIOReturnNoResources;
            if (pm && !pm->is_meta_surface && pm->iova_base != 0ULL && !pm->pending_unmap) {
                if (!pm->hw_direct_ok) {
                    /* Reject non-NV12 (e.g. RAW10/BGRA) or misaligned/invalid surfaces rather than
                     * feeding bogus y_iova/uv_iova to IFE/IPE DMA. */
                    reject_rc = !isDirectFormat(pm->pixel_format)
                                    ? kIOReturnUnsupported
                                    : kIOReturnBadArgument;
                    __atomic_store_n(&fLastZcRc, -4, __ATOMIC_RELAXED);
                } else {
                    for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                        if (!fInflightJobs[j].valid) {
                            job_slot = static_cast<int>(j);
                            break;
                        }
                    }
                }
                if (job_slot >= 0) {
                    cookie = fNextJobCookie++;
                    if (cookie == 0ULL) cookie = fNextJobCookie++;
                    __atomic_add_fetch(&pm->in_flight_dma, 1U, __ATOMIC_ACQ_REL);
                    px_fmt = pm->pixel_format;

                    tgt.y_iova        = pm->iova_base + static_cast<uint64_t>(pm->p0_off);
                    tgt.uv_iova       = pm->iova_base + static_cast<uint64_t>(pm->p1_off);
                    tgt.y_stride      = pm->p0_str;
                    tgt.uv_stride     = pm->p1_str;
                    tgt.width         = pm->p0_w;
                    tgt.height        = pm->p0_h;
                    tgt.pixel_format  = pm->pixel_format;
                    tgt.is_still      = wants_still ? 1U : 0U;
                    tgt.on_capture    = tgt.is_still;
                    tgt.use_flash     = (wants_still && use_flash) ? 1U : 0U;
                    tgt.warm_permille = static_cast<uint16_t>(warm_permille);
                    tgt.job_cookie    = cookie;

                    InflightHwJob &jb = fInflightJobs[job_slot];
                    memset(&jb, 0, sizeof(jb));
                    jb.valid         = true;
                    jb.is_still      = wants_still != 0;
                    jb.cookie        = cookie;
                    jb.owner         = client;
                    jb.owner_task    = task;
                    jb.channel       = ch;
                    jb.stream_idx    = stream_idx;
                    jb.px_surface_id = px_it.surface_id;
                    jb.px_pool_id    = px_it.pool_id;
                    jb.px_premap_idx = pm_idx;
                    jb.px_w          = static_cast<uint16_t>(pm->p0_w);
                    jb.px_h          = static_cast<uint16_t>(pm->p0_h);
                    jb.px_callback   = px_it.callback;
                    jb.px_refcon     = px_it.refcon;
                    jb.px_wake_port  = args->asyncWakePort;
                    H16AsyncHelper::setRef(jb.px_async_ref, args->asyncWakePort, px_it.callback, px_it.refcon, task);

                    /* Pop a queued META/STILL_META item from this channel's FIFO. */
                    if (wants_still) {
                        has_mi = metaFifoPopLocked(fChQueues[ch].still_meta, client, &popped_mi);
                        popped_mi_from_still = has_mi;
                        if (!has_mi && ptype == FUXI_H16_POOL_TYPE_PRIMARY) {
                            has_mi = metaFifoPopLocked(fChQueues[ch].meta, client, &popped_mi);
                            popped_mi_from_still = false;
                        }
                    } else {
                        has_mi = metaFifoPopLocked(fChQueues[ch].meta, client, &popped_mi);
                        popped_mi_from_still = false;
                    }
                    if (has_mi) {
                        jb.has_meta        = true;
                        jb.meta_surface_id = popped_mi.surface_id;
                        jb.meta_pool_id    = popped_mi.pool_id;
                        jb.meta_batch_tag  = popped_mi.batch_tag;
                        jb.meta_surface    = popped_mi.surface;
                        jb.meta_map        = popped_mi.map;
                        jb.meta_va         = popped_mi.va;
                        jb.meta_len        = popped_mi.len;
                        jb.meta_callback   = popped_mi.callback;
                        jb.meta_refcon     = popped_mi.refcon;
                        jb.meta_wake_port  = popped_mi.wake_port;
                        memcpy(jb.meta_async_ref, popped_mi.async_ref, sizeof(jb.meta_async_ref));
                    }

                    /* Pop a queued SecondaryScaler (pt = 0x09) item onto IPE VIDEO_OUT for single-pass dual-scaler! */
                    if (!wants_still && ptype == FUXI_H16_POOL_TYPE_PRIMARY &&
                        secFifoPopLocked(fChQueues[ch].secondary, client, true, &popped_sec)) {
                        has_sec = true;
                        tgt.video_y_iova       = popped_sec.y_iova;
                        tgt.video_uv_iova      = popped_sec.uv_iova;
                        tgt.video_y_stride     = popped_sec.y_stride;
                        tgt.video_uv_stride    = popped_sec.uv_stride;
                        tgt.video_width        = popped_sec.w;
                        tgt.video_height       = popped_sec.h;
                        tgt.video_pixel_format = popped_sec.pixel_format;
                        tgt.video_job_cookie   = popped_sec.cookie;

                        jb.has_sec        = true;
                        jb.sec_cookie     = popped_sec.cookie;
                        jb.sec_surface_id = popped_sec.surface_id;
                        jb.sec_pool_id    = popped_sec.pool_id;
                        jb.sec_premap_idx = popped_sec.premap_idx;
                        jb.sec_w          = popped_sec.w;
                        jb.sec_h          = popped_sec.h;
                        jb.sec_callback   = popped_sec.callback;
                        jb.sec_refcon     = popped_sec.refcon;
                        jb.sec_wake_port  = popped_sec.wake_port;
                        memcpy(jb.sec_async_ref, popped_sec.async_ref, sizeof(jb.sec_async_ref));
                    }
                }
            }
            IOLockUnlock(fLock);

            if (job_slot < 0) {
                result = reject_rc;
                break;
            }

            __atomic_add_fetch(&fTotalBufsSent, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[6], 1, __ATOMIC_RELAXED);

            QcomCamColorSpace color;
            IOLockLock(fCtrlLock);
            fuxi_h16_ctrl_color_space(fCtrl, ch, px_fmt, tgt.width, wants_still, &color);
            IOLockUnlock(fCtrlLock);

            const uint32_t blog = __atomic_fetch_add(&fLogBufCount, 1U, __ATOMIC_RELAXED);
            if (blog < kMaxLogBufs) {
                IOLog("[fuxi-h16] zcSubmit#%u sid=%u pool=%#x st=%u iova=%#llx %ux%u fmt=%#x still=%d sec=%u\n",
                      blog, px_it.surface_id, px_it.pool_id, stream_idx,
                      static_cast<unsigned long long>(tgt.y_iova), tgt.width, tgt.height,
                      px_fmt, wants_still, tgt.video_y_iova != 0ULL ? 1U : 0U);
            }

            (void)qcom_camera_set_color_space(stream_idx, &color);

            const int sub_rc = qcom_camera_submit_zero_copy_job(stream_idx, &tgt);

            if (sub_rc != 0) {
                /* Cleanly un-reserve this failed job without emitting spurious async completions while
                 * returning kIOReturnNoResources; restore any earlier-batch META/Sec back to their FIFOs! */
                __atomic_store_n(&fLastZcRc, static_cast<int32_t>(sub_rc), __ATOMIC_RELAXED);
                DetachedSurface rdet[2]{};
                uint32_t rdet_cnt = 0U;
                OSObject *rel_msurf = nullptr;
                IOMemoryMap *rel_mmap = nullptr;
                uint32_t undone = 0U;

                IOLockLock(fLock);
                if (fInflightJobs[job_slot].valid && fInflightJobs[job_slot].cookie == cookie) {
                    memset(&fInflightJobs[job_slot], 0, sizeof(fInflightJobs[job_slot]));
                    undone++;
                    if (releasePreMapDmaLocked(pm_idx, px_it.surface_id, task, &rdet[rdet_cnt])) {
                        rdet_cnt++;
                    }
                    if (has_mi) {
                        if (popped_mi.batch_tag == batch_tag) {
                            rel_mmap  = popped_mi.map;
                            rel_msurf = popped_mi.surface;
                            undone++;
                        } else if (!metaFifoPushFrontLocked(
                                       popped_mi_from_still ? fChQueues[ch].still_meta : fChQueues[ch].meta,
                                       popped_mi)) {
                            rel_mmap  = popped_mi.map;
                            rel_msurf = popped_mi.surface;
                        }
                    }
                    if (has_sec) {
                        if (popped_sec.batch_tag == batch_tag) {
                            undone++;
                            if (releasePreMapDmaLocked(popped_sec.premap_idx, popped_sec.surface_id,
                                                       popped_sec.owner_task, &rdet[rdet_cnt])) {
                                rdet_cnt++;
                            }
                        } else if (!secFifoPushFrontLocked(fChQueues[ch].secondary, popped_sec)) {
                            if (releasePreMapDmaLocked(popped_sec.premap_idx, popped_sec.surface_id,
                                                       popped_sec.owner_task, &rdet[rdet_cnt])) {
                                rdet_cnt++;
                            }
                        }
                    }
                }
                IOLockUnlock(fLock);

                if (undone > 0U) {
                    __atomic_sub_fetch(&fTotalBufsSent, undone, __ATOMIC_RELAXED);
                    __atomic_sub_fetch(&native_h16_stats[6], static_cast<int32_t>(undone), __ATOMIC_RELAXED);
                }
                if (rel_mmap)  rel_mmap->release();
                if (rel_msurf) rel_msurf->release();
                for (uint32_t k = 0U; k < rdet_cnt; ++k) {
                    teardownDetachedSurface(rdet[k]);
                }
                result = kIOReturnNoResources;
                break;
            }
            __atomic_store_n(&fLastZcRc, 0, __ATOMIC_RELAXED);
        }

        /* Pass 4: Late-attach any SecondaryScaler items still unconsumed after Pass 3 onto existing
         * unpaired PrimaryScaler jobs (with P1-1 attaching / flush_pending race protection!). */
        if (result == kIOReturnSuccess) {
            for (uint32_t s_i = 0U; s_i < pass2_sec_cnt; ++s_i) {
                const uint32_t ch = pass2_sec_ch[s_i];
                const uint64_t sc = pass2_sec_cookie[s_i];
                if (ch >= FUXI_H16_MAX_CHANNELS || sc == 0ULL) continue;

                PendingSecItem sec{};
                uint64_t cand_cookie = 0ULL;
                uint32_t cand_stream = QCOM_CAM_ACTIVE_STREAMS;

                IOLockLock(fLock);
                SecFifo &sq = fChQueues[ch].secondary;
                int found_pos = -1;
                for (uint32_t k = 0U; k < sq.count; ++k) {
                    const uint32_t pos = (sq.head + k) % kPendingSecCap;
                    if (sq.items[pos].cookie == sc && !sq.items[pos].attaching) {
                        found_pos = static_cast<int>(pos);
                        break;
                    }
                }
                if (found_pos >= 0) {
                    uint64_t best_cookie = 0xFFFFFFFFFFFFFFFFULL;
                    for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                        if (fInflightJobs[j].valid && !fInflightJobs[j].is_still &&
                            !fInflightJobs[j].has_sec && fInflightJobs[j].channel == ch &&
                            fInflightJobs[j].owner == client &&
                            FUXI_H16_POOL_TYPE(fInflightJobs[j].px_pool_id) == FUXI_H16_POOL_TYPE_PRIMARY &&
                            fInflightJobs[j].cookie < best_cookie) {
                            best_cookie = fInflightJobs[j].cookie;
                            cand_cookie = fInflightJobs[j].cookie;
                            cand_stream = fInflightJobs[j].stream_idx;
                        }
                    }
                    if (cand_cookie != 0ULL && cand_stream < QCOM_CAM_ACTIVE_STREAMS) {
                        sq.items[found_pos].attaching = true;
                        sec = sq.items[found_pos];
                    }
                }
                IOLockUnlock(fLock);

                if (cand_cookie != 0ULL && cand_stream < QCOM_CAM_ACTIVE_STREAMS) {
                    QcomCamZeroCopyTarget vfields{};
                    vfields.video_y_iova       = sec.y_iova;
                    vfields.video_uv_iova      = sec.uv_iova;
                    vfields.video_y_stride     = sec.y_stride;
                    vfields.video_uv_stride    = sec.uv_stride;
                    vfields.video_width        = sec.w;
                    vfields.video_height       = sec.h;
                    vfields.video_pixel_format = sec.pixel_format;
                    vfields.video_job_cookie   = sec.cookie;

                    const int arc = qcom_camera_attach_zero_copy_video(cand_stream, cand_cookie, &vfields);
                    PendingSecItem flushed_sec{};
                    bool do_flush_abort  = false;
                    bool do_flush_send   = false;
                    DetachedSurface flushed_det{};
                    bool has_flushed_det = false;

                    IOLockLock(fLock);
                    if (arc == 0) {
                        /* Attached into zc_queue: move from secondary FIFO to InflightHwJob if still live
                         * (if HW already completed it, onHwFrameComplete already popped sec.cookie!). */
                        PendingSecItem claimed{};
                        if (secFifoPopByCookieLocked(fChQueues[ch].secondary, sec.cookie, &claimed)) {
                            bool attached_to_job = false;
                            for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                                if (fInflightJobs[j].valid && fInflightJobs[j].cookie == cand_cookie &&
                                    !fInflightJobs[j].has_sec) {
                                    InflightHwJob &jb = fInflightJobs[j];
                                    jb.has_sec        = true;
                                    jb.sec_cookie     = claimed.cookie;
                                    jb.sec_surface_id = claimed.surface_id;
                                    jb.sec_pool_id    = claimed.pool_id;
                                    jb.sec_premap_idx = claimed.premap_idx;
                                    jb.sec_w          = claimed.w;
                                    jb.sec_h          = claimed.h;
                                    jb.sec_callback   = claimed.callback;
                                    jb.sec_refcon     = claimed.refcon;
                                    jb.sec_wake_port  = claimed.wake_port;
                                    memcpy(jb.sec_async_ref, claimed.async_ref, sizeof(jb.sec_async_ref));
                                    attached_to_job = true;
                                    break;
                                }
                            }
                            if (!attached_to_job) {
                                /* Primary job was already flushed/removed before we re-acquired fLock! */
                                flushed_sec     = claimed;
                                do_flush_abort  = true;
                                do_flush_send   = (claimed.owner != nullptr);
                                has_flushed_det = releasePreMapDmaLocked(claimed.premap_idx, claimed.surface_id,
                                                                         claimed.owner_task, &flushed_det);
                            }
                        }
                    } else {
                        /* Primary was already popped by HW; if flushed while attaching, abort immediately! */
                        SecFifo &sq2 = fChQueues[ch].secondary;
                        for (uint32_t k = 0U; k < sq2.count; ++k) {
                            const uint32_t pos = (sq2.head + k) % kPendingSecCap;
                            if (sq2.items[pos].cookie == sec.cookie) {
                                if (sq2.items[pos].flush_pending) {
                                    PendingSecItem claimed{};
                                    if (secFifoPopByCookieLocked(sq2, sec.cookie, &claimed)) {
                                        flushed_sec     = claimed;
                                        do_flush_abort  = true;
                                        do_flush_send   = (claimed.owner != nullptr);
                                        has_flushed_det = releasePreMapDmaLocked(claimed.premap_idx, claimed.surface_id,
                                                                                 claimed.owner_task, &flushed_det);
                                    }
                                } else {
                                    sq2.items[pos].attaching = false;
                                }
                                break;
                            }
                        }
                    }
                    IOLockUnlock(fLock);

                    if (do_flush_abort) {
                        if (do_flush_send) {
                            io_user_reference_t a[4] = { 0ULL, 0ULL, flushed_sec.surface_id, 0ULL };
                            const IOReturn fst = flushed_sec.flush_pending ? flushed_sec.flush_status : kIOReturnAborted;
                            (void)H16AsyncHelper::sendResult(flushed_sec.async_ref, fst, a, 3U);
                        }
                        __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
                        __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
                        if (has_flushed_det) {
                            teardownDetachedSurface(flushed_det);
                        }
                    }
                }
            }
        } else {
            rollbackBatch(batch_tag);
        }
        IOFree(items, max_bytes);
        return result;
    }

    IOReturn handleSetStrobeState(bool enabled) {
        __atomic_add_fetch(&native_h16_stats[11], 1, __ATOMIC_RELAXED);
        bool torch_active = false;
        uint32_t rear_stream = 0U;
        bool found_rear = false;
        IOLockLock(fCtrlLock);
        fCtrl->strobe_state = enabled ? 1U : 0U;
        for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            if (!found_rear && fuxi_h16_channel_to_sensor(ch, &sid, nullptr) &&
                sid != QCOM_CAM_FRONT && (fCtrl->streaming_mask & (1U << ch)) != 0U) {
                const uint32_t sidx = fuxi_h16_ctrl_active_stream(fCtrl, ch);
                if (sidx < QCOM_CAM_ACTIVE_STREAMS && sidx != 1U) {
                    rear_stream = sidx;
                    found_rear = true;
                }
            }
            if (!enabled) {
                if (fCtrl->ch[ch].torch_level_milli > 0U) {
                    fCtrl->ch[ch].torch_level_milli = 0U;
                    fCtrl->ch[ch].torch_off_ts = mach_continuous_time();
                }
            } else if (fCtrl->ch[ch].torch_level_milli > 0U) {
                torch_active = true;
            }
        }
        IOLockUnlock(fCtrlLock);
        setProperty("StrobeState", enabled ? kOSBooleanTrue : kOSBooleanFalse);
        if (!enabled) {
            (void)qcom_camera_set_flash_mode(rear_stream, QCOM_CAM_FLASH_OFF);
            (void)qcom_camera_set_torch_cct(rear_stream, 500U);
        } else if (!torch_active) {
            (void)qcom_camera_set_flash_mode(rear_stream, QCOM_CAM_FLASH_AUTO);
        }
        return kIOReturnSuccess;
    }

    bool noteSelErrorLocked(uint32_t selector) {
        for (uint32_t i = 0U; i < fSeenErrSelCount; ++i) {
            if (fSeenErrSelKeys[i] == selector) {
                return false;
            }
        }
        if (fSeenErrSelCount < kMaxSeenErrSel) {
            fSeenErrSelKeys[fSeenErrSelCount++] = selector;
            return true;
        }
        return false;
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
    uint32_t       fPowerRefCount = 0U;
    uint32_t       fStartedChMask = 0U;
    uint32_t       fClientType = 0U;
    uint32_t       fSyncEpoch = 0U;
    char           fProcName[32]{};

    IOReturn recordAndReturn(uint32_t selector, uint8_t ch, IOReturn rc) {
        bool log_err = false;
        if (fProvider && fProvider->fCtrl) {
            IOLockLock(fProvider->fCtrlLock);
            if (selector != 10U) {
                fuxi_h16_diag_record(&fProvider->fCtrl->diag, static_cast<uint16_t>(selector),
                                     ch, 0U, static_cast<int32_t>(rc));
            }
            if (rc != kIOReturnSuccess) {
                fProvider->fCtrl->ext_fail_count++;
                fuxi_h16_record_sel_err(fProvider->fCtrl,
                                        static_cast<uint16_t>(selector),
                                        static_cast<int32_t>(rc));
                log_err = fProvider->noteSelErrorLocked(selector);
            }
            IOLockUnlock(fProvider->fCtrlLock);
        }
        if (log_err) {
            fProvider->publishDiagProperties();
            IOLog("[fuxi-h16] sel-err sel=%u ch=%u rc=%#x\n",
                  selector, static_cast<unsigned>(ch), static_cast<unsigned>(rc));
        }
        return rc;
    }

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
            if (fStartedChMask != 0U) {
                const uint32_t mask = fStartedChMask;
                fStartedChMask = 0U;
                (void)fProvider->handleStopCamera(mask);
            }
            while (fPowerRefCount > 0U) {
                fPowerRefCount--;
                (void)fProvider->handlePowerOff();
            }
            fProvider->cleanupClientResources(this, fTask);
            fProvider->publishDiagProperties();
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
        if (!args || !fProvider || !fProvider->fCtrl || selector >= FUXI_H16_SELECTOR_COUNT) {
            if (fProvider && fProvider->fCtrl) {
                IOLockLock(fProvider->fCtrlLock);
                fProvider->fCtrl->ext_fail_count++;
                fuxi_h16_record_sel_err(fProvider->fCtrl,
                                        static_cast<uint16_t>(selector & 0xFFFFU),
                                        FUXI_H16_RC_BAD_ARGUMENT);
                IOLockUnlock(fProvider->fCtrlLock);
            }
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
            return recordAndReturn(selector, 0xFFU, kIOReturnUnsupported);
        }

        if (args->scalarInputCount != spec->in_scalars ||
            args->scalarOutputCount != spec->out_scalars) {
            return recordAndReturn(selector, 0xFFU, kIOReturnBadArgument);
        }

        FuxiH16Controller *ctrl = fProvider->fCtrl;
        switch (selector) {
        case 3U: /* Open(type) */
            fIsOpen = true;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 4U: /* Close() */
            if (!fIsOpen) return recordAndReturn(selector, 0xFFU, kIOReturnNotPermitted);
            fIsOpen = false;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 5U: /* GetPoweredOnAndSyncEpoch() -> outSc[0] */
            IOLockLock(fProvider->fCtrlLock);
            fSyncEpoch = ctrl->power_up_count;
            args->scalarOutput[0] = ctrl->powered_on ? 1ULL : 0ULL;
            IOLockUnlock(fProvider->fCtrlLock);
            return kIOReturnSuccess;
        case 6U: /* ISP_SendBuffers_gated (ASYNC) */ {
            const IOReturn rc = fProvider->handleSendBuffers(this, fTask, args);
            if (rc != kIOReturnSuccess) {
                __atomic_add_fetch(&fProvider->fSel6FailCount, 1U, __ATOMIC_RELAXED);
                fProvider->publishDiagProperties();
            }
            return rc;
        }
        case 7U: /* LoadFirmware */
            IOLockLock(fProvider->fCtrlLock);
            ctrl->firmware_loaded = 1U;
            IOLockUnlock(fProvider->fCtrlLock);
            fProvider->setProperty("FirmwareLoaded", kOSBooleanTrue);
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 8U: /* LoadSetfile(userVA, size, chan) — proven H16ISP.mediacapture 0x24eb8d634 */ {
            const uint64_t va = args->scalarInput[0];
            const uint32_t sz = static_cast<uint32_t>(args->scalarInput[1]);
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[2]);
            const IOReturn rc = fProvider->handleLoadSetfile(fTask, va, sz, ch);
            return recordAndReturn(selector, ch < FUXI_H16_MAX_CHANNELS ? static_cast<uint8_t>(ch) : 0xFFU, rc);
        }
        case 9U: /* ForgetFirmware */
            IOLockLock(fProvider->fCtrlLock);
            ctrl->firmware_loaded = 0U;
            IOLockUnlock(fProvider->fCtrlLock);
            fProvider->setProperty("FirmwareLoaded", kOSBooleanFalse);
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 10U: /* ISP_SendCommand_gated(userVA, size, queue, timeoutSec) */ {
            const IOReturn rc = fProvider->handleSendCommand(
                fTask,
                fProcName,
                fClientType,
                fSyncEpoch,
                args->scalarInput[0],
                static_cast<uint32_t>(args->scalarInput[1]),
                static_cast<uint32_t>(args->scalarInput[2]),
                static_cast<uint32_t>(args->scalarInput[3]));
            return (rc == kIOReturnSuccess) ? rc : recordAndReturn(selector, 0xFFU, rc);
        }
        case 11U: /* PowerOnCamera */ {
            const IOReturn rc = fProvider->handlePowerOn(&fSyncEpoch);
            if (rc == kIOReturnSuccess) fPowerRefCount++;
            return recordAndReturn(selector, 0xFFU, rc);
        }
        case 12U: /* PowerOffCamera */ {
            const IOReturn rc = fProvider->handlePowerOff();
            if (rc == kIOReturnSuccess && fPowerRefCount > 0U) fPowerRefCount--;
            return recordAndReturn(selector, 0xFFU, rc);
        }
        case 13U: /* GetClockInfo -> 16B */ {
            IOLockLock(fProvider->fCtrlLock);
            const bool pwr = (ctrl->powered_on != 0U);
            IOLockUnlock(fProvider->fCtrlLock);
            if (!pwr) {
                __atomic_add_fetch(&fProvider->fSel13FailCount, 1U, __ATOMIC_RELAXED);
                return kIOReturnNoPower;
            }
            /* H16ISP 0x24eb97098 / 0x24ebfe39c..0x24ebfe454:
             *   word0 = mach_absolute_time(), word1 = mach_continuous_time() (24 MHz ticks). */
            FuxiH16ClockInfo clk{};
            clk.mach_absolute   = mach_absolute_time();
            clk.mach_continuous = mach_continuous_time();
            const IOReturn rc = writeArgsStructOut(args, &clk, sizeof(clk));
            if (rc != kIOReturnSuccess) {
                __atomic_add_fetch(&fProvider->fSel13FailCount, 1U, __ATOMIC_RELAXED);
            }
            return rc;
        }
        case 14U: /* GetChannelInfo(chan) -> 156B (authentic V57AP Apple sensor_id + 16 fields) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= ctrl->num_channels) {
                return recordAndReturn(selector, 0xFFU, kIOReturnNoResources);
            }
            if (ch == FUXI_H16_CH_REAR_TELE && !ctrl->tele_enabled) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnNoMedia);
            }
            uint32_t chip_id = 0U;
            if (!opsChannelProbed(nullptr, ch, &chip_id)) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnNoMedia);
            }
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            (void)fuxi_h16_channel_to_sensor(ch, &sid, nullptr);
            QcomCamEepromCal cal{};
            const bool has_cal = (qcom_camera_get_eeprom(sid, &cal) == 0);
            FuxiH16ChannelInfo ci{};
            if (!fuxi_h16_fill_channel_info(ch, 1U, chip_id,
                                                 has_cal ? &cal : nullptr, &ci)) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnNoMedia);
            }
            return recordAndReturn(selector, static_cast<uint8_t>(ch), writeArgsStructOut(args, &ci, sizeof(ci)));
        }
        case 15U: /* GetISPInfo -> 24B */ {
            FuxiH16IspInfo info{};
            info.total_buffers_sent     = __atomic_load_n(&fProvider->fTotalBufsSent, __ATOMIC_RELAXED);
            info.total_buffers_returned = __atomic_load_n(&fProvider->fTotalBufsReturned, __ATOMIC_RELAXED);
            info.pearl_cam_present      = 0U;
            info.shmem_region1_size     = 0x100000U;
            info.shmem_region0_size     = 0x100000U;
            info.flag18f                = ctrl->preloaded_dt;
            return recordAndReturn(selector, 0xFFU, writeArgsStructOut(args, &info, sizeof(info)));
        }
        case 20U: /* GetSetfileSize(chan) -> outSc[0] */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            IOLockLock(fProvider->fCtrlLock);
            args->scalarOutput[0] = (ch < FUXI_H16_MAX_CHANNELS) ? ctrl->ch[ch].setfile_size : 0ULL;
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, ch < FUXI_H16_MAX_CHANNELS ? static_cast<uint8_t>(ch) : 0xFFU, kIOReturnSuccess);
        }
        case 21U: /* Enable/DisableSensor(chan, enable, opt) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const bool en = (args->scalarInput[1] != 0ULL);
            if (ch < FUXI_H16_MAX_CHANNELS) {
                IOLockLock(fProvider->fCtrlLock);
                if (en) ctrl->active_sensor_mask |= (1U << ch);
                else    ctrl->active_sensor_mask &= ~(1U << ch);
                IOLockUnlock(fProvider->fCtrlLock);
            }
            return recordAndReturn(selector, ch < FUXI_H16_MAX_CHANNELS ? static_cast<uint8_t>(ch) : 0xFFU, kIOReturnSuccess);
        }
        case 24U:
        case 44U:
        case 59U:
        case 70U:
            args->scalarOutput[0] = 0ULL;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 28U: /* GetChannelSensorConfig(chan, cfgIdx) -> 212B */ {
            const uint32_t ch  = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cfg = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= ctrl->num_channels) {
                return recordAndReturn(selector, 0xFFU, kIOReturnNoResources);
            }
            if ((ch == FUXI_H16_CH_REAR_TELE && !ctrl->tele_enabled) ||
                !opsChannelProbed(nullptr, ch, nullptr)) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnNoDevice);
            }
            FuxiH16SensorConfig sc{};
            if (!fuxi_h16_fill_sensor_config(ch, cfg, &sc)) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnBadArgument);
            }
            return recordAndReturn(selector, static_cast<uint8_t>(ch), writeArgsStructOut(args, &sc, sizeof(sc)));
        }
        case 34U: /* GetISPVersion */
            args->scalarOutput[0] = ctrl->isp_version;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 35U: /* GetISPRevision */
            args->scalarOutput[0] = ctrl->isp_revision;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 36U: /* GetNumChannels */
            args->scalarOutput[0] = ctrl->num_channels;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 40U: /* RegisterFirmwareWorkProcessor (24B) */ {
            uint8_t wp[24]{};
            uint32_t got = 0U;
            IOReturn rr = readArgsStructIn(args, wp, sizeof(wp), &got);
            if (rr == kIOReturnSuccess && got == sizeof(wp)) {
                IOLockLock(fProvider->fCtrlLock);
                memcpy(ctrl->work_proc_desc, wp, sizeof(wp));
                IOLockUnlock(fProvider->fCtrlLock);
            }
            return recordAndReturn(selector, 0xFFU, rr);
        }
        case 48U: /* ReserveChannel(chan, flags) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= FUXI_H16_MAX_CHANNELS) return recordAndReturn(selector, 0xFFU, kIOReturnBadArgument);
            IOLockLock(fProvider->fCtrlLock);
            ctrl->reserved_mask |= (1U << ch);
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnSuccess);
        }
        case 49U: /* ReleaseChannel(chan) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= FUXI_H16_MAX_CHANNELS) return recordAndReturn(selector, 0xFFU, kIOReturnBadArgument);
            IOLockLock(fProvider->fCtrlLock);
            ctrl->reserved_mask &= ~(1U << ch);
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnSuccess);
        }
        case 52U: /* PPMAdmissionCheck */
            args->scalarOutput[0] = args->scalarInput[2];
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 54U: /* StartCamera(channelMask) - supports single & multi-bit masks! */ {
            const uint32_t ch_mask = static_cast<uint32_t>(args->scalarInput[0]);
            const IOReturn rc = fProvider->handleStartCamera(ch_mask);
            if (rc == kIOReturnSuccess) fStartedChMask |= ch_mask;
            return recordAndReturn(selector, 0xFFU, rc);
        }
        case 55U: /* StopCamera(channelMask) */ {
            const uint32_t ch_mask = static_cast<uint32_t>(args->scalarInput[0]);
            const IOReturn rc = fProvider->handleStopCamera(ch_mask);
            if (rc == kIOReturnSuccess) fStartedChMask &= ~ch_mask;
            return recordAndReturn(selector, 0xFFU, rc);
        }
        case 56U: /* CopySetfile(userVA, size, chan) — proven H16ISP.mediacapture 0x24ebb98bc */ {
            const uint64_t va = args->scalarInput[0];
            const uint32_t sz = static_cast<uint32_t>(args->scalarInput[1]);
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[2]);
            const IOReturn rc = fProvider->handleCopySetfile(fTask, va, sz, ch);
            return recordAndReturn(selector, ch < FUXI_H16_MAX_CHANNELS ? static_cast<uint8_t>(ch) : 0xFFU, rc);
        }
        case 68U: /* CreateMultiCameraSession (52B -> 0x3400) */ {
            FuxiH16MultiCamSessionIn mc_in{};
            uint32_t got = 0U;
            IOReturn rr = readArgsStructIn(args, &mc_in, sizeof(mc_in), &got);
            if (rr != kIOReturnSuccess || got != sizeof(mc_in)) {
                return recordAndReturn(selector, 0xFFU, (rr != kIOReturnSuccess) ? rr : kIOReturnBadArgument);
            }
            IOLockLock(fProvider->fCtrlLock);
            const int32_t rc = fuxi_h16_ctrl_create_multicam(ctrl, &mc_in);
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, 0xFFU, static_cast<IOReturn>(rc));
        }
        case 69U: /* DestroyMultiCameraSession (-> 0x3401) */ {
            IOLockLock(fProvider->fCtrlLock);
            const int32_t rc = fuxi_h16_ctrl_destroy_multicam(ctrl);
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, 0xFFU, static_cast<IOReturn>(rc));
        }
        case 83U: /* GetFrontAutoFocus (reads DT /product/camera/front-auto-focus) */
            args->scalarOutput[0] = ctrl->front_af_dt ? 1ULL : 0ULL;
            return recordAndReturn(selector, FUXI_H16_CH_FRONT, kIOReturnSuccess);
        case 57U:
        case 91U: /* GetExclaveEnablementStatus = 0 (clean non-Exclave IOSurface flow!) */
        case 92U: /* GetExclaveEnabledPlatform = 0 */
        case 93U:
        case 108U:
        case 116U:
            args->scalarOutput[0] = 0ULL;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 81U: /* PreMapClientSurface(surfaceID) */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->preMapSurface(static_cast<uint32_t>(args->scalarInput[0]), fTask));
        case 82U: /* ReleasePreMappedClientSurface(surfaceID) */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->releasePreMappedSurface(static_cast<uint32_t>(args->scalarInput[0]), fTask));
        case 86U: /* SetFaceDetectionCameraExtrinsics (12B) */ {
            uint32_t ext[3]{};
            uint32_t got = 0U;
            IOReturn rr = readArgsStructIn(args, ext, sizeof(ext), &got);
            if (rr == kIOReturnSuccess) {
                IOLockLock(fProvider->fCtrlLock);
                memcpy(ctrl->face_extrinsics, ext, sizeof(ext));
                IOLockUnlock(fProvider->fCtrlLock);
            }
            return recordAndReturn(selector, 0xFFU, rr);
        }
        case 89U: /* RegisterExclaveChannelNotification -> Error in non-Exclave mode */
            return recordAndReturn(selector, 0xFFU, kIOReturnError);
        case 94U: /* GetFrontIRPDPConfig (firc absent) */
            return recordAndReturn(selector, FUXI_H16_CH_FIRC, kIOReturnUnsupported);
        case 95U: /* GetChannelCalibrationNVM(chan, type) -> 8476B (0x211c) */ {
            const uint32_t ch       = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cal_type = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= ctrl->num_channels) {
                return recordAndReturn(selector, 0xFFU, kIOReturnNoResources);
            }
            if (cal_type > 3U) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnBadArgument);
            }
            FuxiH16CalNvmLsc *nvm = static_cast<FuxiH16CalNvmLsc *>(IOMalloc(sizeof(FuxiH16CalNvmLsc)));
            if (!nvm) return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnNoMemory);
            memset(nvm, 0, sizeof(*nvm));

            IOReturn rc = kIOReturnNoMedia;
            const bool probed = !(ch == FUXI_H16_CH_REAR_TELE && !ctrl->tele_enabled) &&
                                (opsChannelProbed(nullptr, ch, nullptr) != 0);
            if (cal_type == FUXI_H16_CAL_NVM_TYPE_LSC && probed) {
                QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
                QcomCamLscTable lsc{};
                const QcomCamLscTable *lsc_ptr = nullptr;
                if (fuxi_h16_channel_to_sensor(ch, &sid, nullptr) &&
                    qcom_camera_get_lsc(sid, &lsc) == 0 && lsc.valid) {
                    lsc_ptr = &lsc;
                }
                if (fuxi_h16_fill_cal_nvm_lsc(ch, 1U, lsc_ptr, nvm)) {
                    rc = writeArgsStructOut(args, nvm, sizeof(*nvm));
                }
            } else {
                (void)writeArgsStructOut(args, nvm, sizeof(*nvm));
            }
            IOFree(nvm, sizeof(*nvm));
            return recordAndReturn(selector, static_cast<uint8_t>(ch), rc);
        }
        case 96U: /* SetStrobeState(bool) */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->handleSetStrobeState(args->scalarInput[0] != 0ULL));
        case 97U: /* SetLidarState(bool) */
            IOLockLock(fProvider->fCtrlLock);
            ctrl->lidar_state = (args->scalarInput[0] != 0ULL) ? 1U : 0U;
            IOLockUnlock(fProvider->fCtrlLock);
            fProvider->setProperty("LidarState", (args->scalarInput[0] != 0ULL) ? kOSBooleanTrue : kOSBooleanFalse);
            return recordAndReturn(selector, FUXI_H16_CH_LIDAR, kIOReturnSuccess);
        case 99U: /* GetChannelStreamStats(chan) -> 8B */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            if (ch >= ctrl->num_channels) {
                return recordAndReturn(selector, 0xFFU, kIOReturnNoResources);
            }
            IOLockLock(fProvider->fCtrlLock);
            const uint64_t total = ctrl->ch[ch].stream_total_abs;
            ctrl->ch[ch].stream_total_abs = 0ULL;
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, static_cast<uint8_t>(ch),
                                   writeArgsStructOut(args, &total, sizeof(total)));
        }
        case 100U: /* GetPowerTimeStats -> 16B */ {
            IOLockLock(fProvider->fCtrlLock);
            const uint64_t on_ns = ctrl->power_on_time_ns;
            IOLockUnlock(fProvider->fCtrlLock);
            uint64_t times[2] = { on_ns, mach_absolute_time() };
            return recordAndReturn(selector, 0xFFU, writeArgsStructOut(args, times, sizeof(times)));
        }
        case 101U: /* PublishInfoToRegistry */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->handlePublishInfoToRegistry(
                                       fTask,
                                       args->scalarInput[0],
                                       static_cast<uint32_t>(args->scalarInput[1]),
                                       args->scalarInput[2],
                                       static_cast<uint32_t>(args->scalarInput[3])));
        case 102U: /* GetChannelLSCPolyCoeffs(chan, cfgIdx) -> 72B (7 x int64 Q7.56) */ {
            const uint32_t ch  = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t cfg = static_cast<uint32_t>(args->scalarInput[1]);
            if (ch >= ctrl->num_channels) {
                return recordAndReturn(selector, 0xFFU, kIOReturnNoResources);
            }
            const bool probed = !(ch == FUXI_H16_CH_REAR_TELE && !ctrl->tele_enabled) &&
                                (opsChannelProbed(nullptr, ch, nullptr) != 0);
            QcomCamSensorId sid = QCOM_CAM_REAR_MAIN;
            QcomCamLscTable lsc{};
            const QcomCamLscTable *lsc_ptr = nullptr;
            if (probed && fuxi_h16_channel_to_sensor(ch, &sid, nullptr) &&
                qcom_camera_get_lsc(sid, &lsc) == 0 && lsc.valid) {
                lsc_ptr = &lsc;
            }
            uint8_t poly[FUXI_H16_LSC_POLY_BYTES]{};
            if (!fuxi_h16_fill_lsc_poly_from_lsc(ch, cfg, probed ? 1U : 0U, lsc_ptr, poly)) {
                return recordAndReturn(selector, static_cast<uint8_t>(ch), kIOReturnBadArgument);
            }
            return recordAndReturn(selector, static_cast<uint8_t>(ch),
                                   writeArgsStructOut(args, poly, sizeof(poly)));
        }
        case 104U: /* GetISPVersionRev -> {ver, rev} (matches 0x0632 word order) */
            args->scalarOutput[0] = ctrl->isp_version;
            args->scalarOutput[1] = ctrl->isp_revision;
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        case 105U: /* IsISPPoweredOffAndIdle */
            IOLockLock(fProvider->fCtrlLock);
            args->scalarOutput[0] = (!ctrl->powered_on && ctrl->streaming_mask == 0U) ? 1ULL : 0ULL;
            IOLockUnlock(fProvider->fCtrlLock);
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        default: {
            if (spec->out_struct_size > 0U && spec->out_struct_size != FUXI_H16_VAR_STRUCT &&
                spec->out_struct_size <= 8192U) {
                uint8_t *z = static_cast<uint8_t *>(IOMalloc(spec->out_struct_size));
                if (!z) return recordAndReturn(selector, 0xFFU, kIOReturnNoMemory);
                memset(z, 0, spec->out_struct_size);
                IOReturn wr = writeArgsStructOut(args, z, spec->out_struct_size);
                IOFree(z, spec->out_struct_size);
                return recordAndReturn(selector, 0xFFU, wr);
            }
            return recordAndReturn(selector, 0xFFU, kIOReturnSuccess);
        }
        }
    }
};

OSDefineMetaClassAndStructors(AppleH16CamIn, IOService)
OSDefineMetaClassAndStructors(AppleH16CamInUserClient, IOUserClient)
static_assert(sizeof(AppleH16CamIn) <= 4096U, "AppleH16CamIn instance must fit well below 16 KiB OSMetaClass limit");
static_assert(sizeof(AppleH16CamInUserClient) <= 4096U, "AppleH16CamInUserClient instance must fit well below 16 KiB OSMetaClass limit");

extern "C" void fuxi_apple_h16_get_stats(int32_t out_stats[16])
{
    if (!out_stats) return;
    for (uint32_t i = 0U; i < 16U; ++i) {
        out_stats[i] = __atomic_load_n(&native_h16_stats[i], __ATOMIC_RELAXED);
    }
}

extern "C" uint32_t fuxi_apple_h16_get_diag_ring(FuxiH16DiagEntry *out_entries, uint32_t max_entries)
{
    AppleH16CamIn *svc = __atomic_load_n(&gH16Service, __ATOMIC_ACQUIRE);
    if (!svc) return 0U;
    return svc->copyDiagSnapshot(out_entries, max_entries);
}

extern "C" uint32_t fuxi_apple_h16_format_diag(char *out_buf, uint32_t max_len)
{
    AppleH16CamIn *svc = __atomic_load_n(&gH16Service, __ATOMIC_ACQUIRE);
    if (!svc) return 0U;
    return svc->formatDiagSummary(out_buf, max_len);
}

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

extern "C" int snprintf(char *, size_t, const char *, ...);

extern "C" int fuxi_apple_h16_dbg_cmd(const char *cmd, char *out, uint32_t cap) {
    if (!out || cap == 0U) return -1;
    out[0] = '\0';
    if (!cmd) cmd = "";
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    auto parse_u32 = [](const char **pp, uint32_t *val) -> bool {
        const char *s = *pp;
        while (*s == ' ' || *s == '\t') s++;
        if (*s == '\0') return false;
        uint32_t base = 10U;
        if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
            base = 16U;
            s += 2;
        }
        uint32_t v = 0U;
        bool any = false;
        while (*s) {
            uint32_t d = 99U;
            if (*s >= '0' && *s <= '9') d = static_cast<uint32_t>(*s - '0');
            else if (base == 16U && *s >= 'a' && *s <= 'f') d = static_cast<uint32_t>(*s - 'a' + 10);
            else if (base == 16U && *s >= 'A' && *s <= 'F') d = static_cast<uint32_t>(*s - 'A' + 10);
            else break;
            v = v * base + d;
            s++;
            any = true;
        }
        if (!any) return false;
        *val = v;
        *pp = s;
        return true;
    };

    if (strncmp(cmd, "meta", 4) == 0) {
        const H16DbgMetaRec &m = gH16DbgLastMeta;
        if (!m.valid) {
            snprintf(out, cap, "meta: none yet\n");
            return 0;
        }
        uint32_t s[5] = { 0U, 0U, 0U, 0U, 0U };
        if (m.snap_len >= 0x150U) {
            for (uint32_t i = 0U; i < 5U; ++i) {
                memcpy(&s[i], gH16DbgMetaSnap + 0x14U + i * 4U, 4U);
            }
        }
        snprintf(out, cap,
                 "meta: ch=%u seq=%u has=%u len=%u wrote=%u px=%ux%u still=%u s=[%#x %#x %#x %#x %#x]\n",
                 m.ch, m.seq, m.has_meta, m.meta_len, m.wrote, m.px_w, m.px_h, m.is_still,
                 s[0], s[1], s[2], s[3], s[4]);
        return 0;
    }

    if (strncmp(cmd, "clear", 5) == 0) {
        __atomic_store_n(&gH16DbgPokeLock, 1U, __ATOMIC_RELEASE);
        memset(gH16DbgPokes, 0, sizeof(gH16DbgPokes));
        __atomic_store_n(&gH16DbgPokeLock, 0U, __ATOMIC_RELEASE);
        snprintf(out, cap, "h16 pokes cleared\n");
        return 0;
    }

    if (strncmp(cmd, "poke", 4) == 0) {
        const char *p = cmd + 4;
        uint32_t slot = 0U, off = 0U, val = 0U, width = 4U;
        if (!parse_u32(&p, &slot) || !parse_u32(&p, &off) || !parse_u32(&p, &val)) {
            snprintf(out, cap, "usage: h16 poke <slot> <off> <val> [1|2|4]\n");
            return 0;
        }
        (void)parse_u32(&p, &width);
        if (width != 1U && width != 2U && width != 4U) width = 4U;
        __atomic_store_n(&gH16DbgPokeLock, 1U, __ATOMIC_RELEASE);
        int idx = -1;
        for (uint32_t i = 0U; i < kH16DbgMaxPokes; ++i) {
            if (gH16DbgPokes[i].valid && gH16DbgPokes[i].slot == slot && gH16DbgPokes[i].off == off) {
                idx = static_cast<int>(i);
                break;
            }
        }
        if (idx < 0) {
            for (uint32_t i = 0U; i < kH16DbgMaxPokes; ++i) {
                if (!gH16DbgPokes[i].valid) {
                    idx = static_cast<int>(i);
                    break;
                }
            }
        }
        if (idx >= 0) {
            gH16DbgPokes[idx].slot  = static_cast<uint8_t>(slot);
            gH16DbgPokes[idx].width = static_cast<uint8_t>(width);
            gH16DbgPokes[idx].off   = off;
            gH16DbgPokes[idx].val   = val;
            gH16DbgPokes[idx].valid = 1U;
        }
        __atomic_store_n(&gH16DbgPokeLock, 0U, __ATOMIC_RELEASE);
        snprintf(out, cap, "h16 poke[%d]: slot=%u off=%#x val=%#x w=%u\n", idx, slot, off, val, width);
        return 0;
    }

    if (strncmp(cmd, "dump", 4) == 0) {
        const char *p = cmd + 4;
        uint32_t slot = 0U, off = 0U, len = 64U;
        if (!parse_u32(&p, &slot) || !parse_u32(&p, &off)) {
            snprintf(out, cap, "usage: h16 dump <slot> <off> [len]\n");
            return 0;
        }
        (void)parse_u32(&p, &len);
        if (len > 128U) len = 128U;
        uint32_t base = 0U;
        if (slot < FUXI_H16_META_MAX_SLOTS && gH16DbgLastMeta.snap_len >= 0x150U) {
            memcpy(&base, gH16DbgMetaSnap + 0x14U + slot * 4U, 4U);
        }
        int pos = snprintf(out, cap, "s%u@%#x+%#x:", slot, base, off);
        for (uint32_t i = 0U; i < len && pos + 10 < static_cast<int>(cap); i += 4U) {
            if (base + off + i + 4U > gH16DbgLastMeta.snap_len) break;
            uint32_t v = 0U;
            memcpy(&v, gH16DbgMetaSnap + base + off + i, 4U);
            pos += snprintf(out + pos, cap - static_cast<uint32_t>(pos), " %08x", v);
        }
        if (pos + 2 < static_cast<int>(cap)) {
            out[pos++] = '\n';
            out[pos] = '\0';
        }
        return 0;
    }

    /* ops [op]: every command since boot as op/ch=count@last, or the last arguments of one op */
    if (strncmp(cmd, "ops", 3) == 0) {
        const char *p = cmd + 3;
        uint32_t want = 0U;
        const bool one = parse_u32(&p, &want);
        int pos = snprintf(out, cap, "wr=%u\n", __atomic_load_n(&gH16DbgCispWr, __ATOMIC_ACQUIRE));
        for (uint32_t k = 0U; k < kH16DbgOpCap && pos + 150 < static_cast<int>(cap); ++k) {
            const H16DbgOpRec &o = gH16DbgOps[k];
            if (o.key == 0U || (one && (o.key >> 8) != want)) continue;
            pos += snprintf(out + pos, cap - static_cast<uint32_t>(pos), "%x/%x=%u@%u%s", o.key >> 8, o.key & 0xFFU,
                            o.count, o.last, one ? ":" : " ");
            for (uint32_t i = 0U; one && i < 10U; ++i) {
                pos += snprintf(out + pos, cap - static_cast<uint32_t>(pos), " %x", o.w[i]);
            }
            if (one) pos += snprintf(out + pos, cap - static_cast<uint32_t>(pos), "\n");
        }
        return 0;
    }

    if (strncmp(cmd, "log", 3) == 0) {
        const uint32_t wr = __atomic_load_n(&gH16DbgCispWr, __ATOMIC_ACQUIRE);
        const uint32_t cnt = (wr < kH16DbgCispCap) ? wr : kH16DbgCispCap;
        const uint32_t start = wr - cnt;
        int pos = snprintf(out, cap, "cisp_wr=%u\n", wr);
        for (uint32_t i = 0U; i < cnt && pos + 110 < static_cast<int>(cap); ++i) {
            const uint32_t idx = (start + cnt - 1U - i) % kH16DbgCispCap; /* newest first: the reply is limited */
            const H16DbgCispRec &d = gH16DbgCisp[idx];
            pos += snprintf(out + pos, cap - static_cast<uint32_t>(pos),
                            "%#06x%s sz=%u ch=%u rc=%#x w=%x,%x,%x,%x r=%x,%x,%x,%x\n",
                            d.op, d.unh ? "*" : "", d.sz, d.ch, static_cast<unsigned>(d.rc),
                            d.w[0], d.w[1], d.w[2], d.w[3],
                            d.r[0], d.r[1], d.r[2], d.r[3]);
        }
        return 0;
    }

    snprintf(out, cap, "usage: h16 meta|log|poke <slot> <off> <val> [1|2|4]|dump <slot> <off> [len]|clear\n");
    return 0;
}

#endif  // KERNEL || XNU_KERNEL_PRIVATE
