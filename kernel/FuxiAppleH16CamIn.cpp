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
 *     0x0972), seamless 1x Wide / 2x ISZ / 3.2x physical S5K3K1 Telephoto zoom handoff,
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

/* Tracks a live hardware DMA job submitted to Titan 780 IFE/IPE/BPS until hardware completion. */
struct InflightHwJob {
    bool                     valid;
    bool                     has_meta;
    bool                     is_still;
    uint8_t                  pad0;
    uint64_t                 cookie;
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 channel;
    uint32_t                 stream_idx;
    /* Pinned pixel surface reference (in_flight_dma incremented at submit, decremented on HW done) */
    uint32_t                 px_surface_id;
    uint32_t                 px_pool_id;
    uint32_t                 px_premap_idx;
    uint16_t                 px_w;
    uint16_t                 px_h;
    uint64_t                 px_callback;
    uint64_t                 px_refcon;
    mach_port_t              px_wake_port;
    OSAsyncReference64       px_async_ref;
    /* Optional paired 79-slot META/STILL_META surface (CPU-written on HW completion) */
    uint32_t                 meta_surface_id;
    uint32_t                 meta_pool_id;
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

int opsTeleHwProbed(void *)
{
    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    return info.tele_probed ? 1 : 0;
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
int opsReadOisHall(void *, uint32_t st, uint64_t t, QcomCamOisHallBatch *o) { return qcom_camera_read_ois_hall(st, t, o); }
int opsSetEisEnable(void *, uint32_t st, int en)                     { return qcom_camera_set_eis_enable(st, en); }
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
uint64_t opsNowCont(void *) { return mach_continuous_time(); }

}  // namespace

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

    uint32_t           fTotalBufsSent = 0U;
    uint32_t           fTotalBufsReturned = 0U;
    uint32_t           fSel6FailCount = 0U;
    uint32_t           fSel13FailCount = 0U;
    int32_t            fLastStartRc = 0;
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
    uint64_t           fNextJobCookie = 1ULL;
    uint32_t           fCompletedSeq = 0U;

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
            if (!fuxi_h16_fill_channel_info_plat(fCtrl->platform_id, ch, 1U, chip_id,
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
            staged.hw_direct_ok   =
                (fmt == kFmt420f || fmt == kFmt420v) &&
                dst_w >= 64U && dst_h >= 64U && dst_w <= kMaxSurfaceW && dst_h <= kMaxSurfaceH &&
                ((dst_w & 1U) == 0U) && ((dst_h & 1U) == 0U) &&
                (y_str >= dst_w) && ((y_str & 15U) == 0U) &&
                (uv_str >= dst_w) && ((uv_str & 15U) == 0U) &&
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

    void cleanupClientResources(AppleH16CamInUserClient *client, task_t task) {
        /* First flush any queued zero-copy jobs on streams owned by this client. */
        uint32_t stream_mask = 0U;
        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
            if (fInflightJobs[i].valid && fInflightJobs[i].owner == client) {
                if (fInflightJobs[i].stream_idx < QCOM_CAM_ACTIVE_STREAMS) {
                    stream_mask |= (1U << fInflightJobs[i].stream_idx);
                }
            }
        }
        IOLockUnlock(fLock);

        for (uint32_t st = 0U; st < QCOM_CAM_ACTIVE_STREAMS; ++st) {
            if ((stream_mask & (1U << st)) != 0U) {
                qcom_camera_flush_zero_copy_jobs(st, static_cast<int>(kIOReturnAborted));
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
            return;
        }
        IOLockLock(fCtrlLock);
        const uint32_t st = fuxi_h16_ctrl_active_stream(fCtrl, ch);
        IOLockUnlock(fCtrlLock);
        if (st < QCOM_CAM_ACTIVE_STREAMS) {
            qcom_camera_flush_zero_copy_jobs(st, static_cast<int>(status));
        }
    }

    static bool isMetaPool(uint32_t pool_id) {
        const uint32_t pt = FUXI_H16_POOL_TYPE(pool_id);
        return (pt == FUXI_H16_POOL_TYPE_META || pt == FUXI_H16_POOL_TYPE_STILL_META);
    }

    /* Populate a small 79-slot V57AP META / STILL_META buffer on CPU & flush ONLY metadata bytes. */
    void fillMetaSurface(uint32_t ch, uint32_t frame_seq, bool is_still,
                         uint16_t paired_w, uint16_t paired_h,
                         OSObject *surf, uint8_t *va, IOByteCount len) {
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
            {
                CtrlLockGuard cg(this);
                wrote = fuxi_h16_ctrl_fill_meta(
                    fCtrl, ch, frame_seq, is_still ? 1U : 0U,
                    paired_w, paired_h, va, static_cast<size_t>(len));
            }
            if (wrote > 0U) {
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

        InflightHwJob job{};
        bool found = false;
        DetachedSurface deferred_det{};
        bool do_deferred_unmap = false;

        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
            if (fInflightJobs[i].valid && fInflightJobs[i].cookie == target->job_cookie) {
                job = fInflightJobs[i];
                memset(&fInflightJobs[i], 0, sizeof(fInflightJobs[i]));
                found = true;
                break;
            }
        }
        if (found && job.px_premap_idx < kPreMapCap) {
            PreMappedSurface &pm = fPreMapped[job.px_premap_idx];
            if (pm.in_use && pm.surface_id == job.px_surface_id && pm.owner_task == job.owner_task) {
                const uint32_t prev = __atomic_load_n(&pm.in_flight_dma, __ATOMIC_ACQUIRE);
                const uint32_t rem  = (prev > 0U) ? __atomic_sub_fetch(&pm.in_flight_dma, 1U, __ATOMIC_ACQ_REL) : 0U;
                if (rem == 0U) {
                    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&pm.in_flight_dma)));
                    if (pm.pending_unmap) {
                        deferred_det      = detachPreMappedLocked(pm);
                        do_deferred_unmap = true;
                    }
                }
            }
        }
        IOLockUnlock(fLock);

        if (!found) return;

        const IOReturn io_st = (status == 0) ? kIOReturnSuccess : kIOReturnAborted;
        const uint32_t seq   = __atomic_add_fetch(&fCompletedSeq, 1U, __ATOMIC_RELAXED);

        /* Fill paired 79-slot META/STILL_META (small CPU struct ONLY — ZERO pixel touches!). */
        if (job.has_meta && job.meta_surface) {
            if (status == 0) {
                fillMetaSurface(job.channel, seq, job.is_still, job.px_w, job.px_h,
                                job.meta_surface, job.meta_va, job.meta_len);
            }
            if (job.meta_map) job.meta_map->release();
            job.meta_surface->release();
        }

        /* Deliver authentic V57AP completion notification (batched count=4 when wake/cb/refcon match). */
        if (job.has_meta &&
            job.px_wake_port == job.meta_wake_port &&
            job.px_callback  == job.meta_callback &&
            job.px_refcon    == job.meta_refcon) {
            io_user_reference_t async_args[4] = { 0ULL, 0ULL, job.px_surface_id, job.meta_surface_id };
            (void)H16AsyncHelper::sendResult(job.px_async_ref, io_st, async_args, 4U);
            __atomic_add_fetch(&fTotalBufsReturned, 2U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[7], 2, __ATOMIC_RELAXED);
        } else {
            io_user_reference_t async_args0[4] = { 0ULL, 0ULL, job.px_surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(job.px_async_ref, io_st, async_args0, 3U);
            __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
            if (job.has_meta) {
                io_user_reference_t async_args1[4] = { 0ULL, 0ULL, job.meta_surface_id, 0ULL };
                (void)H16AsyncHelper::sendResult(job.meta_async_ref, io_st, async_args1, 3U);
                __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
            }
        }

        /* Execute deferred SEL 82 SMMU TLBIVAL+TLBSYNC unmap cleanly outside fLock! */
        if (do_deferred_unmap) {
            teardownDetachedSurface(deferred_det);
        }
    }

public:
    void free() override {
        qcom_camera_set_completion_cb(nullptr, nullptr);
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
        fCtrl         = static_cast<FuxiH16Controller *>(IOMalloc(sizeof(FuxiH16Controller)));
        if (!fCtrlLock || !fLock || !fPreMapped || !fInflightJobs || !fCtrl) {
            native_h16_stats[0] = -2;
            return false;
        }
        memset(fPreMapped, 0, kPreMapCap * sizeof(PreMappedSurface));
        memset(fInflightJobs, 0, kPendingBufCap * sizeof(InflightHwJob));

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
        ops.tele_hw_probed     = opsTeleHwProbed;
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
        ops.flash_available    = opsFlashAvail;
        ops.set_flash_mode     = opsSetFlashMode;
        ops.set_torch_cct      = opsSetTorchCct;
        ops.notify_strobe_prop = opsNotifyStrobeProp;
        ops.get_3a_telemetry   = opsGet3a;
        ops.get_focus_state    = opsGetFocus;
        ops.get_pdaf_telemetry = opsGetPdafActive;
        ops.now_abs_ns         = opsNowAbs;
        ops.now_cont_ns        = opsNowCont;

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

    void publishDiagProperties() {
        if (!fCtrl) return;
        static constexpr size_t kShortBuf = 140U;
        char buf[kShortBuf];
        char ops[4][kShortBuf];
        char cmd_errs[208];
        char sel_errs[160];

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
            IOLockUnlock(fCtrlLock);
        }
        setProperty("H16DiagSummary", buf);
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
        uint32_t prev_mask = 0U;
        int32_t rc = 0;
        bool went_off = false;
        {
            CtrlLockGuard cg(this);
            prev_mask = fCtrl->streaming_mask;
            rc = fuxi_h16_ctrl_power_off(fCtrl);
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
            went_off = (fCtrl->powered_on == 0U);
        }
        if (went_off && prev_mask != 0U) {
            flushChannelBuffers(0xFFFFFFFFU, kIOReturnAborted);
        }
        publishDiagProperties();
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleStartCamera(uint32_t ch_mask) {
        __atomic_add_fetch(&native_h16_stats[8], 1, __ATOMIC_RELAXED);
        int32_t rc = 0;
        {
            CtrlLockGuard cg(this);
            rc = fuxi_h16_ctrl_start_camera(fCtrl, ch_mask);
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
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

        uint16_t cisp_status = FUXI_H16_CISP_STATUS_OK;
        int32_t rc = 0;
        bool log_unhandled = false;
        bool pub_diag = false;
        uint8_t unhandled_ch = 0xFFU;
        {
            CtrlLockGuard cg(this);
            rc = fuxi_h16_ctrl_send_command(
                fCtrl, client_type, sync_epoch, buf, size, &cisp_status);
            native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
            const uint32_t fail_total = fCtrl->cmd_fail_count + fCtrl->ext_fail_count;
            if (fCtrl->opcode_hist_count != fLastDiagPubUnique ||
                (fail_total != fLastDiagPubFail && fail_total <= 32U) ||
                ((cmd_seq & 63) == 0)) {
                pub_diag = true;
            }
            if (fCtrl->last_cmd_unhandled != 0U) {
                unhandled_ch = fCtrl->last_cmd_ch;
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
        if (log_unhandled) {
            uint32_t uw[4] = { 0U, 0U, 0U, 0U };
            for (uint32_t i = 0U; i < 4U && (8U + (i + 1U) * 4U) <= size; ++i) {
                memcpy(&uw[i], buf + 8U + i * 4U, 4U);
            }
            IOLog("[fuxi-h16] unhandled op=%#x ch=%u sz=%u w=[%#x %#x %#x %#x]\n",
                  static_cast<unsigned>(opcode), static_cast<unsigned>(unhandled_ch),
                  size, uw[0], uw[1], uw[2], uw[3]);
        }

        /* Handle buffer return / stop flushes outside fCtrlLock. */
        if (opcode == FUXI_CISP_CMD_CH_BUFFER_RETURN) {
            flushChannelBuffers(w0 < FUXI_H16_MAX_CHANNELS ? w0 : 0xFFFFFFFFU, kIOReturnAborted);
        } else if (opcode == FUXI_CISP_CMD_CH_STOP) {
            const uint32_t mask = (w0 & 0x80000000U) ? ((w0 >> 16) & 0x3FU)
                                                     : ((w0 < FUXI_H16_MAX_CHANNELS) ? (1U << w0) : 0U);
            for (uint32_t ch = 0U; ch < FUXI_H16_MAX_CHANNELS; ++ch) {
                if ((mask & (1U << ch)) != 0U) {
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
     * Pairs adjacent pixel + 79-slot META/STILL_META items on the same channel, increments
     * in_flight_dma on the SMMU-pinned NC-OS pixel surface, and dispatches directly to
     * Titan 780 IFE/IPE/BPS hardware via qcom_camera_submit_zero_copy_job() /
     * qcom_camera_capture_still_zero_copy().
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

        IOReturn result = kIOReturnSuccess;
        uint32_t idx = 0U;
        while (idx < count) {
            const FuxiH16SendBufferItem *px_it   = nullptr;
            const FuxiH16SendBufferItem *meta_it = nullptr;

            const bool first_is_meta = isMetaPool(items[idx].pool_id);
            const uint32_t ch0       = FUXI_H16_POOL_CH(items[idx].pool_id);
            if (idx + 1U < count &&
                FUXI_H16_POOL_CH(items[idx + 1U].pool_id) == ch0 &&
                isMetaPool(items[idx + 1U].pool_id) != first_is_meta) {
                px_it   = first_is_meta ? &items[idx + 1U] : &items[idx];
                meta_it = first_is_meta ? &items[idx]      : &items[idx + 1U];
                idx += 2U;
            } else {
                if (first_is_meta) meta_it = &items[idx];
                else               px_it   = &items[idx];
                idx += 1U;
            }

            /* Standalone META/STILL_META without a paired pixel item in this batch */
            if (!px_it && meta_it) {
                __atomic_add_fetch(&fTotalBufsSent, 1U, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[6], 1, __ATOMIC_RELAXED);

                OSObject    *msurf = nullptr;
                IOMemoryMap *mmap  = nullptr;
                uint8_t     *mva   = nullptr;
                IOByteCount  mlen  = 0U;
                acquireMetaSurface(meta_it->surface_id, task, &msurf, &mmap, &mva, &mlen);

                const uint32_t mch = FUXI_H16_POOL_CH(meta_it->pool_id);
                const bool m_still = (FUXI_H16_POOL_TYPE(meta_it->pool_id) == FUXI_H16_POOL_TYPE_STILL_META);

                /* Try to attach to an existing in-flight pixel job on this channel that lacks META */
                bool attached = false;
                IOLockLock(fLock);
                for (uint32_t j = 0U; j < kPendingBufCap; ++j) {
                    if (fInflightJobs[j].valid && !fInflightJobs[j].has_meta &&
                        fInflightJobs[j].channel == mch && fInflightJobs[j].owner == client &&
                        fInflightJobs[j].is_still == m_still) {
                        fInflightJobs[j].has_meta        = true;
                        fInflightJobs[j].meta_surface_id = meta_it->surface_id;
                        fInflightJobs[j].meta_pool_id    = meta_it->pool_id;
                        fInflightJobs[j].meta_surface    = msurf;
                        fInflightJobs[j].meta_map        = mmap;
                        fInflightJobs[j].meta_va         = mva;
                        fInflightJobs[j].meta_len        = mlen;
                        fInflightJobs[j].meta_callback   = meta_it->callback;
                        fInflightJobs[j].meta_refcon     = meta_it->refcon;
                        fInflightJobs[j].meta_wake_port  = args->asyncWakePort;
                        H16AsyncHelper::setRef(fInflightJobs[j].meta_async_ref,
                                               args->asyncWakePort, meta_it->callback, meta_it->refcon);
                        attached = true;
                        break;
                    }
                }
                IOLockUnlock(fLock);

                if (!attached) {
                    const uint32_t seq = __atomic_add_fetch(&fCompletedSeq, 1U, __ATOMIC_RELAXED);
                    fillMetaSurface(mch, seq, m_still, 0U, 0U, msurf, mva, mlen);
                    if (mmap)  mmap->release();
                    if (msurf) msurf->release();
                    OSAsyncReference64 mref{};
                    H16AsyncHelper::setRef(mref, args->asyncWakePort, meta_it->callback, meta_it->refcon);
                    io_user_reference_t a[4] = { 0ULL, 0ULL, meta_it->surface_id, 0ULL };
                    (void)H16AsyncHelper::sendResult(mref, kIOReturnSuccess, a, 3U);
                    __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
                    __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
                }
                continue;
            }

            /* Pixel surface (+ optional paired META): ensure pinned in SMMU NC-OS (ZERO CPU map!) */
            const uint32_t ch    = FUXI_H16_POOL_CH(px_it->pool_id);
            const uint32_t ptype = FUXI_H16_POOL_TYPE(px_it->pool_id);

            uint32_t pm_idx = kPreMapCap;
            IOLockLock(fLock);
            PreMappedSurface *pm = findPreMappedLocked(px_it->surface_id, task, &pm_idx);
            IOLockUnlock(fLock);
            if (!pm) {
                const IOReturn pm_rc = preMapSurface(px_it->surface_id, task);
                if (pm_rc != kIOReturnSuccess) {
                    result = pm_rc;
                    break;
                }
            }

            OSObject    *msurf = nullptr;
            IOMemoryMap *mmap  = nullptr;
            uint8_t     *mva   = nullptr;
            IOByteCount  mlen  = 0U;
            if (meta_it) {
                acquireMetaSurface(meta_it->surface_id, task, &msurf, &mmap, &mva, &mlen);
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

            IOLockLock(fLock);
            pm = findPreMappedLocked(px_it->surface_id, task, &pm_idx);
            IOReturn reject_rc = kIOReturnNoResources;
            if (pm && !pm->is_meta_surface && pm->iova_base != 0ULL && !pm->pending_unmap) {
                if (!pm->hw_direct_ok) {
                    /* Reject non-NV12 (e.g. RAW10/BGRA) or misaligned/invalid surfaces rather than
                     * feeding bogus y_iova/uv_iova to IFE/IPE DMA. */
                    reject_rc = (pm->pixel_format != kFmt420f && pm->pixel_format != kFmt420v)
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
                    jb.px_surface_id = px_it->surface_id;
                    jb.px_pool_id    = px_it->pool_id;
                    jb.px_premap_idx = pm_idx;
                    jb.px_w          = static_cast<uint16_t>(pm->p0_w);
                    jb.px_h          = static_cast<uint16_t>(pm->p0_h);
                    jb.px_callback   = px_it->callback;
                    jb.px_refcon     = px_it->refcon;
                    jb.px_wake_port  = args->asyncWakePort;
                    H16AsyncHelper::setRef(jb.px_async_ref, args->asyncWakePort, px_it->callback, px_it->refcon);
                    if (meta_it) {
                        jb.has_meta        = true;
                        jb.meta_surface_id = meta_it->surface_id;
                        jb.meta_pool_id    = meta_it->pool_id;
                        jb.meta_surface    = msurf;
                        jb.meta_map        = mmap;
                        jb.meta_va         = mva;
                        jb.meta_len        = mlen;
                        jb.meta_callback   = meta_it->callback;
                        jb.meta_refcon     = meta_it->refcon;
                        jb.meta_wake_port  = args->asyncWakePort;
                        H16AsyncHelper::setRef(jb.meta_async_ref, args->asyncWakePort,
                                               meta_it->callback, meta_it->refcon);
                    }
                }
            }
            IOLockUnlock(fLock);

            if (job_slot < 0) {
                if (mmap)  mmap->release();
                if (msurf) msurf->release();
                result = reject_rc;
                break;
            }

            const uint32_t sent_n = meta_it ? 2U : 1U;
            __atomic_add_fetch(&fTotalBufsSent, sent_n, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[6], static_cast<int32_t>(sent_n), __ATOMIC_RELAXED);

            const uint32_t blog = __atomic_fetch_add(&fLogBufCount, 1U, __ATOMIC_RELAXED);
            if (blog < kMaxLogBufs) {
                IOLog("[fuxi-h16] zcSubmit#%u sid=%u pool=%#x st=%u iova=%#llx %ux%u fmt=%#x still=%d\n",
                      blog, px_it->surface_id, px_it->pool_id, stream_idx,
                      static_cast<unsigned long long>(tgt.y_iova), tgt.width, tgt.height,
                      px_fmt, wants_still);
            }

            (void)qcom_camera_set_color_space(stream_idx, 1, (px_fmt == kFmt420f) ? 1 : 0);

            int sub_rc = 0;
            if (wants_still) {
                uint32_t flash_fired = 0U, strobe_ma = 0U, strobe_cct = 0U;
                sub_rc = qcom_camera_capture_still_zero_copy(
                    stream_idx, &tgt, 120U, &flash_fired, &strobe_ma, &strobe_cct);
                if (sub_rc == 0) {
                    IOLockLock(fCtrlLock);
                    fuxi_h16_ctrl_record_still_result(fCtrl, ch, flash_fired, strobe_ma, strobe_cct);
                    IOLockUnlock(fCtrlLock);
                }
            } else {
                sub_rc = qcom_camera_submit_zero_copy_job(stream_idx, &tgt);
            }

            if (sub_rc != 0) {
                /* Roll back job & in_flight_dma cleanly via completion path with aborted status. */
                __atomic_store_n(&fLastZcRc, static_cast<int32_t>(sub_rc), __ATOMIC_RELAXED);
                onHwFrameComplete(stream_idx, &tgt, sub_rc);
                result = kIOReturnNoResources;
                break;
            }
            __atomic_store_n(&fLastZcRc, 0, __ATOMIC_RELAXED);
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
        case 8U: /* LoadSetfile(chan, userVA, size) */ {
            const uint32_t ch = static_cast<uint32_t>(args->scalarInput[0]);
            const uint32_t sz = static_cast<uint32_t>(args->scalarInput[2]);
            if (ch < FUXI_H16_MAX_CHANNELS) {
                IOLockLock(fProvider->fCtrlLock);
                ctrl->ch[ch].setfile_size = sz;
                IOLockUnlock(fProvider->fCtrlLock);
            }
            return recordAndReturn(selector, ch < FUXI_H16_MAX_CHANNELS ? static_cast<uint8_t>(ch) : 0xFFU, kIOReturnSuccess);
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
        case 11U: /* PowerOnCamera */
            return recordAndReturn(selector, 0xFFU, fProvider->handlePowerOn(&fSyncEpoch));
        case 12U: /* PowerOffCamera */
            return recordAndReturn(selector, 0xFFU, fProvider->handlePowerOff());
        case 13U: /* GetClockInfo -> 16B */ {
            IOLockLock(fProvider->fCtrlLock);
            const bool pwr = (ctrl->powered_on != 0U);
            IOLockUnlock(fProvider->fCtrlLock);
            if (!pwr) {
                __atomic_add_fetch(&fProvider->fSel13FailCount, 1U, __ATOMIC_RELAXED);
                return kIOReturnNoPower;
            }
            FuxiH16ClockInfo clk{};
            clk.mach_absolute = mach_absolute_time();
            const uint64_t cont = mach_continuous_time();
            clk.continuous_delta = (cont >= clk.mach_absolute) ? (cont - clk.mach_absolute) : 0ULL;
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
            if (!fuxi_h16_fill_channel_info_plat(ctrl->platform_id, ch, 1U, chip_id,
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
        case 54U: /* StartCamera(channelMask) - supports single & multi-bit masks! */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->handleStartCamera(static_cast<uint32_t>(args->scalarInput[0])));
        case 55U: /* StopCamera(channelMask) */
            return recordAndReturn(selector, 0xFFU,
                                   fProvider->handleStopCamera(static_cast<uint32_t>(args->scalarInput[0])));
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

#endif  // KERNEL || XNU_KERNEL_PRIVATE
