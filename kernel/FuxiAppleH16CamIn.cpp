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
 *   - Caches IOMemoryMap* at SEL 81 (released at SEL 82 / client close) so preview/video
 *     runs with zero per-frame kernel VM map / TLB shootdowns, supports up to 8192x6144
 *     linear 420f/420v/BGRA/RAW10 surfaces, and flushes exact written ranges + dsb sy
 *     for zero-copy Adreno 740 (NativeMetal) and DPU 9.0 coherency.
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

inline void flushRangeForGpuDpu(const void *va, uint64_t bytes)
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

struct PreMappedSurface {
    bool         in_use;
    uint32_t     surface_id;
    task_t       owner_task;
    OSObject    *surface; /* +1 retained */
    IOMemoryMap *map;     /* +1 retained cached kernel mapping (zero per-frame VM map!) */
    uint8_t     *va;
    IOByteCount  map_len;
};

struct QueuedBuffer {
    bool                     valid;
    AppleH16CamInUserClient *owner;
    task_t                   owner_task;
    uint32_t                 surface_id;
    uint32_t                 pool_id;
    uint32_t                 flags;
    uint32_t                 channel;
    OSObject                *surface;  /* +1 retained for duration of queue entry */
    IOMemoryMap             *map;      /* +1 retained when pre-mapped (nullptr => on-demand fallback) */
    uint8_t                 *va;
    IOByteCount              map_len;
    uint64_t                 callback;
    uint64_t                 refcon;
    mach_port_t              wake_port;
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

    /* Lock hierarchy: fCtrlLock (outer) -> fLock (inner leaf, queue/premap only). */
    IOLock            *fCtrlLock = nullptr;
    IOLock            *fLock = nullptr;
    OSObject          *fSurfaceRoot = nullptr;
    FuxiH16Controller *fCtrl = nullptr; /* Heap-allocated so sizeof(AppleH16CamIn) << 4 KiB */

    uint32_t           fTotalBufsSent = 0U;
    uint32_t           fTotalBufsReturned = 0U;
    uint32_t           fLogCmdCount = 0U;
    uint32_t           fLogSelCount = 0U;
    uint32_t           fLogBufCount = 0U;

    PreMappedSurface  *fPreMapped = nullptr;
    QueuedBuffer      *fQueue = nullptr;
    uint32_t           fQueueHead = 0U;
    uint32_t           fQueueTail = 0U;
    uint32_t           fQueueCount = 0U;

    bool               fPumpStop = false;
    bool               fPumpStarted = false;
    uint32_t           fPumpSeq[QCOM_CAM_ACTIVE_STREAMS]{};
    uint32_t           fPumpFrameCount = 0U;

    static void opsNotifyStrobeProp(void *ctx, int enabled) {
        if (auto *self = static_cast<AppleH16CamIn *>(ctx)) {
            self->setProperty("StrobeState", enabled ? kOSBooleanTrue : kOSBooleanFalse);
        }
    }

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

    PreMappedSurface *findPreMappedLocked(uint32_t surface_id, task_t task) {
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                return &fPreMapped[i];
            }
        }
        return nullptr;
    }

    /* SEL 81: Pre-map IOSurface + cache IOMemoryMap* once (ZERO per-frame VM map / TLB shootdown!). */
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

        IOMemoryMap *cached_map = nullptr;
        uint8_t     *cached_va  = nullptr;
        IOByteCount  cached_len = 0U;
        if (IOMemoryDescriptor *md = native_legacy_surface_descriptor(surf)) {
            const IOByteCount total_bytes = md->getLength();
            if (total_bytes > 0U && total_bytes <= kMaxSurfaceBytes) {
                cached_map = md->map(kIOMapAnywhere);
                if (cached_map) {
                    cached_va  = reinterpret_cast<uint8_t *>(cached_map->getVirtualAddress());
                    cached_len = cached_map->getLength();
                    if (!cached_va || cached_len == 0U) {
                        cached_map->release();
                        cached_map = nullptr;
                        cached_va  = nullptr;
                        cached_len = 0U;
                    }
                }
            }
        }

        IOLockLock(fLock);
        int free_slot = -1;
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                IOLockUnlock(fLock);
                if (cached_map) cached_map->release();
                surf->release();
                return kIOReturnSuccess;
            }
            if (!fPreMapped[i].in_use && free_slot < 0) {
                free_slot = static_cast<int>(i);
            }
        }
        if (free_slot < 0) {
            IOLockUnlock(fLock);
            if (cached_map) cached_map->release();
            surf->release();
            return kIOReturnNoResources;
        }
        fPreMapped[free_slot].in_use     = true;
        fPreMapped[free_slot].surface_id = surface_id;
        fPreMapped[free_slot].owner_task = task;
        fPreMapped[free_slot].surface    = surf;
        fPreMapped[free_slot].map        = cached_map;
        fPreMapped[free_slot].va         = cached_va;
        fPreMapped[free_slot].map_len    = cached_len;
        __atomic_add_fetch(&native_h16_stats[10], 1, __ATOMIC_RELAXED);
        IOLockUnlock(fLock);
        return kIOReturnSuccess;
    }

    /* SEL 82: Release cached IOMemoryMap* and OSObject*. */
    IOReturn releasePreMappedSurface(uint32_t surface_id, task_t task) {
        OSObject    *to_rel_surf = nullptr;
        IOMemoryMap *to_rel_map  = nullptr;
        IOLockLock(fLock);
        for (uint32_t i = 0U; i < kPreMapCap; ++i) {
            if (fPreMapped[i].in_use &&
                fPreMapped[i].surface_id == surface_id &&
                fPreMapped[i].owner_task == task) {
                to_rel_surf = fPreMapped[i].surface;
                to_rel_map  = fPreMapped[i].map;
                fPreMapped[i].in_use     = false;
                fPreMapped[i].surface_id = 0U;
                fPreMapped[i].owner_task = nullptr;
                fPreMapped[i].surface    = nullptr;
                fPreMapped[i].map        = nullptr;
                fPreMapped[i].va         = nullptr;
                fPreMapped[i].map_len    = 0U;
                break;
            }
        }
        IOLockUnlock(fLock);
        if (to_rel_map)  to_rel_map->release();
        if (to_rel_surf) to_rel_surf->release();
        return kIOReturnSuccess;
    }

    void cleanupClientResources(AppleH16CamInUserClient *client, task_t task) {
        for (;;) {
            OSObject    *surf_batch[16]{};
            IOMemoryMap *map_batch[16]{};
            uint32_t s_n = 0U;
            uint32_t m_n = 0U;

            IOLockLock(fLock);
            for (uint32_t i = 0U; i < kPreMapCap && s_n < 16U && m_n < 16U; ++i) {
                if (fPreMapped[i].in_use && fPreMapped[i].owner_task == task) {
                    if (fPreMapped[i].map)     map_batch[m_n++]  = fPreMapped[i].map;
                    if (fPreMapped[i].surface) surf_batch[s_n++] = fPreMapped[i].surface;
                    fPreMapped[i].in_use     = false;
                    fPreMapped[i].surface_id = 0U;
                    fPreMapped[i].owner_task = nullptr;
                    fPreMapped[i].surface    = nullptr;
                    fPreMapped[i].map        = nullptr;
                    fPreMapped[i].va         = nullptr;
                    fPreMapped[i].map_len    = 0U;
                }
            }
            for (uint32_t i = 0U; i < kPendingBufCap && s_n < 16U && m_n < 16U; ++i) {
                if (fQueue[i].valid && fQueue[i].owner == client) {
                    if (fQueue[i].map)     map_batch[m_n++]  = fQueue[i].map;
                    if (fQueue[i].surface) surf_batch[s_n++] = fQueue[i].surface;
                    fQueue[i].valid   = false;
                    fQueue[i].surface = nullptr;
                    fQueue[i].map     = nullptr;
                    fQueue[i].owner   = nullptr;
                }
            }
            IOLockUnlock(fLock);

            if (s_n == 0U && m_n == 0U) break;
            for (uint32_t i = 0U; i < m_n; ++i) map_batch[i]->release();
            for (uint32_t i = 0U; i < s_n; ++i) surf_batch[i]->release();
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
                    fQueue[i].valid   = false;
                    fQueue[i].surface = nullptr;
                    fQueue[i].map     = nullptr;
                    fQueue[i].owner   = nullptr;
                    found = true;
                    break;
                }
            }
            IOLockUnlock(fLock);

            if (!found) break;
            io_user_reference_t args[4] = { 0ULL, 0ULL, one.surface_id, 0ULL };
            (void)H16AsyncHelper::sendResult(one.async_ref, status, args, 3U);
            if (one.map)     one.map->release();
            if (one.surface) one.surface->release();
            __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
            __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
        }
    }

    /* Zero-copy in-place IOSurface renderer (up to 8192x6144 linear 420f/420v/BGRA/RAW10 + 79-slot META). */
    bool fillJobSurface(const QueuedBuffer &job, uint32_t stream_idx, uint32_t frame_seq,
                        uint32_t *last_seq_io, uint16_t paired_w, uint16_t paired_h) {
        if (!job.surface) return false;

        IOMemoryMap *on_demand_map = nullptr;
        uint8_t     *va            = job.va;
        IOByteCount  map_len       = job.map_len;

        /* Reuse cached SEL 81 kernel VA mapping directly; map on-demand only when uncached. */
        if (!va || map_len == 0U) {
            IOMemoryDescriptor *md = native_legacy_surface_descriptor(job.surface);
            if (!md) return false;
            const IOByteCount total_bytes = md->getLength();
            if (total_bytes == 0U || total_bytes > kMaxSurfaceBytes) return false;
            on_demand_map = md->map(kIOMapAnywhere);
            if (!on_demand_map) return false;
            va      = reinterpret_cast<uint8_t *>(on_demand_map->getVirtualAddress());
            map_len = on_demand_map->getLength();
            if (!va || map_len == 0U) {
                on_demand_map->release();
                return false;
            }
        }

        const uint32_t ptype  = FUXI_H16_POOL_TYPE(job.pool_id);
        const bool is_meta    = (ptype == FUXI_H16_POOL_TYPE_META ||
                                 ptype == FUXI_H16_POOL_TYPE_STILL_META);
        bool filled = false;

        if (is_meta) {
            const uint8_t is_still = (ptype == FUXI_H16_POOL_TYPE_STILL_META) ? 1U : 0U;
            IOLockLock(fCtrlLock);
            const size_t wrote = fuxi_h16_ctrl_fill_meta(
                fCtrl, job.channel, frame_seq, is_still, paired_w, paired_h, va, static_cast<size_t>(map_len));
            IOLockUnlock(fCtrlLock);
            if (wrote > 0U) {
                flushRangeForGpuDpu(va, static_cast<uint64_t>(wrote));
                filled = true;
            }
        } else {
            const uint32_t w      = static_cast<uint32_t>(native_legacy_surface_width(job.surface));
            const uint32_t h      = static_cast<uint32_t>(native_legacy_surface_height(job.surface));
            const uint32_t stride = static_cast<uint32_t>(native_legacy_surface_stride(job.surface));
            const uint32_t fmt    = native_legacy_surface_format(job.surface);
            const uint32_t planes = native_legacy_surface_planes(job.surface);

            int use_flash = 0;
            uint32_t warm_permille = 500U;
            IOLockLock(fCtrlLock);
            const int wants_still = fuxi_h16_ctrl_ch_wants_still(
                fCtrl, job.channel, ptype, &use_flash, &warm_permille);
            IOLockUnlock(fCtrlLock);

            uint32_t flash_fired = 0U, strobe_ma = 0U, strobe_cct = 0U;

            if (w >= 64U && h >= 64U && w <= kMaxSurfaceW && h <= kMaxSurfaceH) {
                if (fmt == kFmtBgra && planes <= 1U) {
                    const uint32_t bgra_stride = (stride != 0U) ? stride : (w * 4U);
                    const uint64_t bgra_bytes  = static_cast<uint64_t>(bgra_stride) * static_cast<uint64_t>(h);
                    if (bgra_stride >= w * 4U && bgra_bytes <= map_len) {
                        if (wants_still) {
                            filled = (qcom_camera_capture_still_bgra_strided(
                                          stream_idx, va, bgra_stride, w, h,
                                          use_flash, warm_permille, 120U,
                                          &flash_fired, &strobe_ma, &strobe_cct) >= 0);
                        } else {
                            filled = (qcom_camera_grab_bgra_strided(
                                          stream_idx, va, bgra_stride, w, h, last_seq_io, 40U) >= 0);
                        }
                        if (filled) {
                            flushRangeForGpuDpu(va, bgra_bytes);
                        }
                    }
                } else if (fmt == kFmt420f || fmt == kFmt420v || planes == 2U) {
                    uint64_t p0_off = 0ULL, p0_str = 0ULL, p0_w = 0ULL, p0_h = 0ULL, p0_sz = 0ULL;
                    uint64_t p1_off = 0ULL, p1_str = 0ULL, p1_h = 0ULL, p1_sz = 0ULL;

                    if (planes >= 2U) {
                        p0_off = fuxi_surface_plane_offset(job.surface, 0U);
                        p0_str = fuxi_surface_plane_stride(job.surface, 0U);
                        p0_w   = fuxi_surface_plane_width(job.surface, 0U);
                        p0_h   = fuxi_surface_plane_height(job.surface, 0U);
                        p0_sz  = fuxi_surface_plane_size(job.surface, 0U);
                        p1_off = fuxi_surface_plane_offset(job.surface, 1U);
                        p1_str = fuxi_surface_plane_stride(job.surface, 1U);
                        p1_h   = fuxi_surface_plane_height(job.surface, 1U);
                        p1_sz  = fuxi_surface_plane_size(job.surface, 1U);
                    }

                    const uint32_t dst_w = (p0_w >= 64ULL && p0_w <= kMaxSurfaceW) ? static_cast<uint32_t>(p0_w) : w;
                    const uint32_t dst_h = (p0_h >= 64ULL && p0_h <= kMaxSurfaceH) ? static_cast<uint32_t>(p0_h) : h;
                    const uint32_t fb_str    = (stride != 0U) ? stride : dst_w;
                    const uint32_t y_stride  = (p0_str >= dst_w && p0_str <= 0xFFFFFFFFULL)
                                                   ? static_cast<uint32_t>(p0_str) : fb_str;
                    const uint32_t uv_stride = (p1_str >= dst_w && p1_str <= 0xFFFFFFFFULL)
                                                   ? static_cast<uint32_t>(p1_str) : y_stride;
                    const uint64_t y_off     = (planes >= 2U && p0_str != 0ULL) ? p0_off : 0ULL;
                    const uint64_t uv_off    = (planes >= 2U && p1_off != 0ULL)
                                                   ? p1_off
                                                   : (y_off + static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(dst_h));
                    const uint64_t y_bytes   = static_cast<uint64_t>(y_stride) * static_cast<uint64_t>(dst_h);
                    const uint64_t uv_bytes  = static_cast<uint64_t>(uv_stride) * static_cast<uint64_t>(dst_h / 2U);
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
                        if (wants_still) {
                            filled = (qcom_camera_capture_still_nv12_strided(
                                          stream_idx,
                                          va + y_off, y_stride,
                                          va + uv_off, uv_stride,
                                          dst_w, dst_h,
                                          use_flash, warm_permille, 120U,
                                          &flash_fired, &strobe_ma, &strobe_cct) >= 0);
                        } else {
                            filled = (qcom_camera_grab_nv12_strided(
                                          stream_idx,
                                          va + y_off, y_stride,
                                          va + uv_off, uv_stride,
                                          dst_w, dst_h, last_seq_io, 40U) >= 0);
                        }
                        if (filled) {
                            /* Exact Y + UV plane cache flush + dsb sy for NativeMetal & DPU 9.0. */
                            flushRangeForGpuDpu(va + y_off, y_bytes);
                            flushRangeForGpuDpu(va + uv_off, uv_bytes);
                        }
                    }
                } else if (isRaw10Format(fmt)) {
                    const uint32_t min_raw_stride = ((w + 3U) / 4U) * 5U;
                    const uint32_t raw_stride = (stride != 0U) ? stride : min_raw_stride;
                    const uint64_t raw_bytes  = static_cast<uint64_t>(raw_stride) * static_cast<uint64_t>(h);
                    if (raw_stride >= min_raw_stride && raw_bytes <= map_len) {
                        filled = (qcom_camera_copy_raw10(
                                      stream_idx, va, raw_stride, h,
                                      static_cast<size_t>(map_len)) == 0);
                        if (filled) {
                            flushRangeForGpuDpu(va, raw_bytes);
                        }
                    }
                }
            }

            if (wants_still && filled) {
                IOLockLock(fCtrlLock);
                fuxi_h16_ctrl_record_still_result(fCtrl, job.channel, flash_fired, strobe_ma, strobe_cct);
                IOLockUnlock(fCtrlLock);
            }
        }

        if (on_demand_map) {
            on_demand_map->release();
        }
        return filled;
    }

    static bool isMetaPool(uint32_t pool_id) {
        const uint32_t pt = FUXI_H16_POOL_TYPE(pool_id);
        return (pt == FUXI_H16_POOL_TYPE_META || pt == FUXI_H16_POOL_TYPE_STILL_META);
    }

    void pumpLoop() {
        while (!__atomic_load_n(&fPumpStop, __ATOMIC_ACQUIRE)) {
            QueuedBuffer job0{};
            QueuedBuffer job1{};
            bool have_job0 = false;
            bool have_job1 = false;

            IOLockLock(fLock);
            while (fQueueCount > 0U) {
                QueuedBuffer &slot = fQueue[fQueueHead];
                fQueueHead = (fQueueHead + 1U) % kPendingBufCap;
                fQueueCount--;
                if (!slot.valid) continue;
                job0 = slot;
                slot.valid   = false;
                slot.surface = nullptr;
                slot.map     = nullptr;
                slot.owner   = nullptr;
                have_job0 = true;

                /* Pair pixel + META/STILL_META on same channel when adjacent in queue. */
                if (fQueueCount > 0U) {
                    QueuedBuffer &next = fQueue[fQueueHead];
                    if (next.valid && next.channel == job0.channel &&
                        next.owner == job0.owner &&
                        isMetaPool(next.pool_id) != isMetaPool(job0.pool_id)) {
                        job1 = next;
                        next.valid   = false;
                        next.surface = nullptr;
                        next.map     = nullptr;
                        next.owner   = nullptr;
                        fQueueHead = (fQueueHead + 1U) % kPendingBufCap;
                        fQueueCount--;
                        have_job1 = true;
                    }
                }
                break;
            }
            if (!have_job0) {
                assert_wait_timeout(static_cast<event_t>(&fQueueCount), THREAD_UNINT, 50U, 1000000U);
                IOLockUnlock(fLock);
                thread_block(THREAD_CONTINUE_NULL);
                continue;
            }
            IOLockUnlock(fLock);

            /* Resolve active backing stream (follows ch0 seamless 3.2x S5K3K1 Telephoto switch!). */
            IOLockLock(fCtrlLock);
            uint32_t stream_idx = fuxi_h16_ctrl_active_stream(fCtrl, job0.channel);
            IOLockUnlock(fCtrlLock);
            if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) {
                stream_idx = 0U;
            }

            const uint32_t seq = ++fPumpFrameCount;
            uint16_t px_w = 0U, px_h = 0U;
            if (!isMetaPool(job0.pool_id) && job0.surface) {
                px_w = static_cast<uint16_t>(native_legacy_surface_width(job0.surface));
                px_h = static_cast<uint16_t>(native_legacy_surface_height(job0.surface));
            } else if (have_job1 && !isMetaPool(job1.pool_id) && job1.surface) {
                px_w = static_cast<uint16_t>(native_legacy_surface_width(job1.surface));
                px_h = static_cast<uint16_t>(native_legacy_surface_height(job1.surface));
            }

            /* Always render pixel buffer BEFORE paired META so META carries fresh 3A/flash telemetry. */
            if (have_job1 && isMetaPool(job0.pool_id) && !isMetaPool(job1.pool_id)) {
                (void)fillJobSurface(job1, stream_idx, seq, &fPumpSeq[stream_idx], px_w, px_h);
                (void)fillJobSurface(job0, stream_idx, seq, &fPumpSeq[stream_idx], px_w, px_h);
            } else {
                (void)fillJobSurface(job0, stream_idx, seq, &fPumpSeq[stream_idx], px_w, px_h);
                if (have_job1) {
                    (void)fillJobSurface(job1, stream_idx, seq, &fPumpSeq[stream_idx], px_w, px_h);
                }
            }

            if (job0.map)     job0.map->release();
            if (job0.surface) job0.surface->release();
            if (have_job1) {
                if (job1.map)     job1.map->release();
                if (job1.surface) job1.surface->release();
            }

            if (have_job1 &&
                job0.wake_port == job1.wake_port &&
                job0.callback  == job1.callback &&
                job0.refcon    == job1.refcon) {
                /* Authentic V57AP batched completion: {0, 0, surfID0, surfID1}, count = 4 */
                io_user_reference_t async_args[4] = { 0ULL, 0ULL, job0.surface_id, job1.surface_id };
                (void)H16AsyncHelper::sendResult(job0.async_ref, kIOReturnSuccess, async_args, 4U);
                __atomic_add_fetch(&fTotalBufsReturned, 2U, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[7], 2, __ATOMIC_RELAXED);
            } else {
                io_user_reference_t async_args0[4] = { 0ULL, 0ULL, job0.surface_id, 0ULL };
                (void)H16AsyncHelper::sendResult(job0.async_ref, kIOReturnSuccess, async_args0, 3U);
                __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
                __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
                if (have_job1) {
                    io_user_reference_t async_args1[4] = { 0ULL, 0ULL, job1.surface_id, 0ULL };
                    (void)H16AsyncHelper::sendResult(job1.async_ref, kIOReturnSuccess, async_args1, 3U);
                    __atomic_add_fetch(&fTotalBufsReturned, 1U, __ATOMIC_RELAXED);
                    __atomic_add_fetch(&native_h16_stats[7], 1, __ATOMIC_RELAXED);
                }
            }
        }
    }

public:
    void free() override {
        if (fPreMapped) {
            for (uint32_t i = 0U; i < kPreMapCap; ++i) {
                if (fPreMapped[i].in_use) {
                    if (fPreMapped[i].map)     fPreMapped[i].map->release();
                    if (fPreMapped[i].surface) fPreMapped[i].surface->release();
                }
            }
            IOFree(fPreMapped, kPreMapCap * sizeof(PreMappedSurface));
            fPreMapped = nullptr;
        }
        if (fQueue) {
            for (uint32_t i = 0U; i < kPendingBufCap; ++i) {
                if (fQueue[i].valid) {
                    if (fQueue[i].map)     fQueue[i].map->release();
                    if (fQueue[i].surface) fQueue[i].surface->release();
                }
            }
            IOFree(fQueue, kPendingBufCap * sizeof(QueuedBuffer));
            fQueue = nullptr;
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
        fCtrlLock  = IOLockAlloc();
        fLock      = IOLockAlloc();
        fPreMapped = static_cast<PreMappedSurface *>(IOMalloc(kPreMapCap * sizeof(PreMappedSurface)));
        fQueue     = static_cast<QueuedBuffer *>(IOMalloc(kPendingBufCap * sizeof(QueuedBuffer)));
        fCtrl      = static_cast<FuxiH16Controller *>(IOMalloc(sizeof(FuxiH16Controller)));
        if (!fCtrlLock || !fLock || !fPreMapped || !fQueue || !fCtrl) {
            native_h16_stats[0] = -2;
            return false;
        }
        memset(fPreMapped, 0, kPreMapCap * sizeof(PreMappedSurface));
        memset(fQueue, 0, kPendingBufCap * sizeof(QueuedBuffer));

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

        thread_t th = nullptr;
        if (kernel_thread_start(pumpThreadEntry, this, &th) == KERN_SUCCESS) {
            fPumpStarted = true;
            thread_deallocate(th);
        }

        __atomic_store_n(&gH16Service, this, __ATOMIC_RELEASE);
        native_h16_stats[0] = 1;
        registerService();
        IOLog("[fuxi-h16] AppleH16CamIn registered plat=%#x ver=%#x rev=%#x ch=%u tele=%u frontAF=%u surfRoot=%d\n",
              fCtrl->platform_id, fCtrl->isp_version, fCtrl->isp_revision, fCtrl->num_channels,
              static_cast<unsigned>(fCtrl->tele_enabled), static_cast<unsigned>(fCtrl->front_af_dt),
              native_h16_stats[15]);
        return true;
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
        if (out_epoch) *out_epoch = epoch;
        return static_cast<IOReturn>(rc);
    }

    IOReturn handlePowerOff() {
        IOLockLock(fCtrlLock);
        const uint32_t prev_mask = fCtrl->streaming_mask;
        const int32_t rc = fuxi_h16_ctrl_power_off(fCtrl);
        native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        const bool went_off = (fCtrl->powered_on == 0U);
        IOLockUnlock(fCtrlLock);
        if (went_off && prev_mask != 0U) {
            flushChannelBuffers(0xFFFFFFFFU, kIOReturnAborted);
        }
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleStartCamera(uint32_t ch_mask) {
        __atomic_add_fetch(&native_h16_stats[8], 1, __ATOMIC_RELAXED);
        IOLockLock(fCtrlLock);
        const int32_t rc = fuxi_h16_ctrl_start_camera(fCtrl, ch_mask);
        native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        IOLockUnlock(fCtrlLock);
        if (rc == FUXI_H16_RC_SUCCESS) {
            IOLockLock(fLock);
            wakePumpLocked();
            IOLockUnlock(fLock);
        }
        return static_cast<IOReturn>(rc);
    }

    IOReturn handleStopCamera(uint32_t ch_mask) {
        __atomic_add_fetch(&native_h16_stats[9], 1, __ATOMIC_RELAXED);
        IOLockLock(fCtrlLock);
        const int32_t rc = fuxi_h16_ctrl_stop_camera(fCtrl, ch_mask);
        native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        IOLockUnlock(fCtrlLock);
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
            return kIOReturnBadArgument;
        }

        /* Fast power gate before even touching user memory if powered off. */
        IOLockLock(fCtrlLock);
        const bool pwr = (fCtrl->powered_on != 0U);
        const uint32_t cur_epoch = fCtrl->power_up_count;
        IOLockUnlock(fCtrlLock);
        if (!pwr || (client_type == 2U && sync_epoch != cur_epoch)) {
            IOLockLock(fCtrlLock);
            fuxi_h16_diag_record(&fCtrl->diag, 10U, 0xFFU, 0U, FUXI_H16_RC_NO_POWER);
            IOLockUnlock(fCtrlLock);
            return kIOReturnNoPower;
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
        IOLockLock(fCtrlLock);
        const int32_t rc = fuxi_h16_ctrl_send_command(
            fCtrl, client_type, sync_epoch, buf, size, &cisp_status);
        native_h16_stats[14] = static_cast<int32_t>(fCtrl->streaming_mask);
        IOLockUnlock(fCtrlLock);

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
        return static_cast<IOReturn>(rc);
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
            OSObject    *surf    = nullptr;
            IOMemoryMap *map     = nullptr;
            uint8_t     *va      = nullptr;
            IOByteCount  map_len = 0U;
            bool         is_pre  = false;

            /* Retain BOTH cached surface and cached IOMemoryMap* atomically under fLock! */
            IOLockLock(fLock);
            if (PreMappedSurface *pm = findPreMappedLocked(it.surface_id, task)) {
                is_pre = true;
                surf   = pm->surface;
                if (surf) surf->retain();
                map     = pm->map;
                if (map) map->retain();
                va      = pm->va;
                map_len = pm->map_len;
            }
            IOLockUnlock(fLock);

            if (!surf && fSurfaceRoot && it.surface_id != 0U) {
                surf = native_legacy_surface_lookup(fSurfaceRoot, it.surface_id, task);
            }

            const uint32_t blog = __atomic_fetch_add(&fLogBufCount, 1U, __ATOMIC_RELAXED);
            if (blog < kMaxLogBufs) {
                const uint32_t w   = surf ? static_cast<uint32_t>(native_legacy_surface_width(surf)) : 0U;
                const uint32_t h   = surf ? static_cast<uint32_t>(native_legacy_surface_height(surf)) : 0U;
                const uint32_t fmt = surf ? native_legacy_surface_format(surf) : 0U;
                const uint32_t pl  = surf ? native_legacy_surface_planes(surf) : 0U;
                IOLog("[fuxi-h16] sendBuf#%u sid=%u pool=%#x pre=%u mapped=%u %ux%u fmt=%#x pl=%u\n",
                      blog, it.surface_id, it.pool_id, is_pre ? 1U : 0U, map ? 1U : 0U, w, h, fmt, pl);
            }

            QueuedBuffer qb{};
            qb.valid      = true;
            qb.owner      = client;
            qb.owner_task = task;
            qb.surface_id = it.surface_id;
            qb.pool_id    = it.pool_id;
            qb.flags      = it.flags;
            qb.channel    = FUXI_H16_POOL_CH(it.pool_id);
            qb.surface    = surf;
            qb.map        = map;
            qb.va         = va;
            qb.map_len    = map_len;
            qb.callback   = it.callback;
            qb.refcon     = it.refcon;
            qb.wake_port  = args->asyncWakePort;
            H16AsyncHelper::setRef(qb.async_ref, args->asyncWakePort, it.callback, it.refcon);

            IOLockLock(fLock);
            if (fQueueCount >= kPendingBufCap) {
                IOLockUnlock(fLock);
                if (map)  map->release();
                if (surf) surf->release();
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
        IOLockLock(fCtrlLock);
        fCtrl->strobe_state = enabled ? 1U : 0U;
        IOLockUnlock(fCtrlLock);
        setProperty("StrobeState", enabled ? kOSBooleanTrue : kOSBooleanFalse);
        if (!enabled) {
            (void)qcom_camera_set_torch_cct(0U, 500U);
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

    IOReturn recordAndReturn(uint32_t selector, uint8_t ch, IOReturn rc) {
        if (selector != 10U && fProvider && fProvider->fCtrl) {
            IOLockLock(fProvider->fCtrlLock);
            fuxi_h16_diag_record(&fProvider->fCtrl->diag, static_cast<uint16_t>(selector),
                                 ch, 0U, static_cast<int32_t>(rc));
            IOLockUnlock(fProvider->fCtrlLock);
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
        case 6U: /* ISP_SendBuffers_gated (ASYNC) */
            return fProvider->handleSendBuffers(this, fTask, args);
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
        case 10U: /* ISP_SendCommand_gated(userVA, size, queue, timeoutSec) */
            return fProvider->handleSendCommand(
                fTask,
                fProcName,
                fClientType,
                fSyncEpoch,
                args->scalarInput[0],
                static_cast<uint32_t>(args->scalarInput[1]),
                static_cast<uint32_t>(args->scalarInput[2]),
                static_cast<uint32_t>(args->scalarInput[3]));
        case 11U: /* PowerOnCamera */
            return recordAndReturn(selector, 0xFFU, fProvider->handlePowerOn(&fSyncEpoch));
        case 12U: /* PowerOffCamera */
            return recordAndReturn(selector, 0xFFU, fProvider->handlePowerOff());
        case 13U: /* GetClockInfo -> 16B */ {
            IOLockLock(fProvider->fCtrlLock);
            const bool pwr = (ctrl->powered_on != 0U);
            IOLockUnlock(fProvider->fCtrlLock);
            if (!pwr) return kIOReturnNoPower;
            FuxiH16ClockInfo clk{};
            clk.mach_absolute = mach_absolute_time();
            const uint64_t cont = mach_continuous_time();
            clk.continuous_delta = (cont >= clk.mach_absolute) ? (cont - clk.mach_absolute) : 0ULL;
            return writeArgsStructOut(args, &clk, sizeof(clk));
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
