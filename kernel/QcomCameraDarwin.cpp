/*
 * QcomCameraDarwin.cpp - XNU/IOKit kernel bridge for Xiaomi 13 (fuxi) SM8550 cameras.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/clock.h>
#include <string.h>

#include "QcomCameraDarwin.h"

extern "C" {
bool sm8550_apps_smmu_lock(void) __attribute__((weak_import));
void sm8550_apps_smmu_unlock(void) __attribute__((weak_import));
int  armcpu_spi_attach(uint32_t spi, bool level, void (*handler)(void *), void *ctx,
                       uint32_t *out_intid, uint64_t *out_flags) __attribute__((weak_import));
/* Optional weak hooks into UniXNU/QcomPmicFlash (PM8550B dual-LED flash/torch driver) */
bool qcom_pmic_flash_available(void) __attribute__((weak_import));
int  qcom_pmic_flash_set_torch(uint32_t level_milli) __attribute__((weak_import));
int  qcom_pmic_flash_set_torch_ma(uint32_t ch0_ma, uint32_t ch1_ma) __attribute__((weak_import));
int  qcom_pmic_flash_strobe(uint32_t per_chan_ma, uint32_t duration_ms) __attribute__((weak_import));
int  qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms) __attribute__((weak_import));
int  qcom_pmic_flash_strobe_end(bool restore_torch) __attribute__((weak_import));
int  qcom_pmic_flash_off(void) __attribute__((weak_import));
volatile int32_t native_camera_stats[16];
}

namespace {

constexpr size_t   kSharedDmaBytes = (QCOM_CAM_MAX_RAW_BYTES + 16383u) & ~16383u; /* 16 KiB aligned */
constexpr uint64_t kDmaMask40      = 0x000000FFFFFFFF00ull; /* 40-bit PA, 256 B aligned */
constexpr uint32_t kDefaultTcsIdx  = 2u;
/* Official Xiaomi 13 camxoverridesettings.txt flash/torch currents:
 * overrideFlashTorchCurrent=90, overrideFlashPreviewLightCurrent=90, overrideFlashSnapshotLightCurrent=400 */
constexpr uint32_t kTorchMaPerChan     = 90u;
constexpr uint32_t kPreFlashMaPerChan  = 90u;
constexpr uint32_t kMainFlashMaPerChan = 400u;
constexpr uint32_t kMainFlashMs        = 200u;

struct MmioRegion {
    IOMemoryMap *map = nullptr;
    uintptr_t    va  = 0;
    size_t       sz  = 0;
};

struct DmaBuf {
    IOBufferMemoryDescriptor *desc  = nullptr;
    IOMemoryMap              *map   = nullptr;
    uint8_t                  *va    = nullptr;
    uint64_t                  pa    = 0;
    size_t                    bytes = 0;
};

struct CameraBridge {
    IOLock           *lock = nullptr;
    MmioRegion        reg[QCOM_CAM_REG_COUNT]{};
    MmioRegion        cmdDb{};
    DmaBuf            sharedDma[2]{};
    QcomCamPipeline   pipe{};
    uint32_t          irqIntid[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              irqAttached[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              initialized = false;
    QcomCamFlashMode  flashMode[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t frameSeq[QCOM_CAM_ACTIVE_STREAMS]{};
};

CameraBridge gCam;

#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
inline size_t dcacheLineSize()
{
    uint64_t ctr = 0u;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    return line ? line : 64u;
}
#endif

inline void dcacheCleanInv(const void *addr, size_t len)
{
    if (!addr || len == 0u) return;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    const size_t line = dcacheLineSize();
    uintptr_t p = reinterpret_cast<uintptr_t>(addr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + len;
    for (; p < end; p += line) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)addr;
    (void)len;
#endif
}

inline void dcacheInval(const void *addr, size_t len)
{
    if (!addr || len == 0u) return;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    const size_t line = dcacheLineSize();
    uintptr_t p = reinterpret_cast<uintptr_t>(addr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + len;
    for (; p < end; p += line) {
        __asm__ volatile("dc ivac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)addr;
    (void)len;
#endif
}

inline size_t frameInvalBytes(const QcomCamStreamState &s)
{
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id);
    if (m && m->raw_bytes > 0u && m->raw_bytes < s.dma_bytes) {
        return m->raw_bytes;
    }
    return s.dma_bytes;
}

uint32_t mmioRd32(void *ctx, uint32_t region, uint32_t off)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (!b || region >= QCOM_CAM_REG_COUNT || !b->reg[region].va) return 0u;
    if (off + 4u > b->reg[region].sz) return 0u;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
    const uint32_t v = *reinterpret_cast<volatile uint32_t *>(b->reg[region].va + off);
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb ld" ::: "memory");
#endif
    return v;
}

void mmioWr32(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (!b || region >= QCOM_CAM_REG_COUNT || !b->reg[region].va) return;
    if (off + 4u > b->reg[region].sz) return;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb st" ::: "memory");
#endif
    *reinterpret_cast<volatile uint32_t *>(b->reg[region].va + off) = val;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void opsUdelay(void *, uint32_t us) { IODelay(us); }
void opsMsleep(void *, uint32_t ms) { IOSleep(ms); }

int opsSmmuLock(void *)
{
    if (&sm8550_apps_smmu_lock && &sm8550_apps_smmu_unlock) {
        return sm8550_apps_smmu_lock() ? 1 : 0;
    }
    return 1;
}

void opsSmmuUnlock(void *)
{
    if (&sm8550_apps_smmu_unlock) sm8550_apps_smmu_unlock();
}

bool mapRegion(MmioRegion &r, uint64_t pa, size_t sz)
{
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, sz);
    if (!mem) return false;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIOMapAnywhere) |
                              static_cast<IOOptionBits>(kIOMapInhibitCache);
    r.map = mem->map(opts);
    mem->release();
    if (!r.map) return false;
    r.va = static_cast<uintptr_t>(r.map->getVirtualAddress());
    r.sz = sz;
    return r.va != 0u;
}

void unmapRegion(MmioRegion &r)
{
    if (r.map) {
        r.map->release();
        r.map = nullptr;
    }
    r.va = 0u;
    r.sz = 0u;
}

bool allocSharedDma(DmaBuf &d, size_t bytes)
{
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    d.desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, bytes, kDmaMask40);
    if (!d.desc) return false;
    if (d.desc->prepare() != kIOReturnSuccess) {
        d.desc->release();
        d.desc = nullptr;
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = d.desc->getPhysicalSegment(0u, &segLen, static_cast<IOOptionBits>(kIOMemoryMapperNone));
    if (!pa || (pa & 0xFFull) != 0ull || segLen < bytes || pa + bytes > VFE780_MAX_PA) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        return false;
    }
    const IOOptionBits mopts = static_cast<IOOptionBits>(kIOMapAnywhere);
    d.map = d.desc->createMappingInTask(kernel_task, 0u, mopts);
    if (!d.map) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        return false;
    }
    d.va = reinterpret_cast<uint8_t *>(d.map->getVirtualAddress());
    d.pa = static_cast<uint64_t>(pa);
    d.bytes = bytes;
    if (!d.va) {
        d.map->release();
        d.map = nullptr;
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        d.pa = 0ull;
        d.bytes = 0u;
        return false;
    }
    memset(d.va, 0, bytes);
    dcacheCleanInv(d.va, bytes);
    return true;
}

void freeSharedDma(DmaBuf &d)
{
    if (d.map) {
        d.map->release();
        d.map = nullptr;
    }
    if (d.desc) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
    }
    d.va = nullptr;
    d.pa = 0ull;
    d.bytes = 0u;
}

void syncStats()
{
    native_camera_stats[1]  = static_cast<int32_t>(gCam.pipe.bringup.rpmh_mask);
    native_camera_stats[2]  = static_cast<int32_t>(gCam.pipe.streams[0].probed);
    native_camera_stats[3]  = static_cast<int32_t>(gCam.pipe.streams[0].chip_id);
    native_camera_stats[4]  = static_cast<int32_t>(gCam.pipe.streams[0].probe_err);
    native_camera_stats[5]  = static_cast<int32_t>(gCam.pipe.streams[1].probed);
    native_camera_stats[6]  = static_cast<int32_t>(gCam.pipe.streams[1].chip_id);
    native_camera_stats[7]  = static_cast<int32_t>(gCam.pipe.streams[1].probe_err);
    native_camera_stats[8]  = static_cast<int32_t>(gCam.pipe.ultra_probed);
    native_camera_stats[9]  = static_cast<int32_t>(gCam.pipe.tele_probed);
    native_camera_stats[10] = static_cast<int32_t>(gCam.pipe.streams[0].hw_frames);
    native_camera_stats[11] = static_cast<int32_t>(gCam.pipe.streams[1].hw_frames);
    native_camera_stats[12] = static_cast<int32_t>(gCam.pipe.streams[0].isr_count);
    native_camera_stats[13] = static_cast<int32_t>(gCam.pipe.streams[1].isr_count);
    native_camera_stats[14] = static_cast<int32_t>(gCam.pipe.smmu_cb);
    native_camera_stats[15] = static_cast<int32_t>(gCam.pipe.cci0_ver);
}

void csidIrqDispatch(uint32_t idx)
{
    int frameReady = 0;
    if (qcom_cam_pipeline_isr(&gCam.pipe, idx, &frameReady) && frameReady) {
        __atomic_fetch_add(&gCam.frameSeq[idx], 1u, __ATOMIC_RELEASE);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.frameSeq[idx])));
    }
    syncStats();
}

void csidLite0Isr(void *) { csidIrqDispatch(0u); }
void csidLite1Isr(void *) { csidIrqDispatch(1u); }

bool mapAllHardware()
{
    struct RegEntry { uint32_t id; uint64_t pa; size_t sz; };
    static const RegEntry kRegs[] = {
        { QCOM_CAM_REG_APPS_RSC,     SM8550_CAM_PA_APPS_RSC,     SM8550_CAM_SZ_APPS_RSC },
        { QCOM_CAM_REG_GCC,          SM8550_CAM_PA_GCC,          SM8550_CAM_SZ_GCC },
        { QCOM_CAM_REG_TLMM,         SM8550_CAM_PA_TLMM,         SM8550_CAM_SZ_TLMM },
        { QCOM_CAM_REG_CAMCC,        SM8550_CAM_PA_CAMCC,        SM8550_CAM_SZ_CAMCC },
        { QCOM_CAM_REG_CCI0,         SM8550_CAM_PA_CCI0,         SM8550_CAM_SZ_CCI },
        { QCOM_CAM_REG_CCI1,         SM8550_CAM_PA_CCI1,         SM8550_CAM_SZ_CCI },
        { QCOM_CAM_REG_CSIPHY0,      SM8550_CAM_PA_CSIPHY0,      SM8550_CAM_SZ_CSIPHY },
        { QCOM_CAM_REG_CSIPHY1,      SM8550_CAM_PA_CSIPHY1,      SM8550_CAM_SZ_CSIPHY },
        { QCOM_CAM_REG_CSIPHY2,      SM8550_CAM_PA_CSIPHY2,      SM8550_CAM_SZ_CSIPHY },
        { QCOM_CAM_REG_CSIPHY4,      SM8550_CAM_PA_CSIPHY4,      SM8550_CAM_SZ_CSIPHY },
        { QCOM_CAM_REG_CSID_LITE0,   SM8550_CAM_PA_CSID_LITE0,   SM8550_CAM_SZ_CSID_LITE },
        { QCOM_CAM_REG_CSID_LITE1,   SM8550_CAM_PA_CSID_LITE1,   SM8550_CAM_SZ_CSID_LITE },
        { QCOM_CAM_REG_VFE_LITE0,    SM8550_CAM_PA_VFE_LITE0,    SM8550_CAM_SZ_VFE_LITE },
        { QCOM_CAM_REG_VFE_LITE1,    SM8550_CAM_PA_VFE_LITE1,    SM8550_CAM_SZ_VFE_LITE },
        { QCOM_CAM_REG_APPS_SMMU,    SM8550_CAM_PA_APPS_SMMU,    SM8550_CAM_SZ_APPS_SMMU },
        { QCOM_CAM_REG_CSID_WRAPPER, SM8550_CAM_PA_CSID_WRAPPER, SM8550_CAM_SZ_CSID_WRAPPER },
    };
    for (const auto &e : kRegs) {
        if (!mapRegion(gCam.reg[e.id], e.pa, e.sz)) return false;
    }
    return mapRegion(gCam.cmdDb, SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
}

void unmapAllHardware()
{
    for (uint32_t i = 0; i < QCOM_CAM_REG_COUNT; i++) unmapRegion(gCam.reg[i]);
    unmapRegion(gCam.cmdDb);
}

uint32_t waitForFrame(uint32_t idx, uint32_t prev, uint32_t timeout_ms)
{
    uint32_t cur = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    if (cur == prev && timeout_ms > 0u) {
        event_t ev = reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.frameSeq[idx]));
        (void)assert_wait_timeout(ev, THREAD_UNINT, timeout_ms, 1000000u);
        cur = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
        if (cur != prev) {
            (void)thread_wakeup_thread(ev, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
        cur = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    }
    return cur;
}

bool flashHookAvailable()
{
    return (&qcom_pmic_flash_available != nullptr) && qcom_pmic_flash_available();
}

void flashSetTorchOn(uint32_t ch_ma)
{
    if (!flashHookAvailable()) return;
    if (&qcom_pmic_flash_set_torch_ma != nullptr) {
        (void)qcom_pmic_flash_set_torch_ma(ch_ma, ch_ma);
    } else if (&qcom_pmic_flash_set_torch != nullptr) {
        (void)qcom_pmic_flash_set_torch(500u);
    }
}

void flashSetOff()
{
    if (!flashHookAvailable()) return;
    if (&qcom_pmic_flash_off != nullptr) {
        (void)qcom_pmic_flash_off();
    } else if (&qcom_pmic_flash_set_torch != nullptr) {
        (void)qcom_pmic_flash_set_torch(0u);
    }
}

uint32_t cctToWarmPermille(uint32_t cct_k)
{
    /* Blend dual warm/cool LED ratio smoothly from Chromatix scene CCT (2500K -> 800, 6500K -> 200) */
    if (cct_k == 0u) return 500u;
    if (cct_k <= 2500u) return 800u;
    if (cct_k >= 6500u) return 200u;
    return 800u - ((cct_k - 2500u) * 600u) / 4000u;
}

} // namespace

extern "C" int qcom_camera_probe(void)
{
    if (gCam.initialized) return 0;
    gCam.lock = IOLockAlloc();
    if (!gCam.lock) {
        native_camera_stats[0] = -1;
        return -1;
    }
    if (!mapAllHardware()) {
        unmapAllHardware();
        IOLockFree(gCam.lock);
        gCam.lock = nullptr;
        native_camera_stats[0] = -2;
        return -2;
    }

    uint8_t *dbCopy = static_cast<uint8_t *>(IOMallocData(SM8550_CAM_SZ_CMD_DB));
    if (!dbCopy) {
        unmapAllHardware();
        IOLockFree(gCam.lock);
        gCam.lock = nullptr;
        native_camera_stats[0] = -3;
        return -3;
    }
    for (uint32_t off = 0u; off < SM8550_CAM_SZ_CMD_DB; off += 4u) {
        const uint32_t w = *reinterpret_cast<volatile uint32_t *>(gCam.cmdDb.va + off);
        memcpy(dbCopy + off, &w, 4u);
    }

    const QcomCamOps ops = {
        &gCam,
        mmioRd32,
        mmioWr32,
        opsUdelay,
        opsMsleep,
        nullptr,
        nullptr,
        opsSmmuLock,
        opsSmmuUnlock,
    };
    qcom_cam_pipeline_init(&gCam.pipe, &ops);

    const int rc = qcom_cam_pipeline_bringup(&gCam.pipe, dbCopy, SM8550_CAM_SZ_CMD_DB, kDefaultTcsIdx);
    IOFreeData(dbCopy, SM8550_CAM_SZ_CMD_DB);
    if (rc != 0) {
        native_camera_stats[0] = -10 + rc;
        syncStats();
        unmapAllHardware();
        IOLockFree(gCam.lock);
        gCam.lock = nullptr;
        return rc;
    }
    native_camera_stats[0] = 1;

    (void)allocSharedDma(gCam.sharedDma[0], kSharedDmaBytes);
    (void)allocSharedDma(gCam.sharedDma[1], kSharedDmaBytes);

    if (&armcpu_spi_attach) {
        uint64_t flags = 0u;
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID_LITE0, true, csidLite0Isr, nullptr,
                              &gCam.irqIntid[0], &flags) == 0) {
            gCam.irqAttached[0] = true;
        }
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID_LITE1, true, csidLite1Isr, nullptr,
                              &gCam.irqIntid[1], &flags) == 0) {
            gCam.irqAttached[1] = true;
        }
    }

    qcom_cam_pipeline_idle(&gCam.pipe);
    gCam.initialized = true;
    native_camera_stats[0] = 2;
    syncStats();
    return 0;
}

extern "C" void qcom_camera_shutdown(void)
{
    if (!gCam.initialized && !gCam.lock) return;
    if (gCam.lock) IOLockLock(gCam.lock);
    flashSetOff();
    qcom_cam_pipeline_idle(&gCam.pipe);
    freeSharedDma(gCam.sharedDma[0]);
    freeSharedDma(gCam.sharedDma[1]);
    unmapAllHardware();
    gCam.initialized = false;
    IOLock *lk = gCam.lock;
    gCam.lock = nullptr;
    if (lk) {
        IOLockUnlock(lk);
        IOLockFree(lk);
    }
    native_camera_stats[0] = 0;
}

extern "C" int qcom_camera_select_rear(QcomCamSensorId sensor_id)
{
    if (!gCam.initialized) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_select_rear(&gCam.pipe, sensor_id);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" QcomCamSensorId qcom_camera_get_rear_sensor(void)
{
    if (!gCam.initialized) return QCOM_CAM_REAR_MAIN;
    return __atomic_load_n(&gCam.pipe.streams[0].sensor_id, __ATOMIC_ACQUIRE);
}

extern "C" int qcom_camera_set_mode(uint32_t idx, QcomCamModeId mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_mode(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" QcomCamModeId qcom_camera_get_mode(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return QCOM_CAM_MODE_VIDEO_16_9_30;
    return __atomic_load_n(&gCam.pipe.streams[idx].mode_id, __ATOMIC_ACQUIRE);
}

extern "C" int qcom_camera_start(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    if (!gCam.sharedDma[0].va || !gCam.sharedDma[1].va) {
        if (!allocSharedDma(gCam.sharedDma[0], kSharedDmaBytes) ||
            !allocSharedDma(gCam.sharedDma[1], kSharedDmaBytes)) {
            IOLockUnlock(gCam.lock);
            return -2;
        }
    }
    const int arc = qcom_cam_pipeline_attach_dma(
        &gCam.pipe, idx,
        gCam.sharedDma[0].va, gCam.sharedDma[0].pa,
        gCam.sharedDma[1].va, gCam.sharedDma[1].pa,
        static_cast<uint32_t>(kSharedDmaBytes), 1);
    if (arc != 0) {
        IOLockUnlock(gCam.lock);
        return arc;
    }
    memset(gCam.sharedDma[0].va, 0, kSharedDmaBytes);
    memset(gCam.sharedDma[1].va, 0, kSharedDmaBytes);
    dcacheCleanInv(gCam.sharedDma[0].va, kSharedDmaBytes);
    dcacheCleanInv(gCam.sharedDma[1].va, kSharedDmaBytes);
    const int rc = qcom_cam_pipeline_start(&gCam.pipe, idx);
    if (rc == 0 && idx == 0u && gCam.flashMode[0] == QCOM_CAM_FLASH_TORCH) {
        flashSetTorchOn(kTorchMaPerChan);
    }
    syncStats();
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" void qcom_camera_stop(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    IOLockLock(gCam.lock);
    if (idx == 0u && gCam.flashMode[0] == QCOM_CAM_FLASH_TORCH) {
        flashSetOff();
    }
    qcom_cam_pipeline_stop(&gCam.pipe, idx);
    syncStats();
    IOLockUnlock(gCam.lock);
}

extern "C" void qcom_camera_idle(void)
{
    if (!gCam.initialized) return;
    IOLockLock(gCam.lock);
    flashSetOff();
    qcom_cam_pipeline_idle(&gCam.pipe);
    syncStats();
    IOLockUnlock(gCam.lock);
}

extern "C" int qcom_camera_copy_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !nv12_dst) return -1;
    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    const int rc = qcom_cam_pipeline_copy_nv12(&gCam.pipe, idx, nv12_dst, dst_w, dst_h);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_copy_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst) return -1;
    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    const int rc = qcom_cam_pipeline_copy_yuy2(&gCam.pipe, idx, yuy2_dst, dst_w, dst_h);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_copy_bgra(uint32_t idx, uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !bgra_dst) return -1;
    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    const int rc = qcom_cam_pipeline_copy_bgra(&gCam.pipe, idx, bgra_dst, dst_w, dst_h);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_copy_raw10(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                                      uint32_t dst_h, size_t dst_bytes)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    const int rc = qcom_cam_pipeline_copy_raw10(&gCam.pipe, idx, dst, dst_stride, dst_h, dst_bytes);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_grab_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                     uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst) return -1;
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                  : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    QcomCamIspMetrics met{};
    const int rc = qcom_cam_pipeline_copy_yuy2_metrics(&gCam.pipe, idx, yuy2_dst, dst_w, dst_h, &met);
    if (rc == 0 && fresh) {
        if (s.ae.auto_enabled) {
            (void)qcom_cam_pipeline_step_ae(&gCam.pipe, idx, met.avg_luma10);
        }
        if (s.af.auto_enabled) {
            (void)qcom_cam_pipeline_step_af(&gCam.pipe, idx);
        }
    }
    IOLockUnlock(gCam.lock);

    if (rc != 0) return rc;
    if (last_seq) *last_seq = cur;
    return fresh ? 1 : 0;
}

extern "C" int qcom_camera_grab_nv12_strided(uint32_t idx, uint8_t *y_dst, uint32_t y_stride,
                                             uint8_t *uv_dst, uint32_t uv_stride,
                                             uint32_t dst_w, uint32_t dst_h,
                                             uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !y_dst || !uv_dst) return -1;
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                  : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    QcomCamIspMetrics met{};
    const int rc = qcom_cam_pipeline_copy_nv12_strided_metrics(
        &gCam.pipe, idx, y_dst, y_stride, uv_dst, uv_stride, dst_w, dst_h, &met);
    if (rc == 0 && fresh) {
        if (s.ae.auto_enabled) {
            (void)qcom_cam_pipeline_step_ae(&gCam.pipe, idx, met.avg_luma10);
        }
        if (s.af.auto_enabled) {
            (void)qcom_cam_pipeline_step_af(&gCam.pipe, idx);
        }
    }
    IOLockUnlock(gCam.lock);

    if (rc != 0) return rc;
    if (last_seq) *last_seq = cur;
    return fresh ? 1 : 0;
}

extern "C" int qcom_camera_grab_bgra_strided(uint32_t idx, uint8_t *bgra_dst, uint32_t bgra_stride,
                                             uint32_t dst_w, uint32_t dst_h,
                                             uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !bgra_dst) return -1;
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                  : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (s.hw_frames == 0u || !s.dma_va[s.ready_buf & 1u]) {
        IOLockUnlock(gCam.lock);
        return -2;
    }
    dcacheInval(s.dma_va[s.ready_buf & 1u], frameInvalBytes(s));
    QcomCamIspMetrics met{};
    const int rc = qcom_cam_pipeline_copy_bgra_strided_metrics(
        &gCam.pipe, idx, bgra_dst, bgra_stride, dst_w, dst_h, &met);
    if (rc == 0 && fresh) {
        if (s.ae.auto_enabled) {
            (void)qcom_cam_pipeline_step_ae(&gCam.pipe, idx, met.avg_luma10);
        }
        if (s.af.auto_enabled) {
            (void)qcom_cam_pipeline_step_af(&gCam.pipe, idx);
        }
    }
    IOLockUnlock(gCam.lock);

    if (rc != 0) return rc;
    if (last_seq) *last_seq = cur;
    return fresh ? 1 : 0;
}

extern "C" int qcom_camera_grab_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                     uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!nv12_dst || dst_w < 2u || dst_h < 2u || (dst_w & 1u) || (dst_h & 1u)) return -1;
    return qcom_camera_grab_nv12_strided(
        idx, nv12_dst, dst_w, nv12_dst + static_cast<size_t>(dst_w) * static_cast<size_t>(dst_h),
        dst_w, dst_w, dst_h, last_seq, timeout_ms);
}

extern "C" int qcom_camera_set_exposure(uint32_t idx, uint32_t lines)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint32_t err = qcom_cam_sensor_set_exposure(&gCam.pipe.ops, s.sensor_id, lines);
    if (err == 0u) s.ae.cur_lines = lines;
    IOLockUnlock(gCam.lock);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_gain(uint32_t idx, uint16_t gain_reg)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint32_t err = qcom_cam_sensor_set_gain(&gCam.pipe.ops, s.sensor_id, gain_reg);
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, gain_reg);
    IOLockUnlock(gCam.lock);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_gain_q8(uint32_t idx, uint32_t gain_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint16_t reg = qcom_cam_sensor_gain_q8_to_reg(s.sensor_id, gain_q8);
    const uint32_t err = qcom_cam_sensor_set_gain(&gCam.pipe.ops, s.sensor_id, reg);
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, reg);
    IOLockUnlock(gCam.lock);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_ae_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_ae_auto(&gCam.pipe, idx, auto_enable);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_set_antibanding(uint32_t idx, QcomCamAntibandingMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_antibanding(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_set_wb_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) cfg->wb_auto = auto_enable ? 1u : 0u;
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_set_wb_temp(uint32_t idx, uint32_t temp_k)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    if (temp_k < 1900u) temp_k = 1900u;
    if (temp_k > 8500u) temp_k = 8500u;
    IOLockLock(gCam.lock);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) {
        cfg->wb_auto   = 0u;
        cfg->wb_temp_k = temp_k;
    }
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_set_brightness(uint32_t idx, int32_t offset)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    if (offset < -64) offset = -64;
    if (offset >  64) offset =  64;
    IOLockLock(gCam.lock);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) cfg->brightness_offset = offset;
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_set_color_space(uint32_t idx, int use_bt709, int full_range)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) {
        cfg->use_bt709  = use_bt709  ? 1u : 0u;
        cfg->full_range = full_range ? 1u : 0u;
    }
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_set_focus_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_focus_auto(&gCam.pipe, idx, auto_enable);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_set_focus_dac(uint32_t idx, uint16_t dac)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_focus_dac(&gCam.pipe, idx, dac);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" uint16_t qcom_camera_get_focus_dac(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0u;
    return __atomic_load_n(&gCam.pipe.streams[idx].af.cur_dac, __ATOMIC_ACQUIRE);
}

extern "C" int qcom_camera_trigger_af(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_trigger_af(&gCam.pipe, idx);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_set_ois_mode(uint32_t idx, QcomCamOisMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_set_ois_gyro_role(uint32_t idx, int is_master)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_set_ois_gyro_role(&gCam.pipe, idx, is_master);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_get_ois_info(QcomCamSensorId id, QcomCamOisInfo *out)
{
    if (!gCam.initialized || !out || static_cast<unsigned>(id) >= static_cast<unsigned>(QCOM_CAM_SENSOR_COUNT)) {
        return -1;
    }
    IOLockLock(gCam.lock);
    *out = gCam.pipe.ois[id];
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_read_ois_hall(uint32_t idx, uint64_t qtime_ns, QcomCamOisHallBatch *out_samples)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_samples) return -1;
    IOLockLock(gCam.lock);
    const int rc = qcom_cam_pipeline_read_ois_hall(&gCam.pipe, idx, qtime_ns, out_samples);
    IOLockUnlock(gCam.lock);
    return rc;
}

extern "C" int qcom_camera_get_eeprom(QcomCamSensorId id, QcomCamEepromCal *out)
{
    if (!gCam.initialized || !out || static_cast<unsigned>(id) >= static_cast<unsigned>(QCOM_CAM_SENSOR_COUNT)) {
        return -1;
    }
    IOLockLock(gCam.lock);
    *out = gCam.pipe.eeprom[id];
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_flash_available(void)
{
    return flashHookAvailable() ? 1 : 0;
}

extern "C" int qcom_camera_set_flash_mode(uint32_t idx, QcomCamFlashMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    gCam.flashMode[idx] = mode;
    if (idx == 0u) {
        if (mode == QCOM_CAM_FLASH_TORCH) {
            flashSetTorchOn(kTorchMaPerChan);
        } else {
            flashSetOff();
        }
    }
    IOLockUnlock(gCam.lock);
    return 0;
}

extern "C" int qcom_camera_capture_still_yuy2(uint32_t idx, uint8_t *yuy2_dst,
                                              uint32_t dst_w, uint32_t dst_h,
                                              int use_flash, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst) return -1;
    IOLockLock(gCam.lock);
    const QcomCamFlashMode fm = gCam.flashMode[0];
    const uint32_t sceneCct   = gCam.pipe.streams[0].last_metrics.est_cct_k;
    const uint32_t sceneLuma  = gCam.pipe.streams[0].last_metrics.avg_luma10;
    const bool afActive       = (gCam.pipe.streams[0].af.auto_enabled != 0u);
    IOLockUnlock(gCam.lock);

    const bool autoWantsFlash = (fm == QCOM_CAM_FLASH_AUTO) && (sceneLuma > 0u && sceneLuma < 80u);
    const bool doFlash = (idx == 0u) && flashHookAvailable() &&
                         (use_flash != 0 || fm == QCOM_CAM_FLASH_ON || autoWantsFlash);

    /* Step 1: Pre-flash AF-assist torch (90 mA/ch per camxoverridesettings.txt) */
    if (doFlash) {
        flashSetTorchOn(kPreFlashMaPerChan);
        IOSleep(40u);
        if (afActive) {
            IOLockLock(gCam.lock);
            (void)qcom_cam_pipeline_step_af(&gCam.pipe, 0u);
            IOLockUnlock(gCam.lock);
        }
        flashSetOff();
    }

    /* Step 2: Synchronized CCT-blended main flash strobe (400 mA/ch, 200 ms) */
    const uint32_t prev = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    if (doFlash) {
        if (&qcom_pmic_flash_strobe_cct != nullptr) {
            (void)qcom_pmic_flash_strobe_cct(kMainFlashMaPerChan * 2u,
                                             cctToWarmPermille(sceneCct), kMainFlashMs);
        } else if (&qcom_pmic_flash_strobe != nullptr) {
            (void)qcom_pmic_flash_strobe(kMainFlashMaPerChan, kMainFlashMs);
        }
    }
    (void)waitForFrame(idx, prev, timeout_ms);
    const int rc = qcom_camera_copy_yuy2(idx, yuy2_dst, dst_w, dst_h);

    /* Step 3: End strobe cleanly and optionally restore video torch */
    if (doFlash) {
        const bool restoreTorch = (fm == QCOM_CAM_FLASH_TORCH);
        if (&qcom_pmic_flash_strobe_end != nullptr) {
            (void)qcom_pmic_flash_strobe_end(restoreTorch);
        } else if (restoreTorch) {
            flashSetTorchOn(kTorchMaPerChan);
        } else {
            flashSetOff();
        }
    }
    return rc;
}

extern "C" void qcom_camera_get_info(QcomCameraInfo *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->powered_up      = gCam.pipe.powered_up;
    out->sensors_awake   = gCam.pipe.sensors_awake;
    out->smmu_cb         = gCam.pipe.smmu_cb;
    out->cci0_ver        = gCam.pipe.cci0_ver;
    out->cci1_ver        = gCam.pipe.cci1_ver;
    out->rear_probed     = gCam.pipe.streams[0].probed;
    out->rear_chip_id    = gCam.pipe.streams[0].chip_id;
    out->rear_probe_err  = gCam.pipe.streams[0].probe_err;
    out->front_probed    = gCam.pipe.streams[1].probed;
    out->front_chip_id   = gCam.pipe.streams[1].chip_id;
    out->front_probe_err = gCam.pipe.streams[1].probe_err;
    out->ultra_probed    = gCam.pipe.ultra_probed;
    out->ultra_chip_id   = gCam.pipe.ultra_chip_id;
    out->tele_probed     = gCam.pipe.tele_probed;
    out->tele_chip_id    = gCam.pipe.tele_chip_id;
    out->rear_frames     = gCam.pipe.streams[0].hw_frames;
    out->front_frames    = gCam.pipe.streams[1].hw_frames;
    out->rear_isr_count  = gCam.pipe.streams[0].isr_count;
    out->front_isr_count = gCam.pipe.streams[1].isr_count;
    out->rear_streaming  = static_cast<uint32_t>(gCam.pipe.streams[0].streaming);
    out->front_streaming = static_cast<uint32_t>(gCam.pipe.streams[1].streaming);
    out->bringup_error   = gCam.pipe.bringup.error;
}

extern "C" int qcom_camera_get_stream_telemetry(uint32_t idx, QcomCameraStreamTelemetry *out)
{
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.lock);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id);
    out->sensor_id      = static_cast<uint32_t>(s.sensor_id);
    out->mode_id        = static_cast<uint32_t>(s.mode_id);
    out->streaming      = static_cast<uint32_t>(__atomic_load_n(&s.streaming, __ATOMIC_ACQUIRE));
    out->hw_frames      = s.hw_frames;
    out->raw_width      = m ? m->raw_width : 0u;
    out->raw_height     = m ? m->raw_height : 0u;
    out->max_fps        = m ? m->max_fps : 0u;
    out->exposure_lines = s.ae.cur_lines;
    out->gain_q8        = s.ae.cur_gain_q8;
    out->ae_settled     = s.ae.settled;
    out->focus_dac      = s.af.cur_dac;
    out->af_phase       = static_cast<uint32_t>(s.af.phase);
    out->est_cct_k      = s.last_metrics.est_cct_k;
    out->avg_luma10     = s.last_metrics.avg_luma10;
    out->gain_r_q8      = s.last_metrics.gain_r_q8;
    out->gain_g_q8      = s.last_metrics.gain_g_q8;
    out->gain_b_q8      = s.last_metrics.gain_b_q8;
    IOLockUnlock(gCam.lock);
    return 0;
}
