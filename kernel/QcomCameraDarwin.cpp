/*
 * QcomCameraDarwin.cpp - XNU/IOKit kernel bridge for Xiaomi 13 (fuxi) SM8550 4-camera stack.
 *
 * Lock hierarchy (strictly outer -> inner, zero locks in ISR):
 *   Level 1: gCam.streamLock[0..3]  (per-stream lifecycle, DMA pool, AF/AE/ISP)
 *   Level 2: gCam.hwLock            (CAM_CC, TLMM, CSID_WRAPPER, RPMh, refcounts)
 *   Level 3: gCam.cciLock[0..1]     (independent CCI0 & CCI1 controller locks)
 *   Level 4: sm8550_apps_smmu_lock  (APPS SMMU & RPMh TCS leaf lock)
 *   Level 5: Lock-free atomic 3-slot RAW/PD mailbox in CSID0/LITE1/LITE0/CSID1 ISRs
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
int  qcom_pmic_flash_set_torch_cct(uint32_t level_milli, uint32_t warm_permille) __attribute__((weak_import));
int  qcom_pmic_flash_set_torch_ma(uint32_t ch0_ma, uint32_t ch1_ma) __attribute__((weak_import));
int  qcom_pmic_flash_strobe(uint32_t per_chan_ma, uint32_t duration_ms) __attribute__((weak_import));
int  qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms) __attribute__((weak_import));
int  qcom_pmic_flash_strobe_end(bool restore_torch) __attribute__((weak_import));
int  qcom_pmic_flash_off(void) __attribute__((weak_import));
volatile int32_t native_camera_stats[16];
}

namespace {

constexpr size_t   kMaxTotalCamDmaBytes = 192u * 1024u * 1024u; /* 192 MiB bounded cap (8/12 GB SKU safe) */
constexpr uint64_t kDmaMask40           = 0x000000FFFFFFFF00ull; /* 40-bit PA, 256 B aligned */
constexpr uint32_t kDefaultTcsIdx       = 2u;
/* Official Xiaomi 13 camxoverridesettings.txt flash/torch currents:
 * overrideFlashTorchCurrent=90, overrideFlashPreviewLightCurrent=90, overrideFlashSnapshotLightCurrent=400 */
constexpr uint32_t kTorchMaPerChan     = 90u;
constexpr uint32_t kPreFlashMaPerChan  = 90u;
constexpr uint32_t kMainFlashMaPerChan = 400u;
constexpr uint32_t kMainFlashMs        = 200u;
constexpr uint32_t kMinParallelRows    = 128u; /* Use 4 Gold-core workers for >= 128-row frames */

struct IspWorkerPool {
    volatile int32_t  started       = 0;
    volatile int32_t  stopRequested = 0;
    volatile int32_t  aliveCount    = 0;
    volatile int32_t  busy          = 0;
    volatile uint32_t jobGen        = 0u;
    volatile uint32_t activeBands   = 0u;
    volatile int32_t  remaining     = 0;
    uint32_t          workerIds[QCOM_CAM_ISP_WORKERS]{};
    QcomCamIspJob     job{};
};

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

struct StreamDmaPool {
    DmaBuf   raw[QCOM_CAM_RAW_RING_SLOTS]{};
    DmaBuf   pd[QCOM_CAM_PD_RING_SLOTS]{};
    uint32_t raw_slots = 0u;
    uint32_t pd_slots  = 0u;
    size_t   raw_bytes = 0u;
    size_t   pd_bytes  = 0u;
};

struct CameraBridge {
    IOLock           *streamLock[QCOM_CAM_ACTIVE_STREAMS]{};
    IOLock           *hwLock = nullptr;
    IOLock           *cciLock[2]{};
    MmioRegion        reg[QCOM_CAM_REG_COUNT]{};
    MmioRegion        cmdDb{};
    StreamDmaPool     streamDma[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile size_t   totalDmaBytes = 0u;
    QcomCamPipeline   pipe{};
    uint32_t          irqIntid[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              irqAttached[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              initialized = false;
    QcomCamFlashMode  flashMode[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t frameSeq[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t pdSeq[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile int32_t  inflightIsp[QCOM_CAM_ACTIVE_STREAMS]{};
    IspWorkerPool     ispPool{};
};

CameraBridge gCam;

inline size_t align16k(size_t n)
{
    return (n + 16383u) & ~static_cast<size_t>(16383u);
}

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

void opsCciLock(void *ctx, uint32_t cci_idx)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && cci_idx < 2u && b->cciLock[cci_idx]) {
        IOLockLock(b->cciLock[cci_idx]);
    }
}

void opsCciUnlock(void *ctx, uint32_t cci_idx)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && cci_idx < 2u && b->cciLock[cci_idx]) {
        IOLockUnlock(b->cciLock[cci_idx]);
    }
}

void opsHwLock(void *ctx)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && b->hwLock) {
        IOLockLock(b->hwLock);
    }
}

void opsHwUnlock(void *ctx)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && b->hwLock) {
        IOLockUnlock(b->hwLock);
    }
}

bool allocAllLocks()
{
    gCam.hwLock     = IOLockAlloc();
    gCam.cciLock[0] = IOLockAlloc();
    gCam.cciLock[1] = IOLockAlloc();
    bool ok = (gCam.hwLock != nullptr && gCam.cciLock[0] != nullptr && gCam.cciLock[1] != nullptr);
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        gCam.streamLock[i] = IOLockAlloc();
        if (!gCam.streamLock[i]) ok = false;
    }
    return ok;
}

void freeAllLocks()
{
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (gCam.streamLock[i]) {
            IOLockFree(gCam.streamLock[i]);
            gCam.streamLock[i] = nullptr;
        }
    }
    for (uint32_t c = 0u; c < 2u; c++) {
        if (gCam.cciLock[c]) {
            IOLockFree(gCam.cciLock[c]);
            gCam.cciLock[c] = nullptr;
        }
    }
    if (gCam.hwLock) {
        IOLockFree(gCam.hwLock);
        gCam.hwLock = nullptr;
    }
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

bool tryReserveDmaBudget(size_t bytes)
{
    size_t cur = __atomic_load_n(&gCam.totalDmaBytes, __ATOMIC_ACQUIRE);
    for (;;) {
        if (bytes > kMaxTotalCamDmaBytes || cur > kMaxTotalCamDmaBytes - bytes) {
            return false;
        }
        if (__atomic_compare_exchange_n(&gCam.totalDmaBytes, &cur, cur + bytes, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return true;
        }
    }
}

void releaseDmaBudget(size_t bytes)
{
    if (bytes == 0u) return;
    __atomic_sub_fetch(&gCam.totalDmaBytes, bytes, __ATOMIC_RELEASE);
}

bool allocDmaBuf(DmaBuf &d, size_t bytes)
{
    if (bytes == 0u || !tryReserveDmaBudget(bytes)) return false;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    d.desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, opts, bytes, kDmaMask40);
    if (!d.desc) {
        releaseDmaBudget(bytes);
        return false;
    }
    if (d.desc->prepare() != kIOReturnSuccess) {
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(bytes);
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = d.desc->getPhysicalSegment(0u, &segLen, static_cast<IOOptionBits>(kIOMemoryMapperNone));
    if (!pa || (pa & 0xFFull) != 0ull || segLen < bytes || pa + bytes > VFE780_MAX_PA) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(bytes);
        return false;
    }
    const IOOptionBits mopts = static_cast<IOOptionBits>(kIOMapAnywhere);
    d.map = d.desc->createMappingInTask(kernel_task, 0u, mopts);
    if (!d.map) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(bytes);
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
        releaseDmaBudget(bytes);
        return false;
    }
    memset(d.va, 0, bytes);
    dcacheCleanInv(d.va, bytes);
    return true;
}

void freeDmaBuf(DmaBuf &d)
{
    const size_t sz = d.bytes;
    if (d.map) {
        d.map->release();
        d.map = nullptr;
    }
    if (d.desc) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
    }
    d.va    = nullptr;
    d.pa    = 0ull;
    d.bytes = 0u;
    if (sz > 0u) {
        releaseDmaBudget(sz);
    }
}

void freeStreamPool(uint32_t idx)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    StreamDmaPool &pool = gCam.streamDma[idx];
    for (uint32_t i = 0u; i < QCOM_CAM_RAW_RING_SLOTS; i++) {
        freeDmaBuf(pool.raw[i]);
    }
    for (uint32_t i = 0u; i < QCOM_CAM_PD_RING_SLOTS; i++) {
        freeDmaBuf(pool.pd[i]);
    }
    pool.raw_slots = 0u;
    pool.pd_slots  = 0u;
    pool.raw_bytes = 0u;
    pool.pd_bytes  = 0u;
}

bool allocAndAttachStreamPool(uint32_t idx, size_t raw_need, size_t pd_need)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS || raw_need == 0u) return false;
    freeStreamPool(idx);

    StreamDmaPool &pool = gCam.streamDma[idx];
    const size_t raw_sz = align16k(raw_need);
    const size_t pd_sz  = (pd_need > 0u) ? align16k(pd_need) : 0u;

    /* Allocate 3-slot zero-tear RAW ring (graceful fallback to 2 slots under extreme memory pressure) */
    uint32_t rslots = 0u;
    for (uint32_t i = 0u; i < QCOM_CAM_RAW_RING_SLOTS; i++) {
        if (allocDmaBuf(pool.raw[i], raw_sz)) {
            rslots++;
        } else {
            break;
        }
    }
    if (rslots < 2u) {
        freeStreamPool(idx);
        return false;
    }
    pool.raw_slots = rslots;
    pool.raw_bytes = raw_sz;

    uint8_t *raw_vas[QCOM_CAM_RAW_RING_SLOTS]{};
    uint64_t raw_pas[QCOM_CAM_RAW_RING_SLOTS]{};
    for (uint32_t i = 0u; i < rslots; i++) {
        raw_vas[i] = pool.raw[i].va;
        raw_pas[i] = pool.raw[i].pa;
    }
    if (qcom_cam_pipeline_attach_raw_ring(&gCam.pipe, idx, raw_vas, raw_pas,
                                          rslots, static_cast<uint32_t>(raw_sz)) != 0) {
        freeStreamPool(idx);
        return false;
    }

    /* Allocate 3-slot (or 2-slot fallback) PD ring when sensor mode emits PDAF packets */
    if (pd_sz > 0u) {
        uint32_t pslots = 0u;
        for (uint32_t i = 0u; i < QCOM_CAM_PD_RING_SLOTS; i++) {
            if (allocDmaBuf(pool.pd[i], pd_sz)) {
                pslots++;
            } else {
                break;
            }
        }
        if (pslots >= 2u) {
            uint8_t *pd_vas[QCOM_CAM_PD_RING_SLOTS]{};
            uint64_t pd_pas[QCOM_CAM_PD_RING_SLOTS]{};
            for (uint32_t i = 0u; i < pslots; i++) {
                pd_vas[i] = pool.pd[i].va;
                pd_pas[i] = pool.pd[i].pa;
            }
            if (qcom_cam_pipeline_attach_pd_ring(&gCam.pipe, idx, pd_vas, pd_pas,
                                                 pslots, static_cast<uint32_t>(pd_sz)) == 0) {
                pool.pd_slots = pslots;
                pool.pd_bytes = pd_sz;
            } else {
                for (uint32_t i = 0u; i < pslots; i++) freeDmaBuf(pool.pd[i]);
            }
        } else {
            for (uint32_t i = 0u; i < pslots; i++) freeDmaBuf(pool.pd[i]);
        }
    }
    return true;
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

/* Lock-free Level-5 ISR dispatcher: ZERO IOLocks acquired! */
void csidIrqDispatch(uint32_t idx)
{
    int rawReady = 0;
    int pdReady  = 0;
    if (qcom_cam_pipeline_isr_ex(&gCam.pipe, idx, &rawReady, &pdReady)) {
        if (rawReady) {
            __atomic_fetch_add(&gCam.frameSeq[idx], 1u, __ATOMIC_RELEASE);
            thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.frameSeq[idx])));
        }
        if (pdReady) {
            __atomic_fetch_add(&gCam.pdSeq[idx], 1u, __ATOMIC_RELEASE);
            thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.pdSeq[idx])));
        }
    }
    syncStats();
}

/* Route each CSID SPI to its native 1:1 slot (or legacy select_rear slot 0 if aliased). */
void csidIrqDispatchForSensor(QcomCamSensorId sid)
{
    const uint32_t nat = static_cast<uint32_t>(sid);
    if (nat < QCOM_CAM_ACTIVE_STREAMS &&
        __atomic_load_n(&gCam.pipe.streams[nat].streaming, __ATOMIC_ACQUIRE) != 0 &&
        gCam.pipe.streams[nat].sensor_id == sid) {
        csidIrqDispatch(nat);
        return;
    }
    if (sid != QCOM_CAM_FRONT &&
        __atomic_load_n(&gCam.pipe.streams[0].streaming, __ATOMIC_ACQUIRE) != 0 &&
        gCam.pipe.streams[0].sensor_id == sid) {
        csidIrqDispatch(0u);
    }
}

void csid0Isr(void *)     { csidIrqDispatchForSensor(QCOM_CAM_REAR_MAIN); }
void csidLite1Isr(void *) { csidIrqDispatchForSensor(QCOM_CAM_FRONT); }
void csidLite0Isr(void *) { csidIrqDispatchForSensor(QCOM_CAM_REAR_ULTRA); }
void csid1Isr(void *)     { csidIrqDispatchForSensor(QCOM_CAM_REAR_TELE); }

struct RegEntry {
    uint32_t id;
    uint64_t pa;
    size_t   sz;
};

static const RegEntry kRegs[] QCOM_CAM_RO_DATA = {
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
    { QCOM_CAM_REG_CSID0,        SM8550_CAM_PA_CSID0,        SM8550_CAM_SZ_CSID },
    { QCOM_CAM_REG_CSID1,        SM8550_CAM_PA_CSID1,        SM8550_CAM_SZ_CSID },
    { QCOM_CAM_REG_VFE0,         SM8550_CAM_PA_VFE0,         SM8550_CAM_SZ_VFE },
    { QCOM_CAM_REG_VFE1,         SM8550_CAM_PA_VFE1,         SM8550_CAM_SZ_VFE },
};
static constexpr uint32_t kCoreRegCount = static_cast<uint32_t>(sizeof(kRegs) / sizeof(kRegs[0]));

bool mapAllHardware()
{
    for (uint32_t i = 0u; i < kCoreRegCount; i++) {
        if (!mapRegion(gCam.reg[kRegs[i].id], kRegs[i].pa, kRegs[i].sz)) return false;
    }
    return mapRegion(gCam.cmdDb, SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
}

void unmapAllHardware()
{
    for (uint32_t i = 0u; i < QCOM_CAM_REG_COUNT; i++) unmapRegion(gCam.reg[i]);
    unmapRegion(gCam.cmdDb);
}

uint32_t waitForSeq(volatile uint32_t *seqPtr, uint32_t prev, uint32_t timeout_ms)
{
    uint32_t cur = __atomic_load_n(seqPtr, __ATOMIC_ACQUIRE);
    if (cur == prev && timeout_ms > 0u) {
        event_t ev = reinterpret_cast<event_t>(const_cast<uint32_t *>(seqPtr));
        (void)assert_wait_timeout(ev, THREAD_UNINT, timeout_ms, 1000000u);
        cur = __atomic_load_n(seqPtr, __ATOMIC_ACQUIRE);
        if (cur != prev) {
            (void)thread_wakeup_thread(ev, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
        cur = __atomic_load_n(seqPtr, __ATOMIC_ACQUIRE);
    }
    return cur;
}

uint32_t waitForFrame(uint32_t idx, uint32_t prev, uint32_t timeout_ms)
{
    return waitForSeq(&gCam.frameSeq[idx], prev, timeout_ms);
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

void ispWorkerEntry(void *arg, wait_result_t)
{
    const uint32_t wid = *static_cast<const uint32_t *>(arg);
    char tname[16];
    tname[0]  = 'f'; tname[1]  = 'u'; tname[2]  = 'x'; tname[3]  = 'i';
    tname[4]  = '-'; tname[5]  = 'c'; tname[6]  = 'a'; tname[7]  = 'm';
    tname[8]  = '-'; tname[9]  = 'i'; tname[10] = 's'; tname[11] = 'p';
    tname[12] = static_cast<char>('0' + (wid & 3u));
    tname[13] = '\0';
    thread_set_thread_name(current_thread(), tname);

    uint32_t seenGen = 0u;
    event_t jobEv = reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.ispPool.jobGen));

    for (;;) {
        uint32_t curGen = __atomic_load_n(&gCam.ispPool.jobGen, __ATOMIC_ACQUIRE);
        if (curGen == seenGen) {
            if (__atomic_load_n(&gCam.ispPool.stopRequested, __ATOMIC_ACQUIRE) != 0) {
                break;
            }
            (void)assert_wait(jobEv, THREAD_UNINT);
            curGen = __atomic_load_n(&gCam.ispPool.jobGen, __ATOMIC_ACQUIRE);
            if (curGen != seenGen || __atomic_load_n(&gCam.ispPool.stopRequested, __ATOMIC_ACQUIRE) != 0) {
                (void)thread_wakeup_thread(jobEv, current_thread());
            }
            (void)thread_block(THREAD_CONTINUE_NULL);
            continue;
        }
        seenGen = curGen;
        const uint32_t bands = __atomic_load_n(&gCam.ispPool.activeBands, __ATOMIC_ACQUIRE);
        if (wid < bands) {
            qcom_cam_isp_job_run_band(&gCam.ispPool.job, wid);
        }
        if (__atomic_sub_fetch(&gCam.ispPool.remaining, 1, __ATOMIC_ACQ_REL) == 0) {
            thread_wakeup(reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.ispPool.remaining)));
        }
    }

    if (__atomic_sub_fetch(&gCam.ispPool.aliveCount, 1, __ATOMIC_ACQ_REL) == 0) {
        thread_wakeup(reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.ispPool.aliveCount)));
    }
    thread_terminate(current_thread());
}

void startIspWorkerPool()
{
    if (__atomic_exchange_n(&gCam.ispPool.started, 1, __ATOMIC_ACQ_REL) != 0) return;
    __atomic_store_n(&gCam.ispPool.stopRequested, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.jobGen, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.activeBands, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.remaining, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.busy, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.aliveCount, 0, __ATOMIC_RELEASE);

    uint32_t spawned = 0u;
    for (uint32_t i = 0u; i < QCOM_CAM_ISP_WORKERS; i++) {
        gCam.ispPool.workerIds[i] = i;
        __atomic_add_fetch(&gCam.ispPool.aliveCount, 1, __ATOMIC_ACQ_REL);
        thread_t th = nullptr;
        if (kernel_thread_start(ispWorkerEntry, &gCam.ispPool.workerIds[i], &th) == KERN_SUCCESS) {
            if (th) thread_deallocate(th);
            spawned++;
        } else {
            __atomic_sub_fetch(&gCam.ispPool.aliveCount, 1, __ATOMIC_ACQ_REL);
        }
    }
    if (spawned == 0u) {
        __atomic_store_n(&gCam.ispPool.started, 0, __ATOMIC_RELEASE);
    }
}

void stopIspWorkerPool()
{
    if (__atomic_load_n(&gCam.ispPool.started, __ATOMIC_ACQUIRE) == 0) return;
    __atomic_store_n(&gCam.ispPool.stopRequested, 1, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.ispPool.jobGen)));

    event_t aliveEv = reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.ispPool.aliveCount));
    for (int tries = 0; tries < 200; tries++) {
        if (__atomic_load_n(&gCam.ispPool.aliveCount, __ATOMIC_ACQUIRE) <= 0) break;
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.ispPool.jobGen)));
        (void)assert_wait(aliveEv, THREAD_UNINT);
        if (__atomic_load_n(&gCam.ispPool.aliveCount, __ATOMIC_ACQUIRE) <= 0) {
            (void)thread_wakeup_thread(aliveEv, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
    }
    __atomic_store_n(&gCam.ispPool.started, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.stopRequested, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.busy, 0, __ATOMIC_RELEASE);
}

void dispatchIspPoolBands(void *, uint32_t bandCount)
{
    const int32_t workers = __atomic_load_n(&gCam.ispPool.aliveCount, __ATOMIC_ACQUIRE);
    if (workers != static_cast<int32_t>(QCOM_CAM_ISP_WORKERS) || bandCount <= 1u) {
        qcom_cam_isp_job_run_sync(&gCam.ispPool.job);
        return;
    }
    __atomic_store_n(&gCam.ispPool.activeBands, bandCount, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.ispPool.remaining, workers, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gCam.ispPool.jobGen, 1u, __ATOMIC_ACQ_REL);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.ispPool.jobGen)));

    event_t doneEv = reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.ispPool.remaining));
    while (__atomic_load_n(&gCam.ispPool.remaining, __ATOMIC_ACQUIRE) > 0) {
        (void)assert_wait(doneEv, THREAD_UNINT);
        if (__atomic_load_n(&gCam.ispPool.remaining, __ATOMIC_ACQUIRE) <= 0) {
            (void)thread_wakeup_thread(doneEv, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
    }
}

void waitStreamInflightIsp(uint32_t idx)
{
    event_t ev = reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.inflightIsp[idx]));
    for (int tries = 0; tries < 200; tries++) {
        if (__atomic_load_n(&gCam.inflightIsp[idx], __ATOMIC_ACQUIRE) <= 0) break;
        (void)assert_wait(ev, THREAD_UNINT);
        if (__atomic_load_n(&gCam.inflightIsp[idx], __ATOMIC_ACQUIRE) <= 0) {
            (void)thread_wakeup_thread(ev, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
    }
}

/* Execute Chromatix SWAR ISP outside streamLock (4 Gold-core workers for >=128-row frames) */
int runStreamIsp(uint32_t idx, QcomCamIspOutputFmt fmt,
                 uint8_t *plane0, uint32_t stride0,
                 uint8_t *plane1, uint32_t stride1,
                 uint32_t dst_w, uint32_t dst_h,
                 uint32_t frameSeq, bool run3A)
{
    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id);
    if (!m || s.hw_frames == 0u) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    const uint8_t *raw_va = nullptr;
    uint32_t raw_bytes = 0u;
    if (qcom_cam_pipeline_acquire_raw_slot(&gCam.pipe, idx, &raw_va, &raw_bytes) != 0 ||
        !raw_va || raw_bytes < m->raw_bytes) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }

    qcom_cam_pipeline_sync_frame_isp_cfg(&gCam.pipe, idx, frameSeq);
    QcomCamIspConfig cfgSnap = s.isp_cfg;
    QcomCamAwbState  awbSnap = s.awb;
    cfgSnap.awb_state = &awbSnap;
    const uint32_t raw_w      = m->raw_width;
    const uint32_t raw_h      = m->raw_height;
    const uint32_t raw_stride = m->raw_stride;
    const size_t   inval_len  = frameInvalBytes(s);
    const uint8_t  prev_awb_lock = s.awb.locked;
    const uint8_t  prev_awb_man  = s.awb.manual_gains;

    __atomic_add_fetch(&gCam.inflightIsp[idx], 1, __ATOMIC_ACQ_REL);
    IOLockUnlock(gCam.streamLock[idx]);

    /* Cache invalidation and full 4-core SWAR ISP run completely outside streamLock */
    dcacheInval(raw_va, inval_len);

    const bool wantParallel = (dst_h >= kMinParallelRows &&
                               __atomic_load_n(&gCam.ispPool.aliveCount, __ATOMIC_ACQUIRE) ==
                                   static_cast<int32_t>(QCOM_CAM_ISP_WORKERS));
    bool claimedPool = false;
    if (wantParallel) {
        int32_t expected = 0;
        claimedPool = __atomic_compare_exchange_n(&gCam.ispPool.busy, &expected, 1, false,
                                                  __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }

    QcomCamCompactStats stats{};
    QcomCamIspMetrics   met{};
    int rc = 0;

    if (claimedPool) {
        rc = qcom_cam_isp_job_prepare(&gCam.ispPool.job, raw_va, raw_w, raw_h, raw_stride,
                                      &cfgSnap, fmt, plane0, stride0, plane1, stride1,
                                      dst_w, dst_h, QCOM_CAM_ISP_WORKERS,
                                      nullptr, nullptr, &stats);
        if (rc == 0) {
            qcom_cam_isp_job_execute(&gCam.ispPool.job, dispatchIspPoolBands, nullptr, &met);
        }
        __atomic_store_n(&gCam.ispPool.busy, 0, __ATOMIC_RELEASE);
    } else {
        QcomCamIspJob localJob{};
        rc = qcom_cam_isp_job_prepare(&localJob, raw_va, raw_w, raw_h, raw_stride,
                                      &cfgSnap, fmt, plane0, stride0, plane1, stride1,
                                      dst_w, dst_h, 1u, nullptr, nullptr, &stats);
        if (rc == 0) {
            qcom_cam_isp_job_execute(&localJob, nullptr, nullptr, &met);
        }
    }

    IOLockLock(gCam.streamLock[idx]);
    if (rc == 0) {
        s.last_metrics = met;
        s.last_stats   = stats;
        if (s.awb.locked == prev_awb_lock && s.awb.manual_gains == prev_awb_man) {
            s.awb = awbSnap;
        }
        if (run3A) {
            /* Always step unified AE so locked/manual modes keep lux & pending ring fresh with 0 I2C writes */
            (void)qcom_cam_pipeline_step_ae_unified(&gCam.pipe, idx, &stats, frameSeq);
            if (s.af.auto_enabled) {
                if (s.pd_active && s.pd_frames > 0u) {
                    const uint8_t *pd_va = nullptr;
                    uint32_t pd_len = 0u;
                    if (qcom_cam_pipeline_acquire_pd_slot(&gCam.pipe, idx, &pd_va, &pd_len) == 0 && pd_va) {
                        dcacheInval(pd_va, pd_len);
                    }
                }
                (void)qcom_cam_pipeline_step_af(&gCam.pipe, idx);
            }
        }
    }
    if (__atomic_sub_fetch(&gCam.inflightIsp[idx], 1, __ATOMIC_ACQ_REL) == 0) {
        thread_wakeup(reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.inflightIsp[idx])));
    }
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

} // namespace

extern "C" int qcom_camera_probe(void)
{
    if (gCam.initialized) return 0;
    if (!allocAllLocks()) {
        freeAllLocks();
        native_camera_stats[0] = -1;
        return -1;
    }
    if (!mapAllHardware()) {
        unmapAllHardware();
        freeAllLocks();
        native_camera_stats[0] = -2;
        return -2;
    }

    uint8_t *dbCopy = static_cast<uint8_t *>(IOMallocData(SM8550_CAM_SZ_CMD_DB));
    if (!dbCopy) {
        unmapAllHardware();
        freeAllLocks();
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
        opsCciLock,
        opsCciUnlock,
        opsHwLock,
        opsHwUnlock,
    };
    qcom_cam_pipeline_init(&gCam.pipe, &ops);

    const int rc = qcom_cam_pipeline_bringup(&gCam.pipe, dbCopy, SM8550_CAM_SZ_CMD_DB, kDefaultTcsIdx);
    IOFreeData(dbCopy, SM8550_CAM_SZ_CMD_DB);
    if (rc != 0) {
        native_camera_stats[0] = -10 + rc;
        syncStats();
        unmapAllHardware();
        freeAllLocks();
        return rc;
    }
    native_camera_stats[0] = 1;

    /* Attach all 4 dedicated CSID SPIs (CSID0 601, CSID_LITE1 376, CSID_LITE0 605, CSID1 603) */
    if (&armcpu_spi_attach) {
        uint64_t flags = 0u;
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID0, true, csid0Isr, nullptr,
                              &gCam.irqIntid[0], &flags) == 0) {
            gCam.irqAttached[0] = true;
        }
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID_LITE1, true, csidLite1Isr, nullptr,
                              &gCam.irqIntid[1], &flags) == 0) {
            gCam.irqAttached[1] = true;
        }
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID_LITE0, true, csidLite0Isr, nullptr,
                              &gCam.irqIntid[2], &flags) == 0) {
            gCam.irqAttached[2] = true;
        }
        if (armcpu_spi_attach(32u + SM8550_CAM_SPI_CSID1, true, csid1Isr, nullptr,
                              &gCam.irqIntid[3], &flags) == 0) {
            gCam.irqAttached[3] = true;
        }
    }

    qcom_cam_pipeline_idle(&gCam.pipe);
    startIspWorkerPool();
    gCam.initialized = true;
    native_camera_stats[0] = 2;
    syncStats();
    return 0;
}

extern "C" void qcom_camera_shutdown(void)
{
    if (!gCam.initialized && !gCam.hwLock) return;
    flashSetOff();
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (gCam.streamLock[i]) IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_stop(&gCam.pipe, i);
        if (gCam.streamLock[i]) IOLockUnlock(gCam.streamLock[i]);
        waitStreamInflightIsp(i);
        if (gCam.streamLock[i]) IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_detach_rings(&gCam.pipe, i);
        freeStreamPool(i);
        if (gCam.streamLock[i]) IOLockUnlock(gCam.streamLock[i]);
    }
    stopIspWorkerPool();
    qcom_cam_pipeline_idle(&gCam.pipe);
    unmapAllHardware();
    gCam.initialized = false;
    freeAllLocks();
    native_camera_stats[0] = 0;
}

extern "C" int qcom_camera_select_rear(QcomCamSensorId sensor_id)
{
    if (!gCam.initialized) return -1;
    IOLockLock(gCam.streamLock[0]);
    const int rc = qcom_cam_pipeline_select_rear(&gCam.pipe, sensor_id);
    IOLockUnlock(gCam.streamLock[0]);
    return rc;
}

extern "C" QcomCamSensorId qcom_camera_get_rear_sensor(void)
{
    if (!gCam.initialized) return QCOM_CAM_REAR_MAIN;
    return __atomic_load_n(&gCam.pipe.streams[0].sensor_id, __ATOMIC_ACQUIRE);
}

extern "C" size_t qcom_camera_total_dma_bytes(void)
{
    return __atomic_load_n(&gCam.totalDmaBytes, __ATOMIC_ACQUIRE);
}

extern "C" int qcom_camera_set_mode(uint32_t idx, QcomCamModeId mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_mode(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.streamLock[idx]);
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
    IOLockLock(gCam.streamLock[idx]);

    QcomCamStreamState &s = gCam.pipe.streams[idx];
    if (__atomic_load_n(&s.streaming, __ATOMIC_ACQUIRE) != 0) {
        IOLockUnlock(gCam.streamLock[idx]);
        return 0;
    }

    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id);
    if (!m) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    QcomCamPdModeInfo pm{};
    const int has_pd = qcom_cam_sensor_mode_pd_info(s.sensor_id, m, &pm);

    if (!allocAndAttachStreamPool(idx, m->raw_bytes, has_pd ? pm.pd_bytes : 0u)) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }

    const int rc = qcom_cam_pipeline_start(&gCam.pipe, idx);
    if (rc != 0) {
        qcom_cam_pipeline_detach_rings(&gCam.pipe, idx);
        freeStreamPool(idx);
        syncStats();
        IOLockUnlock(gCam.streamLock[idx]);
        return rc;
    }
    if (idx == 0u && gCam.flashMode[0] == QCOM_CAM_FLASH_TORCH) {
        flashSetTorchOn(kTorchMaPerChan);
    }
    syncStats();
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_start_stream(uint32_t idx, QcomCamModeId mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    const int mrc = qcom_camera_set_mode(idx, mode);
    if (mrc != 0) return mrc;
    return qcom_camera_start(idx);
}

extern "C" void qcom_camera_stop(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    IOLockLock(gCam.streamLock[idx]);
    if (idx == 0u && gCam.flashMode[0] == QCOM_CAM_FLASH_TORCH) {
        flashSetOff();
    }
    qcom_cam_pipeline_stop(&gCam.pipe, idx);
    IOLockUnlock(gCam.streamLock[idx]);
    waitStreamInflightIsp(idx);
    IOLockLock(gCam.streamLock[idx]);
    if (gCam.streamDma[idx].raw_slots > 0u || gCam.streamDma[idx].pd_slots > 0u) {
        IODelay(200u);
    }
    qcom_cam_pipeline_detach_rings(&gCam.pipe, idx);
    freeStreamPool(idx);
    syncStats();
    IOLockUnlock(gCam.streamLock[idx]);
}

extern "C" void qcom_camera_stop_stream(uint32_t idx)
{
    qcom_camera_stop(idx);
}

extern "C" void qcom_camera_idle(void)
{
    if (!gCam.initialized) return;
    flashSetOff();
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_stop(&gCam.pipe, i);
        IOLockUnlock(gCam.streamLock[i]);
        waitStreamInflightIsp(i);
        IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_detach_rings(&gCam.pipe, i);
        freeStreamPool(i);
        IOLockUnlock(gCam.streamLock[i]);
    }
    qcom_cam_pipeline_idle(&gCam.pipe);
    syncStats();
}

extern "C" int qcom_camera_read_frame(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                                      uint32_t dst_h, size_t dst_bytes,
                                      uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur  = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                   : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    IOLockLock(gCam.streamLock[idx]);
    const uint8_t *raw_va = nullptr;
    uint32_t raw_bytes = 0u;
    const int arc = qcom_cam_pipeline_acquire_raw_slot(&gCam.pipe, idx, &raw_va, &raw_bytes);
    if (arc != 0 || !raw_va) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    dcacheInval(raw_va, frameInvalBytes(gCam.pipe.streams[idx]));
    const int rc = qcom_cam_pipeline_copy_raw10(&gCam.pipe, idx, dst, dst_stride, dst_h, dst_bytes);
    IOLockUnlock(gCam.streamLock[idx]);

    if (rc != 0) return rc;
    if (last_seq) *last_seq = cur;
    return fresh ? 1 : 0;
}

extern "C" int qcom_camera_read_pd(uint32_t idx, uint8_t *dst, size_t dst_bytes,
                                   uint32_t *out_bytes, uint32_t *last_pd_seq, uint32_t timeout_ms)
{
    if (out_bytes) *out_bytes = 0u;
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    const uint32_t prev = last_pd_seq ? *last_pd_seq : 0u;
    const uint32_t cur  = last_pd_seq ? waitForSeq(&gCam.pdSeq[idx], prev, timeout_ms)
                                      : __atomic_load_n(&gCam.pdSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    IOLockLock(gCam.streamLock[idx]);
    const uint8_t *pd_va = nullptr;
    uint32_t pd_len = 0u;
    const int arc = qcom_cam_pipeline_acquire_pd_slot(&gCam.pipe, idx, &pd_va, &pd_len);
    if (arc != 0 || !pd_va) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    if (dst_bytes < static_cast<size_t>(pd_len)) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -4;
    }
    dcacheInval(pd_va, pd_len);
    memcpy(dst, pd_va, pd_len);
    if (out_bytes) *out_bytes = pd_len;
    IOLockUnlock(gCam.streamLock[idx]);

    if (last_pd_seq) *last_pd_seq = cur;
    return fresh ? 1 : 0;
}

extern "C" int qcom_camera_copy_nv12(uint32_t idx, uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !nv12_dst ||
        dst_w < 2u || dst_h < 2u || (dst_w & 1u) || (dst_h & 1u)) {
        return -1;
    }
    const uint32_t seq = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    return runStreamIsp(idx, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                        nv12_dst, dst_w,
                        nv12_dst + static_cast<size_t>(dst_w) * static_cast<size_t>(dst_h), dst_w,
                        dst_w, dst_h, seq, false);
}

extern "C" int qcom_camera_copy_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst ||
        dst_w < 2u || dst_h < 1u || (dst_w & 1u)) {
        return -1;
    }
    const uint32_t seq = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    return runStreamIsp(idx, QCOM_CAM_ISP_FMT_YUY2,
                        yuy2_dst, dst_w * 2u, nullptr, 0u,
                        dst_w, dst_h, seq, false);
}

extern "C" int qcom_camera_copy_bgra(uint32_t idx, uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !bgra_dst ||
        dst_w < 1u || dst_h < 1u || dst_w > (0xFFFFFFFFu / 4u)) {
        return -1;
    }
    const uint32_t seq = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    return runStreamIsp(idx, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                        bgra_dst, dst_w * 4u, nullptr, 0u,
                        dst_w, dst_h, seq, false);
}

extern "C" int qcom_camera_copy_raw10(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                                      uint32_t dst_h, size_t dst_bytes)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const uint8_t *raw_va = nullptr;
    uint32_t raw_bytes = 0u;
    if (qcom_cam_pipeline_acquire_raw_slot(&gCam.pipe, idx, &raw_va, &raw_bytes) != 0 || !raw_va) {
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    dcacheInval(raw_va, frameInvalBytes(gCam.pipe.streams[idx]));
    const int rc = qcom_cam_pipeline_copy_raw10(&gCam.pipe, idx, dst, dst_stride, dst_h, dst_bytes);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_grab_yuy2(uint32_t idx, uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                     uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !yuy2_dst ||
        dst_w < 2u || dst_h < 1u || (dst_w & 1u)) {
        return -1;
    }
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur  = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                   : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    const int rc = runStreamIsp(idx, QCOM_CAM_ISP_FMT_YUY2,
                                yuy2_dst, dst_w * 2u, nullptr, 0u,
                                dst_w, dst_h, cur, fresh);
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
    const uint32_t cur  = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                   : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    const int rc = runStreamIsp(idx, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                y_dst, y_stride, uv_dst, uv_stride,
                                dst_w, dst_h, cur, fresh);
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
    const uint32_t cur  = last_seq ? waitForFrame(idx, prev, timeout_ms)
                                   : __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    const bool fresh = (cur != prev);

    const int rc = runStreamIsp(idx, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                                bgra_dst, bgra_stride, nullptr, 0u,
                                dst_w, dst_h, cur, fresh);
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
    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint32_t err = qcom_cam_sensor_set_exposure(&gCam.pipe.ops, s.sensor_id, lines);
    if (err == 0u) s.ae.cur_lines = lines;
    IOLockUnlock(gCam.streamLock[idx]);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_gain(uint32_t idx, uint16_t gain_reg)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint32_t err = qcom_cam_sensor_set_gain(&gCam.pipe.ops, s.sensor_id, gain_reg);
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, gain_reg);
    IOLockUnlock(gCam.streamLock[idx]);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_gain_q8(uint32_t idx, uint32_t gain_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint16_t reg = qcom_cam_sensor_gain_q8_to_reg(s.sensor_id, gain_q8);
    const uint32_t err = qcom_cam_sensor_set_gain(&gCam.pipe.ops, s.sensor_id, reg);
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, reg);
    IOLockUnlock(gCam.streamLock[idx]);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_ae_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_auto(&gCam.pipe, idx, auto_enable);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_antibanding(uint32_t idx, QcomCamAntibandingMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_antibanding(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_wb_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) cfg->wb_auto = auto_enable ? 1u : 0u;
    if (auto_enable) qcom_cam_awb_set_auto(&gCam.pipe.streams[idx].awb);
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_set_wb_temp(uint32_t idx, uint32_t temp_k)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    if (temp_k < 1900u) temp_k = 1900u;
    if (temp_k > 8500u) temp_k = 8500u;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) {
        cfg->wb_auto   = 0u;
        cfg->wb_temp_k = temp_k;
    }
    gCam.pipe.streams[idx].awb.manual_gains = 0u;
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_set_ae_lock(uint32_t idx, int lock)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_lock(&gCam.pipe, idx, lock);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ae_bias(uint32_t idx, int32_t bias_ev_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_bias(&gCam.pipe, idx, bias_ev_q8);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ae_roi(uint32_t idx, const QcomCamAeRoi *roi)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_roi(&gCam.pipe, idx, roi);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ae_metering(uint32_t idx, QcomCamAeMeterMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_metering(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ae_max_gain(uint32_t idx, uint32_t max_gain_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ae_max_gain(&gCam.pipe, idx, max_gain_q8);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_manual_ae(uint32_t idx, uint64_t shutter_ns, uint32_t again_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_manual_ae(&gCam.pipe, idx, shutter_ns, again_q8);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_awb_lock(uint32_t idx, int lock)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_awb_lock(&gCam.pipe, idx, lock);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_manual_awb(uint32_t idx, uint32_t r_gain_q12,
                                          uint32_t g_gain_q12, uint32_t b_gain_q12)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_manual_awb(&gCam.pipe, idx, r_gain_q12, g_gain_q12, b_gain_q12);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_isp_quality(uint32_t idx, QcomCamIspQuality quality)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_isp_quality(&gCam.pipe, idx, quality);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_orientation_compensate(uint32_t idx, int enable, int allow_front_mirror)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_orientation_compensate(&gCam.pipe, idx, enable, allow_front_mirror);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_get_3a_telemetry(uint32_t idx, QcomCamera3ATelemetry *out)
{
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_get_3a_telemetry(&gCam.pipe, idx, out);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_brightness(uint32_t idx, int32_t offset)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    if (offset < -64) offset = -64;
    if (offset >  64) offset =  64;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) cfg->brightness_offset = offset;
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_set_color_space(uint32_t idx, int use_bt709, int full_range)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    if (cfg) {
        cfg->use_bt709  = use_bt709  ? 1u : 0u;
        cfg->full_range = full_range ? 1u : 0u;
    }
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_set_focus_auto(uint32_t idx, int auto_enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_focus_auto(&gCam.pipe, idx, auto_enable);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_focus_dac(uint32_t idx, uint16_t dac)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_focus_dac(&gCam.pipe, idx, dac);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" uint16_t qcom_camera_get_focus_dac(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return 0u;
    return __atomic_load_n(&gCam.pipe.streams[idx].af.cur_dac, __ATOMIC_ACQUIRE);
}

extern "C" int qcom_camera_set_af_roi(uint32_t idx, const QcomCamAfRoi *roi)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_af_roi(&gCam.pipe, idx, roi);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_focus_roi(uint32_t idx, const QcomCamAfRoi *roi)
{
    return qcom_camera_set_af_roi(idx, roi);
}

extern "C" int qcom_camera_update_face_roi(uint32_t idx, const QcomCamAfRoi *face_roi, int face_present)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_update_face_roi(&gCam.pipe, idx, face_roi, face_present);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_get_focus_state(uint32_t idx, QcomCamAfState *out_state)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_state) return -1;
    IOLockLock(gCam.streamLock[idx]);
    *out_state = gCam.pipe.streams[idx].af;
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_get_pdaf_telemetry(uint32_t idx, QcomCamPdafTelemetry *out)
{
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const QcomCamStreamState &s = gCam.pipe.streams[idx];
    out->pd_active     = s.pd_active;
    out->pd_frames     = s.pd_frames;
    out->pd_width      = s.pd_mode.pd_width;
    out->pd_height     = s.pd_mode.pd_height;
    out->pd_stride     = s.pd_mode.pd_stride;
    out->pd_bytes      = s.pd_mode.pd_bytes;
    out->af_phase      = static_cast<uint32_t>(s.af.phase);
    out->cur_dac       = s.af.cur_dac;
    out->vcm_data_bits = s.af.vcm_data_bits;
    out->conf_q10      = s.af.last_pdaf.conf_q10;
    out->pd_raw_q8     = s.af.last_pdaf.pd_raw_q8;
    out->pd_corr_q8    = s.af.last_pdaf.pd_corr_q8;
    out->delta_dac     = s.af.last_pdaf.delta_dac;
    out->dcc_q         = s.af.last_pdaf.dcc_q;
    out->dcc_q_format  = s.af.last_pdaf.dcc_q_format;
    out->dcc_sign      = s.af.dcc_sign;
    out->used_ext_otp  = s.af.last_pdaf.used_ext_otp;
    out->lrc_uploaded  = gCam.pipe.lrc_uploaded;
    out->qsc_uploaded  = gCam.pipe.qsc_uploaded;
    out->roi           = s.af.roi;
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_trigger_af(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_trigger_af(&gCam.pipe, idx);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ois_mode(uint32_t idx, QcomCamOisMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, mode);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_set_ois_gyro_role(uint32_t idx, int is_master)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_ois_gyro_role(&gCam.pipe, idx, is_master);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_get_ois_info(QcomCamSensorId id, QcomCamOisInfo *out)
{
    if (!gCam.initialized || !out || static_cast<unsigned>(id) >= static_cast<unsigned>(QCOM_CAM_SENSOR_COUNT)) {
        return -1;
    }
    const uint32_t idx = static_cast<uint32_t>(id);
    IOLockLock(gCam.streamLock[idx]);
    *out = gCam.pipe.ois[id];
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_read_ois_hall(uint32_t idx, uint64_t qtime_ns, QcomCamOisHallBatch *out_samples)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_samples) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_read_ois_hall(&gCam.pipe, idx, qtime_ns, out_samples);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_get_eeprom(QcomCamSensorId id, QcomCamEepromCal *out)
{
    if (!gCam.initialized || !out || static_cast<unsigned>(id) >= static_cast<unsigned>(QCOM_CAM_SENSOR_COUNT)) {
        return -1;
    }
    IOLockLock(gCam.hwLock);
    *out = gCam.pipe.eeprom[id];
    IOLockUnlock(gCam.hwLock);
    return 0;
}

extern "C" int qcom_camera_get_lsc(QcomCamSensorId id, QcomCamLscTable *out)
{
    if (!gCam.initialized || !out || static_cast<unsigned>(id) >= static_cast<unsigned>(QCOM_CAM_SENSOR_COUNT)) {
        return -1;
    }
    IOLockLock(gCam.hwLock);
    *out = gCam.pipe.lsc[id];
    IOLockUnlock(gCam.hwLock);
    return 0;
}

extern "C" int qcom_camera_flash_available(void)
{
    return flashHookAvailable() ? 1 : 0;
}

extern "C" int qcom_camera_set_flash_mode(uint32_t idx, QcomCamFlashMode mode)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    gCam.flashMode[idx] = mode;
    if (idx != 1u) { /* Any rear stream (Wide=0, Ultra=2, Tele=3) shares rear LED flash */
        if (mode == QCOM_CAM_FLASH_TORCH) {
            flashSetTorchOn(kTorchMaPerChan);
        } else {
            flashSetOff();
        }
    }
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" int qcom_camera_set_torch_cct(uint32_t level_milli, uint32_t warm_permille)
{
    if (!flashHookAvailable()) return -2;
    if (level_milli == 0u) {
        flashSetOff();
        return 0;
    }
    if (level_milli > 1000u) level_milli = 1000u;
    if (warm_permille > 1000u) warm_permille = 1000u;
    if (&qcom_pmic_flash_set_torch_cct != nullptr) {
        return qcom_pmic_flash_set_torch_cct(level_milli, warm_permille);
    }
    if (&qcom_pmic_flash_set_torch_ma != nullptr) {
        const uint32_t total_ma = (level_milli * (kTorchMaPerChan * 2u) + 500u) / 1000u;
        const uint32_t ch0_ma   = (total_ma * warm_permille + 500u) / 1000u;
        const uint32_t ch1_ma   = (total_ma > ch0_ma) ? (total_ma - ch0_ma) : 0u;
        return qcom_pmic_flash_set_torch_ma(ch0_ma, ch1_ma);
    }
    if (&qcom_pmic_flash_set_torch != nullptr) {
        return qcom_pmic_flash_set_torch(level_milli);
    }
    return -2;
}

namespace {

int captureStillInternal(uint32_t idx, QcomCamIspOutputFmt fmt,
                         uint8_t *plane0, uint32_t stride0,
                         uint8_t *plane1, uint32_t stride1,
                         uint32_t dst_w, uint32_t dst_h,
                         int use_flash, uint32_t warm_override,
                         uint32_t timeout_ms, uint32_t *out_flash_fired,
                         uint32_t *out_strobe_ma, uint32_t *out_strobe_cct)
{
    if (out_flash_fired) *out_flash_fired = 0u;
    if (out_strobe_ma)   *out_strobe_ma   = 0u;
    if (out_strobe_cct)  *out_strobe_cct  = 0u;
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !plane0) return -1;

    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const QcomCamFlashMode fm        = gCam.flashMode[idx];
    const uint32_t sceneCct          = s.awb.cct_k ? s.awb.cct_k : s.last_metrics.est_cct_k;
    const uint32_t sceneLuma         = s.last_metrics.avg_luma10;
    const bool afActive              = (s.af.auto_enabled != 0u);
    const QcomCamIspQuality prevQual = s.isp_cfg.quality;
    const QcomCamSensorId sid        = s.sensor_id;
    const bool hasOis                = (qcom_cam_sensor_has_ois(sid) != 0) &&
                                       (gCam.pipe.ois[sid].chip != QCOM_CAM_OIS_NONE);
    const QcomCamOisMode prevOis     = hasOis ? gCam.pipe.ois[sid].mode : QCOM_CAM_OIS_MODE_OFF;
    /* Upgrade ISP to full 5x5 Hamilton-Adams HQ + OIS STILL mode for still capture */
    s.isp_cfg.quality = QCOM_CAM_ISP_QUALITY_HQ_5X5;
    if (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL && prevOis != QCOM_CAM_OIS_MODE_OFF) {
        (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, QCOM_CAM_OIS_MODE_STILL);
    }
    IOLockUnlock(gCam.streamLock[idx]);

    const bool isRear = (idx != 1u);
    const bool autoWantsFlash = (fm == QCOM_CAM_FLASH_AUTO) && (sceneLuma > 0u && sceneLuma < 80u);
    const bool doFlash = isRear && flashHookAvailable() &&
                         (use_flash != 0 || fm == QCOM_CAM_FLASH_ON || autoWantsFlash);
    const uint32_t warmPermille = (warm_override <= 1000u && warm_override > 0u)
                                      ? warm_override
                                      : cctToWarmPermille(sceneCct);

    /* Step 1: Pre-flash AF-assist torch (90 mA/ch per camxoverridesettings.txt) */
    if (doFlash) {
        flashSetTorchOn(kPreFlashMaPerChan);
        IOSleep(40u);
        if (afActive) {
            IOLockLock(gCam.streamLock[idx]);
            (void)qcom_cam_pipeline_step_af(&gCam.pipe, idx);
            IOLockUnlock(gCam.streamLock[idx]);
        }
        flashSetOff();
    }

    /* Step 2: Synchronized dual-CCT main flash strobe (400 mA/ch = 800 mA total, 200 ms) */
    const uint32_t prev = __atomic_load_n(&gCam.frameSeq[idx], __ATOMIC_ACQUIRE);
    if (doFlash) {
        if (&qcom_pmic_flash_strobe_cct != nullptr) {
            (void)qcom_pmic_flash_strobe_cct(kMainFlashMaPerChan * 2u, warmPermille, kMainFlashMs);
        } else if (&qcom_pmic_flash_strobe != nullptr) {
            (void)qcom_pmic_flash_strobe(kMainFlashMaPerChan, kMainFlashMs);
        }
    }
    const uint32_t cur = waitForFrame(idx, prev, timeout_ms);
    const int rc = runStreamIsp(idx, fmt, plane0, stride0, plane1, stride1, dst_w, dst_h, cur, false);

    /* Step 3: End strobe cleanly, restore video torch / ISP quality / OIS mode */
    if (doFlash) {
        const bool restoreTorch = (fm == QCOM_CAM_FLASH_TORCH);
        if (&qcom_pmic_flash_strobe_end != nullptr) {
            (void)qcom_pmic_flash_strobe_end(restoreTorch);
        } else if (restoreTorch) {
            flashSetTorchOn(kTorchMaPerChan);
        } else {
            flashSetOff();
        }
        if (out_flash_fired) *out_flash_fired = 1u;
        if (out_strobe_ma)   *out_strobe_ma   = kMainFlashMaPerChan * 2u;
        if (out_strobe_cct)  *out_strobe_cct  = sceneCct ? sceneCct : 5000u;
    }

    IOLockLock(gCam.streamLock[idx]);
    gCam.pipe.streams[idx].isp_cfg.quality = prevQual;
    if (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL && prevOis != QCOM_CAM_OIS_MODE_OFF) {
        (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, prevOis);
    }
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

} // namespace

extern "C" int qcom_camera_capture_still_yuy2(uint32_t idx, uint8_t *yuy2_dst,
                                              uint32_t dst_w, uint32_t dst_h,
                                              int use_flash, uint32_t timeout_ms)
{
    if (!yuy2_dst || dst_w < 2u || dst_h < 1u || (dst_w & 1u)) return -1;
    return captureStillInternal(idx, QCOM_CAM_ISP_FMT_YUY2,
                                yuy2_dst, dst_w * 2u, nullptr, 0u,
                                dst_w, dst_h, use_flash, 0u, timeout_ms,
                                nullptr, nullptr, nullptr);
}

extern "C" int qcom_camera_capture_still_nv12_strided(uint32_t idx, uint8_t *y_dst, uint32_t y_stride,
                                                    uint8_t *uv_dst, uint32_t uv_stride,
                                                    uint32_t dst_w, uint32_t dst_h,
                                                    int use_flash, uint32_t warm_permille,
                                                    uint32_t timeout_ms, uint32_t *out_flash_fired,
                                                    uint32_t *out_strobe_ma, uint32_t *out_strobe_cct)
{
    if (!y_dst || !uv_dst || dst_w < 2u || dst_h < 2u || (dst_w & 1u) || (dst_h & 1u)) return -1;
    return captureStillInternal(idx, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                y_dst, y_stride, uv_dst, uv_stride,
                                dst_w, dst_h, use_flash, warm_permille, timeout_ms,
                                out_flash_fired, out_strobe_ma, out_strobe_cct);
}

extern "C" int qcom_camera_capture_still_bgra_strided(uint32_t idx, uint8_t *bgra_dst, uint32_t bgra_stride,
                                                    uint32_t dst_w, uint32_t dst_h,
                                                    int use_flash, uint32_t warm_permille,
                                                    uint32_t timeout_ms, uint32_t *out_flash_fired,
                                                    uint32_t *out_strobe_ma, uint32_t *out_strobe_cct)
{
    if (!bgra_dst || dst_w < 1u || dst_h < 1u || dst_w > (0xFFFFFFFFu / 4u)) return -1;
    return captureStillInternal(idx, QCOM_CAM_ISP_FMT_BGRA_STRIDED,
                                bgra_dst, bgra_stride, nullptr, 0u,
                                dst_w, dst_h, use_flash, warm_permille, timeout_ms,
                                out_flash_fired, out_strobe_ma, out_strobe_cct);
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
    out->rear_streaming  = static_cast<uint32_t>(__atomic_load_n(&gCam.pipe.streams[0].streaming, __ATOMIC_ACQUIRE));
    out->front_streaming = static_cast<uint32_t>(__atomic_load_n(&gCam.pipe.streams[1].streaming, __ATOMIC_ACQUIRE));
    out->bringup_error   = gCam.pipe.bringup.error;
    out->ultra_frames    = gCam.pipe.streams[2].hw_frames;
    out->tele_frames     = gCam.pipe.streams[3].hw_frames;
    out->ultra_isr_count = gCam.pipe.streams[2].isr_count;
    out->tele_isr_count  = gCam.pipe.streams[3].isr_count;
    out->ultra_streaming = static_cast<uint32_t>(__atomic_load_n(&gCam.pipe.streams[2].streaming, __ATOMIC_ACQUIRE));
    out->tele_streaming  = static_cast<uint32_t>(__atomic_load_n(&gCam.pipe.streams[3].streaming, __ATOMIC_ACQUIRE));
    out->wide_pd_frames  = gCam.pipe.streams[0].pd_frames;
    out->tele_pd_frames  = gCam.pipe.streams[3].pd_frames;
    out->total_dma_bytes = static_cast<uint64_t>(__atomic_load_n(&gCam.totalDmaBytes, __ATOMIC_ACQUIRE));
}

extern "C" int qcom_camera_get_stream_telemetry(uint32_t idx, QcomCameraStreamTelemetry *out)
{
    if (!out) return -1;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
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
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}
