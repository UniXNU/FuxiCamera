/*
 * QcomCameraDarwin.cpp - 100% Pure-Hardware Zero-Copy XNU/IOKit Kernel Bridge for
 * Xiaomi 13 (fuxi) SM8550 Titan 780 4-Camera Stack.
 *
 * ZERO CPU pixel computation / ZERO SWAR ISP worker pool in the live camera path!
 *
 * Strict Lock Hierarchy (outer -> inner; ZERO IOLock / smmu_lock inside hard ISRs!):
 *   Level 1: gCam.streamLock[0..3]  (per-stream lifecycle, workspace, 3A/AF/OIS)
 *   Level 1.5: gCam.boardLock       (0->1 wake / 1->0 idle collapse, MM rail, ICP boot, gyro demand)
 *   Level 2: gCam.hwLock            (CAM_CC, TLMM, CAMNOC, RPMh via ops->hw_lock)
 *   Level 3: gCam.cciLock[0..1]     (independent CCI0 & CCI1 controller locks)
 *   Level 4: sm8550_apps_smmu_lock  (APPS SMMU & RPMh TCS leaf lock)
 *   Level 5: gCam.irqLock           (IOSimpleLock, ISR-safe metadata / target FIFO)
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
#if defined(QCOM_CAM_HOST_STUB)
#include <stdio.h>
#else
#include <pexpert/pexpert.h>
extern "C" int snprintf(char *, size_t, const char *, ...);
#endif

#include "QcomCameraDarwin.h"
#include "QcomCamJpeg.h"
#include "QcomCamM14Replay.h"

extern "C" {
bool sm8550_apps_smmu_lock(void) __attribute__((weak_import));
void sm8550_apps_smmu_unlock(void) __attribute__((weak_import));
int  armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *ctx,
                       uint32_t *out_intid, uint64_t *out_flags) __attribute__((weak_import));
int  armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));

/* Weak kernel-to-kernel hooks resolved automatically by UniXNU-fuxi board package:
 *   - fuxi_cam_load_icp_pil: loads & authenticates CAMERA_ICP.mbn (PAS_ID=0x21) into
 *     TZ-protected &camera_mem (camera_region@9b300000, 8 MiB), returning its PA/size.
 *   - HLOS fw_uncached (7 MiB at CB_ICP 0xC000_0000) holds SECHEAP/QTBL/Q0/Q1/Q2/SFR. */
int      fuxi_cam_load_icp_pil(uint64_t *out_fw_pa, uint32_t *out_fw_bytes) __attribute__((weak_import));
void     fuxi_cam_shutdown_icp_pil(void) __attribute__((weak_import));
int      fuxi_mm_rail_get(uint32_t client_bit) __attribute__((weak_import));
void     fuxi_mm_rail_put(uint32_t client_bit) __attribute__((weak_import));
int      fuxi_camera_set_bw(uint32_t port, uint64_t ab_bytes_per_s, uint64_t ib_bytes_per_s) __attribute__((weak_import));
#if !defined(QCOM_CAM_HOST_STUB)
void     boot_log_flush_now(void) __attribute__((weak_import));
#endif
/* Exact merged QcomQshSensors ABI (interval_us, batch_us, enable) */
int      qcom_qsh_gyro_camera_demand(uint32_t interval_us, uint32_t batch_us, int enable) __attribute__((weak_import));
uint32_t qcom_qsh_gyro_read_window(uint64_t t_start, uint64_t t_end,
                                   void *out_samples, uint32_t max_samples) __attribute__((weak_import));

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
volatile int32_t native_camera_hw_stats[12];
}

namespace {

/* Multi-cam simultaneous DMA budget: ch0 (~153 MiB) + ch4 (~143 MiB) + icpHfiUncached (7 MiB)
 * = ~303 MiB, plus Tele pre-warm (~120 MiB) = ~423 MiB. */
constexpr size_t   kMaxTotalCamDmaBytes = 528u * 1024u * 1024u; /* Wide, ultra-wide and telephoto in 4:3 use 489 MiB */
constexpr uint64_t kDmaMask36Page       = 0x0000000FFFFFF000ull; /* 36-bit PA (SM8550 apps_smmu OAS=36), 4 KiB aligned */
constexpr uint64_t kDmaMask40Page       = 0x000000FFFFFFF000ull; /* 40-bit PA, 4 KiB aligned */
constexpr uint32_t kDefaultTcsIdx       = 2u;
constexpr uint32_t kMmRailClientCamBit  = 1u;
constexpr uint32_t kGyroInterval400HzUs = 2500u;
constexpr uint32_t kCdmBufBytes         = 16384u; /* 4,096 words per ping-pong RT-CDM buffer */
constexpr uint32_t kMaxSmmuPtSlots      = QCOM_CAM_SMMU_MAX_PT_PAGES * QCOM_CAM_SMMU_CB_COUNT;
constexpr uint32_t kCamSpiCount         = 14u;

/* Official Xiaomi 13 camxoverridesettings.txt flash/torch currents */
constexpr uint32_t kTorchMaPerChan     = 90u;
constexpr uint32_t kPreFlashMaPerChan  = 90u;
constexpr uint32_t kMainFlashMaPerChan = 400u;
constexpr uint32_t kMainFlashMs        = 200u;

enum SpiKind : uint8_t {
    kSpiCsid = 0u,
    kSpiVfe  = 1u,
    kSpiCdm  = 2u,
    kSpiIcp  = 3u,
};

struct SpiAttachSpec {
    uint16_t spi;
    uint8_t  edge;  /* 1 = IRQ_TYPE_EDGE_RISING (all 14 Titan 780 camera SPIs in kalama-camera.dtsi!) */
    uint8_t  kind;
    uint32_t hwIdx; /* Region ID for CSID/VFE, CDM engine index 0..4 for RT_CDM, 0 for ICP */
};

/* Pure-integer RO table placed in __DATA,__firmware (0 B in __TEXT,__const & __DATA_CONST!).
 * Verified verbatim against kalama-camera.dtsi: ALL 14 camera SPIs are IRQ_TYPE_EDGE_RISING (edge=1). */
static const SpiAttachSpec kCamSpis[kCamSpiCount] QCOM_CAM_RO_DATA = {
    { SM8550_CAM_SPI_CSID0,      1u, kSpiCsid, QCOM_CAM_REG_CSID0 },
    { SM8550_CAM_SPI_CSID1,      1u, kSpiCsid, QCOM_CAM_REG_CSID1 },
    { SM8550_CAM_SPI_CSID2,      1u, kSpiCsid, QCOM_CAM_REG_CSID2 },
    { SM8550_CAM_SPI_CSID_LITE0, 1u, kSpiCsid, QCOM_CAM_REG_CSID_LITE0 },
    { SM8550_CAM_SPI_CSID_LITE1, 1u, kSpiCsid, QCOM_CAM_REG_CSID_LITE1 },
    { SM8550_CAM_SPI_VFE0,       1u, kSpiVfe,  QCOM_CAM_REG_VFE0 },
    { SM8550_CAM_SPI_VFE1,       1u, kSpiVfe,  QCOM_CAM_REG_VFE1 },
    { SM8550_CAM_SPI_VFE2,       1u, kSpiVfe,  QCOM_CAM_REG_VFE2 },
    { SM8550_CAM_SPI_RT_CDM0,    1u, kSpiCdm,  0u },
    { SM8550_CAM_SPI_RT_CDM1,    1u, kSpiCdm,  1u },
    { SM8550_CAM_SPI_RT_CDM2,    1u, kSpiCdm,  2u },
    { SM8550_CAM_SPI_RT_CDM3,    1u, kSpiCdm,  3u },
    { SM8550_CAM_SPI_RT_CDM4,    1u, kSpiCdm,  4u },
    { SM8550_CAM_SPI_ICP,        1u, kSpiIcp,  0u }, /* GIC_SPI 463 IRQ_TYPE_EDGE_RISING */
};

struct MmioRegion {
    IOMemoryMap *map = nullptr;
    uintptr_t    va  = 0;
    size_t       sz  = 0;
};

struct DmaBuf {
    IOBufferMemoryDescriptor *desc      = nullptr;
    IOMemoryMap              *map       = nullptr;
    uint8_t                  *va        = nullptr;
    uint64_t                  pa        = 0;
    uint64_t                  iova      = 0;
    uint64_t                  iovaBytes = 0;
    uint32_t                  cbMask    = 0;
    uint32_t                  poolId    = 0;
    size_t                    bytes     = 0;
};

struct SmmuPtSlot {
    IOBufferMemoryDescriptor *desc = nullptr;
    IOMemoryMap              *map  = nullptr;
    void                     *va   = nullptr;
    uint64_t                  pa   = 0;
    bool                      used = false;
};

struct StreamHwWorkspace {
    DmaBuf   scratch{};
    DmaBuf   tp10[QCOM_CAM_TP10_RING_SLOTS]{};
    uint32_t tp10_slots = 0u;
    DmaBuf   tnr[2]{};
    uint32_t tnr_slots = 0u;
    DmaBuf   bps_tp10{};
    DmaBuf   cdm[QCOM_CAM_CDM_PING_PONG]{};
    DmaBuf   cdm_sec[QCOM_CAM_CDM_PING_PONG]{};
    DmaBuf   lut{};
    DmaBuf   stats{};
    DmaBuf   icp_work{};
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
    IOLock           *boardLock = nullptr;
    IOLock           *hwLock = nullptr;
    IOLock           *cciLock[2]{};
    IOSimpleLock     *irqLock = nullptr;
    IOSimpleLock     *icpLock = nullptr;
    MmioRegion        reg[QCOM_CAM_REG_COUNT]{};
    MmioRegion        cmdDb{};
    DmaBuf            icpHfiUncached{}; /* 7 MiB CB_ICP 0xC000_0000 fw_uncached (SECHEAP/QTBL/Q0/Q1/Q2/SFR) */
    uint64_t          icpPilPa    = 0ull; /* TZ-loaded &camera_mem PA (0x9B300000 on fuxi) */
    uint32_t          icpPilBytes = 0u;   /* TZ-loaded &camera_mem size (<= 8 MiB) */
    QcomCamIcpMemMap  icpMem{};
    QcomCamIcpPilOps  icpPil{};
    QcomCamSmmuMemOps smmuMem{};
    bool              icpHfiMapped = false;
    bool              mmRailHeld  = false;
    bool              gyroDemanded = false;

    SmmuPtSlot        ptSlots[kMaxSmmuPtSlots]{};
    StreamHwWorkspace hwWork[QCOM_CAM_ACTIVE_STREAMS]{};
    StreamDmaPool     streamDma[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile size_t   totalDmaBytes = 0u;
    QcomCamPipeline   pipe{};
    uint32_t          irqIntid[kCamSpiCount]{};
    bool              irqAttached[kCamSpiCount]{};
    bool              irqsAttached = false;
    volatile int32_t  hwPowered    = 0;
    bool              initialized  = false;
    QcomCamFlashMode  flashMode[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t flashStrobeActive[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t flashSequence[QCOM_CAM_ACTIVE_STREAMS]{}; /* LEDs of a flash capture are on */
    uint64_t          flashStrobeCookie[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              flashRestoreTorch[QCOM_CAM_ACTIVE_STREAMS]{};
    bool              flashRestoreOisValid[QCOM_CAM_ACTIVE_STREAMS]{};
    QcomCamOisMode    flashRestoreOis[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t frameSeq[QCOM_CAM_ACTIVE_STREAMS]{};
    volatile uint32_t pdSeq[QCOM_CAM_ACTIVE_STREAMS]{};

    /* Single RT hardware completion worker thread (ZERO CPU pixel math!) */
    volatile int32_t  workerStarted = 0;
    volatile int32_t  workerStop    = 0;
    volatile int32_t  workerAlive   = 0;
    volatile uint32_t workerSeq     = 0u;
    /* Focus thread: the phase correlation of a frame, off the hardware thread */
    volatile uint32_t afSeq         = 0u;
    volatile int32_t  afStop        = 0;
    volatile int32_t  afAlive       = 0;

    /* External completion callback (e.g. FuxiAppleH16CamIn zero-copy bridge) */
    QcomCamHwDoneFn   extDoneCb  = nullptr;
    void             *extDoneCtx = nullptr;

    /* Hard-ISR hit counters per SPI class (csid, vfe, cdm, icp) */
    volatile uint32_t isrKindCnt[4]{};
    bool              firstStartTraceDone = false;
    volatile int32_t  firstStartTraceActive = 0;

    /* JPEG encoder core. One request at a time, under boardLock. */
    IOSimpleLock     *jpegLock     = nullptr; /* the core's registers against its interrupt */
    DmaBuf            jpegOut{};
    bool              jpegIrqTried = false;
    bool              jpegIrq      = false;
    bool              jpegOn       = false;   /* clocked, under jpegLock */
    uint32_t          jpegStatus   = 0u;      /* interrupt bits since the last step, under jpegLock */
    uint32_t          jpegBytes    = 0u;
    volatile uint32_t jpegSeq      = 0u;
    volatile uint32_t jpegEnabled  = 0u;
    uint32_t          jpegDone     = 0u;
    uint32_t          jpegFailed   = 0u;
    uint32_t          jpegLastErr  = 0u;
    uint32_t          jpegLastIrq  = 0u;
    uint32_t          jpegLastSize = 0u;
    uint32_t          jpegCoreUs   = 0u;      /* of the last frame: the core, and the whole request */
    uint32_t          jpegTotalUs  = 0u;
    uint32_t          jpegMaxUs    = 0u;
};

CameraBridge gCam;
uint32_t gTorchLevel = 0u;

inline size_t align4k(size_t n)
{
    return (n + 4095u) & ~static_cast<size_t>(4095u);
}

inline size_t align16k(size_t n)
{
    return (n + 16383u) & ~static_cast<size_t>(16383u);
}

inline uint32_t align64(uint32_t n)
{
    return (n + 63u) & ~63u;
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

void dmaWriteBarrier(void *)
{
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb oshst" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

void dmaReadBarrier(void *)
{
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb oshld" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

uint64_t icpLockIrqSave(void *ctx)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && b->icpLock) {
        return static_cast<uint64_t>(IOSimpleLockLockDisableInterrupt(b->icpLock));
    }
    return 0ull;
}

void icpUnlockIrqRestore(void *ctx, uint64_t flags)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (b && b->icpLock) {
        IOSimpleLockUnlockEnableInterrupt(b->icpLock, static_cast<IOInterruptState>(flags));
    }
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

#ifdef QCOM_CAM_HOST_STUB
extern "C" void qcom_cam_host_mmio_write_hook(uint32_t region, uint32_t off, uint32_t val) __attribute__((weak_import));
#endif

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
#ifdef QCOM_CAM_HOST_STUB
    if (&qcom_cam_host_mmio_write_hook != nullptr) {
        qcom_cam_host_mmio_write_hook(region, off, val);
    }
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

/* The interconnect framework of the board package. The rail client is held on every path that votes, so -ENODEV means that the
 * framework is off (fuxi-icc=0). */
int opsSetBw(uint32_t port, uint64_t ab, uint64_t ib)
{
    if (&fuxi_camera_set_bw == nullptr) return QCOM_CAM_BW_DIRECT;
    const int rc = fuxi_camera_set_bw(port, ab, ib);
    return rc == -19 /* ENODEV */ ? QCOM_CAM_BW_DIRECT : rc;
}

inline uint64_t smmuPageMask()
{
    const uint32_t oas = gCam.pipe.smmu.oas_bits;
    if (oas == 36u) return kDmaMask36Page;
    if (oas >= 32u && oas < 40u) {
        return ((1ull << oas) - 1ull) & ~QCOM_CAM_SMMU_PAGE_MASK;
    }
    return kDmaMask40Page;
}

inline void setProbeStage(int32_t stage)
{
    __atomic_store_n(&native_camera_stats[0], stage, __ATOMIC_RELEASE);
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
    __asm__ volatile("dsb sy" ::: "memory");
#endif
}

void onProbeHwStage(void *, int stage)
{
    setProbeStage(static_cast<int32_t>(stage));
}

void opsTraceStep(void *ctx, uint32_t step, uint32_t a, uint32_t b)
{
    auto *br = static_cast<CameraBridge *>(ctx);
    if (!br || __atomic_load_n(&br->firstStartTraceActive, __ATOMIC_ACQUIRE) == 0) return;
    IOLog("[fuxi-cam-step] s=%u a=%#x b=%#x\n", step, a, b);
#if !defined(QCOM_CAM_HOST_STUB)
    if (&boot_log_flush_now != nullptr) {
        boot_log_flush_now();
    }
#endif
}

/* ---- Real QcomCamSmmuMemOps (4 KiB contiguous page-table pages + dc civac + dsb sy) ---- */
int smmuAllocPtPage(void *, void **out_va, uint64_t *out_pa)
{
    if (!out_va || !out_pa) return -1;
    uint32_t free_idx = kMaxSmmuPtSlots;
    for (uint32_t i = 0u; i < kMaxSmmuPtSlots; i++) {
        if (!gCam.ptSlots[i].used) {
            free_idx = i;
            break;
        }
    }
    if (free_idx >= kMaxSmmuPtSlots) return -2;

    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous);
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, opts, QCOM_CAM_SMMU_PAGE_SIZE, smmuPageMask());
    if (!desc) return -3;
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return -4;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = desc->getPhysicalSegment(0u, &segLen, static_cast<IOOptionBits>(kIOMemoryMapperNone));
    if (!pa || (pa & QCOM_CAM_SMMU_PAGE_MASK) != 0ull || segLen < QCOM_CAM_SMMU_PAGE_SIZE) {
        desc->complete();
        desc->release();
        return -5;
    }
    IOMemoryMap *map = desc->createMappingInTask(kernel_task, 0u, static_cast<IOOptionBits>(kIOMapAnywhere));
    if (!map) {
        desc->complete();
        desc->release();
        return -6;
    }
    void *va = reinterpret_cast<void *>(map->getVirtualAddress());
    if (!va) {
        map->release();
        desc->complete();
        desc->release();
        return -7;
    }
    memset(va, 0, QCOM_CAM_SMMU_PAGE_SIZE);
    dcacheCleanInv(va, QCOM_CAM_SMMU_PAGE_SIZE);

    gCam.ptSlots[free_idx].desc = desc;
    gCam.ptSlots[free_idx].map  = map;
    gCam.ptSlots[free_idx].va   = va;
    gCam.ptSlots[free_idx].pa   = static_cast<uint64_t>(pa);
    gCam.ptSlots[free_idx].used = true;
    *out_va = va;
    *out_pa = static_cast<uint64_t>(pa);
    return 0;
}

void smmuFreePtPage(void *, void *va, uint64_t pa)
{
    for (uint32_t i = 0u; i < kMaxSmmuPtSlots; i++) {
        if (gCam.ptSlots[i].used && gCam.ptSlots[i].va == va && gCam.ptSlots[i].pa == pa) {
            if (gCam.ptSlots[i].map) gCam.ptSlots[i].map->release();
            if (gCam.ptSlots[i].desc) {
                gCam.ptSlots[i].desc->complete();
                gCam.ptSlots[i].desc->release();
            }
            gCam.ptSlots[i] = SmmuPtSlot{};
            return;
        }
    }
}

void smmuCleanPtPage(void *, void *va, uint64_t, size_t len)
{
    dcacheCleanInv(va, len);
}

/* ---- ICP v2 TZ PIL Bridge -> UniXNU-fuxi weak hooks (camera_region@9b300000, PAS_ID=0x21) ---- */
int icpLoadAndAuthPil(void *, uint32_t pas_id, uint64_t, uint32_t)
{
    (void)pas_id;
    if (&fuxi_cam_load_icp_pil == nullptr) return -1;
    uint64_t fw_pa = 0ull;
    uint32_t fw_bytes = 0u;
    const int rc = fuxi_cam_load_icp_pil(&fw_pa, &fw_bytes);
    if (rc == 0) {
        gCam.icpPilPa    = fw_pa;
        gCam.icpPilBytes = fw_bytes;
    }
    return rc;
}

int icpShutdownPil(void *, uint32_t)
{
    if (&fuxi_cam_shutdown_icp_pil != nullptr) {
        fuxi_cam_shutdown_icp_pil();
    }
    gCam.icpPilPa    = 0ull;
    gCam.icpPilBytes = 0u;
    return 0;
}

uint64_t opsQtimerTicks(void *) { return qcom_camera_qtimer_ticks(); }

/* LEDs of a flash capture. The controller ends every strobe by its own timer and by the watchdog of its driver, also when
 * nobody turns it off; stopping the stream does too. */
void flashSequenceOff(uint32_t stream_idx)
{
    if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    if (__atomic_exchange_n(&gCam.flashSequence[stream_idx], 0u, __ATOMIC_ACQ_REL) == 0u) return;
    if (&qcom_pmic_flash_strobe_end != nullptr) (void)qcom_pmic_flash_strobe_end(gCam.flashMode[stream_idx] == QCOM_CAM_FLASH_TORCH);
}

int opsFlashLed(uint32_t stream_idx, uint32_t ma, uint32_t ms)
{
    if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    if (ma == 0u) {
        flashSequenceOff(stream_idx);
        return 0;
    }
    if (&qcom_pmic_flash_strobe == nullptr || &qcom_pmic_flash_strobe_end == nullptr ||
        &qcom_pmic_flash_available == nullptr || !qcom_pmic_flash_available()) {
        return -19;
    }
    __atomic_store_n(&gCam.flashSequence[stream_idx], 1u, __ATOMIC_RELEASE);
    const int rc = qcom_pmic_flash_strobe(ma, ms);
    if (rc != 0) flashSequenceOff(stream_idx);
    return rc;
}

int icpSetGdscHwMode(void *ctx, uint32_t core_mask, int hw_mode)
{
    auto *b = static_cast<CameraBridge *>(ctx);
    if (!b) return -1;
    return qcom_cam_hw_set_gdsc_hw_mode(&b->pipe.ops, core_mask, hw_mode);
}

/* ---- 400 Hz QSH Gyro Bridge -> UniXNU-fuxi QcomQshSensors weak hook ---- */
uint32_t readQshGyroWindow(void *, uint64_t t_start, uint64_t t_end,
                           QcomCamGyroSample *out_samples, uint32_t max_samples)
{
    if (&qcom_qsh_gyro_read_window == nullptr || !out_samples || max_samples == 0u) return 0u;
    return qcom_qsh_gyro_read_window(t_start, t_end, out_samples, max_samples);
}

void flashSetTorchOn(uint32_t ch_ma);
void flashSetOff();

void endAsyncStillFlash(uint32_t stream_idx)
{
    if (stream_idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    if (__atomic_exchange_n(&gCam.flashStrobeActive[stream_idx], 0u, __ATOMIC_ACQ_REL) == 0u) {
        return;
    }
    const bool restoreTorch = gCam.flashRestoreTorch[stream_idx];
    gCam.flashStrobeCookie[stream_idx] = 0ull;
    gCam.flashRestoreTorch[stream_idx] = false;
    if (&qcom_pmic_flash_strobe_end != nullptr) {
        (void)qcom_pmic_flash_strobe_end(restoreTorch);
    } else if (restoreTorch) {
        flashSetTorchOn(kTorchMaPerChan);
    } else {
        flashSetOff();
    }
    if (gCam.flashRestoreOisValid[stream_idx]) {
        const QcomCamOisMode prevOis = gCam.flashRestoreOis[stream_idx];
        gCam.flashRestoreOisValid[stream_idx] = false;
        if (gCam.streamLock[stream_idx]) {
            IOLockLock(gCam.streamLock[stream_idx]);
            (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, stream_idx, prevOis);
            IOLockUnlock(gCam.streamLock[stream_idx]);
        }
    }
}

/* ---- Hardware Zero-Copy Completion Dispatch -> FuxiAppleH16CamIn ---- */
void onPipelineHwDone(void *, uint32_t stream_idx, const QcomCamZeroCopyTarget *target, int status)
{
    if (stream_idx < QCOM_CAM_ACTIVE_STREAMS) {
        if (__atomic_load_n(&gCam.flashStrobeActive[stream_idx], __ATOMIC_ACQUIRE) != 0u && target &&
            (target->is_still != 0u ||
             (gCam.flashStrobeCookie[stream_idx] != 0ull &&
              target->job_cookie == gCam.flashStrobeCookie[stream_idx]))) {
            endAsyncStillFlash(stream_idx);
        }
        __atomic_fetch_add(&gCam.frameSeq[stream_idx], 1u, __ATOMIC_RELEASE);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.frameSeq[stream_idx])));
    }
    QcomCamHwDoneFn cb = nullptr;
    void *ctx = nullptr;
    if (gCam.irqLock) {
        IOInterruptState st = IOSimpleLockLockDisableInterrupt(gCam.irqLock);
        cb  = gCam.extDoneCb;
        ctx = gCam.extDoneCtx;
        IOSimpleLockUnlockEnableInterrupt(gCam.irqLock, st);
    }
    if (cb) {
        cb(ctx, stream_idx, target, status);
    }
}

bool allocAllLocks()
{
    gCam.boardLock  = IOLockAlloc();
    gCam.hwLock     = IOLockAlloc();
    gCam.cciLock[0] = IOLockAlloc();
    gCam.cciLock[1] = IOLockAlloc();
    gCam.irqLock    = IOSimpleLockAlloc();
    gCam.icpLock    = IOSimpleLockAlloc();
    gCam.jpegLock   = IOSimpleLockAlloc();
    bool ok = (gCam.boardLock != nullptr && gCam.hwLock != nullptr &&
               gCam.cciLock[0] != nullptr && gCam.cciLock[1] != nullptr &&
               gCam.irqLock != nullptr && gCam.icpLock != nullptr && gCam.jpegLock != nullptr);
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
    if (gCam.boardLock) {
        IOLockFree(gCam.boardLock);
        gCam.boardLock = nullptr;
    }
    if (gCam.hwLock) {
        IOLockFree(gCam.hwLock);
        gCam.hwLock = nullptr;
    }
    if (gCam.irqLock) {
        IOSimpleLockFree(gCam.irqLock);
        gCam.irqLock = nullptr;
    }
    if (gCam.icpLock) {
        IOSimpleLockFree(gCam.icpLock);
        gCam.icpLock = nullptr;
    }
    if (gCam.jpegLock) {
        IOSimpleLockFree(gCam.jpegLock);
        gCam.jpegLock = nullptr;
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

bool mapAllHardware()
{
    for (uint32_t r = 0u; r < QCOM_CAM_REG_COUNT; r++) {
        uint64_t pa = 0ull;
        uint32_t sz = 0u;
        if (qcom_cam_hw_region_info(r, &pa, &sz) != 0) return false;
        if (!mapRegion(gCam.reg[r], pa, sz)) return false;
    }
    return mapRegion(gCam.cmdDb, SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
}

void unmapAllHardware()
{
    for (uint32_t i = 0u; i < QCOM_CAM_REG_COUNT; i++) unmapRegion(gCam.reg[i]);
    unmapRegion(gCam.cmdDb);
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

bool allocDmaBuf(DmaBuf &d, size_t bytes, uint64_t physMask = kDmaMask40Page, IOOptionBits mapCacheOpt = 0u)
{
    const size_t sz = align4k(bytes);
    if (sz == 0u || !tryReserveDmaBudget(sz)) return false;
    /* When a non-default cache mode (kIOMapWriteCombineCache) is requested, pass inTask=nullptr
     * with kIOMemoryMapperNone (matching Adreno740/NativeAdrenoMemory.cpp) so XNU does not create
     * an internal WB-cached kernel mapping that aliases our Normal-NC view. */
    const task_t allocTask  = (mapCacheOpt != 0u) ? nullptr : kernel_task;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous) |
                              ((mapCacheOpt != 0u) ? static_cast<IOOptionBits>(kIOMemoryMapperNone) : 0u) |
                              mapCacheOpt;
    d.desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(allocTask, opts, sz, physMask);
    if (!d.desc) {
        releaseDmaBudget(sz);
        return false;
    }
    if (d.desc->prepare() != kIOReturnSuccess) {
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }
    IOByteCount segLen = 0u;
    const addr64_t pa = d.desc->getPhysicalSegment(0u, &segLen, static_cast<IOOptionBits>(kIOMemoryMapperNone));
    if (!pa || (pa & 0xFFull) != 0ull || segLen < sz || pa + sz > VFE780_MAX_PA) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }
    d.map = d.desc->createMappingInTask(kernel_task, 0u, static_cast<IOOptionBits>(kIOMapAnywhere) | mapCacheOpt);
    if (!d.map) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }
    d.va    = reinterpret_cast<uint8_t *>(d.map->getVirtualAddress());
    d.pa    = static_cast<uint64_t>(pa);
    d.bytes = sz;
    if (!d.va) {
        d.map->release();
        d.map = nullptr;
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        d.pa = 0ull;
        d.bytes = 0u;
        releaseDmaBudget(sz);
        return false;
    }
    if (mapCacheOpt != 0u) {
        /* Evict any stale WB-cacheable lines from the physical page allocator before writing through
         * the Normal-NC (WC) mapping, then zero with explicit 32-bit stores (never DC ZVA!) + dsb sy. */
        dcacheCleanInv(d.va, sz);
        volatile uint32_t *wp = reinterpret_cast<volatile uint32_t *>(d.va);
        const size_t nwords = sz / sizeof(uint32_t);
        for (size_t i = 0u; i < nwords; i++) wp[i] = 0u;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
        __asm__ volatile("dsb sy" ::: "memory");
#else
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    } else {
        memset(d.va, 0, sz);
        dcacheCleanInv(d.va, sz);
    }
    return true;
}

bool allocMappedDmaBuf(DmaBuf &d, size_t bytes, uint32_t cbMask, uint32_t poolId,
                       QcomCamSmmuMemAttr attr, IOOptionBits mapCacheOpt = 0u)
{
    const size_t sz = align4k(bytes);
    if (sz == 0u) return false;

    /* Small buffers (<= 64 KiB, e.g. RT-CDM command lists, LUTs) use single contiguous allocation;
     * large SMMU-mapped buffers (TP10/TNR/scratch/stats/icp_work) use scatter-gather pages so
     * runtime fragmentation never fails vm_page_find_contiguous while SMMU provides contiguous IOVA. */
    if (sz <= 65536u) {
        if (!allocDmaBuf(d, sz, smmuPageMask(), mapCacheOpt)) return false;
        QcomCamSmmuSgSeg seg{ d.pa, static_cast<uint64_t>(d.bytes) };
        uint64_t iova = 0ull, mapped = 0ull;
        if (qcom_cam_smmu_map_sg_shared(&gCam.pipe.smmu, cbMask, poolId, &seg, 1u,
                                        attr, QCOM_CAM_SMMU_PERM_RW, &iova, &mapped) != QCOM_CAM_SMMU_OK) {
            if (d.map)  { d.map->release(); d.map = nullptr; }
            if (d.desc) { d.desc->complete(); d.desc->release(); d.desc = nullptr; }
            releaseDmaBudget(d.bytes);
            d = DmaBuf{};
            return false;
        }
        d.iova      = iova;
        d.iovaBytes = mapped;
        d.cbMask    = cbMask;
        d.poolId    = poolId;
        return true;
    }

    if (!tryReserveDmaBudget(sz)) return false;
    const task_t allocTask  = (mapCacheOpt != 0u) ? nullptr : kernel_task;
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              ((mapCacheOpt != 0u) ? static_cast<IOOptionBits>(kIOMemoryMapperNone) : 0u) |
                              mapCacheOpt;
    d.desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(allocTask, opts, sz, smmuPageMask());
    if (!d.desc) {
        releaseDmaBudget(sz);
        return false;
    }
    if (d.desc->prepare() != kIOReturnSuccess) {
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }

    const size_t maxSegs = (sz / QCOM_CAM_SMMU_PAGE_SIZE) + 1u;
    auto *segs = static_cast<QcomCamSmmuSgSeg *>(IOMallocData(maxSegs * sizeof(QcomCamSmmuSgSeg)));
    if (!segs) {
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }

    const uint64_t paLimit = (gCam.pipe.smmu.oas_bits >= 64u) ? UINT64_MAX : (1ull << gCam.pipe.smmu.oas_bits);
    size_t segCnt = 0u;
    IOByteCount off = 0u;
    bool sgOk = true;
    while (off < sz) {
        IOByteCount segLen = 0u;
        const addr64_t segPa = d.desc->getPhysicalSegment(off, &segLen, static_cast<IOOptionBits>(kIOMemoryMapperNone));
        if (!segPa || segLen == 0u || ((segPa | segLen) & QCOM_CAM_SMMU_PAGE_MASK) != 0ull ||
            segPa >= paLimit || segLen > paLimit - segPa) {
            sgOk = false;
            break;
        }
        if (segLen > sz - off) segLen = sz - off;
        if (segCnt > 0u && segs[segCnt - 1u].pa + segs[segCnt - 1u].len == static_cast<uint64_t>(segPa)) {
            segs[segCnt - 1u].len += static_cast<uint64_t>(segLen);
        } else {
            if (segCnt >= maxSegs) { sgOk = false; break; }
            segs[segCnt].pa  = static_cast<uint64_t>(segPa);
            segs[segCnt].len = static_cast<uint64_t>(segLen);
            segCnt++;
        }
        off += segLen;
    }
    if (!sgOk || segCnt == 0u || off != sz) {
        IOFreeData(segs, maxSegs * sizeof(QcomCamSmmuSgSeg));
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }

    d.map = d.desc->createMappingInTask(kernel_task, 0u, static_cast<IOOptionBits>(kIOMapAnywhere) | mapCacheOpt);
    if (!d.map) {
        IOFreeData(segs, maxSegs * sizeof(QcomCamSmmuSgSeg));
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        return false;
    }
    d.va    = reinterpret_cast<uint8_t *>(d.map->getVirtualAddress());
    d.pa    = segs[0].pa;
    d.bytes = sz;
    if (!d.va) {
        IOFreeData(segs, maxSegs * sizeof(QcomCamSmmuSgSeg));
        d.map->release();
        d.map = nullptr;
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        d = DmaBuf{};
        return false;
    }
    if (mapCacheOpt != 0u) {
        dcacheCleanInv(d.va, sz);
        volatile uint32_t *wp = reinterpret_cast<volatile uint32_t *>(d.va);
        const size_t nwords = sz / sizeof(uint32_t);
        for (size_t i = 0u; i < nwords; i++) wp[i] = 0u;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
        __asm__ volatile("dsb sy" ::: "memory");
#else
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
    } else {
        memset(d.va, 0, sz);
        dcacheCleanInv(d.va, sz);
    }

    uint64_t iova = 0ull, mapped = 0ull;
    const int mrc = qcom_cam_smmu_map_sg_shared(&gCam.pipe.smmu, cbMask, poolId, segs, segCnt,
                                                attr, QCOM_CAM_SMMU_PERM_RW, &iova, &mapped);
    IOFreeData(segs, maxSegs * sizeof(QcomCamSmmuSgSeg));
    if (mrc != QCOM_CAM_SMMU_OK) {
        d.map->release();
        d.map = nullptr;
        d.desc->complete();
        d.desc->release();
        d.desc = nullptr;
        releaseDmaBudget(sz);
        d = DmaBuf{};
        return false;
    }
    d.iova      = iova;
    d.iovaBytes = mapped;
    d.cbMask    = cbMask;
    d.poolId    = poolId;
    return true;
}

void freeDmaBuf(DmaBuf &d)
{
    if (d.iova != 0ull && d.iovaBytes != 0ull && d.cbMask != 0u && gCam.pipe.smmu_ready) {
        (void)qcom_cam_smmu_unmap_and_free(&gCam.pipe.smmu, d.cbMask, d.poolId, d.iova, d.iovaBytes);
    }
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
    d = DmaBuf{};
    if (sz > 0u) {
        releaseDmaBudget(sz);
    }
}

void freeStreamHwWorkspace(uint32_t idx)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    StreamHwWorkspace &w = gCam.hwWork[idx];
    freeDmaBuf(w.scratch);
    for (uint32_t i = 0u; i < QCOM_CAM_TP10_RING_SLOTS; i++) freeDmaBuf(w.tp10[i]);
    w.tp10_slots = 0u;
    for (uint32_t i = 0u; i < 2u; i++) freeDmaBuf(w.tnr[i]);
    w.tnr_slots = 0u;
    freeDmaBuf(w.bps_tp10);
    for (uint32_t i = 0u; i < QCOM_CAM_CDM_PING_PONG; i++) {
        freeDmaBuf(w.cdm[i]);
        freeDmaBuf(w.cdm_sec[i]);
    }
    freeDmaBuf(w.lut);
    freeDmaBuf(w.stats);
    freeDmaBuf(w.icp_work);
}

bool ensureBpsTp10AllocatedLocked(uint32_t idx, const QcomCamSensorModeDesc *m)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS || !m || !gCam.pipe.smmu_ready) return false;
    StreamHwWorkspace &w = gCam.hwWork[idx];
    if (w.bps_tp10.iova != 0ull) {
        gCam.pipe.streams[idx].hw.bufs.bps_tp10_iova  = w.bps_tp10.iova;
        gCam.pipe.streams[idx].hw.bufs.bps_tp10_bytes = static_cast<uint32_t>(w.bps_tp10.bytes);
        return true;
    }
    QcomCamIfe780UbwcLayout lay{};
    if (qcom_cam_ife780_calc_ubwc_planes(IFE780_FMT_UBWC_TP10, m->raw_width, m->raw_height, 0u, &lay) != 0 ||
        lay.total_bytes == 0u) {
        return false;
    }
    const size_t tp_sz = align16k(lay.total_bytes);
    if (!allocMappedDmaBuf(w.bps_tp10, tp_sz,
                           QCOM_CAM_SMMU_CB_MASK_ICP,
                           QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
        return false;
    }
    gCam.pipe.streams[idx].hw.bufs.bps_tp10_iova  = w.bps_tp10.iova;
    gCam.pipe.streams[idx].hw.bufs.bps_tp10_bytes = static_cast<uint32_t>(tp_sz);
    return true;
}

bool allocAndAttachHwWorkspace(uint32_t idx, const QcomCamSensorModeDesc *m)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS || !m || !gCam.pipe.smmu_ready) return false;
    freeStreamHwWorkspace(idx);

    StreamHwWorkspace &w = gCam.hwWork[idx];
    QcomCamStreamHwBuffers bufs{};

    /* 1. Reusable scratch sink (WB-IS, CB_IFE | CB_ICP): IFE MNDS23 scales down to <= 1920x1080 on empty queue */
    const uint32_t sw = (m->raw_width > 1920u) ? 1920u : (m->raw_width & ~1u);
    const uint32_t sh = (m->raw_height > 1080u) ? 1080u : (m->raw_height & ~1u);
    const uint32_t s_str = align64(sw);
    const size_t y_bytes = static_cast<size_t>(s_str) * static_cast<size_t>(sh);
    const size_t uv_off  = align4k(y_bytes);
    const size_t scr_sz  = align16k(uv_off + static_cast<size_t>(s_str) * static_cast<size_t>(sh / 2u));
    if (!allocMappedDmaBuf(w.scratch, scr_sz,
                           QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                           QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
        freeStreamHwWorkspace(idx);
        return false;
    }
    bufs.scratch_y_iova  = w.scratch.iova;
    bufs.scratch_uv_iova = w.scratch.iova + uv_off;
    bufs.scratch_stride  = s_str;
    bufs.scratch_w       = sw;
    bufs.scratch_h       = sh;

    /* 2. Ping-pong RT-CDM 2.1 command buffers (CB_CDM, Normal NC/WC + NC-OS, 32-bit)
     *    Matching CPU WC and SMMU NC-OS prevents stale D-cache reads before BL_FIFO_STORE. */
    const uint64_t mode_fps = m->max_fps ? m->max_fps : 30ull;
    const uint64_t eff_rate = (((uint64_t)m->raw_width * (uint64_t)m->raw_height * mode_fps) * 115ull) / 100ull;
    const bool need_dual = (m->raw_width > IFE780_DUAL_TRIGGER_MAX_W || eff_rate > IFE780_MAX_CLK_HZ);
    for (uint32_t b = 0u; b < QCOM_CAM_CDM_PING_PONG; b++) {
        if (!allocMappedDmaBuf(w.cdm[b], kCdmBufBytes, QCOM_CAM_SMMU_CB_MASK_CDM,
                               QCOM_CAM_SMMU_POOL_CDM_IO, QCOM_CAM_SMMU_MEM_NC_OS,
                               static_cast<IOOptionBits>(kIOMapWriteCombineCache))) {
            freeStreamHwWorkspace(idx);
            return false;
        }
        bufs.cdm_va[b]   = reinterpret_cast<uint32_t *>(w.cdm[b].va);
        bufs.cdm_iova[b] = static_cast<uint32_t>(w.cdm[b].iova);
        if (need_dual) {
            if (!allocMappedDmaBuf(w.cdm_sec[b], kCdmBufBytes, QCOM_CAM_SMMU_CB_MASK_CDM,
                                   QCOM_CAM_SMMU_POOL_CDM_IO, QCOM_CAM_SMMU_MEM_NC_OS,
                                   static_cast<IOOptionBits>(kIOMapWriteCombineCache))) {
                freeStreamHwWorkspace(idx);
                return false;
            }
            bufs.cdm_sec_va[b]   = reinterpret_cast<uint32_t *>(w.cdm_sec[b].va);
            bufs.cdm_sec_iova[b] = static_cast<uint32_t>(w.cdm_sec[b].iova);
        }
    }
    bufs.cdm_cap_words = kCdmBufBytes / 4u;

    /* 3. DMI LUT slab shared across CB_CDM (IFE RT-CDM) and CB_ICP (IPE/BPS embedded CDM).
     *    16 KiB write-once/rarely-updated slab: Normal NC/WC + NC-OS avoids stale WB lines. */
    if (!allocMappedDmaBuf(w.lut, QCOM_CAM_LUT_SLAB_BYTES,
                           QCOM_CAM_SMMU_CB_MASK_CDM | QCOM_CAM_SMMU_CB_MASK_ICP,
                           QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_NC_OS,
                           static_cast<IOOptionBits>(kIOMapWriteCombineCache))) {
        freeStreamHwWorkspace(idx);
        return false;
    }
    bufs.lut_va    = reinterpret_cast<uint32_t *>(w.lut.va);
    bufs.lut_iova  = static_cast<uint32_t>(w.lut.iova);
    bufs.lut_bytes = QCOM_CAM_LUT_SLAB_BYTES;

    /* 4. Hardware 3A/AFD/CAF10/LTM/FD stats slab shared across CB_IFE and CB_ICP (WB-IS) */
    if (!allocMappedDmaBuf(w.stats, QCOM_CAM_STATS_SLAB_BYTES,
                           QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                           QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
        freeStreamHwWorkspace(idx);
        return false;
    }
    bufs.stats_va    = w.stats.va;
    bufs.stats_iova  = w.stats.iova;
    bufs.stats_bytes = QCOM_CAM_STATS_SLAB_BYTES;

    /* 5. Path A / Path C: 4-slot UBWC 4.0 TP10 ring + dedicated non-aliased TNR ring + ICP workspace */
    if (gCam.pipe.icp_ready && m->max_fps < 120u) {
        uint32_t full_active = 0u;
        for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
            if (i != idx && __atomic_load_n(&gCam.pipe.streams[i].streaming, __ATOMIC_ACQUIRE) != 0 &&
                !gCam.pipe.streams[i].hw.route.is_lite) {
                full_active++;
            }
        }
        QcomCamIfe780UbwcLayout lay{};
        if (qcom_cam_ife780_calc_ubwc_planes(IFE780_FMT_UBWC_TP10, m->raw_width, m->raw_height, 0u, &lay) == 0 &&
            lay.total_bytes > 0u) {
            const size_t tp_sz = align16k(lay.total_bytes);
            if (full_active < 3u) {
                uint32_t allocated = 0u;
                for (uint32_t s = 0u; s < QCOM_CAM_TP10_RING_SLOTS; s++) {
                    if (allocMappedDmaBuf(w.tp10[s], tp_sz,
                                          QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                                          QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
                        bufs.tp10_iova[s] = w.tp10[s].iova;
                        allocated++;
                    } else {
                        break;
                    }
                }
                w.tp10_slots         = allocated;
                bufs.tp10_slots      = allocated;
                bufs.tp10_slot_bytes = static_cast<uint32_t>(tp_sz);

                /* Scratch buffer of the still handle. */
                if (allocMappedDmaBuf(w.tnr[0], tp_sz,
                                      QCOM_CAM_SMMU_CB_MASK_ICP,
                                      QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
                    bufs.tnr_iova[0]    = w.tnr[0].iova;
                    bufs.tnr_slot_bytes = static_cast<uint32_t>(tp_sz);
                    bufs.tnr_slots      = 1u;
                    w.tnr_slots         = 1u;
                }
            } else {
                /* 4th concurrent camera routes to IFE_LITE (Path C): only allocate dedicated BPS TP10 */
                if (allocMappedDmaBuf(w.bps_tp10, tp_sz,
                                      QCOM_CAM_SMMU_CB_MASK_ICP,
                                      QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
                    bufs.bps_tp10_iova  = w.bps_tp10.iova;
                    bufs.bps_tp10_bytes = static_cast<uint32_t>(tp_sz);
                }
            }
        }

        /* Map ICP workspace (IPE/BPS ConfigIO, FrameProcess, IQ, striping, embedded CDM arrays) as
         * Normal-NC/WC + NC_OS matching icpHfiUncached/cdm/lut so Xtensa never reads stale WB lines! */
        if (allocMappedDmaBuf(w.icp_work, QCOM_CAM_ICP_WORK_SLAB_BYTES,
                              QCOM_CAM_SMMU_CB_MASK_ICP,
                              QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_NC_OS,
                              static_cast<IOOptionBits>(kIOMapWriteCombineCache))) {
            bufs.icp_work_va    = w.icp_work.va;
            bufs.icp_work_iova  = static_cast<uint32_t>(w.icp_work.iova);
            bufs.icp_work_bytes = QCOM_CAM_ICP_WORK_SLAB_BYTES;
        }
        if (full_active < 3u && (bufs.tp10_slots < QCOM_CAM_TP10_RING_SLOTS || bufs.tnr_slots == 0u || !bufs.icp_work_va)) {
            IOLog("[fuxi-cam] st=%u %ux%u: no memory for the IPE path, tp10=%u/%u still=%u work=%u, %zu of %zu MiB in use\n",
                  idx, m->raw_width, m->raw_height, bufs.tp10_slots, QCOM_CAM_TP10_RING_SLOTS, bufs.tnr_slots,
                  bufs.icp_work_va ? 1u : 0u, __atomic_load_n(&gCam.totalDmaBytes, __ATOMIC_ACQUIRE) >> 20,
                  kMaxTotalCamDmaBytes >> 20);
        }
    }

    if (qcom_cam_pipeline_attach_hw_workspace(&gCam.pipe, idx, &bufs) != 0) {
        freeStreamHwWorkspace(idx);
        return false;
    }
    return true;
}

/* Drop the focus job of a stream before its PD ring goes. The caller holds the stream lock, which the
 * computation does not need. */
void cancelAfJob(uint32_t idx)
{
    volatile uint32_t *state = &gCam.pipe.af_jobs[idx].state;
    for (;;) {
        uint32_t cur = __atomic_load_n(state, __ATOMIC_ACQUIRE);
        if (cur == QCOM_CAM_AF_JOB_NONE) return;
        if (cur == QCOM_CAM_AF_JOB_COMPUTING) {
            IOSleep(1u);
        } else if (__atomic_compare_exchange_n(state, &cur, QCOM_CAM_AF_JOB_NONE, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return;
        }
    }
}

void freeStreamPool(uint32_t idx)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    cancelAfJob(idx);
    StreamDmaPool &pool = gCam.streamDma[idx];
    for (uint32_t i = 0u; i < QCOM_CAM_RAW_RING_SLOTS; i++) freeDmaBuf(pool.raw[i]);
    for (uint32_t i = 0u; i < QCOM_CAM_PD_RING_SLOTS; i++)  freeDmaBuf(pool.pd[i]);
    pool.raw_slots = 0u;
    pool.pd_slots  = 0u;
    pool.raw_bytes = 0u;
    pool.pd_bytes  = 0u;
}

/* PDAF ring for RDI1 (WM24): same CB_IFE | CB_ICP WB-IS mapping as the stats slab, so the CPU reads the
 * completed slot without cache maintenance. Without a ring the stream runs on CAF10 alone. */
bool allocAndAttachPdRing(uint32_t idx, const QcomCamSensorModeDesc *m)
{
    if (idx >= QCOM_CAM_ACTIVE_STREAMS || !m || !gCam.pipe.smmu_ready) return false;
    QcomCamPdModeInfo pm{};
    if (!qcom_cam_sensor_mode_pd_info(gCam.pipe.streams[idx].sensor_id, m, &pm)) return false;

    freeStreamPool(idx);
    StreamDmaPool &pool = gCam.streamDma[idx];
    uint8_t *vas[QCOM_CAM_PD_RING_SLOTS]{};
    uint64_t iovas[QCOM_CAM_PD_RING_SLOTS]{};
    const size_t sz = align16k(pm.pd_bytes);
    for (uint32_t i = 0u; i < QCOM_CAM_PD_RING_SLOTS; i++) {
        if (!allocMappedDmaBuf(pool.pd[i], sz,
                               QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                               QCOM_CAM_SMMU_POOL_SHARED_ICP, QCOM_CAM_SMMU_MEM_WB_IS)) {
            freeStreamPool(idx);
            return false;
        }
        vas[i]   = pool.pd[i].va;
        iovas[i] = pool.pd[i].iova;
    }
    pool.pd_slots = QCOM_CAM_PD_RING_SLOTS;
    pool.pd_bytes = sz;
    if (qcom_cam_pipeline_attach_pd_ring(&gCam.pipe, idx, vas, iovas, QCOM_CAM_PD_RING_SLOTS,
                                         static_cast<uint32_t>(sz)) != 0) {
        freeStreamPool(idx);
        return false;
    }
    return true;
}

uint32_t countActiveStreams()
{
    uint32_t n = 0u;
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (__atomic_load_n(&gCam.pipe.streams[i].streaming, __ATOMIC_ACQUIRE) != 0) n++;
    }
    return n;
}

void camSpiIsr(void *arg);

void ensureIcpBootedLocked()
{
    if (&fuxi_cam_load_icp_pil == nullptr || !gCam.pipe.smmu_ready) return;
    if (!gCam.icpHfiMapped) {
        opsTraceStep(&gCam, 20u, QCOM_CAM_SMMU_ICP_FW_SIZE, 0u);
        /* Map CB_ICP 0xC000_0000 fw_uncached (7 MiB) as ARM64 Normal Non-Cacheable (WC) matching
         * SMMU QCOM_CAM_SMMU_MEM_NC_OS (MAIR 0x44) with zero mismatched-attribute cache aliasing! */
        if (!allocDmaBuf(gCam.icpHfiUncached, QCOM_CAM_SMMU_ICP_FW_SIZE, smmuPageMask(),
                         static_cast<IOOptionBits>(kIOMapWriteCombineCache))) {
            return;
        }
        opsTraceStep(&gCam, 21u, static_cast<uint32_t>(gCam.icpHfiUncached.pa >> 12), 0u);
        if (qcom_cam_smmu_map_icp_fw(&gCam.pipe.smmu, gCam.icpHfiUncached.pa,
                                     QCOM_CAM_SMMU_ICP_FW_SIZE) == QCOM_CAM_SMMU_OK &&
            qcom_cam_smmu_map_icp_qdss(&gCam.pipe.smmu) == QCOM_CAM_SMMU_OK) {
            gCam.icpHfiMapped = true;
            qcom_cam_icp_mem_map_defaults(
                &gCam.icpMem,
                reinterpret_cast<QcomCamHfiQueueTable *>(gCam.icpHfiUncached.va + 0x100000u),
                reinterpret_cast<uint32_t *>(gCam.icpHfiUncached.va + 0x200000u),
                reinterpret_cast<uint32_t *>(gCam.icpHfiUncached.va + 0x300000u),
                reinterpret_cast<uint32_t *>(gCam.icpHfiUncached.va + 0x400000u),
                reinterpret_cast<QcomCamHfiSfrHdr *>(gCam.icpHfiUncached.va + 0x500000u));
            gCam.icpPil.ctx               = &gCam;
            gCam.icpPil.load_and_auth_pil = icpLoadAndAuthPil;
            gCam.icpPil.shutdown_pil      = icpShutdownPil;
            gCam.icpPil.set_gdsc_hw_mode  = icpSetGdscHwMode;
            gCam.icpPil.dma_wmb           = dmaWriteBarrier;
            gCam.icpPil.dma_rmb           = dmaReadBarrier;
            gCam.icpPil.lock_irqsave      = icpLockIrqSave;
            gCam.icpPil.unlock_irqrestore = icpUnlockIrqRestore;
        } else {
            freeDmaBuf(gCam.icpHfiUncached);
            return;
        }
    }
    if (gCam.icpHfiMapped && !gCam.pipe.icp_ready) {
        const int irc = qcom_cam_pipeline_boot_icp(&gCam.pipe, &gCam.icpPil, &gCam.icpMem, QCOM_CAM_CLK_SVS);
        IOLog("[fuxi-cam] icp boot rc=%d (%d) gp3=%u fw=%#x sys=%u sfr=%u\n",
              irc, gCam.pipe.icp_boot_rc, gCam.pipe.icp_gp3_last, gCam.pipe.icp.fw_version,
              static_cast<unsigned>(gCam.pipe.icp.sys_init_done), gCam.pipe.icp.sfr_last_len);
        const QcomCamHwFaultDiag &hf = gCam.pipe.hw_fault;
        if (irc != 0 && hf.icp_snap_valid) {
            IOLog("[fuxi-cam] icp diag ob=%#x/%#x h2i=%#x/%#x c50=%#x c54=%#x c80=%#x gp9=%#x q0=%u/%u q1=%u/%u q2=%u/%u icp_fsr=%#x syn=%#x far=%#llx recs=%u\n",
                  hf.icp_ob_status, hf.icp_ob_mask, hf.icp_h2i_status, hf.icp_h2i_imm,
                  hf.icp_c50_imm, hf.icp_c54_imm, hf.icp_c80_imm, hf.icp_gp9,
                  hf.icp_q_r[0], hf.icp_q_w[0], hf.icp_q_r[1], hf.icp_q_w[1],
                  hf.icp_q_r[2], hf.icp_q_w[2],
                  hf.smmu_fsr[QCOM_CAM_SMMU_CB_ICP],
                  hf.smmu_fsynr0[QCOM_CAM_SMMU_CB_ICP],
                  static_cast<unsigned long long>(hf.smmu_far[QCOM_CAM_SMMU_CB_ICP]),
                  hf.icp_q2_recs);
            IOLog("[fuxi-cam] icp q2raw=%#x %#x %#x %#x %#x %#x %#x %#x\n",
                  hf.icp_q2_raw[0], hf.icp_q2_raw[1], hf.icp_q2_raw[2], hf.icp_q2_raw[3],
                  hf.icp_q2_raw[4], hf.icp_q2_raw[5], hf.icp_q2_raw[6], hf.icp_q2_raw[7]);
            IOLog("[fuxi-cam] icp q2txt=%s\n", hf.icp_q2_text);
        }
    }
}

void attachOrUnmaskSpisLocked()
{
    if (!gCam.irqsAttached) {
        if (&armcpu_spi_attach != nullptr) {
            uint32_t icfgrReadback = 0u;
            uint64_t flags = 0u;
            for (uint32_t i = 0u; i < kCamSpiCount; i++) {
                const uint32_t intid = 32u + static_cast<uint32_t>(kCamSpis[i].spi);
                if (armcpu_spi_attach(intid,
                                      kCamSpis[i].edge != 0u,
                                      camSpiIsr,
                                      const_cast<SpiAttachSpec *>(&kCamSpis[i]),
                                      &icfgrReadback, &flags) == 0) {
                    gCam.irqIntid[i]    = intid;
                    gCam.irqAttached[i] = true;
                }
            }
            gCam.irqsAttached = true;
        }
        return;
    }
    if (&armcpu_spi_mask != nullptr) {
        for (uint32_t i = 0u; i < kCamSpiCount; i++) {
            if (gCam.irqAttached[i]) {
                (void)armcpu_spi_mask(gCam.irqIntid[i], false);
            }
        }
    }
}

void maskSpisLocked()
{
    if (!gCam.irqsAttached || &armcpu_spi_mask == nullptr) return;
    for (uint32_t i = 0u; i < kCamSpiCount; i++) {
        if (gCam.irqAttached[i]) {
            (void)armcpu_spi_mask(gCam.irqIntid[i], true);
        }
    }
}

void ensureActiveBoardResourcesLocked()
{
    opsTraceStep(&gCam, 10u, gCam.mmRailHeld ? 1u : 0u, gCam.icpHfiMapped ? 1u : 0u);
    if (!gCam.mmRailHeld) {
        if (&fuxi_mm_rail_get != nullptr) {
            (void)fuxi_mm_rail_get(kMmRailClientCamBit);
        }
        gCam.mmRailHeld = true;
    }
    qcom_cam_pipeline_wake(&gCam.pipe);
    __atomic_store_n(&gCam.hwPowered, 1, __ATOMIC_RELEASE);
    /* Lazily allocate 7 MiB HFI slab, map CB_ICP FW+QDSS, and boot ICP PIL on 0 -> 1 stream wake
     * (after Data addon is mounted), then lazily attach/unmask all 14 edge-rising Titan 780 SPIs. */
    ensureIcpBootedLocked();
    opsTraceStep(&gCam, 29u, gCam.pipe.icp_ready, static_cast<uint32_t>(gCam.pipe.icp_boot_rc));
    attachOrUnmaskSpisLocked();
    if (!gCam.gyroDemanded) {
        if (&qcom_qsh_gyro_camera_demand != nullptr) {
            (void)qcom_qsh_gyro_camera_demand(kGyroInterval400HzUs, 0u, 1);
        }
        gCam.gyroDemanded = true;
    }
}

void releaseIdleBoardResourcesLocked()
{
    /* Disarm ISRs BEFORE masking SPIs and collapsing clocks/GDSCs so camSpiIsr() never reads unclocked MMIO! */
    __atomic_store_n(&gCam.hwPowered, 0, __ATOMIC_RELEASE);
    maskSpisLocked();
    if (gCam.gyroDemanded) {
        if (&qcom_qsh_gyro_camera_demand != nullptr) {
            (void)qcom_qsh_gyro_camera_demand(0u, 0u, 0);
        }
        gCam.gyroDemanded = false;
    }
    freeDmaBuf(gCam.jpegOut);
    qcom_cam_pipeline_idle(&gCam.pipe);
    if (gCam.mmRailHeld) {
        if (&fuxi_mm_rail_put != nullptr) {
            fuxi_mm_rail_put(kMmRailClientCamBit);
        }
        gCam.mmRailHeld = false;
    }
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

    QcomCamHwTelemetry hw{};
    qcom_cam_pipeline_get_hw_telemetry(&gCam.pipe, &hw);
    native_camera_hw_stats[0]  = static_cast<int32_t>(hw.hw_mode);
    native_camera_hw_stats[1]  = static_cast<int32_t>(hw.smmu_ready);
    native_camera_hw_stats[2]  = static_cast<int32_t>(hw.icp_ready);
    native_camera_hw_stats[3]  = static_cast<int32_t>(hw.cdm_submits);
    native_camera_hw_stats[4]  = static_cast<int32_t>(hw.ife_frames);
    native_camera_hw_stats[5]  = static_cast<int32_t>(hw.ipe_frames);
    native_camera_hw_stats[6]  = static_cast<int32_t>(hw.bps_frames);
    native_camera_hw_stats[7]  = static_cast<int32_t>(hw.zero_copy_done);
    native_camera_hw_stats[8]  = static_cast<int32_t>(hw.scratch_drops);
    native_camera_hw_stats[9]  = static_cast<int32_t>(hw.afd_hz);
    native_camera_hw_stats[10] = static_cast<int32_t>(hw.ois_mode);
    native_camera_hw_stats[11] = static_cast<int32_t>(hw.eis_samples);
}

/* ---- Hard ISR Dispatcher (ZERO IOLock, ZERO smmu_lock, ZERO unclocked MMIO!) ---- */
void camSpiIsr(void *arg)
{
    if (__atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE) == 0) return;
    const auto *spec = static_cast<const SpiAttachSpec *>(arg);
    if (!spec) return;

    int handled = 0;
    if (spec->kind == kSpiCsid) {
        __atomic_add_fetch(&gCam.isrKindCnt[0], 1u, __ATOMIC_RELAXED);
        uint32_t smask = 0u;
        handled = qcom_cam_pipeline_hw_csid_isr(&gCam.pipe, spec->hwIdx, &smask);
    } else if (spec->kind == kSpiVfe) {
        __atomic_add_fetch(&gCam.isrKindCnt[1], 1u, __ATOMIC_RELAXED);
        uint32_t sidx = 0xFFFFFFFFu;
        handled = qcom_cam_pipeline_hw_vfe_isr(&gCam.pipe, spec->hwIdx, &sidx);
    } else if (spec->kind == kSpiCdm) {
        __atomic_add_fetch(&gCam.isrKindCnt[2], 1u, __ATOMIC_RELAXED);
        handled = qcom_cam_pipeline_hw_cdm_isr(&gCam.pipe, spec->hwIdx);
    } else if (spec->kind == kSpiIcp) {
        __atomic_add_fetch(&gCam.isrKindCnt[3], 1u, __ATOMIC_RELAXED);
        handled = qcom_cam_pipeline_hw_icp_isr(&gCam.pipe);
    }

    if (handled) {
        __atomic_add_fetch(&gCam.workerSeq, 1u, __ATOMIC_RELEASE);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.workerSeq)));
    }
}

/* ---- Focus thread ---- */
void afWorkerEntry(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "fuxi-cam-af");
    uint32_t seenSeq = 0u;
    event_t ev = reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.afSeq));
    for (;;) {
        uint32_t curSeq = __atomic_load_n(&gCam.afSeq, __ATOMIC_ACQUIRE);
        if (curSeq == seenSeq) {
            if (__atomic_load_n(&gCam.afStop, __ATOMIC_ACQUIRE) != 0) break;
            (void)assert_wait(ev, THREAD_UNINT);
            curSeq = __atomic_load_n(&gCam.afSeq, __ATOMIC_ACQUIRE);
            if (curSeq != seenSeq || __atomic_load_n(&gCam.afStop, __ATOMIC_ACQUIRE) != 0) {
                (void)thread_wakeup_thread(ev, current_thread());
            }
            (void)thread_block(THREAD_CONTINUE_NULL);
            continue;
        }
        seenSeq = curSeq;
        for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
            QcomCamAfJob &job = gCam.pipe.af_jobs[i];
            uint32_t expect = QCOM_CAM_AF_JOB_QUEUED;
            if (!__atomic_compare_exchange_n(&job.state, &expect, QCOM_CAM_AF_JOB_COMPUTING, false,
                                             __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) continue;
            const uint64_t t0 = qcom_camera_qtimer_ticks();
            qcom_cam_pipeline_af_compute(&gCam.pipe, &job);
            job.time_us = static_cast<uint32_t>((qcom_camera_qtimer_ticks() - t0) * 10u / 192u);
            __atomic_store_n(&job.state, QCOM_CAM_AF_JOB_DONE, __ATOMIC_RELEASE);
            IOLockLock(gCam.streamLock[i]);
            (void)qcom_cam_pipeline_af_complete(&gCam.pipe, i);
            IOLockUnlock(gCam.streamLock[i]);
        }
    }
    __atomic_store_n(&gCam.afAlive, 0, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

void startAfWorker()
{
    __atomic_store_n(&gCam.afStop, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.afSeq, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.afAlive, 1, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(afWorkerEntry, nullptr, &th) == KERN_SUCCESS) {
        if (th) thread_deallocate(th);
        gCam.pipe.af_async = 1u;
    } else {
        __atomic_store_n(&gCam.afAlive, 0, __ATOMIC_RELEASE);
    }
}

void stopAfWorker()
{
    gCam.pipe.af_async = 0u;
    __atomic_store_n(&gCam.afStop, 1, __ATOMIC_RELEASE);
    while (__atomic_load_n(&gCam.afAlive, __ATOMIC_ACQUIRE) != 0) {
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.afSeq)));
        IOSleep(1u);
    }
}

/* ---- Single RT Hardware Completion Thread (3A/AFD/ICA411/IPE/CDM/drain — ZERO CPU pixels!) ---- */
void hwWorkerEntry(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "fuxi-cam-hw");
    uint32_t seenSeq = 0u;
    event_t ev = reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.workerSeq));

    for (;;) {
        uint32_t curSeq = __atomic_load_n(&gCam.workerSeq, __ATOMIC_ACQUIRE);
        if (curSeq == seenSeq) {
            if (__atomic_load_n(&gCam.workerStop, __ATOMIC_ACQUIRE) != 0) break;
            (void)assert_wait(ev, THREAD_UNINT);
            curSeq = __atomic_load_n(&gCam.workerSeq, __ATOMIC_ACQUIRE);
            if (curSeq != seenSeq || __atomic_load_n(&gCam.workerStop, __ATOMIC_ACQUIRE) != 0) {
                (void)thread_wakeup_thread(ev, current_thread());
            }
            (void)thread_block(THREAD_CONTINUE_NULL);
            continue;
        }
        seenSeq = curSeq;
        (void)qcom_camera_hw_process_pending();
    }

    if (__atomic_sub_fetch(&gCam.workerAlive, 1, __ATOMIC_ACQ_REL) == 0) {
        thread_wakeup(reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.workerAlive)));
    }
    thread_terminate(current_thread());
}

void startHwWorker()
{
    if (__atomic_exchange_n(&gCam.workerStarted, 1, __ATOMIC_ACQ_REL) != 0) return;
    __atomic_store_n(&gCam.workerStop, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.workerSeq, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.workerAlive, 1, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(hwWorkerEntry, nullptr, &th) == KERN_SUCCESS) {
        if (th) thread_deallocate(th);
    } else {
        __atomic_store_n(&gCam.workerAlive, 0, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.workerStarted, 0, __ATOMIC_RELEASE);
    }
}

void stopHwWorker()
{
    if (__atomic_load_n(&gCam.workerStarted, __ATOMIC_ACQUIRE) == 0) return;
    __atomic_store_n(&gCam.workerStop, 1, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.workerSeq)));
    event_t aliveEv = reinterpret_cast<event_t>(const_cast<int32_t *>(&gCam.workerAlive));
    for (int tries = 0; tries < 200; tries++) {
        if (__atomic_load_n(&gCam.workerAlive, __ATOMIC_ACQUIRE) <= 0) break;
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.workerSeq)));
        (void)assert_wait(aliveEv, THREAD_UNINT);
        if (__atomic_load_n(&gCam.workerAlive, __ATOMIC_ACQUIRE) <= 0) {
            (void)thread_wakeup_thread(aliveEv, current_thread());
        }
        (void)thread_block(THREAD_CONTINUE_NULL);
    }
    __atomic_store_n(&gCam.workerStarted, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCam.workerStop, 0, __ATOMIC_RELEASE);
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
    __atomic_store_n(&gTorchLevel, 0u, __ATOMIC_RELEASE);
    if (!flashHookAvailable()) return;
    if (&qcom_pmic_flash_off != nullptr) {
        (void)qcom_pmic_flash_off();
    } else if (&qcom_pmic_flash_set_torch != nullptr) {
        (void)qcom_pmic_flash_set_torch(0u);
    }
}

uint32_t cctToWarmPermille(uint32_t cct_k)
{
    if (cct_k == 0u) return 500u;
    if (cct_k <= 2500u) return 800u;
    if (cct_k >= 6500u) return 200u;
    return 800u - ((cct_k - 2500u) * 600u) / 4000u;
}

} // namespace

extern "C" int qcom_camera_probe(void)
{
    if (gCam.initialized) return 0;
    __atomic_store_n(&gCam.hwPowered, 0, __ATOMIC_RELEASE);
    if (!allocAllLocks()) {
        freeAllLocks();
        setProbeStage(-1);
        return -1;
    }
    if (!mapAllHardware()) {
        unmapAllHardware();
        freeAllLocks();
        setProbeStage(-2);
        return -2;
    }
    setProbeStage(10); /* 10 = locks & all 39 MMIO regions + CMD_DB mapped */

    uint8_t *dbCopy = static_cast<uint8_t *>(IOMallocData(SM8550_CAM_SZ_CMD_DB));
    if (!dbCopy) {
        unmapAllHardware();
        freeAllLocks();
        setProbeStage(-3);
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
        opsQtimerTicks,
    };
    qcom_cam_set_bw = opsSetBw;
    qcom_cam_pipeline_init(&gCam.pipe, &ops);
    gCam.pipe.trace_step = opsTraceStep;
    gCam.pipe.trace_ctx  = &gCam;
    gCam.pipe.flash_led  = opsFlashLed;

    const int rc = qcom_cam_pipeline_bringup(&gCam.pipe, dbCopy, SM8550_CAM_SZ_CMD_DB, kDefaultTcsIdx);
    IOFreeData(dbCopy, SM8550_CAM_SZ_CMD_DB);
    if (rc != 0) {
        setProbeStage(-10 + rc);
        syncStats();
        IOLog("[fuxi-cam] probe: bringup failed rc=%d err=%d rpmh=%#x\n",
              rc, gCam.pipe.bringup.error, gCam.pipe.bringup.rpmh_mask);
        unmapAllHardware();
        freeAllLocks();
        return rc;
    }
    setProbeStage(11); /* 11 = power-up, clocks, CCI, sensors, and EEPROM bringup complete */

    /* Initialize 4-CB Stage-1 4 KiB SMMU (12) + 13-NIU CAMNOC SmartQoS (13) + 5x RT-CDM 2.1 (14).
     * ICP PIL 7 MiB HFI allocation/boot and all 14 GIC SPI attaches are strictly deferred until
     * the first 0 -> 1 active stream wake (ensureActiveBoardResourcesLocked) so early boot never
     * touches ICP/PLL9 before Data addon mounts and never leaves SPIs unmasked while idle! */
    gCam.smmuMem.ctx           = &gCam;
    gCam.smmuMem.alloc_pt_page = smmuAllocPtPage;
    gCam.smmuMem.free_pt_page  = smmuFreePtPage;
    gCam.smmuMem.clean_pt_page = smmuCleanPtPage;

    const int hrc = qcom_cam_pipeline_init_hw_zero_copy_ex(&gCam.pipe, &gCam.smmuMem,
                                                           nullptr, nullptr,
                                                           readQshGyroWindow, &gCam,
                                                           onPipelineHwDone, &gCam,
                                                           onProbeHwStage, nullptr);
    if (hrc != 0) {
        const int failStage = static_cast<int>(__atomic_load_n(&native_camera_stats[0], __ATOMIC_ACQUIRE));
        setProbeStage(-30 + hrc);
        syncStats();
        IOLog("[fuxi-cam] probe: hw_init failed after stage=%d rc=%d smmu=%u cdm=%u\n",
              failStage, hrc, static_cast<unsigned>(gCam.pipe.smmu_ready),
              static_cast<unsigned>(gCam.pipe.cdm_ready));
        qcom_cam_pipeline_teardown_hw_zero_copy(&gCam.pipe);
        unmapAllHardware();
        freeAllLocks();
        return hrc;
    }

    __atomic_store_n(&gCam.hwPowered, 0, __ATOMIC_RELEASE);
    qcom_cam_pipeline_idle(&gCam.pipe);
    setProbeStage(15); /* 15 = idle collapse complete */

    startHwWorker();
    startAfWorker();
#if !defined(QCOM_CAM_HOST_STUB)
    uint32_t jpeg = 0u;
    PE_parse_boot_argn("cam-jpeg", &jpeg, sizeof(jpeg));
    gCam.jpegEnabled = jpeg != 0u ? 1u : 0u;
#endif
    gCam.initialized = true;
    setProbeStage(2); /* 2 = fully ready */
    syncStats();
    IOLog("[fuxi-cam] probe: stage=%d smmu=%u oas=%u cb=(%u,%u,%u,%u) asid=(%u,%u,%u,%u) cdm=%u icp=deferred irq=deferred\n",
          static_cast<int>(native_camera_stats[0]),
          static_cast<unsigned>(gCam.pipe.smmu_ready),
          static_cast<unsigned>(gCam.pipe.smmu.oas_bits),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_IFE].cb_idx),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_ICP].cb_idx),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_CDM].cb_idx),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_JPEG].cb_idx),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_IFE].asid),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_ICP].asid),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_CDM].asid),
          static_cast<unsigned>(gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_JPEG].asid),
          static_cast<unsigned>(gCam.pipe.cdm_ready));
    return 0;
}

extern "C" void qcom_camera_shutdown(void)
{
    if (!gCam.initialized && !gCam.hwLock) return;
    flashSetOff();
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (gCam.streamLock[i]) IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_stop_hw_zero_copy(&gCam.pipe, i);
        qcom_cam_pipeline_detach_hw_workspace(&gCam.pipe, i);
        freeStreamHwWorkspace(i);
        qcom_cam_pipeline_detach_rings(&gCam.pipe, i);
        freeStreamPool(i);
        if (gCam.streamLock[i]) IOLockUnlock(gCam.streamLock[i]);
    }
    stopHwWorker();
    stopAfWorker();
    if (gCam.boardLock) IOLockLock(gCam.boardLock);
    releaseIdleBoardResourcesLocked();
    if (gCam.boardLock) IOLockUnlock(gCam.boardLock);

    qcom_cam_pipeline_teardown_hw_zero_copy(&gCam.pipe);
    freeDmaBuf(gCam.icpHfiUncached);
    gCam.icpHfiMapped = false;
    gCam.icpPilPa     = 0ull;
    gCam.icpPilBytes  = 0u;
    unmapAllHardware();
    gCam.irqsAttached = false;
    for (uint32_t i = 0u; i < kCamSpiCount; i++) {
        gCam.irqAttached[i] = false;
        gCam.irqIntid[i]    = 0u;
    }
    __atomic_store_n(&gCam.hwPowered, 0, __ATOMIC_RELEASE);
    gCam.initialized = false;
    freeAllLocks();
    native_camera_stats[0] = 0;
}

extern "C" int qcom_camera_smmu_map_surface(const QcomCamSmmuSgSeg *segs, size_t seg_cnt,
                                            uint32_t cb_mask, uint64_t *out_iova, uint64_t *out_bytes)
{
    if (!gCam.initialized || !gCam.pipe.smmu_ready || !segs || seg_cnt == 0u || !out_iova) {
        return -1;
    }
    const uint32_t mask = cb_mask ? cb_mask : (QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP);
    return qcom_cam_smmu_map_sg_shared(&gCam.pipe.smmu, mask, QCOM_CAM_SMMU_POOL_SURFACE_AUTO,
                                       segs, seg_cnt, QCOM_CAM_SMMU_MEM_NC_OS,
                                       QCOM_CAM_SMMU_PERM_RW, out_iova, out_bytes);
}

extern "C" int qcom_camera_smmu_unmap_surface(uint64_t iova, uint64_t bytes, uint32_t cb_mask)
{
    if (!gCam.initialized || !gCam.pipe.smmu_ready || iova == 0ull || bytes == 0ull) {
        return -1;
    }
    const uint32_t mask = cb_mask ? cb_mask : (QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP);
    return qcom_cam_smmu_unmap_and_free(&gCam.pipe.smmu, mask, QCOM_CAM_SMMU_POOL_SURFACE_AUTO,
                                        iova, bytes);
}

extern "C" void qcom_camera_set_completion_cb(QcomCamHwDoneFn cb, void *ctx)
{
    if (!gCam.irqLock) return;
    IOInterruptState st = IOSimpleLockLockDisableInterrupt(gCam.irqLock);
    gCam.extDoneCb  = cb;
    gCam.extDoneCtx = ctx;
    IOSimpleLockUnlockEnableInterrupt(gCam.irqLock, st);
}

extern "C" int qcom_camera_submit_zero_copy_job(uint32_t idx, const QcomCamZeroCopyTarget *target)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !target) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_queue_zc_target(&gCam.pipe, idx, target);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_attach_zero_copy_video(uint32_t idx, uint64_t primary_cookie,
                                                  const QcomCamZeroCopyTarget *video_fields)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !video_fields) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_attach_zc_video(
        &gCam.pipe, idx, primary_cookie,
        video_fields->video_y_iova, video_fields->video_uv_iova,
        video_fields->video_y_stride, video_fields->video_uv_stride,
        video_fields->video_width, video_fields->video_height,
        video_fields->video_pixel_format, video_fields->video_job_cookie);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" void qcom_camera_flush_zero_copy_jobs(uint32_t idx, int status)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return;
    IOLockLock(gCam.streamLock[idx]);
    qcom_cam_pipeline_flush_zc_queue(&gCam.pipe, idx, status);
    IOLockUnlock(gCam.streamLock[idx]);
    (void)qcom_cam_pipeline_hw_drain_done(&gCam.pipe);
}

extern "C" uint32_t qcom_camera_hw_process_pending(void)
{
    if (!gCam.initialized) return 0u;
    uint32_t work = 0u;
    bool focus = false;
    for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS; i++) {
        if (__atomic_load_n(&gCam.pipe.streams[i].hw.pending_events, __ATOMIC_ACQUIRE) != 0u) {
            IOLockLock(gCam.streamLock[i]);
            if (qcom_cam_pipeline_hw_worker_step(&gCam.pipe, i) != 0) work++;
            IOLockUnlock(gCam.streamLock[i]);
            focus = focus || __atomic_load_n(&gCam.pipe.af_jobs[i].state, __ATOMIC_ACQUIRE) == QCOM_CAM_AF_JOB_QUEUED;
        }
    }
    if (focus) {
        __atomic_add_fetch(&gCam.afSeq, 1u, __ATOMIC_RELEASE);
        thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.afSeq)));
    }
    work += qcom_cam_pipeline_hw_drain_done(&gCam.pipe);
    syncStats();
    return work;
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
    const uint64_t t0 = qcom_camera_qtimer_ticks();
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

    /* 0 -> 1 active stream wake: acquire MM rail + resume Titan 780 + ICP PIL + 400 Hz gyro demand */
    IOLockLock(gCam.boardLock);
    const bool traceThisStart = !gCam.firstStartTraceDone;
    if (traceThisStart) {
        gCam.firstStartTraceDone = true;
        __atomic_store_n(&gCam.firstStartTraceActive, 1, __ATOMIC_RELEASE);
    }
    ensureActiveBoardResourcesLocked();
    IOLockUnlock(gCam.boardLock);

    opsTraceStep(&gCam, 30u, idx, static_cast<uint32_t>(s.mode_id));
    if (!allocAndAttachHwWorkspace(idx, m)) {
        if (traceThisStart) __atomic_store_n(&gCam.firstStartTraceActive, 0, __ATOMIC_RELEASE);
        if (countActiveStreams() == 0u) {
            IOLockLock(gCam.boardLock);
            releaseIdleBoardResourcesLocked();
            IOLockUnlock(gCam.boardLock);
        }
        IOLockUnlock(gCam.streamLock[idx]);
        return -2;
    }
    const bool pdRing = allocAndAttachPdRing(idx, m);

    const int rc = qcom_cam_pipeline_start_hw_zero_copy(&gCam.pipe, idx, s.mode_id);
    opsTraceStep(&gCam, 38u, static_cast<uint32_t>(rc), static_cast<uint32_t>(s.hw.exec_path));
    if (traceThisStart) __atomic_store_n(&gCam.firstStartTraceActive, 0, __ATOMIC_RELEASE);
    if (rc == 0 && __atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE) != 0) {
        IODelay(500);
        qcom_cam_pipeline_snapshot_hw_fault(&gCam.pipe, 1);
    }
    IOLog("[fuxi-cam] start st=%u sid=%u mode=%u %ux%u dual=%u path=%u cver=%#x rst=%d sw=%u/%u rails=%#x rc=%d us=%u\n",
          idx, static_cast<unsigned>(s.sensor_id), static_cast<unsigned>(s.mode_id),
          m->raw_width, m->raw_height,
          static_cast<unsigned>(s.hw.route.is_dual_ife),
          static_cast<unsigned>(s.hw.exec_path),
          s.csid_ver, static_cast<int>(__atomic_load_n(&s.rst_done, __ATOMIC_ACQUIRE)),
          s.sensor_wr_ok, s.sensor_wr_err, gCam.pipe.power.rail_on, rc,
          static_cast<uint32_t>((qcom_camera_qtimer_ticks() - t0) * 10u / 192u));
    if (rc == 0 && gCam.pipe.icp_ready != 0u && s.hw.exec_path == QCOM_CAM_HW_PATH_A_IFE_IPE && s.hw.ipe_io_configured == 0u) {
        IOLog("[fuxi-cam] ipe config st=%u failed: err=%#x code=%#x in=%ux%u\n", idx,
              __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_err, __ATOMIC_RELAXED),
              __atomic_load_n(&gCam.pipe.dbg_ipe_scratch_req, __ATOMIC_RELAXED),
              s.hw.tp10_layout.width, s.hw.tp10_layout.height);
    }
    if (qcom_cam_sensor_has_vcm(s.sensor_id)) {
        const QcomCamPdafCal *pc = qcom_cam_pipeline_pdaf_cal(&gCam.pipe, s.sensor_id);
        IOLog("[fuxi-cam] af st=%u caf=%u pd_ring=%u pd=%u %ux%u/%u cal=%u/%u inf=%u macro=%u bits=%u\n",
              idx, s.hw.caf_active, static_cast<unsigned>(pdRing), s.pd_active,
              s.pd_mode.pd_width, s.pd_mode.pd_height, s.pd_mode.pd_stride,
              pc ? pc->primary.valid : 0u, pc ? pc->ext.valid : 0u,
              s.af.inf_dac, s.af.macro_dac, s.af.vcm_data_bits);
    }
    if (rc == 0) {
        QcomCamHwFaultDiag &hf = gCam.pipe.hw_fault;
        const StreamHwWorkspace &w = gCam.hwWork[idx];
        uint64_t walk_pa = 0ull, walk_pte = 0ull;
        const int wrc = (gCam.pipe.smmu_ready && w.cdm[0].iova != 0ull)
                            ? qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_CDM,
                                                      w.cdm[0].iova, &walk_pa, &walk_pte)
                            : -99;
        const uint32_t *cw = reinterpret_cast<const uint32_t *>(w.cdm[0].va);
        for (uint32_t k = 0u; k < 4u; k++) hf.cdm0_w[k] = cw ? cw[k] : 0u;
        hf.cdm0_pa       = w.cdm[0].pa;
        hf.cdm0_walk_rc  = wrc;
        hf.cdm0_walk_pa  = walk_pa;
        hf.cdm0_walk_pte = walk_pte;
#if defined(__aarch64__) && !defined(QCOM_CAM_HOST_STUB)
        if (w.cdm[0].va != nullptr) {
            uint64_t par = 0ull;
            __asm__ volatile("at s1e1r, %1\nisb\nmrs %0, par_el1" : "=r"(par) : "r"(w.cdm[0].va) : "memory");
            hf.cdm0_par = par;
        }
        if (gCam.icpHfiUncached.va != nullptr) {
            uint64_t par = 0ull;
            __asm__ volatile("at s1e1r, %1\nisb\nmrs %0, par_el1" : "=r"(par) : "r"(gCam.icpHfiUncached.va) : "memory");
            hf.icp_hfi_par = par;
        }
#endif
        IOLog("[fuxi-cam] cdm0 pend=%#x ist=%#x imk=%#x dbg=%#x bl=%#x/%#x lahb=%#x/%#x bahb=%#x/%#x abase=%#x cen=%#x ccfg=%#x fe=%#x fcfg=%#x cgc=%#x\n",
              hf.cdm_pend_rb0, hf.cdm_irq_st0, hf.cdm_irq_mask0, hf.cdm_dbg_st,
              hf.cdm_cur_bl_base, hf.cdm_cur_bl_len, hf.cdm_last_ahb_addr, hf.cdm_last_ahb_data,
              hf.cdm_bad_ahb_addr, hf.cdm_bad_ahb_data, hf.cdm_ahb_base,
              hf.cdm_core_en, hf.cdm_core_cfg, hf.cdm_fe_cfg, hf.cdm_fifo_cfg0, hf.cdm_cgc_cfg);
        for (uint32_t c = 0u; c < 5u; c++) {
            const QcomCamCdmEngine &ce = gCam.pipe.cdm[c];
            if (ce.err_cnt == 0u && ce.rst_timeouts == 0u) continue;
            const QcomCamCdmDiag &ed = ce.err_diag;
            IOLog("[fuxi-cam] cdm%u err=%u/%#x rst_timeouts=%u at: pend=%u bl=%#x/%#x inv_bl=%#x icl=%#x d=%#x/%#x/%#x/%#x ahb=%#x lahb=%#x/%#x\n",
                  c, ce.err_cnt, ce.err_status, ce.rst_timeouts, ce.err_pending, ed.current_bl_base, ed.current_bl_len,
                  ed.icl_last_inv_bl_base, ed.icl_status, ed.icl_data[0], ed.icl_data[1], ed.icl_data[2], ed.icl_data[3],
                  ed.current_ahb_base, ed.last_ahb_addr, ed.last_ahb_data);
        }
        IOLog("[fuxi-cam] cdm0 icl=%#x/%#x d=%#x/%#x/%#x/%#x vfe=%#x/%#x cfg0=%#x tst0=%#x rst=%d cw=%#x/%#x/%#x/%#x walk=%d/%#llx/%#llx pa=%#llx\n",
              hf.cdm_icl_st, hf.cdm_icl_bl, hf.cdm_icl_d[0], hf.cdm_icl_d[1], hf.cdm_icl_d[2], hf.cdm_icl_d[3],
              hf.vfe_bus_st0, hf.vfe_bus_st1, hf.vfe_core_cfg0, hf.vfe_top_st0, hf.vfe_rst_rc,
              cw ? cw[0] : 0u, cw ? cw[1] : 0u, cw ? cw[2] : 0u, cw ? cw[3] : 0u,
              wrc, static_cast<unsigned long long>(walk_pa), static_cast<unsigned long long>(walk_pte),
              static_cast<unsigned long long>(w.cdm[0].pa));
    }
    if (rc != 0) {
        qcom_cam_pipeline_detach_hw_workspace(&gCam.pipe, idx);
        freeStreamHwWorkspace(idx);
        qcom_cam_pipeline_detach_rings(&gCam.pipe, idx);
        freeStreamPool(idx);
        if (countActiveStreams() == 0u) {
            IOLockLock(gCam.boardLock);
            releaseIdleBoardResourcesLocked();
            IOLockUnlock(gCam.boardLock);
        }
        syncStats();
        IOLockUnlock(gCam.streamLock[idx]);
        return rc;
    }
    if (idx != 1u && gCam.flashMode[idx] == QCOM_CAM_FLASH_TORCH) {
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
    endAsyncStillFlash(idx);
    flashSequenceOff(idx);
    IOLockLock(gCam.streamLock[idx]);
    const bool     wasActive = __atomic_load_n(&gCam.pipe.streams[idx].streaming, __ATOMIC_ACQUIRE) != 0;
    const uint64_t t0        = qcom_camera_qtimer_ticks();
    if (idx != 1u && gCam.flashMode[idx] == QCOM_CAM_FLASH_TORCH) {
        flashSetOff();
    }
    if (__atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE) != 0) {
        qcom_cam_pipeline_snapshot_hw_fault(&gCam.pipe, 1);
    }
    qcom_cam_pipeline_stop_hw_zero_copy(&gCam.pipe, idx);
    const uint64_t t1 = qcom_camera_qtimer_ticks();
    qcom_cam_pipeline_detach_hw_workspace(&gCam.pipe, idx);
    freeStreamHwWorkspace(idx);
    qcom_cam_pipeline_detach_rings(&gCam.pipe, idx);
    freeStreamPool(idx);
    const uint32_t remaining = countActiveStreams();
    IOLockUnlock(gCam.streamLock[idx]);
    if (wasActive) {
        IOLog("[fuxi-cam] stop st=%u hw_us=%u us=%u\n", idx, static_cast<uint32_t>((t1 - t0) * 10u / 192u),
              static_cast<uint32_t>((qcom_camera_qtimer_ticks() - t0) * 10u / 192u));
    }

    /* Drain any flushed completion items before idle power collapse */
    (void)qcom_cam_pipeline_hw_drain_done(&gCam.pipe);

    /* 1 -> 0 active streams: full idle power collapse (~0 W) while preserving 6 NEVER_OFF rails */
    if (remaining == 0u) {
        IOLockLock(gCam.boardLock);
        if (countActiveStreams() == 0u) {
            releaseIdleBoardResourcesLocked();
        }
        IOLockUnlock(gCam.boardLock);
    }
    syncStats();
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
        endAsyncStillFlash(i);
        flashSequenceOff(i);
        IOLockLock(gCam.streamLock[i]);
        qcom_cam_pipeline_stop_hw_zero_copy(&gCam.pipe, i);
        qcom_cam_pipeline_detach_hw_workspace(&gCam.pipe, i);
        freeStreamHwWorkspace(i);
        qcom_cam_pipeline_detach_rings(&gCam.pipe, i);
        freeStreamPool(i);
        IOLockUnlock(gCam.streamLock[i]);
    }
    (void)qcom_cam_pipeline_hw_drain_done(&gCam.pipe);
    IOLockLock(gCam.boardLock);
    releaseIdleBoardResourcesLocked();
    IOLockUnlock(gCam.boardLock);
    syncStats();
}

extern "C" int qcom_camera_read_frame(uint32_t idx, uint8_t *dst, uint32_t dst_stride,
                                      uint32_t dst_h, size_t dst_bytes,
                                      uint32_t *last_seq, uint32_t timeout_ms)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !dst) return -1;
    const uint32_t prev = last_seq ? *last_seq : 0u;
    const uint32_t cur  = last_seq ? waitForSeq(&gCam.frameSeq[idx], prev, timeout_ms)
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

/* Legacy CPU SWAR pixel-conversion entry points permanently retired (-3 = ENOTSUP, ZERO CPU pixel work!) */
extern "C" int qcom_camera_copy_nv12(uint32_t, uint8_t *, uint32_t, uint32_t) { return -3; }
extern "C" int qcom_camera_copy_yuy2(uint32_t, uint8_t *, uint32_t, uint32_t) { return -3; }
extern "C" int qcom_camera_copy_bgra(uint32_t, uint8_t *, uint32_t, uint32_t) { return -3; }
extern "C" int qcom_camera_grab_yuy2(uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t *, uint32_t) { return -3; }
extern "C" int qcom_camera_grab_nv12(uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t *, uint32_t) { return -3; }
extern "C" int qcom_camera_grab_nv12_strided(uint32_t, uint8_t *, uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t, uint32_t *, uint32_t) { return -3; }
extern "C" int qcom_camera_grab_bgra_strided(uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t, uint32_t *, uint32_t) { return -3; }
extern "C" int qcom_camera_capture_still_yuy2(uint32_t, uint8_t *, uint32_t, uint32_t, int, uint32_t) { return -3; }
extern "C" int qcom_camera_capture_still_nv12_strided(uint32_t, uint8_t *, uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t, int, uint32_t, uint32_t, uint32_t *, uint32_t *, uint32_t *) { return -3; }
extern "C" int qcom_camera_capture_still_bgra_strided(uint32_t, uint8_t *, uint32_t, uint32_t, uint32_t, int, uint32_t, uint32_t, uint32_t *, uint32_t *, uint32_t *) { return -3; }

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

/* Pure-Hardware Path C (BPS 680 -> IPE 680 STILL_OUT) / Path B Still Capture with OIS & Dual-LED Flash! */
extern "C" int qcom_camera_capture_still_zero_copy(uint32_t idx, const QcomCamZeroCopyTarget *target,
                                                   uint32_t timeout_ms, uint32_t *out_flash_fired,
                                                   uint32_t *out_strobe_ma, uint32_t *out_strobe_cct)
{
    (void)timeout_ms;
    if (out_flash_fired) *out_flash_fired = 0u;
    if (out_strobe_ma)   *out_strobe_ma   = 0u;
    if (out_strobe_cct)  *out_strobe_cct  = 0u;
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !target) return -1;

    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const QcomCamFlashMode fm    = gCam.flashMode[idx];
    const uint32_t sceneCct      = s.awb.cct_k ? s.awb.cct_k : s.last_metrics.est_cct_k;
    const bool afActive          = (s.af.auto_enabled != 0u);
    const QcomCamSensorId sid    = s.sensor_id;
    const bool hasOis            = (qcom_cam_sensor_has_ois(sid) != 0) &&
                                   (gCam.pipe.ois[sid].chip != QCOM_CAM_OIS_NONE);
    const QcomCamOisMode prevOis = hasOis ? gCam.pipe.ois[sid].mode : QCOM_CAM_OIS_MODE_OFF;
    if (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL && prevOis != QCOM_CAM_OIS_MODE_OFF) {
        (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, QCOM_CAM_OIS_MODE_STILL);
    }
    IOLockUnlock(gCam.streamLock[idx]);

    const bool isRear = (idx != 1u);
    const bool doFlash = isRear && flashHookAvailable() &&
                         (target->use_flash != 0u || fm == QCOM_CAM_FLASH_ON);
    const uint32_t warmPermille = (target->warm_permille <= 1000u && target->warm_permille > 0u)
                                      ? target->warm_permille
                                      : cctToWarmPermille(sceneCct);

    /* Step 1: Pre-flash AF-assist torch (90 mA/ch) + HW CAF10 step */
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
    if (doFlash) {
        if (&qcom_pmic_flash_strobe_cct != nullptr) {
            (void)qcom_pmic_flash_strobe_cct(kMainFlashMaPerChan * 2u, warmPermille, kMainFlashMs);
        } else if (&qcom_pmic_flash_strobe != nullptr) {
            (void)qcom_pmic_flash_strobe(kMainFlashMaPerChan, kMainFlashMs);
        }
    }

    /* Step 3: Submit Path C (BPS 680 -> IPE 680 STILL_OUT) or Full IFE zero-copy still job.
     * NEVER feed NV12 scratch_y_iova as MIPI_RAW10 into BPS! */
    QcomCamZeroCopyTarget stgt = *target;
    stgt.is_still = 1u;
    IOLockLock(gCam.streamLock[idx]);
    const uint64_t raw_iova = (s.raw_ring_count > 0u && s.dma_pa[0] != 0ull) ? s.dma_pa[0] : 0ull;
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id);
    if (raw_iova != 0ull && m && gCam.pipe.icp_ready && s.hw.bufs.bps_tp10_iova == 0ull) {
        (void)ensureBpsTp10AllocatedLocked(idx, m);
    }
    const int rc = qcom_cam_pipeline_submit_bps_still(&gCam.pipe, idx, &stgt,
                                                      raw_iova, m ? m->raw_stride : 0u);
    IOLockUnlock(gCam.streamLock[idx]);

    /* Step 4: Keep main flash strobe active across exposure/readout for async completion!
     * End immediately only if submission failed; otherwise endAsyncStillFlash() runs when
     * the still completion fires (or on stop/idle). */
    if (doFlash) {
        const bool restoreTorch = (fm == QCOM_CAM_FLASH_TORCH);
        if (rc == 0) {
            gCam.flashStrobeCookie[idx]    = stgt.job_cookie;
            gCam.flashRestoreTorch[idx]    = restoreTorch;
            gCam.flashRestoreOisValid[idx] = (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL &&
                                              prevOis != QCOM_CAM_OIS_MODE_OFF);
            gCam.flashRestoreOis[idx]      = prevOis;
            __atomic_store_n(&gCam.flashStrobeActive[idx], 1u, __ATOMIC_RELEASE);
        } else {
            if (&qcom_pmic_flash_strobe_end != nullptr) {
                (void)qcom_pmic_flash_strobe_end(restoreTorch);
            } else if (restoreTorch) {
                flashSetTorchOn(kTorchMaPerChan);
            } else {
                flashSetOff();
            }
            if (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL && prevOis != QCOM_CAM_OIS_MODE_OFF) {
                IOLockLock(gCam.streamLock[idx]);
                (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, prevOis);
                IOLockUnlock(gCam.streamLock[idx]);
            }
        }
        if (out_flash_fired) *out_flash_fired = 1u;
        if (out_strobe_ma)   *out_strobe_ma   = kMainFlashMaPerChan * 2u;
        if (out_strobe_cct)  *out_strobe_cct  = sceneCct ? sceneCct : 5000u;
    } else if (hasOis && prevOis != QCOM_CAM_OIS_MODE_STILL && prevOis != QCOM_CAM_OIS_MODE_OFF) {
        IOLockLock(gCam.streamLock[idx]);
        (void)qcom_cam_pipeline_set_ois_mode(&gCam.pipe, idx, prevOis);
        IOLockUnlock(gCam.streamLock[idx]);
    }
    syncStats();
    return rc;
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
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id), gain_reg);
    IOLockUnlock(gCam.streamLock[idx]);
    return err == 0u ? 0 : -2;
}

extern "C" int qcom_camera_set_gain_q8(uint32_t idx, uint32_t gain_q8)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamStreamState &s = gCam.pipe.streams[idx];
    const uint16_t reg = qcom_cam_sensor_gain_q8_to_reg(s.sensor_id, qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id), gain_q8);
    const uint32_t err = qcom_cam_sensor_set_gain(&gCam.pipe.ops, s.sensor_id, reg);
    if (err == 0u) s.ae.cur_gain_q8 = qcom_cam_sensor_gain_reg_to_q8(s.sensor_id, qcom_cam_sensor_mode_desc(s.sensor_id, s.mode_id), reg);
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

extern "C" void qcom_camera_set_three_rear(int on)
{
    gCam.pipe.three_rear = on ? 1u : 0u;
}

extern "C" int qcom_camera_set_frame_skip(uint32_t idx, uint32_t ratio)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    return qcom_cam_pipeline_set_frame_skip(&gCam.pipe, idx, ratio);
}

extern "C" int qcom_camera_set_fps_limit(uint32_t idx, uint32_t fps_q8)
{
    return gCam.initialized ? qcom_cam_pipeline_set_fps_limit(&gCam.pipe, idx, fps_q8) : -1;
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

extern "C" int qcom_camera_set_eis_enable(uint32_t idx, int enable)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_set_eis_enable(&gCam.pipe, idx, enable);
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

extern "C" int qcom_camera_set_color_space(uint32_t idx, const QcomCamColorSpace *color)
{
    if (!color || !gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    QcomCamIspConfig *cfg = qcom_cam_pipeline_isp_config(&gCam.pipe, idx);
    int changed = 0;
    if (cfg) {
        changed         = memcmp(&cfg->color, color, sizeof(*color)) != 0;
        cfg->color      = *color;
        cfg->use_bt709  = (color->ycc != QCOM_CAM_YCC_BT601_FULL && color->ycc != QCOM_CAM_YCC_BT601_VIDEO) ? 1u : 0u;
        cfg->full_range = (color->ycc == QCOM_CAM_YCC_BT601_FULL || color->ycc == QCOM_CAM_YCC_BT2020_FULL) ? 1u : 0u;
    }
    IOLockUnlock(gCam.streamLock[idx]);
    if (changed) { /* QcomCamGamut / QcomCamTransfer / QcomCamYcc */
        IOLog("[fuxi-cam] stream=%u cs=%u/%u/%u\n", idx, color->gamut, color->transfer, color->ycc);
    }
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

extern "C" int qcom_camera_hint_af(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_hint_af(&gCam.pipe, idx);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_capture_stills(uint32_t idx, const QcomCamStillFrame *frames, uint32_t count, uint32_t flash)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_capture_stills(&gCam.pipe, idx, frames, count, flash);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_frame_exposure(uint32_t idx, uint64_t sof_qtimer, QcomCamAePending *out)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_frame_exposure(&gCam.pipe, idx, sof_qtimer, out);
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

extern "C" int qcom_camera_read_ois_hall(uint32_t idx, QcomCamOisHallBatch *out_samples)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !out_samples) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_read_ois_hall(&gCam.pipe, idx, out_samples);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" int qcom_camera_read_motion(uint32_t idx, QcomCamMotionBatch *out)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS || !out) return -1;
    IOLockLock(gCam.streamLock[idx]);
    const int rc = qcom_cam_pipeline_read_motion(&gCam.pipe, idx, out);
    IOLockUnlock(gCam.streamLock[idx]);
    return rc;
}

extern "C" uint64_t qcom_camera_qtimer_ticks(void)
{
    uint64_t t = 0ull;
#if defined(__aarch64__)
    __asm__ volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t));
#endif
    return t;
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
    if (idx != 1u) {
        if (mode == QCOM_CAM_FLASH_TORCH) {
            if (__atomic_load_n(&gTorchLevel, __ATOMIC_ACQUIRE) == 0u) {
                __atomic_store_n(&gTorchLevel, 500u, __ATOMIC_RELEASE);
            }
            flashSetTorchOn(kTorchMaPerChan);
        } else if (mode == QCOM_CAM_FLASH_OFF) {
            flashSetOff();
        } else if (__atomic_load_n(&gTorchLevel, __ATOMIC_ACQUIRE) == 0u) {
            /* Do not kill an active torch on AUTO/ON; mode is recorded for still capture. */
            flashSetOff();
        }
    }
    IOLockUnlock(gCam.streamLock[idx]);
    return 0;
}

extern "C" QcomCamFlashMode qcom_camera_get_flash_mode(uint32_t idx)
{
    if (!gCam.initialized || idx >= QCOM_CAM_ACTIVE_STREAMS) return QCOM_CAM_FLASH_OFF;
    return gCam.flashMode[idx];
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
    int rc = -2;
    if (&qcom_pmic_flash_set_torch_cct != nullptr) {
        rc = qcom_pmic_flash_set_torch_cct(level_milli, warm_permille);
    } else if (&qcom_pmic_flash_set_torch_ma != nullptr) {
        const uint32_t total_ma = (level_milli * (kTorchMaPerChan * 2u) + 500u) / 1000u;
        const uint32_t ch0_ma   = (total_ma * warm_permille + 500u) / 1000u;
        const uint32_t ch1_ma   = (total_ma > ch0_ma) ? (total_ma - ch0_ma) : 0u;
        rc = qcom_pmic_flash_set_torch_ma(ch0_ma, ch1_ma);
    } else if (&qcom_pmic_flash_set_torch != nullptr) {
        rc = qcom_pmic_flash_set_torch(level_milli);
    }
    if (rc == 0) {
        __atomic_store_n(&gTorchLevel, level_milli, __ATOMIC_RELEASE);
    }
    return rc;
}

extern "C" void qcom_camera_get_hw_telemetry(QcomCamHwTelemetry *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized) return;
    qcom_cam_pipeline_get_hw_telemetry(&gCam.pipe, out);
}

extern "C" void qcom_camera_get_hw_debug(QcomCamHwDebug *out, uint32_t out_isr[4])
{
    if (out_isr) {
        for (uint32_t i = 0u; i < 4u; i++) {
            out_isr[i] = __atomic_load_n(&gCam.isrKindCnt[i], __ATOMIC_RELAXED);
        }
    }
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized) return;
    qcom_cam_pipeline_get_hw_debug(&gCam.pipe, out);
}

extern "C" void qcom_camera_get_hw_fault(QcomCamHwFaultDiag *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!gCam.initialized) return;
    qcom_cam_pipeline_get_hw_fault(&gCam.pipe, out);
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

    QcomCamHwTelemetry hw{};
    qcom_cam_pipeline_get_hw_telemetry(&gCam.pipe, &hw);
    out->hw_mode        = hw.hw_mode;
    out->smmu_ready     = hw.smmu_ready;
    out->icp_ready      = hw.icp_ready;
    out->cdm_submits    = hw.cdm_submits;
    out->ife_frames     = hw.ife_frames;
    out->ipe_frames     = hw.ipe_frames;
    out->bps_frames     = hw.bps_frames;
    out->zero_copy_done = hw.zero_copy_done;
    out->scratch_drops  = hw.scratch_drops;
    out->afd_hz         = hw.afd_hz;
    out->ois_mode       = hw.ois_mode;
    out->eis_samples    = hw.eis_samples;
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

/* ---- JPEG encoder core (jpegenc0) ----
 * The order of steps is that of cam_jpeg_hw_mgr.c and jpeg_enc_core.c: clocks, reset, image registers, start, frame done, encoded
 * size, clocks off. The registers are written by the CPU; the CDM the official driver uses carries the same list. */
namespace {

constexpr uint32_t kJpegResetMs   = 500u;   /* CAM_JPEG_ENC_RESET_TIMEOUT */
constexpr uint32_t kJpegFrameMs   = 200u;
constexpr uint32_t kJpegGuard     = 65536u; /* room past the limit the core is given */
constexpr uint32_t kJpegEoiSearch = 64u;

/* The core's interrupt bits into jpegStatus. In the interrupt, or in the waiting thread. */
bool jpegService()
{
    const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gCam.jpegLock);
    uint32_t bits = 0u;
    if (gCam.jpegOn) {
        bits = qcom_cam_jpeg_irq(&gCam.pipe.ops, &gCam.jpegBytes);
        gCam.jpegStatus |= bits;
    }
    IOSimpleLockUnlockEnableInterrupt(gCam.jpegLock, st);
    return bits != 0u;
}

void jpegIsr(void *)
{
    if (!jpegService()) return;
    __atomic_add_fetch(&gCam.jpegSeq, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gCam.jpegSeq)));
}

void jpegSetOn(bool on)
{
    const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gCam.jpegLock);
    gCam.jpegOn     = on;
    gCam.jpegStatus = 0u;
    gCam.jpegBytes  = 0u;
    IOSimpleLockUnlockEnableInterrupt(gCam.jpegLock, st);
}

/* The interrupt bits of the step running, once one of `bits` or an error is among them; what there is after `ms`. */
uint32_t jpegWait(uint32_t bits, uint32_t ms)
{
    const uint64_t end = qcom_camera_qtimer_ticks() + static_cast<uint64_t>(ms) * 19200u;
    for (;;) {
        const uint32_t seq = __atomic_load_n(&gCam.jpegSeq, __ATOMIC_ACQUIRE);
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gCam.jpegLock);
        const uint32_t seen = gCam.jpegStatus;
        IOSimpleLockUnlockEnableInterrupt(gCam.jpegLock, st);
        if ((seen & (bits | QCOM_CAM_JPEG_IRQ_ERROR)) != 0u) return seen;
        const uint64_t now = qcom_camera_qtimer_ticks();
        if (now >= end) {
            (void)jpegService();
            return gCam.jpegStatus;
        }
        if (gCam.jpegIrq) {
            (void)waitForSeq(&gCam.jpegSeq, seq, static_cast<uint32_t>((end - now) / 19200u) + 1u);
        } else if (!jpegService()) {
            IOSleep(1u);
        }
    }
}

/* The pages of a surface in the JPEG context bank, for reading. */
bool jpegMapSource(IOMemoryDescriptor *md, uint64_t bytes, uint64_t *iova, uint64_t *mapped)
{
    const size_t maxSegs = static_cast<size_t>(bytes / QCOM_CAM_SMMU_PAGE_SIZE);
    auto *segs = static_cast<QcomCamSmmuSgSeg *>(IOMallocData(maxSegs * sizeof(QcomCamSmmuSgSeg)));
    if (!segs) return false;
    const uint64_t paLimit = 1ull << gCam.pipe.smmu.oas_bits;
    size_t cnt = 0u;
    uint64_t off = 0ull;
    while (off < bytes) {
        IOByteCount len = 0u;
        const uint64_t pa = md->getPhysicalSegment(static_cast<IOByteCount>(off), &len, static_cast<IOOptionBits>(kIOMemoryMapperNone));
        if (pa == 0ull || len == 0u || ((pa | len) & QCOM_CAM_SMMU_PAGE_MASK) != 0ull || pa >= paLimit || len > paLimit - pa) break;
        if (len > bytes - off) len = static_cast<IOByteCount>(bytes - off);
        if (cnt > 0u && segs[cnt - 1u].pa + segs[cnt - 1u].len == pa) {
            segs[cnt - 1u].len += len;
        } else {
            segs[cnt].pa  = pa;
            segs[cnt].len = len;
            cnt++;
        }
        off += len;
    }
    const bool ok = off == bytes &&
        qcom_cam_smmu_map_sg(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_JPEG, QCOM_CAM_SMMU_POOL_JPEG_IO, segs, cnt,
                             QCOM_CAM_SMMU_MEM_NC_OS, QCOM_CAM_SMMU_PERM_READ, iova, mapped) == QCOM_CAM_SMMU_OK;
    IOFreeData(segs, maxSegs * sizeof(QcomCamSmmuSgSeg));
    return ok;
}

/* One frame through the core into jpegOut. Returns 0 with the size of its data, the EOI marker included. */
IOReturn jpegRunLocked(const QcomCamJpegImage &img, uint32_t *bytes)
{
    const QcomCamOps *ops = &gCam.pipe.ops;
    if (!gCam.jpegIrqTried && &armcpu_spi_attach != nullptr) {
        gCam.jpegIrqTried = true;
        uint32_t icfgr = 0u;
        uint64_t flags = 0u;
        gCam.jpegIrq = armcpu_spi_attach(32u + SM8550_CAM_SPI_JPEG_ENC0, true, jpegIsr, nullptr, &icfgr, &flags) == 0;
    }
    if (qcom_cam_jpeg_clock(ops, 1) != 0) {
        (void)qcom_cam_jpeg_clock(ops, 0);
        return kIOReturnNoPower;
    }
    jpegSetOn(true);
    qcom_cam_jpeg_reset(ops);
    IOReturn rc = kIOReturnTimeout;
    uint32_t seen = jpegWait(QCOM_CAM_JPEG_IRQ_RESET_ACK, kJpegResetMs);
    if ((seen & QCOM_CAM_JPEG_IRQ_RESET_ACK) != 0u) {
        jpegSetOn(true);
        if (qcom_cam_jpeg_program(ops, &img) != 0) {
            rc = kIOReturnBadArgument;
        } else {
            qcom_cam_jpeg_start(ops);
            seen = jpegWait(QCOM_CAM_JPEG_IRQ_FRAME_DONE, kJpegFrameMs);
            *bytes = gCam.jpegBytes;
            if ((seen & QCOM_CAM_JPEG_IRQ_ERROR) != 0u) rc = kIOReturnIOError;
            else if ((seen & QCOM_CAM_JPEG_IRQ_FRAME_DONE) != 0u) rc = kIOReturnSuccess;
        }
    }
    gCam.jpegLastIrq = seen;
    if (rc != kIOReturnSuccess) {
        /* The core may still be writing: stopped and reset before its memory goes. */
        qcom_cam_jpeg_stop(ops);
        opsUdelay(nullptr, 10u);
        jpegSetOn(true);
        qcom_cam_jpeg_reset(ops);
        (void)jpegWait(QCOM_CAM_JPEG_IRQ_RESET_ACK, 10u);
    }
    jpegSetOn(false);
    (void)qcom_cam_jpeg_clock(ops, 0);
    return rc;
}

IOReturn jpegEncodeLocked(IOMemoryDescriptor *src, uint32_t width, uint32_t height, uint32_t stride,
                          uint64_t lumaOffset, uint64_t chromaOffset, const uint16_t *quant,
                          IOMemoryDescriptor *dst, uint32_t *outBytes)
{
    if (__atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE) == 0) return kIOReturnNotReady;
    const size_t room = static_cast<size_t>(qcom_cam_jpeg_limit(width, height)) + kJpegGuard;
    if (gCam.jpegOut.bytes < room) {
        freeDmaBuf(gCam.jpegOut);
        if (!allocMappedDmaBuf(gCam.jpegOut, room, QCOM_CAM_SMMU_CB_MASK_JPEG, QCOM_CAM_SMMU_POOL_JPEG_IO,
                               QCOM_CAM_SMMU_MEM_NC_OS)) return kIOReturnNoMemory;
    }
    const uint64_t srcBytes = src->getLength();
    if (src->prepare(kIODirectionInOut) != kIOReturnSuccess) return kIOReturnVMError;
    /* What the CPU wrote of the picture goes to memory; the core does not see the caches. */
    (void)src->performOperation(kIOMemoryIncoherentIOFlush, 0u, static_cast<IOByteCount>(srcBytes));
    uint64_t iova = 0ull, mapped = 0ull;
    IOReturn rc = kIOReturnNoResources;
    uint32_t bytes = 0u;
    if (jpegMapSource(src, srcBytes, &iova, &mapped)) {
        const QcomCamJpegImage img = {
            width, height, stride,
            static_cast<uint32_t>(iova + lumaOffset), static_cast<uint32_t>(iova + chromaOffset),
            static_cast<uint32_t>(gCam.jpegOut.iova), quant, quant + QCOM_CAM_JPEG_QUANT_COUNT,
        };
        const uint64_t t0 = qcom_camera_qtimer_ticks();
        rc = jpegRunLocked(img, &bytes);
        gCam.jpegCoreUs = static_cast<uint32_t>((qcom_camera_qtimer_ticks() - t0) * 10u / 192u);
        (void)qcom_cam_smmu_unmap_and_free(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_MASK_JPEG, QCOM_CAM_SMMU_POOL_JPEG_IO, iova, mapped);
    }
    (void)src->complete(kIODirectionInOut);
    if (rc != kIOReturnSuccess) return rc;
    if (bytes < 2u || bytes > gCam.jpegOut.bytes) return kIOReturnUnderrun;

    uint8_t *data = gCam.jpegOut.va;
    dcacheInval(data, bytes);
    /* CamX looks for the EOI marker from the end of the data too (camera.qcom.so 0x1252628). */
    uint32_t end = bytes;
    while (end >= 2u && bytes - end < kJpegEoiSearch && (data[end - 2u] != 0xFFu || data[end - 1u] != 0xD9u)) end--;
    if (end < 2u || data[end - 2u] != 0xFFu || data[end - 1u] != 0xD9u) return kIOReturnUnderrun;

    uint8_t header[QCOM_CAM_JPEG_HEADER_BYTES];
    const size_t head = qcom_cam_jpeg_header(header, sizeof(header), width, height, quant, quant + QCOM_CAM_JPEG_QUANT_COUNT);
    if (head + end > dst->getLength()) return kIOReturnOverrun;
    if (dst->prepare(kIODirectionInOut) != kIOReturnSuccess) return kIOReturnVMError;
    const bool written = dst->writeBytes(0u, header, head) == head && dst->writeBytes(head, data, end) == end;
    (void)dst->complete(kIODirectionInOut);
    if (!written) return kIOReturnVMError;
    *outBytes = static_cast<uint32_t>(head) + end;
    return kIOReturnSuccess;
}

} // namespace

extern "C" int qcom_camera_jpeg_available(void)
{
    return gCam.initialized && gCam.pipe.smmu_ready && __atomic_load_n(&gCam.jpegEnabled, __ATOMIC_ACQUIRE) != 0u ? 1 : 0;
}

extern "C" int qcom_camera_jpeg_encode(IOMemoryDescriptor *src, uint32_t width, uint32_t height, uint32_t stride,
                                       uint64_t luma_offset, uint64_t chroma_offset, const uint16_t quant[128],
                                       IOMemoryDescriptor *dst, uint32_t *out_bytes)
{
    if (!src || !dst || !quant || !out_bytes) return kIOReturnBadArgument;
    if (qcom_camera_jpeg_available() == 0) return kIOReturnNotReady;
    const uint64_t length = src->getLength();
    const uint64_t luma = static_cast<uint64_t>(stride) * height, chroma = luma / 2u;
    if (qcom_cam_jpeg_check(width, height, stride) != 0 || length == 0ull || length > 0x10000000ull ||
        (length & QCOM_CAM_SMMU_PAGE_MASK) != 0ull ||
        ((luma_offset | chroma_offset) % QCOM_CAM_JPEG_STRIDE_ALIGN) != 0ull ||
        luma > length || luma_offset > length - luma || chroma_offset > length - chroma) return kIOReturnUnsupported;
    for (uint32_t i = 0u; i < 2u * QCOM_CAM_JPEG_QUANT_COUNT; i++) {
        if (quant[i] == 0u || quant[i] > 255u) return kIOReturnUnsupported;
    }
    const uint64_t t0 = qcom_camera_qtimer_ticks();
    IOLockLock(gCam.boardLock);
    const IOReturn rc = jpegEncodeLocked(src, width, height, stride, luma_offset, chroma_offset, quant, dst, out_bytes);
    if (rc == kIOReturnSuccess) {
        gCam.jpegDone++;
        gCam.jpegLastSize = *out_bytes;
        gCam.jpegTotalUs  = static_cast<uint32_t>((qcom_camera_qtimer_ticks() - t0) * 10u / 192u);
        if (gCam.jpegTotalUs > gCam.jpegMaxUs) gCam.jpegMaxUs = gCam.jpegTotalUs;
    } else {
        gCam.jpegFailed++;
        gCam.jpegLastErr = static_cast<uint32_t>(rc);
        if (gCam.jpegFailed <= 8u) {
            QcomCamSmmuFaultInfo fi{};
            (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_JPEG, 1, &fi);
            IOLog("[fuxi-cam] jpeg %ux%u/%u failed rc=%#x irq=%#x fsr=%#x far=%#llx\n", width, height, stride,
                  static_cast<uint32_t>(rc), gCam.jpegLastIrq, fi.fsr, static_cast<unsigned long long>(fi.far));
        }
    }
    IOLockUnlock(gCam.boardLock);
    return rc;
}

/* TMP_CAMDBG: temporary live SSH MMIO/PERF/bisection helper (removed after bring-up) */
namespace {

uint32_t dbgParseU32(const char *s, bool *ok)
{
    if (ok) *ok = false;
    if (!s || !*s) return 0u;
    uint32_t base = 10u;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16u;
        s += 2;
    }
    if (!*s) return 0u;
    uint32_t v = 0u;
    while (*s) {
        const char c = *s++;
        uint32_t d = 0u;
        if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
        else if (base == 16u && c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + (c - 'a'));
        else if (base == 16u && c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + (c - 'A'));
        else return 0u;
        v = v * base + d;
    }
    if (ok) *ok = true;
    return v;
}

int dbgLookupRegion(const char *name)
{
    if (!name) return -1;
    if (strcmp(name, "vfe0") == 0)    return static_cast<int>(QCOM_CAM_REG_VFE0);
    if (strcmp(name, "vfe1") == 0)    return static_cast<int>(QCOM_CAM_REG_VFE1);
    if (strcmp(name, "vfe2") == 0)    return static_cast<int>(QCOM_CAM_REG_VFE2);
    if (strcmp(name, "csid0") == 0)   return static_cast<int>(QCOM_CAM_REG_CSID0);
    if (strcmp(name, "csid1") == 0)   return static_cast<int>(QCOM_CAM_REG_CSID1);
    if (strcmp(name, "csid2") == 0)   return static_cast<int>(QCOM_CAM_REG_CSID2);
    if (strcmp(name, "csidw") == 0)   return static_cast<int>(QCOM_CAM_REG_CSID_WRAPPER);
    if (strcmp(name, "cdm0") == 0)    return static_cast<int>(QCOM_CAM_REG_RT_CDM0);
    if (strcmp(name, "cdm1") == 0)    return static_cast<int>(QCOM_CAM_REG_RT_CDM1);
    if (strcmp(name, "cdm2") == 0)    return static_cast<int>(QCOM_CAM_REG_RT_CDM2);
    if (strcmp(name, "camnoc") == 0)  return static_cast<int>(QCOM_CAM_REG_CAMNOC);
    if (strcmp(name, "cpas") == 0)    return static_cast<int>(QCOM_CAM_REG_CPAS_TOP);
    if (strcmp(name, "icp") == 0)     return static_cast<int>(QCOM_CAM_REG_ICP_CSR);
    if (strcmp(name, "ipe0") == 0)    return static_cast<int>(QCOM_CAM_REG_IPE0);
    if (strcmp(name, "bps") == 0)     return static_cast<int>(QCOM_CAM_REG_BPS);
    if (strcmp(name, "camcc") == 0)   return static_cast<int>(QCOM_CAM_REG_CAMCC);
    if (strcmp(name, "csiphy2") == 0) return static_cast<int>(QCOM_CAM_REG_CSIPHY2);
    if (strcmp(name, "smmu") == 0)    return static_cast<int>(QCOM_CAM_REG_APPS_SMMU);
    return -1;
}

} // namespace

/* State of a PMIC regulator over the SPMI arbiter (version 7, spmi-pmic-arb.c). Only the observer channel is used, which reads.
 * Peripheral numbers: regulator-ocp-notifier of the fuxi device tree. Registers of an LDO: 0x08 status (bit 7 ready, bit 5
 * overcurrent), 0x40 and 0x41 voltage in mV, 0x45 mode, 0x46 enable (qcom_pm8008-regulator.c). */
namespace {
constexpr uint64_t kSpmiCorePa = 0x0C400000ull, kSpmiObsPa = 0x0C440000ull;
constexpr uint32_t kSpmiApidMap = 0x2000u, kSpmiObsStride = 0x20u;
MmioRegion gSpmiCore, gSpmiObs;

uint32_t pmicRailPpid(const char *name)
{
    static const struct { const char *name; uint32_t ppid; } kRails[] = {
        { "ldom1", 0xC40u }, { "ldom2", 0xC41u }, { "ldom3", 0xC42u }, { "ldom4", 0xC43u }, { "ldom5", 0xC44u },
        { "ldom7", 0xC46u }, { "ldob11", 0x1CBu }, { "ldob14", 0x1CEu }, { "ldob16", 0x1D0u }, { "ldoc1", 0x2C1u },
        { "ldoe1", 0x4C1u }, { "ldoe3", 0x4C3u },
    };
    for (const auto &r : kRails) {
        if (strcmp(r.name, name) == 0) return r.ppid;
    }
    return 0u;
}

bool pmicRead8(uint32_t ppid, uint8_t reg, uint8_t *val)
{
    if (gSpmiCore.va == 0u && !mapRegion(gSpmiCore, kSpmiCorePa, 0x3000u)) return false;
    const auto rd = [](const MmioRegion &r, uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(r.va + off); };
    const uint32_t apids = rd(gSpmiCore, 0x04u) & 0x7FFu;
    if ((rd(gSpmiCore, 0u) >> 28) != 7u || apids == 0u || apids > 1024u) return false;
    if (gSpmiObs.va == 0u && !mapRegion(gSpmiObs, kSpmiObsPa, align4k(apids * kSpmiObsStride))) return false;
    for (uint32_t i = 0u; i < apids; i++) {
        const uint32_t map = rd(gSpmiCore, kSpmiApidMap + 4u * i);
        if (map == 0u || ((map >> 8) & 0xFFFu) != ppid) continue;
        const uint32_t ch = i * kSpmiObsStride;
        *reinterpret_cast<volatile uint32_t *>(gSpmiObs.va + ch) = (1u << 27) | (static_cast<uint32_t>(reg) << 4);
        for (uint32_t t = 0u; t < 1000u; t++) {
            const uint32_t s = rd(gSpmiObs, ch + 0x08u);
            if ((s & 1u) != 0u) {
                *val = static_cast<uint8_t>(rd(gSpmiObs, ch + 0x18u));
                return (s & 0xEu) == 0u;
            }
            IODelay(1);
        }
        return false;
    }
    return false;
}
} // namespace

extern "C" int qcom_camera_dbg_cmd(const char *cmd, char *out, uint32_t cap)
{
    if (!out || cap < 32u) return -1;
    out[0] = '\0';
    if (!gCam.initialized) {
        snprintf(out, cap, "err: not initialized\n");
        return 0;
    }
    char buf[512];
    size_t clen = cmd ? strlen(cmd) : 0u;
    if (clen >= sizeof(buf)) clen = sizeof(buf) - 1u;
    memcpy(buf, cmd ? cmd : "", clen);
    buf[clen] = '\0';

    char *tok[36]{};
    int nt = 0;
    char *p = buf;
    while (*p && nt < 36) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
        if (!*p) break;
        tok[nt++] = p;
        while (*p && *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r') p++;
        if (*p) *p++ = '\0';
    }
    if (nt == 0) {
        snprintf(out, cap, "pwr=%d dbg=0x%x perf0=0x%x perf1=0x%x sof=%u d=%u v=%u\n",
                 __atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE),
                 __atomic_load_n(&gCam.pipe.dbg_flags, __ATOMIC_ACQUIRE),
                 __atomic_load_n(&gCam.pipe.dbg_perf0, __ATOMIC_ACQUIRE),
                 __atomic_load_n(&gCam.pipe.dbg_perf1, __ATOMIC_ACQUIRE),
                 __atomic_load_n(&gCam.pipe.csid_sof_cnt, __ATOMIC_RELAXED),
                 __atomic_load_n(&gCam.pipe.ife_disp_cnt, __ATOMIC_RELAXED),
                 __atomic_load_n(&gCam.pipe.ife_vid_cnt, __ATOMIC_RELAXED));
        return 0;
    }

    if (strcmp(tok[0], "cfg") == 0) {
        if (nt >= 2) {
            bool ok = false;
            const uint32_t v = dbgParseU32(tok[1], &ok);
            if (!ok) { snprintf(out, cap, "err: bad hex\n"); return 0; }
            __atomic_store_n(&gCam.pipe.dbg_flags, v, __ATOMIC_RELEASE);
        }
        snprintf(out, cap, "dbg_flags=0x%x\n", __atomic_load_n(&gCam.pipe.dbg_flags, __ATOMIC_ACQUIRE));
        return 0;
    }

    if (strcmp(tok[0], "iq") == 0) {
        if (nt >= 2) {
            bool ok = false;
            const uint32_t v = dbgParseU32(tok[1], &ok);
            if (!ok) { snprintf(out, cap, "err: bad hex\n"); return 0; }
            __atomic_store_n(&gCam.pipe.dbg_iq, v, __ATOMIC_RELEASE);
            __atomic_store_n(&gCam.pipe.dbg_ipe_time_cnt, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&gCam.pipe.dbg_ipe_time_max, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&gCam.pipe.dbg_ipe_time_sum, uint64_t{0}, __ATOMIC_RELAXED);
        }
        const uint32_t cnt = __atomic_load_n(&gCam.pipe.dbg_ipe_time_cnt, __ATOMIC_RELAXED);
        const uint64_t sum = __atomic_load_n(&gCam.pipe.dbg_ipe_time_sum, __ATOMIC_RELAXED);
        const uint32_t peak = __atomic_load_n(&gCam.pipe.dbg_ipe_time_max, __ATOMIC_RELAXED);
        uint32_t si = 0u;
        while (si + 1u < QCOM_CAM_ACTIVE_STREAMS && __atomic_load_n(&gCam.pipe.streams[si].streaming, __ATOMIC_ACQUIRE) == 0) si++;
        const QcomCamStreamState &st = gCam.pipe.streams[si];
        const uint32_t dg = st.ae.cur_isp_dgain_q8 != 0u ? st.ae.cur_isp_dgain_q8 : 256u;
        const uint32_t ss = st.hw.icp_ipe_still_sess;
        const auto fcc = [&st](uint32_t sh) {
            const uint32_t c = (st.hw.still_fmt >> sh) & 0xFFu;
            return (c >= 0x20u && c < 0x7Fu) ? static_cast<char>(c) : '-';
        };
        const uint32_t tg = static_cast<uint32_t>((static_cast<uint64_t>(st.ae.cur_gain_q8) * dg) >> 8);
        snprintf(out, cap, "dbg_iq=0x%x sensor=%u ife=0x%x gamma=%u ipe frames=%u avg_us=%u max_us=%u gain_q8=%u node=%u lux=%u cct=%u\n"
                 "still: ok=%u bad=%u err=%#x us=%u sess=%d st=%u fallback=%u retry=%u linear=%u tone=%#x/%#x "
                 "fmt=%c%c%c%c in=%ux%u out=%ux%u why=%u\n",
                 __atomic_load_n(&gCam.pipe.dbg_iq, __ATOMIC_ACQUIRE), static_cast<uint32_t>(st.sensor_id), st.hw.ife_iq_mask, st.hw.ife_gamma, cnt,
                 cnt != 0u ? static_cast<uint32_t>(sum * 10u / (192u * static_cast<uint64_t>(cnt))) : 0u,
                 static_cast<uint32_t>(static_cast<uint64_t>(peak) * 10u / 192u), tg, qcom_cam_iq_gain_node(tg),
                 static_cast<uint32_t>(st.ae.lux_idx), static_cast<uint32_t>(st.awb.cct_k),
                 st.hw.still_ipe_ok, st.hw.still_ipe_bad, st.hw.still_ipe_err, st.hw.still_ipe_us, static_cast<int>(ss),
                 (ss < QCOM_CAM_ICP_MAX_SESSIONS) ? static_cast<uint32_t>(gCam.pipe.icp.sessions[ss].state) : 0xFFu,
                 st.hw.ipe_still_failed, st.hw.still_retries, st.hw.still_linear, st.hw.still_tone_req, st.hw.still_tone_out,
                 fcc(24u), fcc(16u), fcc(8u),
                 fcc(0u), st.hw.still_in[0], st.hw.still_in[1], st.hw.still_out[0],
                 st.hw.still_out[1], st.hw.still_tone_why);
        return 0;
    }
    /* ifeov [clr | st <stream> | <offset> <value>]: registers of the pixel path, 0x3900 to 0x63fc, written after the driver's
     * own in every frame of one stream, 0 by default. clr ends it: registers the driver writes per frame are right again with the next frame, others
     * with the next stream start. */
    if (strcmp(tok[0], "ifeov") == 0) {
        uint32_t n = __atomic_load_n(&gCam.pipe.dbg_ife_ov_cnt, __ATOMIC_ACQUIRE);
        if (nt >= 2 && strcmp(tok[1], "clr") == 0) {
            n = 0u;
        } else if (nt >= 3 && strcmp(tok[1], "st") == 0) {
            bool ok = false;
            const uint32_t st = dbgParseU32(tok[2], &ok);
            if (!ok || st >= QCOM_CAM_ACTIVE_STREAMS) { snprintf(out, cap, "usage: ifeov st [0..3]\n"); return 0; }
            n = 0u;
            __atomic_store_n(&gCam.pipe.dbg_ife_ov_cnt, n, __ATOMIC_RELEASE);
            __atomic_store_n(&gCam.pipe.dbg_ife_ov_stream, st, __ATOMIC_RELAXED);
        } else if (nt >= 3) {
            bool ok1 = false, ok2 = false;
            const uint32_t off = dbgParseU32(tok[1], &ok1), val = dbgParseU32(tok[2], &ok2);
            uint32_t i = 0u;
            while (i < n && gCam.pipe.dbg_ife_ov[i][0] != off) i++;
            if (!ok1 || !ok2 || (off & 3u) != 0u || off < 0x3900u || off >= 0x6400u || i >= QCOM_CAM_DBG_IFE_OV_MAX) {
                snprintf(out, cap, "err: ifeov <0x3900..0x63fc> <value>, %u at most\n", QCOM_CAM_DBG_IFE_OV_MAX);
                return 0;
            }
            gCam.pipe.dbg_ife_ov[i][0] = off;
            gCam.pipe.dbg_ife_ov[i][1] = val;
            if (i == n) n++;
        }
        __atomic_store_n(&gCam.pipe.dbg_ife_ov_cnt, n, __ATOMIC_RELEASE);
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "st=%u ifeov=%u",
                                                      __atomic_load_n(&gCam.pipe.dbg_ife_ov_stream, __ATOMIC_RELAXED), n));
        for (uint32_t i = 0u; i < n && pos + 24u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, " %#x=%#x", gCam.pipe.dbg_ife_ov[i][0],
                                                  gCam.pipe.dbg_ife_ov[i][1]));
        }
        if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        return 0;
    }

    if (strcmp(tok[0], "flash") == 0) { /* flash [mA]: main flash per LED at most, 0 = no flash; 450 is the official current */
        if (nt >= 2) {
            bool ok = false;
            const uint32_t v = dbgParseU32(tok[1], &ok);
            if (!ok || v > QCOM_CAM_FLASH_MAIN_MA) {
                snprintf(out, cap, "err: flash <0..%u>\n", QCOM_CAM_FLASH_MAIN_MA);
                return 0;
            }
            __atomic_store_n(&gCam.pipe.flash_limit_ma, v, __ATOMIC_RELEASE);
        }
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "flash limit=%u mA\n", __atomic_load_n(&gCam.pipe.flash_limit_ma, __ATOMIC_ACQUIRE)));
        for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS && pos + 320u < cap; i++) {
            const QcomCamStreamHwState &h = gCam.pipe.streams[i].hw;
            if (h.flash_shots == 0u && h.flash_state == 0u && h.flash_rc == 0) continue;
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                "st=%u state=%u led=%u shots=%u rc=%d ma=%u from=%u until=%u fired=%u off=%llu low=%llu time=%u us gain=%u lux=%u cct=%u\n",
                i, h.flash_state, h.flash_led, h.flash_shots, h.flash_rc, h.flash_ma, h.flash_from, h.flash_until, h.flash_fired,
                static_cast<unsigned long long>(h.meter_last.exposure), static_cast<unsigned long long>(h.meter_low.exposure),
                h.still_plan[0].time_us, h.still_plan[0].gain_q8, h.flash_lux_idx, h.flash_awb.cct_k));
        }
        return 0;
    }

    /* noise [<sensor> <level per electron> <read noise at gain 1> <at gain 8>], Q16: measured with noise_ptc.py */
    if (strcmp(tok[0], "noise") == 0) {
        if (nt >= 5) {
            uint32_t v[4] = {};
            for (uint32_t k = 0u; k < 4u; k++) {
                bool ok = false;
                v[k] = dbgParseU32(tok[k + 1u], &ok);
                if (!ok || v[0] >= QCOM_CAM_SENSOR_COUNT) {
                    snprintf(out, cap, "usage: noise <sensor> <Q16> <Q16> <Q16>\n");
                    return 0;
                }
            }
            for (uint32_t k = 0u; k < 3u; k++) gCam.pipe.noise_q16[v[0]][k] = v[k + 1u];
        }
        uint32_t pos = 0u;
        for (uint32_t i = 0u; i < QCOM_CAM_SENSOR_COUNT && pos + 64u < cap; i++) {
            const uint32_t *q = gCam.pipe.noise_q16[i];
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "sensor %u: %#x %#x %#x\n", i, q[0], q[1], q[2]));
        }
        return 0;
    }

    if (strcmp(tok[0], "cfg2") == 0) {
        if (nt >= 2) {
            bool ok = false;
            const uint32_t v = dbgParseU32(tok[1], &ok);
            if (!ok) { snprintf(out, cap, "err: bad hex\n"); return 0; }
            __atomic_store_n(&gCam.pipe.dbg_flags2, v, __ATOMIC_RELEASE);
        }
        snprintf(out, cap, "dbg_flags2=0x%x\n", __atomic_load_n(&gCam.pipe.dbg_flags2, __ATOMIC_ACQUIRE));
        return 0;
    }

    if (strcmp(tok[0], "jpeg") == 0) { /* jpeg [0|1]: processes started after the change see it */
        if (nt >= 2) {
            bool ok = false;
            const uint32_t v = dbgParseU32(tok[1], &ok);
            if (!ok) { snprintf(out, cap, "err: bad hex\n"); return 0; }
            __atomic_store_n(&gCam.jpegEnabled, v != 0u ? 1u : 0u, __ATOMIC_RELEASE);
            gCam.jpegMaxUs = 0u;
        }
        snprintf(out, cap, "jpeg=%u done=%u failed=%u last_err=%#x irq=%#x spi=%u bytes=%u core_us=%u total_us=%u max_us=%u\n",
                 __atomic_load_n(&gCam.jpegEnabled, __ATOMIC_ACQUIRE), gCam.jpegDone, gCam.jpegFailed, gCam.jpegLastErr,
                 gCam.jpegLastIrq, gCam.jpegIrq ? 1u : 0u, gCam.jpegLastSize, gCam.jpegCoreUs, gCam.jpegTotalUs, gCam.jpegMaxUs);
        return 0;
    }

    if (strcmp(tok[0], "perf") == 0) {
        if (nt >= 2) {
            bool ok0 = false;
            const uint32_t v0 = dbgParseU32(tok[1], &ok0);
            if (ok0) __atomic_store_n(&gCam.pipe.dbg_perf0, v0, __ATOMIC_RELEASE);
        }
        if (nt >= 3) {
            bool ok1 = false;
            const uint32_t v1 = dbgParseU32(tok[2], &ok1);
            if (ok1) __atomic_store_n(&gCam.pipe.dbg_perf1, v1, __ATOMIC_RELEASE);
        }
        const uint32_t p0 = __atomic_load_n(&gCam.pipe.dbg_perf0, __ATOMIC_ACQUIRE);
        const uint32_t p1 = __atomic_load_n(&gCam.pipe.dbg_perf1, __ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE)) {
            if (nt >= 2) mmioWr32(&gCam, QCOM_CAM_REG_VFE0, 0x0100u, p0);
            if (nt >= 3) mmioWr32(&gCam, QCOM_CAM_REG_VFE0, 0x0118u, p1);
            snprintf(out, cap,
                     "p0: cfg=%#x pix=%u line=%u stall=%u alw=%u st=%#x\n"
                     "p1: cfg=%#x pix=%u line=%u stall=%u alw=%u st=%#x\n",
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0100u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0104u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0108u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x010Cu),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0110u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0114u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0118u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x011Cu),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0120u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0124u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0128u),
                     mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x012Cu));
        } else {
            snprintf(out, cap, "pwr=0 perf0=%#x perf1=%#x\n", p0, p1);
        }
        return 0;
    }

    if (strcmp(tok[0], "mem") == 0 && nt >= 3) {
        const DmaBuf *db = nullptr;
        if (strcmp(tok[1], "stats") == 0) db = &gCam.hwWork[0].stats;
        else if (strcmp(tok[1], "tp10") == 0) db = &gCam.hwWork[0].tp10[0];
        else if (strcmp(tok[1], "fstats") == 0) db = &gCam.hwWork[1].stats;
        else if (strcmp(tok[1], "tstats") == 0) db = &gCam.hwWork[3].stats;
        else if (strcmp(tok[1], "pd") == 0) db = &gCam.streamDma[0].pd[0];
        else if (strcmp(tok[1], "tpd") == 0) db = &gCam.streamDma[3].pd[0];
        if (!db || !db->va || db->bytes < 4u) {
            snprintf(out, cap, "err: buf not allocated\n");
            return 0;
        }
        bool ok = false;
        const uint32_t off = dbgParseU32(tok[2], &ok) & ~3u;
        uint32_t cnt = 8u;
        if (nt >= 4) {
            bool okc = false;
            const uint32_t c = dbgParseU32(tok[3], &okc);
            if (okc && c >= 1u && c <= 32u) cnt = c;
        }
        if (!ok || off >= db->bytes) {
            snprintf(out, cap, "err: off %#x >= %zu\n", off, db->bytes);
            return 0;
        }
        if (off + cnt * 4u > db->bytes) cnt = static_cast<uint32_t>((db->bytes - off) / 4u);
        dcacheCleanInv(db->va + off, cnt * 4u);
        uint32_t pos = 0u;
        pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s+%#x (iova=%#llx):",
                                              tok[1], off, static_cast<unsigned long long>(db->iova + off)));
        const uint32_t *w = reinterpret_cast<const uint32_t *>(db->va + off);
        for (uint32_t i = 0u; i < cnt && pos + 16u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s%08x",
                                                  (i % 4u == 0u) ? "\n  " : " ", w[i]));
        }
        if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        return 0;
    }

    /* af [stream]:            focus state, lens Hall position, PDAF result and the 5x5 CAF10 grid
     * af <stream> <dac|auto>: holds the lens at a position (the phase is measured on), or starts autofocus
     * af <stream> points:     distance and DAC of the factory focus calibration
     * af <stream> cal:        8x6 maps of the phase offset (thousandths) and the DCC of the current mode */
    if (strcmp(tok[0], "af") == 0) {
        bool ok = true;
        const uint32_t st = (nt >= 2) ? dbgParseU32(tok[1], &ok) : 0u;
        if (!ok || st >= QCOM_CAM_ACTIVE_STREAMS) {
            snprintf(out, cap, "usage: af [0..3] [dac | auto | cal | points | near 0|1 | win]\n");
            return 0;
        }
        if (nt >= 3 && strcmp(tok[2], "near") == 0) {
            if (nt >= 4) qcom_cam_af_single_window = (dbgParseU32(tok[3], &ok) == 0u) ? 1u : 0u;
            snprintf(out, cap, "near=%u\n", qcom_cam_af_single_window ? 0u : 1u);
            return 0;
        }
        if (nt >= 3 && strcmp(tok[2], "win") == 0) {
            const FuxiH16AfWindows &w = g_fuxi_h16_af_windows[st];
            uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "ch=%u count=%u mask=%#x face=%#x\n", w.channel, w.count, w.mask, w.face));
            for (uint32_t i = 0u; i < w.count && i < 16u && pos + 40u < cap; i++) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%u,%u %ux%u w=%u\n", w.rect[i][0], w.rect[i][1],
                                                      w.rect[i][2], w.rect[i][3], w.weight[i]));
            }
            return 0;
        }
        if (nt >= 3 && strcmp(tok[2], "cal") == 0) {
            IOLockLock(gCam.streamLock[st]);
            const QcomCamStreamState &cs = gCam.pipe.streams[st];
            const QcomCamPdafCal *cal = qcom_cam_pipeline_pdaf_cal(&gCam.pipe, cs.sensor_id);
            const QcomCamPdafMap *m = cal ? ((cs.pd_mode.pd_use_otp_ext && cal->ext.valid) ? &cal->ext : &cal->primary) : nullptr;
            uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "valid=%u ext=%u offsets=%u type=%u scalar=%d/256 q=%u\n",
                m ? m->valid : 0u, (cal && m == &cal->ext) ? 1u : 0u, m ? m->has_offsets : 0u, cs.pd_mode.cal_type,
                static_cast<int>(cs.pd_mode.pd_offset_q8), m ? m->dcc_q_format : 0u));
            const int32_t *o = !m ? nullptr : cs.pd_mode.cal_type == 0u ? m->off_cal0_h_q16
                                            : cs.pd_mode.cal_type == 2u ? m->off_cal2_h_q16 : m->off_cal1_h_q16;
            for (uint32_t i = 0u; m && i < 2u * FUXI_EEPROM_PDAF_DCC_NODES && pos + 16u < cap; i++) {
                const int v = (i < FUXI_EEPROM_PDAF_DCC_NODES)
                                  ? static_cast<int>((static_cast<int64_t>(o[i]) * 1000) / 65536)
                                  : static_cast<int>(m->dcc_h_q[i - FUXI_EEPROM_PDAF_DCC_NODES]);
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%d%s", v,
                                                      (i % FUXI_EEPROM_PDAF_DCC_W == FUXI_EEPROM_PDAF_DCC_W - 1u) ? "\n" : " "));
            }
            IOLockUnlock(gCam.streamLock[st]);
            return 0;
        }
        if (nt >= 3 && strcmp(tok[2], "points") == 0) {
            IOLockLock(gCam.streamLock[st]);
            const QcomCamEepromCal c = gCam.pipe.eeprom[gCam.pipe.streams[st].sensor_id];
            IOLockUnlock(gCam.streamLock[st]);
            uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "valid=%u inf=%u macro=%u points=%u\n",
                                                          c.af_valid, c.af_inf_dac, c.af_macro_dac, c.af_point_cnt));
            for (uint32_t i = 0u; i < c.af_point_cnt && pos + 32u < cap; i++) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%u:%u\n", c.af_point_dist[i], c.af_point_dac[i]));
            }
            return 0;
        }
        if (nt >= 3) {
            const int on = strcmp(tok[2], "auto") == 0 ? 1 : 0;
            const uint32_t dac = on ? 0u : dbgParseU32(tok[2], &ok);
            if (ok && dac <= 1023u) {
                (void)qcom_camera_set_focus_auto(st, on);
                if (!on) (void)qcom_camera_set_focus_dac(st, static_cast<uint16_t>(dac));
            }
        }
        IOLockLock(gCam.streamLock[st]);
        const QcomCamStreamState &s = gCam.pipe.streams[st];
        const bool live = __atomic_load_n(&s.streaming, __ATOMIC_ACQUIRE) != 0;
        uint16_t hall = 0u;
        const uint32_t herr = live ? qcom_cam_vcm_read_hall_ex(&gCam.pipe.ops, s.sensor_id, s.af.vcm_data_bits, &hall)
                                   : 0xFFFFu;
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap,
            "st=%u live=%d phase=%u auto=%u cont=%u now=%u dac=%u hall=%u(err=%#x) inf=%u macro=%u best=%u cm=%u\n"
            "roi src=%u %u,%u %ux%u score=%llu best_score=%llu locked=%llu luma=%u frames=%u\n"
            "caf=%u pd=%u ring=%u pd_frames=%u valid=%u conf=%u/%u raw=%d corr=%d dcc=%d delta=%d ref=%d sign=%d/%u us=%u\n"
            "step=%u/%u first=%u ok=%u scan n=%u best=%u pass=%u far=%u rev=%u fine=%u wait=%u noise=%u ae=%u/%u bv=%u temp=%d/%d(%u)"
            " turns=%u scene=%u/%u,%u spot=%u\n"
            "win conf=%u near=%d far=%d multi=%u deep=%u sel=%u,%u %ux%u zero=%d retry=%u conflict=%u\n",
            st, live ? 1 : 0, static_cast<unsigned>(s.af.phase), s.af.auto_enabled, s.af.continuous, s.af.now_active,
            s.af.cur_dac, hall, herr, s.af.inf_dac, s.af.macro_dac, s.af.best_dac,
            qcom_cam_af_distance_cm_q8(&s.af, s.af.cur_dac) / 256u,
            static_cast<unsigned>(s.af.roi.source), s.af.roi.x_q16, s.af.roi.y_q16, s.af.roi.w_q16, s.af.roi.h_q16,
            static_cast<unsigned long long>(s.af.last_score), static_cast<unsigned long long>(s.af.best_score),
            static_cast<unsigned long long>(s.af.locked_score), s.last_metrics.avg_luma10, s.hw.ife_frames,
            s.hw.caf_active, s.pd_active, s.pd_ring_count, s.pd_frames,
            s.af.last_pdaf.valid, s.af.last_pdaf.conf_q10, s.af.last_pdaf.conf_min, static_cast<int>(s.af.last_pdaf.pd_raw_q8),
            static_cast<int>(s.af.last_pdaf.pd_corr_q8), static_cast<int>(s.af.last_pdaf.dcc_q),
            static_cast<int>(s.af.last_pdaf.delta_dac), static_cast<int>(s.af.pd_ref_dac), static_cast<int>(s.af.dcc_sign),
            s.af.dcc_sign_verified,
            gCam.pipe.af_jobs[st].time_us,
            s.af.scan.pos, s.af.lens_steps, s.af.first_run, s.af.lock_ok, s.af.scan.n, s.af.scan.best, s.af.scan.pass,
            s.af.scan.far, s.af.scan.reversed, s.af.scan.fine, s.af.scan.wait_ae, s.af.scan.noise, s.af.ae_settled,
            s.af.ae_error, s.af.bv_q8, static_cast<int>(s.af.temp_c), static_cast<int>(s.af.temp_start_c), s.af.temp_valid,
            s.af.pd_turns, s.af.scene_diff_q8, s.af.scene_state,
            s.af.scene_cnt, s.af.spotlight,
            s.af.last_pdaf.win_conf, s.af.last_pdaf.near_steps, s.af.last_pdaf.far_steps, s.af.last_pdaf.multi_depth,
            s.af.last_pdaf.deep_frames, s.af.last_pdaf.win_x_q16, s.af.last_pdaf.win_y_q16, s.af.last_pdaf.win_w_q16,
            s.af.last_pdaf.win_h_q16, static_cast<int>(s.af.verify_zero_dac), s.af.ref_retry, s.af.pd_conflict));
        for (uint32_t i = 0u; i < s.af.scan.n && pos + 48u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%u:%llu/%u%s", s.af.scan.step[i],
                static_cast<unsigned long long>(s.af.scan.fv[i]), s.af.scan.trend[i],
                (i % 8u == 7u || i + 1u == s.af.scan.n) ? "\n" : " "));
        }
        if (live && s.hw.caf_active && s.hw.bufs.stats_va) {
            const auto *c = reinterpret_cast<const QcomCamIfe780CafRoiCell *>(s.hw.bufs.stats_va + QCOM_CAM_STATS_OFF_CAF10);
            for (uint32_t i = 0u; i < IFE780_CAF10_ROI_CELLS && pos + 64u < cap; i++) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%llu/%u%s",
                    static_cast<unsigned long long>((c[i].h1_sum_sq + c[i].v_sum_sq) & 0x1FFFFFFFFFFull),
                    static_cast<unsigned>((c[i].h1_meta_sum >> 39) & 0x7FFFFFu),
                    (i % IFE780_CAF10_ROI_GRID == IFE780_CAF10_ROI_GRID - 1u) ? "\n" : " "));
            }
        }
        IOLockUnlock(gCam.streamLock[st]);
        return 0;
    }

    /* dcal <stream> <from> <to>: address of a dual camera calibration block in the EEPROM of the module (hex, read only) */
    if (strcmp(tok[0], "dcal") == 0) {
        bool ok = nt >= 4;
        const uint32_t st = ok ? dbgParseU32(tok[1], &ok) : 0u;
        const uint32_t from = ok ? dbgParseU32(tok[2], &ok) : 0u, to = ok ? dbgParseU32(tok[3], &ok) : 0u;
        if (!ok || st >= QCOM_CAM_ACTIVE_STREAMS || from >= to || to > 0x10000u) {
            snprintf(out, cap, "usage: dcal [0..3] <from> <to>\n");
            return 0;
        }
        IOLockLock(gCam.streamLock[st]);
        uint32_t off = 0xFFFFFFFFu;
        const bool live = __atomic_load_n(&gCam.pipe.streams[st].streaming, __ATOMIC_ACQUIRE) != 0;
        const uint32_t err = live ? qcom_cam_eeprom_find_dual_cal(&gCam.pipe.ops, gCam.pipe.streams[st].sensor_id, from, to, &off)
                                  : 0xFFFFu;
        IOLockUnlock(gCam.streamLock[st]);
        snprintf(out, cap, "st=%u live=%u err=%#x found=%u at=%#x\n", st, live ? 1u : 0u, err, off != 0xFFFFFFFFu ? 1u : 0u, off);
        return 0;
    }

    /* i2c <stream> [aon] <register> [value | n <count>]: a register of the sensor of a running stream, or up to 16 in a row. aon is
     * the second address of the front sensor. */
    if (strcmp(tok[0], "i2c") == 0) {
        const int a = (nt >= 3 && strcmp(tok[2], "aon") == 0) ? 3 : 2;
        bool ok = nt > a;
        const uint32_t st = ok ? dbgParseU32(tok[1], &ok) : 0u;
        uint32_t reg = 0u, val = 0u, n = 1u;
        const bool many = nt > a + 2 && strcmp(tok[a + 1], "n") == 0, write = nt > a + 1 && !many;
        if (ok) reg = dbgParseU32(tok[a], &ok);
        if (ok && many) n = dbgParseU32(tok[a + 2], &ok);
        if (ok && write) val = dbgParseU32(tok[a + 1], &ok);
        const QcomCamSensorDesc *d = (ok && st < QCOM_CAM_ACTIVE_STREAMS) ? qcom_cam_sensor_desc(gCam.pipe.streams[st].sensor_id) : nullptr;
        const uint8_t addr = d ? ((a == 3) ? d->aon_i2c_addr7 : d->i2c_addr7) : uint8_t{0};
        const uint8_t width = (d && d->id == QCOM_CAM_REAR_TELE) ? 2u : 1u; /* S5K3K1 has 16-bit registers */
        if (addr == 0u || n < 1u || n > 16u || reg + n * width > 0x10000u || val > ((width == 2u) ? 0xFFFFu : 0xFFu)) {
            snprintf(out, cap, "usage: i2c [0..3] [aon] <register> [value | n 1..16]\n");
            return 0;
        }
        IOLockLock(gCam.streamLock[st]);
        if (__atomic_load_n(&gCam.pipe.streams[st].streaming, __ATOMIC_ACQUIRE) == 0) {
            IOLockUnlock(gCam.streamLock[st]);
            snprintf(out, cap, "err: stream %u is off\n", st);
            return 0;
        }
        uint32_t werr = 0u, pos = 0u;
        if (write) {
            werr = qcom_cam_cci_write_reg(&gCam.pipe.ops, d->cci_region, d->cci_master, addr, static_cast<uint16_t>(reg),
                                          static_cast<uint16_t>(val), width);
            pos += static_cast<uint32_t>(snprintf(out, cap, "write err=%#x\n", werr));
        }
        for (uint32_t i = 0u; i < n && pos + 32u < cap; i++) {
            const uint32_t r = reg + i * width;
            uint8_t b[2]{};
            const uint32_t err = qcom_cam_cci_read_reg(&gCam.pipe.ops, d->cci_region, d->cci_master, addr,
                                                       static_cast<uint16_t>(r), 2u, b, width);
            const uint32_t v = (width == 2u) ? (static_cast<uint32_t>(b[0]) << 8 | b[1]) : b[0];
            pos += static_cast<uint32_t>(err != 0u ? snprintf(out + pos, cap - pos, "%#06x err=%#x\n", r, err)
                                                   : snprintf(out + pos, cap - pos, "%#06x=%#x\n", r, v));
        }
        IOLockUnlock(gCam.streamLock[st]);
        return 0;
    }

    /* rail: supplies of the cameras, whether RPMh answered, and what the regulator itself reports (read only) */
    if (strcmp(tok[0], "rail") == 0) {
        uint32_t cnt = 0u, pos = 0u;
        const QcomCamRailSpec *r = qcom_cam_hw_rail_specs(&cnt);
        const uint32_t on = gCam.pipe.power.rail_on;
        for (uint32_t i = 0u; i < cnt && pos + 96u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s want=%u ack=%u", r[i].name, r[i].mv, (on >> i) & 1u));
            uint8_t v[5]{};
            static const uint8_t regs[5] QCOM_CAM_RO_DATA = { 0x08u, 0x40u, 0x41u, 0x45u, 0x46u };
            const uint32_t ppid = pmicRailPpid(r[i].name);
            bool good = ppid != 0u;
            for (uint32_t k = 0u; k < 5u && good; k++) good = pmicRead8(ppid, regs[k], &v[k]);
            if (good) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, " ready=%u ocp=%u mv=%u mode=%u en=%u st=%#x",
                    (v[0] >> 7) & 1u, (v[0] >> 5) & 1u, static_cast<uint32_t>(v[2]) << 8 | v[1], v[3], (v[4] >> 7) & 1u, v[0]));
            } else if (ppid != 0u) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, " pmic: no answer"));
            }
            if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        }
        return 0;
    }

    /* tele [auto|never|always]: lens advised from 3x, by the subject distance or fixed */
    if (strcmp(tok[0], "tele") == 0) {
        static const char *const names[] = { "auto", "never", "always" };
        for (uint32_t i = 0u; nt >= 2 && i < 3u; i++) {
            if (strcmp(tok[1], names[i]) == 0) __atomic_store_n(&qcom_cam_tele_choice, i, __ATOMIC_RELAXED);
        }
        const uint32_t now = __atomic_load_n(&qcom_cam_tele_choice, __ATOMIC_RELAXED);
        snprintf(out, cap, "tele=%s\n", names[now < 3u ? now : 0u]);
        return 0;
    }

    if (strcmp(tok[0], "ae") == 0) {
        bool ok = true;
        const uint32_t st = (nt >= 2) ? dbgParseU32(tok[1], &ok) : 0u;
        if (!ok || st >= QCOM_CAM_ACTIVE_STREAMS) {
            snprintf(out, cap, "usage: ae [0..3]\n");
            return 0;
        }
        IOLockLock(gCam.streamLock[st]);
        const QcomCamStreamState &s = gCam.pipe.streams[st];
        const QcomCamAeState &ae = s.ae;
        snprintf(out, cap,
            "st=%u live=%d f=%u auto=%u lock=%u man=%u set=%u roi=%u band=%u afd=%u/%u c=%u/%u/%u hz=%u\n"
            "lines=%u/%u gain=%u dg=%u/%u shut=%u us line=%u ns step=%u/%u bias=%d adrc=%u\n"
            "luma=%u/%u avg10=%u p05=%u p98=%u sat=%u lux=%u/%u\n"
            "awb r=%u g=%u b=%u cct=%u\n",
            st, __atomic_load_n(&s.streaming, __ATOMIC_ACQUIRE) != 0 ? 1 : 0, s.hw.ife_frames,
            ae.auto_enabled, ae.locked, ae.manual_mode, ae.settled, ae.roi_active,
            static_cast<unsigned>(ae.antiband), static_cast<unsigned>(s.hw.afd.state), s.hw.afd_hz,
            s.hw.afd.confirm_50, s.hw.afd.confirm_60, s.hw.afd.confirm_clear, s.hw.afd.spectral_hz,
            ae.cur_lines, ae.max_lines, ae.cur_gain_q8, ae.cur_sensor_dgain_q8, ae.cur_isp_dgain_q8,
            static_cast<unsigned>(ae.cur_shutter_ns / 1000u), ae.line_time_ns, ae.band_step_50hz, ae.band_step_60hz,
            static_cast<int>(ae.ev_bias_q8), ae.adrc_q8, ae.measured_luma8, ae.target_luma8, s.last_metrics.avg_luma10,
            s.last_metrics.p05_luma8, s.last_metrics.p98_luma8, s.last_metrics.sat_ratio_q10, ae.lux_idx, ae.est_lux,
            s.last_metrics.wb_gains_q12[0], s.last_metrics.wb_gains_q12[1], s.last_metrics.wb_gains_q12[2],
            s.last_metrics.est_cct_k);
        IOLockUnlock(gCam.streamLock[st]);
        return 0;
    }

    /* lsc [stream]                 colour state: EEPROM AWB, lux index, CCT, uploaded LSC mesh, matrix
     * lsc <stream> cal|ext|hw <ch>  17x13 values of one channel (0 R, 1 Gr, 2 Gb, 3 B): EEPROM mesh at 0x0060,
     *                              EEPROM mesh at 0x0750 (both in readout order), hardware gains Q10 */
    if (strcmp(tok[0], "lsc") == 0) {
        bool ok = true;
        const uint32_t st = (nt >= 2) ? dbgParseU32(tok[1], &ok) : 0u;
        if (!ok || st >= QCOM_CAM_ACTIVE_STREAMS) {
            snprintf(out, cap, "usage: lsc [0..3] [cal|ext|hw 0..3]\n");
            return 0;
        }
        IOLockLock(gCam.streamLock[st]);
        const QcomCamStreamState &s = gCam.pipe.streams[st];
        const QcomCamLscCal &cal = gCam.pipe.lsc_cal[s.sensor_id];
        uint32_t pos = 0u;
        if (nt >= 4) {
            const uint32_t ch = dbgParseU32(tok[3], &ok);
            const uint16_t *v = nullptr;
            if (ok && ch < 4u) {
                if (strcmp(tok[2], "cal") == 0 && cal.valid[0]) v = cal.mesh[0][ch];
                else if (strcmp(tok[2], "ext") == 0 && cal.valid[1]) v = cal.mesh[1][ch];
                else if (strcmp(tok[2], "hw") == 0 && s.lsc.table.valid) v = s.lsc.table.gain_q10[ch];
            }
            if (!v) pos = static_cast<uint32_t>(snprintf(out, cap, "err: no data\n"));
            for (uint32_t i = 0u; v && i < FUXI_EEPROM_LSC_NODES && pos + 8u < cap; i++) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%u%s", v[i],
                    (i % FUXI_EEPROM_LSC_W == FUXI_EEPROM_LSC_W - 1u) ? "\n" : " "));
            }
        } else {
            const QcomCamEepromCal &e = gCam.pipe.eeprom[s.sensor_id];
            pos = static_cast<uint32_t>(snprintf(out, cap,
                "st=%u module=%#x awb_valid=%u rg=%u bg=%u gbgr=%u lsc cal=%u ext=%u\n"
                "lux=%u cct=%u awb rg=%d bg=%d hw valid=%u bank=%u uploads=%u\n"
                "ccm %d %d %d / %d %d %d / %d %d %d\n",
                st, e.module_id, e.awb_valid, e.awb_rg_q10, e.awb_bg_q10, e.awb_gbgr_q10, cal.valid[0], cal.valid[1],
                s.lsc.lux_idx, s.lsc.cct_k, s.awb.filt_rg_q16, s.awb.filt_bg_q16,
                s.lsc.table.valid, s.lsc.bank, s.lsc.uploads,
                s.awb.ccm_q10[0], s.awb.ccm_q10[1], s.awb.ccm_q10[2], s.awb.ccm_q10[3], s.awb.ccm_q10[4],
                s.awb.ccm_q10[5], s.awb.ccm_q10[6], s.awb.ccm_q10[7], s.awb.ccm_q10[8]));
            static const uint8_t kNode[5] QCOM_CAM_RO_DATA = { 0u, 16u, 110u, 204u, 220u };
            for (uint32_t ch = 0u; ch < 4u && pos + 96u < cap; ch++) {
                const uint16_t *h = s.lsc.table.gain_q10[ch];
                const uint16_t *m = cal.mesh[0][ch];
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                    "%c hw tl/tr/c/bl/br %u %u %u %u %u  eeprom %u %u %u %u %u\n", "RrbB"[ch],
                    h[kNode[0]], h[kNode[1]], h[kNode[2]], h[kNode[3]], h[kNode[4]],
                    m[kNode[0]], m[kNode[1]], m[kNode[2]], m[kNode[3]], m[kNode[4]]));
            }
        }
        IOLockUnlock(gCam.streamLock[st]);
        return 0;
    }

    if (strcmp(tok[0], "latch") == 0) {
        if (nt >= 2 && strcmp(tok[1], "clr") == 0) {
            for (uint32_t v = 0u; v < 2u; v++) {
                __atomic_store_n(&gCam.pipe.vfe_top_st0_seen[v], 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_top_st1_seen[v], 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_top_err_seen[v], 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_bus_st0_seen[v], 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_bus_st1_seen[v], 0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_ccif_seen[v],    0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_ovf_seen[v],     0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_isz_seen[v],     0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_latch_cnt[v],    0u, __ATOMIC_RELAXED);
                __atomic_store_n(&gCam.pipe.vfe_err_cnt[v],      0u, __ATOMIC_RELAXED);
                for (uint32_t w = 0u; w < 10u; w++) {
                    __atomic_store_n(&gCam.pipe.vfe_wm_err_dbg1[v][w], 0u, __ATOMIC_RELAXED);
                    __atomic_store_n(&gCam.pipe.vfe_wm_as0_seen[v][w], 0u, __ATOMIC_RELAXED);
                    __atomic_store_n(&gCam.pipe.vfe_wm_as3_seen[v][w], 0u, __ATOMIC_RELAXED);
                }
                for (uint32_t k = 0u; k < 4u; k++) {
                    __atomic_store_n(&gCam.pipe.vfe_wm_stats_as0[v][k], 0u, __ATOMIC_RELAXED);
                }
            }
            snprintf(out, cap, "latch cleared\n");
            return 0;
        }
        uint32_t pos = 0u;
        for (uint32_t v = 0u; v < 2u && pos + 160u < cap; v++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                "vfe%u: lc=%u ec=%u t0=%#x t1=%#x te=%#x b0=%#x b1=%#x ccif=%#x ovf=%#x isz=%#x st=%#x/%#x/%#x/%#x\n",
                v,
                __atomic_load_n(&gCam.pipe.vfe_latch_cnt[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_err_cnt[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_top_st0_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_top_st1_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_top_err_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_bus_st0_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_bus_st1_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_ccif_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_ovf_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_isz_seen[v], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_wm_stats_as0[v][0], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_wm_stats_as0[v][1], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_wm_stats_as0[v][2], __ATOMIC_RELAXED),
                __atomic_load_n(&gCam.pipe.vfe_wm_stats_as0[v][3], __ATOMIC_RELAXED)));
            for (uint32_t w = 0u; w < 10u && pos + 64u < cap; w++) {
                const uint32_t d1  = __atomic_load_n(&gCam.pipe.vfe_wm_err_dbg1[v][w], __ATOMIC_RELAXED);
                const uint32_t as0 = __atomic_load_n(&gCam.pipe.vfe_wm_as0_seen[v][w], __ATOMIC_RELAXED);
                const uint32_t as3 = __atomic_load_n(&gCam.pipe.vfe_wm_as3_seen[v][w], __ATOMIC_RELAXED);
                if (d1 || as0 || as3) {
                    pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                        "  v%u.w%u: d1=%#x as0=%#x as3=%#x\n", v, w, d1, as0, as3));
                }
            }
        }
        return 0;
    }

    if (!__atomic_load_n(&gCam.hwPowered, __ATOMIC_ACQUIRE)) {
        snprintf(out, cap, "err: hwPowered=0 (open Camera first)\n");
        return 0;
    }

    if (strcmp(tok[0], "r") == 0 && nt >= 3) {
        const int rgn = dbgLookupRegion(tok[1]);
        bool ok = false;
        const uint32_t off = dbgParseU32(tok[2], &ok) & ~3u;
        uint32_t cnt = 1u;
        if (nt >= 4) {
            bool okc = false;
            const uint32_t c = dbgParseU32(tok[3], &okc);
            if (okc && c >= 1u && c <= 32u) cnt = c;
        }
        if (rgn < 0 || !ok || off + cnt * 4u > gCam.reg[rgn].sz) {
            snprintf(out, cap, "err: bad rgn/off\n");
            return 0;
        }
        if (rgn == static_cast<int>(QCOM_CAM_REG_IPE0)) {
            const uint32_t gd = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR);
            const uint32_t nh = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_AHB_CBCR);
            const uint32_t nf = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_IPE_NPS_FAST_AHB_CBCR);
            if ((gd & 0x80000000u) == 0u || (nh & 0x80000000u) != 0u || (nf & 0x80000000u) != 0u) {
                snprintf(out, cap, "err: ipe0 clk off gd=%#x nh=%#x nf=%#x\n", gd, nh, nf);
                return 0;
            }
        } else if (rgn == static_cast<int>(QCOM_CAM_REG_BPS)) {
            const uint32_t gd = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR);
            const uint32_t ah = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_BPS_AHB_CBCR);
            const uint32_t fa = mmioRd32(&gCam, QCOM_CAM_REG_CAMCC, CAMCC_BPS_FAST_AHB_CBCR);
            if ((gd & 0x80000000u) == 0u || (ah & 0x80000000u) != 0u || (fa & 0x80000000u) != 0u) {
                snprintf(out, cap, "err: bps clk off gd=%#x ah=%#x fa=%#x\n", gd, ah, fa);
                return 0;
            }
        }
        uint32_t pos = 0u;
        for (uint32_t i = 0u; i < cnt && pos + 24u < cap; i++) {
            const uint32_t o = off + i * 4u;
            const uint32_t v = mmioRd32(&gCam, static_cast<uint32_t>(rgn), o);
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s%#06x=%08x",
                                                  (i % 4u == 0u) ? (i ? "\n" : "") : " ", o, v));
        }
        if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        return 0;
    }

    if (strcmp(tok[0], "w") == 0 && nt >= 4) {
        const int rgn = dbgLookupRegion(tok[1]);
        bool oko = false, okv = false;
        const uint32_t off = dbgParseU32(tok[2], &oko) & ~3u;
        const uint32_t val = dbgParseU32(tok[3], &okv);
        if (rgn < 0 || !oko || !okv || off + 4u > gCam.reg[rgn].sz) {
            snprintf(out, cap, "err: bad rgn/off/val\n");
            return 0;
        }
        mmioWr32(&gCam, static_cast<uint32_t>(rgn), off, val);
        const uint32_t rb = mmioRd32(&gCam, static_cast<uint32_t>(rgn), off);
        snprintf(out, cap, "wr %s+%#x <- %#x (rb=%#x)\n", tok[1], off, val, rb);
        return 0;
    }

    if (strcmp(tok[0], "rup") == 0) {
        const uint32_t s0 = __atomic_load_n(&gCam.pipe.csid_sof_cnt, __ATOMIC_RELAXED);
        const uint32_t v0 = __atomic_load_n(&gCam.pipe.ife_vid_cnt, __ATOMIC_RELAXED);
        const uint32_t d0 = __atomic_load_n(&gCam.pipe.ife_disp_cnt, __ATOMIC_RELAXED);
        mmioWr32(&gCam, QCOM_CAM_REG_CSID0, CSID780_RUP_AUP_CMD, CSID780_RUP_AUP_IPP);
        opsMsleep(&gCam, 120u);
        const uint32_t s1 = __atomic_load_n(&gCam.pipe.csid_sof_cnt, __ATOMIC_RELAXED);
        const uint32_t v1 = __atomic_load_n(&gCam.pipe.ife_vid_cnt, __ATOMIC_RELAXED);
        const uint32_t d1 = __atomic_load_n(&gCam.pipe.ife_disp_cnt, __ATOMIC_RELAXED);
        snprintf(out, cap, "rup: sof %u->%u disp %u->%u vid %u->%u csid0_rup=%#x ipp_st=%#x bd=%#x\n",
                 s0, s1, d0, d1, v0, v1,
                 mmioRd32(&gCam, QCOM_CAM_REG_CSID0, CSID780_RUP_AUP_CMD),
                 mmioRd32(&gCam, QCOM_CAM_REG_CSID0, CSID780_IPP_IRQ_STATUS),
                 mmioRd32(&gCam, QCOM_CAM_REG_CSID0, CSID780_BUF_DONE_IRQ_STATUS));
        return 0;
    }

    if (strcmp(tok[0], "sweep") == 0) {
        uint32_t pos = 0u;
        pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
            "sof=%u d=%u v=%u dbg=%#x\n"
            "csid0: rup=%#x cfg0=%#x ctrl=%#x cfg1=%#x d0=%#x d1=%#x halt=%#x fm=%#x/%#x/%#x\n"
            "vfe0: c0=%#x ds=%#x/%#x fc=%#x/%#x viol=%#x bst=%#x/%#x berr=%#x/%#x/%#x\n",
            __atomic_load_n(&gCam.pipe.csid_sof_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.ife_disp_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.ife_vid_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_flags, __ATOMIC_ACQUIRE),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0018u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0300u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0304u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0310u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0344u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0340u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0348u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x038Cu),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0390u),
            mmioRd32(&gCam, QCOM_CAM_REG_CSID0, 0x0394u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0024u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0054u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0058u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x005Cu),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0060u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0064u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0C28u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0C2Cu),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0C64u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0C68u),
            mmioRd32(&gCam, QCOM_CAM_REG_VFE0, 0x0C70u)));
        uint8_t wms[10];
        wms[0] = 0u;  wms[1] = 1u;  wms[2] = 4u;  wms[3] = 5u;  wms[4] = 8u;
        wms[5] = 10u; wms[6] = 11u; wms[7] = 14u; wms[8] = 18u; wms[9] = 19u;
        for (uint32_t k = 0u; k < 10u && pos + 64u < cap; k++) {
            const uint32_t b = IFE780_WM_BASE(wms[k]);
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                "wm%u: cfg=%#x addr=%#x as0=%#x d0=%#x d1=%#x\n",
                wms[k],
                mmioRd32(&gCam, QCOM_CAM_REG_VFE0, b + 0x00u),
                mmioRd32(&gCam, QCOM_CAM_REG_VFE0, b + 0x04u),
                mmioRd32(&gCam, QCOM_CAM_REG_VFE0, b + 0x74u),
                mmioRd32(&gCam, QCOM_CAM_REG_VFE0, b + 0x88u),
                mmioRd32(&gCam, QCOM_CAM_REG_VFE0, b + 0x8Cu)));
        }
        return 0;
    }

    if (strcmp(tok[0], "ipe") == 0) {
        const QcomCamStreamHwState &hw = gCam.pipe.streams[0].hw;
        const uint32_t sess = hw.icp_ipe_sess;
        const uint32_t s_st = (sess < QCOM_CAM_ICP_MAX_SESSIONS) ? static_cast<uint32_t>(gCam.pipe.icp.sessions[sess].state) : 0xFFu;
        const uint32_t s_fw = (sess < QCOM_CAM_ICP_MAX_SESSIONS) ? gCam.pipe.icp.sessions[sess].fw_handle : 0u;
        const uint32_t s_if = (sess < QCOM_CAM_ICP_MAX_SESSIONS) ? gCam.pipe.icp.sessions[sess].in_flight_frames : 0u;
        const uint32_t s_er = (sess < QCOM_CAM_ICP_MAX_SESSIONS) ? gCam.pipe.icp.sessions[sess].last_error : 0u;
        uint32_t qr[3] = { 0u, 0u, 0u }, qw[3] = { 0u, 0u, 0u };
        if (gCam.pipe.icp.mem.qtbl_va != nullptr) {
            for (uint32_t q = 0u; q < 3u; q++) {
                qr[q] = gCam.pipe.icp.mem.qtbl_va->qhdr[q].qhdr_read_idx;
                qw[q] = gCam.pipe.icp.mem.qtbl_va->qhdr[q].qhdr_write_idx;
            }
        }
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 0, &fi);
        const uint32_t cb_fsr = fi.fsr;
        const uint32_t cb_syn = fi.fsynr0;
        const uint32_t cb_sy1 = fi.fsynr1;
        const uint64_t cb_far = fi.far;
        const QcomCamSmmuDomain &icp_dom = gCam.pipe.smmu.domains[QCOM_CAM_SMMU_CB_ICP];
        const uint32_t cbb = icp_dom.cb_mmio_base;
        const uint32_t cb_sctlr = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_SCTLR) : 0u;
        const uint32_t cb_tcr   = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TCR) : 0u;
        const uint32_t cb_tt0l  = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TTBR0_LO) : 0u;
        const uint32_t cb_tt0h  = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, cbb + QCOM_CAM_SMMU_CB_TTBR0_HI) : 0u;
        const uint32_t gr_gfsr  = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFSR) : 0u;
        const uint32_t gr_gfarl = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFAR_LO) : 0u;
        const uint32_t gr_gfarh = gCam.pipe.smmu.initialized ? mmioRd32(&gCam, QCOM_CAM_REG_APPS_SMMU, QCOM_CAM_SMMU_GR0_GFAR_HI) : 0u;
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap,
            "path=%u icp_rdy=%u sys=%u sess=%u st=%u fwh=%#x inf=%u serr=%#x io_cfg=%u\n"
            "cnt: ife=%u ipe=%u zc=%u zcq=%u sdrop=%u bdrop=%u cfg_cnt=%u sub_cnt=%u done_cnt=%u\n"
            "rc: cfg_rc=%d sub_rc=%d cfg_err=%#x done_err=%#x sreq=%#x creq=%#x\n"
            "buf: tp10=%#x work=%#x/%#x is_scr=%u y=%#llx uv=%#llx wh=%ux%u fmt=%#x vid=%ux%u/%#x\n"
            "hfi: tx=%u rx=%u q0=%u/%u q1=%u/%u q2=%u/%u\n"
            "smmu_icp: cb=%u asid=%u fsr=%#x s0=%#x s1=%#x far=%#llx sctlr=%#x tcr=%#x tt0=%#x:%08x gf=%#x/%#x:%08x\n",
            static_cast<unsigned>(hw.exec_path),
            gCam.pipe.icp_ready, gCam.pipe.icp.sys_init_done,
            sess, s_st, s_fw, s_if, s_er, hw.ipe_io_configured,
            hw.ife_frames, hw.ipe_frames, hw.zero_copy_done, hw.zc_count, hw.scratch_drops, hw.ipe_busy_drops,
            __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_sub_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_rc, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_sub_rc, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_err, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_err, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_scratch_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_cdm_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_tp10_iova, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_work_iova, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_work_bytes, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_is_scratch, __ATOMIC_RELAXED),
            static_cast<unsigned long long>(__atomic_load_n(&gCam.pipe.dbg_ipe_tgt_y, __ATOMIC_RELAXED)),
            static_cast<unsigned long long>(__atomic_load_n(&gCam.pipe.dbg_ipe_tgt_uv, __ATOMIC_RELAXED)),
            (__atomic_load_n(&gCam.pipe.dbg_ipe_tgt_wh, __ATOMIC_RELAXED) >> 16),
            (__atomic_load_n(&gCam.pipe.dbg_ipe_tgt_wh, __ATOMIC_RELAXED) & 0xFFFFu),
            __atomic_load_n(&gCam.pipe.dbg_ipe_tgt_fmt, __ATOMIC_RELAXED),
            (__atomic_load_n(&gCam.pipe.dbg_ipe_vid_wh, __ATOMIC_RELAXED) >> 16),
            (__atomic_load_n(&gCam.pipe.dbg_ipe_vid_wh, __ATOMIC_RELAXED) & 0xFFFFu),
            __atomic_load_n(&gCam.pipe.dbg_ipe_vid_fmt, __ATOMIC_RELAXED),
            gCam.pipe.icp.tx_packets, gCam.pipe.icp.rx_packets,
            qr[0], qw[0], qr[1], qw[1], qr[2], qw[2],
            fi.cb_idx, fi.asid, cb_fsr, cb_syn, cb_sy1,
            static_cast<unsigned long long>(cb_far),
            cb_sctlr, cb_tcr, cb_tt0h, cb_tt0l, gr_gfsr, gr_gfarh, gr_gfarl));
        for (uint32_t i = 0u; i < QCOM_CAM_ACTIVE_STREAMS && pos + 320u < cap; i++) {
            const QcomCamStreamHwState &sh = gCam.pipe.streams[i].hw;
            if (!sh.hw_active) continue;
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                "s%u: ife=%u ipe=%u sdrop=%u bdrop=%u skip=%u/%u slots=%u hw=%u open=%#x rdy=%u arm=%u/%u done=%u sub=%#x "
                "fly=%u%u%u%u:%u%u%u%u ev=%#x sof=%u armed=%u none=%u pend=%u rc=%d unarmed=%u same=%u still=%u q=%u plan=%u/%u redo=%u\n",
                i, sh.ife_frames, sh.ipe_frames, sh.scratch_drops, sh.ipe_busy_drops, sh.skipped_frames, sh.frame_skip,
                sh.bufs.tp10_slots,
                sh.tp10_hw_slot, sh.tp10_open_mask, sh.tp10_ready_slot, sh.tp10_next_armed, sh.tp10_armed_slot, sh.done_slot,
                sh.tp10_submit_mask, sh.inflight_ipe_valid[0], sh.inflight_ipe_valid[1], sh.inflight_ipe_valid[2],
                sh.inflight_ipe_valid[3], sh.inflight_ipe_tp10_slot[0], sh.inflight_ipe_tp10_slot[1],
                sh.inflight_ipe_tp10_slot[2], sh.inflight_ipe_tp10_slot[3], sh.pending_events, sh.sof_steps,
                sh.arm_cnt, sh.arm_none, sh.arm_pending, sh.arm_rc, sh.done_unarmed, sh.done_same,
                sh.still_done, sh.still_count, sh.still_plan_next, sh.still_plan_cnt, sh.still_redo));
        }
        if (gCam.pipe.icp.sfr_last_len > 0u && pos + 16u < cap) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "sfr: %s\n", gCam.pipe.icp.sfr_last_msg));
        }
        return 0;
    }

    if (strcmp(tok[0], "q2") == 0) {
        if (!gCam.pipe.icp.mem.qtbl_va || !gCam.pipe.icp.mem.q2_dbg_va) {
            snprintf(out, cap, "err: q2 not mapped\n");
            return 0;
        }
        const uint32_t qsz = gCam.pipe.icp.mem.qtbl_va->qhdr[2].qhdr_q_size;
        const uint32_t qr  = gCam.pipe.icp.mem.qtbl_va->qhdr[2].qhdr_read_idx;
        const uint32_t qw  = gCam.pipe.icp.mem.qtbl_va->qhdr[2].qhdr_write_idx;
        const uint32_t scan_lim = (qsz > 0u && qsz <= QCOM_CAM_HFI_Q2_DBG_DWORDS) ? qsz : QCOM_CAM_HFI_Q2_DBG_DWORDS;
        const uint32_t *ring = gCam.pipe.icp.mem.q2_dbg_va;
        bool has_start = false;
        uint32_t start = 0u;
        if (nt >= 2) {
            start = dbgParseU32(tok[1], &has_start);
            if (!has_start || start >= scan_lim) start = 0u;
        }
        /* Keep offsets of the last 12 HFI_MSG_SYS_DEBUG packets (or first 12 after explicit start). */
        uint32_t offs[12];
        uint32_t nrec = 0u, total = 0u;
        const uint32_t end_dw = (!has_start && qw > 0u && qw <= scan_lim) ? qw : scan_lim;
        for (uint32_t i = start; i + 6u < end_dw; i++) {
            if (ring[i + 1u] != QCOM_CAM_HFI_MSG_SYS_DEBUG) continue;
            const uint32_t pbytes = ring[i];
            if (pbytes < 28u || pbytes > 512u || (pbytes & 3u) != 0u) continue;
            const uint32_t mlen = ring[i + 3u];
            if (mlen == 0u || mlen > pbytes - 24u) continue;
            if (has_start) {
                if (nrec < 12u) offs[nrec++] = i;
            } else {
                offs[total % 12u] = i;
                total++;
            }
            i += (pbytes >> 2) - 1u;
        }
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "q2 qr=%u qw=%u qsz=%u tot=%u\n",
                                                      qr, qw, qsz, has_start ? nrec : total));
        const uint32_t cnt = has_start ? nrec : ((total < 12u) ? total : 12u);
        const uint32_t base_k = has_start ? 0u : ((total < 12u) ? 0u : total - 12u);
        for (uint32_t k = 0u; k < cnt && pos + 20u < cap; k++) {
            const uint32_t idx_dw = has_start ? offs[k] : offs[(base_k + k) % 12u];
            const uint32_t pbytes = ring[idx_dw];
            const uint32_t mlen   = ring[idx_dw + 3u];
            const uint32_t avail  = pbytes - 24u;
            uint32_t copy_n = (mlen < avail) ? mlen : avail;
            if (copy_n > 140u) copy_n = 140u;
            char line[144];
            const uint8_t *mp = reinterpret_cast<const uint8_t *>(&ring[idx_dw + 6u]);
            uint32_t c = 0u;
            for (; c < copy_n; c++) {
                const uint8_t ch = mp[c];
                if (ch == 0u) break;
                line[c] = (ch >= 0x20u && ch < 0x7fu) ? static_cast<char>(ch) : ' ';
            }
            line[c] = '\0';
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "[%u] %s\n", idx_dw, line));
        }
        return 0;
    }

    if (strcmp(tok[0], "ipecfg") == 0) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICPW_OFF_IPE_CFG + sizeof(QcomCamIpeConfigIo)) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        const QcomCamIpeConfigIoData *io = &reinterpret_cast<const QcomCamIpeConfigIo *>(va + QCOM_CAM_ICPW_OFF_IPE_CFG)->cmdData;
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap,
            "iova=%#llx marg=%ux%u sec=%u up=%#x bat=%u mux=%u topo=%u ext=%u demo=%u\n",
            static_cast<unsigned long long>(gCam.hwWork[0].icp_work.iova + QCOM_CAM_ICPW_OFF_IPE_CFG),
            io->stabilizationMargins.widthPixels, io->stabilizationMargins.heightLines,
            io->secureMode, io->icaMaxUpscalingQ16, io->maxBatchSize,
            io->muxMode, io->topologyType, io->numExtraPasses, io->demoSrcSel));
        uint8_t slots[7];
        slots[0] = 0u; slots[1] = 4u; slots[2] = 8u; slots[3] = 9u; slots[4] = 10u; slots[5] = 16u; slots[6] = 51u;
        for (uint32_t k = 0u; k < 7u && pos + 80u < cap; k++) {
            const uint32_t sl = slots[k];
            const QcomCamIcpImageDescriptor &d = io->images[sl];
            if (d.info.format == 0u && sl != 0u && sl != 8u && sl != 16u) continue;
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                "s%u: f=%u %ux%u uv=%u pa=%u h=%u b0=%u/%u b1=%u/%u m0=%u/%u m1=%u/%u\n",
                sl, d.info.format, d.info.dimensions.widthPixels, d.info.dimensions.heightLines,
                d.info.ubwcVersion, d.info.pixelPackingAlignment, d.info.isHDRContent,
                d.bufferLayout[0].bufferStride, d.bufferLayout[0].bufferHeight,
                d.bufferLayout[1].bufferStride, d.bufferLayout[1].bufferHeight,
                d.metadataBufferLayout[0].bufferStride, d.metadataBufferLayout[0].bufferHeight,
                d.metadataBufferLayout[1].bufferStride, d.metadataBufferLayout[1].bufferHeight));
        }
        return 0;
    }

    if (strcmp(tok[0], "ipefp") == 0) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        const uint32_t sb = QCOM_CAM_ICPW_SLOT_BASE(0u);
        const QcomCamIpeFrameProcessData *d = &reinterpret_cast<const QcomCamIpeFrameProcess *>(va + sb + QCOM_CAM_ICPW_SLOT_IPE_FP)->cmdData;
        const QcomCamIpeStripingOutMultiFrame *mf = reinterpret_cast<const QcomCamIpeStripingOutMultiFrame *>(va + sb + QCOM_CAM_ICPW_SLOT_IPE_STRIPE);
        const QcomCamIcpCdmProgramArray *aica = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA);
        const uint32_t *iqw = reinterpret_cast<const uint32_t *>(va + sb + QCOM_CAM_ICPW_SLOT_IPE_IQ);
        const uint32_t *geow = reinterpret_cast<const uint32_t *>(&d->frameSets[0].icaGeoParameters);
        uint32_t geo_nz = 0u;
        for (uint32_t i = 0u; i < sizeof(QcomCamGeoIcaParameters) / 4u; i++) {
            if (geow[i] != 0u) geo_nz++;
        }
        snprintf(out, cap,
            "dbg=%#x op=%u batch=%u base=%#x pre=%#x post=%#x ica1=%#x t=%#x geo_nz=%u\n"
            "mf: rec=%u np=%u fmts=[%d,%d,%d,%d,%d] p0=(fmtOff=%#x strOff=%#x n=%u rsc=%d)\n"
            "iq: wh=%ux%u en=%u geom=%u fw=%u tf=%u/%u\n",
            __atomic_load_n(&gCam.pipe.dbg_flags, __ATOMIC_ACQUIRE), d->frameOpMode, d->numFrameSetsInBatch,
            d->cdmProgramArrayBase, d->cdmProgramArrayPreLtmAddr, d->cdmProgramArrayPostLtmAddr,
            d->frameSets[0].cdmProgramArrayIca1Addr, aica->programs[0].programType, geo_nz,
            mf->recalculate, mf->frame.numPassesUsed,
            mf->formats[0], mf->formats[1], mf->formats[19], mf->formats[20], mf->formats[21],
            mf->frame.passes[0].formatsArrayOffset, mf->frame.passes[0].stripesArrayOffset,
            mf->frame.passes[0].numStripes, mf->frame.passes[0].right_stripe_count,
            iqw[0], iqw[1], iqw[0x00B0u / 4u], iqw[0x00C0u / 4u], iqw[0x00C4u / 4u],
            iqw[0x0578u / 4u], iqw[0x057Cu / 4u]);
        return 0;
    }

    if (strcmp(tok[0], "ipebuf") == 0) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        const uint32_t sb = QCOM_CAM_ICPW_SLOT_BASE(0u);
        const QcomCamIpeFrameProcessData *d = &reinterpret_cast<const QcomCamIpeFrameProcess *>(va + sb + QCOM_CAM_ICPW_SLOT_IPE_FP)->cmdData;
        const QcomCamIcpCdmProgramArray *aica = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_ICA);
        const QcomCamIcpCdmProgramArray *apre = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ + QCOM_CAM_ICPW_SLOT_CDM_ARR_PRELTM_OFF);
        const QcomCamIcpCdmProgramArray *apst = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ + 0x0198u);
        const QcomCamIcpCdmProgramArray *aanr = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ + 0x0D48u);
        const QcomCamIcpCdmProgramArray *altm = reinterpret_cast<const QcomCamIcpCdmProgramArray *>(va + sb + QCOM_CAM_ICPW_SLOT_CDM_ARR_IQ + 0x0A80u);
        const uint32_t *icacdm = reinterpret_cast<const uint32_t *>(va + sb + QCOM_CAM_ICPW_SLOT_IPE_CDM_ICA);
        const QcomCamIfe780UbwcLayout &lay = gCam.pipe.streams[0].hw.tp10_layout;
        const QcomCamIcpFrameBuffers &b0 = d->frameSets[0].buffers[QCOM_CAM_IPE_IN_FULL];
        const QcomCamIcpFrameBuffers &b8 = d->frameSets[0].buffers[QCOM_CAM_IPE_OUT_DISPLAY];
        const QcomCamIcpFrameBuffers &b16 = d->frameSets[0].buffers[QCOM_CAM_IPE_IO_SCRATCH];
        uint64_t pa = 0ull, pte = 0ull;
        const int w_yd  = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b0.bufferPtr[0]), &pa, &pte);
        const int w_uvd = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b0.bufferPtr[1]), &pa, &pte);
        const int w_ym  = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b0.metadataBufferPtr[0]), &pa, &pte);
        const int w_uvm = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b0.metadataBufferPtr[1]), &pa, &pte);
        const int w_d8  = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b8.bufferPtr[0]), &pa, &pte);
        const int w_s16 = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, QCOM_CAM_ICP_BUF_PTR_TO_IOVA(b16.bufferPtr[0]), &pa, &pte);
        const int w_str = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, d->stripingLibOutAddr, &pa, &pte);
        const int w_fw  = qcom_cam_smmu_walk_iova(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, d->cdmBufferAddress, &pa, &pte);
        snprintf(out, cap,
            "fp: str=%#x iq=%#x cdm=%#x/%#x base=%#x\n"
            "b0: yd=%#x uvd=%#x ym=%#x uvm=%#x\n"
            "b8: y=%#x uv=%#x b16=%#x\n"
            "lay: ym=%#x yd=%#x uvm=%#x uvd=%#x tot=%#x slot_b=%#x\n"
            "walk: yd=%d uvd=%d ym=%d uvm=%d d8=%d s16=%d str=%d fw=%d\n"
            "pre: n=%u b=%#x l=%#x t=%#x  ica: n=%u b=%#x l=%#x t=%#x\n"
            "pst: n=%u t=[%#x,%#x,%#x] anr: n=%u t=%#x ltm: n=%u t=%#x\n"
            "icacdm: %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
            d->stripingLibOutAddr, d->iqSettingsAddr, d->cdmBufferAddress, d->cdmBufferSize, d->cdmProgramArrayBase,
            b0.bufferPtr[0], b0.bufferPtr[1], b0.metadataBufferPtr[0], b0.metadataBufferPtr[1],
            b8.bufferPtr[0], b8.bufferPtr[1], b16.bufferPtr[0],
            lay.y_meta_size, lay.y_data_size, lay.uv_meta_size, lay.uv_data_size, lay.total_bytes,
            gCam.pipe.streams[0].hw.bufs.tp10_slot_bytes,
            w_yd, w_uvd, w_ym, w_uvm, w_d8, w_s16, w_str, w_fw,
            apre->numPrograms, apre->programs[0].base, apre->programs[0].lenAndReserved, apre->programs[0].programType,
            aica->numPrograms, aica->programs[0].base, aica->programs[0].lenAndReserved, aica->programs[0].programType,
            apst->numPrograms, apst->programs[0].programType, apst->programs[1].programType, apst->programs[2].programType,
            aanr->numPrograms, aanr->programs[0].programType, altm->numPrograms, altm->programs[0].programType,
            icacdm[0], icacdm[1], icacdm[2], icacdm[3], icacdm[4], icacdm[5], icacdm[6], icacdm[7], icacdm[8]);
        return 0;
    }

    if (strcmp(tok[0], "iperetry") == 0) {
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 1, &fi);
        __atomic_store_n(&gCam.pipe.dbg_ipe_done_cnt, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.pipe.dbg_ipe_done_err, 0u, __ATOMIC_RELEASE);
        for (uint32_t k = 0u; k < 4u; k++) {
            __atomic_store_n(&gCam.pipe.streams[0].hw.inflight_ipe_valid[k], 0u, __ATOMIC_RELEASE);
        }
        snprintf(out, cap, "cleared fsr=%#x far=%#llx inf=0 retry ok\n",
                 fi.fsr, static_cast<unsigned long long>(fi.far));
        return 0;
    }

    if (strcmp(tok[0], "fwcdm") == 0 && nt >= 2) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICPW_OFF_IPE_FW_CDM + 0x1000u) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        bool oko = false, okc = false;
        const uint32_t off = dbgParseU32(tok[1], &oko) & ~3u;
        uint32_t cnt = (nt >= 3) ? dbgParseU32(tok[2], &okc) : 16u;
        if (!oko || cnt < 1u) cnt = 16u;
        if (cnt > 32u) cnt = 32u;
        if (QCOM_CAM_ICPW_OFF_IPE_FW_CDM + off + cnt * 4u > gCam.hwWork[0].icp_work.bytes) {
            snprintf(out, cap, "err: off oob\n");
            return 0;
        }
        const uint32_t *w = reinterpret_cast<const uint32_t *>(va + QCOM_CAM_ICPW_OFF_IPE_FW_CDM + off);
        uint32_t pos = 0u;
        for (uint32_t i = 0u; i < cnt && pos + 24u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s%06x=%08x",
                                                  (i % 4u == 0u) ? (i ? "\n" : "") : " ", off + i * 4u, w[i]));
        }
        if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        return 0;
    }

    if (strcmp(tok[0], "fwscan") == 0) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICPW_OFF_IPE_FW_CDM + 0x80000u) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        const uint32_t *fw = reinterpret_cast<const uint32_t *>(va + QCOM_CAM_ICPW_OFF_IPE_FW_CDM);
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap,
            "fw=%#llx h: %08x %08x %08x %08x %08x\n",
            static_cast<unsigned long long>(gCam.hwWork[0].icp_work.iova + QCOM_CAM_ICPW_OFF_IPE_FW_CDM),
            fw[0], fw[1], fw[2], fw[3], fw[4]));
        uint32_t nblk = 0u;
        for (uint32_t o = 0x18000u; o < 0x80000u && nblk < 20u && pos + 96u < cap; o += 4u) {
            const uint32_t w0 = fw[o / 4u];
            if ((w0 & 0xFF000000u) == 0x04000000u) {
                const uint32_t cnt = w0 & 0xFFFFu;
                const uint32_t r0 = fw[o / 4u + 1u];
                if (cnt >= 1u && cnt <= 512u && r0 <= 0x020000u && (r0 & 3u) == 0u) {
                    const uint32_t v0 = fw[o / 4u + 2u];
                    const uint32_t r1 = (cnt > 1u) ? fw[o / 4u + 3u] : 0u;
                    const uint32_t v1 = (cnt > 1u) ? fw[o / 4u + 4u] : 0u;
                    pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos,
                        "RND +%06x cnt=%u %06x=%08x %06x=%08x\n", o, cnt, r0, v0, r1, v1));
                    nblk++;
                    o += cnt * 8u;
                }
            }
        }
        if (pos + 24u < cap) snprintf(out + pos, cap - pos, "nblk=%u\n", nblk);
        return 0;
    }

    if (strcmp(tok[0], "fwreg") == 0 && nt >= 2) {
        const uint8_t *va = gCam.hwWork[0].icp_work.va;
        if (!va || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICPW_OFF_IPE_FW_CDM + 0x80000u) {
            snprintf(out, cap, "err: icp_work not mapped\n");
            return 0;
        }
        bool oko = false, oks = false;
        const uint32_t off = dbgParseU32(tok[1], &oko) & ~3u;
        const uint32_t start_i = (nt >= 3) ? dbgParseU32(tok[2], &oks) : 0u;
        if (!oko || off >= 0x7F000u) { snprintf(out, cap, "err: bad off\n"); return 0; }
        const uint32_t *fw = reinterpret_cast<const uint32_t *>(va + QCOM_CAM_ICPW_OFF_IPE_FW_CDM + off);
        const uint32_t hdr = fw[0];
        const uint32_t cnt = hdr & 0xFFFFu;
        if ((hdr & 0xFF000000u) != 0x04000000u || cnt == 0u || cnt > 512u) {
            snprintf(out, cap, "err: not OP_REG_RANDOM hdr=%08x\n", hdr);
            return 0;
        }
        uint32_t pos = static_cast<uint32_t>(snprintf(out, cap, "hdr=%08x cnt=%u from=%u\n", hdr, cnt, start_i));
        for (uint32_t i = start_i; i < cnt && pos + 24u < cap; i++) {
            pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%06x=%08x%s",
                                                  fw[1u + i * 2u], fw[2u + i * 2u],
                                                  (((i - start_i) & 3u) == 3u) ? "\n" : " "));
        }
        if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
        return 0;
    }

    if (strcmp(tok[0], "m14replay") == 0) {
        QcomCamStreamHwState *hw = &gCam.pipe.streams[0].hw;
        uint8_t *wva = gCam.hwWork[0].icp_work.va;
        uint8_t *tva = gCam.hwWork[0].tp10[0].va;
        if (!wva || !tva || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES ||
            gCam.hwWork[0].tp10[0].bytes < 0xAC0000u || hw->icp_ipe_sess >= QCOM_CAM_ICP_MAX_SESSIONS) {
            snprintf(out, cap, "err: m14replay precond w=%p t=%p sess=%u\n",
                     wva, tva, hw->icp_ipe_sess);
            return 0;
        }
        const uint32_t wiova = static_cast<uint32_t>(gCam.hwWork[0].icp_work.iova);
        const uint32_t tiova = static_cast<uint32_t>(gCam.hwWork[0].tp10[0].iova);
        /* Clear stale SMMU fault + in-flight tracking */
        QcomCamSmmuFaultInfo fi0{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 1, &fi0);
        for (uint32_t k = 0u; k < 4u; k++) {
            __atomic_store_n(&hw->inflight_ipe_valid[k], 0u, __ATOMIC_RELEASE);
        }
        /* 1. Copy verbatim Xiaomi 13 M14 ConfigIO (62 non-zero words, 1920x1440 3-pass) */
        uint8_t *cfg_va = wva + QCOM_CAM_ICPW_OFF_IPE_CFG;
        memset(cfg_va, 0, sizeof(QcomCamIpeConfigIo));
        for (uint32_t i = 0u; i < sizeof(kM14Cfg) / sizeof(kM14Cfg[0]); i++) {
            *reinterpret_cast<uint32_t *>(cfg_va + kM14Cfg[i].off) = kM14Cfg[i].val;
        }
        __atomic_store_n(&hw->ipe_io_configured, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.pipe.dbg_ipe_cfg_err, 0xFFFFFFFFu, __ATOMIC_RELEASE);
        const int cfg_rc = qcom_cam_icp_config_io(&gCam.pipe.icp, hw->icp_ipe_sess,
                                                  wiova + QCOM_CAM_ICPW_OFF_IPE_CFG, 9001ULL);
        for (uint32_t u = 0u; u < 50u; u++) {
            QcomCamIcpIrqEvent iev{};
            (void)qcom_cam_icp_handle_irq(&gCam.pipe.icp, &iev);
            if (__atomic_load_n(&gCam.pipe.dbg_ipe_cfg_err, __ATOMIC_ACQUIRE) != 0xFFFFFFFFu) break;
            opsMsleep(&gCam, 1u);
        }
        const uint32_t cfg_err = __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_err, __ATOMIC_ACQUIRE);
        const uint32_t sreq    = __atomic_load_n(&gCam.pipe.dbg_ipe_scratch_req, __ATOMIC_ACQUIRE);
        const uint32_t creq    = __atomic_load_n(&gCam.pipe.dbg_ipe_cdm_req, __ATOMIC_ACQUIRE);
        if (cfg_rc != 0 || cfg_err != 0u) {
            snprintf(out, cap, "M14 CFG FAILED rc=%d err=%#x sreq=%#x creq=%#x\n",
                     cfg_rc, cfg_err, sreq, creq);
            return 0;
        }
        /* 2. Build verbatim M14 3-pass (DS16->DS4->FULL) slot 0 (0xF50000) + zero DMI slot 1 (0xF90000) */
        const uint32_t s0_off = QCOM_CAM_ICPW_IPE_SLOTS_BASE;
        const uint32_t s1_off = QCOM_CAM_ICPW_IPE_SLOTS_BASE + 0x40000u;
        memset(wva + s0_off, 0, 0x40000u);
        memset(wva + s1_off, 0, 0x40000u);
        uint8_t *fp_va  = wva + s0_off + 0x00000u;
        uint8_t *iq_va  = wva + s0_off + 0x01000u;
        uint8_t *cb_va  = wva + s0_off + 0x03000u;
        uint8_t *bl_va  = wva + s0_off + 0x04000u;
        uint8_t *str_va = wva + s0_off + 0x10000u;
        const uint32_t fp_iova  = wiova + s0_off + 0x00000u;
        const uint32_t iq_iova  = wiova + s0_off + 0x01000u;
        const uint32_t cb_iova  = wiova + s0_off + 0x03000u;
        const uint32_t bl_iova  = wiova + s0_off + 0x04000u;
        const uint32_t str_iova = wiova + s0_off + 0x10000u;
        const uint32_t dmi_iova = wiova + s1_off;
        for (uint32_t i = 0u; i < sizeof(kM14Iq) / sizeof(kM14Iq[0]); i++)
            *reinterpret_cast<uint32_t *>(iq_va + kM14Iq[i].off) = kM14Iq[i].val;
        for (uint32_t i = 0u; i < sizeof(kM14Mfh) / sizeof(kM14Mfh[0]); i++)
            *reinterpret_cast<uint32_t *>(str_va + kM14Mfh[i].off) = kM14Mfh[i].val;
        for (uint32_t i = 0u; i < sizeof(kM14Mft) / sizeof(kM14Mft[0]); i++)
            *reinterpret_cast<uint32_t *>(str_va + kM14Mft[i].off) = kM14Mft[i].val;
        for (uint32_t i = 0u; i < sizeof(kM14StrPS) / sizeof(kM14StrPS[0]); i++)
            *reinterpret_cast<uint32_t *>(str_va + kM14StrPS[i].off) = kM14StrPS[i].val;
        /* Copy BLs and relocate every OP_DMI address to zeroed readable dmi_iova in CB_ICP */
        auto copy_dmi_bl = [&](uint32_t off_in_bl, const uint32_t *src, uint32_t nw) {
            uint32_t *dst = reinterpret_cast<uint32_t *>(bl_va + off_in_bl);
            for (uint32_t k = 0u; k < nw; k++) dst[k] = src[k];
            for (uint32_t k = 0u; k + 2u < nw; k += 3u) {
                if ((dst[k] & 0xFF000000u) == 0x01000000u) dst[k + 1u] = dmi_iova;
            }
        };
        memcpy(bl_va + 0x0000u, kM14Pre0,  sizeof(kM14Pre0));
        copy_dmi_bl(0x0200u, kM14Pre2, static_cast<uint32_t>(sizeof(kM14Pre2) / 4u));
        memcpy(bl_va + 0x0400u, kM14Pst0,  sizeof(kM14Pst0));
        copy_dmi_bl(0x0A00u, kM14Pst2, static_cast<uint32_t>(sizeof(kM14Pst2) / 4u));
        copy_dmi_bl(0x0C00u, kM14Pst4, static_cast<uint32_t>(sizeof(kM14Pst4) / 4u));
        copy_dmi_bl(0x0E00u, kM14Ic1,  static_cast<uint32_t>(sizeof(kM14Ic1) / 4u));
        memcpy(bl_va + 0x1000u, kM14AnrF,  sizeof(kM14AnrF));
        memcpy(bl_va + 0x1800u, kM14Anr4,  sizeof(kM14Anr4));
        memcpy(bl_va + 0x2000u, kM14Anr16, sizeof(kM14Anr16));
        memcpy(bl_va + 0x2800u, kM14LtmF,  sizeof(kM14LtmF));
        memcpy(bl_va + 0x2A00u, kM14Ltm4,  sizeof(kM14Ltm4));
        memcpy(bl_va + 0x2C00u, kM14Ltm16, sizeof(kM14Ltm16));
        /* Populate CDMProgramArrays via typed 24-byte QcomCamIcpCdmProgram (DIE 0x257c4) */
        auto set_prog = [&](uint32_t arr_off, uint32_t nprog, uint32_t idx, uint32_t base, uint32_t blen, uint32_t ptype) {
            auto *pa = reinterpret_cast<QcomCamIcpCdmProgramArray *>(cb_va + arr_off);
            pa->allocator = 0u;
            pa->numPrograms = nprog;
            pa->programs[idx].base = base;
            pa->programs[idx].lenAndReserved = QCOM_CAM_ICP_CDM_PACK_LEN(blen);
            pa->programs[idx].programType = ptype;
            pa->programs[idx].uID = 0u;
            pa->programs[idx].hasSingleReg = 0u;
            pa->programs[idx].bufferAllocatedInternally = 0u;
        };
        set_prog(0x100u, 2u, 0u, bl_iova + 0x0000u, static_cast<uint32_t>(sizeof(kM14Pre0)),  0x48u);
        set_prog(0x100u, 2u, 1u, bl_iova + 0x0200u, static_cast<uint32_t>(sizeof(kM14Pre2)),  0xFFu);
        set_prog(0x198u, 3u, 0u, bl_iova + 0x0400u, static_cast<uint32_t>(sizeof(kM14Pst0)),  0x48u);
        set_prog(0x198u, 3u, 1u, bl_iova + 0x0A00u, static_cast<uint32_t>(sizeof(kM14Pst2)),  0x12u);
        set_prog(0x198u, 3u, 2u, bl_iova + 0x0C00u, static_cast<uint32_t>(sizeof(kM14Pst4)),  0x13u);
        set_prog(0x330u, 1u, 0u, bl_iova + 0x0E00u, static_cast<uint32_t>(sizeof(kM14Ic1)),   0xFFu);
        set_prog(0x350u, 1u, 0u, bl_iova + 0x3000u, 0x24u, 0xFFu);
        set_prog(0x370u, 1u, 0u, bl_iova + 0x3000u, 0x120u, 0xFFu);
        set_prog(0x3c0u, 1u, 0u, bl_iova + 0x3000u, 0x120u, 0xFFu);
        set_prog(0x410u, 1u, 0u, bl_iova + 0x3000u, 0x120u, 0xFFu);
        set_prog(0xa80u, 1u, 0u, bl_iova + 0x2800u, static_cast<uint32_t>(sizeof(kM14LtmF)),  0x48u);
        set_prog(0xab8u, 1u, 0u, bl_iova + 0x2A00u, static_cast<uint32_t>(sizeof(kM14Ltm4)),  0x48u);
        set_prog(0xaf0u, 1u, 0u, bl_iova + 0x2C00u, static_cast<uint32_t>(sizeof(kM14Ltm16)), 0x48u);
        set_prog(0xb28u, 1u, 0u, bl_iova + 0x3000u, 0xE8u, 0xFFu);
        set_prog(0xd48u, 1u, 0u, bl_iova + 0x1000u, static_cast<uint32_t>(sizeof(kM14AnrF)),  0x42u);
        set_prog(0xd80u, 1u, 0u, bl_iova + 0x1800u, static_cast<uint32_t>(sizeof(kM14Anr4)),  0x42u);
        set_prog(0xdb8u, 1u, 0u, bl_iova + 0x2000u, static_cast<uint32_t>(sizeof(kM14Anr16)), 0x42u);
        set_prog(0xdf0u, 1u, 0u, bl_iova + 0x3000u, 0x5DCu, 0xFFu);
        set_prog(0xe28u, 1u, 0u, bl_iova + 0x3000u, 0x234u, 0xFFu);
        set_prog(0xe60u, 1u, 0u, bl_iova + 0x3000u, 0x234u, 0xFFu);
        set_prog(0xe98u, 1u, 0u, bl_iova + 0x3000u, 0x234u, 0xFFu);
        set_prog(0xed0u, 1u, 0u, bl_iova + 0x3000u, 0x234u, 0xFFu);
        /* Zero DS4/DS16/OUT_DISPLAY slices in tp10[0] (keep IN_FULL zero/valid UBWC4 solid tile) */
        memset(tva, 0, 0xAC0000u);
        /* Populate exact R21 FP with relocated SHARED ptrs and real IOVA>>8 buf ptrs */
        auto wrfp = [&](uint32_t o, uint32_t v) { *reinterpret_cast<uint32_t *>(fp_va + o) = v; };
        wrfp(0x0000u, str_iova);
        wrfp(0x0004u, iq_iova);
        wrfp(0x0010u, wiova + QCOM_CAM_ICPW_OFF_IPE_FW_CDM);
        wrfp(0x0014u, QCOM_CAM_ICPW_CAP_IPE_FW_CDM);
        wrfp(0x0018u, 1u);
        wrfp(0x001cu, 0x07f28160u);
        wrfp(0x0020u, cb_iova);
        wrfp(0x0024u, 0x100u);  wrfp(0x0028u, 0x198u);
        wrfp(0x002cu, 0xd48u);  wrfp(0x0030u, 0xd80u);  wrfp(0x0034u, 0xdb8u);  wrfp(0x0038u, 0xdf0u);
        wrfp(0x003cu, 0xe28u);  wrfp(0x0040u, 0xe60u);  wrfp(0x0044u, 0xe98u);  wrfp(0x0048u, 0xed0u);
        wrfp(0x004cu, 0x370u);  wrfp(0x0050u, 0x3c0u);  wrfp(0x0054u, 0x410u);
        wrfp(0x0058u, 0x248u);  wrfp(0x005cu, 0x2f8u);
        wrfp(0x006cu, 0xa80u);  wrfp(0x0070u, 0xab8u);  wrfp(0x0074u, 0xaf0u);  wrfp(0x0078u, 0xb28u);
        wrfp(0x00a8u, 1u);      wrfp(0x00acu, 0x12345678u); wrfp(0x00b0u, 9001u); wrfp(0x00b8u, 1u);
        wrfp(0x00bcu, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x006000u)); /* IN_FULL Y data */
        wrfp(0x00c0u, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x38D000u)); /* IN_FULL UV data */
        wrfp(0x00c4u, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x000000u)); /* IN_FULL Y meta */
        wrfp(0x00c8u, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x38A000u)); /* IN_FULL UV meta */
        wrfp(0x00ccu, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x560000u)); /* IN_DS4 */
        wrfp(0x00dcu, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x660000u)); /* IN_DS16 */
        wrfp(0x013cu, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x6A0000u)); /* OUT_DISPLAY Y */
        wrfp(0x0140u, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(tiova + 0x952000u)); /* OUT_DISPLAY UV */
        wrfp(0x01bcu, QCOM_CAM_ICP_IOVA_TO_BUF_PTR(wiova + QCOM_CAM_ICPW_OFF_IPE_SCRATCH));
        wrfp(0x04fcu, 0x330u);  wrfp(0x0500u, 0x350u);
        /* Submit 1:1 M14 3-pass frame */
        const uint32_t d0 = __atomic_load_n(&gCam.pipe.dbg_ipe_done_cnt, __ATOMIC_ACQUIRE);
        __atomic_store_n(&gCam.pipe.dbg_ipe_done_err, 0xFFFFFFFFu, __ATOMIC_RELEASE);
        const int sub_rc = qcom_cam_icp_submit_frame_indirect(&gCam.pipe.icp, hw->icp_ipe_sess,
                                                              fp_iova, 9001u, 0x9001ULL);
        for (uint32_t u = 0u; u < 200u; u++) {
            QcomCamIcpIrqEvent iev{};
            (void)qcom_cam_icp_handle_irq(&gCam.pipe.icp, &iev);
            if (__atomic_load_n(&gCam.pipe.dbg_ipe_done_cnt, __ATOMIC_ACQUIRE) != d0) break;
            opsMsleep(&gCam, 1u);
        }
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 0, &fi);
        const uint32_t *out_y = reinterpret_cast<const uint32_t *>(tva + 0x6A0000u);
        snprintf(out, cap,
            "M14 REPLAY: cfg_rc=%d cfg_err=%#x sreq=%#x creq=%#x sub_rc=%d done=%u->%u done_err=%#x outY=%08x/%08x/%08x/%08x smmu=%#x/%#x/%#x far=%#llx\n",
            cfg_rc, cfg_err, sreq, creq, sub_rc, d0,
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_cnt, __ATOMIC_ACQUIRE),
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_err, __ATOMIC_ACQUIRE),
            out_y[0], out_y[1], out_y[2], out_y[3],
            fi.fsr, fi.fsynr0, fi.fsynr1, static_cast<unsigned long long>(fi.far));
        return 0;
    }

    /* TMP_CAMDBG hot-injection suite: icpinfo / icpclear / icpw / icph / icpzero / icpr /
     * icptpw / icptph / icptpz / icptpr / icpgo — iterate on ANY IPE/BPS/DMI/striping/BL blob
     * over SSH in <1s with ZERO CI rebuilds! (Removed in Phase C.) */
    auto dbgHexNibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };

    if (strcmp(tok[0], "icpinfo") == 0) {
        QcomCamStreamHwState *hw = &gCam.pipe.streams[0].hw;
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 0, &fi);
        snprintf(out, cap,
            "w=%#llx/%#x t0=%#llx/%#x ipe_s=%u bps_s=%u\n"
            "ipe_cfg=%#x bps_cfg=%#x bps_fp=%#x bps_iq=%#x bps_str=%#x bps_cdm=%#x bps_arr=%#x\n"
            "bps_scr=%#x/%#x bps_fw=%#x/%#x ipe_scr=%#x/%#x ipe_dmi=%#x/%#x ipe_fw=%#x/%#x\n"
            "slots=%#x/%#x aux=%#x/%#x\n"
            "ipe: cfg_e=%#x sreq=%#x creq=%#x done=%u done_e=%#x\n"
            "bps: cfg_e=%#x sreq=%#x creq=%#x done=%u done_e=%#x\n"
            "smmu=%#x/%#x/%#x far=%#llx\n",
            static_cast<unsigned long long>(gCam.hwWork[0].icp_work.iova),
            static_cast<uint32_t>(gCam.hwWork[0].icp_work.bytes),
            static_cast<unsigned long long>(gCam.hwWork[0].tp10[0].iova),
            static_cast<uint32_t>(gCam.hwWork[0].tp10[0].bytes),
            hw->icp_ipe_sess, hw->icp_bps_sess,
            QCOM_CAM_ICPW_OFF_IPE_CFG, QCOM_CAM_ICPW_OFF_BPS_CFG, QCOM_CAM_ICPW_OFF_BPS_FP,
            QCOM_CAM_ICPW_OFF_BPS_IQ, QCOM_CAM_ICPW_OFF_BPS_STRIPE, QCOM_CAM_ICPW_OFF_BPS_CDM,
            QCOM_CAM_ICPW_OFF_CDM_ARR_BPS,
            QCOM_CAM_ICPW_OFF_BPS_SCRATCH, QCOM_CAM_ICPW_CAP_BPS_SCRATCH,
            QCOM_CAM_ICPW_OFF_BPS_FW_CDM, QCOM_CAM_ICPW_CAP_BPS_FW_CDM,
            QCOM_CAM_ICPW_OFF_IPE_SCRATCH, QCOM_CAM_ICPW_CAP_IPE_SCRATCH,
            QCOM_CAM_ICPW_OFF_IPE_DMI, QCOM_CAM_ICPW_CAP_IPE_DMI,
            QCOM_CAM_ICPW_OFF_IPE_FW_CDM, QCOM_CAM_ICPW_CAP_IPE_FW_CDM,
            QCOM_CAM_ICPW_IPE_SLOTS_BASE, QCOM_CAM_ICPW_IPE_SLOT_STRIDE,
            QCOM_CAM_ICPW_OFF_IPE_AUX_VID, QCOM_CAM_ICPW_CAP_IPE_AUX_VID,
            __atomic_load_n(&gCam.pipe.dbg_ipe_cfg_err, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_scratch_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_cdm_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_ipe_done_err, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_bps_cfg_err, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_bps_scratch_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_bps_cdm_req, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_bps_done_cnt, __ATOMIC_RELAXED),
            __atomic_load_n(&gCam.pipe.dbg_bps_done_err, __ATOMIC_RELAXED),
            fi.fsr, fi.fsynr0, fi.fsynr1, static_cast<unsigned long long>(fi.far));
        return 0;
    }

    if (strcmp(tok[0], "icpclear") == 0) {
        QcomCamStreamHwState *hw = &gCam.pipe.streams[0].hw;
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 1, &fi);
        for (uint32_t k = 0u; k < 4u; k++) {
            __atomic_store_n(&hw->inflight_ipe_valid[k], 0u, __ATOMIC_RELEASE);
        }
        __atomic_store_n(&gCam.pipe.dbg_ipe_cfg_err, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.pipe.dbg_ipe_done_err, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.pipe.dbg_bps_cfg_err, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCam.pipe.dbg_bps_done_err, 0u, __ATOMIC_RELEASE);
        snprintf(out, cap, "cleared smmu=%#x/%#x far=%#llx\n",
                 fi.fsr, fi.fsynr0, static_cast<unsigned long long>(fi.far));
        return 0;
    }

    const bool is_tp_cmd = (strcmp(tok[0], "icptpw") == 0 || strcmp(tok[0], "icptph") == 0 ||
                            strcmp(tok[0], "icptpz") == 0 || strcmp(tok[0], "icptpr") == 0);
    if (is_tp_cmd || strcmp(tok[0], "icpw") == 0 || strcmp(tok[0], "icph") == 0 ||
        strcmp(tok[0], "icpzero") == 0 || strcmp(tok[0], "icpr") == 0) {
        uint8_t *base_va = is_tp_cmd ? gCam.hwWork[0].tp10[0].va : gCam.hwWork[0].icp_work.va;
        const size_t base_sz = is_tp_cmd ? gCam.hwWork[0].tp10[0].bytes : gCam.hwWork[0].icp_work.bytes;
        if (!base_va || base_sz == 0u) {
            snprintf(out, cap, "err: buf not mapped\n");
            return 0;
        }
        if (nt < 2) { snprintf(out, cap, "err: missing off\n"); return 0; }
        bool oko = false;
        const uint32_t off = dbgParseU32(tok[1], &oko);
        if (!oko || off >= base_sz) { snprintf(out, cap, "err: bad off\n"); return 0; }
        const char *sub = is_tp_cmd ? (tok[0] + 5) : (tok[0] + 3); /* w / h / z / zero / r */
        if (strcmp(sub, "w") == 0) {
            if (nt < 3 || (off & 3u) != 0u) { snprintf(out, cap, "err: need aligned off and vals\n"); return 0; }
            uint32_t nw = 0u;
            for (int i = 2; i < nt; i++) {
                bool okv = false;
                const uint32_t v = dbgParseU32(tok[i], &okv);
                if (!okv || static_cast<size_t>(off) + (nw + 1u) * 4u > base_sz) {
                    snprintf(out, cap, "err: bad val/oob at %d\n", i);
                    return 0;
                }
                *reinterpret_cast<uint32_t *>(base_va + off + nw * 4u) = v;
                nw++;
            }
            snprintf(out, cap, "ok w off=%#x nw=%u\n", off, nw);
            return 0;
        }
        if (strcmp(sub, "h") == 0) {
            if (nt < 3) { snprintf(out, cap, "err: missing hex\n"); return 0; }
            const char *hs = tok[2];
            const size_t hl = strlen(hs);
            if (hl == 0u || (hl & 1u) != 0u || static_cast<size_t>(off) + hl / 2u > base_sz) {
                snprintf(out, cap, "err: bad hex len=%zu\n", hl);
                return 0;
            }
            for (size_t i = 0u; i < hl; i += 2u) {
                const int hi = dbgHexNibble(hs[i]);
                const int lo = dbgHexNibble(hs[i + 1u]);
                if (hi < 0 || lo < 0) { snprintf(out, cap, "err: bad hex char at %zu\n", i); return 0; }
                base_va[off + i / 2u] = static_cast<uint8_t>((hi << 4) | lo);
            }
            snprintf(out, cap, "ok h off=%#x nb=%zu\n", off, hl / 2u);
            return 0;
        }
        if (strcmp(sub, "zero") == 0 || strcmp(sub, "z") == 0) {
            if (nt < 3) { snprintf(out, cap, "err: missing len\n"); return 0; }
            bool okl = false;
            const uint32_t len = dbgParseU32(tok[2], &okl);
            if (!okl || static_cast<size_t>(off) + len > base_sz) { snprintf(out, cap, "err: bad len/oob\n"); return 0; }
            memset(base_va + off, 0, len);
            snprintf(out, cap, "ok zero off=%#x len=%#x\n", off, len);
            return 0;
        }
        if (strcmp(sub, "r") == 0) {
            bool okc = false;
            uint32_t cnt = (nt >= 3) ? dbgParseU32(tok[2], &okc) : 8u;
            if (cnt < 1u) cnt = 8u;
            if (cnt > 32u) cnt = 32u;
            if ((off & 3u) != 0u || static_cast<size_t>(off) + cnt * 4u > base_sz) {
                snprintf(out, cap, "err: bad off/oob\n");
                return 0;
            }
            const uint32_t *w = reinterpret_cast<const uint32_t *>(base_va + off);
            uint32_t pos = 0u;
            for (uint32_t i = 0u; i < cnt && pos + 24u < cap; i++) {
                pos += static_cast<uint32_t>(snprintf(out + pos, cap - pos, "%s%06x=%08x",
                                                      (i % 4u == 0u) ? (i ? "\n" : "") : " ", off + i * 4u, w[i]));
            }
            if (pos + 2u < cap) { out[pos++] = '\n'; out[pos] = '\0'; }
            return 0;
        }
    }

    if (strcmp(tok[0], "icpgo") == 0 && nt >= 4) {
        QcomCamStreamHwState *hw = &gCam.pipe.streams[0].hw;
        uint8_t *wva = gCam.hwWork[0].icp_work.va;
        uint8_t *tva = gCam.hwWork[0].tp10[0].va;
        if (!wva || gCam.hwWork[0].icp_work.bytes < QCOM_CAM_ICP_WORK_SLAB_BYTES) {
            snprintf(out, cap, "err: icp_work not ready\n");
            return 0;
        }
        const bool is_bps = (strcmp(tok[1], "bps") == 0);
        if (!is_bps && strcmp(tok[1], "ipe") != 0) {
            snprintf(out, cap, "err: icpgo <ipe|bps> <cfg_off|-> <fp_off|-> [out_tp10_off] [req_id] [wait_ms]\n");
            return 0;
        }
        uint32_t sess = is_bps ? hw->icp_bps_sess : hw->icp_ipe_sess;
        if (sess >= QCOM_CAM_ICP_MAX_SESSIONS) {
            uint32_t ns = 0u;
            const QcomCamHfiHandleType ht = is_bps ? QCOM_CAM_HFI_HANDLE_BPS : QCOM_CAM_HFI_HANDLE_IPE_RT;
            const int crc = qcom_cam_icp_create_handle(&gCam.pipe.icp, ht, 0ULL, &ns);
            if (crc != 0) { snprintf(out, cap, "err: create %s sess rc=%d\n", is_bps ? "bps" : "ipe", crc); return 0; }
            if (is_bps) hw->icp_bps_sess = ns;
            else        hw->icp_ipe_sess = ns;
            sess = ns;
            for (uint32_t u = 0u; u < 50u; u++) {
                QcomCamIcpIrqEvent iev{};
                (void)qcom_cam_icp_handle_irq(&gCam.pipe.icp, &iev);
                if (__atomic_load_n(&gCam.pipe.icp.sessions[sess].state, __ATOMIC_ACQUIRE) >= QCOM_CAM_ICP_SESS_READY) break;
                opsMsleep(&gCam, 1u);
            }
        }
        if (sess >= QCOM_CAM_ICP_MAX_SESSIONS) {
            snprintf(out, cap, "err: sess=%u not ready\n", sess);
            return 0;
        }
        const uint32_t wiova = static_cast<uint32_t>(gCam.hwWork[0].icp_work.iova);
        QcomCamSmmuFaultInfo fi0{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 1, &fi0);
        for (uint32_t k = 0u; k < 4u; k++) __atomic_store_n(&hw->inflight_ipe_valid[k], 0u, __ATOMIC_RELEASE);

        uint32_t *cfg_err_p = is_bps ? &gCam.pipe.dbg_bps_cfg_err     : &gCam.pipe.dbg_ipe_cfg_err;
        uint32_t *sreq_p    = is_bps ? &gCam.pipe.dbg_bps_scratch_req : &gCam.pipe.dbg_ipe_scratch_req;
        uint32_t *creq_p    = is_bps ? &gCam.pipe.dbg_bps_cdm_req     : &gCam.pipe.dbg_ipe_cdm_req;
        uint32_t *done_c_p  = is_bps ? &gCam.pipe.dbg_bps_done_cnt    : &gCam.pipe.dbg_ipe_done_cnt;
        uint32_t *done_e_p  = is_bps ? &gCam.pipe.dbg_bps_done_err    : &gCam.pipe.dbg_ipe_done_err;

        int cfg_rc = 0;
        uint32_t cfg_err = 0u, sreq = 0u, creq = 0u;
        if (strcmp(tok[2], "-") != 0) {
            bool okc = false;
            const uint32_t cfg_off = dbgParseU32(tok[2], &okc);
            if (!okc || cfg_off >= gCam.hwWork[0].icp_work.bytes) { snprintf(out, cap, "err: bad cfg_off\n"); return 0; }
            __atomic_store_n(cfg_err_p, 0xFFFFFFFFu, __ATOMIC_RELEASE);
            cfg_rc = qcom_cam_icp_config_io(&gCam.pipe.icp, sess, wiova + cfg_off, 9101ULL);
            for (uint32_t u = 0u; u < 80u; u++) {
                QcomCamIcpIrqEvent iev{};
                (void)qcom_cam_icp_handle_irq(&gCam.pipe.icp, &iev);
                if (__atomic_load_n(cfg_err_p, __ATOMIC_ACQUIRE) != 0xFFFFFFFFu) break;
                opsMsleep(&gCam, 1u);
            }
            cfg_err = __atomic_load_n(cfg_err_p, __ATOMIC_ACQUIRE);
            sreq    = __atomic_load_n(sreq_p, __ATOMIC_ACQUIRE);
            creq    = __atomic_load_n(creq_p, __ATOMIC_ACQUIRE);
        }

        int sub_rc = 0;
        const uint32_t d0 = __atomic_load_n(done_c_p, __ATOMIC_ACQUIRE);
        uint32_t d1 = d0, done_err = 0xFFFFFFFFu;
        bool ok_out = false;
        const uint32_t out_off = (nt >= 5) ? dbgParseU32(tok[4], &ok_out) : 0x6A0000u;
        bool ok_req = false;
        const uint32_t req_id  = (nt >= 6) ? dbgParseU32(tok[5], &ok_req) : 9101u;
        bool ok_wt  = false;
        uint32_t wait_ms = (nt >= 7) ? dbgParseU32(tok[6], &ok_wt) : 250u;
        if (wait_ms < 20u) wait_ms = 20u;
        if (wait_ms > 2000u) wait_ms = 2000u;

        if (strcmp(tok[3], "-") != 0 && cfg_rc == 0 && cfg_err == 0u) {
            bool okf = false;
            const uint32_t fp_off = dbgParseU32(tok[3], &okf);
            if (!okf || fp_off >= gCam.hwWork[0].icp_work.bytes) { snprintf(out, cap, "err: bad fp_off\n"); return 0; }
            __atomic_store_n(done_e_p, 0xFFFFFFFFu, __ATOMIC_RELEASE);
            const uint64_t cookie = ((is_bps ? 1ULL : 0ULL) << 56) | (0ULL << 48) | (3ULL << 40) | static_cast<uint64_t>(req_id);
            sub_rc = qcom_cam_icp_submit_frame_indirect(&gCam.pipe.icp, sess, wiova + fp_off, req_id, cookie);
            for (uint32_t u = 0u; u < wait_ms; u++) {
                QcomCamIcpIrqEvent iev{};
                (void)qcom_cam_icp_handle_irq(&gCam.pipe.icp, &iev);
                if (__atomic_load_n(done_c_p, __ATOMIC_ACQUIRE) != d0) break;
                opsMsleep(&gCam, 1u);
            }
            d1       = __atomic_load_n(done_c_p, __ATOMIC_ACQUIRE);
            done_err = __atomic_load_n(done_e_p, __ATOMIC_ACQUIRE);
        }
        QcomCamSmmuFaultInfo fi{};
        (void)qcom_cam_smmu_read_fault(&gCam.pipe.smmu, QCOM_CAM_SMMU_CB_ICP, 0, &fi);
        uint32_t oy[4]{};
        if (tva && static_cast<size_t>(out_off) + 16u <= gCam.hwWork[0].tp10[0].bytes) {
            memcpy(oy, tva + out_off, sizeof(oy));
        }
        snprintf(out, cap,
            "GO %s: cfg_rc=%d cfg_err=%#x sreq=%#x creq=%#x sub_rc=%d done=%u->%u done_err=%#x outY=%08x/%08x/%08x/%08x smmu=%#x/%#x/%#x far=%#llx\n",
            is_bps ? "bps" : "ipe", cfg_rc, cfg_err, sreq, creq, sub_rc, d0, d1, done_err,
            oy[0], oy[1], oy[2], oy[3],
            fi.fsr, fi.fsynr0, fi.fsynr1, static_cast<unsigned long long>(fi.far));
        return 0;
    }

    snprintf(out, cap, "usage: r|w|cfg|cfg2|jpeg|iq|perf|mem|af|tele|dcal|ae|lsc|latch|rup|sweep|ipe|q2|ipecfg|ipefp|ipebuf|iperetry|fwcdm|fwscan|fwreg|m14replay|icpinfo|icpclear|icpw|icph|icpzero|icpr|icptpw|icptph|icptpz|icptpr|icpgo\n");
    return 0;
}
