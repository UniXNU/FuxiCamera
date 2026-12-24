/*
 * cam_darwin_host.cpp - Host ASan+UBSan test for Xiaomi 13 (fuxi) XNU/IOKit
 * 4-camera concurrent bridge, split lock hierarchy, 4 CSID SPIs, per-stream
 * on-demand 3-slot RAW + PD DMA pools (<= 192 MiB), and Hybrid PDAF APIs.
 */
#include <assert.h>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>

#include "QcomCameraDarwin.h"
#include "QcomCamIspWorkers.h"

struct IOLock {
    int depth;
};

task_t kernel_task = reinterpret_cast<task_t>(1);

static int gLockAllocs = 0;
static int gLockFrees = 0;
static int gSmmuLockCnt = 0;
static int gSmmuUnlockCnt = 0;
static int gWakeups = 0;
static int gDmaAllocs = 0;
static int gDmaFrees = 0;
static int gMapFrees = 0;

static void (*gIrqHandlers[1024])(void *);
static void *gIrqCtx[1024];
static int gIrqAttachedCnt = 0;
static uint32_t gTorchCalls = 0;
static uint32_t gTorchLastCh0Ma = 0;
static uint32_t gTorchLastCh1Ma = 0;
static uint32_t gFlashOffCalls = 0;
static uint32_t gStrobeCalls = 0;
static uint32_t gStrobeLastTotalMa = 0;
static uint32_t gStrobeLastWarm = 0;
static uint32_t gStrobeLastMs = 0;
static uint32_t gStrobeEndCalls = 0;

extern "C" bool qcom_pmic_flash_available(void) { return true; }
extern "C" int  qcom_pmic_flash_set_torch(uint32_t level_milli) {
    gTorchCalls++;
    gTorchLastCh0Ma = level_milli;
    return 0;
}
extern "C" int  qcom_pmic_flash_set_torch_cct(uint32_t level_milli, uint32_t warm_permille) {
    gTorchCalls++;
    gTorchLastCh0Ma = level_milli;
    gTorchLastCh1Ma = warm_permille;
    return 0;
}
extern "C" int  qcom_pmic_flash_set_torch_ma(uint32_t ch0_ma, uint32_t ch1_ma) {
    gTorchCalls++;
    gTorchLastCh0Ma = ch0_ma;
    gTorchLastCh1Ma = ch1_ma;
    return 0;
}
extern "C" int  qcom_pmic_flash_strobe(uint32_t per_chan_ma, uint32_t duration_ms) {
    gStrobeCalls++;
    gStrobeLastTotalMa = per_chan_ma * 2u;
    gStrobeLastMs = duration_ms;
    return 0;
}
extern "C" int  qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm_permille, uint32_t duration_ms) {
    gStrobeCalls++;
    gStrobeLastTotalMa = total_ma;
    gStrobeLastWarm = warm_permille;
    gStrobeLastMs = duration_ms;
    return 0;
}
extern "C" int  qcom_pmic_flash_strobe_end(bool) {
    gStrobeEndCalls++;
    return 0;
}
extern "C" int  qcom_pmic_flash_off(void) {
    gFlashOffCalls++;
    gTorchLastCh0Ma = 0u;
    gTorchLastCh1Ma = 0u;
    return 0;
}

struct FakeRegion {
    uint64_t pa;
    size_t   sz;
    uint8_t *buf;
};

static FakeRegion gRegions[24];
static int gRegionCnt = 0;

static uint8_t *findOrAllocRegion(uint64_t pa, size_t sz)
{
    for (int i = 0; i < gRegionCnt; i++) {
        if (gRegions[i].pa == pa && gRegions[i].sz == sz) return gRegions[i].buf;
    }
    assert(gRegionCnt < 24);
    uint8_t *buf = static_cast<uint8_t *>(calloc(1, sz));
    assert(buf != nullptr);
    gRegions[gRegionCnt++] = { pa, sz, buf };
    return buf;
}

static uint32_t *regWord(uint64_t pa, uint32_t off)
{
    for (int i = 0; i < gRegionCnt; i++) {
        if (gRegions[i].pa == pa && off + 4u <= gRegions[i].sz) {
            return reinterpret_cast<uint32_t *>(gRegions[i].buf + off);
        }
    }
    return nullptr;
}

static void putLe16(uint8_t *p, uint16_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
static void putLe32(uint8_t *p, uint32_t v) { putLe16(p, static_cast<uint16_t>(v)); putLe16(p + 2, static_cast<uint16_t>(v >> 16)); }

static void initHardwareMocks()
{
    uint8_t *db = findOrAllocRegion(SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
    putLe32(db + 4u, 0x0C0330DBu);
    const char *names[] = {
        "xo.lvl", "mxc.lvl", "mmcx.lvl",
        "bobb2", "bobb1", "smpg4", "smpg6", "ldoe1", "ldoe3",
        "ldoc2", "ldoc1", "ldob11", "ldob14", "ldob16",
        "ldom2", "ldom4", "ldom7", "ldom5", "ldom1", "ldom3",
        "CN0", "MM0", "MM1",
    };
    const uint32_t n = static_cast<uint32_t>(sizeof(names) / sizeof(names[0]));
    putLe16(db + 8u, 1u);
    putLe16(db + 10u, 0u);
    putLe16(db + 12u, 0x400u);
    putLe16(db + 14u, static_cast<uint16_t>(n));
    for (uint32_t i = 0; i < n; i++) {
        uint8_t *ent = db + 144u + 24u * i;
        memcpy(ent, names[i], strlen(names[i]));
        putLe32(ent + 16u, 0x30000u + 0x100u * i);
        if (i < 3u) {
            putLe16(ent + 20u, 6u);
            putLe16(ent + 22u, static_cast<uint16_t>(8u * i));
            uint8_t *d = db + 144u + 0x400u + 8u * i;
            putLe16(d + 0u, 0x40u);
            putLe16(d + 2u, 0x80u);
            putLe16(d + 4u, 256u);
        }
    }

    findOrAllocRegion(SM8550_CAM_PA_APPS_RSC, SM8550_CAM_SZ_APPS_RSC);
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0000u) = 0x00030000u;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00u + 672u * 2u + 0x28u) = 1u;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00u + 672u * 2u + 0x40u) = (1u << 16);

    findOrAllocRegion(SM8550_CAM_PA_GCC, SM8550_CAM_SZ_GCC);
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_AHB_CBCR) = 1u;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_NRT_AHB_CBCR) = 1u;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_RT_AHB_CBCR) = 1u;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_HF_AXI_CBCR) = 1u;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_SF_AXI_CBCR) = 1u;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_XO_CBCR) = 1u;

    findOrAllocRegion(SM8550_CAM_PA_TLMM, SM8550_CAM_SZ_TLMM);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_MCLK4 * 0x1000u) = (1u << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SDA * 0x1000u) = (1u << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SCL * 0x1000u) = (1u << 11);

    findOrAllocRegion(SM8550_CAM_PA_CAMCC, SM8550_CAM_SZ_CAMCC);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_TITAN_TOP_GDSCR + 4u) = (1u << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_IFE_0_GDSCR + 4u)     = (1u << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_IFE_1_GDSCR + 4u)     = (1u << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL0_BASE + CAMCC_PLL_MODE) = (1u << 31) | 5u;
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL3_BASE + CAMCC_PLL_MODE) = (1u << 31) | 5u;
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL4_BASE + CAMCC_PLL_MODE) = (1u << 31) | 5u;
    const uint32_t cbcrs[] = {
        CAMCC_CORE_AHB_CBCR, CAMCC_GDSC_CLK_CBCR, CAMCC_SLEEP_CLK_CBCR,
        CAMCC_CPAS_AHB_CBCR, CAMCC_CPAS_FAST_AHB_CBCR,
        CAMCC_CAMNOC_AXI_CBCR, CAMCC_CAMNOC_DCD_XO_CBCR, CAMCC_CAMNOC_XO_CBCR,
        CAMCC_CCI0_CBCR, CAMCC_CCI1_CBCR,
        CAMCC_MCLK1_CBCR, CAMCC_MCLK2_CBCR, CAMCC_MCLK3_CBCR, CAMCC_MCLK4_CBCR,
        CAMCC_CSID_CBCR, CAMCC_CSID_CSIPHY_RX_CBCR,
        CAMCC_IFE_0_CBCR, CAMCC_CPAS_IFE_0_CBCR, CAMCC_IFE_0_FAST_AHB_CBCR,
        CAMCC_IFE_1_CBCR, CAMCC_CPAS_IFE_1_CBCR, CAMCC_IFE_1_FAST_AHB_CBCR,
        CAMCC_IFE_LITE_CBCR, CAMCC_CPAS_IFE_LITE_CBCR,
        CAMCC_IFE_LITE_CSID_CBCR, CAMCC_IFE_LITE_CPHY_RX_CBCR, CAMCC_IFE_LITE_AHB_CBCR,
        CAMCC_CSI0PHYTIMER_CBCR, CAMCC_CSIPHY0_CBCR,
        CAMCC_CSI1PHYTIMER_CBCR, CAMCC_CSIPHY1_CBCR,
        CAMCC_CSI2PHYTIMER_CBCR, CAMCC_CSIPHY2_CBCR,
        CAMCC_CSI4PHYTIMER_CBCR, CAMCC_CSIPHY4_CBCR,
    };
    for (uint32_t off : cbcrs) *regWord(SM8550_CAM_PA_CAMCC, off) = 1u;

    const uint64_t cciPas[2] = { SM8550_CAM_PA_CCI0, SM8550_CAM_PA_CCI1 };
    for (uint64_t pa : cciPas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CCI);
        *regWord(pa, CCI2_HW_VERSION) = 0x01020000u;
        *regWord(pa, CCI2_IRQ_STATUS_0) = CCI2_IRQ_RST_DONE_ACK |
            CCI2_IRQ_M0_HALT_ACK | CCI2_IRQ_M1_HALT_ACK |
            CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M1_Q0_REPORT |
            CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M1_RD_DONE;
    }

    const uint64_t csidLitePas[2] = { SM8550_CAM_PA_CSID_LITE0, SM8550_CAM_PA_CSID_LITE1 };
    for (uint64_t pa : csidLitePas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CSID_LITE);
        *regWord(pa, CSID780_HW_VERSION)     = 0x07080000u;
        *regWord(pa, CSID780_TOP_IRQ_STATUS) = CSID780_TOP_IRQ_RESET_DONE;
    }
    const uint64_t csidFullPas[2] = { SM8550_CAM_PA_CSID0, SM8550_CAM_PA_CSID1 };
    for (uint64_t pa : csidFullPas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CSID);
        *regWord(pa, CSID780_HW_VERSION)     = 0x07080000u;
        *regWord(pa, CSID780_TOP_IRQ_STATUS) = CSID780_TOP_IRQ_RESET_DONE;
    }

    findOrAllocRegion(SM8550_CAM_PA_VFE0, SM8550_CAM_SZ_VFE);
    findOrAllocRegion(SM8550_CAM_PA_VFE1, SM8550_CAM_SZ_VFE);
    findOrAllocRegion(SM8550_CAM_PA_CSID_WRAPPER, SM8550_CAM_SZ_CSID_WRAPPER);

    findOrAllocRegion(SM8550_CAM_PA_APPS_SMMU, SM8550_CAM_SZ_APPS_SMMU);
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x000u) = 0x002F0406u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x020u) = 0x4C017E69u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x024u) = 0x60000046u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x028u) = 0x00005111u;
    for (uint32_t i = 0u; i < 105u; i++) {
        *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00u + 4u * i) = 0x00020000u;
    }
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800u + 4u * 103u) = 0x80001401u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00u + 4u * 103u) = 69u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800u + 4u * 104u) = 0x80000060u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00u + 4u * 104u) = 69u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000u + 4u * 69u)  = 0x00010000u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800u + 4u * 69u)  = 1u;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000u + 69u * 0x1000u) = 0u;
}

class FakeMap : public IOMemoryMap {
public:
    explicit FakeMap(void *p) : p_(p) {}
    uint64_t getVirtualAddress() const override { return reinterpret_cast<uint64_t>(p_); }
    void release() override { gMapFrees++; delete this; }
private:
    void *p_;
};

class FakeDevMem : public IODeviceMemory {
public:
    FakeDevMem(uint64_t pa, size_t sz) : pa_(pa), sz_(sz) {}
    IOMemoryMap *map(IOOptionBits) override {
        return new FakeMap(findOrAllocRegion(pa_, sz_));
    }
    void release() override { delete this; }
private:
    uint64_t pa_;
    size_t   sz_;
};

IODeviceMemory *IODeviceMemory::withRange(uint64_t address, size_t length)
{
    return new FakeDevMem(address, length);
}

static uint8_t *gWideRawSlots[3] = { nullptr, nullptr, nullptr };
static int gWideRawSlotCnt = 0;

class FakeBufDesc : public IOBufferMemoryDescriptor {
public:
    FakeBufDesc(size_t bytes, uint64_t pa) : bytes_(bytes), pa_(pa) {
        int rc = posix_memalign(&buf_, 16384u, bytes_);
        assert(rc == 0 && buf_ != nullptr);
        memset(buf_, 0, bytes_);
        const size_t wideAligned = (IMX800_RAW_BYTES + 16383u) & ~static_cast<size_t>(16383u);
        if (bytes_ == wideAligned && gWideRawSlotCnt < 3) {
            gWideRawSlots[gWideRawSlotCnt++] = static_cast<uint8_t *>(buf_);
        }
        gDmaAllocs++;
    }
    ~FakeBufDesc() override {
        free(buf_);
        gDmaFrees++;
    }
    IOReturn prepare() override { return kIOReturnSuccess; }
    void complete() override {}
    addr64_t getPhysicalSegment(IOByteCount, IOByteCount *length, IOOptionBits) override {
        if (length) *length = bytes_;
        return pa_;
    }
    IOMemoryMap *createMappingInTask(task_t, uint64_t, IOOptionBits) override {
        return new FakeMap(buf_);
    }
    void release() override { delete this; }
private:
    size_t   bytes_;
    uint64_t pa_;
    void    *buf_ = nullptr;
};

IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
    task_t, IOOptionBits, size_t capacity, uint64_t physicalMask)
{
    assert(physicalMask == 0x000000FFFFFFFF00ull);
    assert((capacity & 16383u) == 0u);
    assert(capacity >= 16384u && capacity <= QCOM_CAM_MAX_FULL_RAW_BYTES);
    static uint64_t nextPa = 0x0000000240000000ull;
    const uint64_t pa = nextPa;
    nextPa += 0x02000000ull;
    return new FakeBufDesc(capacity, pa);
}

void IODelay(uint32_t) {}
void IOSleep(uint32_t) {}
void *IOMallocData(size_t sz) { return calloc(1, sz); }
void IOFreeData(void *p, size_t) { free(p); }
IOLock *IOLockAlloc(void) { gLockAllocs++; return new IOLock{0}; }
void IOLockFree(IOLock *lk) { gLockFrees++; delete lk; }
void IOLockLock(IOLock *lk) { assert(lk->depth == 0); lk->depth++; }
void IOLockUnlock(IOLock *lk) { assert(lk->depth == 1); lk->depth--; }
static int gWaitCalls = 0;
struct HostThreadSlot {
    bool        inUse = false;
    bool        isTimeoutWait = false;
    bool        woken = false;
    bool        terminated = false;
    event_t     waitEv = nullptr;
    char        name[32]{};
    std::thread th;
};
static std::mutex gWaitMtx;
static std::condition_variable gWaitCv;
static HostThreadSlot gMainSlot{ true, false, false, false, nullptr, "main", {} };
static HostThreadSlot gWorkerSlots[16];
static int gWorkerCount = 0;
static std::atomic<int> gWorkersTerminated{0};
static thread_local HostThreadSlot *tlCurSlot = &gMainSlot;

thread_t current_thread(void) { return reinterpret_cast<thread_t>(tlCurSlot); }

void thread_set_thread_name(thread_t thread, const char *name)
{
    auto *slot = reinterpret_cast<HostThreadSlot *>(thread);
    if (!slot || !name) return;
    std::lock_guard<std::mutex> lk(gWaitMtx);
    snprintf(slot->name, sizeof(slot->name), "%s", name);
}

kern_return_t kernel_thread_start(thread_continue_t cont, void *parameter, thread_t *new_thread)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    if (gWorkerCount >= 16) return -1;
    HostThreadSlot *slot = &gWorkerSlots[gWorkerCount++];
    slot->inUse = true;
    slot->isTimeoutWait = false;
    slot->woken = false;
    slot->terminated = false;
    slot->waitEv = nullptr;
    slot->name[0] = '\0';
    slot->th = std::thread([slot, cont, parameter]() {
        tlCurSlot = slot;
        cont(parameter, 0);
    });
    if (new_thread) *new_thread = reinterpret_cast<thread_t>(slot);
    return KERN_SUCCESS;
}

kern_return_t thread_terminate(thread_t thread)
{
    auto *slot = reinterpret_cast<HostThreadSlot *>(thread);
    if (slot) {
        std::lock_guard<std::mutex> lk(gWaitMtx);
        slot->terminated = true;
    }
    gWorkersTerminated.fetch_add(1, std::memory_order_acq_rel);
    return KERN_SUCCESS;
}

void thread_deallocate(thread_t) {}

void thread_wakeup(event_t ev)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    gWakeups++;
    if (gMainSlot.waitEv == ev && ev != nullptr) {
        gMainSlot.woken = true;
    }
    for (int i = 0; i < gWorkerCount; i++) {
        if (gWorkerSlots[i].waitEv == ev && ev != nullptr) {
            gWorkerSlots[i].woken = true;
        }
    }
    gWaitCv.notify_all();
}

wait_result_t assert_wait(event_t ev, wait_interrupt_t)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    tlCurSlot->waitEv = ev;
    tlCurSlot->woken = false;
    tlCurSlot->isTimeoutWait = false;
    return 0;
}

wait_result_t assert_wait_timeout(event_t ev, wait_interrupt_t, uint32_t, uint32_t)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    gWaitCalls++;
    tlCurSlot->waitEv = ev;
    tlCurSlot->woken = false;
    tlCurSlot->isTimeoutWait = true;
    return 0;
}

kern_return_t thread_wakeup_thread(event_t ev, thread_t thread)
{
    auto *slot = reinterpret_cast<HostThreadSlot *>(thread);
    std::lock_guard<std::mutex> lk(gWaitMtx);
    if (slot && slot->waitEv == ev) {
        slot->woken = true;
        gWaitCv.notify_all();
    }
    return KERN_SUCCESS;
}

wait_result_t thread_block(thread_continue_t)
{
    std::unique_lock<std::mutex> lk(gWaitMtx);
    if (tlCurSlot->isTimeoutWait) {
        /* Host test timeout waits return immediately after recording gWaitCalls */
        tlCurSlot->waitEv = nullptr;
        tlCurSlot->woken = false;
        tlCurSlot->isTimeoutWait = false;
        return 0;
    }
    gWaitCv.wait(lk, []() { return tlCurSlot->woken; });
    tlCurSlot->waitEv = nullptr;
    tlCurSlot->woken = false;
    return 0;
}

static void joinAllHostWorkers()
{
    for (int i = 0; i < gWorkerCount; i++) {
        if (gWorkerSlots[i].th.joinable()) {
            gWorkerSlots[i].th.join();
        }
    }
}

extern "C" bool sm8550_apps_smmu_lock(void) { gSmmuLockCnt++; return true; }
extern "C" void sm8550_apps_smmu_unlock(void) { gSmmuUnlockCnt++; }
extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *ctx,
                                 uint32_t *out_intid, uint64_t *out_flags)
{
    assert(edge && intid >= 32u && intid < 1024u && handler != nullptr);
    gIrqHandlers[intid] = handler;
    gIrqCtx[intid] = ctx;
    if (out_intid) *out_intid = intid;
    if (out_flags) *out_flags = 0u;
    gIrqAttachedCnt++;
    return 0;
}

int main()
{
    initHardwareMocks();

    assert(qcom_camera_probe() == 0);
    assert(native_camera_stats[0] == 2);
    /* Verify ALL 4 dedicated CSID SPIs attached (CSID0=601, LITE1=376, LITE0=605, CSID1=603) */
    assert(gIrqAttachedCnt == 4);
    const uint32_t intidWide  = 32u + SM8550_CAM_SPI_CSID0;
    const uint32_t intidFront = 32u + SM8550_CAM_SPI_CSID_LITE1;
    const uint32_t intidUltra = 32u + SM8550_CAM_SPI_CSID_LITE0;
    const uint32_t intidTele  = 32u + SM8550_CAM_SPI_CSID1;
    assert(intidWide == 633u && intidFront == 408u && intidUltra == 637u && intidTele == 635u);
    assert(gIrqHandlers[intidWide]  != nullptr && gIrqHandlers[intidFront] != nullptr);
    assert(gIrqHandlers[intidUltra] != nullptr && gIrqHandlers[intidTele]  != nullptr);
    assert(qcom_camera_total_dma_bytes() == 0u); /* Zero idle DMA RAM! */

    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    assert(info.powered_up == 1u && info.sensors_awake == 0u);
    assert(info.cci0_ver == 0x01020000u && info.cci1_ver == 0x01020000u);

    /* 1. Start ALL 4 CAMERAS CONCURRENTLY with on-demand 3-slot RAW + PD DMA pools! */
    const int preStartLocks = gSmmuLockCnt;
    assert(preStartLocks == gSmmuUnlockCnt && preStartLocks > 0);
    assert(qcom_camera_start_stream(0u, QCOM_CAM_MODE_VIDEO_16_9_30) == 0); /* Wide + PD */
    assert(qcom_camera_start_stream(1u, QCOM_CAM_MODE_VIDEO_16_9_30) == 0); /* Front */
    assert(qcom_camera_start_stream(2u, QCOM_CAM_MODE_VIDEO_16_9_30) == 0); /* Ultra */
    assert(qcom_camera_start_stream(3u, QCOM_CAM_MODE_VIDEO_16_9_30) == 0); /* Tele + PD */

    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800u + 4u * 102u) == 0x80000800u);
    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800u + 4u * 101u) == 0x80000820u);
    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800u + 4u * 9u) == 0u);
    assert(gSmmuLockCnt == gSmmuUnlockCnt);

    /* Bounded 4-camera DMA footprint strictly <= 192 MiB (~108 MiB for all 4 in 16:9 + dual PD) */
    const size_t totalDma4 = qcom_camera_total_dma_bytes();
    assert(totalDma4 > 90u * 1024u * 1024u && totalDma4 <= 192u * 1024u * 1024u);

    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1u && info.front_streaming == 1u &&
           info.ultra_streaming == 1u && info.tele_streaming == 1u);
    assert(info.sensors_awake == 1u && info.smmu_cb == 69u && info.total_dma_bytes == totalDma4);

    /* 2. Fire concurrent RAW + PD IRQs across ALL 4 CSIDs! */
    uint8_t nv12[64u * 48u * 3u / 2u]{};
    assert(qcom_camera_copy_nv12(0u, nv12, 64u, 48u) == -2);

    *regWord(SM8550_CAM_PA_CSID0, CSID780_BUF_DONE_IRQ_STATUS) =
        CSID780_FULL_BUF_DONE_RDI(0u) | CSID780_FULL_BUF_DONE_RDI(1u);
    gIrqHandlers[intidWide](gIrqCtx[intidWide]);

    *regWord(SM8550_CAM_PA_CSID_LITE1, CSID780_BUF_DONE_IRQ_STATUS) = CSID780_LITE_BUF_DONE_RDI(0u);
    gIrqHandlers[intidFront](gIrqCtx[intidFront]);

    *regWord(SM8550_CAM_PA_CSID_LITE0, CSID780_BUF_DONE_IRQ_STATUS) = CSID780_LITE_BUF_DONE_RDI(0u);
    gIrqHandlers[intidUltra](gIrqCtx[intidUltra]);

    *regWord(SM8550_CAM_PA_CSID1, CSID780_BUF_DONE_IRQ_STATUS) =
        CSID780_FULL_BUF_DONE_RDI(0u) | CSID780_FULL_BUF_DONE_RDI(1u);
    gIrqHandlers[intidTele](gIrqCtx[intidTele]);

    /* 4 RAW wakeups + 2 PD wakeups = 6 wakeups! */
    assert(gWakeups == 6);
    qcom_camera_get_info(&info);
    assert(info.rear_frames == 1u && info.front_frames == 1u &&
           info.ultra_frames == 1u && info.tele_frames == 1u);
    assert(info.wide_pd_frames == 1u && info.tele_pd_frames == 1u);

    /* 3. Verify new per-stream RAW, PD, Touch ROI, Focus State & PDAF Telemetry APIs */
    uint8_t rawSlice[IMX800_RAW_STRIDE * 4u]{};
    uint32_t rawSeq = 0u;
    assert(qcom_camera_read_frame(0u, rawSlice, IMX800_RAW_STRIDE, 4u, sizeof(rawSlice), &rawSeq, 20u) == 1);
    assert(rawSeq == 1u);

    uint8_t *telePd = static_cast<uint8_t *>(calloc(1u, 576u * 504u));
    assert(telePd != nullptr);
    uint32_t pdBytes = 0u, pdSeq = 0u;
    assert(qcom_camera_read_pd(3u, telePd, 576u * 504u, &pdBytes, &pdSeq, 20u) == 1);
    assert(pdBytes == 576u * 504u && pdSeq == 1u);
    free(telePd);

    QcomCamAfRoi touchRoi = { QCOM_CAM_AF_ROI_TOUCH, 20000u, 20000u, 10486u, 10486u, 1000u, 0u };
    assert(qcom_camera_set_focus_roi(0u, &touchRoi) == 0);
    QcomCamAfState afSt{};
    assert(qcom_camera_get_focus_state(0u, &afSt) == 0);
    assert(afSt.roi.source == QCOM_CAM_AF_ROI_TOUCH && afSt.roi.x_q16 == 20000u);

    QcomCamPdafTelemetry ptel{};
    assert(qcom_camera_get_pdaf_telemetry(0u, &ptel) == 0);
    assert(ptel.pd_active == 1u && ptel.pd_frames == 1u && ptel.pd_width == 4384u && ptel.pd_height == 616u);
    assert(ptel.roi.source == QCOM_CAM_AF_ROI_TOUCH);
    assert(qcom_camera_get_pdaf_telemetry(3u, &ptel) == 0);
    assert(ptel.pd_active == 1u && ptel.pd_frames == 1u && ptel.pd_width == 456u && ptel.pd_height == 504u);

    /* 4. Verify ISP copy/grab, controls, flash sync, and telemetry on active Wide stream */
    assert(qcom_camera_copy_nv12(0u, nv12, 64u, 48u) == 0);
    assert(nv12[0] == 16u && nv12[64u * 48u] == 128u && nv12[64u * 48u + 1u] == 128u);

    uint8_t yuy2[64u * 48u * 2u]{};
    uint32_t lastSeq = 0u;
    assert(qcom_camera_copy_yuy2(0u, yuy2, 64u, 48u) == 0);
    assert(yuy2[0] == 16u && yuy2[1] == 128u && yuy2[2] == 16u && yuy2[3] == 128u);
    assert(qcom_camera_grab_yuy2(0u, yuy2, 64u, 48u, &lastSeq, 50u) == 1);
    assert(lastSeq == 1u && gWaitCalls == 0);
    assert(qcom_camera_grab_yuy2(0u, yuy2, 64u, 48u, &lastSeq, 50u) == 0);
    assert(lastSeq == 1u && gWaitCalls == 1);

    assert(qcom_camera_set_exposure(0u, 1024u) == 0);
    assert(qcom_camera_set_gain(0u, 0x0080u) == 0);
    assert(qcom_camera_set_gain_q8(0u, 4u * 256u) == 0);
    assert(qcom_camera_set_antibanding(0u, QCOM_CAM_ANTIBAND_60HZ) == 0);
    assert(qcom_camera_set_antibanding(0u, QCOM_CAM_ANTIBAND_50HZ) == 0);
    assert(qcom_camera_set_wb_temp(0u, 4200u) == 0);
    assert(qcom_camera_set_wb_auto(0u, 1) == 0);
    assert(qcom_camera_set_ae_auto(0u, 1) == 0);
    assert(qcom_camera_set_brightness(0u, 8) == 0);
    assert(qcom_camera_set_brightness(0u, 0) == 0);
    assert(qcom_camera_set_color_space(0u, 0, 0) == 0);

    uint8_t bgra[64u * 48u * 4u]{};
    assert(qcom_camera_copy_bgra(0u, bgra, 64u, 48u) == 0);
    assert(bgra[3] == 0xFFu);

    const uint32_t yStr = 96u, uvStr = 128u;
    const size_t uvOff = 8192u;
    uint8_t stridedNv12[uvOff + uvStr * 24u]{};
    uint32_t nv12Seq = 0u;
    assert(qcom_camera_grab_nv12_strided(0u, stridedNv12, yStr, stridedNv12 + uvOff, uvStr,
                                         64u, 48u, &nv12Seq, 20u) == 1);
    assert(nv12Seq == 1u && stridedNv12[0] == 16u && stridedNv12[uvOff] == 128u);

    const uint32_t bgraStr = 64u * 4u + 32u;
    uint8_t stridedBgra[bgraStr * 48u]{};
    uint32_t bgraSeq = 0u;
    assert(qcom_camera_grab_bgra_strided(0u, stridedBgra, bgraStr, 64u, 48u, &bgraSeq, 20u) == 1);
    assert(bgraSeq == 1u && stridedBgra[3] == 0xFFu);

    assert(qcom_camera_copy_raw10(0u, rawSlice, IMX800_RAW_STRIDE, 4u, sizeof(rawSlice)) == 0);
    assert(qcom_camera_copy_raw10(0u, rawSlice, IMX800_RAW_STRIDE, 4u, sizeof(rawSlice) - 1u) == -4);

    QcomCameraStreamTelemetry tel{};
    assert(qcom_camera_get_stream_telemetry(0u, &tel) == 0);
    assert(tel.sensor_id == QCOM_CAM_REAR_MAIN && tel.streaming == 1u && tel.hw_frames == 1u);
    assert(tel.raw_width == IMX800_RAW_WIDTH && tel.raw_height == IMX800_RAW_HEIGHT && tel.max_fps == 30u);
    assert(qcom_camera_get_stream_telemetry(QCOM_CAM_ACTIVE_STREAMS, &tel) == -1);

    assert(qcom_camera_set_focus_dac(0u, 480u) == 0);
    assert(qcom_camera_get_focus_dac(0u) == 480u);
    assert(qcom_camera_set_focus_auto(0u, 1) == 0);

    assert(qcom_camera_flash_available() == 1);
    assert(qcom_camera_set_flash_mode(0u, QCOM_CAM_FLASH_TORCH) == 0);
    assert(gTorchLastCh0Ma == 90u && gTorchLastCh1Ma == 90u);
    assert(qcom_camera_set_flash_mode(0u, QCOM_CAM_FLASH_AUTO) == 0);
    assert(gTorchLastCh0Ma == 0u && gFlashOffCalls >= 1u);
    assert(qcom_camera_capture_still_yuy2(0u, yuy2, 64u, 48u, 1, 20u) == 0);
    assert(gStrobeCalls == 1u && gStrobeLastTotalMa == 800u && gStrobeLastMs == 200u);
    assert(gStrobeLastWarm >= 200u && gStrobeLastWarm <= 800u && gStrobeEndCalls == 1u);

    /* Verify new PR #8 QcomCameraDarwin APIs: LSC getter, AE metering/cap, torch CCT, strided still capture */
    QcomCamLscTable lscTbl{};
    assert(qcom_camera_get_lsc(QCOM_CAM_REAR_MAIN, &lscTbl) == 0);
    assert(qcom_camera_get_lsc(QCOM_CAM_SENSOR_COUNT, &lscTbl) == -1);
    assert(qcom_camera_set_ae_metering(0u, QCOM_CAM_AE_METER_SPOT) == 0);
    assert(qcom_camera_set_ae_metering(0u, QCOM_CAM_AE_METER_CENTER) == 0);
    assert(qcom_camera_set_ae_max_gain(0u, 2048u) == 0);
    assert(qcom_camera_set_torch_cct(500u, 650u) == 0);
    assert(gTorchLastCh0Ma == 500u && gTorchLastCh1Ma == 650u);
    assert(qcom_camera_set_torch_cct(0u, 500u) == 0);

    uint32_t stillFired = 0u, stillMa = 0u, stillCct = 0u;
    assert(qcom_camera_capture_still_nv12_strided(0u, stridedNv12, yStr, stridedNv12 + uvOff, uvStr,
                                                  64u, 48u, 1, 450u, 20u,
                                                  &stillFired, &stillMa, &stillCct) == 0);
    assert(stillFired == 1u && stillMa == 800u && stillCct > 0u && gStrobeCalls == 2u && gStrobeLastWarm == 450u);
    assert(qcom_camera_capture_still_bgra_strided(0u, stridedBgra, bgraStr, 64u, 48u, 0, 0u, 20u,
                                                  &stillFired, &stillMa, &stillCct) == 0);
    assert(stillFired == 0u && stillMa == 0u);

    /* 4b. Verify persistent 4-worker Gold-core kernel ISP pool ("fuxi-cam-isp0..3")
     *     executes >=128-row frames in parallel with 100% bit-exactness vs 1-band sync! */
    assert(gWorkerCount == static_cast<int>(QCOM_CAM_ISP_WORKERS));
    for (int wi = 0; wi < gWorkerCount; wi++) {
        char expected[16];
        snprintf(expected, sizeof(expected), "fuxi-cam-isp%d", wi);
        /* Wait briefly if worker hasn't finished thread_set_thread_name yet */
        for (int sp = 0; sp < 1000; sp++) {
            std::lock_guard<std::mutex> lk(gWaitMtx);
            if (strcmp(gWorkerSlots[wi].name, expected) == 0) break;
            std::this_thread::yield();
        }
        std::lock_guard<std::mutex> lk(gWaitMtx);
        assert(strcmp(gWorkerSlots[wi].name, expected) == 0);
    }

    /* Exercise ALL 9 new 3A / ISP control & V57AP META telemetry APIs */
    assert(qcom_camera_set_isp_quality(0u, QCOM_CAM_ISP_QUALITY_HQ_5X5) == 0);
    assert(qcom_camera_set_orientation_compensate(0u, 1, 1) == 0);
    assert(qcom_camera_set_ae_bias(0u, 256) == 0); /* +1.0 EV */
    QcomCamAeRoi aeRoi = { 16384u, 16384u, 32768u, 32768u, 1000u };
    assert(qcom_camera_set_ae_roi(0u, &aeRoi) == 0);
    assert(qcom_camera_set_manual_ae(0u, 10000000ull, 512u) == 0);
    assert(qcom_camera_set_ae_lock(0u, 1) == 0);
    assert(qcom_camera_set_manual_awb(0u, 6400u, 4096u, 5600u) == 0);
    assert(qcom_camera_set_awb_lock(0u, 1) == 0);

    QcomCamera3ATelemetry t3a{};
    assert(qcom_camera_get_3a_telemetry(0u, &t3a) == 0);
    assert(t3a.shutter_ns > 0ull && t3a.again_q8 >= 500u && t3a.again_q8 <= 524u);
    assert(t3a.sensor_dgain_q8 == 256u && t3a.isp_dgain_q8 == 256u);
    assert(t3a.ae_locked == 1u && t3a.ae_bias_q8 == 256 && t3a.ae_manual == 1u);
    assert(t3a.awb_locked == 1u && t3a.awb_manual == 1u);
    assert(t3a.wb_gains_q12[0] == 6400u && t3a.wb_gains_q12[1] == 4096u && t3a.wb_gains_q12[2] == 5600u);
    assert(t3a.rg_gain_q14 == (6400u << 2) && t3a.bg_gain_q14 == (5600u << 2));
    assert(t3a.isp_quality == static_cast<uint8_t>(QCOM_CAM_ISP_QUALITY_HQ_5X5));
    assert(t3a.orientation_comp == 1u);
    for (int r = 0; r < 3; r++) {
        const int rsum = static_cast<int>(t3a.ccm_q12[r * 3]) +
                         static_cast<int>(t3a.ccm_q12[r * 3 + 1]) +
                         static_cast<int>(t3a.ccm_q12[r * 3 + 2]);
        assert(rsum == 4096);
    }
    QcomCamera3ATelemetry dummyT3a{};
    assert(qcom_camera_get_3a_telemetry(QCOM_CAM_ACTIVE_STREAMS, &dummyT3a) == -1);

    /* Run 4-worker parallel 256x192 NV12 grab (dst_h=192 >= kMinParallelRows=128) & verify
     * 100% bit-exact output against 1-band sync reference on exact same RAW10 frame! */
    assert(qcom_camera_set_orientation_compensate(0u, 0, 0) == 0);
    assert(qcom_camera_set_isp_quality(0u, QCOM_CAM_ISP_QUALITY_FAST_2X2) == 0);
    const uint32_t parW = 256u, parH = 192u;
    const size_t parNv12Sz = qcom_cam_nv12_bytes(parW, parH);
    uint8_t *parNv12 = static_cast<uint8_t *>(calloc(1u, parNv12Sz));
    uint8_t *refNv12 = static_cast<uint8_t *>(calloc(1u, parNv12Sz));
    uint8_t *rawCopy = static_cast<uint8_t *>(calloc(1u, IMX800_RAW_BYTES));
    assert(parNv12 && refNv12 && rawCopy);

    /* Paint non-zero patterned RAW10 scene across all 3 Wide DMA slots so all 4 parallel
     * worker threads compute real non-trivial pixels across every band! */
    for (int sl = 0; sl < gWideRawSlotCnt; sl++) {
        uint8_t *rawBuf = gWideRawSlots[sl];
        if (!rawBuf) continue;
        for (uint32_t y = 0u; y < IMX800_RAW_HEIGHT; y++) {
            uint8_t *row = rawBuf + static_cast<size_t>(y) * IMX800_RAW_STRIDE;
            const uint8_t pat = static_cast<uint8_t>(48u + ((y >> 3) & 0x7Fu));
            memset(row, pat, IMX800_RAW_STRIDE);
        }
    }

    /* Trigger fresh CSID0 frame so grab runs parallel 4-worker pool */
    *regWord(SM8550_CAM_PA_CSID0, CSID780_BUF_DONE_IRQ_STATUS) = CSID780_FULL_BUF_DONE_RDI(0u);
    gIrqHandlers[intidWide](gIrqCtx[intidWide]);
    uint32_t parSeq = 0u;
    assert(qcom_camera_grab_nv12_strided(0u, parNv12, parW, parNv12 + (size_t)parW * parH, parW,
                                         parW, parH, &parSeq, 50u) == 1);
    assert(parSeq == 2u);
    assert(parNv12[0] > 30u && parNv12[(parH - 1u) * parW + (parW - 1u)] > 30u);
    assert(qcom_camera_copy_raw10(0u, rawCopy, IMX800_RAW_STRIDE, IMX800_RAW_HEIGHT, IMX800_RAW_BYTES) == 0);

    QcomCamIspConfig refCfg{};
    qcom_cam_isp_default_config(&refCfg, QCOM_CAM_REAR_MAIN);
    refCfg.quality = QCOM_CAM_ISP_QUALITY_FAST_2X2;
    refCfg.analog_gain_q8 = t3a.again_q8;
    refCfg.digital_gain_q8 = t3a.isp_dgain_q8;
    refCfg.lux_idx = t3a.lux_idx;
    QcomCamAwbState refAwb{};
    qcom_cam_awb_init(&refAwb, QCOM_CAM_REAR_MAIN);
    qcom_cam_awb_set_manual_gains(&refAwb, 6400u, 4096u, 5600u);
    qcom_cam_awb_set_lock(&refAwb, 1);
    refCfg.wb_auto = 0u;
    refCfg.awb_state = &refAwb;
    QcomCamIspJob refJob{};
    assert(qcom_cam_isp_job_prepare(&refJob, rawCopy, IMX800_RAW_WIDTH, IMX800_RAW_HEIGHT, IMX800_RAW_STRIDE,
                                    &refCfg, QCOM_CAM_ISP_FMT_NV12_STRIDED,
                                    refNv12, parW, refNv12 + (size_t)parW * parH, parW,
                                    parW, parH, 1u, nullptr, nullptr, nullptr) == 0);
    qcom_cam_isp_job_run_sync(&refJob);
    assert(memcmp(parNv12, refNv12, parNv12Sz) == 0);

    /* Restore auto 3A controls cleanly */
    assert(qcom_camera_set_ae_lock(0u, 0) == 0);
    assert(qcom_camera_set_awb_lock(0u, 0) == 0);
    assert(qcom_camera_set_ae_auto(0u, 1) == 0);
    assert(qcom_camera_set_wb_auto(0u, 1) == 0);
    assert(qcom_camera_set_isp_quality(0u, QCOM_CAM_ISP_QUALITY_AUTO) == 0);
    free(parNv12);
    free(refNv12);
    free(rawCopy);

    /* Stop all 4 streams individually -> verify on-demand DMA pools drop to 0 bytes! */
    assert(qcom_camera_set_mode(0u, QCOM_CAM_MODE_STILL_4_3_30) == -3); /* rejected while streaming */
    qcom_camera_stop_stream(0u);
    qcom_camera_stop_stream(1u);
    qcom_camera_stop_stream(2u);
    qcom_camera_stop_stream(3u);
    assert(qcom_camera_total_dma_bytes() == 0u);

    /* 5. Backward-compatible select_rear() & mode switching still work cleanly */
    assert(qcom_camera_set_mode(0u, QCOM_CAM_MODE_STILL_4_3_30) == 0);
    assert(qcom_camera_get_mode(0u) == QCOM_CAM_MODE_STILL_4_3_30);
    assert(qcom_camera_start(0u) == 0);
    qcom_camera_stop(0u);
    assert(qcom_camera_set_mode(0u, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);

    assert(qcom_camera_select_rear(QCOM_CAM_REAR_ULTRA) == 0);
    assert(qcom_camera_get_rear_sensor() == QCOM_CAM_REAR_ULTRA);
    assert(qcom_camera_start(0u) == 0);
    *regWord(SM8550_CAM_PA_CSID_LITE0, CSID780_BUF_DONE_IRQ_STATUS) = CSID780_LITE_BUF_DONE_RDI(0u);
    gIrqHandlers[intidUltra](gIrqCtx[intidUltra]);
    qcom_camera_get_info(&info);
    assert(info.rear_frames == 1u); /* Routed via sensor-aware ISR to aliased slot 0! */
    qcom_camera_stop(0u);

    assert(qcom_camera_select_rear(QCOM_CAM_REAR_TELE) == 0);
    assert(qcom_camera_get_rear_sensor() == QCOM_CAM_REAR_TELE);
    assert(qcom_camera_start(0u) == 0);
    qcom_camera_stop(0u);
    assert(qcom_camera_select_rear(QCOM_CAM_REAR_MAIN) == 0);

    QcomCamEepromCal ecal{};
    assert(qcom_camera_get_eeprom(QCOM_CAM_REAR_MAIN, &ecal) == 0);
    QcomCamOisInfo oinfo{};
    assert(qcom_camera_get_ois_info(QCOM_CAM_REAR_MAIN, &oinfo) == 0);
    assert(qcom_camera_get_ois_info(QCOM_CAM_SENSOR_COUNT, &oinfo) == -1);
    QcomCamOisHallBatch ohb{};
    assert(qcom_camera_read_ois_hall(QCOM_CAM_ACTIVE_STREAMS, 1000ull, &ohb) == -1);
    assert(qcom_camera_set_ois_gyro_role(QCOM_CAM_ACTIVE_STREAMS, 1) == -1);

    qcom_camera_idle();
    qcom_camera_shutdown();
    joinAllHostWorkers();
    assert(gWorkersTerminated.load() == static_cast<int>(QCOM_CAM_ISP_WORKERS));
    assert(native_camera_stats[0] == 0);
    assert(qcom_camera_total_dma_bytes() == 0u);
    assert(gLockAllocs == 7 && gLockFrees == 7); /* 4 streamLock + 1 hwLock + 2 cciLock */
    assert(gDmaAllocs > 0 && gDmaAllocs == gDmaFrees);

    for (int i = 0; i < gRegionCnt; i++) free(gRegions[i].buf);
    printf("PASS cam_darwin_host\n");
    return 0;
}
