/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_protocol_host.cpp - End-to-end ASan+UBSan+Werror integration test of the
 * full V57AP AppleH16CamIn protocol engine (FuxiAppleH16Abi.c) wired directly
 * into QcomCameraDarwin.cpp + SM8550 4-cam pipeline:
 *   - SEL 10 kIOReturnNoPower (0xe00002e3) gate + cls=2 epoch gate
 *   - Multi-cam concurrency (Wide+Ultra, Rear+Front, Wide+Tele, SEL 68/69 0x3400/0x3401)
 *   - Seamless Xiaomi 13 ch0 zoom on stock V57AP (plat=0x63, h16-tele=0):
 *     1x Wide -> 2x IMX800 ISZ -> 2.8x Tele pre-warm -> 3.2x physical S5K3K1 Tele -> 1x Wide
 *   - ALL AF/AE/AWB/OIS(0x0743)/Flash/Torch/FPS(0x0208)/Crop/Output/Still CISP opcodes
 *   - 0x0121 (6 error counters), 0x0122 (property store), 0x061d (+0x4e), 0x0632
 *   - Distinct PREVIEW / VIDEO / STILL capture paths + 79-slot META / STILL_META
 *   - 64-entry diagnostic ring verification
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

#include "FuxiAppleH16Abi.h"
#include "QcomCameraDarwin.h"
#include "QcomCamIspWorkers.h"

struct IOLock {
    std::mutex mtx;
};

task_t kernel_task = reinterpret_cast<task_t>(1);

static void (*gIrqHandlers[1024])(void *);
static void *gIrqCtx[1024];

static uint32_t gTorchCalls = 0U;
static uint32_t gTorchLvl   = 0U;
static uint32_t gTorchWarm  = 0U;
static uint32_t gStrobeCalls = 0U;
static uint32_t gStrobeMa    = 0U;
static uint32_t gStrobeWarm  = 0U;
static uint32_t gFlashOffCalls = 0U;
static int      gStrobeProp  = 0;

extern "C" bool qcom_pmic_flash_available(void) { return true; }
extern "C" int  qcom_pmic_flash_set_torch(uint32_t lvl) { gTorchCalls++; gTorchLvl = lvl; return 0; }
extern "C" int  qcom_pmic_flash_set_torch_cct(uint32_t lvl, uint32_t warm) {
    gTorchCalls++; gTorchLvl = lvl; gTorchWarm = warm; return 0;
}
extern "C" int  qcom_pmic_flash_set_torch_ma(uint32_t c0, uint32_t c1) {
    gTorchCalls++; gTorchLvl = c0 + c1; return 0;
}
extern "C" int  qcom_pmic_flash_strobe(uint32_t per_ch, uint32_t) {
    gStrobeCalls++; gStrobeMa = per_ch * 2U; return 0;
}
extern "C" int  qcom_pmic_flash_strobe_cct(uint32_t total_ma, uint32_t warm, uint32_t) {
    gStrobeCalls++; gStrobeMa = total_ma; gStrobeWarm = warm; return 0;
}
extern "C" int  qcom_pmic_flash_strobe_end(bool) { return 0; }
extern "C" int  qcom_pmic_flash_off(void) { gFlashOffCalls++; gTorchLvl = 0U; return 0; }

struct FakeRegion { uint64_t pa; size_t sz; uint8_t *buf; };
static FakeRegion gRegions[24];
static int gRegionCnt = 0;

static uint8_t *findOrAllocRegion(uint64_t pa, size_t sz)
{
    for (int i = 0; i < gRegionCnt; i++) {
        if (gRegions[i].pa == pa && gRegions[i].sz == sz) return gRegions[i].buf;
    }
    assert(gRegionCnt < 24);
    uint8_t *buf = static_cast<uint8_t *>(calloc(1U, sz));
    assert(buf != nullptr);
    gRegions[gRegionCnt++] = { pa, sz, buf };
    return buf;
}

static uint32_t *regWord(uint64_t pa, uint32_t off)
{
    for (int i = 0; i < gRegionCnt; i++) {
        if (gRegions[i].pa == pa && off + 4U <= gRegions[i].sz) {
            return reinterpret_cast<uint32_t *>(gRegions[i].buf + off);
        }
    }
    return nullptr;
}

static void putLe16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2U); }
static void putLe32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4U); }
static uint16_t getLe16(const uint8_t *p) { uint16_t v = 0U; memcpy(&v, p, 2U); return v; }
static uint32_t getLe32(const uint8_t *p) { uint32_t v = 0U; memcpy(&v, p, 4U); return v; }
static uint64_t getLe64(const uint8_t *p) { uint64_t v = 0ULL; memcpy(&v, p, 8U); return v; }

static void initHwMocks()
{
    uint8_t *db = findOrAllocRegion(SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
    putLe32(db + 4U, 0x0C0330DBU);
    const char *names[] = {
        "xo.lvl", "mxc.lvl", "mmcx.lvl",
        "bobb2", "bobb1", "smpg4", "smpg6", "ldoe1", "ldoe3",
        "ldoc2", "ldoc1", "ldob11", "ldob14", "ldob16",
        "ldom2", "ldom4", "ldom7", "ldom5", "ldom1", "ldom3",
        "CN0", "MM0", "MM1",
    };
    const uint32_t n = static_cast<uint32_t>(sizeof(names) / sizeof(names[0]));
    putLe16(db + 8U, 1U);
    putLe16(db + 12U, 0x400U);
    putLe16(db + 14U, static_cast<uint16_t>(n));
    for (uint32_t i = 0U; i < n; i++) {
        uint8_t *ent = db + 144U + 24U * i;
        memcpy(ent, names[i], strlen(names[i]));
        putLe32(ent + 16U, 0x30000U + 0x100U * i);
        if (i < 3U) {
            putLe16(ent + 20U, 6U);
            putLe16(ent + 22U, static_cast<uint16_t>(8U * i));
            uint8_t *d = db + 144U + 0x400U + 8U * i;
            putLe16(d + 0U, 0x40U);
            putLe16(d + 2U, 0x80U);
            putLe16(d + 4U, 256U);
        }
    }

    findOrAllocRegion(SM8550_CAM_PA_APPS_RSC, SM8550_CAM_SZ_APPS_RSC);
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0000U) = 0x00030000U;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00U + 672U * 2U + 0x28U) = 1U;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00U + 672U * 2U + 0x40U) = (1U << 16);

    findOrAllocRegion(SM8550_CAM_PA_GCC, SM8550_CAM_SZ_GCC);
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_AHB_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_NRT_AHB_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_RT_AHB_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_HF_AXI_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_SF_AXI_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_XO_CBCR) = 1U;

    findOrAllocRegion(SM8550_CAM_PA_TLMM, SM8550_CAM_SZ_TLMM);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_MCLK4 * 0x1000U) = (1U << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SDA * 0x1000U) = (1U << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SCL * 0x1000U) = (1U << 11);

    findOrAllocRegion(SM8550_CAM_PA_CAMCC, SM8550_CAM_SZ_CAMCC);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_TITAN_TOP_GDSCR + 4U) = (1U << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_IFE_0_GDSCR + 4U)     = (1U << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_IFE_1_GDSCR + 4U)     = (1U << 16);
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL0_BASE + CAMCC_PLL_MODE) = (1U << 31) | 5U;
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL3_BASE + CAMCC_PLL_MODE) = (1U << 31) | 5U;
    *regWord(SM8550_CAM_PA_CAMCC, CAMCC_PLL4_BASE + CAMCC_PLL_MODE) = (1U << 31) | 5U;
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
    for (uint32_t off : cbcrs) *regWord(SM8550_CAM_PA_CAMCC, off) = 1U;

    const uint64_t cciPas[2] = { SM8550_CAM_PA_CCI0, SM8550_CAM_PA_CCI1 };
    for (uint64_t pa : cciPas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CCI);
        *regWord(pa, CCI2_HW_VERSION) = 0x01020000U;
        *regWord(pa, CCI2_IRQ_STATUS_0) = CCI2_IRQ_RST_DONE_ACK |
            CCI2_IRQ_M0_HALT_ACK | CCI2_IRQ_M1_HALT_ACK |
            CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M1_Q0_REPORT |
            CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M1_RD_DONE;
    }

    const uint64_t csidLitePas[2] = { SM8550_CAM_PA_CSID_LITE0, SM8550_CAM_PA_CSID_LITE1 };
    for (uint64_t pa : csidLitePas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CSID_LITE);
        *regWord(pa, CSID780_HW_VERSION)     = 0x07080000U;
        *regWord(pa, CSID780_TOP_IRQ_STATUS) = CSID780_TOP_IRQ_RESET_DONE;
    }
    const uint64_t csidFullPas[2] = { SM8550_CAM_PA_CSID0, SM8550_CAM_PA_CSID1 };
    for (uint64_t pa : csidFullPas) {
        findOrAllocRegion(pa, SM8550_CAM_SZ_CSID);
        *regWord(pa, CSID780_HW_VERSION)     = 0x07080000U;
        *regWord(pa, CSID780_TOP_IRQ_STATUS) = CSID780_TOP_IRQ_RESET_DONE;
    }

    findOrAllocRegion(SM8550_CAM_PA_VFE0, SM8550_CAM_SZ_VFE);
    findOrAllocRegion(SM8550_CAM_PA_VFE1, SM8550_CAM_SZ_VFE);
    findOrAllocRegion(SM8550_CAM_PA_CSID_WRAPPER, SM8550_CAM_SZ_CSID_WRAPPER);

    findOrAllocRegion(SM8550_CAM_PA_APPS_SMMU, SM8550_CAM_SZ_APPS_SMMU);
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x000U) = 0x002F0406U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x020U) = 0x4C017E69U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x024U) = 0x60000046U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x028U) = 0x00005111U;
    for (uint32_t i = 0U; i < 105U; i++) {
        *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * i) = 0x00020000U;
    }
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 103U) = 0x80001401U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 103U) = 69U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 104U) = 0x80000060U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 104U) = 69U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 69U)  = 0x00010000U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 69U)  = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 69U * 0x1000U) = 0U;
}

class FakeMap : public IOMemoryMap {
public:
    explicit FakeMap(void *p) : p_(p) {}
    uint64_t getVirtualAddress() const override { return reinterpret_cast<uint64_t>(p_); }
    void release() override { delete this; }
private:
    void *p_;
};

class FakeDevMem : public IODeviceMemory {
public:
    FakeDevMem(uint64_t pa, size_t sz) : pa_(pa), sz_(sz) {}
    IOMemoryMap *map(IOOptionBits) override { return new FakeMap(findOrAllocRegion(pa_, sz_)); }
    void release() override { delete this; }
private:
    uint64_t pa_;
    size_t   sz_;
};

IODeviceMemory *IODeviceMemory::withRange(uint64_t address, size_t length) { return new FakeDevMem(address, length); }

class FakeBufDesc : public IOBufferMemoryDescriptor {
public:
    FakeBufDesc(size_t bytes, uint64_t pa) : bytes_(bytes), pa_(pa) {
        int rc = posix_memalign(&buf_, 16384U, bytes_);
        assert(rc == 0 && buf_ != nullptr);
        memset(buf_, 0, bytes_);
    }
    ~FakeBufDesc() override { free(buf_); }
    IOReturn prepare() override { return kIOReturnSuccess; }
    void complete() override {}
    addr64_t getPhysicalSegment(IOByteCount, IOByteCount *length, IOOptionBits) override {
        if (length) *length = bytes_;
        return pa_;
    }
    IOMemoryMap *createMappingInTask(task_t, uint64_t, IOOptionBits) override { return new FakeMap(buf_); }
    void release() override { delete this; }
private:
    size_t bytes_;
    uint64_t pa_;
    void *buf_ = nullptr;
};

IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
    task_t, IOOptionBits, size_t capacity, uint64_t)
{
    static uint64_t nextPa = 0x0000000240000000ULL;
    const uint64_t pa = nextPa;
    nextPa += 0x02000000ULL;
    return new FakeBufDesc(capacity, pa);
}

void IODelay(uint32_t) {}
void IOSleep(uint32_t) {}
void *IOMallocData(size_t sz) { return calloc(1U, sz); }
void IOFreeData(void *p, size_t) { free(p); }
IOLock *IOLockAlloc(void) { return new IOLock(); }
void IOLockFree(IOLock *lk) { delete lk; }
void IOLockLock(IOLock *lk) { lk->mtx.lock(); }
void IOLockUnlock(IOLock *lk) { lk->mtx.unlock(); }

struct HostThreadSlot {
    bool isTimeoutWait = false;
    bool woken = false;
    event_t waitEv = nullptr;
    std::thread th;
};
static std::mutex gWaitMtx;
static std::condition_variable gWaitCv;
static HostThreadSlot gMainSlot;
static HostThreadSlot gWorkerSlots[16];
static int gWorkerCount = 0;
static thread_local HostThreadSlot *tlCurSlot = &gMainSlot;

thread_t current_thread(void) { return reinterpret_cast<thread_t>(tlCurSlot); }
void thread_set_thread_name(thread_t, const char *) {}
kern_return_t kernel_thread_start(thread_continue_t cont, void *param, thread_t *new_th)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    HostThreadSlot *slot = &gWorkerSlots[gWorkerCount++];
    slot->th = std::thread([slot, cont, param]() { tlCurSlot = slot; cont(param, 0); });
    if (new_th) *new_th = reinterpret_cast<thread_t>(slot);
    return KERN_SUCCESS;
}
kern_return_t thread_terminate(thread_t) { return KERN_SUCCESS; }
void thread_deallocate(thread_t) {}
void thread_wakeup(event_t ev)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    if (gMainSlot.waitEv == ev && ev) gMainSlot.woken = true;
    for (int i = 0; i < gWorkerCount; i++) {
        if (gWorkerSlots[i].waitEv == ev && ev) gWorkerSlots[i].woken = true;
    }
    gWaitCv.notify_all();
}
wait_result_t assert_wait(event_t ev, wait_interrupt_t)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    tlCurSlot->waitEv = ev; tlCurSlot->woken = false; tlCurSlot->isTimeoutWait = false;
    return 0;
}
wait_result_t assert_wait_timeout(event_t ev, wait_interrupt_t, uint32_t, uint32_t)
{
    std::lock_guard<std::mutex> lk(gWaitMtx);
    tlCurSlot->waitEv = ev; tlCurSlot->woken = false; tlCurSlot->isTimeoutWait = true;
    return 0;
}
kern_return_t thread_wakeup_thread(event_t ev, thread_t th)
{
    auto *slot = reinterpret_cast<HostThreadSlot *>(th);
    std::lock_guard<std::mutex> lk(gWaitMtx);
    if (slot && slot->waitEv == ev) { slot->woken = true; gWaitCv.notify_all(); }
    return KERN_SUCCESS;
}
wait_result_t thread_block(thread_continue_t)
{
    std::unique_lock<std::mutex> lk(gWaitMtx);
    if (tlCurSlot->isTimeoutWait) {
        tlCurSlot->waitEv = nullptr; tlCurSlot->woken = false; tlCurSlot->isTimeoutWait = false;
        return 0;
    }
    gWaitCv.wait(lk, []() { return tlCurSlot->woken; });
    tlCurSlot->waitEv = nullptr; tlCurSlot->woken = false;
    return 0;
}

extern "C" bool sm8550_apps_smmu_lock(void) { return true; }
extern "C" void sm8550_apps_smmu_unlock(void) {}
extern "C" int armcpu_spi_attach(uint32_t intid, bool, void (*handler)(void *), void *ctx,
                                 uint32_t *out_intid, uint64_t *out_flags)
{
    gIrqHandlers[intid] = handler;
    gIrqCtx[intid] = ctx;
    if (out_intid) *out_intid = intid;
    if (out_flags) *out_flags = 0U;
    return 0;
}

/* Mock-probed bridge onto real QcomCameraDarwin (simulating all 4 Xiaomi 13 sensors present!) */
static uint64_t gClockNs = 1000000000ULL;
static int mockChProbed(void *, uint32_t ch, uint32_t *out_id)
{
    switch (ch) {
    case FUXI_H16_CH_REAR_WIDE:      if (out_id) *out_id = 0x0800U; return 1;
    case FUXI_H16_CH_REAR_TELE:      if (out_id) *out_id = 0x30B1U; return 1;
    case FUXI_H16_CH_FRONT:          if (out_id) *out_id = 0x563243U; return 1;
    case FUXI_H16_CH_REAR_ULTRAWIDE: if (out_id) *out_id = 0x560D42U; return 1;
    default:                         if (out_id) *out_id = 0U; return 0;
    }
}
static int mockTeleHwProbed(void *) { return 1; }
static int mockGetEeprom(void *, QcomCamSensorId s, QcomCamEepromCal *o) { return qcom_camera_get_eeprom(s, o); }
static int mockGetLsc(void *, QcomCamSensorId s, QcomCamLscTable *o)     { return qcom_camera_get_lsc(s, o); }
static int mockStart(void *, uint32_t st, QcomCamModeId m)               { return qcom_camera_start_stream(st, m); }
static void mockStop(void *, uint32_t st)                                { qcom_camera_stop_stream(st); }
static int mockSetMode(void *, uint32_t st, QcomCamModeId m)             { return qcom_camera_set_mode(st, m); }
static int mockSetAfAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_focus_auto(st, en); }
static int mockSetAfDac(void *, uint32_t st, uint16_t d)                 { return qcom_camera_set_focus_dac(st, d); }
static int mockSetAfRoi(void *, uint32_t st, const QcomCamAfRoi *r)      { return qcom_camera_set_af_roi(st, r); }
static int mockSetFaceRoi(void *, uint32_t st, const QcomCamAfRoi *r, int p) { return qcom_camera_update_face_roi(st, r, p); }
static int mockTrigAf(void *, uint32_t st)                               { return qcom_camera_trigger_af(st); }
static int mockSetAeAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_ae_auto(st, en); }
static int mockSetAeLock(void *, uint32_t st, int lk)                    { return qcom_camera_set_ae_lock(st, lk); }
static int mockSetAeBias(void *, uint32_t st, int32_t b)                 { return qcom_camera_set_ae_bias(st, b); }
static int mockSetAeRoi(void *, uint32_t st, const QcomCamAeRoi *r)      { return qcom_camera_set_ae_roi(st, r); }
static int mockSetAeMeter(void *, uint32_t st, QcomCamAeMeterMode m)     { return qcom_camera_set_ae_metering(st, m); }
static int mockSetAeMaxG(void *, uint32_t st, uint32_t c)                { return qcom_camera_set_ae_max_gain(st, c); }
static int mockSetManAe(void *, uint32_t st, uint64_t ns, uint32_t g)    { return qcom_camera_set_manual_ae(st, ns, g); }
static int mockSetAwbLock(void *, uint32_t st, int lk)                   { return qcom_camera_set_awb_lock(st, lk); }
static int mockSetWbAuto(void *, uint32_t st, int en)                    { return qcom_camera_set_wb_auto(st, en); }
static int mockSetManAwb(void *, uint32_t st, uint32_t r, uint32_t g, uint32_t b) { return qcom_camera_set_manual_awb(st, r, g, b); }
static QcomCamOisMode gLastOisMode[4]{};
static int mockSetOisMode(void *, uint32_t st, QcomCamOisMode m) {
    if (st < 4U) gLastOisMode[st] = m;
    return qcom_camera_set_ois_mode(st, m);
}
static int mockSetOisRole(void *, uint32_t st, int m)                    { return qcom_camera_set_ois_gyro_role(st, m); }
static int mockReadHall(void *, uint32_t, uint64_t t, QcomCamOisHallBatch *o) {
    memset(o, 0, sizeof(*o));
    o->count = 2U;
    o->samples[0] = { 120, -80, t };
    o->samples[1] = { 140, -60, t + FUXI_OIS_SAMPLE_PERIOD_NS };
    return 0;
}
static int mockSetIspQ(void *, uint32_t st, QcomCamIspQuality q)         { return qcom_camera_set_isp_quality(st, q); }
static int mockFlashAvail(void *)                                        { return qcom_camera_flash_available(); }
static int mockSetFlash(void *, uint32_t st, uint32_t m)                 { return qcom_camera_set_flash_mode(st, static_cast<QcomCamFlashMode>(m)); }
static int mockSetTorch(void *, uint32_t lvl, uint32_t warm)             { return qcom_camera_set_torch_cct(lvl, warm); }
static void mockNotifyStrobe(void *, int en)                             { gStrobeProp = en; }
static int mockGet3a(void *, uint32_t st, QcomCamera3ATelemetry *o)      { return qcom_camera_get_3a_telemetry(st, o); }
static int mockGetFocus(void *, uint32_t st, QcomCamAfState *o)          { return qcom_camera_get_focus_state(st, o); }
static int mockGetPdaf(void *, uint32_t st, uint8_t *act) {
    QcomCamPdafTelemetry pt{};
    if (qcom_camera_get_pdaf_telemetry(st, &pt) == 0) { *act = pt.pd_active ? 1U : 0U; return 0; }
    *act = 0U; return -1;
}
static uint64_t mockNow(void *) { gClockNs += 1000000ULL; return gClockNs; }

static int32_t sendCmd(FuxiH16Controller *ctrl, uint32_t cls, uint32_t epoch,
                       uint16_t op, uint32_t ch, uint8_t *buf, uint32_t sz)
{
    putLe32(buf + 0U, 0U);
    putLe16(buf + 4U, op);
    putLe16(buf + 6U, 0U);
    if (sz >= 12U) putLe32(buf + 8U, ch);
    uint16_t st = 0U;
    return fuxi_h16_ctrl_send_command(ctrl, cls, epoch, buf, sz, &st);
}

int main()
{
    initHwMocks();
    assert(qcom_camera_probe() == 0);

    FuxiH16Ops ops{};
    ops.channel_probed     = mockChProbed;
    ops.tele_hw_probed     = mockTeleHwProbed;
    ops.get_eeprom         = mockGetEeprom;
    ops.get_lsc            = mockGetLsc;
    ops.start_stream       = mockStart;
    ops.stop_stream        = mockStop;
    ops.set_mode           = mockSetMode;
    ops.set_focus_auto     = mockSetAfAuto;
    ops.set_focus_dac      = mockSetAfDac;
    ops.set_af_roi         = mockSetAfRoi;
    ops.update_face_roi    = mockSetFaceRoi;
    ops.trigger_af         = mockTrigAf;
    ops.set_ae_auto        = mockSetAeAuto;
    ops.set_ae_lock        = mockSetAeLock;
    ops.set_ae_bias        = mockSetAeBias;
    ops.set_ae_roi         = mockSetAeRoi;
    ops.set_ae_metering    = mockSetAeMeter;
    ops.set_ae_max_gain    = mockSetAeMaxG;
    ops.set_manual_ae      = mockSetManAe;
    ops.set_awb_lock       = mockSetAwbLock;
    ops.set_wb_auto        = mockSetWbAuto;
    ops.set_manual_awb     = mockSetManAwb;
    ops.set_ois_mode       = mockSetOisMode;
    ops.set_ois_gyro_role  = mockSetOisRole;
    ops.read_ois_hall      = mockReadHall;
    ops.set_isp_quality    = mockSetIspQ;
    ops.flash_available    = mockFlashAvail;
    ops.set_flash_mode     = mockSetFlash;
    ops.set_torch_cct      = mockSetTorch;
    ops.notify_strobe_prop = mockNotifyStrobe;
    ops.get_3a_telemetry   = mockGet3a;
    ops.get_focus_state    = mockGetFocus;
    ops.get_pdaf_telemetry = mockGetPdaf;
    ops.now_abs_ns         = mockNow;
    ops.now_cont_ns        = mockNow;

    auto *ctrl = static_cast<FuxiH16Controller *>(calloc(1U, sizeof(FuxiH16Controller)));
    assert(ctrl != nullptr);
    fuxi_h16_ctrl_init(ctrl, FUXI_H16_PLATFORM_V57, -1, &ops);
    assert(ctrl->platform_id == 0x63U && ctrl->isp_version == 0x12U && ctrl->isp_revision == 0x18AU);
    assert(ctrl->tele_enabled == 0U); /* V57AP default h16-tele=0! */

    /* 1. SEL 10 power gate: MUST return kIOReturnNoPower (0xe00002e3) before PowerOn! */
    uint8_t cmd[2048]{};
    assert(sendCmd(ctrl, 3U, 0U, FUXI_CISP_CMD_PEARL_AUTH_061D, 3U, cmd, 104U) == FUXI_H16_RC_NO_POWER);
    assert(fuxi_h16_ctrl_destroy_multicam(ctrl) == FUXI_H16_RC_NO_POWER);

    uint32_t epoch = 0U;
    assert(fuxi_h16_ctrl_power_on(ctrl, &epoch) == FUXI_H16_RC_SUCCESS);
    assert(epoch == 1U);

    /* cls=2 (cameracaptured) stale epoch gate -> kIOReturnNoPower */
    assert(sendCmd(ctrl, 2U, 0U, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_NO_POWER);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(getLe32(cmd + 12U) == 6U);

    /* 2. Authentic V57AP discovery: 0x010d (16/13/18 cfgs + SensorDimensions + optics), 0x0106 (47 cfgs),
     *    0x0814, 0x0d02, 0x200b, 0x7005 (0x70 B), 0x7002 (0x1118 B), 0x0107 (47-cfg routing), 0x061d, 0x0632 */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 0U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(getLe16(cmd + 0x20U) == 0x0904U);
    assert(getLe32(cmd + 0x60U) == 16U);
    assert(getLe16(cmd + 0x132U) == 4224U && getLe16(cmd + 0x134U) == 3024U);
    assert(getLe32(cmd + 0x168U) == FUXI_H16_F32_1_8 && getLe32(cmd + 0x16CU) == FUXI_H16_F32_1_0 &&
           getLe32(cmd + 0x170U) == FUXI_H16_F32_6_765 && getLe32(cmd + 0x174U) == 0U);

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 1U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(getLe32(cmd + 0x60U) == 0U); /* ch1 absent on plat=0x63 */

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 2U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(getLe16(cmd + 0x20U) == 0x0914U);
    assert(getLe32(cmd + 0x60U) == 13U);
    assert(getLe16(cmd + 0x132U) == 4896U && getLe16(cmd + 0x134U) == 4896U);
    assert(getLe32(cmd + 0x168U) == FUXI_H16_F32_2_0 && getLe32(cmd + 0x16CU) == FUXI_H16_F32_1_0 &&
           getLe32(cmd + 0x170U) == FUXI_H16_F32_2_69 && getLe32(cmd + 0x174U) == 0U);

    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_INFO_GET, 4U, cmd, 400U) == FUXI_H16_RC_SUCCESS);
    assert(getLe16(cmd + 0x20U) == 0x0972U);
    assert(getLe32(cmd + 0x60U) == 18U);
    assert(getLe16(cmd + 0x132U) == 4224U && getLe16(cmd + 0x134U) == 3024U);
    assert(getLe32(cmd + 0x168U) == FUXI_H16_F32_2_2 && getLe32(cmd + 0x16CU) == FUXI_H16_F32_1_0 &&
           getLe32(cmd + 0x170U) == FUXI_H16_F32_2_22 && getLe32(cmd + 0x174U) == 0U);

    /* Query all 47 virtual V57 SensorConfigs (0x0106) and route every config via 0x0107 (SET_SENSOR_CONFIG) */
    const uint32_t v57Chs[3]     = { FUXI_H16_CH_REAR_WIDE, FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_CH_FRONT };
    const uint32_t v57Counts[3]  = { 16U, 18U, 13U };
    const uint32_t v57Streams[3] = { 0U, 2U, 1U };
    uint32_t totalV57Cfgs = 0U;
    for (size_t ci = 0U; ci < 3U; ++ci) {
        const uint32_t ch   = v57Chs[ci];
        const uint32_t ncfg = v57Counts[ci];
        const uint32_t st   = v57Streams[ci];
        for (uint32_t cfg = 0U; cfg < ncfg; ++cfg) {
            memset(cmd, 0xAA, 288U);
            putLe32(cmd + 12U, cfg);
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET, ch, cmd, 288U) == FUXI_H16_RC_SUCCESS);
            assert(getLe32(cmd + 0x10U + 0x10U) == (1U << 8));              /* VideoMinFrameRate Q24.8 */
            assert(getLe32(cmd + 0x10U + 0x48U) == FUXI_H16_RAW_BIT_DEPTH_10);
            assert(getLe32(cmd + 0x10U + 0x6CU) == FUXI_H16_ISO_BASE_DEFAULT);
            const uint8_t expQuadra = ((ch == FUXI_H16_CH_REAR_WIDE || ch == FUXI_H16_CH_REAR_ULTRAWIDE) && cfg == 2U) ? 2U : 0U;
            assert(cmd[0x10U + 0xA4U] == expQuadra);

            QcomCamModeId expMode = QCOM_CAM_MODE_COUNT;
            assert(fuxi_h16_config_to_mode(ch, cfg, &expMode) == 1);
            putLe32(cmd + 12U, cfg);
            assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
            assert(ctrl->ch[ch].selected_cfg == cfg);
            assert(ctrl->ch[ch].base_mode == expMode && ctrl->ch[ch].active_mode == expMode);
            assert(qcom_camera_get_mode(st) == expMode);
            totalV57Cfgs++;
        }
        /* Out-of-range cfgIdx MUST return UNSUPPORTED */
        putLe32(cmd + 12U, ncfg);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SENSOR_CONFIG_GET, ch, cmd, 288U) == FUXI_H16_RC_UNSUPPORTED);
    }
    assert(totalV57Cfgs == 47U);
    /* Restore 30fps default preview modes on ch0/ch4/ch2 before multi-cam & zoom tests */
    putLe32(cmd + 12U, 11U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_REAR_WIDE, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[FUXI_H16_CH_REAR_WIDE].base_mode == QCOM_CAM_MODE_VIDEO_16_9_30);
    putLe32(cmd + 12U, 15U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_REAR_ULTRAWIDE, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    putLe32(cmd + 12U, 11U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SET_CONFIG, FUXI_H16_CH_FRONT, cmd, 16U) == FUXI_H16_RC_SUCCESS);

    /* Boot/stream-create CISP opcodes: 0x0814, 0x0d02, 0x200b */
    for (uint32_t ch : v57Chs) {
        memset(cmd, 0x00, 32U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_SCALE_0814, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
        assert(getLe16(cmd + 0x0CU) == 0x0400U);

        memset(cmd, 0x00, 32U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_BUFFER_LIMIT_0D02, ch, cmd, 28U) == FUXI_H16_RC_SUCCESS);
        assert(getLe32(cmd + 0x10U) == 10U);

        memset(cmd, 0xFF, 16U);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AMBIENT_VIEWING_LEVEL_GET, ch, cmd, 16U) == FUXI_H16_RC_SUCCESS);
        assert(getLe32(cmd + 0x0CU) == 0U);
    }

    /* CISP 0x7005 (GetCameraViewMatrix, 0x70 = 112 B, row-major 3x4 f64 identity) */
    for (uint32_t targetCh : v57Chs) {
        memset(cmd, 0xAA, 0x70U);
        putLe32(cmd + 0x0CU, targetCh);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CAMERA_VIEW_MATRIX_GET, 0xFFFFFFFFU, cmd, 0x70U) == FUXI_H16_RC_SUCCESS);
        assert(getLe32(cmd + 0x08U) == 0xFFFFFFFFU && getLe32(cmd + 0x0CU) == targetCh);
        for (uint32_t idx = 0U; idx < 12U; ++idx) {
            const uint64_t val = getLe64(cmd + 0x10U + idx * 8U);
            const uint64_t exp = (idx == 0U || idx == 5U || idx == 10U) ? FUXI_H16_F64_ONE : 0ULL;
            assert(val == exp);
        }
    }
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CAMERA_VIEW_MATRIX_GET, 0xFFFFFFFFU, cmd, 0x6FU) == FUXI_H16_RC_BAD_ARGUMENT);

    /* CISP 0x7002 (GetGeometricDistortionCalibration, FULL 0x1118 = 4,376 B payload!) */
    auto *gdcBuf = static_cast<uint8_t *>(malloc(0x1118U));
    assert(gdcBuf != nullptr);
    const uint32_t gdcReqW0[3] = { 0xBEEF0000U | FUXI_H16_CH_REAR_WIDE, FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_CH_FRONT };
    for (size_t gi = 0U; gi < 3U; ++gi) {
        memset(gdcBuf, 0xCC, 0x1118U);
        putLe32(gdcBuf + 0x0CU, (gi == 1U) ? 1U : 0U); /* fov_mode */
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_CALIBRATION_GET, gdcReqW0[gi], gdcBuf, 0x1118U) == FUXI_H16_RC_SUCCESS);
        const bool isFront = (gi == 2U);
        assert(getLe32(gdcBuf + 0x10U) == FUXI_H16_GDC_VERSION_TAG);
        assert(getLe64(gdcBuf + 0x1CU) == (isFront ? FUXI_H16_GDC_VALID_RAD_FRONT_F64 : FUXI_H16_GDC_VALID_RAD_REAR_F64));
        for (size_t off = 0x44U; off < 0x144U; ++off) {
            assert(gdcBuf[off] == 0U); /* Zero radial distortion polynomials */
        }
        assert(getLe32(gdcBuf + 0x890U) == (isFront ? FUXI_H16_GDC_CXY_FRONT_F32 : FUXI_H16_GDC_CX_REAR_F32));
        assert(getLe32(gdcBuf + 0x894U) == (isFront ? FUXI_H16_GDC_CXY_FRONT_F32 : FUXI_H16_GDC_CY_REAR_F32));
        for (uint32_t idx = 0U; idx < 12U; ++idx) {
            const uint64_t val = getLe64(gdcBuf + 0x8B8U + idx * 8U);
            const uint64_t exp = (idx == 0U || idx == 5U || idx == 10U) ? FUXI_H16_F64_ONE : 0ULL;
            assert(val == exp);
        }
        for (size_t off = 0x918U; off < 0x1118U; ++off) {
            assert(gdcBuf[off] == 0U); /* Full 4,376 B tail cleanly zeroed */
        }
    }
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_GDC_CALIBRATION_GET, 0U, gdcBuf, 0x917U) == FUXI_H16_RC_BAD_ARGUMENT);
    free(gdcBuf);

    memset(cmd, 0, sizeof(cmd));
    assert(sendCmd(ctrl, 3U, epoch, FUXI_CISP_CMD_PEARL_AUTH_061D, 3U, cmd, 104U) == FUXI_H16_RC_SUCCESS);
    assert(getLe16(cmd + 0x4EU) == 1U);

    memset(cmd, 0, sizeof(cmd));
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ISP_VERSION_REV_GET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(getLe16(cmd + 0x0CU) == 0x12U && getLe16(cmd + 0x0EU) == 0x18AU);

    /* 0x0121: all 6 bus error counters (0..4, 6) return 0 */
    const uint16_t errIds[6] = { 0U, 1U, 2U, 3U, 4U, 6U };
    for (uint16_t pid : errIds) {
        memset(cmd, 0xFF, 20U);
        putLe16(cmd + 0x0CU, pid);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_READ, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
        assert(getLe32(cmd + 0x10U) == 0U);
    }
    /* 0x0122: store known property writes */
    putLe32(cmd + 0x0CU, 0x053FU);
    putLe32(cmd + 0x10U, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].wait_for_ae_still == 1U);
    putLe32(cmd + 0x0CU, 0x090AU);
    putLe32(cmd + 0x10U, 509U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_PROPERTY_WRITE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].motion_rate_hz == 509U);

    /* 3. Multi-cam session (SEL 68/69) & true concurrent streaming (Wide+Ultra+Front, ZERO eviction!) */
    FuxiH16MultiCamSessionIn mc{};
    mc.num_groups = 2U;
    mc.groups[0].ch_mask = (1U << FUXI_H16_CH_REAR_WIDE) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
    mc.groups[1].ch_mask = (1U << FUXI_H16_CH_FRONT);
    assert(fuxi_h16_ctrl_create_multicam(ctrl, &mc) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->multicam_active == 1U && ctrl->multicam_union_mask == 0x15U);

    /* Multi-bit SEL 54: simultaneously start Wide (ch0->st0) + Ultra (ch4->st2) + Front (ch2->st1)! */
    assert(fuxi_h16_ctrl_start_camera(ctrl, 0x15U) == FUXI_H16_RC_SUCCESS);
    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.ultra_streaming == 1U && info.front_streaming == 1U);
    /* SEL 69 / 0x3401 MUST reject destroy while streaming! */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY, 0U, cmd, 8U) == FUXI_H16_RC_NO_RESOURCES);

    /* Stop Ultra + Front, keep Wide streaming for zoom + 3A/OIS/Flash/Still tests */
    assert(fuxi_h16_ctrl_stop_camera(ctrl, 0x14U) == FUXI_H16_RC_SUCCESS);
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.ultra_streaming == 0U && info.front_streaming == 0U);

    /* 4. Seamless Xiaomi 13 1x Wide -> 2x ISZ -> 2.8x Tele pre-warm -> 3.2x S5K3K1 Tele -> 1x Wide! */
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 0U);
    /* 2.0x -> IMX800 official 2x ISZ mode (QCOM_CAM_MODE_STILL_2X_ISZ) */
    putLe16(cmd + 0x0CU, 512U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 0U);
    assert(ctrl->ch[0].isz_2x_active == 1U);
    assert(qcom_camera_get_mode(0U) == QCOM_CAM_MODE_STILL_2X_ISZ);

    /* 2.8x -> pre-warm physical S5K3K1 Tele (stream 3) concurrently with Wide (stream 0)! */
    putLe16(cmd + 0x0CU, 716U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 0U && ctrl->ch[0].tele_prewarmed == 1U);
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.tele_streaming == 1U);

    /* 3.2x -> seamlessly switch ch0 backing stream to physical S5K3K1 Tele (stream 3) & stop Wide! */
    putLe16(cmd + 0x0CU, 819U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 3U && ctrl->ch[0].tele_zoom_active == 1U);
    qcom_camera_get_info(&info);
    assert(info.tele_streaming == 1U && info.rear_streaming == 0U);

    /* Verify ch0 AF manual focus while zoomed >=3.0x routes directly to Tele (stream 3)! */
    memset(cmd, 0, 20U);
    cmd[0x0CU] = 0x55U;
    putLe32(cmd + 0x10U, 500U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MANUAL_FOCUS_NOW, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_focus_dac(3U) == 500U);

    /* Return to 1.0x -> seamlessly hand back to Wide (stream 0) and stop Tele (stream 3)! */
    putLe16(cmd + 0x0CU, 256U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_ZOOM_FACTOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(fuxi_h16_ctrl_active_stream(ctrl, 0U) == 0U && ctrl->ch[0].tele_zoom_active == 0U);
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.tele_streaming == 0U);

    /* 5. Exercise ALL Dedicated AF / AE / AWB / OIS / Flash / Torch / FPS / Crop / Output / Still Opcodes! */
    /* AF: 0x8409, 0x0702, 0x8408, 0x840f, 0x841b (Tap ROI), 0x841c (Face ROI) */
    putLe16(cmd + 0x0CU, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_MODE_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->ch[0].af_mode == 1U);

    memset(cmd, 0, 20U);
    putLe32(cmd + 0x10U, 410U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MANUAL_FOCUS_NOW, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_focus_dac(0U) == 410U);

    memset(cmd, 0, 164U);
    putLe16(cmd + 0x0CU, 1U);
    putLe16(cmd + 0x10U, 1000U); putLe16(cmd + 0x12U, 800U);
    putLe16(cmd + 0x14U, 600U);  putLe16(cmd + 0x16U, 600U);
    putLe16(cmd + 0x18U, 1000U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_WINDOW_PARAMS, 0U, cmd, 164U) == FUXI_H16_RC_SUCCESS);
    QcomCamAfState afSt{};
    assert(qcom_camera_get_focus_state(0U, &afSt) == 0 && afSt.roi.source == QCOM_CAM_AF_ROI_TOUCH);

    putLe32(cmd + 0x0CU, 0xCAFEU);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_NOW, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    cmd[0x0CU] = 1U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_CONTINUOUS_OR_LOCK, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);

    memset(cmd, 0, 952U);
    putLe16(cmd + 0x0CU, 1U);
    putLe16(cmd + 0x10U, 1200U); putLe16(cmd + 0x12U, 600U);
    putLe16(cmd + 0x14U, 500U);  putLe16(cmd + 0x16U, 500U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AF_GROUP_WINDOW_PARAMS, 0U, cmd, 952U) == FUXI_H16_RC_SUCCESS);

    /* AE: 0x0204 (bias), 0x8200 (ROI), 0x8206 (metering), 0x020c (maxGain), 0x023c (manual), 0x0226/0x0227, 0x0200/0x0201 */
    memset(cmd, 0, 44U);
    const int16_t evBias = 256;
    memcpy(cmd + 0x0CU, &evBias, 2U);
    putLe32(cmd + 0x10U, 0x1111U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_EXPOSURE_BIAS, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);

    memset(cmd, 0, 24U);
    putLe16(cmd + 0x10U, 1000U); putLe16(cmd + 0x12U, 600U);
    putLe16(cmd + 0x14U, 800U);  putLe16(cmd + 0x16U, 600U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_WINDOW_PARAMS, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);

    cmd[0x0CU] = 4U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_METERING_MODE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    putLe32(cmd + 0x0CU, 4096U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_MAX_GAIN, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    putLe16(cmd + 0x0CU, 100U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_LIMIT_RANGE_LO, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_LIMIT_RANGE_HI, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);

    memset(cmd, 0, 44U);
    putLe32(cmd + 0x0CU, 1U);     /* shutterNum = 1 */
    putLe16(cmd + 0x10U, 512U);   /* agc_q8 = 2.0x */
    putLe32(cmd + 0x18U, 100U);   /* shutterDen = 100 -> 10 ms */
    putLe32(cmd + 0x1CU, 0x2222U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_MANUAL_NOW, 0U, cmd, 44U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_LOCK_NOW, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    QcomCamera3ATelemetry t3a{};
    assert(qcom_camera_get_3a_telemetry(0U, &t3a) == 0);
    assert(t3a.ae_manual == 1U && t3a.ae_locked == 1U && t3a.ae_bias_q8 == 256);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_UNLOCK_NOW, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AE_ENABLE, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);

    /* AWB: 0x0311, 0x0312, 0x030f/0x0310, 0x0a2b/0x0a2c/0x0a32, 0x0158/0x0159 */
    memset(cmd, 0, 28U);
    putLe16(cmd + 0x0CU, 1U); putLe16(cmd + 0x0EU, 6000U);
    putLe16(cmd + 0x10U, 4096U); putLe16(cmd + 0x12U, 4096U); putLe16(cmd + 0x14U, 5200U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AWB_1ST_GAIN_MANUAL, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    putLe32(cmd + 0x0CU, 6400U); putLe32(cmd + 0x10U, 4096U);
    putLe32(cmd + 0x14U, 5600U); putLe32(cmd + 0x18U, 0x3333U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AWB_MANUAL_GAIN, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AWB_LOCK_NOW, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_LOCK_A2B, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    putLe32(cmd + 0x0CU, 1U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_LSC_LOCK_A32, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_3a_telemetry(0U, &t3a) == 0);
    assert(t3a.awb_locked == 1U && t3a.wb_gains_q12[0] == 6400U && t3a.wb_gains_q12[2] == 5600U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_AWB_UNLOCK_NOW, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_COLOR_UNLOCK_A2C, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);

    /* OIS / Sphere (0x0743): verify ALL 9 enum values -> OFF/STILL/CENTER/MOVIE + 0x074a + 0x0740 */
    const uint32_t spModes[9] = { 0U, 4U, 1U, 9U, 2U, 3U, 7U, 5U, 10U };
    const QcomCamOisMode expOis[9] = {
        QCOM_CAM_OIS_MODE_OFF, QCOM_CAM_OIS_MODE_OFF,
        QCOM_CAM_OIS_MODE_STILL, QCOM_CAM_OIS_MODE_STILL,
        QCOM_CAM_OIS_MODE_CENTER, QCOM_CAM_OIS_MODE_CENTER, QCOM_CAM_OIS_MODE_CENTER,
        QCOM_CAM_OIS_MODE_MOVIE, QCOM_CAM_OIS_MODE_MOVIE,
    };
    for (size_t i = 0U; i < 9U; ++i) {
        putLe32(cmd + 0x0CU, spModes[i]);
        assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SPHERE_MODE_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
        assert(gLastOisMode[0] == expOis[i]);
    }
    assert(ctrl->ch[0].capture_path == static_cast<uint8_t>(FUXI_H16_PATH_VIDEO));
    putLe32(cmd + 0x0CU, 0U); putLe32(cmd + 0x10U, 0U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_OIS_POSITION_SET, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_CENTER);

    /* Torch & Flash: 0x0606, 0x0603, 0x0612, 0x0602, 0x0629/0x062a, 0x0234, 0x024a */
    putLe16(cmd + 0x0CU, 70U); /* 70% warm -> 700 permille */
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_COLOR_SET, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    putLe32(cmd + 0x0CU, 600U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_LEVEL, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(gTorchLvl == 600U && gTorchWarm == 700U && gStrobeProp == 1);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_TORCH_OFF, 0U, cmd, 12U) == FUXI_H16_RC_SUCCESS);
    assert(gTorchLvl == 0U && gStrobeProp == 0);

    cmd[0x0CU] = 1U; cmd[0x0DU] = 2U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STROBE_STATE_SET, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    cmd[0x0CU] = 0U; cmd[0x0DU] = 0U;
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STROBE_STATE_GET, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    assert(cmd[0x0CU] == 1U && cmd[0x0DU] == 2U);

    putLe16(cmd + 0x0CU, 1U); putLe32(cmd + 0x10U, 90U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FLASH_PREFLASH_CONFIG, 0U, cmd, 24U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_FLASH_AE_METERING, 0U, cmd, 100U) == FUXI_H16_RC_SUCCESS);

    /* FPS -> PR #5 27-mode matrix selection (60fps, 120fps, back to 30fps) */
    putLe32(cmd + 0x0CU, 60U << 8);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SET_MAX_FRAMERATE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_mode(0U) == QCOM_CAM_MODE_VIDEO_16_9_60);
    putLe32(cmd + 0x0CU, 120U << 8);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SET_MAX_FRAMERATE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_mode(0U) == QCOM_CAM_MODE_VIDEO_1080P_120);
    putLe32(cmd + 0x0CU, 30U << 8);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SET_MAX_FRAMERATE, 0U, cmd, 16U) == FUXI_H16_RC_SUCCESS);
    assert(qcom_camera_get_mode(0U) == QCOM_CAM_MODE_VIDEO_16_9_30);

    /* Crop, OutputConfig, Still pools, 0x0140, 0x0a3f, 0x3003 (Still + Flash -> STILL_META!) */
    putLe32(cmd + 0x0CU, 100U); putLe32(cmd + 0x10U, 100U);
    putLe32(cmd + 0x14U, 4000U); putLe32(cmd + 0x18U, 2200U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_CH_CROP_SET, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);

    memset(cmd, 0, 56U);
    putLe32(cmd + 0x0CU, 4096U); putLe32(cmd + 0x10U, 3072U);
    putLe32(cmd + 0x28U, 4096U); putLe32(cmd + 0x2CU, 3072U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_OUTPUT_CONFIG_SET, 0U, cmd, 56U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_POOL_ACTIVATE, 0U, cmd, 28U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_META_POOL_ACTIVATE, 0U, cmd, 20U) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_CAPTURE_PARAMS, 0U, cmd, 1948U) == FUXI_H16_RC_SUCCESS);

    memset(cmd, 0, 100U);
    putLe16(cmd + 0x0CU, 1U); putLe16(cmd + 0x0EU, 1U); putLe16(cmd + 0x10U, 0x77U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_FLASH_TRIGGER, 0U, cmd, 100U) == FUXI_H16_RC_SUCCESS);
    assert(gLastOisMode[0] == QCOM_CAM_OIS_MODE_STILL);

    int useFlash = 0;
    uint32_t warmP = 0U;
    assert(fuxi_h16_ctrl_ch_wants_still(ctrl, 0U, FUXI_H16_POOL_TYPE_STILL, &useFlash, &warmP) == 1);
    assert(useFlash == 1 && warmP == 700U);

    /* Fire 1 CSID0 IRQ, run strided still capture with dual-CCT strobe, emit 79-slot STILL_META! */
    const uint32_t intidWide = 32U + SM8550_CAM_SPI_CSID0;
    *regWord(SM8550_CAM_PA_CSID0, CSID780_BUF_DONE_IRQ_STATUS) = CSID780_FULL_BUF_DONE_RDI(0U);
    gIrqHandlers[intidWide](gIrqCtx[intidWide]);

    uint8_t stillNv12[64U * 48U * 3U / 2U]{};
    uint32_t fired = 0U, sMa = 0U, sCct = 0U;
    assert(qcom_camera_capture_still_nv12_strided(0U, stillNv12, 64U, stillNv12 + 64U * 48U, 64U,
                                                  64U, 48U, useFlash, warmP, 20U,
                                                  &fired, &sMa, &sCct) == 0);
    assert(fired == 1U && sMa == 800U && gStrobeCalls == 1U && gStrobeWarm == 700U);
    fuxi_h16_ctrl_record_still_result(ctrl, 0U, fired, sMa, sCct);

    auto *metaBuf = static_cast<uint8_t *>(calloc(1U, 128U * 1024U));
    assert(metaBuf != nullptr);
    const size_t mw = fuxi_h16_ctrl_fill_meta(ctrl, 0U, 99U, 1U, 4096U, 3072U, metaBuf, 128U * 1024U);
    assert(mw > 0x14000U);
    const uint32_t off0  = getLe32(metaBuf + 0x14U + 0U * 4U);
    const uint32_t off1  = getLe32(metaBuf + 0x14U + 1U * 4U);
    const uint32_t off2  = getLe32(metaBuf + 0x14U + 2U * 4U);
    const uint32_t off13 = getLe32(metaBuf + 0x14U + 13U * 4U);
    assert(metaBuf[off0 + 0x2AU] == 1U); /* flashCapture == 1 */
    assert(getLe16(metaBuf + off0 + 0x17EU) == 800U);
    assert(metaBuf[off1 + FUXI_H16_META_OUT_OFF_STILL_FLAG] == 1U); /* bStillCapture == 1 */
    assert(getLe32(metaBuf + off2 + 0x1484U) >= 256U); /* ispDGain at +0x1484 */
    assert(getLe16(metaBuf + off13 + 0x0002U) == 2U); /* 2 live OIS Hall samples! */

    /* Bracket trigger 0x023d (3 frames) */
    memset(cmd, 0, 312U);
    putLe16(cmd + 0x0CU, 3U);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_STILL_BRACKET_TRIGGER, 0U, cmd, 312U) == FUXI_H16_RC_SUCCESS);
    for (uint32_t bi = 0U; bi < 3U; ++bi) {
        (void)fuxi_h16_ctrl_fill_meta(ctrl, 0U, 100U + bi, 1U, 4096U, 3072U, metaBuf, 128U * 1024U);
        const uint32_t o2 = getLe32(metaBuf + 0x14U + 2U * 4U);
        assert(metaBuf[o2 + 0x000CU] == 1U); /* bracketingCapture */
        assert(metaBuf[o2 + 0x000DU] == bi); /* bracketingCaptureCount */
        assert(metaBuf[o2 + 0x000EU] == (bi == 2U ? 1U : 0U)); /* bracketingCaptureLast */
    }
    free(metaBuf);

    /* Stop Wide -> destroy multicam via 0x3401 succeeds! */
    assert(fuxi_h16_ctrl_stop_camera(ctrl, 1U << FUXI_H16_CH_REAR_WIDE) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY, 0U, cmd, 8U) == FUXI_H16_RC_SUCCESS);
    assert(ctrl->multicam_active == 0U);

    /* Verify 64-entry diag ring populated cleanly */
    FuxiH16DiagEntry diagSnap[FUXI_H16_DIAG_RING_SIZE]{};
    const uint32_t dn = fuxi_h16_diag_snapshot(&ctrl->diag, diagSnap, FUXI_H16_DIAG_RING_SIZE);
    assert(dn > 20U && dn <= FUXI_H16_DIAG_RING_SIZE);
    assert(diagSnap[dn - 1U].sel_or_op == FUXI_CISP_CMD_MULTICAM_SESSION_DESTROY);

    /* Power off -> SEL 10 power gate re-engages! */
    assert(fuxi_h16_ctrl_power_off(ctrl) == FUXI_H16_RC_SUCCESS);
    assert(sendCmd(ctrl, 2U, epoch, FUXI_CISP_CMD_SYS_INFO_GET, 0U, cmd, 28U) == FUXI_H16_RC_NO_POWER);

    free(ctrl);
    qcom_camera_idle();
    qcom_camera_shutdown();
    for (int i = 0; i < gWorkerCount; i++) {
        if (gWorkerSlots[i].th.joinable()) gWorkerSlots[i].th.join();
    }
    for (int i = 0; i < gRegionCnt; i++) free(gRegions[i].buf);
    printf("PASS h16_protocol_host\n");
    return 0;
}
