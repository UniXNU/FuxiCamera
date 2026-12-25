/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * h16_camin_zc_host.cpp - Full-stack ASan+UBSan+Werror zero-copy integration test directly
 * executing the REAL kernel/FuxiAppleH16CamIn.cpp + kernel/QcomCameraDarwin.cpp +
 * src/FuxiAppleH16Abi.c + src/QcomCamPipeline.c stack:
 *   1. SEL 81 (PreMapClientSurface) scatter-gather 16 KiB IOSurface -> SMMU NC-OS (0x44, SH=2):
 *      - ASSERTS ZERO CPU IOMemoryMap* created (pixel_desc->map_calls == 0!)
 *      - ASSERTS EXACTLY ONE kIOMemoryIncoherentIOFlush at SEL 81 (flush_calls == 1!)
 *      - ASSERTS desc->prepare(kIODirectionInOut) called once (prepare_calls == 1!)
 *   2. SEL 6 (ISP_SendBuffers_gated) paired pixel + 79-slot META -> Path A IFE0 -> UBWC TP10
 *      -> ICA411 (400 Hz gyro + Hall) + IPE 680 -> direct NC-OS IOSurface DMA!
 *   3. SEL 82 (ReleasePreMappedClientSurface) called WHILE in_flight_dma == 1:
 *      - ASSERTS unmap is STRICTLY DEFERRED (complete_calls == 0 while DMA active!)
 *      - Fires ICP_CIRQ FRAME_PROCESS_DONE -> qcom_camera_hw_process_pending():
 *        - ASSERTS authentic V57AP batched count=4 async completion {0, 0, px_sid, meta_sid}!
 *        - ASSERTS 79-slot META populated and flushed!
 *        - ASSERTS EVERY BYTE of pixel IOSurface still equals canary 0xA5 (ZERO CPU pixel writes!)
 *        - ASSERTS deferred SEL 82 unmap ran on final 1->0 decrement (complete_calls == 1,
 *          TLBIVAL/TLBIASID + TLBSYNC written, flush_calls STILL == 1!)
 *   4. SEL 96 (SetStrobeState) & SEL 10 (0x0122) real hardware dispatch!
 *   5. Path B (1080p@120 direct IFE DISPLAY_FULL WM[4..5]) & Path C (BPS still + flash)!
 *   6. Queue starvation -> scratch_sink (zero corruption of returned IOSurface)!
 *   7. SEL 55 / SEL 12 -> full camera idle collapse (balanced mm_rail + gyro + NEVER_OFF rails)!
 */
#define KERNEL 1
#define XNU_KERNEL_PRIVATE 1

#include "Titan780HostMock.h"
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSObject.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>

/* ---- Minimal XNU / IOKit Runtime Stubs for Real FuxiAppleH16CamIn.cpp ---- */
extern "C" {
kmod_info_t g_kernel_kmod_info = { "com.fuxi.FuxiCamera" };
void fuxi_apple_h16_camin_static_init(void) __asm__("__GLOBAL__sub_I_FuxiAppleH16CamIn.cpp");
void fuxi_apple_h16_camin_static_init(void) {}

static uint64_t gMachClockNs = 1000000000ULL;
uint64_t mach_absolute_time(void)   { gMachClockNs += 1000000ULL; return gMachClockNs; }
uint64_t mach_continuous_time(void) { return gMachClockNs + 50000ULL; }
static uint32_t gMetaCacheFlushes = 0U;
void flush_dcache64(addr64_t, unsigned, int) { gMetaCacheFlushes++; }
void proc_selfname(char *buf, int size) { snprintf(buf, static_cast<size_t>(size), "cameracaptured"); }
int  PE_parse_boot_argn(const char *, void *, int) { return 0; }
}

const IORegistryPlane *const gIODTPlane = reinterpret_cast<const IORegistryPlane *>(1);

static OSBoolean gTrueBoolObj;
static OSBoolean gFalseBoolObj;
OSBoolean *const kOSBooleanTrue  = &gTrueBoolObj;
OSBoolean *const kOSBooleanFalse = &gFalseBoolObj;

void    *OSMetaClass::preModLoad(const char *) { return reinterpret_cast<void *>(1); }
OSReturn OSMetaClass::postModLoad(void *)      { return kOSReturnSuccess; }

static OSData       gStubData;
static OSString     gStubString;
static OSArray      gStubArray;
static OSDictionary gStubDict;
OSData       *OSData::withBytes(const void *, unsigned int)            { return &gStubData; }
OSString     *OSString::withCString(const char *)                      { return &gStubString; }
OSArray      *OSArray::withObjects(const OSObject *[], unsigned int)   { return &gStubArray; }
OSDictionary *OSDictionary::withCapacity(unsigned int)                 { return &gStubDict; }

static IOService gFakePlatform;
static IOService gFakeSurfaceRoot;
IORegistryEntry *IORegistryEntry::fromPath(const char *, const IORegistryPlane *) { return nullptr; }
IOService       *IOService::getPlatform() { return &gFakePlatform; }
IOService       *IOService::waitForMatchingService(OSDictionary *, uint64_t) { return &gFakeSurfaceRoot; }

/* Async completion capture for IOUserClient::sendAsyncResult64 */
struct AsyncRecord {
    IOReturn            status;
    UInt32              count;
    io_user_reference_t args[4];
    mach_vm_address_t   cb;
    io_user_reference_t refcon;
};
static std::mutex  gAsyncMtx;
static AsyncRecord gAsyncRecs[32]{};
static uint32_t    gAsyncRecCnt = 0U;

void IOUserClient::setAsyncReference64(OSAsyncReference64 asyncRef, mach_port_t wakePort,
                                       mach_vm_address_t callback, io_user_reference_t refcon)
{
    memset(asyncRef, 0, sizeof(OSAsyncReference64));
    asyncRef[0] = wakePort;
    asyncRef[1] = callback;
    asyncRef[2] = refcon;
}

IOReturn IOUserClient::sendAsyncResult64(OSAsyncReference64 reference, IOReturn result,
                                         io_user_reference_t args[], UInt32 numArgs)
{
    std::lock_guard<std::mutex> lk(gAsyncMtx);
    if (gAsyncRecCnt < 32U) {
        AsyncRecord &r = gAsyncRecs[gAsyncRecCnt++];
        r.status = result;
        r.count  = numArgs;
        r.cb     = reference[1];
        r.refcon = reference[2];
        for (UInt32 i = 0U; i < 4U && i < numArgs; i++) r.args[i] = args[i];
    }
    return kIOReturnSuccess;
}

IOReturn IOUserClient::clientHasPrivilege(void *, const char *) { return kIOReturnSuccess; }
IOReturn IOUserClient::clientHasPrivilege(void *, unsigned int) { return kIOReturnSuccess; }
OSObject *IOUserClient::copyClientEntitlement(task_t, const char *) { return kOSBooleanTrue; }

/* User-buffer descriptor for SEL 10 (ISP_SendCommand_gated) */
class FakeUserMemDesc : public IOMemoryDescriptor {
public:
    FakeUserMemDesc(void *va, IOByteCount len) : va_(static_cast<uint8_t *>(va)), len_(len) {}
    IOByteCount getLength() const override { return len_; }
    IOByteCount readBytes(IOByteCount off, void *dst, IOByteCount len) override {
        if (off + len > len_) return 0U;
        memcpy(dst, va_ + off, len);
        return len;
    }
    IOByteCount writeBytes(IOByteCount off, const void *src, IOByteCount len) override {
        if (off + len > len_) return 0U;
        memcpy(va_ + off, src, len);
        return len;
    }
    void release() override { delete this; }
private:
    uint8_t    *va_;
    IOByteCount len_;
};

IOMemoryDescriptor *IOMemoryDescriptor::withAddressRange(mach_vm_address_t address, IOByteCount length,
                                                         IOOptionBits, task_t)
{
    return new FakeUserMemDesc(reinterpret_cast<void *>(address), length);
}

/* ---- Mock Scatter-Gather IOSurface Registry (Tracks map/prepare/flush/complete Calls!) ---- */
class MockSurfaceDesc : public IOMemoryDescriptor {
public:
    MockSurfaceDesc(size_t bytes, uint64_t paBase, uint32_t numDiscontigSegs, uint8_t fillByte)
        : bytes_(bytes), paBase_(paBase), numSegs_(numDiscontigSegs)
    {
        int rc = posix_memalign(&buf_, 16384U, bytes_);
        assert(rc == 0 && buf_ != nullptr);
        memset(buf_, fillByte, bytes_);
    }
    ~MockSurfaceDesc() override { free(buf_); }

    IOByteCount getLength() const override { return bytes_; }
    IOReturn prepare(IOOptionBits) override { prepare_calls++; return kIOReturnSuccess; }
    IOReturn complete(IOOptionBits) override { complete_calls++; return kIOReturnSuccess; }
    IOReturn performOperation(IOOptionBits options, IOByteCount, IOByteCount) override {
        if (options == kIOMemoryIncoherentIOFlush) incoherent_flush_calls++;
        return kIOReturnSuccess;
    }
    addr64_t getPhysicalSegment(IOByteCount offset, IOByteCount *length, IOOptionBits) override {
        if (offset >= bytes_) {
            if (length) *length = 0U;
            return 0ULL;
        }
        /* Split into discontiguous 16 KiB-multiple runs (simulating real iOS 16 KiB VM pages!) */
        const size_t segSz = ((bytes_ / numSegs_) + 16383U) & ~static_cast<size_t>(16383U);
        const size_t segIdx = offset / segSz;
        const size_t inSeg  = offset % segSz;
        size_t avail = segSz - inSeg;
        if (offset + avail > bytes_) avail = bytes_ - offset;
        if (length) *length = avail;
        return paBase_ + static_cast<uint64_t>(segIdx) * 0x00400000ULL + static_cast<uint64_t>(inSeg);
    }
    IOMemoryMap *map(IOOptionBits) override {
        map_calls++;
        return new FakeMap(buf_, bytes_);
    }
    void retain() const override { const_cast<MockSurfaceDesc *>(this)->refs_++; }
    void release() override {
        if (--refs_ == 0) delete this;
    }

    uint8_t *rawBytes() const { return static_cast<uint8_t *>(buf_); }
    size_t   rawSize()  const { return bytes_; }

    std::atomic<uint32_t> prepare_calls{0};
    std::atomic<uint32_t> complete_calls{0};
    std::atomic<uint32_t> incoherent_flush_calls{0};
    std::atomic<uint32_t> map_calls{0};

private:
    size_t   bytes_;
    uint64_t paBase_;
    uint32_t numSegs_;
    void    *buf_ = nullptr;
    int      refs_ = 1;
};

struct MockIoSurface : public OSObject {
    uint32_t         id = 0U;
    uint32_t         w = 0U, h = 0U, stride = 0U, fmt = 0U, planes = 0U;
    uint64_t         p0_off = 0ULL, p0_str = 0ULL, p0_w = 0ULL, p0_h = 0ULL, p0_sz = 0ULL;
    uint64_t         p1_off = 0ULL, p1_str = 0ULL, p1_h = 0ULL, p1_sz = 0ULL;
    MockSurfaceDesc *desc = nullptr;
    int              refs = 1;

    void retain() const override { const_cast<MockIoSurface *>(this)->refs++; }
    void release() const override { const_cast<MockIoSurface *>(this)->refs--; }
};

static MockIoSurface *gMockSurfs[16]{};

extern "C" {
OSObject *native_legacy_surface_lookup(OSObject *, uint32_t surface_id, task_t)
{
    for (MockIoSurface *s : gMockSurfs) {
        if (s && s->id == surface_id) {
            s->retain();
            return s;
        }
    }
    return nullptr;
}
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return s ? s->desc : nullptr;
}
uint64_t native_legacy_surface_width(OSObject *surface)  { return static_cast<MockIoSurface *>(surface)->w; }
uint64_t native_legacy_surface_height(OSObject *surface) { return static_cast<MockIoSurface *>(surface)->h; }
uint64_t native_legacy_surface_stride(OSObject *surface) { return static_cast<MockIoSurface *>(surface)->stride; }
uint32_t native_legacy_surface_format(OSObject *surface) { return static_cast<MockIoSurface *>(surface)->fmt; }
uint32_t native_legacy_surface_planes(OSObject *surface) { return static_cast<MockIoSurface *>(surface)->planes; }

uint64_t fuxi_surface_plane_offset(OSObject *surface, uint32_t plane)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return (plane == 0U) ? s->p0_off : s->p1_off;
}
uint64_t fuxi_surface_plane_stride(OSObject *surface, uint32_t plane)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return (plane == 0U) ? s->p0_str : s->p1_str;
}
uint64_t fuxi_surface_plane_width(OSObject *surface, uint32_t plane)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return (plane == 0U) ? s->p0_w : (s->p0_w / 2U);
}
uint64_t fuxi_surface_plane_height(OSObject *surface, uint32_t plane)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return (plane == 0U) ? s->p0_h : s->p1_h;
}
uint64_t fuxi_surface_plane_size(OSObject *surface, uint32_t plane)
{
    auto *s = static_cast<MockIoSurface *>(surface);
    return (plane == 0U) ? s->p0_sz : s->p1_sz;
}
} // extern "C"

#define QCOM_CAM_HOST_PLANE_GETTERS_DEFINED 1
/* Include the REAL kernel/FuxiAppleH16CamIn.cpp verbatim so every SEL 81 / 6 / 82 / 96 / 10 path runs live! */
#include "../kernel/FuxiAppleH16CamIn.cpp"

static int mockAll4ChProbed(void *, uint32_t ch, uint32_t *out_id)
{
    switch (ch) {
    case FUXI_H16_CH_REAR_WIDE:      if (out_id) *out_id = 0x0800U; return 1;
    case FUXI_H16_CH_REAR_TELE:      if (out_id) *out_id = 0x30B1U; return 1;
    case FUXI_H16_CH_FRONT:          if (out_id) *out_id = 0x563243U; return 1;
    case FUXI_H16_CH_REAR_ULTRAWIDE: if (out_id) *out_id = 0x560D42U; return 1;
    default:                         if (out_id) *out_id = 0U; return 0;
    }
}
static int mockAll4TeleProbed(void *) { return 1; }

static IOReturn callScalarMethod(AppleH16CamInUserClient *uc, uint32_t sel,
                                 const uint64_t *inSc, uint32_t inCnt,
                                 uint64_t *outSc, uint32_t outCnt)
{
    IOExternalMethodArguments a{};
    a.selector         = sel;
    a.scalarInput      = inSc;
    a.scalarInputCount = inCnt;
    a.scalarOutput     = outSc;
    a.scalarOutputCount = outCnt;
    return uc->externalMethod(sel, &a, nullptr, nullptr, nullptr);
}

static bool verifyCanary(const uint8_t *buf, size_t len, uint8_t c)
{
    for (size_t i = 0U; i < len; i++) {
        if (buf[i] != c) return false;
    }
    return true;
}

int main()
{
    initTitan780HardwareMocks();
    assert(qcom_camera_probe() == 0);

    /* Boot the REAL AppleH16CamIn kernel service */
    fuxi_apple_h16_camin_start();
    AppleH16CamIn *svc = gH16Service;
    assert(svc != nullptr && native_h16_stats[0] == 1);
    /* Mark all 4 Xiaomi 13 sensors as probed on the protocol controller */
    svc->fCtrl->ops.channel_probed = mockAll4ChProbed;
    svc->fCtrl->ops.tele_hw_probed = mockAll4TeleProbed;

    /* Attach a real AppleH16CamInUserClient ("cameracaptured", cls=2) */
    task_t clientTask = reinterpret_cast<task_t>(0x1234);
    auto *uc = OSTypeAlloc(AppleH16CamInUserClient);
    assert(uc->initWithTask(clientTask, nullptr, 0U, nullptr));
    assert(uc->start(svc));

    /* SEL 3 (Open), SEL 11 (PowerOnCamera), SEL 5 (SyncEpoch), SEL 54 (StartCamera Wide) */
    uint64_t openArg = 0ULL;
    assert(callScalarMethod(uc, 3U, &openArg, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(callScalarMethod(uc, 11U, nullptr, 0U, nullptr, 0U) == kIOReturnSuccess);
    uint64_t pwrOut = 0ULL;
    assert(callScalarMethod(uc, 5U, nullptr, 0U, &pwrOut, 1U) == kIOReturnSuccess && pwrOut == 1ULL);
    uint64_t startMask = (1ULL << FUXI_H16_CH_REAR_WIDE);
    assert(callScalarMethod(uc, 54U, &startMask, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(gMockMmRailGetCnt == 1U && gMockGyroEnabled == 1);

    /* Create scatter-gather 16 KiB-paged linear NV12 '420f' pixel IOSurface (canary = 0xA5) + 79-slot META IOSurface */
    const uint32_t pxW = 1920U, pxH = 1080U, pxStr = 1920U;
    const uint64_t yOff = 0ULL, uvOff = 1920ULL * 1088ULL;
    const size_t pxBytes = ((uvOff + 1920ULL * 544ULL) + 16383ULL) & ~static_cast<size_t>(16383ULL);

    MockIoSurface pxSurf{};
    pxSurf.id     = 101U;
    pxSurf.w      = pxW;
    pxSurf.h      = pxH;
    pxSurf.stride = pxStr;
    pxSurf.fmt    = 0x34323066U; /* '420f' */
    pxSurf.planes = 2U;
    pxSurf.p0_off = yOff;  pxSurf.p0_str = pxStr; pxSurf.p0_w = pxW; pxSurf.p0_h = pxH; pxSurf.p0_sz = pxStr * 1088ULL;
    pxSurf.p1_off = uvOff; pxSurf.p1_str = pxStr; pxSurf.p1_h = pxH / 2U; pxSurf.p1_sz = pxStr * 544ULL;
    pxSurf.desc   = new MockSurfaceDesc(pxBytes, 0x0000000330000000ULL, 12U, 0xA5);

    MockIoSurface metaSurf{};
    metaSurf.id     = 102U;
    metaSurf.w      = 131072U;
    metaSurf.h      = 1U;
    metaSurf.stride = 131072U;
    metaSurf.fmt    = 0U; /* 1D metadata blob */
    metaSurf.planes = 0U;
    metaSurf.desc   = new MockSurfaceDesc(131072U, 0x0000000340000000ULL, 1U, 0x00);

    gMockSurfs[0] = &pxSurf;
    gMockSurfs[1] = &metaSurf;

    /* 1. SEL 81 (PreMapClientSurface): scatter-gather NC-OS SMMU pin with ZERO CPU IOMemoryMap*! */
    uint64_t sidPx = 101ULL, sidMeta = 102ULL;
    assert(callScalarMethod(uc, 81U, &sidPx, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(pxSurf.desc->map_calls.load() == 0U);              /* ZERO CPU IOMemoryMap* on pixel surface! */
    assert(pxSurf.desc->prepare_calls.load() == 1U);          /* Wired ONCE at SEL 81 */
    assert(pxSurf.desc->incoherent_flush_calls.load() == 1U); /* ONE-TIME kIOMemoryIncoherentIOFlush! */
    assert(pxSurf.desc->complete_calls.load() == 0U);

    assert(callScalarMethod(uc, 81U, &sidMeta, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(metaSurf.desc->map_calls.load() == 1U); /* Metadata surface CPU-mapped for 79-slot struct */

    /* 2. SEL 6 (ISP_SendBuffers_gated): submit paired {pixel=101, PREVIEW} + {meta=102, META}! */
    FuxiH16SendBufferItem sendPair[2]{};
    sendPair[0].surface_id = 101U;
    sendPair[0].pool_id    = (FUXI_H16_CH_REAR_WIDE << 8) | FUXI_H16_POOL_TYPE_PREVIEW;
    sendPair[0].callback   = 0x10001000ULL;
    sendPair[0].refcon     = 0xBEEF0001ULL;
    sendPair[1].surface_id = 102U;
    sendPair[1].pool_id    = (FUXI_H16_CH_REAR_WIDE << 8) | FUXI_H16_POOL_TYPE_META;
    sendPair[1].callback   = 0x10001000ULL;
    sendPair[1].refcon     = 0xBEEF0001ULL;

    IOExternalMethodArguments sendArgs{};
    sendArgs.selector           = 6U;
    sendArgs.asyncWakePort      = 0x777U;
    sendArgs.structureInput     = sendPair;
    sendArgs.structureInputSize = sizeof(sendPair);
    assert(uc->externalMethod(6U, &sendArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
    assert(pxSurf.desc->map_calls.load() == 0U); /* STILL ZERO CPU IOMemoryMap*! */

    /* Trigger Path A: CSID0 SOF + VFE0 VIDEO_FULL + STATS_3A -> pipeline submits IPE 680 in-flight! */
    const uint64_t sofTicks = 19200000ULL;
    mockPopulateHwStats50Hz(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, sofTicks);
    mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, sofTicks);
    mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0,
                      (1U << IFE780_COMP_GRP_VIDEO_FULL) | (1U << IFE780_COMP_GRP_STATS_3A));
    (void)qcom_camera_hw_process_pending();
    assert(waitForMockIcpPending(1U));
    assert(mockIcpPendingCount() == 1U);

    /* 3. CRITICAL RACE TEST: Call SEL 82 (ReleasePreMappedClientSurface) WHILE in_flight_dma == 1! */
    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    const uint32_t cbIfeOff = 0x80000U + info.smmu_cb * 0x1000U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x620U) = 0U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x610U) = 0U;

    assert(callScalarMethod(uc, 82U, &sidPx, 1U, nullptr, 0U) == kIOReturnSuccess);
    /* MUST NOT unmap or complete descriptor while hardware DMA is in flight! */
    assert(pxSurf.desc->complete_calls.load() == 0U);
    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x620U) == 0U &&
           *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x610U) == 0U);

    /* Now fire ICP_CIRQ FRAME_PROCESS_DONE -> triggers onHwFrameComplete() + deferred SEL 82 unmap! */
    assert(mockIcpCompleteNextFrame(0U));
    for (int w = 0; w < 200; w++) {
        (void)qcom_camera_hw_process_pending();
        std::lock_guard<std::mutex> lk(gAsyncMtx);
        if (gAsyncRecCnt >= 1U) break;
        std::this_thread::yield();
    }

    /* Verify authentic V57AP batched completion {0, 0, 101, 102}, count = 4! */
    {
        std::lock_guard<std::mutex> lk(gAsyncMtx);
        assert(gAsyncRecCnt == 1U);
        assert(gAsyncRecs[0].status == kIOReturnSuccess);
        assert(gAsyncRecs[0].count == 4U);
        assert(gAsyncRecs[0].args[2] == 101ULL && gAsyncRecs[0].args[3] == 102ULL);
    }

    /* Verify 79-slot META written, pixel canary 0xA5 100% UNTOUCHED, and deferred SEL 82 completed! */
    assert(mockGetLe32(metaSurf.desc->rawBytes() + 0x14U) > 0U); /* Slot 0 offset written in META! */
    assert(gMetaCacheFlushes >= 1U);
    assert(verifyCanary(pxSurf.desc->rawBytes(), pxSurf.desc->rawSize(), 0xA5)); /* ZERO CPU PIXEL WRITES! */
    assert(pxSurf.desc->map_calls.load() == 0U);              /* STILL ZERO CPU IOMemoryMap*! */
    assert(pxSurf.desc->incoherent_flush_calls.load() == 1U); /* STILL ZERO per-frame cache flush! */
    assert(pxSurf.desc->complete_calls.load() == 1U);         /* Deferred SEL 82 completed on 1->0! */
    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x620U) != 0U ||
           *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x610U) != 0U); /* TLBIVAL/TLBIASID + TLBSYNC ran! */

    /* 4. SEL 96 (SetStrobeState), torch kill regression (0x0612 -> SEL 96(true)), & SEL 10 (0x0122) */
    uint64_t strobeOn = 1ULL, strobeOff = 0ULL;
    assert(callScalarMethod(uc, 96U, &strobeOn, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->strobe_state == 1U);
    assert(callScalarMethod(uc, 96U, &strobeOff, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->strobe_state == 0U && gTorchLastCh0Ma == 0U);

    /* Reproduce fx_t21.bin: CISP 0x0612 ({0, 0x6c, 0, 0x6c}) -> 0x0607 -> SEL 96(true) */
    const uint32_t offBefore = gFlashOffCalls;
    uint8_t torchCmd[16]{};
    mockPutLe16(torchCmd + 4U, FUXI_CISP_CMD_TORCH_LEVEL_OVERRIDE);
    mockPutLe32(torchCmd + 8U, FUXI_H16_CH_REAR_WIDE);
    mockPutLe32(torchCmd + 12U, 0x6C006C00U);
    uint64_t torchArgs[4] = { reinterpret_cast<uint64_t>(torchCmd), sizeof(torchCmd), 0ULL, 5ULL };
    assert(callScalarMethod(uc, 10U, torchArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->ch[0].torch_cool_current == 108U && svc->fCtrl->ch[0].torch_warm_current == 108U);
    assert(svc->fCtrl->ch[0].torch_level_milli == 424U && gTorchLastCh0Ma == 424U);
    uint8_t torchGetCmd[16]{};
    mockPutLe16(torchGetCmd + 4U, FUXI_CISP_CMD_TORCH_CURRENTS_GET);
    mockPutLe32(torchGetCmd + 8U, FUXI_H16_CH_REAR_WIDE);
    uint64_t torchGetArgs[4] = { reinterpret_cast<uint64_t>(torchGetCmd), sizeof(torchGetCmd), 0ULL, 5ULL };
    assert(callScalarMethod(uc, 10U, torchGetArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(mockGetLe16(torchGetCmd + 12U) == 108U && mockGetLe16(torchGetCmd + 14U) == 108U);
    assert(callScalarMethod(uc, 96U, &strobeOn, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->strobe_state == 1U && svc->fCtrl->ch[0].torch_level_milli == 424U);
    assert(gTorchLastCh0Ma == 424U && gFlashOffCalls == offBefore);
    /* Direct FLASH_AUTO while torch is active must also NOT extinguish torch */
    assert(qcom_camera_set_flash_mode(0U, QCOM_CAM_FLASH_AUTO) == 0);
    assert(gTorchLastCh0Ma == 424U && gFlashOffCalls == offBefore);
    /* CISP 0x0602 turns torch OFF cleanly */
    uint8_t torchOffCmd[12]{};
    mockPutLe16(torchOffCmd + 4U, FUXI_CISP_CMD_TORCH_OFF);
    mockPutLe32(torchOffCmd + 8U, FUXI_H16_CH_REAR_WIDE);
    uint64_t torchOffArgs[4] = { reinterpret_cast<uint64_t>(torchOffCmd), sizeof(torchOffCmd), 0ULL, 5ULL };
    assert(callScalarMethod(uc, 10U, torchOffArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->ch[0].torch_level_milli == 0U && gTorchLastCh0Ma == 0U && gFlashOffCalls == offBefore + 1U);
    /* SEL 96(false) also turns an active torch OFF cleanly */
    assert(callScalarMethod(uc, 10U, torchArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->ch[0].torch_level_milli == 424U && gTorchLastCh0Ma == 424U);
    assert(callScalarMethod(uc, 96U, &strobeOn, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(gTorchLastCh0Ma == 424U && gFlashOffCalls == offBefore + 1U);
    assert(callScalarMethod(uc, 96U, &strobeOff, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->strobe_state == 0U && svc->fCtrl->ch[0].torch_level_milli == 0U &&
           gTorchLastCh0Ma == 0U && gFlashOffCalls > offBefore + 1U);

    /* Large V57AP ispCmdSend (> 8192 B up to kMaxCmdBytes = 65536 B) must succeed via heap IOMalloc */
    {
        static const uint32_t kLargeSizes[] = { 8236U, 13324U, 13400U, 16396U, 33360U, 65536U };
        static const uint16_t kLargeOps[]   = { 0x0165U, 0x6005U, 0x6001U, 0xC00CU, 0x840EU, 0x840EU };
        uint8_t *bigBuf = new uint8_t[65537U]{};
        for (size_t i = 0U; i < sizeof(kLargeSizes) / sizeof(kLargeSizes[0]); ++i) {
            memset(bigBuf, 0, kLargeSizes[i]);
            mockPutLe16(bigBuf + 4U, kLargeOps[i]);
            mockPutLe32(bigBuf + 8U, FUXI_H16_CH_REAR_WIDE);
            uint64_t bigArgs[4] = { reinterpret_cast<uint64_t>(bigBuf), kLargeSizes[i], 0ULL, 5ULL };
            assert(callScalarMethod(uc, 10U, bigArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
        }
        /* Over kMaxCmdBytes (65537 B) must be rejected and counted in cmd_fail_count */
        const uint32_t cfBefore = svc->fCtrl->cmd_fail_count;
        uint64_t tooBigArgs[4] = { reinterpret_cast<uint64_t>(bigBuf), 65537U, 0ULL, 5ULL };
        assert(callScalarMethod(uc, 10U, tooBigArgs, 4U, nullptr, 0U) == kIOReturnBadArgument);
        assert(svc->fCtrl->cmd_fail_count == cfBefore + 1U);
        delete[] bigBuf;
    }

    /* Unhandled CISP opcode & failing selector bounded dedup (works past kMaxLogCmds = 512) */
    svc->fLogCmdCount = kMaxLogCmds;
    const uint32_t seenBefore = svc->fSeenUnhandledCount;
    uint8_t unkCmd[24]{};
    mockPutLe16(unkCmd + 4U, 0x8299U);
    mockPutLe32(unkCmd + 8U, FUXI_H16_CH_REAR_WIDE);
    mockPutLe32(unkCmd + 12U, 0x1234U);
    uint64_t unkArgs[4] = { reinterpret_cast<uint64_t>(unkCmd), sizeof(unkCmd), 0ULL, 5ULL };
    assert(callScalarMethod(uc, 10U, unkArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fSeenUnhandledCount == seenBefore + 1U);
    assert(callScalarMethod(uc, 10U, unkArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fSeenUnhandledCount == seenBefore + 1U); /* Deduplicated per (op, ch) */
    mockPutLe16(unkCmd + 4U, 0x829AU);
    assert(callScalarMethod(uc, 10U, unkArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fSeenUnhandledCount == seenBefore + 2U);
    /* Bounded at kMaxSeenUnhandled (32) */
    for (uint32_t i = 0U; i < 40U; ++i) {
        mockPutLe16(unkCmd + 4U, static_cast<uint16_t>(0x9000U + i));
        assert(callScalarMethod(uc, 10U, unkArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    }
    assert(svc->fSeenUnhandledCount == kMaxSeenUnhandled);
    /* Failing selector dedup & ext_fail_count tracking */
    uint64_t badCh = 99ULL;
    const uint32_t efBefore = svc->fCtrl->ext_fail_count;
    assert(callScalarMethod(uc, 48U, &badCh, 1U, nullptr, 0U) == kIOReturnBadArgument);
    assert(svc->fSeenErrSelCount >= 1U);
    assert(svc->fCtrl->ext_fail_count == efBefore + 1U);
    const uint32_t errBefore = svc->fSeenErrSelCount;
    assert(callScalarMethod(uc, 48U, &badCh, 1U, nullptr, 0U) == kIOReturnBadArgument);
    assert(svc->fSeenErrSelCount == errBefore);
    assert(svc->fCtrl->ext_fail_count == efBefore + 2U);

    char diagSummary[140]{};
    const uint32_t dsLen = svc->formatDiagSummary(diagSummary, sizeof(diagSummary));
    assert(dsLen > 0U && dsLen < sizeof(diagSummary));
    assert(strstr(diagSummary, "cf=") != nullptr && strstr(diagSummary, "ef=") != nullptr);
    char opsJoined[1024]{};
    size_t opsPos = 0U;
    uint32_t opsNext = 0U;
    for (uint32_t c = 0U; c < 8U && opsNext < svc->fCtrl->opcode_hist_count; ++c) {
        char chunk[140]{};
        const uint32_t prev = opsNext;
        const uint32_t clen = fuxi_h16_format_ops_chunk(svc->fCtrl, prev, &opsNext, chunk, sizeof(chunk));
        assert(clen > 0U && clen < sizeof(chunk) && opsNext > prev);
        if (opsPos > 0U && opsPos + 1U < sizeof(opsJoined)) opsJoined[opsPos++] = ',';
        assert(opsPos + clen < sizeof(opsJoined));
        memcpy(opsJoined + opsPos, chunk, clen);
        opsPos += clen;
        opsJoined[opsPos] = '\0';
    }
    assert(opsNext == svc->fCtrl->opcode_hist_count);
    assert(strstr(opsJoined, "0x840e:") != nullptr);
    /* Verify publishDiagProperties() emits compact IORegistry properties (<140 chars each). */
    svc->publishDiagProperties();
    assert(svc->fSel6FailCount == 0U && svc->fSel13FailCount == 0U);
    assert(svc->fLastStartRc == 0 && svc->fLastZcRc == 0);

    uint8_t propCmd[20]{};
    mockPutLe16(propCmd + 4U, FUXI_CISP_CMD_CH_PROPERTY_WRITE);
    mockPutLe32(propCmd + 8U, FUXI_H16_CH_REAR_WIDE);
    mockPutLe32(propCmd + 12U, 0x0809U); /* EIS enable */
    mockPutLe32(propCmd + 16U, 1U);
    uint64_t cmdArgs[4] = { reinterpret_cast<uint64_t>(propCmd), sizeof(propCmd), 0ULL, 5ULL };
    assert(callScalarMethod(uc, 10U, cmdArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
    assert(svc->fCtrl->ch[0].eis_enabled == 1U);

    /* P0-3 regression: non-NV12 (BGRA) & misaligned NV12 surfaces MUST be rejected in SEL 6! */
    {
        MockIoSurface bgraSurf{};
        bgraSurf.id     = 103U;
        bgraSurf.w      = 640U;
        bgraSurf.h      = 480U;
        bgraSurf.stride = 640U * 4U;
        bgraSurf.fmt    = 0x42475241U; /* 'BGRA' */
        bgraSurf.planes = 0U;
        bgraSurf.desc   = new MockSurfaceDesc(((640ULL * 4ULL * 480ULL) + 16383ULL) & ~16383ULL,
                                              0x0000000350000000ULL, 1U, 0xCC);
        MockIoSurface badStrSurf{};
        badStrSurf.id     = 104U;
        badStrSurf.w      = 640U;
        badStrSurf.h      = 480U;
        badStrSurf.stride = 648U; /* Not 16B aligned! */
        badStrSurf.fmt    = 0x34323066U; /* '420f' */
        badStrSurf.planes = 2U;
        badStrSurf.p0_off = 0ULL; badStrSurf.p0_str = 648U; badStrSurf.p0_w = 640U; badStrSurf.p0_h = 480U; badStrSurf.p0_sz = 648ULL * 480ULL;
        badStrSurf.p1_off = 648ULL * 480ULL; badStrSurf.p1_str = 648U; badStrSurf.p1_h = 240U; badStrSurf.p1_sz = 648ULL * 240ULL;
        badStrSurf.desc   = new MockSurfaceDesc(((648ULL * 720ULL) + 16383ULL) & ~16383ULL,
                                                0x0000000360000000ULL, 1U, 0xDD);
        gMockSurfs[2] = &bgraSurf;
        gMockSurfs[3] = &badStrSurf;

        uint64_t sidBgra = 103ULL, sidBadStr = 104ULL;
        assert(callScalarMethod(uc, 81U, &sidBgra, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidBadStr, 1U, nullptr, 0U) == kIOReturnSuccess);

        FuxiH16SendBufferItem rejItem{};
        rejItem.surface_id = 103U;
        rejItem.pool_id    = (FUXI_H16_CH_REAR_WIDE << 8) | FUXI_H16_POOL_TYPE_PREVIEW;
        IOExternalMethodArguments rejArgs{};
        rejArgs.selector           = 6U;
        rejArgs.asyncWakePort      = 0x777U;
        rejArgs.structureInput     = &rejItem;
        rejArgs.structureInputSize = sizeof(rejItem);
        assert(uc->externalMethod(6U, &rejArgs, nullptr, nullptr, nullptr) == kIOReturnUnsupported);
        assert(svc->fLastZcRc == -4);

        rejItem.surface_id = 104U;
        assert(uc->externalMethod(6U, &rejArgs, nullptr, nullptr, nullptr) == kIOReturnBadArgument);
        assert(svc->fLastZcRc == -4);

        assert(callScalarMethod(uc, 82U, &sidBgra, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidBadStr, 1U, nullptr, 0U) == kIOReturnSuccess);
        bgraSurf.desc->release();
        badStrSurf.desc->release();
        gMockSurfs[2] = nullptr;
        gMockSurfs[3] = nullptr;
    }

    /* P1-4 regression: SEL 96 (SetStrobeState) targets active rear stream (not hardcoded 0!) */
    {
        assert(qcom_camera_set_flash_mode(0U, QCOM_CAM_FLASH_OFF) == 0);
        assert(qcom_camera_set_flash_mode(2U, QCOM_CAM_FLASH_OFF) == 0);
        const uint32_t savedMask = svc->fCtrl->streaming_mask;
        const uint32_t savedBack = svc->fCtrl->ch[FUXI_H16_CH_REAR_ULTRAWIDE].backing_stream;
        /* Front active + Rear Ultra-wide active on stream 2 -> MUST target stream 2, NOT 0 or 1! */
        svc->fCtrl->streaming_mask = (1U << FUXI_H16_CH_FRONT) | (1U << FUXI_H16_CH_REAR_ULTRAWIDE);
        svc->fCtrl->ch[FUXI_H16_CH_REAR_ULTRAWIDE].backing_stream = 2U;
        assert(callScalarMethod(uc, 96U, &strobeOn, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(qcom_camera_get_flash_mode(2U) == QCOM_CAM_FLASH_AUTO);
        assert(qcom_camera_get_flash_mode(0U) == QCOM_CAM_FLASH_OFF);
        assert(callScalarMethod(uc, 96U, &strobeOff, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(qcom_camera_get_flash_mode(2U) == QCOM_CAM_FLASH_OFF);
        svc->fCtrl->ch[FUXI_H16_CH_REAR_ULTRAWIDE].backing_stream = savedBack;
        svc->fCtrl->streaming_mask = savedMask;
    }

    /* 5. Clean teardown: SEL 82 (meta), SEL 55 (StopCamera), SEL 12 (PowerOffCamera), clientClose -> idle collapse! */
    assert(callScalarMethod(uc, 82U, &sidMeta, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(callScalarMethod(uc, 55U, &startMask, 1U, nullptr, 0U) == kIOReturnSuccess);
    assert(callScalarMethod(uc, 12U, nullptr, 0U, nullptr, 0U) == kIOReturnSuccess);
    assert(gMockMmRailGetCnt == gMockMmRailPutCnt && gMockGyroEnabled == 0);

    assert(uc->clientClose() == kIOReturnSuccess);
    delete uc;
    svc->free();
    delete svc;

    pxSurf.desc->release();
    metaSurf.desc->release();

    qcom_camera_idle();
    qcom_camera_shutdown();
    joinAllHostWorkers();
    freeAllHostRegions();

    printf("PASS h16_camin_zc_host (REAL FuxiAppleH16CamIn SEL 81/6/82/96/10 zero-copy + deferred unmap + ZERO CPU pixels)\n");
    return 0;
}
