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
void nanoseconds_to_absolutetime(uint64_t ns, uint64_t *out) { *out = ns; }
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
    io_user_reference_t args[8];
    mach_vm_address_t   cb;
    io_user_reference_t refcon;
};
static std::mutex  gAsyncMtx;
static AsyncRecord gAsyncRecs[128]{};
static uint32_t    gAsyncRecCnt = 0U;

void IOUserClient::setAsyncReference64(OSAsyncReference64 asyncRef, mach_port_t wakePort,
                                       mach_vm_address_t callback, io_user_reference_t refcon)
{
    const io_user_reference_t flags = asyncRef[0] & 3ULL;
    memset(asyncRef, 0, sizeof(OSAsyncReference64));
    asyncRef[0] = flags | wakePort;
    asyncRef[1] = callback;
    asyncRef[2] = refcon;
}

void IOUserClient::setAsyncReference64(OSAsyncReference64 asyncRef, mach_port_t wakePort,
                                       mach_vm_address_t callback, io_user_reference_t refcon, task_t task)
{
    const io_user_reference_t flags = (asyncRef[0] & 3ULL) | (task ? 1ULL : 0ULL);
    memset(asyncRef, 0, sizeof(OSAsyncReference64));
    asyncRef[0] = flags | wakePort;
    asyncRef[1] = callback;
    asyncRef[2] = refcon;
}

IOReturn IOUserClient::sendAsyncResult64(OSAsyncReference64 reference, IOReturn result,
                                         io_user_reference_t args[], UInt32 numArgs)
{
    assert((reference[0] & 1ULL) != 0ULL); /* Enforce kIOUCAsync64Flag for arm64e PACIZA callbacks! */
    std::lock_guard<std::mutex> lk(gAsyncMtx);
    if (gAsyncRecCnt < 128U) {
        AsyncRecord &r = gAsyncRecs[gAsyncRecCnt++];
        r.status = result;
        r.count  = numArgs;
        r.cb     = reference[1];
        r.refcon = reference[2];
        for (UInt32 i = 0U; i < 8U && i < numArgs; i++) r.args[i] = args[i];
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

static MockIoSurface *gMockSurfs[64]{};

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

    /* 2. SEL 6 (ISP_SendBuffers_gated): submit paired {pixel=101, PRIMARY} + {meta=102, META}! */
    FuxiH16SendBufferItem sendPair[2]{};
    sendPair[0].surface_id = 101U;
    sendPair[0].pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_PRIMARY);
    sendPair[0].callback   = 0x10001000ULL;
    sendPair[0].refcon     = 0xBEEF0001ULL;
    sendPair[1].surface_id = 102U;
    sendPair[1].pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_META);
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
    (void)qcom_camera_hw_process_pending();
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
        rejItem.pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_PRIMARY);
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

    /* 4b. P0 #4 regression: SEL 13 GetClockInfo MUST return {mach_absolute_time(), mach_continuous_time()}! */
    {
        FuxiH16ClockInfo clk{};
        IOExternalMethodArguments clkArgs{};
        clkArgs.selector            = 13U;
        clkArgs.structureOutput     = &clk;
        clkArgs.structureOutputSize = sizeof(clk);
        assert(uc->externalMethod(13U, &clkArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        assert(clk.mach_absolute >= 1000000000ULL);
        assert(clk.mach_continuous == clk.mach_absolute + 50000ULL);
    }

    /* 4c. P0 #2 & P0 #3 regression: Separate META-only SEL 6 batch (20 x 'yuvf' 5633x8 = 90,624 B)
     * MUST NOT complete immediately; pairs FIFO with subsequent PrimaryScaler pixel job -> count=4! */
    {
        MockIoSurface metaPool[20]{};
        const size_t yuvfMetaBytes = 11328ULL * 8ULL; /* 90,624 B ('yuvf' 5633x8, bpr=11328 >= 0x16000) */
        FuxiH16SendBufferItem metaBatch[20]{};
        for (uint32_t i = 0U; i < 20U; ++i) {
            metaPool[i].id     = 200U + i;
            metaPool[i].w      = 5633U;
            metaPool[i].h      = 8U;
            metaPool[i].stride = 11328U;
            metaPool[i].fmt    = 0x79757666U; /* 'yuvf' -> isPixelSurface == false! */
            metaPool[i].planes = 0U;
            metaPool[i].desc   = new MockSurfaceDesc(yuvfMetaBytes, 0x0000000370000000ULL + i * 0x40000ULL, 1U, 0x00);
            gMockSurfs[10 + i] = &metaPool[i];
            uint64_t sid = metaPool[i].id;
            assert(callScalarMethod(uc, 81U, &sid, 1U, nullptr, 0U) == kIOReturnSuccess);
            assert(metaPool[i].desc->map_calls.load() == 1U); /* Classified as META, NOT pixel! */
            metaBatch[i].surface_id = metaPool[i].id;
            metaBatch[i].pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_META); /* 0x0000! */
            metaBatch[i].callback   = 0x20001000ULL;
            metaBatch[i].refcon     = 0xCAFE0001ULL;
        }
        uint32_t recsBefore = 0U;
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            recsBefore = gAsyncRecCnt;
        }
        IOExternalMethodArguments mArgs{};
        mArgs.selector           = 6U;
        mArgs.asyncWakePort      = 0x777U;
        mArgs.structureInput     = metaBatch;
        mArgs.structureInputSize = sizeof(metaBatch);
        assert(uc->externalMethod(6U, &mArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            assert(gAsyncRecCnt == recsBefore); /* ZERO early completions for primed META! */
        }

        /* Now submit standalone PrimaryScaler (pt=0x01) + SecondaryScaler (pt=0x09) -> P1 #2 dual-scaler count=5! */
        MockIoSurface priSurf{};
        priSurf.id = 301U; priSurf.w = pxW; priSurf.h = pxH; priSurf.stride = pxStr;
        priSurf.fmt = 0x34323066U; priSurf.planes = 2U;
        priSurf.p0_off = yOff; priSurf.p0_str = pxStr; priSurf.p0_w = pxW; priSurf.p0_h = pxH; priSurf.p0_sz = pxStr * 1088ULL;
        priSurf.p1_off = uvOff; priSurf.p1_str = pxStr; priSurf.p1_h = pxH / 2U; priSurf.p1_sz = pxStr * 544ULL;
        priSurf.desc = new MockSurfaceDesc(pxBytes, 0x0000000380000000ULL, 4U, 0x5A);

        const uint32_t secW = 1280U, secH = 720U, secStr = 1280U;
        const size_t secBytes = ((secStr * 720ULL + secStr * 360ULL) + 16383ULL) & ~static_cast<size_t>(16383ULL);
        MockIoSurface secSurf{};
        secSurf.id = 302U; secSurf.w = secW; secSurf.h = secH; secSurf.stride = secStr;
        secSurf.fmt = 0x34323066U; secSurf.planes = 2U;
        secSurf.p0_off = 0ULL; secSurf.p0_str = secStr; secSurf.p0_w = secW; secSurf.p0_h = secH; secSurf.p0_sz = secStr * 720ULL;
        secSurf.p1_off = secStr * 720ULL; secSurf.p1_str = secStr; secSurf.p1_h = 360U; secSurf.p1_sz = secStr * 360ULL;
        secSurf.desc = new MockSurfaceDesc(secBytes, 0x0000000384000000ULL, 2U, 0x3C);

        gMockSurfs[30] = &priSurf;
        gMockSurfs[31] = &secSurf;
        uint64_t sidPri = 301ULL, sidSec = 302ULL;
        assert(callScalarMethod(uc, 81U, &sidPri, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidSec, 1U, nullptr, 0U) == kIOReturnSuccess);

        /* First: standalone PrimaryScaler -> pairs with primed META[0] (sid=200) -> count=4! */
        FuxiH16SendBufferItem priOnly{};
        priOnly.surface_id = 301U;
        priOnly.pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_PRIMARY);
        priOnly.callback   = 0x20001000ULL;
        priOnly.refcon     = 0xCAFE0001ULL;
        IOExternalMethodArguments pArgs{};
        pArgs.selector = 6U; pArgs.asyncWakePort = 0x777U;
        pArgs.structureInput = &priOnly; pArgs.structureInputSize = sizeof(priOnly);
        assert(uc->externalMethod(6U, &pArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);

        mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, sofTicks + 640000ULL);

        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_VIDEO_FULL));
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        for (int w = 0; w < 200; w++) {
            (void)qcom_camera_hw_process_pending();
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            if (gAsyncRecCnt >= recsBefore + 1U) break;
            std::this_thread::yield();
        }
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            assert(gAsyncRecCnt == recsBefore + 1U);
            assert(gAsyncRecs[recsBefore].status == kIOReturnSuccess);
            assert(gAsyncRecs[recsBefore].count == 4U);
            assert(gAsyncRecs[recsBefore].args[2] == 301ULL && gAsyncRecs[recsBefore].args[3] == 200ULL);
        }
        /* Verify META[0] populated with frameCounter == 2 (2nd ch0 frame) & Slot 13 OIS (> 0x14000 B)! */
        assert(mockGetLe32(metaPool[0].desc->rawBytes() + 0x0CU) == 2U);
        assert(mockGetLe32(metaPool[0].desc->rawBytes() + 0x14U + FUXI_H16_META_SLOT_OIS * 4U) > 0x5000U);

        /* Second: Dual-Scaler! Submit PrimaryScaler (301) THEN SecondaryScaler (302) in separate SEL 6 calls
         * -> late-attaches onto zc_queue & pairs with META[1] (201) -> ONE IPE pass -> count=5 {0,0,301,302,201}! */
        assert(uc->externalMethod(6U, &pArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        FuxiH16SendBufferItem secOnly{};
        secOnly.surface_id = 302U;
        secOnly.pool_id    = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_WIDE, FUXI_H16_POOL_TYPE_SECONDARY);
        secOnly.callback   = 0x20001000ULL;
        secOnly.refcon     = 0xCAFE0001ULL;
        IOExternalMethodArguments sArgs{};
        sArgs.selector = 6U; sArgs.asyncWakePort = 0x777U;
        sArgs.structureInput = &secOnly; sArgs.structureInputSize = sizeof(secOnly);
        assert(uc->externalMethod(6U, &sArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);

        mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, sofTicks + 1280000ULL);

        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_VIDEO_FULL));
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpPendingCount() == 1U); /* SINGLE IPE pass renders BOTH Primary + Secondary! */
        assert(mockIcpCompleteNextFrame(0U));
        for (int w = 0; w < 200; w++) {
            (void)qcom_camera_hw_process_pending();
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            if (gAsyncRecCnt >= recsBefore + 2U) break;
            std::this_thread::yield();
        }
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            assert(gAsyncRecCnt == recsBefore + 2U);
            assert(gAsyncRecs[recsBefore + 1U].status == kIOReturnSuccess);
            assert(gAsyncRecs[recsBefore + 1U].count == 5U);
            assert(gAsyncRecs[recsBefore + 1U].args[2] == 301ULL &&
                   gAsyncRecs[recsBefore + 1U].args[3] == 302ULL &&
                   gAsyncRecs[recsBefore + 1U].args[4] == 201ULL);
        }
        assert(mockGetLe32(metaPool[1].desc->rawBytes() + 0x0CU) == 3U); /* ch0 frameCounter == 3! */

        /* Third: P1 #1 per-channel sequence counter interleaving with ch4 (UltraWide on VFE1 / stream 2)! */
        uint64_t startUltra = (1ULL << FUXI_H16_CH_REAR_ULTRAWIDE);
        assert(callScalarMethod(uc, 54U, &startUltra, 1U, nullptr, 0U) == kIOReturnSuccess);

        MockIoSurface uPxSurf{}, uMeta0{}, uMeta1{};
        uPxSurf.id = 401U; uPxSurf.w = pxW; uPxSurf.h = pxH; uPxSurf.stride = pxStr;
        uPxSurf.fmt = 0x34323066U; uPxSurf.planes = 2U;
        uPxSurf.p0_off = yOff; uPxSurf.p0_str = pxStr; uPxSurf.p0_w = pxW; uPxSurf.p0_h = pxH; uPxSurf.p0_sz = pxStr * 1088ULL;
        uPxSurf.p1_off = uvOff; uPxSurf.p1_str = pxStr; uPxSurf.p1_h = pxH / 2U; uPxSurf.p1_sz = pxStr * 544ULL;
        uPxSurf.desc = new MockSurfaceDesc(pxBytes, 0x0000000388000000ULL, 2U, 0x77);
        uMeta0.id = 402U; uMeta0.w = 5633U; uMeta0.h = 8U; uMeta0.stride = 11328U; uMeta0.fmt = 0x79757666U;
        uMeta0.desc = new MockSurfaceDesc(yuvfMetaBytes, 0x000000038C000000ULL, 1U, 0x00);
        uMeta1.id = 403U; uMeta1.w = 5633U; uMeta1.h = 8U; uMeta1.stride = 11328U; uMeta1.fmt = 0x79757666U;
        uMeta1.desc = new MockSurfaceDesc(yuvfMetaBytes, 0x000000038D000000ULL, 1U, 0x00);
        gMockSurfs[32] = &uPxSurf; gMockSurfs[33] = &uMeta0; gMockSurfs[34] = &uMeta1;
        uint64_t sidUPx = 401ULL, sidUM0 = 402ULL, sidUM1 = 403ULL;
        assert(callScalarMethod(uc, 81U, &sidUPx, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidUM0, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidUM1, 1U, nullptr, 0U) == kIOReturnSuccess);

        /* Prime ch4 META 402 & 403, then submit ch4 frame #1 -> ch0 frame #4 -> ch4 frame #2! */
        FuxiH16SendBufferItem uMetaBatch[2]{};
        uMetaBatch[0].surface_id = 402U; uMetaBatch[0].pool_id = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_POOL_TYPE_META);
        uMetaBatch[0].callback = 0x20002000ULL; uMetaBatch[0].refcon = 0xCAFE0004ULL;
        uMetaBatch[1].surface_id = 403U; uMetaBatch[1].pool_id = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_POOL_TYPE_META);
        uMetaBatch[1].callback = 0x20002000ULL; uMetaBatch[1].refcon = 0xCAFE0004ULL;
        IOExternalMethodArguments umArgs{};
        umArgs.selector = 6U; umArgs.asyncWakePort = 0x777U;
        umArgs.structureInput = uMetaBatch; umArgs.structureInputSize = sizeof(uMetaBatch);
        assert(uc->externalMethod(6U, &umArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);

        FuxiH16SendBufferItem uPxIt{};
        uPxIt.surface_id = 401U; uPxIt.pool_id = FUXI_H16_MAKE_POOL_ID(FUXI_H16_CH_REAR_ULTRAWIDE, FUXI_H16_POOL_TYPE_PRIMARY);
        uPxIt.callback = 0x20002000ULL; uPxIt.refcon = 0xCAFE0004ULL;
        IOExternalMethodArguments upArgs{};
        upArgs.selector = 6U; upArgs.asyncWakePort = 0x777U;
        upArgs.structureInput = &uPxIt; upArgs.structureInputSize = sizeof(uPxIt);

        /* ch4 frame #1 (QCOM_CAM_REAR_ULTRA routes to IFE2 / CSID2 / VFE2!) */
        assert(uc->externalMethod(6U, &upArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        mockFireCsidSof(SM8550_CAM_SPI_CSID2, SM8550_CAM_PA_CSID2, sofTicks + 1920000ULL);
        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE2, SM8550_CAM_PA_VFE2, (1U << IFE780_COMP_GRP_VIDEO_FULL));
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        for (int w = 0; w < 200; w++) {
            (void)qcom_camera_hw_process_pending();
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            if (gAsyncRecCnt >= recsBefore + 3U) break;
            std::this_thread::yield();
        }
        assert(mockGetLe32(uMeta0.desc->rawBytes() + 0x0CU) == 1U); /* ch4 seq == 1! */

        /* Interleaved ch0 frame #4 (VFE0!) */
        assert(uc->externalMethod(6U, &pArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, sofTicks + 2560000ULL);
        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_VIDEO_FULL));
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        for (int w = 0; w < 200; w++) {
            (void)qcom_camera_hw_process_pending();
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            if (gAsyncRecCnt >= recsBefore + 4U) break;
            std::this_thread::yield();
        }
        assert(mockGetLe32(metaPool[2].desc->rawBytes() + 0x0CU) == 4U); /* ch0 seq == 4 (+1, ZERO cross-ch jump!) */

        /* Interleaved ch4 frame #2 (VFE2!) */
        assert(uc->externalMethod(6U, &upArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        mockFireCsidSof(SM8550_CAM_SPI_CSID2, SM8550_CAM_PA_CSID2, sofTicks + 3200000ULL);
        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE2, SM8550_CAM_PA_VFE2, (1U << IFE780_COMP_GRP_VIDEO_FULL));
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        for (int w = 0; w < 200; w++) {
            (void)qcom_camera_hw_process_pending();
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            if (gAsyncRecCnt >= recsBefore + 5U) break;
            std::this_thread::yield();
        }
        assert(mockGetLe32(uMeta1.desc->rawBytes() + 0x0CU) == 2U); /* ch4 seq == 2 (+1, independent of ch0!) */

        /* Stop ch4 -> resets ch4 seq to 0 cleanly */
        assert(callScalarMethod(uc, 55U, &startUltra, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(svc->fChannelSeq[FUXI_H16_CH_REAR_ULTRAWIDE] == 0U);
        assert(svc->fChannelSeq[FUXI_H16_CH_REAR_WIDE] == 4U);

        /* Fourth: flushChannelBuffers() drains ALL remaining 17 queued ch0 META + 1 queued SecondaryScaler
         * cleanly with kIOReturnAborted and releases in_flight_dma (deferred SEL 82 completes)! */
        assert(uc->externalMethod(6U, &sArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidSec, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(secSurf.desc->complete_calls.load() == 0U); /* Deferred while SecondaryScaler sits in queue! */

        uint32_t recsPreFlush = 0U;
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            recsPreFlush = gAsyncRecCnt;
        }
        uint8_t retCmd[12]{};
        mockPutLe16(retCmd + 4U, FUXI_CISP_CMD_CH_BUFFER_RETURN);
        mockPutLe32(retCmd + 8U, FUXI_H16_CH_REAR_WIDE);
        uint64_t retArgs[4] = { reinterpret_cast<uint64_t>(retCmd), sizeof(retCmd), 0ULL, 5ULL };
        assert(callScalarMethod(uc, 10U, retArgs, 4U, nullptr, 0U) == kIOReturnSuccess);
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            /* 17 remaining META + 1 queued SecondaryScaler = 18 aborted completions! */
            assert(gAsyncRecCnt == recsPreFlush + 18U);
            uint32_t abortedCnt = 0U;
            bool sawSecAbort = false;
            for (uint32_t k = recsPreFlush; k < gAsyncRecCnt; ++k) {
                assert(gAsyncRecs[k].status == kIOReturnAborted);
                if (gAsyncRecs[k].args[2] == 302ULL) sawSecAbort = true;
                abortedCnt++;
            }
            assert(abortedCnt == 18U && sawSecAbort);
        }
        assert(secSurf.desc->complete_calls.load() == 1U); /* Deferred SEL 82 ran on flush! */

        assert(callScalarMethod(uc, 82U, &sidPri, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidUPx, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidUM0, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidUM1, 1U, nullptr, 0U) == kIOReturnSuccess);
        for (uint32_t i = 0U; i < 20U; ++i) {
            uint64_t sid = metaPool[i].id;
            assert(callScalarMethod(uc, 82U, &sid, 1U, nullptr, 0U) == kIOReturnSuccess);
            metaPool[i].desc->release();
            gMockSurfs[10 + i] = nullptr;
        }
        priSurf.desc->release(); secSurf.desc->release();
        uPxSurf.desc->release(); uMeta0.desc->release(); uMeta1.desc->release();
        gMockSurfs[30] = gMockSurfs[31] = gMockSurfs[32] = gMockSurfs[33] = gMockSurfs[34] = nullptr;
    }

    /* 4c. P1-2 Partial-Batch Failure Atomic Validation/Rollback + P1-1 PendingSecItem Flush-While-Attaching! */
    {
        auto makeNv12 = [](uint32_t id, uint32_t w, uint32_t h, uint32_t fmt, uint64_t pa) -> MockIoSurface {
            MockIoSurface s{};
            s.id     = id;
            s.w      = w;
            s.h      = h;
            s.stride = w;
            s.fmt    = fmt;
            s.planes = (fmt == kFmt420f || fmt == kFmt420v) ? 2U : 1U;
            s.p0_off = 0ULL; s.p0_str = w; s.p0_w = w; s.p0_h = h; s.p0_sz = static_cast<uint64_t>(w) * h;
            s.p1_off = s.p0_sz; s.p1_str = w; s.p1_h = h / 2U; s.p1_sz = static_cast<uint64_t>(w) * (h / 2U);
            const size_t total = ((static_cast<size_t>(s.p0_sz + s.p1_sz) + 16383U) & ~static_cast<size_t>(16383U));
            s.desc   = new MockSurfaceDesc(total, pa, 1U, 0xA5);
            return s;
        };
        MockIoSurface bMeta{};
        bMeta.id     = 401U;
        bMeta.w      = FUXI_H16_META_BUF_SIZE;
        bMeta.h      = 1U;
        bMeta.stride = FUXI_H16_META_BUF_SIZE;
        bMeta.fmt    = 0U;
        bMeta.planes = 0U;
        bMeta.desc   = new MockSurfaceDesc((FUXI_H16_META_BUF_SIZE + 16383U) & ~16383U, 0x00000003A0000000ULL, 1U, 0x00);
        MockIoSurface bSec   = makeNv12(402U, 1280U, 960U,  kFmt420f,    0x00000003A4000000ULL);
        MockIoSurface bBadPx = makeNv12(403U, 1920U, 1440U, 0x42475241U, 0x00000003A8000000ULL); /* 'BGRA' unsupported! */
        MockIoSurface bGoodP = makeNv12(404U, 1920U, 1440U, kFmt420f,    0x00000003AC000000ULL);
        gMockSurfs[40] = &bMeta;
        gMockSurfs[41] = &bSec;
        gMockSurfs[42] = &bBadPx;
        gMockSurfs[43] = &bGoodP;

        uint64_t sidBM = 401ULL, sidBS = 402ULL, sidBB = 403ULL, sidBG = 404ULL;
        assert(callScalarMethod(uc, 81U, &sidBM, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidBS, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidBB, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 81U, &sidBG, 1U, nullptr, 0U) == kIOReturnSuccess);

        /* P1-2: Batch [META, SecondaryScaler, Unsupported BGRA PrimaryScaler] MUST fail atomically with
         * kIOReturnUnsupported and ZERO queue mutations / ZERO leaked in_flight_dma! */
        const uint32_t sentBefore = svc->fTotalBufsSent;
        FuxiH16SendBufferItem badBatch[3]{};
        badBatch[0].surface_id = 401U; badBatch[0].pool_id = 0x00000000U; badBatch[0].callback = 0x55550001ULL;
        badBatch[1].surface_id = 402U; badBatch[1].pool_id = 0x00000009U; badBatch[1].callback = 0x55550002ULL;
        badBatch[2].surface_id = 403U; badBatch[2].pool_id = 0x00000001U; badBatch[2].callback = 0x55550003ULL;
        IOExternalMethodArguments bbArgs{};
        bbArgs.structureInput     = badBatch;
        bbArgs.structureInputSize = sizeof(badBatch);
        bbArgs.asyncWakePort      = 0x4444U;
        assert(uc->externalMethod(6U, &bbArgs, nullptr, nullptr, nullptr) == kIOReturnUnsupported);
        assert(svc->fLastZcRc == -4);
        assert(svc->fTotalBufsSent == sentBefore);
        assert(svc->fChQueues[0].meta.count == 0U);
        assert(svc->fChQueues[0].secondary.count == 0U);
        /* Verify bSec has in_flight_dma == 0 by unmapping & remapping cleanly! */
        assert(callScalarMethod(uc, 82U, &sidBS, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(bSec.desc->complete_calls.load() == 1U);
        assert(callScalarMethod(uc, 81U, &sidBS, 1U, nullptr, 0U) == kIOReturnSuccess);

        /* P1-2b: Fill HW zc_queue to 64 items, then submit 65th batch [META, Secondary, Primary] -> Pass 3
         * qcom_camera_submit_zero_copy_job() fails with -3 -> MUST roll back META, Secondary, and Primary
         * cleanly (zero leaked FIFO items, zero leaked in_flight_dma, zero spurious async callbacks)! */
        for (uint32_t k = 0U; k < 64U; ++k) {
            FuxiH16SendBufferItem fillIt{};
            fillIt.surface_id = 404U;
            fillIt.pool_id    = 0x00000001U;
            fillIt.callback   = 0x66000000ULL + k;
            IOExternalMethodArguments fArgs{};
            fArgs.structureInput     = &fillIt;
            fArgs.structureInputSize = sizeof(fillIt);
            fArgs.asyncWakePort      = 0x4444U;
            assert(uc->externalMethod(6U, &fArgs, nullptr, nullptr, nullptr) == kIOReturnSuccess);
        }
        uint32_t recsPreFull = 0U;
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            recsPreFull = gAsyncRecCnt;
        }
        const uint32_t sentPreFull = svc->fTotalBufsSent;
        FuxiH16SendBufferItem fullBatch[3]{};
        fullBatch[0].surface_id = 401U; fullBatch[0].pool_id = 0x00000000U; fullBatch[0].callback = 0x77000001ULL;
        fullBatch[1].surface_id = 402U; fullBatch[1].pool_id = 0x00000009U; fullBatch[1].callback = 0x77000002ULL;
        fullBatch[2].surface_id = 404U; fullBatch[2].pool_id = 0x00000001U; fullBatch[2].callback = 0x77000003ULL;
        IOExternalMethodArguments fbArgs{};
        fbArgs.structureInput     = fullBatch;
        fbArgs.structureInputSize = sizeof(fullBatch);
        fbArgs.asyncWakePort      = 0x4444U;
        assert(uc->externalMethod(6U, &fbArgs, nullptr, nullptr, nullptr) == kIOReturnNoResources);
        assert(svc->fTotalBufsSent == sentPreFull);
        assert(svc->fChQueues[0].meta.count == 0U);
        assert(svc->fChQueues[0].secondary.count == 0U);
        {
            std::lock_guard<std::mutex> lk(gAsyncMtx);
            assert(gAsyncRecCnt == recsPreFull); /* Zero spurious async completion on failed SEL 6! */
        }
        /* Flush the 64 queued fill jobs cleanly so stream 0 returns to idle */
        qcom_camera_flush_zero_copy_jobs(0U, static_cast<int>(kIOReturnAborted));
        assert(svc->fChQueues[0].meta.count == 0U && svc->fChQueues[0].secondary.count == 0U);

        /* P1-1: Verify drainChannelPendingQueues() marks attaching SecondaryScaler items with flush_pending=true
         * (keeping owner intact on channel flush, and clearing owner=nullptr on client teardown so a freed client
         * is NEVER dereferenced)! */
        PendingSecItem syntheticSec{};
        syntheticSec.attaching     = true;
        syntheticSec.flush_pending = false;
        syntheticSec.surface_id    = 402U;
        syntheticSec.cookie        = 0x99887766ULL;
        syntheticSec.owner         = uc;
        syntheticSec.owner_task    = clientTask;
        syntheticSec.pool_id       = 0x00000009U;
        IOLockLock(svc->fLock);
        uint32_t pmIdx = kPreMapCap;
        PreMappedSurface *pmSec = svc->findPreMappedLocked(402U, clientTask, &pmIdx);
        assert(pmSec != nullptr);
        syntheticSec.premap_idx = pmIdx;
        __atomic_add_fetch(&pmSec->in_flight_dma, 1U, __ATOMIC_ACQ_REL);
        assert(svc->secFifoPushLocked(svc->fChQueues[0].secondary, syntheticSec));
        IOLockUnlock(svc->fLock);

        /* Channel flush while attaching==true sets flush_pending=true & flush_status=kIOReturnAborted! */
        svc->flushChannelBuffers(0U, kIOReturnAborted);
        IOLockLock(svc->fLock);
        assert(svc->fChQueues[0].secondary.count == 1U);
        PendingSecItem &sRef = svc->fChQueues[0].secondary.items[svc->fChQueues[0].secondary.head];
        assert(sRef.attaching && sRef.flush_pending && sRef.flush_status == kIOReturnAborted && sRef.owner == uc);
        IOLockUnlock(svc->fLock);

        /* Client-targeted drain (as in cleanupClientResources) additionally clears owner=nullptr! */
        svc->drainChannelPendingQueues(0U, uc, kIOReturnAborted);
        IOLockLock(svc->fLock);
        assert(svc->fChQueues[0].secondary.count == 1U);
        assert(sRef.flush_pending && sRef.owner == nullptr);
        /* Clean up synthetic item & decrement in_flight_dma so SEL 82 completes cleanly. */
        PendingSecItem popped{};
        assert(svc->secFifoPopByCookieLocked(svc->fChQueues[0].secondary, 0x99887766ULL, &popped));
        DetachedSurface det{};
        const bool hadDet = svc->releasePreMapDmaLocked(popped.premap_idx, popped.surface_id, popped.owner_task, &det);
        IOLockUnlock(svc->fLock);
        assert(!hadDet);

        assert(callScalarMethod(uc, 82U, &sidBM, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidBS, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidBB, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(callScalarMethod(uc, 82U, &sidBG, 1U, nullptr, 0U) == kIOReturnSuccess);
        assert(bSec.desc->complete_calls.load() == 2U);
        bMeta.desc->release(); bSec.desc->release(); bBadPx.desc->release(); bGoodP.desc->release();
        gMockSurfs[40] = gMockSurfs[41] = gMockSurfs[42] = gMockSurfs[43] = nullptr;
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
