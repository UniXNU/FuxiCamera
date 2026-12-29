/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Titan780HostMock.h - Shared ASan+UBSan SM8550 Titan 780 39-region MMIO, APPS SMMU,
 * RT-CDM 2.1, ICP v2 HFI firmware responder, QSH 400 Hz gyro, PMIC flash, and XNU IOKit
 * stub harness for cam_darwin_host, h16_protocol_host, and h16_camin_zc_host.
 */
#ifndef TITAN780_HOST_MOCK_H
#define TITAN780_HOST_MOCK_H

#include <assert.h>
#include <atomic>
#include <chrono>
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

struct IOLock {
    std::mutex mtx;
};

struct IOSimpleLock {
    std::mutex mtx;
};

task_t kernel_task = reinterpret_cast<task_t>(1);

/* ---- Telemetry & Verification Counters ---- */
static std::atomic<int> gLockAllocs{0};
static std::atomic<int> gLockFrees{0};
static std::atomic<int> gSimpleLockAllocs{0};
static std::atomic<int> gSimpleLockFrees{0};
static std::atomic<int> gSmmuLockCnt{0};
static std::atomic<int> gSmmuUnlockCnt{0};
static std::atomic<int> gWakeups{0};
static std::atomic<int> gWaitCalls{0};
static std::atomic<int> gDmaAllocs{0};
static std::atomic<int> gDmaFrees{0};
static std::atomic<int> gMapFrees{0};

/* Weak board-hook counters */
static bool     gMockPilEnabled    = true;
static uint32_t gMockPilLoadCalls  = 0U;
static uint32_t gMockPilShutCalls  = 0U;
static uint32_t gMockMmRailGetCnt  = 0U;
static uint32_t gMockMmRailPutCnt  = 0U;
static uint32_t gMockGyroOnCalls   = 0U;
static uint32_t gMockGyroOffCalls  = 0U;
static uint32_t gMockGyroReadCalls = 0U;
static int      gMockGyroEnabled   = 0;

/* Flash/Torch mock counters */
static uint32_t gTorchCalls        = 0U;
static uint32_t gTorchLastCh0Ma    = 0U;
static uint32_t gTorchLastCh1Ma    = 0U;
static uint32_t gFlashOffCalls     = 0U;
static uint32_t gStrobeCalls       = 0U;
static uint32_t gStrobeLastTotalMa = 0U;
static uint32_t gStrobeLastWarm    = 0U;
static uint32_t gStrobeLastMs      = 0U;
static uint32_t gStrobeEndCalls    = 0U;

/* GIC SPI attach & mask registry */
static void (*gIrqHandlers[1024])(void *);
static void *gIrqCtx[1024];
static bool  gIrqEdge[1024];
static bool  gIrqMasked[1024];
static int   gIrqAttachedCnt = 0;
static int   gIrqMaskCalls   = 0;
static int   gIrqUnmaskCalls = 0;

/* Tracked HLOS ICP HFI uncached 7 MiB slab & stream stats slabs */
static uint8_t     *gIcpHfiBuf           = nullptr;
static IOOptionBits gIcpHfiAllocOpts     = 0U;
static IOOptionBits gIcpHfiMapOpts       = 0U;
static uint8_t     *gIcpWorkSlabs[4]{};
static uint32_t     gIcpWorkSlabCnt      = 0U;
static bool         gMockIcpDropSysInit  = false;
static uint8_t     *gStatsSlabs[16]{};
static uint32_t     gStatsSlabCnt        = 0U;

/* Mock pending ICP FRAME_PROCESS queue (held in-flight until test completes them!) */
struct MockIcpFrameJob {
    uint32_t op;
    uint32_t slot;
    uint32_t arg1_hi;
    uint32_t arg2_lo;
    uint32_t arg2_hi;
    uint32_t fw_handle;
    uint32_t pkt_iova;
};
static MockIcpFrameJob gMockIcpPending[32]{};
static uint32_t        gMockIcpPendingHead = 0U;
static uint32_t        gMockIcpPendingTail = 0U;
static uint32_t        gMockIcpPendingCnt  = 0U;
static uint32_t        gMockIcpTotalFrames = 0U;
static uint32_t        gMockIcpConfigIoCnt = 0U;
static uint32_t        gMockIcpNextHandle  = 0xA001U;
static std::mutex      gMockIcpMtx;

/* ---- Weak Board Hooks Exported to QcomCameraDarwin.cpp ---- */
extern "C" int fuxi_cam_load_icp_pil(uint64_t *out_fw_pa, uint32_t *out_fw_bytes)
{
    gMockPilLoadCalls++;
    if (!gMockPilEnabled) return -1;
    /* Live-hardware-verified Xiaomi 13 camera_region@9b300000 (PA=0x9B300000, 8 MiB) */
    if (out_fw_pa)    *out_fw_pa    = 0x9B300000ULL;
    if (out_fw_bytes) *out_fw_bytes = 0x00700000U;
    return 0;
}

extern "C" void fuxi_cam_shutdown_icp_pil(void)
{
    gMockPilShutCalls++;
}

extern "C" int fuxi_mm_rail_get(uint32_t client_bit)
{
    assert(client_bit == 1U);
    gMockMmRailGetCnt++;
    return 0;
}

extern "C" void fuxi_mm_rail_put(uint32_t client_bit)
{
    assert(client_bit == 1U);
    gMockMmRailPutCnt++;
}

extern "C" int fuxi_camera_set_bw(uint32_t, uint64_t, uint64_t)
{
    return -19; /* the board package without its interconnect framework */
}

extern "C" int qcom_qsh_gyro_camera_demand(uint32_t interval_us, uint32_t batch_us, int enable)
{
    (void)batch_us;
    if (enable) {
        assert(interval_us == 2500U); /* 400 Hz */
        gMockGyroOnCalls++;
        gMockGyroEnabled = 1;
    } else {
        gMockGyroOffCalls++;
        gMockGyroEnabled = 0;
    }
    return 0;
}

extern "C" uint32_t qcom_qsh_gyro_read_window(uint64_t t_start, uint64_t t_end,
                                              void *out_samples, uint32_t max_samples)
{
    gMockGyroReadCalls++;
    if (!out_samples || max_samples == 0U) return 0U;
    auto *out = static_cast<QcomCamGyroSample *>(out_samples);
    const uint32_t n = (max_samples >= 4U) ? 4U : max_samples;
    const uint64_t dt = (t_end > t_start && n > 1U) ? ((t_end - t_start) / n) : 48000ULL;
    for (uint32_t i = 0U; i < n; i++) {
        out[i].timestamp_qtimer = t_start + dt * i;
        out[i].gx_q16           = 320 + static_cast<int32_t>(i * 12U);
        out[i].gy_q16           = -240 + static_cast<int32_t>(i * 8U);
        out[i].gz_q16           = 45;
        out[i].status           = 3U;
    }
    return n;
}

/* ---- PMIC Flash Hooks ---- */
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
    gStrobeLastTotalMa = per_chan_ma * 2U;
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
    gTorchLastCh0Ma = 0U;
    gTorchLastCh1Ma = 0U;
    return 0;
}

/* ---- 48-Region MMIO Backing Store ---- */
struct FakeRegion {
    uint64_t pa;
    size_t   sz;
    uint8_t *buf;
};
static FakeRegion gRegions[48];
static int        gRegionCnt = 0;

static uint8_t *findOrAllocRegion(uint64_t pa, size_t sz)
{
    for (int i = 0; i < gRegionCnt; i++) {
        if (gRegions[i].pa == pa && gRegions[i].sz == sz) return gRegions[i].buf;
    }
    assert(gRegionCnt < 48);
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

static inline void mockPutLe16(uint8_t *p, uint16_t v) { memcpy(p, &v, 2U); }
static inline void mockPutLe32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4U); }
static inline uint16_t mockGetLe16(const uint8_t *p) { uint16_t v = 0U; memcpy(&v, p, 2U); return v; }
static inline uint32_t mockGetLe32(const uint8_t *p) { uint32_t v = 0U; memcpy(&v, p, 4U); return v; }
static inline uint64_t mockGetLe64(const uint8_t *p) { uint64_t v = 0ULL; memcpy(&v, p, 8U); return v; }

/* ---- Mock ICP Firmware HFI Queue Responder ---- */
static void mockIcpPushQ1Locked(const void *pkt, uint32_t pkt_bytes)
{
    if (!gIcpHfiBuf) return;
    auto *qt = reinterpret_cast<QcomCamHfiQueueTable *>(gIcpHfiBuf + 0x100000U);
    auto *q1 = reinterpret_cast<uint32_t *>(gIcpHfiBuf + 0x300000U);
    QcomCamHfiQHdr *qh = &qt->qhdr[QCOM_CAM_HFI_Q_TYPE_MSG];
    const uint32_t qsz = qh->qhdr_q_size;
    if (qsz == 0U) return;
    const uint32_t dw = pkt_bytes >> 2;
    uint32_t w = qh->qhdr_write_idx;
    const auto *src = static_cast<const uint32_t *>(pkt);
    for (uint32_t i = 0U; i < dw; i++) {
        q1[w] = src[i];
        w = (w + 1U) % qsz;
    }
    qh->qhdr_write_idx = w;
    if (uint32_t *st = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS)) {
        *st |= QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    }
}

static void mockIcpPumpControlCmds()
{
    std::lock_guard<std::mutex> lk(gMockIcpMtx);

    /* Emulate hardware clear-on-CMD for ICP CIRQ */
    uint32_t *ob_cmd = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD);
    uint32_t *ob_clr = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CLEAR);
    uint32_t *ob_st  = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS);
    if (ob_cmd && ob_clr && ob_st && *ob_cmd == QCOM_CAM_ICP_OB_IRQ_CMD_CLEAR) {
        *ob_st &= ~(*ob_clr);
        *ob_cmd = 0U;
    }

    if (!gIcpHfiBuf) return;
    auto *qt = reinterpret_cast<QcomCamHfiQueueTable *>(gIcpHfiBuf + 0x100000U);
    auto *q0 = reinterpret_cast<uint32_t *>(gIcpHfiBuf + 0x200000U);
    QcomCamHfiQHdr *qh = &qt->qhdr[QCOM_CAM_HFI_Q_TYPE_CMD];
    const uint32_t qsz = qh->qhdr_q_size;
    if (qsz == 0U) return;

    while (qh->qhdr_read_idx != qh->qhdr_write_idx) {
        uint32_t r = qh->qhdr_read_idx;
        const uint32_t pkt_bytes = q0[r];
        const uint32_t dw = pkt_bytes >> 2;
        if (dw < 2U || dw > 64U) break;
        uint32_t rx[64]{};
        for (uint32_t i = 0U; i < dw; i++) {
            rx[i] = q0[r];
            r = (r + 1U) % qsz;
        }
        qh->qhdr_read_idx = r;

        const uint32_t ptype = rx[1];
        if (ptype == QCOM_CAM_HFI_CMD_SYS_INIT) {
            if (gMockIcpDropSysInit) continue;
            uint32_t ack[14]{};
            ack[0] = 56U;
            ack[1] = QCOM_CAM_HFI_MSG_SYS_INIT_DONE;
            ack[2] = 0U;
            ack[3] = 1U;
            ack[4] = 1U;
            ack[5] = 0x00020001U;
            ack[6] = 0x00070800U;
            ack[7] = 1U;
            mockIcpPushQ1Locked(ack, sizeof(ack));
        } else if (ptype == QCOM_CAM_HFI_CMD_SYS_PC_PREP) {
            uint32_t ack[3] = { 12U, QCOM_CAM_HFI_MSG_SYS_PC_PREP_DONE, 0U };
            mockIcpPushQ1Locked(ack, sizeof(ack));
        } else if (ptype == QCOM_CAM_HFI_CMD_SYS_PING) {
            uint32_t ack[4] = { 16U, QCOM_CAM_HFI_MSG_SYS_PING_ACK, rx[2], rx[3] };
            mockIcpPushQ1Locked(ack, sizeof(ack));
        } else if (ptype == QCOM_CAM_HFI_CMD_SYS_RESET) {
            uint32_t ack[4] = { 16U, QCOM_CAM_HFI_MSG_SYS_RESET_ACK, rx[2], rx[3] };
            mockIcpPushQ1Locked(ack, sizeof(ack));
        } else if (ptype == QCOM_CAM_HFI_CMD_IPEBPS_CREATE_HANDLE) {
            QcomCamHfiMsgCreateHandleAck ack{};
            ack.nSize       = 32U;
            ack.ePacketType = QCOM_CAM_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK;
            ack.eErrorType  = 0U;
            ack.hHandle     = gMockIcpNextHandle++;
            ack.nUserArg1   = static_cast<uint64_t>(rx[3]) | (static_cast<uint64_t>(rx[4]) << 32);
            ack.nUserArg2   = static_cast<uint64_t>(rx[5]) | (static_cast<uint64_t>(rx[6]) << 32);
            mockIcpPushQ1Locked(&ack, sizeof(ack));
        } else if (ptype == QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_DIRECT ||
                   ptype == QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_INDIRECT) {
            const uint32_t op = rx[2];
            if (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO || op == QCOM_CAM_HFI_OP_BPS_CONFIG_IO) {
                if (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO) gMockIcpConfigIoCnt++;
                uint32_t ack[10] = {
                    40U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, op,
                    rx[3], rx[4], rx[5], rx[6], 0U,
                    (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO) ? 0x10000U : 0x4000U,
                    (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO) ? 0x4000U  : 0x10000U,
                };
                mockIcpPushQ1Locked(ack, sizeof(ack));
            } else if (op == QCOM_CAM_HFI_OP_IPE_DESTROY || op == QCOM_CAM_HFI_OP_BPS_DESTROY) {
                uint32_t ack[8] = {
                    32U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, op,
                    rx[3], rx[4], rx[5], rx[6], 0U,
                };
                mockIcpPushQ1Locked(ack, sizeof(ack));
            } else if (op == QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS || op == QCOM_CAM_HFI_OP_BPS_FRAME_PROCESS) {
                /* Hold FRAME_PROCESS in pending queue so tests can inspect in-flight DMA state! */
                if (gMockIcpPendingCnt < 32U) {
                    MockIcpFrameJob &fj = gMockIcpPending[gMockIcpPendingTail];
                    fj.op        = op;
                    fj.slot      = rx[3];
                    fj.arg1_hi   = rx[4];
                    fj.arg2_lo   = rx[5];
                    fj.arg2_hi   = rx[6];
                    fj.fw_handle = rx[8];
                    fj.pkt_iova  = (dw >= 10U) ? rx[9] : 0U;
                    gMockIcpPendingTail = (gMockIcpPendingTail + 1U) % 32U;
                    gMockIcpPendingCnt++;
                    gMockIcpTotalFrames++;
                }
            }
        }
    }
}

static uint32_t mockIcpPendingCount()
{
    mockIcpPumpControlCmds();
    std::lock_guard<std::mutex> lk(gMockIcpMtx);
    return gMockIcpPendingCnt;
}

static bool waitForMockIcpPending(uint32_t expected = 1U)
{
    for (int w = 0; w < 2000; w++) {
        if (mockIcpPendingCount() >= expected) return true;
        (void)qcom_camera_hw_process_pending();
        if (w < 64) {
            std::this_thread::yield();
        } else {
            std::this_thread::sleep_for(std::chrono::microseconds(250));
        }
    }
    return mockIcpPendingCount() >= expected;
}

/* Complete one in-flight IPE/BPS frame in mock ICP firmware and fire GIC_SPI 463! */
static bool mockIcpCompleteNextFrame(uint32_t err_code = 0U)
{
    mockIcpPumpControlCmds();
    MockIcpFrameJob fj{};
    {
        std::lock_guard<std::mutex> lk(gMockIcpMtx);
        if (gMockIcpPendingCnt == 0U) return false;
        fj = gMockIcpPending[gMockIcpPendingHead];
        gMockIcpPendingHead = (gMockIcpPendingHead + 1U) % 32U;
        gMockIcpPendingCnt--;

        uint32_t ack[10] = {
            40U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, fj.op,
            fj.slot, fj.arg1_hi, fj.arg2_lo, fj.arg2_hi, err_code, 0U, 0U,
        };
        mockIcpPushQ1Locked(ack, sizeof(ack));
    }

    const uint32_t icpIntid = 32U + SM8550_CAM_SPI_ICP;
    if (gIrqHandlers[icpIntid]) {
        gIrqHandlers[icpIntid](gIrqCtx[icpIntid]);
    }
    mockIcpPumpControlCmds();
    return true;
}

/* Re-arm hardware reset-done sticky bits so subsequent stream starts succeed cleanly */
static void mockRefreshStickyHwBits()
{
    const uint64_t cdmPas[7] = {
        SM8550_CAM_PA_RT_CDM0, SM8550_CAM_PA_RT_CDM1, SM8550_CAM_PA_RT_CDM2,
        SM8550_CAM_PA_RT_CDM3, SM8550_CAM_PA_RT_CDM4, SM8550_CAM_PA_IPE0, SM8550_CAM_PA_BPS,
    };
    for (uint64_t pa : cdmPas) {
        if (uint32_t *st = regWord(pa, QCOM_CAM_CDM_IRQ_STATUS(0U))) {
            *st |= QCOM_CAM_CDM_IRQ_RST_DONE;
        }
    }
    const uint64_t vfePas[3] = { SM8550_CAM_PA_VFE0, SM8550_CAM_PA_VFE1, SM8550_CAM_PA_VFE2 };
    for (uint64_t pa : vfePas) {
        if (uint32_t *st = regWord(pa, IFE780_TOP_IRQ_STATUS_0)) {
            *st = 0x80000000U;
        }
        /* Emulate clear-on-CMD for VFE BUS_WR IRQ */
        uint32_t *bcmd = regWord(pa, IFE780_BUS_IRQ_CMD);
        if (bcmd && *bcmd == 1U) {
            if (uint32_t *s0 = regWord(pa, IFE780_BUS_IRQ_STATUS_0)) {
                if (uint32_t *c0 = regWord(pa, IFE780_BUS_IRQ_CLEAR_0)) *s0 &= ~(*c0);
            }
            if (uint32_t *s1 = regWord(pa, IFE780_BUS_IRQ_STATUS_1)) {
                if (uint32_t *c1 = regWord(pa, IFE780_BUS_IRQ_CLEAR_1)) *s1 &= ~(*c1);
            }
            *bcmd = 0U;
        }
    }
}

/* Populate ALL 39 SM8550 Titan 780 MMIO regions + CMD_DB + APPS_SMMU */
static void initTitan780HardwareMocks()
{
    uint8_t *db = findOrAllocRegion(SM8550_CAM_PA_CMD_DB, SM8550_CAM_SZ_CMD_DB);
    mockPutLe32(db + 4U, 0x0C0330DBU);
    const char *names[] = {
        "xo.lvl", "mxc.lvl", "mmcx.lvl",
        "bobb2", "bobb1", "smpg4", "smpg6", "ldoe1", "ldoe3",
        "ldoc2", "ldoc1", "ldob11", "ldob14", "ldob16",
        "ldom2", "ldom4", "ldom7", "ldom5", "ldom1", "ldom3",
        "CN0", "MM0", "MM1",
    };
    const uint32_t n = static_cast<uint32_t>(sizeof(names) / sizeof(names[0]));
    mockPutLe16(db + 8U, 1U);
    mockPutLe16(db + 10U, 0U);
    mockPutLe16(db + 12U, 0x400U);
    mockPutLe16(db + 14U, static_cast<uint16_t>(n));
    for (uint32_t i = 0U; i < n; i++) {
        uint8_t *ent = db + 144U + 24U * i;
        memcpy(ent, names[i], strlen(names[i]));
        mockPutLe32(ent + 16U, 0x30000U + 0x100U * i);
        if (i < 3U) {
            mockPutLe16(ent + 20U, 6U);
            mockPutLe16(ent + 22U, static_cast<uint16_t>(8U * i));
            uint8_t *d = db + 144U + 0x400U + 8U * i;
            mockPutLe16(d + 0U, 0x40U);
            mockPutLe16(d + 2U, 0x80U);
            mockPutLe16(d + 4U, 256U);
        }
    }

    /* Pre-allocate all 39 MMIO regions via authoritative qcom_cam_hw_region_info() */
    for (uint32_t r = 0U; r < QCOM_CAM_REG_COUNT; r++) {
        uint64_t pa = 0ULL;
        uint32_t sz = 0U;
        if (qcom_cam_hw_region_info(r, &pa, &sz) == 0 && pa != 0ULL && sz != 0U) {
            (void)findOrAllocRegion(pa, sz);
        }
    }

    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0000U) = 0x00030000U;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00U + 672U * 2U + 0x28U) = 1U;
    *regWord(SM8550_CAM_PA_APPS_RSC, 0x0D00U + 672U * 2U + 0x40U) = (1U << 16);

    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_AHB_CBCR)     = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_NRT_AHB_CBCR) = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_RT_AHB_CBCR)  = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_HF_AXI_CBCR)  = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_SF_AXI_CBCR)  = 1U;
    *regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_XO_CBCR)      = 1U;

    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_MCLK4 * 0x1000U)      = (1U << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SDA * 0x1000U) = (1U << 11);
    *regWord(SM8550_CAM_PA_TLMM, FUXI_CAM_GPIO_CCI1_1_SCL * 0x1000U) = (1U << 11);

    /* CAMCC: ALL GDSCRs, ALL Lucid Ole PLLs, ALL CBCRs */
    const uint32_t gdscrs[] = {
        CAMCC_TITAN_TOP_GDSCR, CAMCC_IFE_0_GDSCR, CAMCC_IFE_1_GDSCR, CAMCC_IFE_2_GDSCR,
        CAMCC_BPS_GDSCR, CAMCC_IPE_0_GDSCR, CAMCC_SFE_0_GDSCR, CAMCC_SFE_1_GDSCR,
    };
    for (uint32_t g : gdscrs) {
        *regWord(SM8550_CAM_PA_CAMCC, g + 4U) = (1U << 16);
    }
    const uint32_t plls[] = {
        CAMCC_PLL0_BASE, CAMCC_PLL1_BASE, CAMCC_PLL3_BASE, CAMCC_PLL4_BASE,
        CAMCC_PLL5_BASE, CAMCC_PLL6_BASE, CAMCC_PLL7_BASE, CAMCC_PLL8_BASE, CAMCC_PLL9_BASE,
    };
    for (uint32_t p : plls) {
        *regWord(SM8550_CAM_PA_CAMCC, p + CAMCC_PLL_MODE) = (1U << 31) | 5U;
    }
    const uint32_t cbcrs[] = {
        CAMCC_CORE_AHB_CBCR, CAMCC_GDSC_CLK_CBCR, CAMCC_SLEEP_CLK_CBCR,
        CAMCC_DRV_XO_CBCR, CAMCC_DRV_AHB_CBCR,
        CAMCC_CPAS_AHB_CBCR, CAMCC_CPAS_FAST_AHB_CBCR,
        CAMCC_CAMNOC_AXI_CBCR, CAMCC_CAMNOC_DCD_XO_CBCR, CAMCC_CAMNOC_XO_CBCR,
        CAMCC_CCI0_CBCR, CAMCC_CCI1_CBCR, CAMCC_CCI2_CBCR,
        CAMCC_MCLK1_CBCR, CAMCC_MCLK2_CBCR, CAMCC_MCLK3_CBCR, CAMCC_MCLK4_CBCR,
        CAMCC_CSID_CBCR, CAMCC_CSID_CSIPHY_RX_CBCR,
        CAMCC_IFE_0_CBCR, CAMCC_CPAS_IFE_0_CBCR, CAMCC_IFE_0_FAST_AHB_CBCR,
        CAMCC_IFE_1_CBCR, CAMCC_CPAS_IFE_1_CBCR, CAMCC_IFE_1_FAST_AHB_CBCR,
        CAMCC_IFE_2_CBCR, CAMCC_CPAS_IFE_2_CBCR, CAMCC_IFE_2_FAST_AHB_CBCR,
        CAMCC_IFE_LITE_CBCR, CAMCC_CPAS_IFE_LITE_CBCR,
        CAMCC_IFE_LITE_CSID_CBCR, CAMCC_IFE_LITE_CPHY_RX_CBCR, CAMCC_IFE_LITE_AHB_CBCR,
        CAMCC_SFE_0_CBCR, CAMCC_CPAS_SFE_0_CBCR, CAMCC_SFE_0_FAST_AHB_CBCR,
        CAMCC_SFE_1_CBCR, CAMCC_CPAS_SFE_1_CBCR, CAMCC_SFE_1_FAST_AHB_CBCR,
        CAMCC_BPS_CBCR, CAMCC_CPAS_BPS_CBCR, CAMCC_BPS_AHB_CBCR, CAMCC_BPS_FAST_AHB_CBCR,
        CAMCC_IPE_NPS_CBCR, CAMCC_CPAS_IPE_NPS_CBCR, CAMCC_IPE_PPS_CBCR,
        CAMCC_IPE_NPS_AHB_CBCR, CAMCC_IPE_NPS_FAST_AHB_CBCR, CAMCC_IPE_PPS_FAST_AHB_CBCR,
        CAMCC_ICP_CBCR, CAMCC_ICP_AHB_CBCR, CAMCC_JPEG_CBCR, CAMCC_JPEG_1_CBCR,
        CAMCC_CSI0PHYTIMER_CBCR, CAMCC_CSIPHY0_CBCR,
        CAMCC_CSI1PHYTIMER_CBCR, CAMCC_CSIPHY1_CBCR,
        CAMCC_CSI2PHYTIMER_CBCR, CAMCC_CSIPHY2_CBCR,
        CAMCC_CSI4PHYTIMER_CBCR, CAMCC_CSIPHY4_CBCR,
    };
    for (uint32_t off : cbcrs) {
        *regWord(SM8550_CAM_PA_CAMCC, off) = 1U;
    }

    /* CCI0 & CCI1 */
    const uint64_t cciPas[2] = { SM8550_CAM_PA_CCI0, SM8550_CAM_PA_CCI1 };
    for (uint64_t pa : cciPas) {
        *regWord(pa, CCI2_HW_VERSION) = 0x01020000U;
        *regWord(pa, CCI2_IRQ_STATUS_0) = CCI2_IRQ_RST_DONE_ACK |
            CCI2_IRQ_M0_HALT_ACK | CCI2_IRQ_M1_HALT_ACK |
            CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M1_Q0_REPORT |
            CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M1_RD_DONE;
    }

    /* CSID0..2 & CSID_LITE0..1 */
    const uint64_t csidAll[5] = {
        SM8550_CAM_PA_CSID0, SM8550_CAM_PA_CSID1, SM8550_CAM_PA_CSID2,
        SM8550_CAM_PA_CSID_LITE0, SM8550_CAM_PA_CSID_LITE1,
    };
    for (uint64_t pa : csidAll) {
        *regWord(pa, CSID780_HW_VERSION)     = 0x07080000U;
        *regWord(pa, CSID780_TOP_IRQ_STATUS) = CSID780_TOP_IRQ_RESET_DONE;
    }

    /* RT-CDM0..4 + Embedded CDM inside IPE0 & BPS */
    const uint64_t cdmAll[5] = {
        SM8550_CAM_PA_RT_CDM0, SM8550_CAM_PA_RT_CDM1, SM8550_CAM_PA_RT_CDM2,
        SM8550_CAM_PA_RT_CDM3, SM8550_CAM_PA_RT_CDM4,
    };
    for (uint64_t pa : cdmAll) {
        *regWord(pa, QCOM_CAM_CDM_HW_VERSION)     = QCOM_CAM_CDM_HW_VERSION_2_1;
        *regWord(pa, QCOM_CAM_CDM_IRQ_STATUS(0U)) = QCOM_CAM_CDM_IRQ_RST_DONE;
    }
    *regWord(SM8550_CAM_PA_IPE0, QCOM_CAM_CDM_IRQ_STATUS(0U)) = QCOM_CAM_CDM_IRQ_RST_DONE;
    *regWord(SM8550_CAM_PA_BPS,  QCOM_CAM_CDM_IRQ_STATUS(0U)) = QCOM_CAM_CDM_IRQ_RST_DONE;

    /* VFE0..2 reset done */
    *regWord(SM8550_CAM_PA_VFE0, IFE780_TOP_IRQ_STATUS_0) = 0x80000000U;
    *regWord(SM8550_CAM_PA_VFE1, IFE780_TOP_IRQ_STATUS_0) = 0x80000000U;
    *regWord(SM8550_CAM_PA_VFE2, IFE780_TOP_IRQ_STATUS_0) = 0x80000000U;

    /* ICP CSR FW_INIT_DONE + Version registers */
    *regWord(SM8550_CAM_PA_ICP_CSR, QCOM_CAM_ICP_CSR_GP1_FW_VERSION)   = 0x01000089U;
    *regWord(SM8550_CAM_PA_ICP_CSR, QCOM_CAM_ICP_CSR_GP9_API_VERSION)  = 0x00020001U;
    *regWord(SM8550_CAM_PA_ICP_CSR, QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE) = 1U;

    /* APPS SMMU (70 CBs, 105 SMRs, realistic Xiaomi 13 board layout:
     * CB 3=DPU, CB 6=Video, CB 66=USB M=0 coherent, CB 67/68=TZ/HYP, CB 69=shared bypass!) */
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x000U) = 0x002F0406U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x020U) = 0x4C017E69U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x024U) = 0x60000046U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x028U) = 0x00005111U;
    for (uint32_t i = 0U; i < 105U; i++) {
        *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * i) = 0x00020000U;
    }
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 0U)   = 0x80000801U; /* DPU */
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 0U)   = 3U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 3U)   = 0x0001F300U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 3U)   = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 3U * 0x1000U) = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 3U * 0x1000U + 0x24U) = (1U << 16);
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 102U) = 0x80001940U; /* Iris Video */
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 102U) = 6U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 6U)   = 0x0001F300U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 6U)   = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 6U * 0x1000U) = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 6U * 0x1000U + 0x24U) = (2U << 16);
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 103U) = 0x80001401U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 103U) = 69U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0800U + 4U * 104U) = 0x80000060U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x0C00U + 4U * 104U) = 69U;
    /* High banks: CB 66 = USB M=0 coherent override, CB 67/68 = TZ/HYP owned, CB 69 = shared bypass */
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 66U)  = 0x0001F300U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 66U)  = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 66U * 0x1000U) = 0x0A5F00E0U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 67U)  = 0x00010000U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 68U)  = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1000U + 4U * 69U)  = 0x00010000U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x1800U + 4U * 69U)  = 1U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, 0x80000U + 69U * 0x1000U) = 0U;
}

/* ---- Mock IOKit Memory & Buffer Descriptors ---- */
class FakeMap : public IOMemoryMap {
public:
    FakeMap(void *p, IOByteCount len = 0U) : p_(p), len_(len), refs_(1) {}
    uint64_t getVirtualAddress() const override { return reinterpret_cast<uint64_t>(p_); }
    IOByteCount getLength() const override { return len_; }
    void retain() const override { const_cast<FakeMap *>(this)->refs_++; }
    void release() override {
        if (--refs_ == 0) {
            gMapFrees++;
            delete this;
        }
    }
private:
    void       *p_;
    IOByteCount len_;
    int         refs_;
};

class FakeDevMem : public IODeviceMemory {
public:
    FakeDevMem(uint64_t pa, size_t sz) : pa_(pa), sz_(sz) {}
    IOMemoryMap *map(IOOptionBits) override {
        return new FakeMap(findOrAllocRegion(pa_, sz_), sz_);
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

class FakeBufDesc : public IOBufferMemoryDescriptor {
public:
    FakeBufDesc(size_t bytes, uint64_t pa) : bytes_(bytes), pa_(pa) {
        const size_t align = (bytes_ >= 16384U) ? 16384U : 4096U;
        int rc = posix_memalign(&buf_, align, bytes_);
        assert(rc == 0 && buf_ != nullptr);
        memset(buf_, 0, bytes_);
        if (bytes_ == QCOM_CAM_SMMU_ICP_FW_SIZE) {
            gIcpHfiBuf = static_cast<uint8_t *>(buf_);
        }
        if (bytes_ == QCOM_CAM_ICP_WORK_SLAB_BYTES && gIcpWorkSlabCnt < 4U) {
            gIcpWorkSlabs[gIcpWorkSlabCnt++] = static_cast<uint8_t *>(buf_);
        }
        if (bytes_ == QCOM_CAM_STATS_SLAB_BYTES && gStatsSlabCnt < 16U) {
            gStatsSlabs[gStatsSlabCnt++] = static_cast<uint8_t *>(buf_);
        }
        gDmaAllocs++;
    }
    ~FakeBufDesc() override {
        if (buf_ == gIcpHfiBuf) gIcpHfiBuf = nullptr;
        for (uint32_t i = 0U; i < gIcpWorkSlabCnt; i++) {
            if (gIcpWorkSlabs[i] == buf_) gIcpWorkSlabs[i] = nullptr;
        }
        for (uint32_t i = 0U; i < gStatsSlabCnt; i++) {
            if (gStatsSlabs[i] == buf_) gStatsSlabs[i] = nullptr;
        }
        free(buf_);
        gDmaFrees++;
    }
    IOReturn prepare() override { return kIOReturnSuccess; }
    void complete() override {}
    addr64_t getPhysicalSegment(IOByteCount, IOByteCount *length, IOOptionBits) override {
        if (length) *length = bytes_;
        return pa_;
    }
    IOMemoryMap *createMappingInTask(task_t, uint64_t, IOOptionBits mapOpts) override {
        if (bytes_ == QCOM_CAM_SMMU_ICP_FW_SIZE) {
            gIcpHfiMapOpts = mapOpts;
        }
        return new FakeMap(buf_, bytes_);
    }
    void release() override { delete this; }
private:
    size_t   bytes_;
    uint64_t pa_;
    void    *buf_ = nullptr;
};

IOBufferMemoryDescriptor *IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
    task_t, IOOptionBits allocOpts, size_t capacity, uint64_t physicalMask)
{
    assert(physicalMask == 0x0000000FFFFFF000ULL ||
           physicalMask == 0x000000FFFFFFF000ULL ||
           physicalMask == 0x000000FFFFFFFF00ULL);
    assert((capacity & 4095U) == 0U && capacity >= 4096U);
    if (capacity == QCOM_CAM_SMMU_ICP_FW_SIZE) {
        gIcpHfiAllocOpts = allocOpts;
    }
    static std::atomic<uint64_t> nextPa{ 0x0000000240000000ULL };
    const uint64_t stride = (capacity <= 4096U) ? 0x10000ULL
                                                : ((capacity + 0xFFFFFULL) & ~0xFFFFFULL);
    const uint64_t pa = nextPa.fetch_add(stride, std::memory_order_relaxed);
    return new FakeBufDesc(capacity, pa);
}

/* Hardware-accurate MMIO write side-effect emulator (QCOM_CAM_HOST_STUB ONLY!) */
extern "C" void qcom_cam_host_mmio_write_hook(uint32_t region, uint32_t off, uint32_t val)
{
    if (region == QCOM_CAM_REG_CPAS_TOP) {
        if (off == SM8550_CPAS_TOP_QCHANNEL_CTRL) {
            if (uint32_t *st = regWord(SM8550_CAM_PA_CPAS_TOP, SM8550_CPAS_TOP_QCHANNEL_STATUS)) {
                *st = val & 1U;
            }
        }
        return;
    }
    if (region == QCOM_CAM_REG_APPS_SMMU) {
        /* Emulate ARM SMMUv2 W1C semantics on CB_FSR (+0x58 inside every context bank page). */
        if (off >= 0x80000U && (off & 0xFFFU) == QCOM_CAM_SMMU_CB_FSR && val != 0U) {
            if (uint32_t *fsr = regWord(SM8550_CAM_PA_APPS_SMMU, off)) *fsr = 0U;
        }
        return;
    }
    if (region == QCOM_CAM_REG_ICP_CIRQ) {
        if (off == QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD && val == QCOM_CAM_ICP_OB_IRQ_CMD_CLEAR) {
            std::lock_guard<std::mutex> lk(gMockIcpMtx);
            uint32_t *st  = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS);
            uint32_t *clr = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CLEAR);
            if (st && clr) *st &= ~(*clr);
            if (uint32_t *cmd = regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD)) *cmd = 0U;
            return;
        }
        if (off == QCOM_CAM_ICP_CIRQ_HOST2ICP_SET && (val & 1U) != 0U) {
            mockIcpPumpControlCmds();
            return;
        }
    } else if (region >= QCOM_CAM_REG_VFE0 && region <= QCOM_CAM_REG_VFE2) {
        uint64_t pa = 0ULL;
        uint32_t sz = 0U;
        if (qcom_cam_hw_region_info(region, &pa, &sz) == 0) {
            if (off == IFE780_GLOBAL_RESET_CMD && val == IFE780_GLOBAL_RESET_ALL) {
                if (uint32_t *st = regWord(pa, IFE780_TOP_IRQ_STATUS_0)) *st = 0x80000000U;
            } else if (off == IFE780_BUS_IRQ_CMD && val == 1U) {
                if (uint32_t *s0 = regWord(pa, IFE780_BUS_IRQ_STATUS_0)) {
                    if (uint32_t *c0 = regWord(pa, IFE780_BUS_IRQ_CLEAR_0)) *s0 &= ~(*c0);
                }
                if (uint32_t *s1 = regWord(pa, IFE780_BUS_IRQ_STATUS_1)) {
                    if (uint32_t *c1 = regWord(pa, IFE780_BUS_IRQ_CLEAR_1)) *s1 &= ~(*c1);
                }
                if (uint32_t *cmd = regWord(pa, IFE780_BUS_IRQ_CMD)) *cmd = 0U;
            }
        }
    } else if ((region >= QCOM_CAM_REG_RT_CDM0 && region <= QCOM_CAM_REG_RT_CDM4) ||
               region == QCOM_CAM_REG_IPE0 || region == QCOM_CAM_REG_BPS) {
        if (off == QCOM_CAM_CDM_RST_CMD) {
            uint64_t pa = 0ULL;
            uint32_t sz = 0U;
            if (qcom_cam_hw_region_info(region, &pa, &sz) == 0) {
                if (uint32_t *st = regWord(pa, QCOM_CAM_CDM_IRQ_STATUS(0U))) *st |= QCOM_CAM_CDM_IRQ_RST_DONE;
            }
        }
    }
}

/* ---- XNU Lock, Delay, Thread & SPI Stubs ---- */
void IOLog(const char *, ...) {}

void IODelay(uint32_t)
{
    mockRefreshStickyHwBits();
    mockIcpPumpControlCmds();
}
void IOSleep(uint32_t)
{
    mockRefreshStickyHwBits();
    mockIcpPumpControlCmds();
}
void *IOMallocData(size_t sz) { return calloc(1U, sz); }
void  IOFreeData(void *p, size_t) { free(p); }
void *IOMalloc(size_t sz) { return calloc(1U, sz); }
void  IOFree(void *p, size_t) { free(p); }

IOLock *IOLockAlloc(void) { gLockAllocs++; return new IOLock(); }
void    IOLockFree(IOLock *lk) { gLockFrees++; delete lk; }
void    IOLockLock(IOLock *lk) { lk->mtx.lock(); }
void    IOLockUnlock(IOLock *lk) { lk->mtx.unlock(); }

IOSimpleLock *IOSimpleLockAlloc(void) { gSimpleLockAllocs++; return new IOSimpleLock(); }
void          IOSimpleLockFree(IOSimpleLock *lk) { gSimpleLockFrees++; delete lk; }
void          IOSimpleLockLock(IOSimpleLock *lk) { lk->mtx.lock(); }
void          IOSimpleLockUnlock(IOSimpleLock *lk) { lk->mtx.unlock(); }
IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *lk) { lk->mtx.lock(); return 0; }
void          IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *lk, IOInterruptState) { lk->mtx.unlock(); }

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
    if (gMainSlot.waitEv == ev && ev != nullptr) gMainSlot.woken = true;
    for (int i = 0; i < gWorkerCount; i++) {
        if (gWorkerSlots[i].waitEv == ev && ev != nullptr) gWorkerSlots[i].woken = true;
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
        if (gWorkerSlots[i].th.joinable()) gWorkerSlots[i].th.join();
    }
}

static void freeAllHostRegions()
{
    for (int i = 0; i < gRegionCnt; i++) {
        free(gRegions[i].buf);
        gRegions[i].buf = nullptr;
    }
    gRegionCnt = 0;
}

extern "C" bool sm8550_apps_smmu_lock(void) { gSmmuLockCnt++; return true; }
extern "C" void sm8550_apps_smmu_unlock(void) { gSmmuUnlockCnt++; }

extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *ctx,
                                 uint32_t *out_intid, uint64_t *out_flags)
{
    assert(intid >= 32U && intid < 1024U && handler != nullptr);
    gIrqHandlers[intid] = handler;
    gIrqCtx[intid]      = ctx;
    gIrqEdge[intid]     = edge;
    gIrqMasked[intid]   = false;
    if (out_intid) *out_intid = intid;
    if (out_flags) *out_flags = 0U;
    gIrqAttachedCnt++;
    return 0;
}

extern "C" int armcpu_spi_mask(uint32_t intid, bool masked)
{
    assert(intid >= 32U && intid < 1024U);
    gIrqMasked[intid] = masked;
    if (masked) gIrqMaskCalls++;
    else gIrqUnmaskCalls++;
    return 0;
}

/* Helper: fire CSID SOF (19.2 MHz QTimer latch) + VFE BUS_WR IRQ cleanly */
static inline void mockFireCsidSof(uint32_t csid_spi, uint64_t csid_pa, uint64_t qtimer_ticks)
{
    const uint64_t prev_ticks = (qtimer_ticks > 640000ULL) ? (qtimer_ticks - 640000ULL) : 0ULL;
    *regWord(csid_pa, CSID780_IPP_IRQ_STATUS)                     = CSID780_PATH_IRQ_SOF | CSID780_PATH_IRQ_RUP_DONE;
    *regWord(csid_pa, CSID780_PXL_TS_CURR0_SOF(CSID780_IPP_BASE)) = static_cast<uint32_t>(qtimer_ticks & 0xFFFFFFFFULL);
    *regWord(csid_pa, CSID780_PXL_TS_CURR1_SOF(CSID780_IPP_BASE)) = static_cast<uint32_t>(qtimer_ticks >> 32);
    *regWord(csid_pa, CSID780_PXL_TS_PREV0_SOF(CSID780_IPP_BASE)) = static_cast<uint32_t>(prev_ticks & 0xFFFFFFFFULL);
    *regWord(csid_pa, CSID780_PXL_TS_PREV1_SOF(CSID780_IPP_BASE)) = static_cast<uint32_t>(prev_ticks >> 32);
    const uint32_t intid = 32U + csid_spi;
    assert(gIrqHandlers[intid] != nullptr);
    gIrqHandlers[intid](gIrqCtx[intid]);
    *regWord(csid_pa, CSID780_IPP_IRQ_STATUS)                     = 0U;
}

static inline void mockFireVfeBusIrq(uint32_t vfe_spi, uint64_t vfe_pa, uint32_t comp_grp_mask)
{
    *regWord(vfe_pa, IFE780_BUS_IRQ_STATUS_0) = (comp_grp_mask << 1);
    const uint32_t intid = 32U + vfe_spi;
    assert(gIrqHandlers[intid] != nullptr);
    gIrqHandlers[intid](gIrqCtx[intid]);
    mockRefreshStickyHwBits();
}

/* Populate active stream stats slabs with valid AEC_BE, AWB_BG, CAF10, LTM_DC, and 50 Hz RS16 flicker! */
static inline void mockPopulateHwStats50Hz(QcomCamSensorId sensor_id, QcomCamModeId mode_id, uint64_t sof_ticks)
{
    const QcomCamSensorModeDesc *m = qcom_cam_sensor_mode_desc(sensor_id, mode_id);
    assert(m != nullptr);
    const uint32_t quad_h = m->raw_height / 2U;
    uint32_t rgn_h_quad = (quad_h + 255U) / 256U;
    if (rgn_h_quad < 2U) rgn_h_quad = 2U;
    if ((rgn_h_quad & 1U) != 0U) rgn_h_quad++;
    if (rgn_h_quad > 32U) rgn_h_quad = 32U;
    uint32_t v_num = quad_h / rgn_h_quad;
    if (v_num > 256U) v_num = 256U;
    const uint32_t rgn_h = rgn_h_quad * 2U; /* Sensor lines per RS Bayer-quad bin */
    const uint32_t rgn_w = (m->raw_width / 2U) / IFE780_RS16_MAX_H_NUM;
    const uint64_t sof_ns = qcom_cam_csid_qtimer_to_ns(sof_ticks);
    const uint64_t line_ns = (m->pixel_clk_hz > 0ULL)
                                 ? ((static_cast<uint64_t>(m->line_length_pclk) * 1000000000ULL) / m->pixel_clk_hz)
                                 : 5000ULL;
    const int16_t *sin_lut = qcom_cam_ife780_afd_sin_q10_lut();
    const uint16_t px_cnt  = static_cast<uint16_t>((rgn_w * rgn_h) > 65535U ? 4096U : (rgn_w * rgn_h));

    for (uint32_t si = 0U; si < gStatsSlabCnt; si++) {
        uint8_t *slab = gStatsSlabs[si];
        if (!slab) continue;

        /* 1. AEC_BE (16x16 x 24 B): mid-level neutral luma */
        uint8_t *be = slab + QCOM_CAM_STATS_OFF_AEC_BE;
        for (uint32_t i = 0U; i < 256U; i++) {
            uint32_t *w = reinterpret_cast<uint32_t *>(be + i * 24U);
            w[0] = 64000U; w[1] = 64000U; w[2] = 64000U; w[3] = 64000U;
            w[4] = 256U;   w[5] = 256U;
        }
        /* 2. AWB_BG (64x48 x 24 B): warm-neutral scene */
        uint8_t *bg = slab + QCOM_CAM_STATS_OFF_AWB_BG;
        for (uint32_t i = 0U; i < 64U * 48U; i++) {
            uint32_t *w = reinterpret_cast<uint32_t *>(bg + i * 24U);
            w[0] = 36000U; w[1] = 32000U; w[2] = 28000U; w[3] = 32000U;
            w[4] = 128U;   w[5] = 128U;
        }
        /* 3. CAF10 (16x12 x 32 B): crisp sharpness contrast */
        uint8_t *caf = slab + QCOM_CAM_STATS_OFF_CAF10;
        for (uint32_t i = 0U; i < 16U * 12U; i++) {
            uint32_t *w = reinterpret_cast<uint32_t *>(caf + i * 32U);
            w[0] = 50000U; w[1] = 12000U; w[2] = 50000U; w[3] = 12000U;
            w[4] = 8000U;  w[5] = 4000U;  w[6] = 256U;   w[7] = 0U;
        }
        /* 4. LTM_DC (15x13 x 4 B) */
        auto *ltm = reinterpret_cast<uint32_t *>(slab + QCOM_CAM_STATS_OFF_LTM_DC);
        for (uint32_t i = 0U; i < 195U; i++) ltm[i] = 1200U;

        /* 5. RS16 (8 x v_num x QcomCamIfe780Rs16Word): exact physical 50 Hz (100 Hz light wave) */
        auto *rs = reinterpret_cast<QcomCamIfe780Rs16Word *>(slab + QCOM_CAM_STATS_OFF_RS16);
        const uint64_t period_ns = 10000000ULL; /* 100 Hz = 10 ms period (50 Hz mains) */
        for (uint32_t v = 0U; v < v_num; v++) {
            const uint64_t t_ns = sof_ns + static_cast<uint64_t>(v) * static_cast<uint64_t>(rgn_h) * line_ns;
            const uint32_t phi  = static_cast<uint32_t>(((t_ns % period_ns) * 720ULL) / period_ns);
            const int32_t base_luma = 120;
            const int32_t mod = (base_luma * static_cast<int32_t>(sin_lut[phi])) / (5 * 1024);
            const int32_t luma = base_luma + mod;
            const uint16_t rsum = static_cast<uint16_t>((static_cast<uint32_t>(luma) * static_cast<uint32_t>(px_cnt)) >> 8);
            for (uint32_t h = 0U; h < IFE780_RS16_MAX_H_NUM; h++) {
                rs[v * IFE780_RS16_MAX_H_NUM + h].row_sum     = rsum;
                rs[v * IFE780_RS16_MAX_H_NUM + h].pixel_count = px_cnt;
            }
        }
    }
}

#endif /* TITAN780_HOST_MOCK_H */
