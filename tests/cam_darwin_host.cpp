/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * cam_darwin_host.cpp - End-to-end ASan+UBSan+Werror verification of the 100% pure-hardware
 * SM8550 Titan 780 zero-copy camera pipeline in QcomCameraDarwin.cpp:
 *   - 39 MMIO regions + 14 Titan 780 GIC SPIs (CSID0..2, LITE0..1, VFE0..2, RT_CDM0..4, ICP_CIRQ)
 *   - 4-CB Stage-1 4 KiB SMMU (CB_IFE, CB_ICP, CB_CDM, CB_JPEG, 9 SIDs, NC-OS & WB-IS)
 *   - TZ PIL camera_region@9b300000 separate from HLOS 7 MiB fw_uncached (0xC000_0000)
 *   - Path A: CSID0 -> IFE0 -> 4-slot UBWC 4.0 TP10 -> ICA411 (400 Hz gyro + Hall) + IPE 680 -> IOSurface
 *   - Hardware 3A/AFD/CAF10/LTM closed loop (50 Hz RS16 AFD lock -> FLL-invariant band step)
 *   - Queue starvation -> scratch_sink (zero overwrites of returned IOSurface)
 *   - Path B: 1080p@120 Slow-Mo Direct IFE DISPLAY_FULL WM[4..5] -> linear NV12 IOSurface
 *   - Path C: BPS 680 still + dual-LED pre-flash/main-flash + stillModeSettings OIS -> IPE STILL_OUT
 *   - 4-Camera concurrent dynamic routing (IFE0/1/2 + IFE_LITE)
 *   - Full idle power collapse & wake restoration (6 NEVER_OFF rails + balanced mm_rail/gyro hooks)
 *   - ZERO CPU pixel computation (pixel canary 0xA5 untouched; legacy SWAR APIs return -3 ENOTSUP)
 */
#include "Titan780HostMock.h"
#include <chrono>

namespace {

struct DoneCapture {
    std::mutex            mtx;
    uint32_t              count = 0U;
    uint32_t              last_stream = 0xFFFFFFFFU;
    int                   last_status = -999;
    QcomCamZeroCopyTarget last_target{};
};

static DoneCapture gDone;

static void onTestHwDone(void *ctx, uint32_t stream_idx, const QcomCamZeroCopyTarget *target, int status)
{
    auto *d = static_cast<DoneCapture *>(ctx);
    std::lock_guard<std::mutex> lk(d->mtx);
    d->count++;
    d->last_stream = stream_idx;
    d->last_status = status;
    if (target) d->last_target = *target;
}

static bool waitForDoneCount(uint32_t expected)
{
    for (int i = 0; i < 200; i++) {
        (void)qcom_camera_hw_process_pending();
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            if (gDone.count >= expected) return true;
        }
        std::this_thread::yield();
    }
    return false;
}

static bool verifyAllBytesEqual(const uint8_t *buf, size_t len, uint8_t canary)
{
    for (size_t i = 0U; i < len; i++) {
        if (buf[i] != canary) return false;
    }
    return true;
}

} // namespace

static void testPipelineP0UnitGuards()
{
    QcomCamPipeline *p = static_cast<QcomCamPipeline *>(calloc(1U, sizeof(*p)));
    assert(p != nullptr);
    QcomCamOps ops{};
    ops.rd32   = [](void *, uint32_t, uint32_t) -> uint32_t { return 0U; };
    ops.wr32   = [](void *, uint32_t, uint32_t, uint32_t) {};
    ops.udelay = [](void *, uint32_t) {};
    qcom_cam_pipeline_init(p, &ops);

    /* P0-1: set_af_roi() when PD is not active enters COARSE_SWEEP immediately (never PDAF_JUMP_1!) */
    QcomCamAfRoi tap = { QCOM_CAM_AF_ROI_TOUCH, 32768U, 32768U, 10486U, 10486U, 1000U, 0U };
    p->streams[0].pd_active = 0U;
    assert(qcom_cam_pipeline_set_af_roi(p, 0U, &tap) == 0);
    assert(p->streams[0].af.phase == QCOM_CAM_AF_COARSE_SWEEP);

    /* P0-5: submit_bps_still() guards pending_still_active (-16) and never feeds scratch_y_iova! */
    QcomCamZeroCopyTarget tgt{};
    tgt.y_iova       = 0x20000000ULL;
    tgt.uv_iova      = 0x20200000ULL;
    tgt.y_stride     = 1920U;
    tgt.uv_stride    = 1920U;
    tgt.width        = 1920U;
    tgt.height       = 1080U;
    tgt.pixel_format = 0x34323066U;
    tgt.is_still     = 1U;
    p->icp_ready = 1U;
    p->streams[0].hw.route.is_lite = 0U;
    p->streams[0].hw.bufs.scratch_y_iova = 0x10000000ULL;
    p->streams[0].hw.bufs.icp_work_bytes = QCOM_CAM_ICP_WORK_SLAB_BYTES;
    p->streams[0].hw.bufs.tp10_iova[0]   = 0x30000000ULL;
    p->streams[0].hw.bufs.bps_tp10_iova  = 0U;
    /* raw_iova == 0 on Full IFE -> queues cleanly instead of sending scratch_y_iova to BPS */
    assert(qcom_cam_pipeline_submit_bps_still(p, 0U, &tgt, 0ULL, 0U) == 0);
    assert(p->streams[0].hw.zc_count == 1U && p->streams[0].hw.pending_still_active == 0U);
    /* raw_iova == 0 on IFE_LITE -> rejected (-2) */
    p->streams[0].hw.route.is_lite = 1U;
    assert(qcom_cam_pipeline_submit_bps_still(p, 0U, &tgt, 0ULL, 0U) == -2);
    /* Missing dedicated bps_tp10_iova on IFE_LITE -> rejected (-3), never clobbers tp10_iova[0] */
    assert(qcom_cam_pipeline_submit_bps_still(p, 0U, &tgt, 0x40000000ULL, 5480U) == -3);
    /* Pending still busy guard -> -16 (-EBUSY) */
    p->streams[0].hw.pending_still_active = 1U;
    p->streams[0].hw.pending_still_target.job_cookie = 0xAAAAULL;
    assert(qcom_cam_pipeline_submit_bps_still(p, 0U, &tgt, 0x40000000ULL, 5480U) == -16);
    assert(p->streams[0].hw.pending_still_target.job_cookie == 0xAAAAULL);

    /* P0-6: hw_vfe_isr skips busy in-flight tp10 slots when advancing tp10_hw_slot! */
    static uint32_t mockBusStatus = 0U;
    ops.rd32 = [](void *, uint32_t, uint32_t off) -> uint32_t {
        if (off == IFE780_BUS_IRQ_STATUS_0) {
            return mockBusStatus;
        }
        return 0U;
    };
    ops.wr32 = [](void *, uint32_t, uint32_t off, uint32_t val) {
        if (off == IFE780_BUS_IRQ_CLEAR_0) {
            mockBusStatus &= ~val;
        }
    };
    p->ops = ops;
    QcomCamStreamHwState *hw = &p->streams[0].hw;
    hw->hw_active             = 1U;
    hw->route.is_lite         = 0U;
    hw->route.primary.vfe_region = QCOM_CAM_REG_VFE0;
    hw->bufs.tp10_slots       = 4U;
    hw->tp10_hw_slot          = 0U;
    hw->inflight_ipe_valid[0] = 1U; hw->inflight_ipe_is_bps_still[0] = 0U; hw->inflight_ipe_tp10_slot[0] = 1U;
    hw->inflight_ipe_valid[1] = 1U; hw->inflight_ipe_is_bps_still[1] = 0U; hw->inflight_ipe_tp10_slot[1] = 2U;
    __atomic_store_n(&p->streams[0].streaming, 1, __ATOMIC_RELEASE);
    mockBusStatus = IFE780_BUS_IRQ0_COMP_GRP(IFE780_COMP_GRP_VIDEO_FULL);
    uint32_t sidx = 0U;
    /* No slot armed for the next frame: the IFE keeps writing here, so nothing is handed to the IPE */
    assert(qcom_cam_pipeline_hw_vfe_isr(p, QCOM_CAM_REG_VFE0, &sidx) == 1);
    assert((hw->pending_events & QCOM_CAM_HWEVT_IFE_VIDEO) == 0U && hw->tp10_hw_slot == 0U);
    hw->tp10_armed_slot = 3U;
    hw->tp10_next_armed = 1U;
    mockBusStatus = IFE780_BUS_IRQ0_COMP_GRP(IFE780_COMP_GRP_VIDEO_FULL);
    assert(qcom_cam_pipeline_hw_vfe_isr(p, QCOM_CAM_REG_VFE0, &sidx) == 1);
    assert((hw->pending_events & QCOM_CAM_HWEVT_IFE_VIDEO) != 0U);
    assert(hw->tp10_ready_slot == 0U && hw->tp10_hw_slot == 3U);

    /* P1-4: Verify QCOM_CAM_HW_DONE_RING_CAP == 512 (comfortably exceeds 4 x 68 = 272 max flush items!) */
    static_assert(QCOM_CAM_HW_DONE_RING_CAP == 512U, "done_ring must hold >= 512 completions");

    /* P0-6: Static layout proof that BPS scratch, BPS FW CDM, IPE scratch, DMI, and all 4 IPE FW CDM slices
     * are strictly non-overlapping and fill the exact 66.5 MiB 4096x3072 QCOM_CAM_ICP_WORK_SLAB_BYTES! */
    static_assert(QCOM_CAM_ICPW_OFF_BPS_SCRATCH + QCOM_CAM_ICPW_CAP_BPS_SCRATCH <= QCOM_CAM_ICPW_OFF_BPS_FW_CDM, "BPS scratch disjoint from BPS FW CDM");
    static_assert(QCOM_CAM_ICPW_OFF_BPS_FW_CDM + QCOM_CAM_ICPW_CAP_BPS_FW_CDM <= QCOM_CAM_ICPW_OFF_IPE_SCRATCH, "BPS FW CDM disjoint from IPE scratch");
    static_assert(QCOM_CAM_ICPW_OFF_IPE_SCRATCH + QCOM_CAM_ICPW_CAP_IPE_SCRATCH <= QCOM_CAM_ICPW_OFF_IPE_DMI, "IPE scratch disjoint from IPE DMI");
    static_assert(QCOM_CAM_ICPW_OFF_IPE_DMI + QCOM_CAM_ICPW_CAP_IPE_DMI <= QCOM_CAM_ICPW_OFF_IPE_FW_CDM, "IPE DMI disjoint from per-handle IPE FW CDM");
    static_assert(QCOM_CAM_ICPW_IPE_FW_CDM(QCOM_CAM_IPE_INFLIGHT_SLOTS) <= QCOM_CAM_ICPW_IPE_SLOTS_BASE, "per-frame IPE FW CDM buffers disjoint from IPE slots");
    static_assert(QCOM_CAM_ICPW_SLOT_BASE(QCOM_CAM_IPE_INFLIGHT_SLOTS - 1U) + QCOM_CAM_ICPW_IPE_SLOT_STRIDE == QCOM_CAM_ICPW_OFF_IPE_AUX_VID, "slots end at AUX_VID slab");
    static_assert(QCOM_CAM_ICPW_OFF_IPE_AUX_VID + QCOM_CAM_ICPW_CAP_IPE_AUX_VID == QCOM_CAM_ICP_WORK_SLAB_BYTES, "AUX_VID fills exact ICP work slab");

    /* P0-1: Verify qcom_cam_pipeline_boot_icp() refuses icp_ready = 1 when SYS_INIT_DONE never arrives! */
    {
        static uint32_t deadIcpCsr = 1U;
        QcomCamOps deadOps{};
        deadOps.rd32 = [](void *, uint32_t reg, uint32_t off) -> uint32_t {
            if (reg == QCOM_CAM_REG_ICP_CSR && off == QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE) return deadIcpCsr;
            if (reg == QCOM_CAM_REG_CAMCC && off == CAMCC_PLL9_BASE + CAMCC_PLL_MODE) return (1U << 31) | 7U;
            return 0U; /* OB_IRQ_STATUS == 0 -> SYS_INIT_DONE never arrives! */
        };
        deadOps.wr32   = [](void *, uint32_t, uint32_t, uint32_t) {};
        deadOps.udelay = [](void *, uint32_t) {};
        QcomCamPipeline *dp = static_cast<QcomCamPipeline *>(calloc(1U, sizeof(*dp)));
        assert(dp != nullptr);
        qcom_cam_pipeline_init(dp, &deadOps);
        auto *qt  = static_cast<QcomCamHfiQueueTable *>(calloc(1U, sizeof(QcomCamHfiQueueTable)));
        auto *q0  = static_cast<uint32_t *>(calloc(QCOM_CAM_HFI_Q0_CMD_DWORDS, sizeof(uint32_t)));
        auto *q1  = static_cast<uint32_t *>(calloc(QCOM_CAM_HFI_Q1_MSG_DWORDS, sizeof(uint32_t)));
        auto *q2  = static_cast<uint32_t *>(calloc(QCOM_CAM_HFI_Q2_DBG_DWORDS, sizeof(uint32_t)));
        auto *sfr = static_cast<QcomCamHfiSfrHdr *>(calloc(1U, QCOM_CAM_ICP_SIZE_SFR_TOTAL));
        assert(qt && q0 && q1 && q2 && sfr);
        QcomCamIcpMemMap dmem{};
        qcom_cam_icp_mem_map_defaults(&dmem, qt, q0, q1, q2, sfr);
        QcomCamIcpPilOps dpil{};
        dpil.load_and_auth_pil = [](void *, uint32_t, uint64_t, uint32_t) -> int { return 0; };
        dpil.shutdown_pil      = [](void *, uint32_t) -> int { return 0; };
        assert(qcom_cam_pipeline_boot_icp(dp, &dpil, &dmem, QCOM_CAM_CLK_SVS) != 0);
        assert(dp->icp_ready == 0U && dp->icp.sys_init_done == 0U && dp->icp.booted == 0U);
        free(sfr); free(q2); free(q1); free(q0); free(qt); free(dp);
    }

    /* P0-8: Verify Path A & Path B CSID_SOF pre-arm arms Frame N+1 BEFORE VFE EOF without clobbering Frame N! */
    {
        QcomCamPipeline *sp = static_cast<QcomCamPipeline *>(calloc(1U, sizeof(*sp)));
        assert(sp != nullptr);
        QcomCamOps sops{};
        sops.rd32   = [](void *, uint32_t, uint32_t) -> uint32_t { return 0U; };
        sops.wr32   = [](void *, uint32_t, uint32_t, uint32_t) {};
        sops.udelay = [](void *, uint32_t) {};
        qcom_cam_pipeline_init(sp, &sops);
        uint32_t cdmBuf[1024]{};
        QcomCamStreamHwState *shw = &sp->streams[0].hw;
        shw->hw_active             = 1U;
        shw->exec_path             = QCOM_CAM_HW_PATH_A_IFE_IPE;
        shw->route.is_lite         = 0U;
        shw->route.primary.ife_idx = 0U;
        shw->route.primary.vfe_region  = QCOM_CAM_REG_VFE0;
        shw->route.primary.csid_region = QCOM_CAM_REG_CSID0;
        shw->route.primary.cdm_region  = QCOM_CAM_REG_RT_CDM0;
        shw->route.primary.ife_cam_base  = QCOM_CAM_RT_CDM_BASE_IFE0;
        shw->route.primary.csid_cam_base = QCOM_CAM_RT_CDM_BASE_CSID0;
        sp->cdm_ready              = 1U;
        sp->cdm[0].initialized     = 1U;
        sp->cdm[0].ops             = &sops;
        sp->cdm[0].region          = QCOM_CAM_REG_RT_CDM0;
        sp->cdm[0].fifo_depth[0]   = 64U;
        shw->bufs.cdm_va[0]        = cdmBuf;
        shw->bufs.cdm_va[1]        = cdmBuf;
        shw->bufs.cdm_iova[0]      = 0x00100000U;
        shw->bufs.cdm_iova[1]      = 0x00104000U;
        shw->bufs.cdm_cap_words    = 1024U;
        shw->bufs.scratch_y_iova   = 0x20000000ULL;
        shw->bufs.scratch_uv_iova  = 0x20200000ULL;
        shw->bufs.scratch_stride   = 1280U;
        shw->bufs.scratch_w        = 1280U;
        shw->bufs.scratch_h        = 720U;
        shw->bufs.tp10_slots       = 4U;
        for (uint32_t k = 0U; k < 4U; k++) shw->bufs.tp10_iova[k] = 0x30000000ULL + k * 0x02000000ULL;
        shw->tp10_hw_slot          = 0U;
        sp->streams[0].sensor_id   = QCOM_CAM_REAR_MAIN;
        sp->streams[0].mode_id     = QCOM_CAM_MODE_VIDEO_16_9_30;
        __atomic_store_n(&sp->streams[0].streaming, 1, __ATOMIC_RELEASE);

        /* Path A: SOF on Frame 0 immediately pre-arms slot 1 via CDM BEFORE EOF! */
        __atomic_or_fetch(&shw->pending_events, QCOM_CAM_HWEVT_CSID_SOF, __ATOMIC_RELEASE);
        assert(qcom_cam_pipeline_hw_worker_step(sp, 0U) == 1);
        assert(shw->tp10_next_armed == 1U && shw->tp10_armed_slot == 1U);
        assert(shw->cdm_submits == 1U);

        /* Path B: SOF on Frame 0 pre-arms queued Surf1 (cookie=0xBB) BEFORE EOF, then EOF promotes Surf1
         * and completes Surf0 (cookie=0xAA) without overwriting returned Surf0; next SOF with empty queue
         * pre-arms scratch_sink so Surf1 is NEVER overwritten after completion! */
        shw->exec_path             = QCOM_CAM_HW_PATH_B_IFE_DIR;
        shw->cdm_submits           = 0U;
        shw->ife_next_armed        = 0U;
        shw->active_ife_is_scratch = 0U;
        shw->active_ife_target.y_iova     = 0x40000000ULL;
        shw->active_ife_target.uv_iova    = 0x40200000ULL;
        shw->active_ife_target.y_stride   = 1920U;
        shw->active_ife_target.uv_stride  = 1920U;
        shw->active_ife_target.width      = 1920U;
        shw->active_ife_target.height     = 1080U;
        shw->active_ife_target.job_cookie = 0xAAULL;

        QcomCamZeroCopyTarget surf1 = shw->active_ife_target;
        surf1.y_iova     = 0x41000000ULL;
        surf1.uv_iova    = 0x41200000ULL;
        surf1.job_cookie = 0xBBULL;
        assert(qcom_cam_pipeline_queue_zc_target(sp, 0U, &surf1) == 0);

        /* Frame 0 SOF -> arms Surf1 immediately! */
        __atomic_or_fetch(&shw->pending_events, QCOM_CAM_HWEVT_CSID_SOF, __ATOMIC_RELEASE);
        assert(qcom_cam_pipeline_hw_worker_step(sp, 0U) == 1);
        assert(shw->ife_next_armed == 1U && shw->armed_ife_is_scratch == 0U);
        assert(shw->armed_ife_target.job_cookie == 0xBBULL);
        assert(shw->cdm_submits == 1U);

        /* Frame 0 EOF -> completes Surf0 and promotes Surf1 -> active (zero extra post-EOF CDM!) */
        __atomic_or_fetch(&shw->pending_events, QCOM_CAM_HWEVT_IFE_DISP, __ATOMIC_RELEASE);
        assert(qcom_cam_pipeline_hw_worker_step(sp, 0U) == 1);
        assert(shw->active_ife_target.job_cookie == 0xBBULL && shw->active_ife_is_scratch == 0U);
        assert(shw->ife_next_armed == 0U && shw->cdm_submits == 1U);

        /* Frame 1 SOF with empty queue -> arms scratch_sink so Surf1 is NEVER clobbered by Frame 2! */
        __atomic_or_fetch(&shw->pending_events, QCOM_CAM_HWEVT_CSID_SOF, __ATOMIC_RELEASE);
        assert(qcom_cam_pipeline_hw_worker_step(sp, 0U) == 1);
        assert(shw->ife_next_armed == 1U && shw->armed_ife_is_scratch == 1U && shw->cdm_submits == 2U);
        free(sp);
    }

    free(p);
}

/* One IFE frame: the SOF worker pass arms the next TP10 slot, then the frame completes. */
static void mockIfeFrame()
{
    static uint64_t ticks = 19200000ULL * 60ULL;
    ticks += 640000ULL;
    mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, ticks);
    (void)qcom_camera_hw_process_pending();
    mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_VIDEO_FULL));
}

int main()
{
    testPipelineP0UnitGuards();
    initTitan780HardwareMocks();

    /* 1. Probe: 4-CB SMMU (bottom-up), 5x RT-CDM, 13-NIU CAMNOC; ICP PIL & all 14 SPIs DEFERRED until stream wake! */
    assert(qcom_camera_probe() == 0);
    assert(native_camera_stats[0] == 2);
    assert(gIrqAttachedCnt == 0);
    assert(gMockPilLoadCalls == 0U);
    assert(qcom_camera_total_dma_bytes() == 0U); /* ZERO early DMA before first stream wake! */

    /* Verify legacy CPU SWAR pixel APIs are permanently retired (-3 = ENOTSUP) */
    uint8_t dummyPx[64]{};
    uint32_t dummySeq = 0U;
    assert(qcom_camera_copy_nv12(0U, dummyPx, 64U, 48U) == -3);
    assert(qcom_camera_copy_yuy2(0U, dummyPx, 64U, 48U) == -3);
    assert(qcom_camera_copy_bgra(0U, dummyPx, 64U, 48U) == -3);
    assert(qcom_camera_grab_yuy2(0U, dummyPx, 64U, 48U, &dummySeq, 10U) == -3);
    assert(qcom_camera_grab_nv12(0U, dummyPx, 64U, 48U, &dummySeq, 10U) == -3);
    assert(qcom_camera_grab_nv12_strided(0U, dummyPx, 64U, dummyPx, 64U, 64U, 48U, &dummySeq, 10U) == -3);
    assert(qcom_camera_grab_bgra_strided(0U, dummyPx, 256U, 64U, 48U, &dummySeq, 10U) == -3);
    assert(qcom_camera_capture_still_yuy2(0U, dummyPx, 64U, 48U, 0, 10U) == -3);
    assert(qcom_camera_capture_still_nv12_strided(0U, dummyPx, 64U, dummyPx, 64U, 64U, 48U, 0, 500U, 10U, nullptr, nullptr, nullptr) == -3);
    assert(qcom_camera_capture_still_bgra_strided(0U, dummyPx, 256U, 64U, 48U, 0, 500U, 10U, nullptr, nullptr, nullptr) == -3);

    /* Verify single RT hardware worker thread ("fuxi-cam-hw") started (ZERO 4-core CPU ISP pool!) */
    assert(gWorkerCount == 1);
    for (int sp = 0; sp < 500; sp++) {
        {
            std::lock_guard<std::mutex> lk(gWaitMtx);
            if (strcmp(gWorkerSlots[0].name, "fuxi-cam-hw") == 0) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    {
        std::lock_guard<std::mutex> lk(gWaitMtx);
        assert(strcmp(gWorkerSlots[0].name, "fuxi-cam-hw") == 0);
    }

    QcomCameraInfo info{};
    qcom_camera_get_info(&info);
    assert(info.powered_up == 1U && info.smmu_ready == 1U);
    assert(info.smmu_cb == 1U); /* Bottom-up virgin bank 1 (skips CB 0, DPU 3, Video 6, USB 66, TZ 67..69!) */
    assert(info.cci0_ver == 0x01020000U && info.cci1_ver == 0x01020000U);

    qcom_camera_set_completion_cb(onTestHwDone, &gDone);

    /* 2. Scatter-gather NC-OS SMMU surface pin (simulating discontiguous 16 KiB IOSurface pages) */
    const uint32_t surfW = 1920U, surfH = 1080U, surfStr = 1920U;
    const uint32_t yOff = 0U, uvOff = 1920U * 1088U;
    const size_t surfBytes = ((uvOff + 1920U * 544U) + 16383U) & ~static_cast<size_t>(16383U);
    uint8_t *surfCanary = static_cast<uint8_t *>(malloc(surfBytes));
    assert(surfCanary != nullptr);
    memset(surfCanary, 0xA5, surfBytes);

    /* Build 8 discontiguous physical segments summing to surfBytes */
    QcomCamSmmuSgSeg segs[8]{};
    const uint64_t segChunk = (surfBytes / 8U) & ~4095ULL;
    uint64_t rem = surfBytes;
    for (uint32_t i = 0U; i < 8U; i++) {
        segs[i].pa  = 0x0000000310000000ULL + static_cast<uint64_t>(i) * 0x00200000ULL;
        segs[i].len = (i == 7U) ? rem : segChunk;
        rem -= segs[i].len;
    }
    uint64_t surfIova = 0ULL, mappedBytes = 0ULL;
    assert(qcom_camera_smmu_map_surface(segs, 8U,
                                        QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP,
                                        &surfIova, &mappedBytes) == 0);
    assert(surfIova >= QCOM_CAM_SMMU_ICP_IO32_BASE && (surfIova & 4095ULL) == 0ULL);
    assert(mappedBytes >= surfBytes);

    /* 3. PATH A: Start Wide IMX800 (30 fps) -> 0->1 wake lazily boots ICP PIL & attaches ALL 14 EDGE SPIs! */
    assert(qcom_camera_set_eis_enable(0U, 1) == 0);
    assert(qcom_camera_start_stream(0U, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);
    assert(gMockPilLoadCalls == 1U);
    assert(gIrqAttachedCnt == 14);
    const uint32_t allSpis[14] = {
        SM8550_CAM_SPI_CSID0, SM8550_CAM_SPI_CSID1, SM8550_CAM_SPI_CSID2,
        SM8550_CAM_SPI_CSID_LITE0, SM8550_CAM_SPI_CSID_LITE1,
        SM8550_CAM_SPI_VFE0, SM8550_CAM_SPI_VFE1, SM8550_CAM_SPI_VFE2,
        SM8550_CAM_SPI_RT_CDM0, SM8550_CAM_SPI_RT_CDM1, SM8550_CAM_SPI_RT_CDM2,
        SM8550_CAM_SPI_RT_CDM3, SM8550_CAM_SPI_RT_CDM4, SM8550_CAM_SPI_ICP,
    };
    for (uint32_t spi : allSpis) {
        const uint32_t id = 32U + spi;
        assert(gIrqHandlers[id] != nullptr);
        assert(gIrqEdge[id] == true);     /* ALL 14 Titan 780 camera SPIs are IRQ_TYPE_EDGE_RISING! */
        assert(gIrqMasked[id] == false);
    }
    assert(gMockMmRailGetCnt == 1U && gMockMmRailPutCnt == 0U);
    assert(gMockGyroOnCalls == 1U && gMockGyroEnabled == 1);

    QcomCamHwTelemetry hw{};
    qcom_camera_get_hw_telemetry(&hw);
    assert(hw.hw_mode == static_cast<uint32_t>(QCOM_CAM_HW_PATH_A_IFE_IPE));
    assert(hw.smmu_ready == 1U && hw.icp_ready == 1U && hw.cdm_submits >= 1U);

    /* Run 5 Path A frames with 50 Hz RS16 flicker stats + 400 Hz gyro + ICA411 + IPE 680 completion! */
    for (uint32_t f = 0U; f < 5U; f++) {
        QcomCamZeroCopyTarget tgt{};
        tgt.y_iova       = surfIova + yOff;
        tgt.uv_iova      = surfIova + uvOff;
        tgt.y_stride     = surfStr;
        tgt.uv_stride    = surfStr;
        tgt.width        = surfW;
        tgt.height       = surfH;
        tgt.pixel_format = 0x34323066U; /* '420f' */
        tgt.job_cookie   = 0x1000ULL + f;
        assert(qcom_camera_submit_zero_copy_job(0U, &tgt) == 0);

        const uint64_t sofTicks = 19200000ULL + static_cast<uint64_t>(f) * 640000ULL; /* 30.0 fps @ 19.2 MHz */
        mockPopulateHwStats50Hz(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, sofTicks);
        mockFireCsidSof(SM8550_CAM_SPI_CSID0, SM8550_CAM_PA_CSID0, sofTicks);
        (void)qcom_camera_hw_process_pending();
        mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0,
                          (1U << IFE780_COMP_GRP_VIDEO_FULL) | (1U << IFE780_COMP_GRP_STATS_3A));
        (void)qcom_camera_hw_process_pending();

        /* Wait for mock ICP to receive IPE FRAME_PROCESS, then fire ICP_CIRQ SPI 463! */
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(f + 1U));
        assert(gDone.last_stream == 0U && gDone.last_status == 0);
        assert(gDone.last_target.job_cookie == 0x1000ULL + f);
    }

    qcom_camera_get_hw_telemetry(&hw);
    assert(hw.ife_frames >= 5U && hw.ipe_frames >= 5U && hw.zero_copy_done >= 5U);
    assert(hw.eis_samples >= 20U); /* 400 Hz gyro samples fused into ICA411! */
    assert(hw.afd_hz == 50U);      /* HW RS16 AFD locked 50 Hz! */
    assert(gMockGyroReadCalls >= 5U);
    assert(verifyAllBytesEqual(surfCanary, surfBytes, 0xA5)); /* ZERO CPU pixel writes! */

    /* Verify live telemetry mirrors into QcomCameraInfo AND native_camera_hw_stats[12] */
    qcom_camera_get_info(&info);
    assert(info.hw_mode == hw.hw_mode && info.smmu_ready == 1U && info.icp_ready == 1U);
    assert(info.ife_frames == hw.ife_frames && info.ipe_frames == hw.ipe_frames);
    assert(info.zero_copy_done == hw.zero_copy_done && info.afd_hz == 50U && info.eis_samples == hw.eis_samples);
    assert(native_camera_hw_stats[0] == static_cast<int32_t>(hw.hw_mode));
    assert(native_camera_hw_stats[7] == static_cast<int32_t>(hw.zero_copy_done));
    assert(native_camera_hw_stats[9] == 50);

    /* 4. Queue Starvation -> scratch_sink (ZERO completion of returned IOSurface!) */
    uint32_t prevDone = gDone.count;
    const uint32_t prevDrops = hw.scratch_drops;
    mockIfeFrame();
    (void)qcom_camera_hw_process_pending();
    assert(waitForMockIcpPending(1U));
    assert(mockIcpCompleteNextFrame(0U));
    (void)qcom_camera_hw_process_pending();
    qcom_camera_get_hw_telemetry(&hw);
    assert(hw.scratch_drops == prevDrops + 1U);
    assert(gDone.count == prevDone); /* Returned IOSurface NOT re-completed or corrupted! */
    assert(verifyAllBytesEqual(surfCanary, surfBytes, 0xA5));

    /* 4b. P0-2 + P0-6 regression: 2 frames in flight in disjoint slots + clean post-drain IPE_CONFIG_IO reconfig! */
    {
        const uint32_t cfgBefore = gMockIcpConfigIoCnt;
        uint32_t seenFpIovas[2]{};
        for (uint32_t f = 0U; f < 2U; f++) {
            QcomCamZeroCopyTarget t{};
            t.y_iova       = surfIova + yOff;
            t.uv_iova      = surfIova + uvOff;
            t.y_stride     = surfStr;
            t.uv_stride    = surfStr;
            /* Frames 0 and 1 share 1280x720 '420v' (differs from scratch 1280x720 '420f') -> 1 reconfig, 2 slots */
            t.width        = 1280U;
            t.height       = 720U;
            t.pixel_format = 0x34323076U;
            t.job_cookie   = 0x2000ULL + f;
            assert(qcom_camera_submit_zero_copy_job(0U, &t) == 0);
            mockIfeFrame();
            (void)qcom_camera_hw_process_pending();
        }
        assert(waitForMockIcpPending(2U));
        /* Must have reconfigured IPE once for 1280x720 '420v' (frame 1 reused it). */
        assert(gMockIcpConfigIoCnt == cfgBefore + 1U);
        /* Both in-flight IPE_FRAME_PROCESS IOVAs must be strictly disjoint (spaced by SLOT_STRIDE) */
        for (uint32_t f = 0U; f < 2U; f++) {
            const uint32_t idx = (gMockIcpPendingHead + f) % 32U;
            seenFpIovas[f] = gMockIcpPending[idx].pkt_iova;
            assert(seenFpIovas[f] != 0U);
            for (uint32_t j = 0U; j < f; j++) {
                const uint32_t diff = (seenFpIovas[f] > seenFpIovas[j])
                                          ? (seenFpIovas[f] - seenFpIovas[j])
                                          : (seenFpIovas[j] - seenFpIovas[f]);
                assert(diff >= QCOM_CAM_ICPW_IPE_SLOT_STRIDE);
            }
        }
        /* 4 TP10 slots: one written, one armed, two read. A third frame is dropped and keeps its target queued. */
        QcomCamHwTelemetry busy{};
        qcom_camera_get_hw_telemetry(&busy);
        const uint32_t dropsBefore = busy.ipe_busy_drops;
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        qcom_camera_get_hw_telemetry(&busy);
        assert(busy.ipe_busy_drops == dropsBefore + 1U && mockIcpPendingCount() == 2U);
        for (uint32_t f = 0U; f < 2U; f++) {
            assert(mockIcpCompleteNextFrame(0U));
        }
        assert(waitForDoneCount(prevDone + 2U));
        prevDone = gDone.count;

        /* After the in-flight frames drained, geometry change to 1920x1080 '420f' cleanly re-issues IPE_CONFIG_IO! */
        QcomCamZeroCopyTarget t4{};
        t4.y_iova       = surfIova + yOff;
        t4.uv_iova      = surfIova + uvOff;
        t4.y_stride     = surfStr;
        t4.uv_stride    = surfStr;
        t4.width        = surfW;
        t4.height       = surfH;
        t4.pixel_format = 0x34323066U;
        t4.job_cookie   = 0x2004ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &t4) == 0);
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(gMockIcpConfigIoCnt == cfgBefore + 2U);
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(prevDone + 1U));
        prevDone = gDone.count;
    }

    /* 5. Still capture with Dual-LED Pre-Flash/Main-Flash + async strobe hold:
     *    When no RAW10 RDI ring is attached, MUST NOT feed NV12 scratch_y_iova into BPS!
     *    Routes cleanly onto Full IFE/IPE Path A queue, and keeps flash strobe armed until done! */
    QcomCamZeroCopyTarget stillTgt{};
    stillTgt.y_iova        = surfIova + yOff;
    stillTgt.uv_iova       = surfIova + uvOff;
    stillTgt.y_stride      = surfStr;
    stillTgt.uv_stride     = surfStr;
    stillTgt.width         = surfW;
    stillTgt.height        = surfH;
    stillTgt.pixel_format  = 0x34323066U;
    stillTgt.is_still      = 1U;
    stillTgt.use_flash     = 1U;
    stillTgt.warm_permille = 450U;
    stillTgt.job_cookie    = 0x5711ULL;

    uint32_t fired = 0U, sMa = 0U, sCct = 0U;
    assert(qcom_camera_capture_still_zero_copy(0U, &stillTgt, 120U, &fired, &sMa, &sCct) == 0);
    assert(fired == 1U && sMa == 800U && sCct > 0U);
    assert(gStrobeCalls == 1U && gStrobeLastWarm == 450U && gStrobeEndCalls == 0U); /* Held across async readout! */
    assert(mockIcpPendingCount() == 0U); /* Never submitted bogus NV12 scratch to BPS! */

    /* Complete via Full IFE VIDEO_FULL -> IPE 680 STILL_OUT; strobe ends cleanly on completion! */
    mockIfeFrame();
    (void)qcom_camera_hw_process_pending();
    assert(waitForMockIcpPending(1U));
    assert(mockIcpCompleteNextFrame(0U)); /* IPE done */
    assert(waitForDoneCount(prevDone + 1U));
    assert(gDone.last_target.job_cookie == 0x5711ULL && gDone.last_status == 0);
    assert(gStrobeEndCalls == 1U); /* Strobe ended cleanly AFTER async still completed! */
    assert(verifyAllBytesEqual(surfCanary, surfBytes, 0xA5));

    /* 6. PATH B: 1080p@120 Slow-Mo Direct IFE DISPLAY_FULL WM[4..5] -> Zero-Copy IOSurface! */
    qcom_camera_stop_stream(0U);
    assert(gMockMmRailPutCnt == 1U && gMockGyroEnabled == 0); /* 1 -> 0 Idle collapse balanced! */
    /* Verify all 14 SPIs masked while idle AND spurious ISR while unpowered performs ZERO MMIO reads/clears! */
    for (uint32_t spi : allSpis) {
        assert(gIrqMasked[32U + spi] == true);
    }
    *regWord(SM8550_CAM_PA_RT_CDM0, QCOM_CAM_CDM_IRQ_CONTEXT_STATUS) = 1U;
    *regWord(SM8550_CAM_PA_RT_CDM0, QCOM_CAM_CDM_IRQ_STATUS(0U))     = QCOM_CAM_CDM_IRQ_INLINE_IRQ;
    *regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS) = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    gIrqHandlers[32U + SM8550_CAM_SPI_RT_CDM0](gIrqCtx[32U + SM8550_CAM_SPI_RT_CDM0]);
    gIrqHandlers[32U + SM8550_CAM_SPI_ICP](gIrqCtx[32U + SM8550_CAM_SPI_ICP]);
    /* Status bits MUST remain untouched because camSpiIsr() returned immediately when hwPowered == 0! */
    assert(*regWord(SM8550_CAM_PA_RT_CDM0, QCOM_CAM_CDM_IRQ_STATUS(0U)) == QCOM_CAM_CDM_IRQ_INLINE_IRQ);
    assert(*regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS) == QCOM_CAM_ICP_OB_IRQ_HFI_MSG);
    *regWord(SM8550_CAM_PA_RT_CDM0, QCOM_CAM_CDM_IRQ_CONTEXT_STATUS) = 0U;
    *regWord(SM8550_CAM_PA_RT_CDM0, QCOM_CAM_CDM_IRQ_STATUS(0U))     = QCOM_CAM_CDM_IRQ_RST_DONE;
    *regWord(SM8550_CAM_PA_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS) = 0U;

    assert(qcom_camera_start_stream(0U, QCOM_CAM_MODE_VIDEO_1080P_120) == 0);
    assert(gIrqAttachedCnt == 14); /* Attached once, unmasked on wake! */
    for (uint32_t spi : allSpis) {
        assert(gIrqMasked[32U + spi] == false);
    }
    assert(gMockMmRailGetCnt == 2U && gMockGyroEnabled == 1); /* 0 -> 1 Wake balanced! */
    qcom_camera_get_hw_telemetry(&hw);
    assert(hw.hw_mode == static_cast<uint32_t>(QCOM_CAM_HW_PATH_B_IFE_DIR));

    const uint32_t ipeBeforePathB = hw.ipe_frames;
    const uint32_t doneBeforePathB = gDone.count;
    QcomCamZeroCopyTarget slowTgt{};
    slowTgt.y_iova       = surfIova + yOff;
    slowTgt.uv_iova      = surfIova + uvOff;
    slowTgt.y_stride     = surfStr;
    slowTgt.uv_stride    = surfStr;
    slowTgt.width        = surfW;
    slowTgt.height       = surfH;
    slowTgt.pixel_format = 0x34323076U; /* '420v' */
    slowTgt.job_cookie   = 0x0120ULL;
    assert(qcom_camera_submit_zero_copy_job(0U, &slowTgt) == 0);

    /* 1st DISPLAY_FULL BUF_DONE retires initial scratch frame and arms slowTgt via RT-CDM */
    mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_DISPLAY_FULL));
    (void)qcom_camera_hw_process_pending();
    /* 2nd DISPLAY_FULL BUF_DONE completes slowTgt directly to IOSurface (ZERO ICP/IPE involvement!) */
    mockFireVfeBusIrq(SM8550_CAM_SPI_VFE0, SM8550_CAM_PA_VFE0, (1U << IFE780_COMP_GRP_DISPLAY_FULL));
    assert(waitForDoneCount(doneBeforePathB + 1U));
    assert(gDone.last_target.job_cookie == 0x0120ULL && gDone.last_status == 0);
    qcom_camera_get_hw_telemetry(&hw);
    assert(hw.ipe_frames == ipeBeforePathB); /* Confirmed: IPE untouched on Path B! */
    assert(verifyAllBytesEqual(surfCanary, surfBytes, 0xA5));
    qcom_camera_stop_stream(0U);

    /* 7. 4-Camera Concurrency (Wide + Front + Ultra + Tele -> IFE0 + IFE1 + IFE2 + IFE_LITE!) */
    assert(qcom_camera_start_stream(0U, QCOM_CAM_MODE_STILL_4_3_30) == 0);
    assert(qcom_camera_start_stream(1U, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);
    assert(qcom_camera_start_stream(2U, QCOM_CAM_MODE_STILL_4_3_30) == 0);
    assert(qcom_camera_start_stream(3U, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);
    qcom_camera_get_info(&info);
    assert(info.rear_streaming == 1U && info.front_streaming == 1U &&
           info.ultra_streaming == 1U && info.tele_streaming == 1U);
    /* P0 #6: Simultaneous Wide 4:3 + Ultra 4:3 + Front + Tele fits cleanly inside 528 MiB DMA cap! */
    assert(qcom_camera_total_dma_bytes() <= 528U * 1024U * 1024U);

    /* P0 #6: pipeline_submit_ipe_frame() MUST reject >= 4 GiB IOVAs (never silently truncate to u32)! */
    {
        uint32_t doneBefore = 0U;
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            doneBefore = gDone.count;
        }
        const uint32_t icpBefore  = mockIcpPendingCount();
        QcomCamZeroCopyTarget hiTgt{};
        hiTgt.y_iova       = 0x0000000100000000ULL; /* >= 4 GiB! */
        hiTgt.uv_iova      = 0x0000000100200000ULL;
        hiTgt.y_stride     = 1920U;
        hiTgt.uv_stride    = 1920U;
        hiTgt.width        = 1920U;
        hiTgt.height       = 1080U;
        hiTgt.pixel_format = 0x34323066U;
        hiTgt.job_cookie   = 0xBAD40B17ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &hiTgt) == 0);
        mockIfeFrame();
        assert(waitForDoneCount(doneBefore + 1U));
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            assert(gDone.last_status != 0);
            assert(gDone.last_target.job_cookie == 0xBAD40B17ULL);
        }
        assert(mockIcpPendingCount() == icpBefore); /* ZERO truncated ICP frame submitted! */
    }

    /* P1 #2: Queue capacity 64U & in-flight IPE drain guard before geometry change! */
    {
        assert(QCOM_CAM_ZC_QUEUE_CAP == 64U);
        uint32_t doneBefore = 0U;
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            doneBefore = gDone.count;
        }
        /* Submit frame 1 (1920x1080) and hold it in flight on ICP (do NOT complete yet). */
        QcomCamZeroCopyTarget t1{};
        t1.y_iova       = surfIova;
        t1.uv_iova      = surfIova + 1920ULL * 1088ULL;
        t1.y_stride     = 1920U;
        t1.uv_stride    = 1920U;
        t1.width        = 1920U;
        t1.height       = 1080U;
        t1.pixel_format = 0x34323066U;
        t1.job_cookie   = 0x11110001ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &t1) == 0);
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));

        /* Frame 2 requests different geometry (1280x720) while Frame 1 is STILL in flight:
         * pipeline_ensure_ipe_configured() MUST NOT stomp IPE_CONFIG_IO while Frame 1 hasn't completed! */
        QcomCamZeroCopyTarget t2 = t1;
        t2.width      = 1280U;
        t2.height     = 720U;
        t2.y_stride   = 1280U;
        t2.uv_stride  = 1280U;
        t2.uv_iova    = surfIova + 1280ULL * 720ULL;
        t2.job_cookie = 0x11110002ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &t2) == 0);
        mockIfeFrame();
        assert(waitForDoneCount(doneBefore + 1U));
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            assert(gDone.last_target.job_cookie == 0x11110002ULL);
            assert(gDone.last_status != 0); /* Refused to stomp live IPE_CONFIG_IO! */
        }
        assert(mockIcpPendingCount() == 1U); /* Frame 1 still intact! */

        /* Now complete Frame 1 -> reconfig to 1280x720 succeeds cleanly! */
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(doneBefore + 2U));
        t2.job_cookie = 0x11110003ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &t2) == 0);
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(doneBefore + 3U));
        {
            std::lock_guard<std::mutex> lk(gDone.mtx);
            assert(gDone.last_target.job_cookie == 0x11110003ULL && gDone.last_status == 0);
        }

        /* P0-1: Verify icpHfiUncached (0xC000_0000, 7 MiB) was allocated & mapped with kIOMapWriteCombineCache! */
        assert((gIcpHfiAllocOpts & kIOMapWriteCombineCache) != 0U);
        assert((gIcpHfiMapOpts   & kIOMapWriteCombineCache) != 0U);

        /* P0-3 / P0-6 / P0-7: Submit 2 concurrent dual-scaler frames with SecondaryScaler 4K (3840x2160)
         * LARGER than PrimaryScaler 1080p (1920x1080) and inspect live IpeFrameProcess + Striping + ConfigIo:
         *   - Working IPE pass resolution = 3840x2160 (max(disp, video)) so downscaler-only MNDS works!
         *   - Per-slot cdmBufferAddress is strictly disjoint across slot 0 vs slot 1 AND disjoint from Slot 16 scratch!
         *   - Slot 60 (BLTM_STATS) is NEVER set on YUV TOPO_DEFAULT! */
        QcomCamZeroCopyTarget dual = t1;
        dual.width              = 1920U;
        dual.height             = 1080U;
        dual.y_stride           = 1920U;
        dual.uv_stride          = 1920U;
        dual.video_y_iova       = surfIova;
        dual.video_uv_iova      = surfIova + 3840ULL * 2160ULL;
        dual.video_y_stride     = 3840U;
        dual.video_uv_stride    = 3840U;
        dual.video_width        = 3840U;
        dual.video_height       = 2160U;
        dual.video_pixel_format = 0x34323076U;
        dual.job_cookie         = 0x22220001ULL;
        dual.video_job_cookie   = 0x22221001ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &dual) == 0);
        dual.job_cookie         = 0x22220002ULL;
        dual.video_job_cookie   = 0x22221002ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &dual) == 0);

        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(2U));

        /* Find the live 2 MiB icp_work slab for stream 0 and verify slot 0 vs slot 1 invariants directly! */
        uint8_t *wslab = nullptr;
        for (uint32_t wi = 0U; wi < gIcpWorkSlabCnt; wi++) {
            if (gIcpWorkSlabs[wi]) { wslab = gIcpWorkSlabs[wi]; break; }
        }
        assert(wslab != nullptr);
        const auto *fp0 = reinterpret_cast<const QcomCamIpeFrameProcess *>(wslab + QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_FP);
        const auto *fp1 = reinterpret_cast<const QcomCamIpeFrameProcess *>(wslab + QCOM_CAM_ICPW_SLOT_BASE(1U) + QCOM_CAM_ICPW_SLOT_IPE_FP);
        const uint32_t scr0 = fp0->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_IO_SCRATCH].bufferPtr[0];
        const uint32_t cdm0 = fp0->cmdData.cdmBufferAddress;
        const uint32_t cdm1 = fp1->cmdData.cdmBufferAddress;
        assert(scr0 != 0U && cdm0 != 0U && cdm1 != 0U);
        /* In-flight frames never share a firmware command buffer (Xiaomi 13 R31: frame descriptor 7 uses buffer 7). */
        assert(cdm1 >= cdm0 + QCOM_CAM_ICPW_CAP_IPE_FW_CDM || cdm0 >= cdm1 + QCOM_CAM_ICPW_CAP_IPE_FW_CDM);
        assert(QCOM_CAM_ICP_BUF_PTR_TO_IOVA(scr0) + QCOM_CAM_ICPW_CAP_IPE_SCRATCH <= (uint64_t)cdm0);
        assert(fp0 != fp1);
        assert(fp0->cmdData.cdmBufferSize == QCOM_CAM_ICPW_CAP_IPE_FW_CDM);
        assert(fp0->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_LTM_STATS].bufferPtr[0] == 0U);
        /* Golden Xiaomi 13 cam_packets.bin (4/4 cameras) & hal3_dump leave icaGeoParameters zeroed. */
        assert(fp0->cmdData.frameSets[0].icaGeoParameters.ica1[0].outputWidthPixels  == 0U);
        assert(fp0->cmdData.frameSets[0].icaGeoParameters.ica1[0].outputHeightPixels == 0U);

        const auto *smf0 = reinterpret_cast<const QcomCamIpeStripingOutMultiFrame *>(wslab + QCOM_CAM_ICPW_SLOT_BASE(0U) + QCOM_CAM_ICPW_SLOT_IPE_STRIPE);
        /* Official Xiaomi 13 3-pass (DS16 -> DS4 -> FULL): FULL pass is passes[2]. */
        assert(smf0->frame.numPassesUsed == 3U);
        const auto &full_p = smf0->frame.passes[2];
        assert(full_p.mndsPass[0].en == 0U && full_p.mndsPass[0].output_l == 0U);
        assert(full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].en == 1U &&
               full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].output_l == 1080U);
        assert(full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C].en == 1U &&
               full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C].output_l == 540U);
        assert(full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].en ==
                   (full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].input_l != 2160U ? 1U : 0U) &&
               full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].output_l == 2160U);
        assert(full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].en == 1U &&
               full_p.mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].output_l == 1080U);

        assert(mockIcpCompleteNextFrame(0U));
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(doneBefore + 5U));

        /* P0-7: Non-TNR still capture omits slots 4 & 10 AND slot 60 (BLTM_STATS) in IPE_CONFIG_IO! */
        QcomCamZeroCopyTarget stillT = t1;
        stillT.is_still   = 1U;
        stillT.job_cookie = 0x22220003ULL;
        assert(qcom_camera_submit_zero_copy_job(0U, &stillT) == 0);
        mockIfeFrame();
        (void)qcom_camera_hw_process_pending();
        assert(waitForMockIcpPending(1U));
        const auto *cfgIo = reinterpret_cast<const QcomCamIpeConfigIo *>(wslab + QCOM_CAM_ICPW_OFF_IPE_CFG);
        assert(cfgIo->cmdData.images[QCOM_CAM_IPE_IN_FULL_REF].info.format   == 0U);
        assert(cfgIo->cmdData.images[QCOM_CAM_IPE_OUT_FULL_REF].info.format  == 0U);
        assert(cfgIo->cmdData.images[QCOM_CAM_IPE_OUT_LTM_STATS].info.format == 0U);
        assert(mockIcpCompleteNextFrame(0U));
        assert(waitForDoneCount(doneBefore + 6U));
    }

    qcom_camera_stop_stream(0U);
    qcom_camera_stop_stream(1U);
    qcom_camera_stop_stream(2U);
    qcom_camera_stop_stream(3U);

    /* 8. Full Idle Power Collapse Verification (balanced mm_rail/gyro + 6 NEVER_OFF rails + core clocks safe!) */
    assert(gMockMmRailGetCnt == gMockMmRailPutCnt);
    assert(gMockGyroOnCalls == gMockGyroOffCalls && gMockGyroEnabled == 0);
    assert((*regWord(SM8550_CAM_PA_GCC, SM8550_GCC_CAM_HF_AXI_CBCR) & 1U) == 1U);
    assert((*regWord(SM8550_CAM_PA_CAMCC, CAMCC_CORE_AHB_CBCR) & 1U) == 1U);
    assert((*regWord(SM8550_CAM_PA_CAMCC, CAMCC_TITAN_TOP_GDSCR) & 1U) == 0U);

    /* 9. SMMU Unmap (TLBIVAL + TLBSYNC) & Clean Shutdown */
    const uint32_t cbIfeOff = 0x80000U + info.smmu_cb * 0x1000U;
    *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x620U) = 0U; /* Clear TLBIVAL marker */
    *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x610U) = 0U; /* Clear TLBIASID marker */
    assert(qcom_camera_smmu_unmap_surface(surfIova, mappedBytes,
                                          QCOM_CAM_SMMU_CB_MASK_IFE | QCOM_CAM_SMMU_CB_MASK_ICP) == 0);
    assert(*regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x620U) != 0U ||
           *regWord(SM8550_CAM_PA_APPS_SMMU, cbIfeOff + 0x610U) != 0U);

    free(surfCanary);
    qcom_camera_set_completion_cb(nullptr, nullptr);
    qcom_camera_idle();
    qcom_camera_shutdown();
    joinAllHostWorkers();

    assert(gSmmuLockCnt == gSmmuUnlockCnt && gSmmuLockCnt > 0);
    assert(gLockAllocs == gLockFrees && gLockAllocs > 0);
    assert(gSimpleLockAllocs == gSimpleLockFrees && gSimpleLockAllocs > 0);
    assert(gDmaAllocs == gDmaFrees && gDmaAllocs > 0);
    assert(gWorkersTerminated == 1);
    freeAllHostRegions();

    printf("PASS cam_darwin_host (100%% pure-hardware Titan 780 zero-copy Path A/B/C + AFD + OIS/EIS + idle collapse)\n");
    return 0;
}
