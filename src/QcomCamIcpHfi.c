/*
 * QcomCamIcpHfi.c - Qualcomm SM8550 Titan 780 ICP v2 TZ PIL PAS & HFI v2 driver.
 *
 * Implements:
 *   - TrustZone PIL PAS boot/shutdown hooks (PAS_ID = 0x21 = 33, CB_ICP 0xC0000000 7 MiB)
 *   - icp_csr GP_0..GP_18 handshake + icp_cirq OB_IRQ_MASK=0x14 / OB_IRQ_CMD=0x2 / doorbell +0x124
 *   - CPAS_PWR_CTRL (+0x40 IPE0 / +0x48 BPS0) GDSC HW control handover & reclaim
 *   - Lock-free HFI v2 circular ring Q0 (Host->ICP), Q1 (ICP->Host), Q2 (Debug) with wrap-around
 *   - HFI_CMD_SYS_{INIT,PING,RESET,PC_PREP,SET_PROPERTY} including LPDDR5X UBWC_CONFIG_EX & IPEBPS_PC
 *   - Multi-session IPE_RT / IPE_NRT / BPS handle lifecycle & GIC_SPI 463 ISR message demux
 *
 * Freestanding C11 (-mgeneral-regs-only -fno-builtin, 0 B __TEXT,__const, 0 B __DATA_CONST,__const).
 */
#include "QcomCamIcpHfi.h"

/* Default HFI queue configuration table (camera.ko cam_hfi_init @ 0x1254c4..0x1255e0). */
typedef struct IcpQueueInitSpec {
    uint32_t q_type;
    uint32_t q_dwords;
    uint32_t rx_wm;
    uint32_t tx_wm;
    uint32_t rx_req;
    uint32_t tx_req;
} IcpQueueInitSpec;

static const IcpQueueInitSpec kHfiQueueSpecs[QCOM_CAM_HFI_NUM_QUEUES] QCOM_CAM_RO_DATA = {
    { QCOM_CAM_HFI_Q_TYPE_CMD, QCOM_CAM_HFI_Q0_CMD_DWORDS, 1U, 1U,     1U, 0U }, /* Q0: Host->FW CMD */
    { QCOM_CAM_HFI_Q_TYPE_MSG, QCOM_CAM_HFI_Q1_MSG_DWORDS, 1U, 1U,     1U, 0U }, /* Q1: FW->Host MSG */
    { QCOM_CAM_HFI_Q_TYPE_DBG, QCOM_CAM_HFI_Q2_DBG_DWORDS, 1U, 0x400U, 0U, 0U }, /* Q2: FW->Host DBG */
};

/* Freestanding zero/copy helpers (safe under -fno-builtin). */
static void icp_memzero(void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0U; i < n; i++) p[i] = 0U;
}

static void icp_memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0U; i < n; i++) d[i] = s[i];
}

static inline uint32_t icp_rd32(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    return ops->rd32(ops->ctx, region, off);
}

static inline void icp_wr32(const QcomCamOps *ops, uint32_t region, uint32_t off, uint32_t val)
{
    ops->wr32(ops->ctx, region, off, val);
}

static inline void icp_udelay(const QcomCamOps *ops, uint32_t us)
{
    if (ops && ops->udelay) ops->udelay(ops->ctx, us);
}

static inline void icp_wmb(const QcomCamIcpCtx *ctx)
{
    if (ctx && ctx->pil && ctx->pil->dma_wmb) {
        ctx->pil->dma_wmb(ctx->pil->ctx);
    } else {
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }
}

static inline void icp_rmb(const QcomCamIcpCtx *ctx)
{
    if (ctx && ctx->pil && ctx->pil->dma_rmb) {
        ctx->pil->dma_rmb(ctx->pil->ctx);
    } else {
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
    }
}

static inline uint64_t icp_lock_irqsave(const QcomCamIcpCtx *ctx)
{
    if (ctx && ctx->pil && ctx->pil->lock_irqsave) {
        return ctx->pil->lock_irqsave(ctx->pil->ctx);
    }
    return 0ULL;
}

static inline void icp_unlock_irqrestore(const QcomCamIcpCtx *ctx, uint64_t flags)
{
    if (ctx && ctx->pil && ctx->pil->unlock_irqrestore) {
        ctx->pil->unlock_irqrestore(ctx->pil->ctx, flags);
    }
}

static inline uint32_t icp_read_once_u32(const volatile uint32_t *p)
{
    return *p;
}

static inline void icp_write_once_u32(volatile uint32_t *p, uint32_t v)
{
    *p = v;
}

static int icp_is_bps_handle(QcomCamHfiHandleType t)
{
    return (t == QCOM_CAM_HFI_HANDLE_BPS ||
            t == QCOM_CAM_HFI_HANDLE_BPS_RT ||
            t == QCOM_CAM_HFI_HANDLE_BPS_SEMI_RT) ? 1 : 0;
}

static int icp_handle_type_valid(QcomCamHfiHandleType t)
{
    return (t >= QCOM_CAM_HFI_HANDLE_BPS && t <= QCOM_CAM_HFI_HANDLE_BPS_SEMI_RT) ? 1 : 0;
}

static void icp_snapshot_sfr(QcomCamIcpCtx *ctx)
{
    if (!ctx || !ctx->mem.sfr_va) return;
    icp_rmb(ctx);
    const uint8_t *src = ctx->mem.sfr_va->data;
    uint32_t max_len = ctx->mem.sfr_va->buf_size;
    if (max_len > (uint32_t)(sizeof(ctx->sfr_last_msg) - 1U)) {
        max_len = (uint32_t)(sizeof(ctx->sfr_last_msg) - 1U);
    }
    uint32_t i = 0U;
    while (i < max_len && src[i] != 0U) {
        ctx->sfr_last_msg[i] = (char)src[i];
        i++;
    }
    ctx->sfr_last_msg[i] = '\0';
    ctx->sfr_last_len = i;
}

void qcom_cam_icp_mem_map_defaults(QcomCamIcpMemMap *map,
                                   QcomCamHfiQueueTable *qtbl_va,
                                   uint32_t *q0_cmd_va, uint32_t *q1_msg_va,
                                   uint32_t *q2_dbg_va, QcomCamHfiSfrHdr *sfr_va)
{
    if (!map) return;
    icp_memzero(map, sizeof(*map));
    map->qtbl_va          = qtbl_va;
    map->q0_cmd_va        = q0_cmd_va;
    map->q1_msg_va        = q1_msg_va;
    map->q2_dbg_va        = q2_dbg_va;
    map->sfr_va           = sfr_va;
    map->qtbl_iova        = QCOM_CAM_ICP_IOVA_QTBL;
    map->q0_cmd_iova      = QCOM_CAM_ICP_IOVA_Q0_CMD;
    map->q1_msg_iova      = QCOM_CAM_ICP_IOVA_Q1_MSG;
    map->q2_dbg_iova      = QCOM_CAM_ICP_IOVA_Q2_DBG;
    map->sfr_iova         = QCOM_CAM_ICP_IOVA_SFR;
    map->secheap_iova     = QCOM_CAM_ICP_IOVA_SECHEAP;
    map->secheap_size     = QCOM_CAM_ICP_SIZE_SECHEAP;
    map->fw_uncached_iova = QCOM_CAM_ICP_IOVA_FWUNCACHED;
    map->fw_uncached_size = QCOM_CAM_ICP_SIZE_FWUNCACHED;
    map->qdss_iova        = QCOM_CAM_ICP_IOVA_QDSS;
    map->qdss_size        = QCOM_CAM_ICP_SIZE_QDSS;
    map->shared_iova      = QCOM_CAM_ICP_IOVA_SHARED;
    map->shared_size      = QCOM_CAM_ICP_SIZE_SHARED;
    map->io1_iova         = QCOM_CAM_ICP_IOVA_IO1;
    map->io1_size         = QCOM_CAM_ICP_SIZE_IO1_32BIT;
    map->io2_iova         = 0U;
    map->io2_size         = 0U;
}

int qcom_cam_icp_init(QcomCamIcpCtx *ctx, const QcomCamOps *ops,
                      const QcomCamIcpPilOps *pil, const QcomCamIcpMemMap *mem,
                      const QcomCamIcpEventCallbacks *cb)
{
    if (!ctx || !ops || !ops->rd32 || !ops->wr32 || !mem) return QCOM_CAM_ICP_ERR_ARG;
    if (!mem->qtbl_va || !mem->q0_cmd_va || !mem->q1_msg_va) return QCOM_CAM_ICP_ERR_ARG;

    icp_memzero(ctx, sizeof(*ctx));
    ctx->ops = ops;
    ctx->pil = pil;
    ctx->mem = *mem;
    if (cb) ctx->cb = *cb;
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_init_queues(QcomCamIcpCtx *ctx)
{
    if (!ctx || !ctx->mem.qtbl_va || !ctx->mem.q0_cmd_va || !ctx->mem.q1_msg_va) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    QcomCamHfiQueueTable *qt = ctx->mem.qtbl_va;
    icp_memzero(qt, sizeof(*qt));

    qt->hdr.qtbl_version      = QCOM_CAM_HFI_QTBL_VERSION;
    qt->hdr.qtbl_size         = QCOM_CAM_HFI_QTBL_SIZE_BYTES;
    qt->hdr.qtbl_qhdr0_offset = QCOM_CAM_HFI_QTBL_QHDR0_OFF;
    qt->hdr.qtbl_qhdr_size    = QCOM_CAM_HFI_QTBL_QHDR_SIZE;
    qt->hdr.qtbl_num_q        = QCOM_CAM_HFI_NUM_QUEUES;
    qt->hdr.qtbl_num_active_q = QCOM_CAM_HFI_NUM_QUEUES;

    const uint32_t start_iovas[QCOM_CAM_HFI_NUM_QUEUES] = {
        ctx->mem.q0_cmd_iova,
        ctx->mem.q1_msg_iova,
        ctx->mem.q2_dbg_iova,
    };

    for (uint32_t i = 0U; i < QCOM_CAM_HFI_NUM_QUEUES; i++) {
        QcomCamHfiQHdr *qh = &qt->qhdr[i];
        qh->qhdr_status        = 1U;
        qh->qhdr_start_addr    = start_iovas[i];
        qh->qhdr_type          = kHfiQueueSpecs[i].q_type;
        qh->qhdr_q_size        = kHfiQueueSpecs[i].q_dwords;
        qh->qhdr_pkt_size      = 0U; /* variable-length packets */
        qh->qhdr_pkt_drop_cnt  = 0U;
        qh->qhdr_rx_wm         = kHfiQueueSpecs[i].rx_wm;
        qh->qhdr_tx_wm         = kHfiQueueSpecs[i].tx_wm;
        qh->qhdr_rx_req        = kHfiQueueSpecs[i].rx_req;
        qh->qhdr_tx_req        = kHfiQueueSpecs[i].tx_req;
        qh->qhdr_rx_irq_status = 0U;
        qh->qhdr_tx_irq_status = 0U;
        qh->qhdr_read_idx      = 0U;
        qh->qhdr_write_idx     = 0U;
    }

    icp_memzero(ctx->mem.q0_cmd_va, QCOM_CAM_HFI_Q0_CMD_DWORDS * sizeof(uint32_t));
    icp_memzero(ctx->mem.q1_msg_va, QCOM_CAM_HFI_Q1_MSG_DWORDS * sizeof(uint32_t));
    if (ctx->mem.q2_dbg_va) {
        icp_memzero(ctx->mem.q2_dbg_va, QCOM_CAM_HFI_Q2_DBG_DWORDS * sizeof(uint32_t));
    }
    if (ctx->mem.sfr_va) {
        icp_memzero(ctx->mem.sfr_va, sizeof(*ctx->mem.sfr_va));
        ctx->mem.sfr_va->buf_size = QCOM_CAM_ICP_SIZE_SFR_BUF;
    }

    icp_wmb(ctx);
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_boot(QcomCamIcpCtx *ctx, QcomCamClkCorner corner)
{
    if (!ctx || !ctx->ops) return QCOM_CAM_ICP_ERR_ARG;

    /* Step 1: Enable ICP clocks under TITAN_TOP_GDSCR (400 / 480 / 600 MHz). */
    if (qcom_cam_hw_enable_icp(ctx->ops, corner, &ctx->icp_clk_mhz) != 0) {
        return QCOM_CAM_ICP_ERR_HW;
    }

    /* Step 2: Initialize HFI queue table, Q0/Q1/Q2 rings, and SFR buffer header. */
    const int qrc = qcom_cam_icp_init_queues(ctx);
    if (qrc != QCOM_CAM_ICP_OK) return qrc;

    /* Step 3: Authenticate & boot CAMERA_ICP.mbn via TrustZone PIL PAS (PAS_ID = 0x21). */
    if (ctx->pil && ctx->pil->load_and_auth_pil) {
        if (ctx->pil->load_and_auth_pil(ctx->pil->ctx, QCOM_CAM_ICP_PIL_PAS_ID,
                                        (uint64_t)ctx->mem.fw_uncached_iova,
                                        ctx->mem.fw_uncached_size) != 0) {
            return QCOM_CAM_ICP_ERR_PIL;
        }
    }

    /* Step 4: Program icp_csr GP_4..GP_18 memory map before signaling GP_2 = 1. */
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP4_SHARED_ADDR,  ctx->mem.shared_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP5_SHARED_SIZE,  ctx->mem.shared_size);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP6_QTBL_ADDR,    ctx->mem.qtbl_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP7_SECHEAP_ADDR, ctx->mem.secheap_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP8_SECHEAP_SIZE, ctx->mem.secheap_size);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP10_SFR_ADDR,    ctx->mem.sfr_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP11_QDSS_ADDR,   ctx->mem.qdss_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP12_QDSS_SIZE,   ctx->mem.qdss_size);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP13_IO1_ADDR,    ctx->mem.io1_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP14_IO1_SIZE,    ctx->mem.io1_size);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP15_IO2_ADDR,    ctx->mem.io2_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP16_IO2_SIZE,    ctx->mem.io2_size);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP17_FWUNC_ADDR,  ctx->mem.fw_uncached_iova);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP18_FWUNC_SIZE,  ctx->mem.fw_uncached_size);

    /* Publish all queue memory and GP_4..GP_18 before setting GP_2 = HOST_INIT_DONE. */
    icp_wmb(ctx);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP2_HOST_INIT, 1U);

    /* Step 5: Poll GP_3 (FW_INIT_DONE) == 1 (up to 1.5 s in 10 us intervals). */
    const uint32_t max_polls = QCOM_CAM_ICP_FW_INIT_TIMEOUT_US / QCOM_CAM_ICP_POLL_STEP_US;
    int fw_ready = 0;
    for (uint32_t i = 0U; i < max_polls; i++) {
        if (icp_rd32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE) == 1U) {
            fw_ready = 1;
            break;
        }
        icp_udelay(ctx->ops, QCOM_CAM_ICP_POLL_STEP_US);
    }
    if (!fw_ready) return QCOM_CAM_ICP_ERR_TIMEOUT;

    /* Step 6: Enable ICP->Host interrupts (bit 2 HFI MSG + bit 4 WDOG0 = 0x14),
     * matching camera.ko cam_hfi_init (0x1258fc -> cam_icp_v2_irq_enable) post-GP3 order. */
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_MASK,
             QCOM_CAM_ICP_OB_IRQ_ENABLE_MASK);

    ctx->fw_version    = icp_rd32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP1_FW_VERSION);
    ctx->api_version   = icp_rd32(ctx->ops, QCOM_CAM_REG_ICP_CSR, QCOM_CAM_ICP_CSR_GP9_API_VERSION);
    __atomic_store_n(&ctx->booted, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx->sys_init_done, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx->pc_prep_done, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx->wdog_tripped, 0U, __ATOMIC_RELEASE);
    return QCOM_CAM_ICP_OK;
}

void qcom_cam_icp_cancel_core_collapse(const QcomCamOps *ops)
{
    static const uint32_t kPwr[2][2] QCOM_CAM_RO_DATA = {
        { SM8550_CPAS_TOP_IPE0_PWR_CTRL, SM8550_CPAS_TOP_IPE0_PWR_STATUS },
        { SM8550_CPAS_TOP_BPS_PWR_CTRL,  SM8550_CPAS_TOP_BPS_PWR_STATUS },
    };
    if (!ops) return;
    for (uint32_t i = 0U; i < 2U; i++) {
        if ((icp_rd32(ops, QCOM_CAM_REG_CPAS_TOP, kPwr[i][0]) & 1U) == 0U) continue;
        icp_wr32(ops, QCOM_CAM_REG_CPAS_TOP, kPwr[i][0], 0U);
        for (uint32_t t = 0U; t < 200U; t++) {
            if ((icp_rd32(ops, QCOM_CAM_REG_CPAS_TOP, kPwr[i][1]) & 1U) != 0U) break;
            if (ops->udelay) ops->udelay(ops->ctx, 25U);
        }
    }
}

int qcom_cam_icp_core_handover_to_fw(QcomCamIcpCtx *ctx, uint32_t core_mask, int send_hfi_prop)
{
    if (!ctx || !ctx->ops) return QCOM_CAM_ICP_ERR_ARG;
    if ((core_mask & (QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0)) == 0U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    /* Exact camera.ko sequence (cam_ipe_handle_resume @ 0x11a0e4, cam_bps_handle_resume @ 0x1219cc):
     * 1. Clear CPAS_PWR_CTRL bit 0 if set (+0x40 IPE0 / +0x48 BPS0)
     * 2. Switch GDSC from SW_COLLAPSE to HW_CONTROL (REGULATOR_MODE_FAST = 1)
     * 3. Send HFI_PROPERTY_SYS_IPEBPS_PC (5) with bEnable = 1 */
    if ((core_mask & QCOM_CAM_HFI_PC_CORE_IPE0) != 0U) {
        const uint32_t ctrl = icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_CTRL);
        if ((ctrl & 1U) != 0U) {
            icp_wr32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_CTRL, 0U);
        }
        if (ctx->pil && ctx->pil->set_gdsc_hw_mode) {
            if (ctx->pil->set_gdsc_hw_mode(ctx->pil->ctx, QCOM_CAM_HFI_PC_CORE_IPE0, 1) != 0) {
                return QCOM_CAM_ICP_ERR_HW;
            }
        } else {
            const uint32_t gdscr = icp_rd32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR, gdscr | QCOM_CAM_GDSCR_HW_CONTROL_BIT);
        }
        ctx->ipe_pc_active = 1U;
    }

    if ((core_mask & QCOM_CAM_HFI_PC_CORE_BPS0) != 0U) {
        const uint32_t ctrl = icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_CTRL);
        if ((ctrl & 1U) != 0U) {
            icp_wr32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_CTRL, 0U);
        }
        if (ctx->pil && ctx->pil->set_gdsc_hw_mode) {
            if (ctx->pil->set_gdsc_hw_mode(ctx->pil->ctx, QCOM_CAM_HFI_PC_CORE_BPS0, 1) != 0) {
                return QCOM_CAM_ICP_ERR_HW;
            }
        } else {
            const uint32_t gdscr = icp_rd32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR, gdscr | QCOM_CAM_GDSCR_HW_CONTROL_BIT);
        }
        ctx->bps_pc_active = 1U;
    }

    if (send_hfi_prop) {
        return qcom_cam_icp_set_ipebps_pc(ctx, 1, core_mask);
    }
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_core_reclaim_from_fw(QcomCamIcpCtx *ctx, uint32_t core_mask, int send_hfi_prop)
{
    if (!ctx || !ctx->ops) return QCOM_CAM_ICP_ERR_ARG;
    if ((core_mask & (QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0)) == 0U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    if (send_hfi_prop && ctx->booted) {
        /* Best-effort HFI PC disable; ALWAYS still reclaim HW GDSC control even if FW stopped responding. */
        (void)qcom_cam_icp_set_ipebps_pc(ctx, 0, core_mask);
    }

    /* Exact camera.ko power-collapse reclaim (cam_ipe_handle_pc @ 0x119e04, cam_bps_handle_pc @ 0x1216ec):
     * 1. If (CPAS_PWR_CTRL & 1) == 0: read CPAS_PWR_STATUS, write 1 to CPAS_PWR_CTRL & poll PWR_STATUS==1
     * 2. Reclaim SW GDSC mode (REGULATOR_MODE_NORMAL = 2 / clear HW_CONTROL bit) */
    if ((core_mask & QCOM_CAM_HFI_PC_CORE_IPE0) != 0U) {
        const uint32_t ctrl = icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_CTRL);
        if ((ctrl & 1U) == 0U) {
            (void)icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_STATUS);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_CTRL, 1U);
            for (uint32_t t = 0U; t < 200U; t++) {
                if ((icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_IPE0_PWR_STATUS) & 1U) != 0U) {
                    break;
                }
                if (ctx->ops->udelay) ctx->ops->udelay(ctx->ops->ctx, 25U);
            }
        }
        if (ctx->pil && ctx->pil->set_gdsc_hw_mode) {
            (void)ctx->pil->set_gdsc_hw_mode(ctx->pil->ctx, QCOM_CAM_HFI_PC_CORE_IPE0, 0);
        } else {
            const uint32_t gdscr = icp_rd32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_IPE_0_GDSCR, gdscr & ~QCOM_CAM_GDSCR_HW_CONTROL_BIT);
        }
        ctx->ipe_pc_active = 0U;
    }

    if ((core_mask & QCOM_CAM_HFI_PC_CORE_BPS0) != 0U) {
        const uint32_t ctrl = icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_CTRL);
        if ((ctrl & 1U) == 0U) {
            (void)icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_STATUS);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_CTRL, 1U);
            for (uint32_t t = 0U; t < 200U; t++) {
                if ((icp_rd32(ctx->ops, QCOM_CAM_REG_CPAS_TOP, SM8550_CPAS_TOP_BPS_PWR_STATUS) & 1U) != 0U) {
                    break;
                }
                if (ctx->ops->udelay) ctx->ops->udelay(ctx->ops->ctx, 25U);
            }
        }
        if (ctx->pil && ctx->pil->set_gdsc_hw_mode) {
            (void)ctx->pil->set_gdsc_hw_mode(ctx->pil->ctx, QCOM_CAM_HFI_PC_CORE_BPS0, 0);
        } else {
            const uint32_t gdscr = icp_rd32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR);
            icp_wr32(ctx->ops, QCOM_CAM_REG_CAMCC, CAMCC_BPS_GDSCR, gdscr & ~QCOM_CAM_GDSCR_HW_CONTROL_BIT);
        }
        ctx->bps_pc_active = 0U;
    }

    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_shutdown(QcomCamIcpCtx *ctx, int send_pc_prep)
{
    if (!ctx || !ctx->ops) return QCOM_CAM_ICP_ERR_ARG;

    /* Reclaim IPE0/BPS0 GDSC SW control if still handed over to firmware. */
    uint32_t active_cores = 0U;
    if (ctx->ipe_pc_active) active_cores |= QCOM_CAM_HFI_PC_CORE_IPE0;
    if (ctx->bps_pc_active) active_cores |= QCOM_CAM_HFI_PC_CORE_BPS0;
    if (active_cores != 0U) {
        (void)qcom_cam_icp_core_reclaim_from_fw(ctx, active_cores, 0);
    }

    if (send_pc_prep && ctx->booted) {
        (void)qcom_cam_icp_sys_pc_prep(ctx);
    }

    /* Mask ICP outbound IRQs before PIL teardown. */
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_MASK, 0U);

    int pil_rc = 0;
    if (ctx->pil && ctx->pil->shutdown_pil) {
        pil_rc = ctx->pil->shutdown_pil(ctx->pil->ctx, QCOM_CAM_ICP_PIL_PAS_ID);
    }

    qcom_cam_hw_disable_icp(ctx->ops);
    __atomic_store_n(&ctx->booted, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&ctx->sys_init_done, 0U, __ATOMIC_RELEASE);
    return (pil_rc == 0) ? QCOM_CAM_ICP_OK : QCOM_CAM_ICP_ERR_PIL;
}

/* ============================================================================
 * Serialized HFI v2 Circular Ring Transport (camera.ko 0x124140 / 0x1243d0)
 * ============================================================================ */

static int icp_hfi_write_cmd_locked(QcomCamIcpCtx *ctx, const void *pkt, uint32_t pkt_bytes)
{
    if (!ctx || !ctx->ops || !ctx->mem.qtbl_va || !ctx->mem.q0_cmd_va || !pkt) {
        return QCOM_CAM_ICP_ERR_ARG;
    }
    if (pkt_bytes < sizeof(QcomCamHfiPktHdr) || (pkt_bytes & 3U) != 0U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    QcomCamHfiQHdr *q0 = &ctx->mem.qtbl_va->qhdr[QCOM_CAM_HFI_Q_TYPE_CMD];
    const uint32_t qsz = icp_read_once_u32(&q0->qhdr_q_size);
    const uint32_t pkt_dw = pkt_bytes >> 2;
    if (qsz == 0U || pkt_dw >= qsz) return QCOM_CAM_ICP_ERR_ARG;

    icp_rmb(ctx);
    const uint32_t r = icp_read_once_u32(&q0->qhdr_read_idx);
    const uint32_t w = icp_read_once_u32(&q0->qhdr_write_idx);
    if (r >= qsz || w >= qsz) return QCOM_CAM_ICP_ERR_PROTO;

    /* Strictly > pkt_dw so write_idx never catches read_idx (empty == r == w). */
    const uint32_t empty = (w >= r) ? (qsz - (w - r)) : (r - w);
    if (empty <= pkt_dw) return QCOM_CAM_ICP_ERR_QFULL;

    uint32_t *ring = ctx->mem.q0_cmd_va;
    const uint8_t *src = (const uint8_t *)pkt;
    uint32_t new_w = w + pkt_dw;
    if (new_w >= qsz) {
        const uint32_t tail_dw = qsz - w;
        const uint32_t head_dw = pkt_dw - tail_dw;
        icp_memcpy(&ring[w], src, (size_t)tail_dw << 2);
        if (head_dw > 0U) {
            icp_memcpy(&ring[0], src + ((size_t)tail_dw << 2), (size_t)head_dw << 2);
        }
        new_w -= qsz;
    } else {
        icp_memcpy(&ring[w], src, (size_t)pkt_dw << 2);
    }

    /* Flush packet body before updating write_idx, then publish write_idx before doorbell. */
    icp_wmb(ctx);
    icp_write_once_u32(&q0->qhdr_write_idx, new_w);
    icp_wmb(ctx);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_HOST2ICP_SET,
             QCOM_CAM_ICP_DOORBELL_BIT);
    icp_wmb(ctx);
    ctx->tx_packets++;
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_hfi_write_cmd(QcomCamIcpCtx *ctx, const void *pkt, uint32_t pkt_bytes)
{
    if (!ctx) return QCOM_CAM_ICP_ERR_ARG;
    const uint64_t flags = icp_lock_irqsave(ctx);
    const int rc = icp_hfi_write_cmd_locked(ctx, pkt, pkt_bytes);
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

static int icp_hfi_read_queue_locked(QcomCamIcpCtx *ctx, uint32_t q_idx,
                                     uint32_t *out_words, uint32_t max_words,
                                     uint32_t *out_read_words)
{
    if (!ctx || !ctx->mem.qtbl_va || !out_words || max_words == 0U || !out_read_words) {
        return QCOM_CAM_ICP_ERR_ARG;
    }
    *out_read_words = 0U;

    uint32_t *ring = NULL;
    if (q_idx == QCOM_CAM_HFI_Q_TYPE_MSG) {
        ring = ctx->mem.q1_msg_va;
    } else if (q_idx == QCOM_CAM_HFI_Q_TYPE_DBG) {
        ring = ctx->mem.q2_dbg_va;
    } else {
        return QCOM_CAM_ICP_ERR_ARG;
    }
    if (!ring) return QCOM_CAM_ICP_ERR_STATE;

    QcomCamHfiQHdr *qh = &ctx->mem.qtbl_va->qhdr[q_idx];
    const uint32_t qsz = icp_read_once_u32(&qh->qhdr_q_size);
    if (qsz == 0U) return QCOM_CAM_ICP_ERR_PROTO;

    icp_rmb(ctx);
    const uint32_t r = icp_read_once_u32(&qh->qhdr_read_idx);
    const uint32_t w = icp_read_once_u32(&qh->qhdr_write_idx);
    if (r >= qsz || w >= qsz) return QCOM_CAM_ICP_ERR_PROTO;
    if (r == w) return QCOM_CAM_ICP_ERR_QEMPTY;

    const uint32_t avail = (w > r) ? (w - r) : (qsz - r + w);
    /* Consume complete packets only when caller buffer is smaller than avail. */
    uint32_t to_read = (avail <= max_words) ? avail : max_words;
    uint32_t cur = r;
    uint32_t copied = 0U;

    while (copied < to_read) {
        /* Peek packet size word at ring[cur] to avoid splitting a packet mid-body. */
        const uint32_t pkt_bytes = ring[cur];
        if (pkt_bytes < sizeof(QcomCamHfiPktHdr) || (pkt_bytes & 3U) != 0U) {
            return QCOM_CAM_ICP_ERR_PROTO;
        }
        const uint32_t pkt_dw = pkt_bytes >> 2;
        if (pkt_dw > (avail - copied)) {
            return QCOM_CAM_ICP_ERR_PROTO;
        }
        if (pkt_dw > (to_read - copied)) {
            if (copied == 0U) return QCOM_CAM_ICP_ERR_ARG;
            break;
        }
        const uint32_t end = cur + pkt_dw;
        if (end >= qsz) {
            const uint32_t tail_dw = qsz - cur;
            const uint32_t head_dw = pkt_dw - tail_dw;
            icp_memcpy(&out_words[copied], &ring[cur], (size_t)tail_dw << 2);
            if (head_dw > 0U) {
                icp_memcpy(&out_words[copied + tail_dw], &ring[0], (size_t)head_dw << 2);
            }
            cur = end - qsz;
        } else {
            icp_memcpy(&out_words[copied], &ring[cur], (size_t)pkt_dw << 2);
            cur = end;
        }
        copied += pkt_dw;
    }

    icp_wmb(ctx);
    icp_write_once_u32(&qh->qhdr_read_idx, cur);
    icp_wmb(ctx);
    *out_read_words = copied;
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_hfi_read_queue(QcomCamIcpCtx *ctx, uint32_t q_idx,
                                uint32_t *out_words, uint32_t max_words,
                                uint32_t *out_read_words)
{
    if (!ctx) return QCOM_CAM_ICP_ERR_ARG;
    const uint64_t flags = icp_lock_irqsave(ctx);
    const int rc = icp_hfi_read_queue_locked(ctx, q_idx, out_words, max_words, out_read_words);
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_drain_debug_queue(QcomCamIcpCtx *ctx, QcomCamIcpDbgRecord *out_recs,
                                   uint32_t max_recs, uint32_t *out_count)
{
    if (!ctx || !out_count) return QCOM_CAM_ICP_ERR_ARG;
    *out_count = 0U;
    if (!ctx->mem.q2_dbg_va) return QCOM_CAM_ICP_OK;

    uint32_t scratch[512];
    uint32_t total = 0U;
    for (;;) {
        uint32_t read_dw = 0U;
        const int rc = qcom_cam_icp_hfi_read_queue(ctx, QCOM_CAM_HFI_Q_TYPE_DBG,
                                                   scratch, 512U, &read_dw);
        if (rc == QCOM_CAM_ICP_ERR_QEMPTY) break;
        if (rc != QCOM_CAM_ICP_OK) return rc;

        uint32_t off = 0U;
        while (off < read_dw) {
            const uint32_t pkt_bytes = scratch[off];
            const uint32_t pkt_dw    = pkt_bytes >> 2;
            if (pkt_dw < (sizeof(QcomCamHfiMsgSysDebugHdr) >> 2) || off + pkt_dw > read_dw) break;

            QcomCamHfiMsgSysDebugHdr hdr;
            icp_memcpy(&hdr, &scratch[off], sizeof(hdr));
            if (hdr.ePacketType == QCOM_CAM_HFI_MSG_SYS_DEBUG && out_recs && total < max_recs) {
                QcomCamIcpDbgRecord *rec = &out_recs[total];
                icp_memzero(rec, sizeof(*rec));
                rec->msg_type          = hdr.eMsgType;
                rec->qtimer_ticks      = ((uint64_t)hdr.nTimeStampHi << 32) | (uint64_t)hdr.nTimeStampLo;
                rec->qtimer_shifted_17 = rec->qtimer_ticks >> 17;
                const uint32_t payload_avail = pkt_bytes - (uint32_t)sizeof(hdr);
                uint32_t copy_len = (hdr.nMsgSize < payload_avail) ? hdr.nMsgSize : payload_avail;
                if (copy_len > (uint32_t)(sizeof(rec->text) - 1U)) {
                    copy_len = (uint32_t)(sizeof(rec->text) - 1U);
                }
                const uint8_t *msg_ptr = ((const uint8_t *)&scratch[off]) + sizeof(hdr);
                icp_memcpy(rec->text, msg_ptr, copy_len);
                rec->text[copy_len] = '\0';
                rec->text_len = copy_len;
                total++;
            }
            off += pkt_dw;
        }
        if (out_recs && total >= max_recs) break;
    }

    *out_count = total;
    return QCOM_CAM_ICP_OK;
}

/* ============================================================================
 * HFI System Commands & Properties
 * ============================================================================ */

int qcom_cam_icp_sys_init(QcomCamIcpCtx *ctx)
{
    QcomCamHfiCmdSysSimple pkt;
    pkt.nSize       = (uint32_t)sizeof(pkt);
    pkt.ePacketType = QCOM_CAM_HFI_CMD_SYS_INIT;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_sys_ping(QcomCamIcpCtx *ctx, uint64_t client_data)
{
    QcomCamHfiCmdSysPingReset pkt;
    pkt.nSize       = (uint32_t)sizeof(pkt);
    pkt.ePacketType = QCOM_CAM_HFI_CMD_SYS_PING;
    pkt.nClientData = client_data;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_sys_reset(QcomCamIcpCtx *ctx, uint64_t client_data)
{
    QcomCamHfiCmdSysPingReset pkt;
    pkt.nSize       = (uint32_t)sizeof(pkt);
    pkt.ePacketType = QCOM_CAM_HFI_CMD_SYS_RESET;
    pkt.nClientData = client_data;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_sys_pc_prep(QcomCamIcpCtx *ctx)
{
    if (ctx) ctx->pc_prep_done = 0U;
    QcomCamHfiCmdSysSimple pkt;
    pkt.nSize       = (uint32_t)sizeof(pkt);
    pkt.ePacketType = QCOM_CAM_HFI_CMD_SYS_PC_PREP;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_set_ubwc_config_ex(QcomCamIcpCtx *ctx,
                                    uint32_t bps_fetch, uint32_t bps_write,
                                    uint32_t ipe_fetch, uint32_t ipe_write)
{
    QcomCamHfiCmdSysUbwcCfgEx pkt;
    pkt.hdr.nSize          = (uint32_t)sizeof(pkt);
    pkt.hdr.ePacketType    = QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY;
    pkt.hdr.nNumProperties = 1U;
    pkt.hdr.propId         = QCOM_CAM_HFI_PROP_SYS_UBWC_CONFIG_EX;
    pkt.bpsFetchModeCfg    = bps_fetch;
    pkt.bpsWriteModeCfg    = bps_write;
    pkt.ipeFetchModeCfg    = ipe_fetch;
    pkt.ipeWriteModeCfg    = ipe_write;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_set_fuxi_lpddr5_ubwc(QcomCamIcpCtx *ctx)
{
    /* Official Xiaomi 13 (fuxi) LPDDR5X HBB=16 values: {0x7083, 0x1620f, 0x7083, 0x1620f}. */
    return qcom_cam_icp_set_ubwc_config_ex(ctx,
                                           QCOM_CAM_ICP_UBWC_LPDDR5_FETCH,
                                           QCOM_CAM_ICP_UBWC_LPDDR5_WRITE,
                                           QCOM_CAM_ICP_UBWC_LPDDR5_FETCH,
                                           QCOM_CAM_ICP_UBWC_LPDDR5_WRITE);
}

int qcom_cam_icp_set_ipebps_pc(QcomCamIcpCtx *ctx, int enable, uint32_t core_mask)
{
    QcomCamHfiCmdSysIpeBpsPc pkt;
    pkt.hdr.nSize          = (uint32_t)sizeof(pkt);
    pkt.hdr.ePacketType    = QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY;
    pkt.hdr.nNumProperties = 1U;
    pkt.hdr.propId         = QCOM_CAM_HFI_PROP_SYS_IPEBPS_PC;
    pkt.bEnable            = enable ? 1U : 0U;
    pkt.coreinfo           = core_mask;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_set_debug_config(QcomCamIcpCtx *ctx, uint32_t dbg_mask, uint32_t dbg_mode)
{
    QcomCamHfiCmdSysDebugCfg pkt;
    pkt.hdr.nSize          = (uint32_t)sizeof(pkt);
    pkt.hdr.ePacketType    = QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY;
    pkt.hdr.nNumProperties = 1U;
    pkt.hdr.propId         = QCOM_CAM_HFI_PROP_SYS_DEBUG_CONFIG;
    pkt.nDebugConfig       = dbg_mask & QCOM_CAM_HFI_DBG_MAX_MASK;
    pkt.nDebugMode         = (dbg_mode == QCOM_CAM_HFI_DBG_MODE_QDSS_STM)
                                 ? QCOM_CAM_HFI_DBG_MODE_QDSS_STM
                                 : QCOM_CAM_HFI_DBG_MODE_Q2_RING;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

int qcom_cam_icp_set_fw_dump_level(QcomCamIcpCtx *ctx, uint32_t dump_mode)
{
    QcomCamHfiCmdSysFwDumpLevel pkt;
    pkt.hdr.nSize          = (uint32_t)sizeof(pkt);
    pkt.hdr.ePacketType    = QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY;
    pkt.hdr.nNumProperties = 1U;
    pkt.hdr.propId         = QCOM_CAM_HFI_PROP_SYS_FW_DUMP_LEVEL;
    pkt.dumpMode           = dump_mode;
    return qcom_cam_icp_hfi_write_cmd(ctx, &pkt, (uint32_t)sizeof(pkt));
}

/* ============================================================================
 * Multi-Session Handle Lifecycle & Frame Processing
 * ============================================================================ */

static int icp_send_async_direct_locked(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                        QcomCamHfiIpeBpsOpcode opcode,
                                        uint64_t user_arg1, uint64_t user_arg2,
                                        const uint32_t *direct_words, uint32_t word_cnt)
{
    if (!ctx) return QCOM_CAM_ICP_ERR_ARG;
    if (word_cnt > 0U && !direct_words) return QCOM_CAM_ICP_ERR_ARG;
    if (word_cnt > 64U) return QCOM_CAM_ICP_ERR_ARG;

    uint32_t fw_handle = 0U;
    uint32_t num_handles = 0U;
    if (opcode == QCOM_CAM_HFI_OP_MEM_MAP || opcode == QCOM_CAM_HFI_OP_MEM_UNMAP) {
        if (session_idx < QCOM_CAM_ICP_MAX_SESSIONS) {
            const QcomCamIcpSession *s = &ctx->sessions[session_idx];
            if (s->state != QCOM_CAM_ICP_SESS_FREE &&
                s->state != QCOM_CAM_ICP_SESS_CREATING &&
                s->fw_handle != 0U) {
                fw_handle = s->fw_handle;
                num_handles = 1U;
            }
        }
    } else {
        if (session_idx >= QCOM_CAM_ICP_MAX_SESSIONS) return QCOM_CAM_ICP_ERR_ARG;
        const QcomCamIcpSession *s = &ctx->sessions[session_idx];
        if (s->state == QCOM_CAM_ICP_SESS_FREE || s->state == QCOM_CAM_ICP_SESS_CREATING) {
            return QCOM_CAM_ICP_ERR_STATE;
        }
        fw_handle = s->fw_handle;
        num_handles = 1U;
    }

    uint32_t buf[9U + 64U];
    const uint32_t pkt_bytes = 36U + word_cnt * 4U;
    buf[0] = pkt_bytes;
    buf[1] = QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_DIRECT;
    buf[2] = (uint32_t)opcode;
    qcom_cam_icp_u64_split(user_arg1, &buf[3], &buf[4]);
    qcom_cam_icp_u64_split(user_arg2, &buf[5], &buf[6]);
    buf[7] = num_handles;
    buf[8] = fw_handle;
    for (uint32_t i = 0U; i < word_cnt; i++) {
        buf[9U + i] = direct_words[i];
    }

    return icp_hfi_write_cmd_locked(ctx, buf, pkt_bytes);
}

int qcom_cam_icp_create_handle(QcomCamIcpCtx *ctx, QcomCamHfiHandleType handle_type,
                               uint64_t user_cookie, uint32_t *out_session_idx)
{
    if (!ctx || !out_session_idx || !icp_handle_type_valid(handle_type)) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    const uint64_t flags = icp_lock_irqsave(ctx);
    uint32_t slot = QCOM_CAM_ICP_MAX_SESSIONS;
    for (uint32_t i = 0U; i < QCOM_CAM_ICP_MAX_SESSIONS; i++) {
        if (ctx->sessions[i].state == QCOM_CAM_ICP_SESS_FREE) {
            slot = i;
            break;
        }
    }
    if (slot == QCOM_CAM_ICP_MAX_SESSIONS) {
        icp_unlock_irqrestore(ctx, flags);
        return QCOM_CAM_ICP_ERR_NOSLOT;
    }

    QcomCamIcpSession *s = &ctx->sessions[slot];
    icp_memzero(s, sizeof(*s));
    s->handle_type = handle_type;
    s->user_cookie = user_cookie;
    __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_CREATING, __ATOMIC_RELEASE);

    QcomCamHfiCmdCreateHandle pkt;
    pkt.nSize       = (uint32_t)sizeof(pkt);
    pkt.ePacketType = QCOM_CAM_HFI_CMD_IPEBPS_CREATE_HANDLE;
    pkt.eHandleType = (uint32_t)handle_type;
    qcom_cam_icp_u64_split((uint64_t)slot, &pkt.userArg1Lo, &pkt.userArg1Hi);
    qcom_cam_icp_u64_split(user_cookie,    &pkt.userArg2Lo, &pkt.userArg2Hi);

    const int rc = icp_hfi_write_cmd_locked(ctx, &pkt, (uint32_t)sizeof(pkt));
    if (rc != QCOM_CAM_ICP_OK) {
        __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_FREE, __ATOMIC_RELEASE);
        icp_unlock_irqrestore(ctx, flags);
        return rc;
    }

    *out_session_idx = slot;
    icp_unlock_irqrestore(ctx, flags);
    return QCOM_CAM_ICP_OK;
}

int qcom_cam_icp_config_io(QcomCamIcpCtx *ctx, uint32_t session_idx,
                           uint32_t config_io_iova, uint64_t user_cookie)
{
    if (!ctx || session_idx >= QCOM_CAM_ICP_MAX_SESSIONS || config_io_iova == 0U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    const uint64_t flags = icp_lock_irqsave(ctx);
    QcomCamIcpSession *s = &ctx->sessions[session_idx];
    if (s->state != QCOM_CAM_ICP_SESS_READY && s->state != QCOM_CAM_ICP_SESS_CONFIGURED) {
        icp_unlock_irqrestore(ctx, flags);
        return QCOM_CAM_ICP_ERR_STATE;
    }

    QcomCamHfiCmdAsync pkt;
    icp_memzero(&pkt, sizeof(pkt));
    pkt.nSize       = (uint32_t)sizeof(pkt); /* 40 B */
    pkt.ePacketType = QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_INDIRECT;
    pkt.eCmdOpcode  = icp_is_bps_handle(s->handle_type)
                          ? (uint32_t)QCOM_CAM_HFI_OP_BPS_CONFIG_IO
                          : (uint32_t)QCOM_CAM_HFI_OP_IPE_CONFIG_IO;
    qcom_cam_icp_u64_split((uint64_t)session_idx, &pkt.userArg1Lo, &pkt.userArg1Hi);
    qcom_cam_icp_u64_split(user_cookie,           &pkt.userArg2Lo, &pkt.userArg2Hi);
    pkt.nNumHandles          = 1U;
    pkt.hHandles[0]          = s->fw_handle;
    pkt.payload.indirectAddr = config_io_iova;

    const int rc = icp_hfi_write_cmd_locked(ctx, &pkt, (uint32_t)sizeof(pkt));
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_submit_frame_indirect(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                       uint32_t frame_proc_iova, uint32_t req_id,
                                       uint64_t frame_cookie)
{
    if (!ctx || session_idx >= QCOM_CAM_ICP_MAX_SESSIONS || frame_proc_iova == 0U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }

    const uint64_t flags = icp_lock_irqsave(ctx);
    QcomCamIcpSession *s = &ctx->sessions[session_idx];
    if (s->state != QCOM_CAM_ICP_SESS_CONFIGURED) {
        icp_unlock_irqrestore(ctx, flags);
        return QCOM_CAM_ICP_ERR_STATE;
    }

    QcomCamHfiCmdAsync pkt;
    icp_memzero(&pkt, sizeof(pkt));
    pkt.nSize       = (uint32_t)sizeof(pkt); /* 40 B */
    pkt.ePacketType = QCOM_CAM_HFI_CMD_IPEBPS_ASYNC_INDIRECT;
    pkt.eCmdOpcode  = icp_is_bps_handle(s->handle_type)
                          ? (uint32_t)QCOM_CAM_HFI_OP_BPS_FRAME_PROCESS
                          : (uint32_t)QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS;
    qcom_cam_icp_u64_split((uint64_t)session_idx, &pkt.userArg1Lo, &pkt.userArg1Hi);
    qcom_cam_icp_u64_split(frame_cookie,          &pkt.userArg2Lo, &pkt.userArg2Hi);
    pkt.nNumHandles          = 1U;
    pkt.hHandles[0]          = s->fw_handle;
    pkt.payload.indirectAddr = frame_proc_iova;

    const int rc = icp_hfi_write_cmd_locked(ctx, &pkt, (uint32_t)sizeof(pkt));
    if (rc == QCOM_CAM_ICP_OK) {
        s->in_flight_frames++;
        s->last_req_id = req_id;
    }
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_send_async_direct(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                   QcomCamHfiIpeBpsOpcode opcode,
                                   uint64_t user_arg1, uint64_t user_arg2,
                                   const uint32_t *direct_words, uint32_t word_cnt)
{
    if (!ctx) return QCOM_CAM_ICP_ERR_ARG;
    const uint64_t flags = icp_lock_irqsave(ctx);
    const int rc = icp_send_async_direct_locked(ctx, session_idx, opcode,
                                                user_arg1, user_arg2,
                                                direct_words, word_cnt);
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_abort_requests(QcomCamIcpCtx *ctx, uint32_t session_idx,
                                const uint32_t *req_ids, uint32_t req_cnt,
                                uint64_t user_cookie)
{
    if (!ctx || session_idx >= QCOM_CAM_ICP_MAX_SESSIONS || !req_ids || req_cnt == 0U || req_cnt > 32U) {
        return QCOM_CAM_ICP_ERR_ARG;
    }
    uint32_t payload[1U + 32U];
    payload[0] = req_cnt;
    for (uint32_t i = 0U; i < req_cnt; i++) payload[1U + i] = req_ids[i];

    const uint64_t flags = icp_lock_irqsave(ctx);
    const QcomCamIcpSession *s = &ctx->sessions[session_idx];
    const QcomCamHfiIpeBpsOpcode op = icp_is_bps_handle(s->handle_type)
                                          ? QCOM_CAM_HFI_OP_BPS_ABORT
                                          : QCOM_CAM_HFI_OP_IPE_ABORT;
    const int rc = icp_send_async_direct_locked(ctx, session_idx, op,
                                                (uint64_t)session_idx, user_cookie,
                                                payload, 1U + req_cnt);
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_destroy_handle(QcomCamIcpCtx *ctx, uint32_t session_idx, uint64_t user_cookie)
{
    if (!ctx || session_idx >= QCOM_CAM_ICP_MAX_SESSIONS) return QCOM_CAM_ICP_ERR_ARG;

    const uint64_t flags = icp_lock_irqsave(ctx);
    QcomCamIcpSession *s = &ctx->sessions[session_idx];
    if (s->state == QCOM_CAM_ICP_SESS_FREE || s->state == QCOM_CAM_ICP_SESS_CREATING) {
        icp_unlock_irqrestore(ctx, flags);
        return QCOM_CAM_ICP_ERR_STATE;
    }

    const QcomCamHfiIpeBpsOpcode op = icp_is_bps_handle(s->handle_type)
                                          ? QCOM_CAM_HFI_OP_BPS_DESTROY
                                          : QCOM_CAM_HFI_OP_IPE_DESTROY;
    const QcomCamIcpSessionState prev_state = s->state;
    __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_DESTROYING, __ATOMIC_RELEASE);

    /* DESTROY is a 36-byte DIRECT async packet with zero trailing payload words. */
    const int rc = icp_send_async_direct_locked(ctx, session_idx, op,
                                                (uint64_t)session_idx, user_cookie,
                                                NULL, 0U);
    if (rc != QCOM_CAM_ICP_OK) {
        __atomic_store_n(&s->state, prev_state, __ATOMIC_RELEASE);
    }
    icp_unlock_irqrestore(ctx, flags);
    return rc;
}

int qcom_cam_icp_mem_map(QcomCamIcpCtx *ctx, int is_unmap, uint64_t user_arg,
                         const QcomCamHfiMemMapRegion *regions, uint32_t count)
{
    if (!ctx || !regions || count == 0U || count > 16U) return QCOM_CAM_ICP_ERR_ARG;

    uint32_t payload[3U + 32U];
    qcom_cam_icp_u64_split(user_arg, &payload[0], &payload[1]);
    payload[2] = count;
    for (uint32_t i = 0U; i < count; i++) {
        payload[3U + i * 2U]      = regions[i].swBufferBaseAddr;
        payload[3U + i * 2U + 1U] = regions[i].swBufferSize;
    }

    return qcom_cam_icp_send_async_direct(ctx, QCOM_CAM_ICP_MAX_SESSIONS,
                                          is_unmap ? QCOM_CAM_HFI_OP_MEM_UNMAP : QCOM_CAM_HFI_OP_MEM_MAP,
                                          user_arg, 0ULL, payload, 3U + count * 2U);
}

/* ============================================================================
 * GIC_SPI 463 Interrupt Handler & Message Demultiplexer (Callbacks Run Unlocked!)
 * ============================================================================ */

#define ICP_IRQ_CB_BATCH_CAP 16U

typedef enum IcpPendingCbKind {
    ICP_CB_NONE          = 0U,
    ICP_CB_SYS_INIT      = 1U,
    ICP_CB_CREATE_HANDLE = 2U,
    ICP_CB_CONFIG_IO     = 3U,
    ICP_CB_FRAME_DONE    = 4U,
    ICP_CB_DESTROY       = 5U,
    ICP_CB_ERROR         = 6U,
} IcpPendingCbKind;

typedef struct IcpPendingCb {
    IcpPendingCbKind          kind;
    uint32_t                  a;
    uint32_t                  b;
    uint32_t                  c;
    uint32_t                  d;
    uint64_t                  cookie;
    QcomCamHfiSystemSupported caps;
} IcpPendingCb;

static void icp_flush_callbacks(const QcomCamIcpEventCallbacks *cb,
                                const IcpPendingCb *cbs, uint32_t cnt)
{
    if (!cb || !cbs) return;
    for (uint32_t i = 0U; i < cnt; i++) {
        const IcpPendingCb *it = &cbs[i];
        switch (it->kind) {
        case ICP_CB_SYS_INIT:
            if (cb->on_sys_init_done) cb->on_sys_init_done(cb->ctx, it->a, &it->caps);
            break;
        case ICP_CB_CREATE_HANDLE:
            if (cb->on_create_handle_done) cb->on_create_handle_done(cb->ctx, it->a, it->b, it->c);
            break;
        case ICP_CB_CONFIG_IO:
            if (cb->on_config_io_done) cb->on_config_io_done(cb->ctx, it->a, it->b, it->c, it->d);
            break;
        case ICP_CB_FRAME_DONE:
            if (cb->on_frame_done) cb->on_frame_done(cb->ctx, it->a, it->cookie, it->b, it->c, it->d);
            break;
        case ICP_CB_DESTROY:
            if (cb->on_destroy_done) cb->on_destroy_done(cb->ctx, it->a, it->b);
            break;
        case ICP_CB_ERROR:
            if (cb->on_error) cb->on_error(cb->ctx, it->a, it->b, it->c, it->d);
            break;
        default:
            break;
        }
    }
}

static void icp_process_packet_locked(QcomCamIcpCtx *ctx, const uint32_t *words,
                                      uint32_t pkt_dw, QcomCamIcpIrqEvent *ev,
                                      IcpPendingCb *cbs, uint32_t *cb_cnt)
{
    const uint32_t pkt_bytes = pkt_dw * 4U;
    const uint32_t pkt_type  = words[1];

    ev->packets_processed++;
    ctx->rx_packets++;

    switch (pkt_type) {
    case QCOM_CAM_HFI_MSG_SYS_INIT_DONE: {
        if (pkt_bytes < 16U) break;
        const uint32_t err = words[2];
        const uint32_t num_props = words[3];
        if (err == QCOM_CAM_HFI_ERR_NONE) {
            if (num_props >= 1U && pkt_bytes >= 20U + sizeof(QcomCamHfiSystemSupported)) {
                icp_memcpy(&ctx->caps, &words[5], sizeof(ctx->caps));
            }
            __atomic_store_n(&ctx->sys_init_done, 1U, __ATOMIC_RELEASE);
        }
        ev->sys_init_done = 1U;
        if (ctx->cb.on_sys_init_done && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
            IcpPendingCb *dst = &cbs[(*cb_cnt)++];
            icp_memzero(dst, sizeof(*dst));
            dst->kind = ICP_CB_SYS_INIT;
            dst->a    = err;
            dst->caps = ctx->caps;
        }
        break;
    }
    case QCOM_CAM_HFI_MSG_SYS_PC_PREP_DONE: {
        if (pkt_bytes >= 12U && words[2] == QCOM_CAM_HFI_ERR_NONE) {
            __atomic_store_n(&ctx->pc_prep_done, 1U, __ATOMIC_RELEASE);
        }
        ev->pc_prep_done = 1U;
        break;
    }
    case QCOM_CAM_HFI_MSG_SYS_PING_ACK: {
        if (pkt_bytes >= 16U) {
            ctx->last_pong_cookie = qcom_cam_icp_u64_join(words[2], words[3]);
            ev->ping_ack = 1U;
        }
        break;
    }
    case QCOM_CAM_HFI_MSG_SYS_RESET_ACK: {
        if (pkt_bytes >= 16U) {
            ctx->last_reset_cookie = qcom_cam_icp_u64_join(words[2], words[3]);
            ev->reset_ack = 1U;
        }
        break;
    }
    case QCOM_CAM_HFI_MSG_EVENT_NOTIFY: {
        if (pkt_bytes < 24U) break;
        const uint32_t sess_id  = words[2];
        const uint32_t event_id = words[3];
        const uint32_t data1    = words[4];
        const uint32_t data2    = words[5];
        ev->error_count++;
        if (event_id == QCOM_CAM_HFI_EVENT_SYS_ERROR) {
            ctx->last_sys_error = data1 ? data1 : 1U;
            icp_snapshot_sfr(ctx);
        }
        if (ctx->cb.on_error && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
            IcpPendingCb *dst = &cbs[(*cb_cnt)++];
            icp_memzero(dst, sizeof(*dst));
            dst->kind = ICP_CB_ERROR;
            dst->a    = sess_id;
            dst->b    = event_id;
            dst->c    = data1;
            dst->d    = data2;
        }
        break;
    }
    case QCOM_CAM_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK: {
        if (pkt_bytes < sizeof(QcomCamHfiMsgCreateHandleAck)) break;
        QcomCamHfiMsgCreateHandleAck ack;
        icp_memcpy(&ack, words, sizeof(ack));
        const uint32_t slot = (uint32_t)(ack.nUserArg1 & 0xFFFFFFFFULL);
        if (slot < QCOM_CAM_ICP_MAX_SESSIONS) {
            QcomCamIcpSession *s = &ctx->sessions[slot];
            s->last_error = ack.eErrorType;
            if (ack.eErrorType == QCOM_CAM_HFI_ERR_NONE) {
                s->fw_handle = ack.hHandle;
                __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_READY, __ATOMIC_RELEASE);
            } else {
                __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_FREE, __ATOMIC_RELEASE);
            }
        }
        ev->create_done_count++;
        if (ctx->cb.on_create_handle_done && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
            IcpPendingCb *dst = &cbs[(*cb_cnt)++];
            icp_memzero(dst, sizeof(*dst));
            dst->kind = ICP_CB_CREATE_HANDLE;
            dst->a    = slot;
            dst->b    = ack.hHandle;
            dst->c    = ack.eErrorType;
        }
        break;
    }
    case QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK:
    case QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK: {
        if (pkt_bytes < 32U) break;
        const uint32_t op   = words[2];
        const uint64_t arg1 = qcom_cam_icp_u64_join(words[3], words[4]);
        const uint64_t arg2 = qcom_cam_icp_u64_join(words[5], words[6]);
        const uint32_t err  = words[7];
        const uint32_t slot = (uint32_t)(arg1 & 0xFFFFFFFFULL);
        const uint32_t payload_bytes = (pkt_bytes > 32U) ? (pkt_bytes - 32U) : 0U;

        if (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO || op == QCOM_CAM_HFI_OP_BPS_CONFIG_IO) {
            uint32_t scratch_sz = 0U;
            uint32_t cdm_sz     = 0U;
            if (op == QCOM_CAM_HFI_OP_IPE_CONFIG_IO && payload_bytes >= 8U) {
                /* IpeConfigIoResult: { scratchMemSize, cdmBufferSize } */
                scratch_sz = words[8];
                cdm_sz     = words[9];
            } else if (op == QCOM_CAM_HFI_OP_BPS_CONFIG_IO && payload_bytes >= 8U) {
                /* BpsConfigIoResult: { cdmBufferSize, scratchMemSize } (reversed!) */
                cdm_sz     = words[8];
                scratch_sz = words[9];
            }
            if (slot < QCOM_CAM_ICP_MAX_SESSIONS) {
                QcomCamIcpSession *s = &ctx->sessions[slot];
                s->last_error = err;
                if (err == QCOM_CAM_HFI_ERR_NONE) {
                    s->scratch_mem_size = scratch_sz;
                    s->cdm_buf_size     = cdm_sz;
                    __atomic_store_n(&s->state, QCOM_CAM_ICP_SESS_CONFIGURED, __ATOMIC_RELEASE);
                }
            }
            ev->config_done_count++;
            if (ctx->cb.on_config_io_done && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
                IcpPendingCb *dst = &cbs[(*cb_cnt)++];
                icp_memzero(dst, sizeof(*dst));
                dst->kind = ICP_CB_CONFIG_IO;
                dst->a    = slot;
                dst->b    = scratch_sz;
                dst->c    = cdm_sz;
                dst->d    = err;
            }
        } else if (op == QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS || op == QCOM_CAM_HFI_OP_BPS_FRAME_PROCESS) {
            uint32_t hang_sz   = 0U;
            uint32_t hang_addr = 0U;
            if (payload_bytes >= 8U) {
                hang_sz   = words[8];
                hang_addr = words[9];
            }
            if (slot < QCOM_CAM_ICP_MAX_SESSIONS) {
                QcomCamIcpSession *s = &ctx->sessions[slot];
                s->last_error     = err;
                s->last_hang_size = hang_sz;
                s->last_hang_addr = hang_addr;
                if (s->in_flight_frames > 0U) s->in_flight_frames--;
                if (err == QCOM_CAM_HFI_ERR_NONE) s->completed_frames++;
            }
            if (err != QCOM_CAM_HFI_ERR_NONE) ev->error_count++;
            ev->frame_done_count++;
            if (ctx->cb.on_frame_done && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
                IcpPendingCb *dst = &cbs[(*cb_cnt)++];
                icp_memzero(dst, sizeof(*dst));
                dst->kind   = ICP_CB_FRAME_DONE;
                dst->a      = slot;
                dst->b      = err;
                dst->c      = hang_addr;
                dst->d      = hang_sz;
                dst->cookie = arg2;
            }
        } else if (op == QCOM_CAM_HFI_OP_IPE_DESTROY || op == QCOM_CAM_HFI_OP_BPS_DESTROY) {
            if (slot < QCOM_CAM_ICP_MAX_SESSIONS) {
                icp_memzero(&ctx->sessions[slot], sizeof(ctx->sessions[slot]));
            }
            ev->destroy_done_count++;
            if (ctx->cb.on_destroy_done && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
                IcpPendingCb *dst = &cbs[(*cb_cnt)++];
                icp_memzero(dst, sizeof(*dst));
                dst->kind = ICP_CB_DESTROY;
                dst->a    = slot;
                dst->b    = err;
            }
        } else if (err != QCOM_CAM_HFI_ERR_NONE) {
            ev->error_count++;
            if (ctx->cb.on_error && *cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
                IcpPendingCb *dst = &cbs[(*cb_cnt)++];
                icp_memzero(dst, sizeof(*dst));
                dst->kind = ICP_CB_ERROR;
                dst->a    = slot;
                dst->b    = op;
                dst->c    = err;
                dst->d    = 0U;
            }
        }
        break;
    }
    default:
        break;
    }
}

int qcom_cam_icp_handle_irq(QcomCamIcpCtx *ctx, QcomCamIcpIrqEvent *ev)
{
    if (!ctx || !ctx->ops || !ev) return 0;
    icp_memzero(ev, sizeof(*ev));

    IcpPendingCb cbs[ICP_IRQ_CB_BATCH_CAP];
    uint32_t cb_cnt = 0U;
    QcomCamIcpEventCallbacks cb_copy;

    uint64_t flags = icp_lock_irqsave(ctx);
    cb_copy = ctx->cb;

    const uint32_t st = icp_rd32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS);
    ev->ob_irq_status = st;
    if (st == 0U) {
        icp_unlock_irqrestore(ctx, flags);
        return 0;
    }

    /* Exact camera.ko cam_icp_v2_handle_irq (0x11e44c): write CLEAR then immediately write CMD=0x2! */
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CLEAR, st);
    icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_CIRQ, QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD, QCOM_CAM_ICP_OB_IRQ_CMD_CLEAR);
    ev->handled = 1U;

    /* Handle WDOG0 bark/bite (bit 4 = 0x10). */
    if ((st & QCOM_CAM_ICP_OB_IRQ_WDOG0) != 0U) {
        icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_WD0, QCOM_CAM_ICP_WD0_CTL, 0U);
        icp_wr32(ctx->ops, QCOM_CAM_REG_ICP_WD0, QCOM_CAM_ICP_WD0_CLR, 1U);
        __atomic_store_n(&ctx->wdog_tripped, 1U, __ATOMIC_RELEASE);
        ev->wdog_bark     = 1U;
        ev->error_count++;
        icp_snapshot_sfr(ctx);
        if (cb_copy.on_error && cb_cnt < ICP_IRQ_CB_BATCH_CAP) {
            IcpPendingCb *dst = &cbs[cb_cnt++];
            icp_memzero(dst, sizeof(*dst));
            dst->kind = ICP_CB_ERROR;
            dst->a    = 0U;
            dst->b    = QCOM_CAM_HFI_EVENT_SYS_ERROR;
            dst->c    = st;
            dst->d    = 0xBAD0U;
        }
    }

    /* Drain Q1 message ring on HFI MSG IRQ (bit 2 = 0x04) under icp_lock,
     * dispatching callbacks strictly OUTSIDE the spinlock! */
    if ((st & QCOM_CAM_ICP_OB_IRQ_HFI_MSG) != 0U) {
        uint32_t scratch[512];
        for (;;) {
            uint32_t read_dw = 0U;
            const int rc = icp_hfi_read_queue_locked(ctx, QCOM_CAM_HFI_Q_TYPE_MSG,
                                                     scratch, 512U, &read_dw);
            if (rc == QCOM_CAM_ICP_ERR_QEMPTY) break;
            if (rc != QCOM_CAM_ICP_OK) {
                ev->error_count++;
                break;
            }
            uint32_t off = 0U;
            while (off < read_dw) {
                const uint32_t pkt_bytes = scratch[off];
                const uint32_t pkt_dw    = pkt_bytes >> 2;
                if (pkt_dw < 2U || off + pkt_dw > read_dw) {
                    ev->error_count++;
                    break;
                }
                if (cb_cnt >= ICP_IRQ_CB_BATCH_CAP) {
                    icp_unlock_irqrestore(ctx, flags);
                    icp_flush_callbacks(&cb_copy, cbs, cb_cnt);
                    cb_cnt = 0U;
                    flags = icp_lock_irqsave(ctx);
                    cb_copy = ctx->cb;
                }
                icp_process_packet_locked(ctx, &scratch[off], pkt_dw, ev, cbs, &cb_cnt);
                off += pkt_dw;
            }
        }
    }

    icp_unlock_irqrestore(ctx, flags);
    if (cb_cnt > 0U) {
        icp_flush_callbacks(&cb_copy, cbs, cb_cnt);
    }
    return 1;
}
