/*
 * cam_icp_ipe_host.c - Host ASan+UBSan unit tests for PR #13:
 *   1. Byte-exact DWARF struct sizes & offsets (CAMERA_ICP.elf HFI, IPE 680, BPS 680, Striping, Gyro ABI)
 *   2. ICP v2 TZ PIL boot (PAS_ID=0x21), icp_csr GP_0..18, icp_cirq OB_IRQ_MASK=0x14 / OB_IRQ_CMD=2,
 *      CPAS_PWR_CTRL (+0x40 IPE0 / +0x48 BPS0) GDSC HW handover & reclaim, HFI_PROPERTY_SYS_IPEBPS_PC (5)
 *   3. HFI v2 Q0/Q1/Q2 circular ring wrap-around, SYS_INIT, PING/PONG, RESET, PC_PREP,
 *      UBWC_CONFIG_EX = {0x7083, 0x1620f, 0x7083, 0x1620f}, DBG Q2 timestamp >> 17, WDOG0 + SFR crash dump
 *   4. Multi-session concurrent IPE_RT + IPE_NRT + BPS_RT handle create/config_io/submit/done/abort/destroy
 *      (verifying reversed IpeConfigIoResult vs BpsConfigIoResult field ordering!)
 *   5. IPE 680 ICA411 cooperative OIS+EIS pure-integer grid generation:
 *      - Identity check (0 gyro, 0 Hall, 0 rot, 0 LDC -> exact centers)
 *      - 90 deg CW Rear, 270 deg CW Front, 270 deg + H-mirror Selfie exact corner mappings
 *      - Rolling-shutter 400 Hz QTimer gyro + 509.89 Hz BU24721 OIS Hall subtraction (zero double-correction!)
 *      - Brown-Conrady radial/tangential LDC
 *      - Even/odd DMI Sel 2 & Sel 3 packing (((grid_x & 0x3ffff) << 18) | (grid_y & 0x3ffff))
 *      - HW GRID_TRANSFORM_GEOMETRY 0 = 35x27 (945 pts), 1 = 67x51 (3,417 pts) & CDM emission
 *   6. IPE 680 simultaneous Display + Video + App zero-copy Linear NV12 outputs from UBWC 4.0 TP10,
 *      4-slot TF22 TNR reference ring, LTM20 night cutoff, CC14 dynamic Q_FACTOR (OV32C Q9!),
 *      Xiaomi 13 0.45x Wide/Ultra ASF35 override vs 1.00x Tele/Front
 *   7. BPS 680 offline 50MP/32MP still & 4th-cam config + BLS12 (OV32C BL=2!) + WB21 + CDM emission
 *   8. SFE 780 inline 2-exp & 3-exp sHDR + XCFA remosaic RT-CDM 2.1 emission (CHANGE_BASE 0x09E000 / 0x0A6000)
 *   9. Unified IPE 680 (336 px) / BPS 680 (448 px) striping continuity across 4K/8K/50MP & portrait rotation
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "QcomCamIcpHfi.h"
#include "QcomCamIpeBps.h"

/* ============================================================================
 * Mock ICP / CAMCC / CPAS Hardware & Firmware Responder
 * ============================================================================ */
typedef struct FakeIcpHw {
    uint32_t camcc[0x20000U / 4U];
    uint32_t cpas[0x1000U / 4U];
    uint32_t csr[0x400U / 4U];
    uint32_t cirq[0x400U / 4U];
    uint32_t wd0[0x1000U / 4U];

    uint32_t pil_load_calls;
    uint32_t pil_shutdown_calls;
    uint32_t pil_last_pas_id;
    uint64_t pil_last_iova;
    uint32_t pil_last_size;
    uint32_t gdsc_hw_calls;
    uint32_t gdsc_sw_calls;
    uint32_t wmb_calls;
    uint32_t rmb_calls;
    uint32_t doorbells;
    uint32_t ob_irq_clear_latched;
    int      fail_pil_load;
    int      simulate_fw_ready;

    /* Callback counters */
    uint32_t cb_sys_init_cnt;
    uint32_t cb_create_cnt;
    uint32_t cb_config_cnt;
    uint32_t cb_frame_cnt;
    uint32_t cb_destroy_cnt;
    uint32_t cb_error_cnt;
    uint64_t cb_last_frame_cookie;
    uint32_t cb_last_scratch;
    uint32_t cb_last_cdm;

    /* P0-5: Spinlock serialization & callback-unlocked verification */
    uint32_t lock_depth;
    uint32_t lock_acquires;
    uint32_t lock_releases;
} FakeIcpHw;

static uint32_t icp_mock_rd32(void *ctx, uint32_t region, uint32_t off)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    if (region == QCOM_CAM_REG_CAMCC) {
        /* Return locked PLL + ready CBCR/GDSCR when queried by qcom_cam_hw_enable_icp */
        if (off == CAMCC_PLL9_BASE + CAMCC_PLL_MODE) return (1U << 31) | 7U;
        if (off == CAMCC_ICP_CLK_SRC) return 0U; /* CMD_RCGR update done */
        if (off == CAMCC_ICP_AHB_CBCR || off == CAMCC_ICP_CBCR || off == CAMCC_QDSS_DEBUG_XO_CBCR) {
            return hw->camcc[off / 4U] & ~(1U << 31); /* CLK_OFF=0 */
        }
        return hw->camcc[off / 4U];
    }
    if (region == QCOM_CAM_REG_CPAS_TOP) return hw->cpas[off / 4U];
    if (region == QCOM_CAM_REG_ICP_CSR)  return hw->csr[off / 4U];
    if (region == QCOM_CAM_REG_ICP_CIRQ) return hw->cirq[off / 4U];
    if (region == QCOM_CAM_REG_ICP_WD0)  return hw->wd0[off / 4U];
    return 0U;
}

static void icp_mock_wr32(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    if (region == QCOM_CAM_REG_CAMCC) {
        hw->camcc[off / 4U] = val;
        return;
    }
    if (region == QCOM_CAM_REG_CPAS_TOP) {
        hw->cpas[off / 4U] = val;
        return;
    }
    if (region == QCOM_CAM_REG_ICP_CSR) {
        hw->csr[off / 4U] = val;
        /* When Host writes GP_2 = 1, mock Xtensa FW responds by setting GP_1, GP_9, GP_3 = 1! */
        if (off == QCOM_CAM_ICP_CSR_GP2_HOST_INIT && val == 1U && hw->simulate_fw_ready) {
            hw->csr[QCOM_CAM_ICP_CSR_GP1_FW_VERSION / 4U]   = 0x01000089U; /* 1.0-00137 */
            hw->csr[QCOM_CAM_ICP_CSR_GP9_API_VERSION / 4U]  = 0x00020001U;
            hw->csr[QCOM_CAM_ICP_CSR_GP3_FW_INIT_DONE / 4U] = 1U;
        }
        return;
    }
    if (region == QCOM_CAM_REG_ICP_CIRQ) {
        hw->cirq[off / 4U] = val;
        if (off == QCOM_CAM_ICP_CIRQ_HOST2ICP_SET && (val & 1U) != 0U) {
            hw->doorbells++;
            hw->cirq[QCOM_CAM_ICP_CIRQ_HOST2ICP_STATUS / 4U] |= val;
        }
        if (off == QCOM_CAM_ICP_CIRQ_OB_IRQ_CMD && val == QCOM_CAM_ICP_OB_IRQ_CMD_CLEAR) {
            hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] &= ~hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_CLEAR / 4U];
            hw->ob_irq_clear_latched++;
        }
        return;
    }
    if (region == QCOM_CAM_REG_ICP_WD0) {
        hw->wd0[off / 4U] = val;
    }
}

static void icp_mock_udelay(void *ctx, uint32_t us) { (void)ctx; (void)us; }

static int mock_pil_load(void *ctx, uint32_t pas_id, uint64_t fw_iova_base, uint32_t fw_size_bytes)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    hw->pil_load_calls++;
    hw->pil_last_pas_id = pas_id;
    hw->pil_last_iova   = fw_iova_base;
    hw->pil_last_size   = fw_size_bytes;
    return hw->fail_pil_load ? -1 : 0;
}

static int mock_pil_shutdown(void *ctx, uint32_t pas_id)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    hw->pil_shutdown_calls++;
    hw->pil_last_pas_id = pas_id;
    return 0;
}

static int mock_set_gdsc_hw(void *ctx, uint32_t core_mask, int hw_mode)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    (void)core_mask;
    if (hw_mode) hw->gdsc_hw_calls++;
    else         hw->gdsc_sw_calls++;
    return 0;
}

static void mock_wmb(void *ctx) { ((FakeIcpHw *)ctx)->wmb_calls++; }
static void mock_rmb(void *ctx) { ((FakeIcpHw *)ctx)->rmb_calls++; }

static uint64_t mock_icp_lock_irqsave(void *ctx)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U); /* Must NEVER recursively re-acquire non-reentrant spinlock! */
    hw->lock_depth++;
    hw->lock_acquires++;
    return 0x5AULL;
}

static void mock_icp_unlock_irqrestore(void *ctx, uint64_t flags)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(flags == 0x5AULL && hw->lock_depth == 1U);
    hw->lock_depth--;
    hw->lock_releases++;
}

static void cb_sys_init(void *ctx, uint32_t err, const QcomCamHfiSystemSupported *caps)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U); /* P0-5: Callbacks MUST run strictly outside icp_lock! */
    assert(err == 0U && caps != NULL);
    hw->cb_sys_init_cnt++;
}
static void cb_create(void *ctx, uint32_t slot, uint32_t h, uint32_t err)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U);
    (void)slot; (void)h; (void)err;
    hw->cb_create_cnt++;
}
static void cb_config(void *ctx, uint32_t slot, uint32_t scratch, uint32_t cdm, uint32_t err)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U);
    (void)slot; (void)err;
    hw->cb_config_cnt++;
    hw->cb_last_scratch = scratch;
    hw->cb_last_cdm     = cdm;
}
static void cb_frame(void *ctx, uint32_t slot, uint64_t cookie, uint32_t err, uint32_t ha, uint32_t hs)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U);
    (void)slot; (void)err; (void)ha; (void)hs;
    hw->cb_frame_cnt++;
    hw->cb_last_frame_cookie = cookie;
}
static void cb_destroy(void *ctx, uint32_t slot, uint32_t err)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U);
    (void)slot; (void)err;
    hw->cb_destroy_cnt++;
}
static void cb_error(void *ctx, uint32_t sid, uint32_t eid, uint32_t d1, uint32_t d2)
{
    FakeIcpHw *hw = (FakeIcpHw *)ctx;
    assert(hw->lock_depth == 0U);
    (void)sid; (void)eid; (void)d1; (void)d2;
    hw->cb_error_cnt++;
}

/* Helper: push a firmware-originated packet into Q1 or Q2 ring with full wrap-around support */
static void fake_fw_push_ring(QcomCamHfiQueueTable *qt, uint32_t q_idx, uint32_t *ring,
                              const void *pkt, uint32_t pkt_bytes)
{
    QcomCamHfiQHdr *qh = &qt->qhdr[q_idx];
    const uint32_t qsz = qh->qhdr_q_size;
    const uint32_t dw  = pkt_bytes >> 2;
    uint32_t w = qh->qhdr_write_idx;
    const uint32_t *src = (const uint32_t *)pkt;
    for (uint32_t i = 0U; i < dw; i++) {
        ring[w] = src[i];
        w = (w + 1U) % qsz;
    }
    qh->qhdr_write_idx = w;
}

/* Helper: pop a host-submitted packet from Q0 ring with full wrap-around support */
static uint32_t fake_fw_pop_q0(QcomCamHfiQueueTable *qt, uint32_t *ring, uint32_t *out, uint32_t max_dw)
{
    QcomCamHfiQHdr *q0 = &qt->qhdr[QCOM_CAM_HFI_Q_TYPE_CMD];
    const uint32_t qsz = q0->qhdr_q_size;
    uint32_t r = q0->qhdr_read_idx;
    const uint32_t w = q0->qhdr_write_idx;
    if (r == w) return 0U;
    const uint32_t pkt_bytes = ring[r];
    const uint32_t dw = pkt_bytes >> 2;
    assert(dw >= 2U && dw <= max_dw);
    for (uint32_t i = 0U; i < dw; i++) {
        out[i] = ring[r];
        r = (r + 1U) % qsz;
    }
    q0->qhdr_read_idx = r;
    return dw;
}

/* ============================================================================
 * Test 1: DWARF Struct Size/Offset Verification + Boot + HFI Ring Wrap + Multi-Session
 * ============================================================================ */
static void test_icp_pil_hfi_and_sessions(void)
{
    /* Runtime cross-check of DWARF sizes & offsets (in addition to compile-time _Static_assert) */
    assert(sizeof(QcomCamHfiQtblHdr) == 0x18U);
    assert(sizeof(QcomCamHfiQHdr) == 0x3BCU);
    assert(sizeof(QcomCamIpeConfigIoData) == 0x2E10U);
    assert(sizeof(QcomCamIpeConfigIo) == 0x2E18U);
    assert(sizeof(QcomCamIpeFrameProcessData) == 0xA100U);
    assert(sizeof(QcomCamIpeFrameProcess) == 0xA108U);
    assert(sizeof(QcomCamBpsConfigIoData) == 0x4D8U);
    assert(sizeof(QcomCamBpsConfigIo) == 0x4E0U);
    assert(sizeof(QcomCamBpsFrameProcessData) == 0x1344U);
    assert(sizeof(QcomCamBpsFrameProcess) == 0x1350U);
    assert(sizeof(QcomCamIpeStripingOutMultiFrame) == 0x3264U);
    assert(sizeof(QcomCamIpeStripingOutStripe) == 0x8F8U);
    assert(sizeof(QcomCamBpsStripingOutMultiFrame) == 0x1280U);
    assert(sizeof(QcomCamBpsStripingOutStripe) == 0x350U);
    assert(sizeof(QcomCamGyroSample) == 24U);

    FakeIcpHw *hw = (FakeIcpHw *)calloc(1U, sizeof(*hw));
    assert(hw != NULL);
    hw->simulate_fw_ready = 1;

    QcomCamOps ops;
    memset(&ops, 0, sizeof(ops));
    ops.ctx    = hw;
    ops.rd32   = icp_mock_rd32;
    ops.wr32   = icp_mock_wr32;
    ops.udelay = icp_mock_udelay;

    QcomCamIcpPilOps pil = {
        .ctx               = hw,
        .load_and_auth_pil = mock_pil_load,
        .shutdown_pil      = mock_pil_shutdown,
        .set_remote_state  = NULL,
        .set_gdsc_hw_mode  = mock_set_gdsc_hw,
        .dma_wmb           = mock_wmb,
        .dma_rmb           = mock_rmb,
        .lock_irqsave      = mock_icp_lock_irqsave,
        .unlock_irqrestore = mock_icp_unlock_irqrestore,
    };

    QcomCamIcpEventCallbacks cbs = {
        .ctx                   = hw,
        .on_sys_init_done      = cb_sys_init,
        .on_create_handle_done = cb_create,
        .on_config_io_done     = cb_config,
        .on_frame_done         = cb_frame,
        .on_destroy_done       = cb_destroy,
        .on_error              = cb_error,
    };

    QcomCamHfiQueueTable *qt = (QcomCamHfiQueueTable *)calloc(1U, sizeof(*qt));
    uint32_t *q0  = (uint32_t *)calloc(QCOM_CAM_HFI_Q0_CMD_DWORDS, sizeof(uint32_t));
    uint32_t *q1  = (uint32_t *)calloc(QCOM_CAM_HFI_Q1_MSG_DWORDS, sizeof(uint32_t));
    uint32_t *q2  = (uint32_t *)calloc(QCOM_CAM_HFI_Q2_DBG_DWORDS, sizeof(uint32_t));
    uint8_t  *sfr = (uint8_t  *)calloc(QCOM_CAM_ICP_SIZE_SFR_TOTAL, 1U);
    assert(qt && q0 && q1 && q2 && sfr);

    QcomCamIcpMemMap mem;
    qcom_cam_icp_mem_map_defaults(&mem, qt, q0, q1, q2, (QcomCamHfiSfrHdr *)sfr);

    QcomCamIcpCtx ctx;
    assert(qcom_cam_icp_init(&ctx, &ops, &pil, &mem, &cbs) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_boot(&ctx, QCOM_CAM_CLK_SVS_L1) == QCOM_CAM_ICP_OK);

    /* Verify TZ PIL boot with PAS_ID = 0x21 (33) at 0xC0000000 (7 MiB) & CSR handshake! */
    assert(hw->pil_load_calls == 1U);
    assert(hw->pil_last_pas_id == 0x21U);
    assert(hw->pil_last_iova == 0xC0000000ULL);
    assert(hw->pil_last_size == 0x00700000U);
    assert(ctx.booted == 1U);
    assert(ctx.icp_clk_mhz == 600U);
    assert(ctx.fw_version == 0x01000089U);
    assert(ctx.api_version == 0x00020001U);
    assert(hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_MASK / 4U] == 0x14U);
    assert(hw->csr[QCOM_CAM_ICP_CSR_GP4_SHARED_ADDR / 4U] == 0xC0800000U);
    assert(hw->csr[QCOM_CAM_ICP_CSR_GP6_QTBL_ADDR / 4U] == 0xC0100000U);
    assert(hw->csr[QCOM_CAM_ICP_CSR_GP10_SFR_ADDR / 4U] == 0xC0500000U);
    assert(((QcomCamHfiSfrHdr *)sfr)->buf_size == 0x1000U);
    assert(qt->hdr.qtbl_size == 0x0F08U);
    assert(qt->hdr.qtbl_qhdr_size == 0x03BCU);
    assert(qt->qhdr[0].qhdr_q_size == 0x0800U);
    assert(qt->qhdr[1].qhdr_q_size == 0x0800U);
    assert(qt->qhdr[2].qhdr_q_size == 0x6400U);

    /* SYS_INIT + UBWC_CONFIG_EX (fuxi LPDDR5X {0x7083, 0x1620f, 0x7083, 0x1620f}) + PING */
    assert(qcom_cam_icp_sys_init(&ctx) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_set_fuxi_lpddr5_ubwc(&ctx) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_sys_ping(&ctx, 0xCAFEBABE12345678ULL) == QCOM_CAM_ICP_OK);

    uint32_t rx[64];
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 2U);
    assert(rx[0] == 8U && rx[1] == QCOM_CAM_HFI_CMD_SYS_INIT);

    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 8U);
    assert(rx[0] == 32U && rx[1] == QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY);
    assert(rx[2] == 1U && rx[3] == QCOM_CAM_HFI_PROP_SYS_UBWC_CONFIG_EX);
    assert(rx[4] == 0x00007083U && rx[5] == 0x0001620FU);
    assert(rx[6] == 0x00007083U && rx[7] == 0x0001620FU);

    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 4U);
    assert(rx[1] == QCOM_CAM_HFI_CMD_SYS_PING);
    assert(qcom_cam_icp_u64_join(rx[2], rx[3]) == 0xCAFEBABE12345678ULL);

    /* Simulate FW SYS_INIT_DONE + PING_ACK on Q1 and trigger GIC_SPI 463 ISR */
    uint32_t init_done[14];
    memset(init_done, 0, sizeof(init_done));
    init_done[0] = 56U;
    init_done[1] = QCOM_CAM_HFI_MSG_SYS_INIT_DONE;
    init_done[2] = 0U; /* HFI_ERR_NONE */
    init_done[3] = 1U;
    init_done[4] = 1U;
    init_done[5] = 0x00020001U; /* apiVersion */
    init_done[6] = 0x00070800U; /* deviceTitanVersion */
    init_done[7] = 1U;          /* numberICPHW */
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, init_done, 56U);

    QcomCamHfiCmdSysPingReset pong = { 16U, QCOM_CAM_HFI_MSG_SYS_PING_ACK, 0xCAFEBABE12345678ULL };
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, &pong, 16U);

    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    QcomCamIcpIrqEvent ev;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1);
    assert(ev.handled == 1U && ev.sys_init_done == 1U && ev.ping_ack == 1U && ev.packets_processed == 2U);
    assert(ctx.sys_init_done == 1U && ctx.caps.deviceTitanVersion == 0x00070800U);
    assert(ctx.last_pong_cookie == 0xCAFEBABE12345678ULL);
    assert(hw->ob_irq_clear_latched == 1U);
    assert(hw->cb_sys_init_cnt == 1U);
    assert(hw->lock_depth == 0U && hw->lock_acquires > 0U && hw->lock_acquires == hw->lock_releases);

    /* Test CPAS_PWR_CTRL (+0x40 IPE0 / +0x48 BPS0) GDSC HW handover + HFI_PROPERTY_SYS_IPEBPS_PC (5) */
    hw->cpas[SM8550_CPAS_TOP_IPE0_PWR_CTRL / 4U] = 1U;
    hw->cpas[SM8550_CPAS_TOP_BPS_PWR_CTRL / 4U]  = 1U;
    assert(qcom_cam_icp_core_handover_to_fw(&ctx, QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0, 1) == QCOM_CAM_ICP_OK);
    assert(hw->cpas[SM8550_CPAS_TOP_IPE0_PWR_CTRL / 4U] == 0U);
    assert(hw->cpas[SM8550_CPAS_TOP_BPS_PWR_CTRL / 4U]  == 0U);
    assert(hw->gdsc_hw_calls == 2U);
    assert(ctx.ipe_pc_active == 1U && ctx.bps_pc_active == 1U);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 6U);
    assert(rx[1] == QCOM_CAM_HFI_CMD_SYS_SET_PROPERTY && rx[3] == QCOM_CAM_HFI_PROP_SYS_IPEBPS_PC);
    assert(rx[4] == 1U && rx[5] == (QCOM_CAM_HFI_PC_CORE_IPE0 | QCOM_CAM_HFI_PC_CORE_BPS0));

    /* Test Q0 & Q1 circular wrap-around explicitly near ring boundary (0x7FC -> wrap past 0x800!) */
    qt->qhdr[0].qhdr_read_idx  = 0x7FCU;
    qt->qhdr[0].qhdr_write_idx = 0x7FCU;
    qt->qhdr[1].qhdr_read_idx  = 0x7FEU;
    qt->qhdr[1].qhdr_write_idx = 0x7FEU;

    /* Create 3 concurrent sessions across wrap boundary: IPE_RT (2), IPE_NRT (3), BPS (1) */
    uint32_t s_ipe_rt = 99U, s_ipe_nrt = 99U, s_bps = 99U;
    assert(qcom_cam_icp_create_handle(&ctx, QCOM_CAM_HFI_HANDLE_IPE_RT,  0x101ULL, &s_ipe_rt)  == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_create_handle(&ctx, QCOM_CAM_HFI_HANDLE_IPE_NRT, 0x102ULL, &s_ipe_nrt) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_create_handle(&ctx, QCOM_CAM_HFI_HANDLE_BPS,     0x103ULL, &s_bps)     == QCOM_CAM_ICP_OK);
    assert(s_ipe_rt == 0U && s_ipe_nrt == 1U && s_bps == 2U);
    assert(qt->qhdr[0].qhdr_write_idx == ((0x7FCU + 3U * 7U) % 0x800U)); /* Wrapped cleanly! */

    /* Pop & verify all 3 CREATE_HANDLE packets across Q0 wrap-around */
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 7U && rx[2] == QCOM_CAM_HFI_HANDLE_IPE_RT);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 7U && rx[2] == QCOM_CAM_HFI_HANDLE_IPE_NRT);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 7U && rx[2] == QCOM_CAM_HFI_HANDLE_BPS);

    /* Push 3 CREATE_HANDLE_ACK packets across Q1 wrap-around */
    const uint32_t fw_handles[3] = { 0xA001U, 0xA002U, 0xB001U };
    for (uint32_t i = 0U; i < 3U; i++) {
        QcomCamHfiMsgCreateHandleAck ack = {
            32U, QCOM_CAM_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 0U, fw_handles[i], (uint64_t)i, 0x101ULL + i
        };
        fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, &ack, 32U);
    }
    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1);
    assert(ev.create_done_count == 3U && hw->cb_create_cnt == 3U);
    assert(ctx.sessions[s_ipe_rt].fw_handle == 0xA001U && ctx.sessions[s_ipe_rt].state == QCOM_CAM_ICP_SESS_READY);
    assert(ctx.sessions[s_ipe_nrt].fw_handle == 0xA002U && ctx.sessions[s_bps].fw_handle == 0xB001U);

    /* CONFIG_IO on IPE_RT & BPS: verify reversed IpeConfigIoResult vs BpsConfigIoResult! */
    assert(qcom_cam_icp_config_io(&ctx, s_ipe_rt, 0xC0810000U, 0x201ULL) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_config_io(&ctx, s_bps,    0xC0820000U, 0x202ULL) == QCOM_CAM_ICP_OK);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 10U && rx[2] == QCOM_CAM_HFI_OP_IPE_CONFIG_IO && rx[8] == 0xA001U);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 10U && rx[2] == QCOM_CAM_HFI_OP_BPS_CONFIG_IO && rx[8] == 0xB001U);

    /* IPE ACK payload: words[8]=scratch (0x40000), words[9]=cdm (0x8000) */
    uint32_t ipe_cfg_ack[10] = { 40U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, QCOM_CAM_HFI_OP_IPE_CONFIG_IO,
                                 s_ipe_rt, 0U, 0x201U, 0U, 0U, 0x40000U, 0x8000U };
    /* BPS ACK payload: words[8]=cdm (0x4000), words[9]=scratch (0x20000) (REVERSED!) */
    uint32_t bps_cfg_ack[10] = { 40U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, QCOM_CAM_HFI_OP_BPS_CONFIG_IO,
                                 s_bps, 0U, 0x202U, 0U, 0U, 0x4000U, 0x20000U };
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, ipe_cfg_ack, 40U);
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, bps_cfg_ack, 40U);
    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1);
    assert(ev.config_done_count == 2U);
    assert(ctx.sessions[s_ipe_rt].scratch_mem_size == 0x40000U && ctx.sessions[s_ipe_rt].cdm_buf_size == 0x8000U);
    assert(ctx.sessions[s_bps].scratch_mem_size == 0x20000U    && ctx.sessions[s_bps].cdm_buf_size == 0x4000U);

    /* Submit frames on both IPE_RT & BPS and verify FRAME_PROCESS_DONE + DESTROY */
    assert(qcom_cam_icp_submit_frame_indirect(&ctx, s_ipe_rt, 0xC0830000U, 42U, 0xF00D0042ULL) == QCOM_CAM_ICP_OK);
    assert(qcom_cam_icp_submit_frame_indirect(&ctx, s_bps,    0xC0840000U, 43U, 0xF00D0043ULL) == QCOM_CAM_ICP_OK);
    assert(ctx.sessions[s_ipe_rt].in_flight_frames == 1U && ctx.sessions[s_bps].in_flight_frames == 1U);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 10U && rx[2] == QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 10U && rx[2] == QCOM_CAM_HFI_OP_BPS_FRAME_PROCESS);

    uint32_t fp_ack[10] = { 40U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, QCOM_CAM_HFI_OP_IPE_FRAME_PROCESS,
                            s_ipe_rt, 0U, 0xF00D0042U, 0U, 0U, 0U, 0U };
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, fp_ack, 40U);
    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1);
    assert(ev.frame_done_count == 1U && ctx.sessions[s_ipe_rt].in_flight_frames == 0U && ctx.sessions[s_ipe_rt].completed_frames == 1U);
    assert(hw->cb_last_frame_cookie == 0xF00D0042ULL);

    /* Test Q2 DBG queue drain & >> 17 timestamp conversion */
    uint8_t dbg_pkt[44];
    memset(dbg_pkt, 0, sizeof(dbg_pkt));
    QcomCamHfiMsgSysDebugHdr dhdr = { 44U, QCOM_CAM_HFI_MSG_SYS_DEBUG, QCOM_CAM_HFI_DBG_ERROR, 18U, 0U, 19200000U };
    memcpy(dbg_pkt, &dhdr, sizeof(dhdr));
    memcpy(dbg_pkt + sizeof(dhdr), "CICP_FW_E: OK_TEST", 18U);
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_DBG, q2, dbg_pkt, 44U);
    QcomCamIcpDbgRecord recs[4];
    uint32_t dbg_cnt = 0U;
    assert(qcom_cam_icp_drain_debug_queue(&ctx, recs, 4U, &dbg_cnt) == QCOM_CAM_ICP_OK);
    assert(dbg_cnt == 1U && recs[0].qtimer_ticks == 19200000ULL && recs[0].qtimer_shifted_17 == (19200000ULL >> 17));
    assert(strcmp(recs[0].text, "CICP_FW_E: OK_TEST") == 0);

    /* Test WDOG0 bark + SFR crash snapshot */
    memcpy(((QcomCamHfiSfrHdr *)sfr)->data, "EXCCAUSE=0x1C", 14U);
    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_WDOG0;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1);
    assert(ev.wdog_bark == 1U && ctx.wdog_tripped == 1U);
    assert(hw->wd0[QCOM_CAM_ICP_WD0_CTL / 4U] == 0U && hw->wd0[QCOM_CAM_ICP_WD0_CLR / 4U] == 1U);
    assert(strcmp(ctx.sfr_last_msg, "EXCCAUSE=0x1C") == 0);

    /* Destroy handle + shutdown with GDSC SW reclaim + PIL shutdown */
    assert(qcom_cam_icp_destroy_handle(&ctx, s_ipe_rt, 0x301ULL) == QCOM_CAM_ICP_OK);
    assert(fake_fw_pop_q0(qt, q0, rx, 64U) == 9U && rx[0] == 36U && rx[2] == QCOM_CAM_HFI_OP_IPE_DESTROY);
    uint32_t dst_ack[9] = { 36U, QCOM_CAM_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, QCOM_CAM_HFI_OP_IPE_DESTROY,
                            s_ipe_rt, 0U, 0x301U, 0U, 0U, 0U };
    fake_fw_push_ring(qt, QCOM_CAM_HFI_Q_TYPE_MSG, q1, dst_ack, 36U);
    hw->cirq[QCOM_CAM_ICP_CIRQ_OB_IRQ_STATUS / 4U] = QCOM_CAM_ICP_OB_IRQ_HFI_MSG;
    assert(qcom_cam_icp_handle_irq(&ctx, &ev) == 1 && ev.destroy_done_count == 1U);
    assert(ctx.sessions[s_ipe_rt].state == QCOM_CAM_ICP_SESS_FREE);

    assert(qcom_cam_icp_shutdown(&ctx, 1) == QCOM_CAM_ICP_OK);
    assert(hw->cpas[SM8550_CPAS_TOP_IPE0_PWR_CTRL / 4U] == 1U);
    assert(hw->cpas[SM8550_CPAS_TOP_BPS_PWR_CTRL / 4U]  == 1U);
    assert(hw->gdsc_sw_calls == 2U);
    assert(hw->pil_shutdown_calls == 1U && hw->pil_last_pas_id == 0x21U);

    free(sfr); free(q2); free(q1); free(q0); free(qt); free(hw);
    printf("[PASS] test_icp_pil_hfi_and_sessions\n");
}

/* ============================================================================
 * Test 2: ICA411 Cooperative OIS+EIS Pure-Integer Grid Generation & Packing
 * ============================================================================ */
static void get_grid_xy(const uint64_t *even, const uint64_t *odd, uint32_t grid_w,
                        uint32_t gx, uint32_t gy, int32_t *out_x, int32_t *out_y)
{
    const uint32_t idx = gy * grid_w + gx;
    const uint64_t packed = ((idx & 1U) == 0U) ? even[idx >> 1] : odd[idx >> 1];
    qcom_cam_ica411_unpack_vertex(packed, out_x, out_y);
}

static void test_ica411_cooperative_ois_eis(void)
{
    /* 1. Verify exact 64-bit bit-packing ((grid_x & 0x3ffff) << 18) | (grid_y & 0x3ffff) */
    const uint64_t p_pos = qcom_cam_ica411_pack_vertex(12345, 23456);
    assert(p_pos == ((((uint64_t)12345U & 0x3FFFFULL) << 18) | ((uint64_t)23456U & 0x3FFFFULL)));
    const uint64_t p_neg = qcom_cam_ica411_pack_vertex(-69632, -53248);
    int32_t ux = 0, uy = 0;
    qcom_cam_ica411_unpack_vertex(p_neg, &ux, &uy);
    assert(ux == -69632 && uy == -53248);

    uint64_t *even67 = (uint64_t *)calloc(QCOM_CAM_ICA_DMI_BANK_WORDS_64, sizeof(uint64_t));
    uint64_t *odd67  = (uint64_t *)calloc(QCOM_CAM_ICA_DMI_BANK_WORDS_64, sizeof(uint64_t));
    assert(even67 && odd67);

    /* 2. Identity check on HW 0 = 35x27 (945 pts -> 473 even + 472 odd) */
    QcomCamIcaWarpCfg cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.in_w          = 4384U;
    cfg.in_h          = 2464U;
    cfg.out_w         = 3840U;
    cfg.out_h         = 2160U;
    cfg.roll_deg      = 0U;
    cfg.h_mirror      = 0U;
    cfg.grid_geometry = QCOM_CAM_ICA_GRID_GEOM_35X27; /* HW reg 0x4134 = 0 */
    cfg.f_vpx_q16     = 4096U << 16;
    cfg.eis_scale_q16 = 65536U;

    uint32_t ec = 0U, oc = 0U;
    assert(qcom_cam_ica411_build_grid(&cfg, NULL, 0U, even67, 1712U, odd67, 1712U, &ec, &oc) == 0);
    assert(ec == 473U && oc == 472U && (ec + oc) == 945U);
    get_grid_xy(even67, odd67, 35U, 17U, 13U, &ux, &uy); /* Center (0,0) */
    assert(ux == 0 && uy == 0);
    get_grid_xy(even67, odd67, 35U, 1U, 1U, &ux, &uy);   /* Active TL (-4096, -3072) in Q4 */
    assert(ux == (-4096 * 16) && uy == (-3072 * 16));
    get_grid_xy(even67, odd67, 35U, 33U, 25U, &ux, &uy); /* Active BR (+4096, +3072) in Q4 */
    assert(ux == (4096 * 16) && uy == (3072 * 16));

    /* 3. Verify HW 1 = 67x51 (3,417 pts -> 1,709 even + 1,708 odd, zero-padded to 1,712 = 0x3580 B) */
    cfg.grid_geometry = QCOM_CAM_ICA_GRID_GEOM_67X51; /* HW reg 0x4134 = 1 */
    assert(qcom_cam_ica411_build_grid(&cfg, NULL, 0U, even67, 1712U, odd67, 1712U, &ec, &oc) == 0);
    assert(ec == 1709U && oc == 1708U && (ec + oc) == 3417U);
    assert(even67[1711] == 0ULL && odd67[1711] == 0ULL);
    get_grid_xy(even67, odd67, 67U, 33U, 25U, &ux, &uy); /* Center */
    assert(ux == 0 && uy == 0);
    get_grid_xy(even67, odd67, 67U, 1U, 1U, &ux, &uy);   /* Active TL (-4096, -3072) */
    assert(ux == (-4096 * 16) && uy == (-3072 * 16));

    /* 4. Rear 90 deg CW rotation corner mapping (35x27) */
    cfg.grid_geometry = QCOM_CAM_ICA_GRID_GEOM_35X27;
    cfg.roll_deg      = 90U;
    cfg.h_mirror      = 0U;
    assert(qcom_cam_ica411_build_grid(&cfg, NULL, 0U, even67, 1712U, odd67, 1712U, &ec, &oc) == 0);
    /* Output active TL (-4096, -3072) -> sensor BL (-4096, +3072); Output active TR (+4096, -3072) -> sensor TL (-4096, -3072) */
    get_grid_xy(even67, odd67, 35U, 1U, 1U, &ux, &uy);
    assert(ux == (-4096 * 16) && uy == (3072 * 16));
    get_grid_xy(even67, odd67, 35U, 33U, 1U, &ux, &uy);
    assert(ux == (-4096 * 16) && uy == (-3072 * 16));

    /* 5. Front 270 deg CW + H-mirror Selfie exact corner mapping */
    cfg.roll_deg = 270U;
    cfg.h_mirror = 1U;
    assert(qcom_cam_ica411_build_grid(&cfg, NULL, 0U, even67, 1712U, odd67, 1712U, &ec, &oc) == 0);
    /* Output active TL (-4096,-3072) -> H-mirrored (+4096,-3072) -> 270 CW (+4096,+3072) */
    get_grid_xy(even67, odd67, 35U, 1U, 1U, &ux, &uy);
    assert(ux == (4096 * 16) && uy == (3072 * 16));
    /* Output active TR (+4096,-3072) -> H-mirrored (-4096,-3072) -> 270 CW (+4096,-3072) */
    get_grid_xy(even67, odd67, 35U, 33U, 1U, &ux, &uy);
    assert(ux == (4096 * 16) && uy == (-3072 * 16));

    /* 6. EIS: a camera shaking around all three axes looks at a fixed point. The point must stay in
     * place in the output, also after the phone has been turned far from its starting attitude. */
    cfg.roll_deg      = 0U;
    cfg.h_mirror      = 0U;
    cfg.eis_scale_q16 = 58982U;
    cfg.f_vpx_q16     = 5430U << 16;
    cfg.inv_f_vpx_q24 = (1U << 24) / 5430U;
    cfg.fy_vpx_q16    = 0U;
    cfg.in_w          = 4096U;
    cfg.in_h          = 3072U;
    QcomCamEisState eis;
    qcom_cam_eis_init(&eis, QCOM_CAM_REAR_MAIN, 6554U, 66000000ULL);
    double r[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 }; /* camera to world */
    double prev_raw[2] = { 0, 0 }, prev_out[2] = { 0, 0 }, sum_raw = 0.0, sum_out = 0.0;
    double pt[3] = { 0.02, -0.03, 1.0 };         /* world direction of the point */
    const double dt = 1.0 / 400.0;
    uint32_t k = 0U;
    for (uint32_t f = 0U; f < 150U; f++) {
        QcomCamGyroSample gyro[32];
        uint32_t n = 0U;
        double r_mid[9];
        const uint64_t sof_ticks = 19200000ULL + (uint64_t)f * 640000ULL; /* 30 fps */
        const double t_sof = (double)sof_ticks / 19.2e6;
        QcomCamEisFrameInput fin;
        memset(&fin, 0, sizeof(fin));
        fin.sof_qtimer_ticks = sof_ticks;
        fin.exposure_ns      = 4000000ULL;
        fin.line_time_ns     = 4917U;
        fin.mount_roll_deg   = 90U;
        const double t_mid = t_sof - 0.002 + (3072 / 2) * 4917e-9 - 122e-6;
        memcpy(r_mid, r, sizeof(r));
        for (double t = 0.9 + (double)k * dt; t < t_sof + 0.025 && n < 32U; t = 0.9 + (double)(++k) * dt) {
            /* Shake of about half a degree at 3 to 7 Hz; frames 30 to 60 also turn by 90 degrees around x */
            const double pan = (f >= 30U && f < 60U) ? 1.5708 : 0.0;
            const double w[3] = { 0.20 * cos(40.0 * t) + pan, 0.25 * cos(26.0 * t), 0.10 * cos(20.0 * t) };
            const double a[3] = { w[0] * dt, w[1] * dt, w[2] * dt };
            const double d[9] = { 1, -a[2], a[1], a[2], 1, -a[0], -a[1], a[0], 1 };
            double q[9];
            for (int y = 0; y < 3; y++) for (int x = 0; x < 3; x++)
                q[y * 3 + x] = r[y * 3] * d[x] + r[y * 3 + 1] * d[3 + x] + r[y * 3 + 2] * d[6 + x];
            for (int y = 0; y < 3; y++) { /* renormalize the rows */
                const double l = sqrt(q[y * 3] * q[y * 3] + q[y * 3 + 1] * q[y * 3 + 1] + q[y * 3 + 2] * q[y * 3 + 2]);
                for (int x = 0; x < 3; x++) r[y * 3 + x] = q[y * 3 + x] / l;
            }
            if (t <= t_mid) memcpy(r_mid, r, sizeof(r));
            gyro[n].timestamp_qtimer = (uint64_t)(t * 19.2e6);
            gyro[n].gx_q16 = (int32_t)(-w[1] * 65536.0); /* rear mounting: cam = (-gy, -gx, -gz) */
            gyro[n].gy_q16 = (int32_t)(-w[0] * 65536.0);
            gyro[n].gz_q16 = (int32_t)(-w[2] * 65536.0);
            gyro[n].status = 3U;
            n++;
        }
        fin.gyro_samples = gyro;
        fin.gyro_count   = n;
        QcomCamIcaRowPose poses[51];
        assert(qcom_cam_eis_solve_row_poses(&eis, &cfg, &fin, poses, 51U) == 0);
        if (f == 60U) for (int x = 0; x < 3; x++) pt[x] = r_mid[x * 3 + 2]; /* look at what is ahead now */
        double c[3];
        for (int x = 0; x < 3; x++) c[x] = r_mid[x] * pt[0] + r_mid[3 + x] * pt[1] + r_mid[6 + x] * pt[2];
        const double raw[2] = { 5430.0 * c[0] / c[2], 5430.0 * c[1] / c[2] };
        const int32_t *R = poses[25].r_q15;
        /* output ray = R^T * input ray */
        const double o[3] = { R[0] * c[0] + R[3] * c[1] + R[6] * c[2], R[1] * c[0] + R[4] * c[1] + R[7] * c[2],
                              R[2] * c[0] + R[5] * c[1] + R[8] * c[2] };
        const double out[2] = { 5430.0 * o[0] / o[2], 5430.0 * o[1] / o[2] };
        if (f > 75U) {
            for (int x = 0; x < 2; x++) {
                sum_raw += (raw[x] - prev_raw[x]) * (raw[x] - prev_raw[x]);
                sum_out += (out[x] - prev_out[x]) * (out[x] - prev_out[x]);
            }
        }
        memcpy(prev_raw, raw, sizeof(raw));
        memcpy(prev_out, out, sizeof(out));
    }
    printf("EIS motion between frames, virtual px rms: raw %.1f, output %.1f\n",
           sqrt(sum_raw / 74.0), sqrt(sum_out / 74.0));
    assert(sum_out < sum_raw * 0.04);
    cfg.eis_scale_q16 = 65536U;
    cfg.f_vpx_q16     = 4096U << 16;
    cfg.inv_f_vpx_q24 = 4096U;

    /* 7. Verify Brown-Conrady radial LDC k1 > 0 pushes corners outward symmetrically */
    cfg.ldc_k1_q20 = 104858; /* +0.10 in Q20 */
    assert(qcom_cam_ica411_build_grid(&cfg, NULL, 0U, even67, 1712U, odd67, 1712U, &ec, &oc) == 0);
    int32_t lx0 = 0, ly0 = 0, lx1 = 0, ly1 = 0;
    get_grid_xy(even67, odd67, 35U, 1U, 1U,   &lx0, &ly0);
    get_grid_xy(even67, odd67, 35U, 33U, 25U, &lx1, &ly1);
    assert(lx0 < (-4096 * 16) && lx1 == -lx0 && ly1 == -ly0);

    /* 8. Verify ICA411 CDM emission encodes exact HW GRID_TRANSFORM_GEOMETRY register 0x4134 / 0x4534 */
    uint32_t cdm_words[256];
    QcomCamCdmBuf cbuf;
    qcom_cam_cdm_buf_init(&cbuf, cdm_words, 256U);
    cfg.grid_geometry = QCOM_CAM_ICA_GRID_GEOM_67X51; /* 1 */
    assert(qcom_cam_ipe_emit_ica_cdm(&cbuf, 0, &cfg, QCOM_CAM_ICA_INFMT_UBWC_TP10,
                                     0xC0900000U, 0xC0904000U, 0U, 1U) == 0);
    /* First two commands must be OP_DMI (dmiOff=0x21) Sel 2 and Sel 3 targeting 0x4008 with 0x3580 B!
     * Golden hal3_dump PKT #2 ICA1 BL contains ONLY OP_DMI commands (no REG_RANDOM or 0x4058/0x4160). */
    assert(cdm_words[0] == ((QCOM_CAM_CDM_OP_DMI << 24) | (0x21U << 16) | (0x3580U - 1U)));
    assert(cdm_words[1] == 0xC0900000U);
    assert(cdm_words[2] == ((2U << 24) | 0x004008U));
    assert(cdm_words[5] == ((3U << 24) | 0x004008U));
    assert(cbuf.len_words == 6U);

    free(odd67);
    free(even67);
    printf("[PASS] test_ica411_cooperative_ois_eis\n");
}

/* ============================================================================
 * Test 3: IPE 680 Multi-Output + Xiaomi 0.45x ASF35 + TNR Ring + CC14 OV32C Q9
 * ============================================================================ */
static void test_ipe680_multi_output_and_iq(void)
{
    /* 1. Xiaomi 13 ASF35 0.45x Wide/Ultra override vs 1.00x Tele/Front */
    assert(qcom_cam_ipe_asf_comp_pct(QCOM_CAM_REAR_MAIN)  == 45U);
    assert(qcom_cam_ipe_asf_comp_pct(QCOM_CAM_REAR_ULTRA) == 45U);
    assert(qcom_cam_ipe_asf_comp_pct(QCOM_CAM_REAR_TELE)  == 100U);
    assert(qcom_cam_ipe_asf_comp_pct(QCOM_CAM_FRONT)      == 100U);

    /* Compile IQ for Wide vs Tele with identical raw L1 gain = 200 Q8 (800 Q10) */
    QcomCamIpeIqParams p;
    memset(&p, 0, sizeof(p));
    p.sensor_id          = QCOM_CAM_REAR_MAIN;
    p.color_std          = QCOM_CAM_CST_BT709_FULL;
    p.analog_gain_q8     = 512U; /* 2.0x */
    p.lux_idx            = 250U;
    p.anr_enable         = 1U;
    p.tf_enable          = 1U;
    p.ltm_enable         = 1U;
    p.asf_enable         = 1U;
    p.ica_enable         = 1U;
    p.ica_rotation_en    = 1U;
    p.ica_grid_geom      = QCOM_CAM_ICA_GRID_GEOM_35X27;
    p.asf_raw_l1_gain_q8 = 200U;
    /* IMX800 D50 RGB CCM in Q10 */
    const int16_t imx800_ccm[9] = { 1556, -436, -96, -253, 1620, -343, -59, -791, 1874 };
    memcpy(p.ccm_rgb_q10, imx800_ccm, sizeof(imx800_ccm));

    QcomCamIpeCompiledIq iq_wide, iq_tele, iq_night;
    qcom_cam_ipe_compile_iq(&p, &iq_wide);
    assert(iq_wide.asf_comp_pct == 45U);
    assert(iq_wide.asf_eff_l1_gain_q10 == 360U); /* 800 * 0.45 = 360 exactly! */
    assert(iq_wide.cc14_q_factor == 3U);         /* Q10 fits IMX800 D50 */
    assert(iq_wide.cc14_regs[0] == 0x0EA90654U); /* Exact verified IMX800 GBR reg0 from bps_ipe_sfe_spec.md! */
    assert(iq_wide.ltm_master_q8 > 0U);

    p.sensor_id = QCOM_CAM_REAR_TELE;
    qcom_cam_ipe_compile_iq(&p, &iq_tele);
    assert(iq_tele.asf_comp_pct == 100U);
    assert(iq_tele.asf_eff_l1_gain_q10 == 800U); /* 1.00x Tele */

    /* Night LTM20 auto-disable above lux_idx > 460 */
    p.lux_idx = 500U;
    qcom_cam_ipe_compile_iq(&p, &iq_night);
    assert(iq_night.ltm_master_q8 == 0U);

    /* Verify OV32C Front CC14 dynamic Q_FACTOR = 2 (Q9) when m_RR > 1.999 (e.g. 2.203 = 2256 Q10)! */
    const int16_t ov32c_ccm[9] = { 2256, -862, -370, -358, 1776, -394, -254, -410, 1686 };
    uint32_t ov_qf = 0U, ov_regs[5] = { 0 };
    qcom_cam_ipe_compile_cc14(ov32c_ccm, &ov_qf, ov_regs);
    assert(ov_qf == 2U); /* Must drop from Q10 to Q9 to prevent 12-bit signed overflow! */
    assert(ov_regs[0] == 0x0F3B0378U); /* Exact verified OV32C D50 packed reg0 from bps_ipe_sfe_spec.md! */

    /* 2. Simultaneous Display + Video + App zero-copy multi-output from UBWC 4.0 TP10 */
    QcomCamIpeMultiOutCfg mo;
    memset(&mo, 0, sizeof(mo));
    mo.input_full.format          = QCOM_CAM_ICP_FMT_UBWC_TP_10;
    mo.input_full.width           = 4384U;
    mo.input_full.height          = 2464U;
    mo.input_full.y_stride        = 5888U;
    mo.input_full.y_scanline      = 2464U;
    mo.input_full.uv_stride       = 5888U;
    mo.input_full.uv_scanline     = 1232U;
    mo.input_full.y_data_iova     = 0xC1000000U;
    mo.input_full.uv_data_iova    = 0xC2000000U;
    mo.input_full.y_meta_iova     = 0xC0FF0000U;
    mo.input_full.uv_meta_iova    = 0xC1FF0000U;

    /* Display Out: 1920x1080 Linear NV12 420f */
    mo.disp_out.enabled     = 1U;
    mo.disp_out.full_range  = 1U;
    mo.disp_out.format      = QCOM_CAM_ICP_FMT_LINEAR_NV12;
    mo.disp_out.width       = 1920U;
    mo.disp_out.height      = 1080U;
    mo.disp_out.y_stride    = 1920U;
    mo.disp_out.y_scanline  = 1088U;
    mo.disp_out.uv_stride   = 1920U;
    mo.disp_out.uv_scanline = 544U;
    mo.disp_out.y_iova      = 0xF8C00000U;
    mo.disp_out.uv_iova     = 0xF8E00000U;

    /* Video Out: 3840x2160 Linear NV12 420v (QcomIris 128B stride aligned) */
    mo.video_out.enabled     = 1U;
    mo.video_out.full_range  = 0U;
    mo.video_out.format      = QCOM_CAM_ICP_FMT_LINEAR_NV12;
    mo.video_out.width       = 3840U;
    mo.video_out.height      = 2160U;
    mo.video_out.y_stride    = 3840U;
    mo.video_out.y_scanline  = 2176U;
    mo.video_out.uv_stride   = 3840U;
    mo.video_out.uv_scanline = 1088U;
    mo.video_out.y_iova      = 0xF9000000U;
    mo.video_out.uv_iova     = 0xF9800000U;

    /* App Out: 640x480 Linear NV12 (FD/CV) */
    mo.app_out.enabled     = 1U;
    mo.app_out.full_range  = 1U;
    mo.app_out.format      = QCOM_CAM_ICP_FMT_LINEAR_NV12;
    mo.app_out.width       = 640U;
    mo.app_out.height      = 480U;
    mo.app_out.y_stride    = 640U;
    mo.app_out.y_scanline  = 480U;
    mo.app_out.uv_stride   = 640U;
    mo.app_out.uv_scanline = 240U;
    mo.app_out.y_iova      = 0xFA000000U;
    mo.app_out.uv_iova     = 0xFA080000U;

    mo.scratch_iova   = 0xC3000000U;
    mo.scratch_bytes  = 0x40000U;
    mo.ltm_stats_iova  = 0xC3100000U; /* Intentionally supplied to verify YUV TOPO_DEFAULT omits Bayer-only slot 60! */
    mo.ltm_stats_bytes = 780U;
    mo.eis_margin_x   = 272U;
    mo.eis_margin_y   = 152U;
    mo.max_batch_size = 1U;
    mo.topology       = QCOM_CAM_IPE_TOPO_DEFAULT;
    mo.tnr_enable     = 0U;

    QcomCamIpeConfigIo *cfg_io = (QcomCamIpeConfigIo *)calloc(1U, sizeof(*cfg_io));
    QcomCamIpeIqSettingsBlob *iq_blob = (QcomCamIpeIqSettingsBlob *)calloc(1U, sizeof(*iq_blob));
    QcomCamIpeFrameProcess *fp = (QcomCamIpeFrameProcess *)calloc(1U, sizeof(*fp));
    assert(cfg_io && iq_blob && fp);

    /* P0-7: Non-TNR config omits slots 4 & 10 AND YUV TOPO_DEFAULT ALWAYS omits Bayer-only slot 60 (BLTM_STATS)! */
    assert(qcom_cam_ipe_build_config_io(&mo, cfg_io) == 0);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_IN_FULL].info.format == QCOM_CAM_ICP_FMT_UBWC_TP_10);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_IN_FULL].info.ubwcVersion == QCOM_CAM_ICP_UBWC_V4);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_IN_FULL_REF].info.format  == 0U);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_FULL_REF].info.format == 0U);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_LTM_STATS].info.format == 0U);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_DISPLAY].info.format == QCOM_CAM_ICP_FMT_LINEAR_NV12);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_VIDEO].info.format   == QCOM_CAM_ICP_FMT_LINEAR_NV12);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_APP].info.format     == QCOM_CAM_ICP_FMT_LINEAR_NV12);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_DISPLAY].metadataBufferLayout[0].bufferStride == 0U);
    assert(cfg_io->cmdData.stabilizationMargins.widthPixels == 272U);

    /* Enabling tnr_enable=1 populates slots 4 & 10 while STILL keeping slot 60 zero on YUV TOPO_DEFAULT! */
    mo.tnr_enable = 1U;
    assert(qcom_cam_ipe_build_config_io(&mo, cfg_io) == 0);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_IN_FULL_REF].info.format  == QCOM_CAM_ICP_FMT_UBWC_TP_10);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_FULL_REF].info.format == QCOM_CAM_ICP_FMT_UBWC_TP_10);
    assert(cfg_io->cmdData.images[QCOM_CAM_IPE_OUT_LTM_STATS].info.format == 0U);

    /* Verify IQ blob encodes 420f full range on Display and 420v video range on Video */
    p.sensor_id = QCOM_CAM_REAR_MAIN;
    p.lux_idx   = 250U;
    assert(qcom_cam_ipe_build_iq_blob(&p, &mo, iq_blob) == 0);
    assert(iq_blob->words[0x0E18U / 4U] == 16U && iq_blob->words[0x0E1CU / 4U] == 235U); /* Video 420v */
    assert(iq_blob->words[0x0E28U / 4U] == 0U  && iq_blob->words[0x0E2CU / 4U] == 255U); /* Display 420f */
    assert(iq_blob->words[0x00C8U / 4U] == 1U); /* icaRotationEn */

    /* Verify 4-slot TF22 TNR ring ping-pong across frames 0, 1, 2 */
    QcomCamIcpFrameBuffers tnr_slots[4];
    for (uint32_t i = 0U; i < 4U; i++) {
        memset(&tnr_slots[i], 0, sizeof(tnr_slots[i]));
        tnr_slots[i].bufferPtr[0] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC4000000U + i * 0x01000000U);
        tnr_slots[i].bufferPtr[1] = QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC4800000U + i * 0x01000000U);
    }
    QcomCamIpeTnrRing ring;
    qcom_cam_ipe_tnr_ring_init(&ring, tnr_slots);
    int inv_ref = 0;
    qcom_cam_ipe_tnr_ring_bind(&ring, &fp->cmdData.frameSets[0], &inv_ref);
    assert(inv_ref == 1); /* Frame 0: no prior ref */
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_FULL_REF].bufferPtr[0] == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC4000000U));
    qcom_cam_ipe_tnr_ring_advance(&ring);
    qcom_cam_ipe_tnr_ring_bind(&ring, &fp->cmdData.frameSets[0], &inv_ref);
    assert(inv_ref == 0); /* Frame 1: reads slot 0, writes slot 1! */
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_IN_FULL_REF].bufferPtr[0]  == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC4000000U));
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_FULL_REF].bufferPtr[0] == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC5000000U));

    /* Build full IpeFrameProcess & verify all 3 parallel outputs + ICA1 CDM attached */
    QcomCamIcaWarpCfg ica_cfg;
    memset(&ica_cfg, 0, sizeof(ica_cfg));
    ica_cfg.in_w = 4384U; ica_cfg.in_h = 2464U; ica_cfg.out_w = 3840U; ica_cfg.out_h = 2160U;
    assert(qcom_cam_ipe_build_frame_process(&mo, &ring, 100U, 123456789ULL, QCOM_CAM_IPE_OP_RT,
                                            16666666U, 0xC0850000U, 0xC0860000U, 0xC0870000U, 0x8000U,
                                            0xC0880000U, 0x0400U, 0U, &ica_cfg, fp) == 0);
    assert(fp->cmdData.requestId == 100U);
    assert(qcom_cam_icp_u64_join(fp->cmdData.timestampLo, fp->cmdData.timestampHi) == 123456789ULL);
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_DISPLAY].bufferPtr[0] == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xF8C00000U));
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_VIDEO].bufferPtr[0]   == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xF9000000U));
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_APP].bufferPtr[0]     == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xFA000000U));
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_LTM_STATS].bufferPtr[0] == 0U);
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_IN_FULL_REF].bufferPtr[0]   == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC4000000U));
    assert(fp->cmdData.frameSets[0].buffers[QCOM_CAM_IPE_OUT_FULL_REF].bufferPtr[0]  == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC5000000U));
    assert(fp->cmdData.cdmProgramArrayBase == 0xC0880000U);
    assert(fp->cmdData.cdmProgramArrayPreLtmAddr == 0x0100U);
    assert(fp->cmdData.cdmProgramArrayPostLtmAddr == 0x0198U);
    assert(fp->cmdData.cdmProgramArrayAnrFullPassAddr == 0x0D48U);
    assert(fp->cmdData.cdmProgramArrayLtmMpFullAddr == 0x0A80U);
    assert(fp->cmdData.frameSets[0].cdmProgramArrayIca1Addr == 0x0400U);
    assert(fp->cmdData.frameSets[0].cdmProgramArrayIca2Addr == 0U);
    assert(fp->cmdData.frameSets[0].icaGeoParameters.ica1[0].forceWarpOn == 0U);

    /* Emit IPE IQ CDM + PPS bypass table */
    uint32_t cdm_words[256];
    QcomCamCdmBuf cbuf;
    qcom_cam_cdm_buf_init(&cbuf, cdm_words, 256U);
    assert(qcom_cam_ipe_emit_pps_bypass_cdm(&cbuf, 0U) == 0);
    assert(qcom_cam_ipe_emit_iq_cdm(&cbuf, &p, &iq_wide, 0U, 0xC0910000U, 0xC0920000U, 0xC0921000U, 0xC0922000U) == 0);
    assert(cbuf.error == 0 && cbuf.len_words > 60U);

    free(fp); free(iq_blob); free(cfg_io);
    printf("[PASS] test_ipe680_multi_output_and_iq\n");
}

/* ============================================================================
 * Test 4: BPS 680 Offline 50MP Still + SFE 780 2-Exp / 3-Exp sHDR RT-CDM 2.1
 * ============================================================================ */
static void test_bps680_and_sfe780(void)
{
    /* 1. Verify BLS 1.2 exact 18-bit hardware values (IMX800 BL=64 vs OV32C BL=2!) */
    uint32_t off18 = 0U, scale = 0U;
    qcom_cam_bps_calc_bls12(64U, &off18, &scale);
    assert(off18 == 0x04000U && scale == 0x0888U);
    qcom_cam_bps_calc_bls12(2U, &off18, &scale);
    assert(off18 == 0x00200U && scale == 0x0804U);

    /* Verify WB 2.1 exact IMX800 D50 packed gains (bps_ipe_sfe_spec.md §5.3) */
    assert(qcom_cam_bps_pack_wb21_gain(1024U) == 0x08000000U);
    assert(qcom_cam_bps_pack_wb21_gain(1748U) == 0x0DA80000U);
    assert(qcom_cam_bps_pack_wb21_gain(2097U) == 0x10620000U);

    /* 2. Build 50MP IMX800 ZSL still BPS 680 ConfigIo & FrameProcess + CDM */
    QcomCamBpsJobCfg bcfg;
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.sensor_id        = QCOM_CAM_REAR_MAIN;
    bcfg.color_std        = QCOM_CAM_CST_BT709_FULL;
    bcfg.raw_format       = QCOM_CAM_ICP_FMT_MIPI_10;
    bcfg.bayer_order      = 0U; /* RGGB */
    bcfg.raw_width        = 8192U;
    bcfg.raw_height       = 6144U;
    bcfg.raw_stride       = 10240U;
    bcfg.raw_iova         = 0xC5000000U;
    bcfg.out_format       = QCOM_CAM_ICP_FMT_UBWC_TP_10;
    bcfg.out_y_stride     = 10944U;
    bcfg.out_y_scanline   = 6144U;
    bcfg.out_uv_stride    = 10944U;
    bcfg.out_uv_scanline  = 3072U;
    bcfg.out_y_iova       = 0xC9000000U;
    bcfg.out_uv_iova      = 0xCD000000U;
    bcfg.out_ds4_iova     = 0xCF000000U;
    bcfg.stats_bg_iova    = 0xCF800000U;
    bcfg.scratch_iova     = 0xCF900000U;
    bcfg.scratch_bytes    = 0x20000U;
    bcfg.bls_10b[0] = 64U; bcfg.bls_10b[1] = 64U; bcfg.bls_10b[2] = 64U; bcfg.bls_10b[3] = 64U;
    bcfg.wb_gain_q10[0] = 1024U; bcfg.wb_gain_q10[1] = 1748U; bcfg.wb_gain_q10[2] = 2097U;
    const int16_t id_ccm[9] = { 1024, 0, 0, 0, 1024, 0, 0, 0, 1024 };
    memcpy(bcfg.ccm_rgb_q10, id_ccm, sizeof(id_ccm));

    QcomCamBpsConfigIo b_io;
    QcomCamBpsFrameProcess b_fp;
    assert(qcom_cam_bps_build_config_io(&bcfg, &b_io) == 0);
    assert(b_io.cmdData.images[QCOM_CAM_BPS_IN_RAW].info.format == QCOM_CAM_ICP_FMT_MIPI_10);
    assert(b_io.cmdData.images[QCOM_CAM_BPS_IN_RAW].info.dimensions.widthPixels == 8192U);
    assert(b_io.cmdData.images[QCOM_CAM_BPS_OUT_FULL].info.format == QCOM_CAM_ICP_FMT_UBWC_TP_10);
    assert(b_io.cmdData.images[QCOM_CAM_BPS_OUT_DS4].info.dimensions.widthPixels == 2048U);

    assert(qcom_cam_bps_build_frame_process(&bcfg, 77U, 987654321ULL, 0U,
                                            0xC08A0000U, 0xC08B0000U, 0xC08C0000U, 0x4000U,
                                            0xC08D0000U, &b_fp) == 0);
    assert(b_fp.cmdData.requestId == 77U);
    assert(b_fp.cmdData.frameSets[0].frameBuffers[QCOM_CAM_BPS_IN_RAW].bufferPtr[0] == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC5000000U));
    assert(b_fp.cmdData.frameSets[0].frameBuffers[QCOM_CAM_BPS_OUT_FULL].bufferPtr[0] == QCOM_CAM_ICP_IOVA_TO_BUF_PTR(0xC9000000U));

    uint32_t cdm_words[256];
    QcomCamCdmBuf cbuf;
    qcom_cam_cdm_buf_init(&cbuf, cdm_words, 256U);
    assert(qcom_cam_bps_emit_cdm(&cbuf, &bcfg, 0xC0A00000U, 0xC0A01000U, 0xC0A02000U, 0U) == 0);
    assert(cbuf.error == 0 && cbuf.len_words > 40U);

    /* 3. SFE 780 inline 2-exp (SFE0 0x09E000) & 3-exp (SFE1 0x0A6000) sHDR RT-CDM 2.1 emission */
    QcomCamSfeShdrCfg sfe;
    memset(&sfe, 0, sizeof(sfe));
    sfe.sfe_idx         = 0U;
    sfe.mode            = QCOM_CAM_SFE_MODE_SHDR_2EXP;
    sfe.width           = 4384U;
    sfe.height          = 2464U;
    sfe.bls_10b[0] = 64U; sfe.bls_10b[1] = 64U; sfe.bls_10b[2] = 64U; sfe.bls_10b[3] = 64U;
    sfe.exp_ratio_ls_q8 = 1024U; /* 4.0x */
    sfe.hdr_lut_iova[0] = 0x00200000U;
    sfe.hdr_lut_iova[1] = 0x00201000U;
    sfe.rm_iova[0]      = 0x00300000U;
    sfe.rm_stride[0]    = 5488U;
    sfe.enable_rs_stats = 1U;

    qcom_cam_cdm_buf_init(&cbuf, cdm_words, 256U);
    assert(qcom_cam_sfe_emit_shdr_cdm(&cbuf, &sfe) == 0);
    /* First word MUST be RT-CDM CHANGE_BASE(SFE0 = 0x03C000)! */
    assert(cdm_words[0] == ((QCOM_CAM_CDM_OP_CHANGE_BASE << 24) | QCOM_CAM_RT_CDM_BASE_SFE0));

    /* 3-exposure on SFE1 -> RT-CDM CHANGE_BASE(SFE1 = 0x044000) */
    sfe.sfe_idx         = 1U;
    sfe.mode            = QCOM_CAM_SFE_MODE_SHDR_3EXP;
    sfe.exp_ratio_lm_q8 = 512U;
    qcom_cam_cdm_buf_init(&cbuf, cdm_words, 256U);
    assert(qcom_cam_sfe_emit_shdr_cdm(&cbuf, &sfe) == 0);
    assert(cdm_words[0] == ((QCOM_CAM_CDM_OP_CHANGE_BASE << 24) | QCOM_CAM_RT_CDM_BASE_SFE1));

    printf("[PASS] test_bps680_and_sfe780\n");
}

/* ============================================================================
 * Test 5: Unified IPE 680 / BPS 680 Striping Continuity Across 4K / 8K / 50MP
 * ============================================================================ */
static void verify_spans_continuous(const QcomCamStripeSpan *spans, uint32_t n,
                                    uint32_t width, uint32_t line_buf_px)
{
    assert(n >= 1U);
    assert(spans[0].out_first == 0U && spans[0].is_first == 1U && spans[0].left_overlap == 0U);
    assert(spans[n - 1U].out_last == (uint16_t)(width - 1U) && spans[n - 1U].is_last == 1U && spans[n - 1U].right_overlap == 0U);
    for (uint32_t i = 0U; i < n; i++) {
        const uint32_t in_w = (uint32_t)(spans[i].in_last - spans[i].in_first + 1U);
        assert(in_w <= line_buf_px); /* Strict HW line-buffer invariant! */
        assert(spans[i].in_first <= spans[i].out_first);
        assert(spans[i].in_last  >= spans[i].out_last);
        if (i > 0U) {
            /* Zero gap, zero duplicate pixels across adjacent output stripes! */
            assert(spans[i].out_first == (uint16_t)(spans[i - 1U].out_last + 1U));
            assert((spans[i].out_first & 1U) == 0U); /* Even CFA/chroma boundary! */
        }
    }
}

static void test_ipe_bps_striping_continuity(void)
{
    QcomCamStripeSpan spans[64];

    /* Check exact Xiaomi 13 widths: 4K (3840), 8K (7680), 50MP (8192), Portrait 4K (2160) */
    const uint32_t widths[4]      = { 3840U, 7680U, 8192U, 2160U };
    const uint32_t exp_ipe_n[4]   = { 16U,   32U,   35U,   9U    };
    const uint32_t exp_bps_n[4]   = { 10U,   20U,   22U,   6U    };

    for (uint32_t i = 0U; i < 4U; i++) {
        const uint32_t ni = qcom_cam_ipe_compute_stripes(widths[i], QCOM_CAM_IPE680_OVERLAP_FULL_PX, 0, spans, 64U);
        assert(ni == exp_ipe_n[i]);
        verify_spans_continuous(spans, ni, widths[i], QCOM_CAM_IPE680_LINE_BUF_PX);

        const uint32_t nb = qcom_cam_bps_compute_stripes(widths[i], QCOM_CAM_BPS680_OVERLAP_PX, 0, spans, 64U);
        assert(nb == exp_bps_n[i]);
        verify_spans_continuous(spans, nb, widths[i], QCOM_CAM_BPS680_LINE_BUF_PX);
    }

    /* Single-stripe fast path (<= 336 IPE, <= 448 BPS) */
    assert(qcom_cam_ipe_compute_stripes(320U, 48U, 0, spans, 64U) == 1U);
    verify_spans_continuous(spans, 1U, 320U, QCOM_CAM_IPE680_LINE_BUF_PX);
    assert(qcom_cam_bps_compute_stripes(448U, 32U, 0, spans, 64U) == 1U);
    verify_spans_continuous(spans, 1U, 448U, QCOM_CAM_BPS680_LINE_BUF_PX);

    /* Full binary DWARF blob generation for 50MP (8192x6144) IPE & BPS */
    uint8_t *blob = (uint8_t *)calloc(131072U, 1U);
    assert(blob != NULL);

    QcomCamStripingCfg scfg;
    memset(&scfg, 0, sizeof(scfg));
    scfg.in_width        = 8192U;
    scfg.in_height       = 6144U;
    scfg.out_width       = 8192U;
    scfg.out_height      = 6144U;
    scfg.disp_width      = 1920U;
    scfg.disp_height     = 1440U;
    scfg.app_width       = 640U;
    scfg.app_height      = 480U;
    scfg.num_passes      = 4U; /* Full + DS4 + DS16 + DS64 */
    scfg.ica_rotation_en = 0U;

    uint32_t total_b = 0U, full_ns = 0U;
    assert(qcom_cam_ipe_build_striping_blob(&scfg, blob, 131072U, &total_b, &full_ns) == 0);
    assert(full_ns == 35U);
    const QcomCamIpeStripingOutMultiFrame *imf = (const QcomCamIpeStripingOutMultiFrame *)blob;
    assert(imf->frame.numPassesUsed == 4U);
    assert(imf->frame.passes[0].numStripes == 35U);
    const uint32_t p0_off = (uint32_t)offsetof(QcomCamIpeStripingOutMultiFrame, frame.passes[0]);
    const uint32_t p0_fmt_off = (uint32_t)offsetof(QcomCamIpeStripingOutMultiFrame, formats);
    const uint32_t hdr_aligned = ((uint32_t)sizeof(QcomCamIpeStripingOutMultiFrame) + 7U) & ~7U;
    assert(imf->frame.passes[0].stripesArrayOffset == (hdr_aligned - p0_off));
    assert(imf->frame.passes[0].formatsArrayOffset == (p0_off - p0_fmt_off));
    assert(imf->totalSize == total_b);

    /* P0-2 / P0-3: Verify authentic DWARF lineRange[42][2], pixelRange[42][2], striping ports 20/21/30,
     * and MNDS [1..6] Luma+Chroma ([0] unused!) on dual-scaler where Video (3840x2160) > Display (1920x1080)! */
    memset(&scfg, 0, sizeof(scfg));
    scfg.in_width     = 4384U;
    scfg.in_height    = 2464U;
    scfg.out_width    = 3840U;
    scfg.out_height   = 2160U;
    scfg.disp_width   = 1920U;
    scfg.disp_height  = 1080U;
    scfg.video_width  = 3840U;
    scfg.video_height = 2160U;
    scfg.app_width    = 640U;
    scfg.app_height   = 480U;
    scfg.num_passes   = 1U;
    assert(qcom_cam_ipe_build_striping_blob(&scfg, blob, 131072U, &total_b, &full_ns) == 0);
    assert(full_ns == 16U);
    const QcomCamIpeStripingOutPass *p0 = &imf->frame.passes[0];
    assert(p0->lineRange[0][0] == 0U && p0->lineRange[0][1] == 2159U);
    assert(p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0]  == 0U &&
           p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1]  == 1079U);
    assert(p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0] == 0U &&
           p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] == 2159U);
    assert(p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][0]   == 0U &&
           p0->lineRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][1]   == 479U);
    assert(p0->mndsPass[0].en == 0U && p0->mndsPass[0].output_l == 0U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].en == 1U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].output_l == 1080U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C].en == 1U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_DISP_C].output_l == 540U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].en == 0U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].output_l == 2160U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].en == 1U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].output_l == 1080U &&
           p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].input_l == 2160U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].phase_step == 0x400000U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_APP_Y].en == 1U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_APP_Y].output_l == 480U);
    assert(p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_APP_C].en == 1U && p0->mndsPass[QCOM_CAM_IPE_MNDS_IDX_APP_C].output_l == 240U);

    const QcomCamIpeStripingOutStripe *ist = (const QcomCamIpeStripingOutStripe *)((const uint8_t *)p0 + p0->stripesArrayOffset);
    for (uint32_t s = 0U; s < full_ns; s++) {
        /* Fetch ports 0..19 carry halo-expanded input spans; write ports 20/21/30 tile scaled outputs seamlessly! */
        assert(ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][0] <= ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0]);
        assert(ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_MAIN_FETCH][1] >= ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1]);
        assert(ist[s].mndsStripe[0].en == 0U && ist[s].mndsStripe[0].output_l == 0U);
        assert(ist[s].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_DISP_Y].en == 1U);
        assert(ist[s].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_DISP_C].en == 1U);
        assert(ist[s].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_VIDEO_Y].en == 0U);
        assert(ist[s].mndsStripe[QCOM_CAM_IPE_MNDS_IDX_VIDEO_C].en == 1U);
        if (s > 0U) {
            assert(ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0] ==
                   (uint16_t)(ist[s - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1] + 1U));
            assert((ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0] & 1U) == 0U);
            assert(ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0] ==
                   (uint16_t)(ist[s - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] + 1U));
            assert(ist[s].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][0] ==
                   (uint16_t)(ist[s - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][1] + 1U));
        }
    }
    assert(ist[0].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][0] == 0U);
    assert(ist[full_ns - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_DISP_OUT][1] == 1919U);
    assert(ist[0].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][0] == 0U);
    assert(ist[full_ns - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_VIDEO_OUT][1] == 3839U);
    assert(ist[0].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][0] == 0U);
    assert(ist[full_ns - 1U].pixelRange[QCOM_CAM_IPE_STRIPE_PORT_APP_OUT][1] == 639U);

    /* Verify portrait 90 deg rotation reduces 4K (3840x2160 -> out 2160x3840) IPE stripes from 16 -> 9! */
    scfg.in_width        = 3840U;
    scfg.in_height       = 2160U;
    scfg.out_width       = 2160U;
    scfg.out_height      = 3840U;
    scfg.disp_width      = 0U;
    scfg.disp_height     = 0U;
    scfg.video_width     = 0U;
    scfg.video_height    = 0U;
    scfg.app_width       = 0U;
    scfg.app_height      = 0U;
    scfg.num_passes      = 1U;
    scfg.ica_rotation_en = 1U;
    assert(qcom_cam_ipe_build_striping_blob(&scfg, blob, 131072U, &total_b, &full_ns) == 0);
    assert(full_ns == 9U);
    assert(total_b == (uint32_t)(hdr_aligned + 9U * sizeof(QcomCamIpeStripingOutStripe)));

    /* BPS 50MP striping blob (verify authentic DWARF lineRange[7][2] & pixelRange[7][2]) */
    scfg.in_width        = 8192U;
    scfg.in_height       = 6144U;
    scfg.ica_rotation_en = 0U;
    assert(qcom_cam_bps_build_striping_blob(&scfg, blob, 131072U, &total_b, &full_ns) == 0);
    assert(full_ns == 22U);
    const QcomCamBpsStripingOutMultiFrame *bmf = (const QcomCamBpsStripingOutMultiFrame *)blob;
    assert(bmf->frame.passes[0].numStripes == 22U);
    assert(bmf->frame.passes[0].stripesArrayOffset == sizeof(QcomCamBpsStripingOutMultiFrame));
    assert(bmf->frame.passes[0].lineRange[0][0] == 0U && bmf->frame.passes[0].lineRange[0][1] == 6143U);
    assert(bmf->frame.passes[0].lineRange[6][0] == 0U && bmf->frame.passes[0].lineRange[6][1] == 6143U);
    const QcomCamBpsStripingOutStripe *bst = (const QcomCamBpsStripingOutStripe *)(blob + bmf->frame.passes[0].stripesArrayOffset);
    assert(bst[0].pixelRange[0][0] == 0U && bst[21].pixelRange[1][1] == 8191U);
    assert(bst[1].pixelRange[0][0] < bst[1].pixelRange[1][0]); /* Port 0 has 32px left halo; Port 1 is disjoint! */
    assert(bst[1].pixelRange[1][0] == (uint16_t)(bst[0].pixelRange[1][1] + 1U));

    free(blob);
    printf("[PASS] test_ipe_bps_striping_continuity\n");
}

int main(void)
{
    test_icp_pil_hfi_and_sessions();
    test_ica411_cooperative_ois_eis();
    test_ipe680_multi_output_and_iq();
    test_bps680_and_sfe780();
    test_ipe_bps_striping_continuity();
    printf("ALL cam_icp_ipe_host TESTS PASSED\n");
    return 0;
}
