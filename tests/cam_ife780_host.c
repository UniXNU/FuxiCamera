/*
 * cam_ife780_host.c - Host ASan+UBSan unit tests for PR #12:
 *   Full IFE 780 IPP 67-block pipeline, RT-CDM 2.1 compilation, BUS_WR WM0..26,
 *   UBWC 4.0 (0x1036 HBB=16), DISPLAY_FULL WM4..5 vs WM1 quirk, Dual-IFE striping,
 *   and Hardware 3A / AFD (RS16 + 720-entry Q10 LUT) / CAF10 / LTM / FD stats.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamIfe780.h"

/* =========================================================================
 * Binary RT-CDM 2.1 Command-Buffer Interpreter (Verifies Exact Wire Packets)
 * ========================================================================= */
#define MOCK_IFE_WORDS   (0xD000U / 4U)
#define MOCK_CSID_WORDS  (0x0D00U / 4U)
#define MOCK_MAX_DMIS    32U

typedef struct MockDmiRecord {
    uint32_t base;
    uint8_t  opcode;
    uint8_t  sel;
    uint32_t dmi_off;
    uint32_t iova;
    uint32_t bytes;
} MockDmiRecord;

typedef struct MockCdmState {
    uint32_t cur_base;
    uint32_t ife_reg[3][MOCK_IFE_WORDS];
    uint8_t  ife_written[3][MOCK_IFE_WORDS];
    uint32_t csid_reg[3][MOCK_CSID_WORDS];
    uint8_t  csid_written[3][MOCK_CSID_WORDS];
    MockDmiRecord dmis[MOCK_MAX_DMIS];
    uint32_t dmi_cnt;
    uint32_t irq_cnt;
    uint8_t  last_irq_cookie;
    uint32_t base_switches;
} MockCdmState;

static void mock_cdm_write_reg(MockCdmState *st, uint32_t off, uint32_t val)
{
    assert((off & 3U) == 0U);
    const uint32_t widx = off >> 2;
    if (st->cur_base == QCOM_CAM_RT_CDM_BASE_IFE0) {
        assert(widx < MOCK_IFE_WORDS);
        st->ife_reg[0][widx]     = val;
        st->ife_written[0][widx] = 1U;
    } else if (st->cur_base == QCOM_CAM_RT_CDM_BASE_IFE1) {
        assert(widx < MOCK_IFE_WORDS);
        st->ife_reg[1][widx]     = val;
        st->ife_written[1][widx] = 1U;
    } else if (st->cur_base == QCOM_CAM_RT_CDM_BASE_IFE2) {
        assert(widx < MOCK_IFE_WORDS);
        st->ife_reg[2][widx]     = val;
        st->ife_written[2][widx] = 1U;
    } else if (st->cur_base == QCOM_CAM_RT_CDM_BASE_CSID0) {
        assert(widx < MOCK_CSID_WORDS);
        st->csid_reg[0][widx]     = val;
        st->csid_written[0][widx] = 1U;
    } else if (st->cur_base == QCOM_CAM_RT_CDM_BASE_CSID1) {
        assert(widx < MOCK_CSID_WORDS);
        st->csid_reg[1][widx]     = val;
        st->csid_written[1][widx] = 1U;
    } else if (st->cur_base == QCOM_CAM_RT_CDM_BASE_CSID2) {
        assert(widx < MOCK_CSID_WORDS);
        st->csid_reg[2][widx]     = val;
        st->csid_written[2][widx] = 1U;
    } else {
        assert(0 && "Unexpected CHANGE_BASE target in CDM replay");
    }
}

static void mock_cdm_replay(MockCdmState *st, const QcomCamCdmBuf *buf)
{
    assert(buf->error == 0);
    uint32_t pos = 0U;
    while (pos < buf->len_words) {
        const uint32_t w0 = buf->words[pos++];
        const uint8_t  op = (uint8_t)(w0 >> 24);
        if (op == QCOM_CAM_CDM_OP_CHANGE_BASE) {
            st->cur_base = w0 & 0x00FFFFFFU;
            st->base_switches++;
        } else if (op == QCOM_CAM_CDM_OP_REG_CONT) {
            const uint32_t cnt = w0 & 0xFFFFU;
            assert(pos + 1U + cnt <= buf->len_words);
            const uint32_t off = buf->words[pos++] & 0x00FFFFFFU;
            for (uint32_t i = 0U; i < cnt; i++) {
                mock_cdm_write_reg(st, off + 4U * i, buf->words[pos++]);
            }
        } else if (op == QCOM_CAM_CDM_OP_REG_RANDOM) {
            const uint32_t cnt = w0 & 0xFFFFU;
            assert(pos + 2U * cnt <= buf->len_words);
            for (uint32_t i = 0U; i < cnt; i++) {
                const uint32_t off = buf->words[pos++] & 0x00FFFFFFU;
                const uint32_t val = buf->words[pos++];
                mock_cdm_write_reg(st, off, val);
            }
        } else if (op == QCOM_CAM_CDM_OP_DMI || op == QCOM_CAM_CDM_OP_DMI_32 || op == QCOM_CAM_CDM_OP_DMI_64) {
            assert(pos + 2U <= buf->len_words);
            const uint32_t iova = buf->words[pos++];
            const uint32_t w2   = buf->words[pos++];
            assert(st->dmi_cnt < MOCK_MAX_DMIS);
            MockDmiRecord *d = &st->dmis[st->dmi_cnt++];
            d->base    = st->cur_base;
            d->opcode  = op;
            d->sel     = (uint8_t)(w2 >> 24);
            d->dmi_off = w2 & 0x00FFFFFFU;
            d->iova    = iova;
            d->bytes   = (w0 & 0xFFFFU) + 1U;
        } else if (op == QCOM_CAM_CDM_OP_GEN_IRQ) {
            assert(pos + 1U <= buf->len_words);
            const uint32_t w1 = buf->words[pos++];
            st->irq_cnt++;
            st->last_irq_cookie = (uint8_t)(w1 & 0xFFU);
        } else {
            assert(0 && "Unsupported CDM opcode in test");
        }
    }
    assert(pos == buf->len_words);
}

static uint32_t mock_ife_rd(const MockCdmState *st, uint32_t ife_idx, uint32_t off)
{
    assert(ife_idx < 3U && (off & 3U) == 0U && (off >> 2) < MOCK_IFE_WORDS);
    assert(st->ife_written[ife_idx][off >> 2] == 1U);
    return st->ife_reg[ife_idx][off >> 2];
}

/* =========================================================================
 * Mock MMIO for Direct IFE Reset & BUS_WR Composite-Group IRQ Demux
 * ========================================================================= */
typedef struct FakeIfeMmio {
    uint32_t hw_version;
    uint32_t top_irq_mask0;
    uint32_t top_irq_status0;
    uint32_t top_irq_clear0;
    uint32_t top_irq_cmd;
    uint32_t global_reset_cmd;
    uint32_t bus_irq_status0;
    uint32_t bus_irq_status1;
    uint32_t bus_irq_clear0;
    uint32_t bus_irq_clear1;
    uint32_t bus_irq_cmd;
    uint32_t reset_poll_delay;
} FakeIfeMmio;

static uint32_t fake_ife_rd32(void *ctx, uint32_t region, uint32_t off)
{
    FakeIfeMmio *f = (FakeIfeMmio *)ctx;
    assert(region == QCOM_CAM_REG_VFE0 || region == QCOM_CAM_REG_VFE1 || region == QCOM_CAM_REG_VFE2);
    if (off == IFE780_HW_VERSION) return f->hw_version;
    if (off == IFE780_TOP_IRQ_STATUS_0) {
        if (f->reset_poll_delay > 0U) {
            f->reset_poll_delay--;
            return 0U;
        }
        return f->top_irq_status0;
    }
    if (off == IFE780_BUS_IRQ_STATUS_0) return f->bus_irq_status0;
    if (off == IFE780_BUS_IRQ_STATUS_1) return f->bus_irq_status1;
    return 0U;
}

static void fake_ife_wr32(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeIfeMmio *f = (FakeIfeMmio *)ctx;
    assert(region == QCOM_CAM_REG_VFE0 || region == QCOM_CAM_REG_VFE1 || region == QCOM_CAM_REG_VFE2);
    if (off == IFE780_TOP_IRQ_MASK_0)     f->top_irq_mask0 = val;
    if (off == IFE780_GLOBAL_RESET_CMD) {
        f->global_reset_cmd = val;
        if (val == IFE780_GLOBAL_RESET_ALL) f->top_irq_status0 |= 0x80000000U;
    }
    if (off == IFE780_TOP_IRQ_CLEAR_0)    f->top_irq_clear0 = val;
    if (off == IFE780_TOP_IRQ_CMD) {
        f->top_irq_cmd = val;
        if (val & 1U) f->top_irq_status0 &= ~f->top_irq_clear0;
    }
    if (off == IFE780_BUS_IRQ_CLEAR_0)    f->bus_irq_clear0 = val;
    if (off == IFE780_BUS_IRQ_CLEAR_1)    f->bus_irq_clear1 = val;
    if (off == IFE780_BUS_IRQ_CMD) {
        f->bus_irq_cmd = val;
        if (val & 1U) {
            f->bus_irq_status0 &= ~f->bus_irq_clear0;
            f->bus_irq_status1 &= ~f->bus_irq_clear1;
        }
    }
}

static void fake_udelay(void *ctx, uint32_t us) { (void)ctx; (void)us; }

/* =========================================================================
 * Test 1: Dynamic 4-Sensor -> Full IFE 780 / Dual-IFE / IFE_LITE Allocator
 * ========================================================================= */
static void test_dynamic_4sensor_router(void)
{
    QcomCamIfe780Router r;
    qcom_cam_ife780_router_init(&r);

    const QcomCamSensorModeDesc *m_wide  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN,  QCOM_CAM_MODE_VIDEO_4_3_BIN_30);
    const QcomCamSensorModeDesc *m_tele  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_TELE,  QCOM_CAM_MODE_VIDEO_4K_30);
    const QcomCamSensorModeDesc *m_ultra = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_STILL_4_3_30);
    const QcomCamSensorModeDesc *m_front = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,      QCOM_CAM_MODE_STILL_4_3_30);
    assert(m_wide && m_tele && m_ultra && m_front);

    QcomCamIfe780Route rw, rt, ru, rf;
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_MAIN,  m_wide,  1, &rw) == 0);
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_TELE,  m_tele,  1, &rt) == 0);
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_ULTRA, m_ultra, 1, &ru) == 0);
    /* 4th simultaneous sensor gracefully falls back to IFE_LITE0 */
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_FRONT,      m_front, 1, &rf) == 0);

    assert(rw.is_dual_ife == 0U && rw.is_lite == 0U && rw.primary.ife_idx == 0U);
    assert(rw.primary.ife_cam_base == QCOM_CAM_RT_CDM_BASE_IFE0);
    assert(rw.primary.csid_cam_base == QCOM_CAM_RT_CDM_BASE_CSID0);
    assert(rw.phy_sel == 3U); /* IMX800 CSIPHY2 -> phy_sel 3 */
    assert((rw.csid_rx_cfg0 & CSID780_RX_CFG0_PHY_MODE_CPHY) != 0U);
    assert(rw.bayer_hw_phase == IFE780_BAYER_HW_BGGR);

    assert(rt.is_dual_ife == 0U && rt.is_lite == 0U && rt.primary.ife_idx == 1U);
    assert(rt.phy_sel == 2U); /* S5K3K1 CSIPHY1 -> phy_sel 2 */
    assert(rt.bayer_hw_phase == IFE780_BAYER_HW_GRBG);

    assert(ru.is_dual_ife == 0U && ru.is_lite == 0U && ru.primary.ife_idx == 2U);
    assert(ru.phy_sel == 1U); /* OV13B10 CSIPHY0 -> phy_sel 1 */
    assert(ru.bayer_hw_phase == IFE780_BAYER_HW_BGGR);

    assert(rf.is_dual_ife == 0U && rf.is_lite == 1U && rf.primary.ife_idx == 0U);
    assert(rf.primary.vfe_region == QCOM_CAM_REG_VFE_LITE0);
    assert(rf.phy_sel == 5U); /* OV32C CSIPHY4 -> phy_sel 5 */

    /* Free all and verify automatic Dual-IFE (> 4608 px) for 50MP, 8K, and 32MP */
    qcom_cam_ife780_router_free(&r, &rw);
    qcom_cam_ife780_router_free(&r, &rt);
    qcom_cam_ife780_router_free(&r, &ru);
    qcom_cam_ife780_router_free(&r, &rf);

    const QcomCamSensorModeDesc *m_50m = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_FULL_RES);
    const QcomCamSensorModeDesc *m_8k  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_8K_30);
    const QcomCamSensorModeDesc *m_32m = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,     QCOM_CAM_MODE_STILL_FULL_RES);
    assert(m_50m && m_50m->raw_width == 8192U);
    assert(m_8k  && m_8k->raw_width == 7680U);
    assert(m_32m && m_32m->raw_width == 6528U);

    QcomCamIfe780Route r50;
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_MAIN, m_50m, 1, &r50) == 0);
    assert(r50.is_dual_ife == 1U && r50.is_lite == 0U);
    assert(r50.primary.ife_idx == 0U && r50.secondary.ife_idx == 1U);
    assert(r50.primary.ife_cam_base == QCOM_CAM_RT_CDM_BASE_IFE0);
    assert(r50.secondary.ife_cam_base == QCOM_CAM_RT_CDM_BASE_IFE1);
    assert(r50.recommended_corner == QCOM_CAM_CLK_NOMINAL);
    /* While Dual-IFE owns IFE0+IFE1, another single Full IFE (IFE2) is still free! */
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_ULTRA, m_ultra, 1, &ru) == 0);
    assert(ru.primary.ife_idx == 2U && ru.is_lite == 0U);
    /* Second Dual-IFE request while only 0 Full IFEs remain must fail with -2 */
    QcomCamIfe780Route r32_fail;
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_FRONT, m_32m, 1, &r32_fail) == -2);

    qcom_cam_ife780_router_free(&r, &r50);
    qcom_cam_ife780_router_free(&r, &ru);

    /* Now 8K and 32MP Dual-IFE succeed cleanly */
    QcomCamIfe780Route r8k, r32;
    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_REAR_MAIN, m_8k, 1, &r8k) == 0);
    assert(r8k.is_dual_ife == 1U && r8k.primary.ife_idx == 0U && r8k.secondary.ife_idx == 1U);
    qcom_cam_ife780_router_free(&r, &r8k);

    assert(qcom_cam_ife780_router_alloc(&r, QCOM_CAM_FRONT, m_32m, 1, &r32) == 0);
    assert(r32.is_dual_ife == 1U && r32.phy_sel == 5U);
    assert(r32.primary.ife_idx == 0U && r32.secondary.ife_idx == 1U);
    qcom_cam_ife780_router_free(&r, &r32);

    printf("  [PASS] test_dynamic_4sensor_router (4-sensor IFE0/1/2 + IFE_LITE fallback + Dual-IFE 50MP/8K/32MP)\n");
}

/* =========================================================================
 * Test 2: Dual-IFE Striping Continuity & MNDS23 Q21 Phase Math
 * ========================================================================= */
static void test_dual_ife_striping(void)
{
    /* Single-IFE 4000x3000 (OV13B10 <= 4000) */
    QcomCamIfe780StripePlan sp_single;
    assert(qcom_cam_ife780_compute_stripes(4000U, 3000U, 1920U, 1440U, 0, 1, &sp_single) == 0);
    assert(sp_single.is_dual == 0U);
    assert(sp_single.left.csid_first_px == 0U && sp_single.left.csid_last_px == 3999U);
    assert(sp_single.left.out_w == 1920U && sp_single.left.wm_h_init_y == 0U);

    /* Single-IFE IMX800 4096x3072 -> 4000x3000 UBWC_TP10 (<= 4608 line buffer, live-proven 30fps 0 ovf) */
    QcomCamIfe780StripePlan sp_imx;
    assert(qcom_cam_ife780_compute_stripes(4096U, 3072U, 4000U, 3000U, 1, 1, &sp_imx) == 0);
    assert(sp_imx.is_dual == 0U && sp_imx.left.out_w == 4000U && sp_imx.left.wm_h_init_y == 0U);

    /* Dual-IFE IMX800 50MP 1:1 (8192x6144 -> 8192x6144) with BPCABF411 (overlap=256) */
    QcomCamIfe780StripePlan sp50;
    assert(qcom_cam_ife780_compute_stripes(8192U, 6144U, 8192U, 6144U, 0, 1, &sp50) == 0);
    assert(sp50.is_dual == 1U && sp50.overlap_px == IFE780_DUAL_OVERLAP_FULL);
    assert(sp50.left.csid_first_px == 0U && sp50.left.csid_last_px == (4096U + IFE780_DUAL_OVERLAP_FULL - 1U));
    assert(sp50.left.stripe_in_w == (4096U + IFE780_DUAL_OVERLAP_FULL) && sp50.left.stripe_in_w <= IFE780_SINGLE_LINE_BUF_MAX);
    assert(sp50.right.csid_first_px == (4096U - IFE780_DUAL_OVERLAP_FULL) && (sp50.right.csid_first_px & 1U) == 0U);
    assert(sp50.right.csid_last_px == 8191U && sp50.right.stripe_in_w == (4096U + IFE780_DUAL_OVERLAP_FULL));
    assert(sp50.left.out_w == 4096U && sp50.right.out_w == 4096U);
    assert(sp50.right.wm_h_init_y == 4096U && sp50.right.wm_h_init_uv == 4096U);
    assert((sp50.right.csid_first_px + sp50.right.mnds_y_pixel_offset + sp50.right.out_crop_first_y) == 4096U);
    assert(sp50.right.mnds_y_phase_init == 0U);
    assert(sp50.left.stats_h_width + sp50.right.stats_h_width == 8192U);

    /* Dual-IFE IMX800 50MP downscaled to non-integer ratio (8192x6144 -> 3840x2160, BPC bypassed -> overlap=128) */
    QcomCamIfe780StripePlan sp50_4k;
    assert(qcom_cam_ife780_compute_stripes(8192U, 6144U, 3840U, 2160U, 1, 0, &sp50_4k) == 0);
    assert(sp50_4k.is_dual == 1U && sp50_4k.overlap_px == IFE780_DUAL_OVERLAP_MIN);
    assert((sp50_4k.split_out_x % 192U) == 0U); /* UBWC_TP10 192px (256B superblock) alignment */
    assert(sp50_4k.left.out_w + sp50_4k.right.out_w == 3840U);
    /* Verify exact Q21 phase continuity across the stripe seam including post-MNDS CROP_H! */
    const uint64_t step_q21 = (((uint64_t)8192U << 21) + 1920ULL) / 3840ULL;
    const uint64_t expect_x_q21 = (uint64_t)sp50_4k.split_out_x * step_q21;
    const uint64_t actual_x_q21 = (((uint64_t)(sp50_4k.right.csid_first_px + sp50_4k.right.mnds_y_pixel_offset) << 21)
                                   | (uint64_t)sp50_4k.right.mnds_y_phase_init)
                                  + (uint64_t)sp50_4k.right.out_crop_first_y * step_q21;
    assert(actual_x_q21 == expect_x_q21);

    /* Dual-IFE IMX800 8K (7680x4320) & OV32C 32MP (6528x4896) */
    QcomCamIfe780StripePlan sp8k, sp32;
    assert(qcom_cam_ife780_compute_stripes(7680U, 4320U, 7680U, 4320U, 0, 1, &sp8k) == 0);
    assert(sp8k.is_dual == 1U && sp8k.left.csid_last_px == (3840U + IFE780_DUAL_OVERLAP_FULL - 1U) &&
           sp8k.right.csid_first_px == (3840U - IFE780_DUAL_OVERLAP_FULL));
    assert(qcom_cam_ife780_compute_stripes(6528U, 4896U, 6528U, 4896U, 0, 1, &sp32) == 0);
    assert(sp32.is_dual == 1U && sp32.left.csid_last_px == (3264U + IFE780_DUAL_OVERLAP_FULL - 1U) &&
           sp32.right.csid_first_px == (3264U - IFE780_DUAL_OVERLAP_FULL));
    assert(sp32.right.lsc_grid_idx == ((sp32.right.csid_first_px >> 1) / ((6528U >> 1) / 16U)));

    printf("  [PASS] test_dual_ife_striping (50MP/8K/32MP overlap, even CFA start, MNDS23 Q21 seam continuity)\n");
}

/* =========================================================================
 * Test 3: All 4 Xiaomi 13 Sensors RT-CDM 2.1 Compilation & Replay
 * ========================================================================= */
static void test_all_4_sensors_cdm_pipeline(void)
{
    /* Verify golden D50 WB 2.1.1 (exact G, B, R register order 0x4568/456C/4570!) */
    const struct {
        QcomCamSensorId id;
        uint32_t exp_g;
        uint32_t exp_b;
        uint32_t exp_r;
        uint32_t exp_bls_scale;
        uint8_t  exp_d50_qf;
    } kExpect[4] = {
        { QCOM_CAM_REAR_MAIN,  0x08000000U, 0x0DA80000U, 0x10620000U, 0x087FU, 3U },
        { QCOM_CAM_FRONT,      0x08000000U, 0x0D320000U, 0x0CF60000U, 0x0888U, 2U }, /* OV32C: Q_FACTOR=2 (Q9)! */
        { QCOM_CAM_REAR_ULTRA, 0x08000000U, 0x0C160000U, 0x0DE20000U, 0x087FU, 3U },
        { QCOM_CAM_REAR_TELE,  0x08000000U, 0x0C220000U, 0x0E580000U, 0x087FU, 3U },
    };

    /* Verify OV32C Q_FACTOR == 2 (Q9) across ALL 5 CCT anchors! */
    const uint32_t kCcts[5] = { 2300U, 2850U, 4000U, 5000U, 6500U };
    for (uint32_t i = 0U; i < 5U; i++) {
        QcomCamIfe780CcCompiled cc_ov32c;
        qcom_cam_ife780_compile_cc141_sensor(QCOM_CAM_FRONT, kCcts[i], 0, &cc_ov32c);
        assert(cc_ov32c.q_factor == 2U); /* Q9 (scale 512) prevents 12-bit signed overflow! */
        assert(cc_ov32c.regs[9] == 2U);
        /* Unity row sums in Q9 == 512 */
        for (uint32_t r = 0U; r < 3U; r++) {
            const int32_t sum = (int32_t)cc_ov32c.gbr_coeff[r * 3U + 0U] +
                                (int32_t)cc_ov32c.gbr_coeff[r * 3U + 1U] +
                                (int32_t)cc_ov32c.gbr_coeff[r * 3U + 2U];
            assert(sum == 512);
        }
    }

    /* Verify Display P3 premultiplication shifts primary saturation while preserving neutral gray */
    QcomCamIfe780CcCompiled cc_srgb, cc_p3;
    qcom_cam_ife780_compile_cc141_sensor(QCOM_CAM_REAR_MAIN, 5000U, 0, &cc_srgb);
    qcom_cam_ife780_compile_cc141_sensor(QCOM_CAM_REAR_MAIN, 5000U, 1, &cc_p3);
    assert(cc_srgb.q_factor == 3U && cc_p3.is_display_p3 == 1U);
    assert(cc_p3.gbr_coeff[8] != cc_srgb.gbr_coeff[8]); /* RR coeff changes for P3_D65 primaries */
    const int32_t p3_scale = 1 << (cc_p3.q_factor + 7U);
    for (uint32_t r = 0U; r < 3U; r++) {
        const int32_t sum = (int32_t)cc_p3.gbr_coeff[r * 3U + 0U] +
                            (int32_t)cc_p3.gbr_coeff[r * 3U + 1U] +
                            (int32_t)cc_p3.gbr_coeff[r * 3U + 2U];
        assert(sum == p3_scale);
    }

    /* Verify LSC421 14-bit DMI packing & Gamma151 12-bit base/delta DMI packing */
    QcomCamLscTable lsc;
    memset(&lsc, 0, sizeof(lsc));
    lsc.valid = 1U;
    for (uint32_t i = 0U; i < IFE780_LSC_NODES; i++) {
        lsc.gain_q10[0][i] = (uint16_t)(1024U + i);      /* R */
        lsc.gain_q10[1][i] = (uint16_t)(1200U + i);      /* Gr */
        lsc.gain_q10[2][i] = (uint16_t)(1300U + i);      /* Gb */
        lsc.gain_q10[3][i] = (uint16_t)(1400U + i);      /* B */
    }
    uint32_t lsc_grr[IFE780_LSC_NODES], lsc_gbb[IFE780_LSC_NODES], lsc_grid[IFE780_LSC_NODES];
    qcom_cam_ife780_pack_lsc421_luts(&lsc, lsc_grr, lsc_gbb, lsc_grid);
    assert((lsc_grr[10] & 0x3FFFU) == 1034U && ((lsc_grr[10] >> 14) & 0x3FFFU) == 1210U);
    assert((lsc_gbb[10] & 0x3FFFU) == 1410U && ((lsc_gbb[10] >> 14) & 0x3FFFU) == 1310U);

    uint32_t gamma_lut[IFE780_GAMMA151_ENTRIES];
    qcom_cam_ife780_pack_gamma151_lut(QCOM_CAM_REAR_MAIN, QCOM_CAM_IFE_GAMMA_DISPLAY, gamma_lut);
    assert((gamma_lut[0] & 0xFFFU) == 0U); /* Black maps to 0 */
    assert((gamma_lut[255] & 0xFFFU) >= 4000U); /* Near-white monotonic top */
    for (uint32_t i = 0U; i < IFE780_GAMMA151_ENTRIES; i++) {
        const uint32_t y0 = gamma_lut[i] & 0xFFFU;
        const int32_t  d  = ((int32_t)((gamma_lut[i] >> 12) & 0xFFFU) << 20) >> 20;
        assert((int32_t)y0 + d >= 0 && (int32_t)y0 + d <= 4095); /* Never wraps past 12-bit 4095 */
        if (i + 1U < IFE780_GAMMA151_ENTRIES) {
            assert((gamma_lut[i + 1U] & 0xFFFU) >= y0);
        }
    }
    qcom_cam_ife780_pack_gamma151_linear_lut(gamma_lut);
    assert(gamma_lut[0] == (16U << 12));
    assert(gamma_lut[128] == ((16U << 12) | 2048U));
    assert(gamma_lut[255] == ((15U << 12) | 4080U));

    uint32_t uvg_lut[IFE780_UVGAMMA101_ENTRIES];
    qcom_cam_ife780_pack_uvgamma101_lut(uvg_lut);
    for (uint32_t i = 0U; i < IFE780_UVGAMMA101_ENTRIES; i++) {
        assert((uvg_lut[i] & ~0xFFFFFU) == 0U); /* Fits Titan 780 IFE 20-bit SRAM */
    }
    assert((uvg_lut[64] & 0x3FFU) == 512U && ((uvg_lut[64] >> 10) & 0x3FFU) == 8U);
    assert((uvg_lut[127] & 0x3FFU) == 1016U && ((uvg_lut[127] >> 10) & 0x3FFU) == 7U);

    /* Emit and replay complete RT-CDM 2.1 pipeline for ALL 4 sensors + ping-pong bank toggle */
    uint32_t cdm_words[1024];
    for (uint32_t s = 0U; s < 4U; s++) {
        const QcomCamSensorId sid = kExpect[s].id;
        const QcomCamSensorDesc *sd = qcom_cam_sensor_desc(sid);
        const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc(sid, QCOM_CAM_MODE_STILL_4_3_30);
        assert(sd && md);

        QcomCamIfe780Router router;
        QcomCamIfe780Route route;
        qcom_cam_ife780_router_init(&router);
        assert(qcom_cam_ife780_router_alloc(&router, sid, md, 1, &route) == 0);
        assert(route.is_lite == 0U && route.is_dual_ife == ((md->raw_width > IFE780_DUAL_TRIGGER_MAX_W) ? 1U : 0U));

        for (uint32_t fseq = 0U; fseq < 2U; fseq++) {
            QcomCamIfe780PipeCfg cfg;
            memset(&cfg, 0, sizeof(cfg));
            cfg.sensor_id        = sid;
            cfg.bayer_fmt        = sd->bayer_fmt;
            cfg.color_space      = (s == 0U && fseq == 1U) ? IFE780_CS_DISPLAY_P3_FULL : IFE780_CS_BT601_FULL;
            cfg.in_w             = md->raw_width;
            cfg.in_h             = md->raw_height;
            cfg.analog_gain_q8   = 256U;
            cfg.cct_k            = 5000U;
            cfg.frame_seq        = fseq;
            cfg.emit_safe_bypass = (fseq == 0U) ? 1U : 0U;
            cfg.enable_lsc       = 1U;
            cfg.enable_gamma     = 1U;
            cfg.enable_disp_out  = 1U;
            cfg.disp_out_w       = 1440U;
            cfg.disp_out_h       = 1080U;
            cfg.enable_vid_out   = 1U;
            cfg.vid_out_w        = md->raw_width;
            cfg.vid_out_h        = md->raw_height;
            cfg.vid_is_10bit     = 1U;
            cfg.enable_fd_out    = 1U;
            cfg.lsc_grr_iova     = 0x10000000U;
            cfg.lsc_gbb_iova     = 0x10001000U;
            cfg.lsc_grid_iova    = 0x10002000U;
            cfg.gamma_r_iova     = 0x10003000U;
            cfg.gamma_g_iova     = 0x10004000U;
            cfg.gamma_b_iova     = 0x10005000U;

            QcomCamCdmBuf buf;
            qcom_cam_cdm_buf_init(&buf, cdm_words, (uint32_t)(sizeof(cdm_words) / sizeof(cdm_words[0])));
            assert(qcom_cam_ife780_emit_pipeline_cdm(&buf, &route, &cfg, 0, 1, 1, (uint8_t)(0xA0U + fseq)) == 0);

            MockCdmState *st = (MockCdmState *)calloc(1U, sizeof(*st));
            assert(st != NULL);
            mock_cdm_replay(st, &buf);

            const uint32_t idx = route.primary.ife_idx;
            /* Verify safe bypass cleared unused modules on frame 0 (COMPDECOMP20 0x4160 is preserved at silicon reset 0x04) */
            if (fseq == 0U) {
                assert(mock_ife_rd(st, idx, IFE780_MOD_GTM131_BASE + IFE780_DMI_OFF_MODULE_CFG) == 0U);
                assert(mock_ife_rd(st, idx, IFE780_MOD_UVGAMMA101_BASE + IFE780_DMI_OFF_MODULE_CFG) == 0U);
                assert(mock_ife_rd(st, idx, IFE780_MOD_DEMUX10_CFG) == 0U);
                assert(mock_ife_rd(st, idx, IFE780_CORE_CFG_0) == IFE780_CORE_CFG0_NON_R2PD_MASK);
                assert((mock_ife_rd(st, idx, IFE780_MOD_DEMOSAIC361_CFG) & 0x0400U) == 0U);
            }
            /* Verify BLS12 & DemuxBLS141 exact live Xiaomi 13 silicon clamp & scale (no double BL subtraction!) */
            QcomCamIfe780BlsCompiled exp_bls;
            qcom_cam_ife780_compile_bls12(sid, 256U, &exp_bls);
            assert(mock_ife_rd(st, idx, IFE780_MOD_DEMUXBLS14_CFG) == 0x00100001U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_DEMUXBLS14_CFG + 0x28U) == exp_bls.regs[0]);
            if (sid == QCOM_CAM_REAR_MAIN) assert(exp_bls.regs[0] == 0x0F000000U);
            if (sid == QCOM_CAM_FRONT)     assert(exp_bls.regs[0] == 0x0FF80000U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_BLS121_CFG) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_BLS121_CFG + 0x08U) == exp_bls.regs[0]);
            assert(mock_ife_rd(st, idx, IFE780_MOD_BLS121_CFG + 0x0CU) == kExpect[s].exp_bls_scale);
            assert(mock_ife_rd(st, idx, IFE780_MOD_BLS121_CFG + 0x10U) == 0U);
            assert(mock_ife_rd(st, idx, IFE780_CORE_CFG_1) == IFE780_CORE_CFG1_LIVE_DEF);

            /* Verify WB211 exact G, B, R channel order */
            assert(mock_ife_rd(st, idx, IFE780_MOD_WB211_CFG) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_WB211_CFG + 0x08U) == kExpect[s].exp_g);
            assert(mock_ife_rd(st, idx, IFE780_MOD_WB211_CFG + 0x0CU) == kExpect[s].exp_b);
            assert(mock_ife_rd(st, idx, IFE780_MOD_WB211_CFG + 0x10U) == kExpect[s].exp_r);

            /* Verify CC141 Q_FACTOR (OV32C == 2 Q9; IMX800/OV13B10/S5K3K1 == 3 Q10) */
            assert(mock_ife_rd(st, idx, IFE780_MOD_CC141_CFG) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_CC141_CFG + 0x2CU) == kExpect[s].exp_d50_qf);

            /* Verify ping-pong LUT_BANK_SEL / CFG_BANK_SEL / MODULE_CFG order (0x58, 0x5C, 0x60) */
            const uint32_t exp_bank = fseq & 1U;
            assert(mock_ife_rd(st, idx, IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_LUT_BANK_SEL) == exp_bank);
            assert(mock_ife_rd(st, idx, IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_CFG_BANK_SEL) == exp_bank);
            assert((mock_ife_rd(st, idx, IFE780_MOD_LSC421_BASE + IFE780_DMI_OFF_MODULE_CFG) & 1U) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_LUT_BANK_SEL) == exp_bank);
            assert(mock_ife_rd(st, idx, IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_CFG_BANK_SEL) == exp_bank);
            assert(mock_ife_rd(st, idx, IFE780_MOD_GAMMA151_BASE + IFE780_DMI_OFF_MODULE_CFG) == 1U);

            /* Verify 6 DMI packets emitted (LSC tbls 1,2,3 @ 884B + Gamma tbls 1,2,3 @ 1024B) */
            assert(st->dmi_cnt == 6U);
            assert(st->dmis[0].dmi_off == 0x4308U && st->dmis[0].sel == 1U && st->dmis[0].bytes == 884U);
            assert(st->dmis[3].dmi_off == 0x5F08U && st->dmis[3].sel == 1U && st->dmis[3].bytes == 1024U);

            /* Verify FD chroma MNDS disabled (Y8 mono), active DISP/VID/FD MNDS always enabled (even at 1:1
             * per camera.qcom.so 0xf04e30 & 0xf05d24, with H_EN|V_EN in +0x04 and IN_SIZE=(in_w-1)<<16|(in_h-1) in +0x08),
             * and RoundClamp12 Y (+0x00=0xE01 with CROP_EN bit 9, +0x08=CROP_V, +0x0C=CROP_H, +0x28=max)
             * & Chroma C (+0x200=0x3E01, +0x208=CROP_V, +0x20C=CROP_H) configured! */
            const uint32_t exp_mnds_in = (((cfg.in_w - 1U) & 0x3FFFU) << 16) | ((cfg.in_h - 1U) & 0x3FFFU);
            assert((mock_ife_rd(st, idx, IFE780_PATH_DISP_MNDS_Y) & 1U) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_DISP_MNDS_Y + 0x04U) == ((1U << 9) | (1U << 10)));
            assert(mock_ife_rd(st, idx, IFE780_PATH_DISP_MNDS_Y + 0x08U) == exp_mnds_in);
            assert((mock_ife_rd(st, idx, IFE780_PATH_VID_MNDS_Y) & 1U) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_MNDS_Y + 0x04U) == ((1U << 9) | (1U << 10)));
            assert((mock_ife_rd(st, idx, IFE780_PATH_VID_MNDS_C) & 1U) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_MNDS_C + 0x08U) == exp_mnds_in);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_RNDCLAMP) == 0x00000E01U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_CROP) == (cfg.vid_out_h - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_CROP + 0x04U) == (cfg.vid_out_w - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_CROP + 0x200U) == ((cfg.vid_out_h / 2U) - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_CROP + 0x204U) == ((cfg.vid_out_w / 2U) - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_RNDCLAMP + 0x28U) == 0x3FFU);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_RNDCLAMP + 0x200U) == 0x00003E01U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_VID_RNDCLAMP + 0x228U) == 0x3FFU);
            assert((mock_ife_rd(st, idx, IFE780_PATH_FD_MNDS_Y) & 1U) == 1U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_FD_MNDS_Y + 0x08U) == exp_mnds_in);
            assert(mock_ife_rd(st, idx, IFE780_PATH_FD_CROP) == (IFE780_FD_DEFAULT_H - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_FD_CROP + 0x04U) == (IFE780_FD_DEFAULT_W - 1U));
            assert(mock_ife_rd(st, idx, IFE780_PATH_FD_MNDS_C) == 0U);
            assert(mock_ife_rd(st, idx, IFE780_PATH_FD_RNDCLAMP + 0x200U) == 0U);

            /* Verify atomic CSID_RUP_AUP_CMD = 0x00010001 & GEN_IRQ cookie */
            assert(st->csid_written[idx][CSID780_RUP_AUP_CMD >> 2] == 1U);
            assert(st->csid_reg[idx][CSID780_RUP_AUP_CMD >> 2] == CSID780_RUP_AUP_IPP);
            assert(st->irq_cnt == 1U && st->last_irq_cookie == (uint8_t)(0xA0U + fseq));
            free(st);
        }
    }

    /* Verify Dual-IFE (50MP IMX800) Left + Right stripe RT-CDM 2.1 emission & replay */
    {
        const QcomCamSensorDesc *sd50 = qcom_cam_sensor_desc(QCOM_CAM_REAR_MAIN);
        const QcomCamSensorModeDesc *md50 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_FULL_RES);
        assert(sd50 && md50);
        QcomCamIfe780Router r_dual;
        QcomCamIfe780Route rt_dual;
        qcom_cam_ife780_router_init(&r_dual);
        assert(qcom_cam_ife780_router_alloc(&r_dual, QCOM_CAM_REAR_MAIN, md50, 1, &rt_dual) == 0);
        assert(rt_dual.is_dual_ife == 1U);

        QcomCamIfe780StripePlan sp;
        assert(qcom_cam_ife780_compute_stripes(8192U, 6144U, 3840U, 2160U, 0, 1, &sp) == 0);
        assert(sp.is_dual == 1U);

        QcomCamIfe780PipeCfg cfg_l, cfg_r;
        memset(&cfg_l, 0, sizeof(cfg_l));
        cfg_l.sensor_id       = QCOM_CAM_REAR_MAIN;
        cfg_l.bayer_fmt       = sd50->bayer_fmt;
        cfg_l.color_space     = IFE780_CS_BT709_VIDEO;
        cfg_l.in_w            = 8192U;
        cfg_l.in_h            = 6144U;
        cfg_l.analog_gain_q8  = 256U;
        cfg_l.cct_k           = 5000U;
        cfg_l.enable_lsc      = 1U;
        cfg_l.enable_gamma    = 1U;
        cfg_l.enable_disp_out = 1U;
        cfg_l.disp_out_w      = 3840U;
        cfg_l.disp_out_h      = 2160U;
        cfg_l.enable_fd_out   = 1U;
        cfg_l.fd_out_w        = 640U;
        cfg_l.fd_out_h        = 480U;
        cfg_l.dual_ife_stripe = 1U;
        cfg_l.stripe_geom     = &sp.left;

        cfg_r                 = cfg_l;
        cfg_r.dual_ife_stripe = 2U;
        cfg_r.stripe_geom     = &sp.right;

        QcomCamCdmBuf buf_dual;
        qcom_cam_cdm_buf_init(&buf_dual, cdm_words, (uint32_t)(sizeof(cdm_words) / sizeof(cdm_words[0])));
        assert(qcom_cam_ife780_emit_pipeline_cdm(&buf_dual, &rt_dual, &cfg_l, 0, 1, 0, 0U) == 0);
        assert(qcom_cam_ife780_emit_pipeline_cdm(&buf_dual, &rt_dual, &cfg_r, 1, 1, 1, 0x55U) == 0);

        MockCdmState *st_dual = (MockCdmState *)calloc(1U, sizeof(*st_dual));
        assert(st_dual != NULL);
        mock_cdm_replay(st_dual, &buf_dual);
        /* Left stripe (IFE0) sets WAIT_TRIGGER=1; both cores set NON_R2PD_MASK (0x1E000), live bit0=0, DSP_EN=0 */
        assert(mock_ife_rd(st_dual, 0U, IFE780_WAIT_TRIGGER) == 1U);
        assert((mock_ife_rd(st_dual, 0U, IFE780_CORE_CFG_0) & (IFE780_CORE_CFG0_OFFLINE_EN | IFE780_CORE_CFG0_NON_R2PD_MASK)) == IFE780_CORE_CFG0_NON_R2PD_MASK);
        assert((mock_ife_rd(st_dual, 1U, IFE780_CORE_CFG_0) & (IFE780_CORE_CFG0_OFFLINE_EN | IFE780_CORE_CFG0_NON_R2PD_MASK)) == IFE780_CORE_CFG0_NON_R2PD_MASK);
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_DISP_MNDS_Y + 0x10U) == sp.right.mnds_y_phase_init);
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_DISP_MNDS_Y + 0x1CU) == (6144U - 1U));
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_DISP_MNDS_Y + 0x20U) ==
               (((uint32_t)sp.right.mnds_y_pixel_offset << 16) | (uint32_t)sp.right.mnds_pre_last_x));
        assert((sp.right.mnds_y_pixel_offset & 1U) == 0U && (sp.right.mnds_pre_last_x & 1U) == 1U);
        assert((sp.left.mnds_out_w & 3U) == 0U && (sp.right.mnds_out_w & 3U) == 0U);
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_DISP_CROP + 0x04U) ==
               (((uint32_t)sp.right.out_crop_first_y << 16) | (uint32_t)sp.right.out_crop_last_y));
        /* Dual-IFE FD_MNDS_Y MUST use exact solved pre-crop (even start, odd last, Y==2*C) */
        QcomCamIfe780StripePlan fd_sp;
        assert(qcom_cam_ife780_compute_stripes(8192U, 6144U, 640U, 480U, 0, 1, &fd_sp) == 0);
        assert((mock_ife_rd(st_dual, 0U, IFE780_PATH_FD_MNDS_Y + 0x08U) >> 16) == (uint32_t)fd_sp.left.mnds_pre_last_x);
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_FD_MNDS_Y + 0x10U) == fd_sp.right.mnds_y_phase_init);
        assert(mock_ife_rd(st_dual, 1U, IFE780_PATH_FD_CROP + 0x04U) ==
               (((uint32_t)fd_sp.right.out_crop_first_y << 16) | (uint32_t)fd_sp.right.out_crop_last_y));
        assert(mock_ife_rd(st_dual, 0U, IFE780_MOD_LSC421_BASE + 0x68U) == 0xBFU);
        assert(mock_ife_rd(st_dual, 1U, IFE780_MOD_LSC421_BASE + 0x68U) == 0xBFU);
        assert((mock_ife_rd(st_dual, 1U, IFE780_MOD_LSC421_BASE + 0x60U) & (1U << 2)) == 0U);
        assert(((mock_ife_rd(st_dual, 1U, IFE780_MOD_LSC421_BASE + 0x60U) >> 16) & 0xFU) == sp.right.lsc_grid_idx);
        assert(st_dual->csid_reg[0][CSID780_RUP_AUP_CMD >> 2] == CSID780_RUP_AUP_IPP);
        assert(st_dual->csid_reg[1][CSID780_RUP_AUP_CMD >> 2] == CSID780_RUP_AUP_IPP);
        assert(st_dual->irq_cnt == 1U && st_dual->last_irq_cookie == 0x55U);
        free(st_dual);
    }

    /* Verify all 6 IFECST12 presets ('420f' & '420v' for BT.601 / BT.709 / Display P3):
     * Exact Titan 780 G,B,R channel order & post_off at regs[2/8/14] (+0x08)! */
    for (uint32_t cs = 0U; cs < IFE780_CS_COUNT; cs++) {
        uint32_t regs[18];
        assert(qcom_cam_ife780_cst12_regs((QcomCamIfe780ColorSpace)cs, regs) == 0);
        const int is_video = (cs == IFE780_CS_BT601_VIDEO ||
                              cs == IFE780_CS_BT709_VIDEO ||
                              cs == IFE780_CS_DISPLAY_P3_VIDEO) ? 1 : 0;
        const uint32_t y_post  = (regs[2]  >> 19) & 0x1FFFU;
        const uint32_t cb_post = (regs[8]  >> 19) & 0x1FFFU;
        const uint32_t cr_post = (regs[14] >> 19) & 0x1FFFU;
        const uint32_t y_cmin  = (regs[4]  >> 20) & 0xFFFU;
        const uint32_t y_cmax  = (regs[5]  >> 20) & 0xFFFU;
        assert(cb_post == 2048U && cr_post == 2048U);
        if (cs == IFE780_CS_BT601_FULL) {
            assert(regs[0] == 0x00750259U && regs[1] == 0x00000132U && regs[2] == 0x00000000U);
            assert(regs[6] == 0x01FE1EAEU && regs[7] == 0x00001F54U && regs[8] == 0x40000000U);
            assert(regs[12] == 0x1FAD1E55U && regs[13] == 0x000001FEU && regs[14] == 0x40000000U);
        }
        if (is_video) {
            assert(y_post == 256U && y_cmin == 256U && y_cmax == 3760U);
        } else {
            assert(y_post == 0U && y_cmin == 0U && y_cmax == 4095U);
        }
    }

    printf("  [PASS] test_all_4_sensors_cdm_pipeline (OV32C BLS=2 & Q9, G/B/R WB/CCM, DMI ping-pong, 6 CST12 presets, CSID RUP)\n");
}

/* =========================================================================
 * Test 4: BUS_WR WM0..26, UBWC 4.0 (0x1036), WM1 Quirk Guard, FD & IRQ Demux
 * ========================================================================= */
static void test_bus_wr_ubwc_iosurface_and_irq(void)
{
    /* Verify verified camera.ko WM[1] addr_cfg aliasing to 0x0E70 vs independent DISPLAY_FULL 0x1270/0x1370 */
    assert(qcom_cam_ife780_wm_addr_cfg_off((uint8_t)IFE780_WM_VIDEO_FULL_Y)   == 0x0E70U);
    assert(qcom_cam_ife780_wm_addr_cfg_off((uint8_t)IFE780_WM_VIDEO_FULL_C)   == 0x0E70U);
    assert(qcom_cam_ife780_wm_addr_cfg_off((uint8_t)IFE780_WM_DISPLAY_FULL_Y) == 0x1270U);
    assert(qcom_cam_ife780_wm_addr_cfg_off((uint8_t)IFE780_WM_DISPLAY_FULL_C) == 0x1370U);

    uint32_t words[512];
    QcomCamCdmBuf buf;
    qcom_cam_cdm_buf_init(&buf, words, 512U);
    assert(qcom_cam_cdm_emit_change_base(&buf, QCOM_CAM_RT_CDM_BASE_IFE0) == 0);

    /* Reject linear WM[1] when low byte mismatches paired WM[0] low byte */
    QcomCamIfe780WmCfg bad_wm1;
    memset(&bad_wm1, 0, sizeof(bad_wm1));
    bad_wm1.wm_id             = (uint8_t)IFE780_WM_VIDEO_FULL_C;
    bad_wm1.is_chroma_plane   = 1U;
    bad_wm1.fmt               = IFE780_FMT_LINEAR_NV12;
    bad_wm1.image_iova        = 0x80200080ULL;
    bad_wm1.paired_y_low_byte = 0x40U;
    bad_wm1.width             = 1920U;
    bad_wm1.height            = 540U;
    bad_wm1.stride            = 1920U;
    assert(qcom_cam_ife780_emit_wm_config(&buf, &bad_wm1) == -3);

    /* Path B: Direct zero-copy Linear NV12 IOSurface on DISPLAY_FULL WM[4..5] with distinct low bytes */
    assert(qcom_cam_ife780_emit_display_full_iosurface(&buf,
                                                       0x80100040ULL, 1920U,
                                                       0x80400080ULL, 1920U,
                                                       1920U, 1080U, NULL) == 0);

    /* P0-4 regression: linear NV12 BUS_WR requires 16 B stride alignment (not 64 B), rejects 8 B */
    assert(qcom_cam_ife780_emit_display_full_iosurface(&buf,
                                                       0x80100040ULL, 1936U,
                                                       0x80400080ULL, 1936U,
                                                       1920U, 1080U, NULL) == 0);
    assert(qcom_cam_ife780_emit_display_full_iosurface(&buf,
                                                       0x80100040ULL, 1928U,
                                                       0x80400080ULL, 1928U,
                                                       1920U, 1080U, NULL) == -2);

    /* Path A: UBWC 4.0 TP10 on VIDEO_FULL WM[0..1] with fuxi HBB=16 (0x1036), 4096B aligned */
    QcomCamIfe780UbwcLayout tp10;
    assert(qcom_cam_ife780_emit_video_full_ubwc_tp10(&buf, 0x90000000ULL, 3840U, 2160U, NULL, &tp10) == 0);
    assert((tp10.y_meta_size & 0xFFFU) == 0U && (tp10.y_data_size & 0xFFFU) == 0U);
    assert((tp10.uv_meta_size & 0xFFFU) == 0U && (tp10.uv_data_size & 0xFFFU) == 0U);
    assert((tp10.y_data_stride & 0xFFU) == 0U && tp10.y_data_stride == 5120U); /* 3840 * 4/3 = 5120 */

    /* Hardware FD Y8 640x480 @ 15 Hz from 60fps source (framedrop_period = 3) */
    assert(qcom_cam_ife780_emit_fd_y8(&buf, 0x98000000ULL, 640U, 480U, 60U) == 0);

    /* Composite groups 0..4 */
    const uint32_t grps[IFE780_COMP_GROUP_COUNT] = {
        (1U << IFE780_WM_VIDEO_FULL_Y) | (1U << IFE780_WM_VIDEO_FULL_C),
        (1U << IFE780_WM_DISPLAY_FULL_Y) | (1U << IFE780_WM_DISPLAY_FULL_C),
        (1U << IFE780_WM_FD_Y),
        (1U << IFE780_WM_STATS_AEC_BE) | (1U << IFE780_WM_STATS_AWB_BG) |
        (1U << IFE780_WM_STATS_CAF) | (1U << IFE780_WM_STATS_RS) | (1U << IFE780_WM_LTM_STATS),
        0U
    };
    assert(qcom_cam_ife780_emit_comp_groups(&buf, grps, 0x0003003FU, 0U) == 0);

    MockCdmState *st = (MockCdmState *)calloc(1U, sizeof(*st));
    assert(st != NULL);
    mock_cdm_replay(st, &buf);

    /* Verify DISPLAY_FULL WM[4..5] independent addr_cfg 0x1270 & 0x1370 */
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(4U) + IFE780_WM_ADDR_CFG) == 0x40U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(5U) + IFE780_WM_ADDR_CFG) == 0x80U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(4U) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_LINEAR_PLAIN8);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(4U) + IFE780_WM_UBWC_MODE_CFG) == IFE780_UBWC_MODE_LINEAR);

    /* Verify VIDEO_FULL WM[0..1] UBWC 4.0 TP10 + BUS_UBWC_STATIC_CFG (0x0C58) = 0x1036 (HBB=16) */
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_UBWC_TP10);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_UBWC_TP10);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_META_CFG) == 2048U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_UBWC_META_CFG) == 2048U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_MODE_CFG) == IFE780_UBWC_MODE_TP10_Y);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_UBWC_MODE_CFG) == IFE780_UBWC_MODE_TP10_UV);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_CTRL_2) == 0x12U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_UBWC_CTRL_2) == 0x12U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_FRAME_INCR) == ((tp10.y_data_size + tp10.y_meta_size) >> 8));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_FRAME_INCR) == ((tp10.uv_data_size + tp10.uv_meta_size) >> 8));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_ADDR_CFG) == 0U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_DEBUG_STATUS_CFG) == 0x0B00U);

    /* Verify Xiaomi 13 IMX800 4096x3072 TP10 UBWC_CTRL_2 = 0x12 (tile-aligned h_init=0, matching all 14 golden modes)
     * and SetupUBWCPlanes meta_stride = 2048, meta_scanlines = 48 / 24 */
    qcom_cam_cdm_buf_init(&buf, words, 512U);
    assert(qcom_cam_cdm_emit_change_base(&buf, QCOM_CAM_RT_CDM_BASE_IFE0) == 0);
    QcomCamIfe780UbwcLayout tp10_4k;
    assert(qcom_cam_ife780_emit_video_full_ubwc_tp10(&buf, 0x90000000ULL, 4096U, 3072U, NULL, &tp10_4k) == 0);
    assert(tp10_4k.y_meta_stride == 2048U && tp10_4k.y_meta_scanlines == 48U && tp10_4k.y_meta_size == 98304U);
    assert(tp10_4k.uv_meta_stride == 2048U && tp10_4k.uv_meta_scanlines == 24U && tp10_4k.uv_meta_size == 49152U);
    assert(tp10_4k.y_data_stride == 5632U && tp10_4k.uv_data_stride == 5632U);
    mock_cdm_replay(st, &buf);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_META_CFG) == 2048U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(0U) + IFE780_WM_UBWC_CTRL_2) == 0x12U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(1U) + IFE780_WM_UBWC_CTRL_2) == 0x12U);

    /* Verify FD WM[8] 640x480 Y8 15Hz (period=3 @ 60fps) & WM[9] disabled */
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(8U) + IFE780_WM_FRAMEDROP_PER) == 3U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(8U) + IFE780_WM_FRAMEDROP_PAT) == 1U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(9U) + IFE780_WM_CFG) == 0U);

    /* Verify BUS_UBWC_STATIC_CFG (0x0C58 = 0x1036), BUS_IRQ_MASK_0, TOP_IRQ_MASK_0/1,
     * and that WM +0x68 (system_cache_cfg / LLCC SCID) is NEVER written! */
    assert(st->ife_written[0U][(IFE780_WM_BASE(0U) + IFE780_WM_SYSTEM_CACHE_CFG) >> 2] == 0U);
    assert(st->ife_written[0U][(IFE780_WM_BASE(4U) + IFE780_WM_SYSTEM_CACHE_CFG) >> 2] == 0U);
    assert(mock_ife_rd(st, 0U, IFE780_BUS_UBWC_STATIC_CFG) == IFE780_UBWC_STATIC_CFG_HBB16);
    assert(mock_ife_rd(st, 0U, IFE780_BUS_IRQ_MASK_0) == 0x0003003FU);
    assert(mock_ife_rd(st, 0U, IFE780_TOP_IRQ_MASK_0) == (IFE780_TOP_IRQ0_BUS_WR | IFE780_TOP_IRQ0_ERR_MASK));
    assert(mock_ife_rd(st, 0U, IFE780_TOP_IRQ_MASK_1) == 0U);
    free(st);

    /* Verify VFE780 top init/reset (camera.ko cam_vfe_top_ver4_reset is a no-op; checks HW_VERSION) */
    FakeIfeMmio mmio;
    memset(&mmio, 0, sizeof(mmio));
    mmio.hw_version = 0x30010000U;
    QcomCamOps ops;
    memset(&ops, 0, sizeof(ops));
    ops.ctx    = &mmio;
    ops.rd32   = fake_ife_rd32;
    ops.wr32   = fake_ife_wr32;
    ops.udelay = fake_udelay;

    assert(qcom_cam_ife780_reset(&ops, QCOM_CAM_REG_VFE0) == 0);
    assert(mmio.global_reset_cmd == 0U);
    assert(mmio.top_irq_mask0 == 0U);
    mmio.hw_version = 0U;
    assert(qcom_cam_ife780_reset(&ops, QCOM_CAM_REG_VFE0) == -2);
    mmio.hw_version = 0x30010000U;

    mmio.bus_irq_status0 = IFE780_BUS_IRQ0_RUP_DONE |
                           IFE780_BUS_IRQ0_COMP_GRP(IFE780_COMP_GRP_DISPLAY_FULL) |
                           IFE780_BUS_IRQ0_COMP_GRP(IFE780_COMP_GRP_STATS_3A);
    mmio.bus_irq_status1 = (1U << IFE780_WM_DISPLAY_FULL_Y) | (1U << IFE780_WM_DISPLAY_FULL_C);

    QcomCamIfe780BusIrqEvent ev;
    assert(qcom_cam_ife780_handle_bus_irq(&ops, QCOM_CAM_REG_VFE0, &ev) == 1);
    assert(ev.handled == 1 && ev.rup_done == 1 && ev.overflow == 0 && ev.violation == 0);
    assert(ev.comp_group_mask == ((1U << IFE780_COMP_GRP_DISPLAY_FULL) | (1U << IFE780_COMP_GRP_STATS_3A)));
    assert(ev.wm_done_mask == ((1U << 4U) | (1U << 5U)));
    assert(mmio.bus_irq_status0 == 0U && mmio.bus_irq_status1 == 0U);

    printf("  [PASS] test_bus_wr_ubwc_iosurface_and_irq (DISPLAY_FULL WM4..5, UBWC TP10 0x1036, WM1 guard, FD 15Hz, ISR demux)\n");
}

/* =========================================================================
 * Test 5: Hardware 3A / CAF10 / Hist / LTM Stats CDM + Zero-Copy Parsers
 * ========================================================================= */
static void test_hw_stats_emit_and_parse(void)
{
    /* Binary DMA struct ABI size checks */
    assert(sizeof(QcomCamIfe780Rs16Word)       == 4U);
    assert(sizeof(QcomCamIfe780BgRegularCell)  == 24U);
    assert(sizeof(QcomCamIfe780BgExtendedCell) == 80U);
    assert(sizeof(QcomCamIfe780CafRoiCell)     == 32U);
    assert(sizeof(QcomCamIfe780IHistOutput)    == 2048U);
    assert(sizeof(QcomCamIfe780BHistOutput)    == 4096U);
    assert(sizeof(QcomCamIfe780LtmDcStats)     == 780U);

    /* Emit CDM commands for all stats engines */
    uint32_t words[1024];
    QcomCamCdmBuf buf;
    qcom_cam_cdm_buf_init(&buf, words, 1024U);
    assert(qcom_cam_cdm_emit_change_base(&buf, QCOM_CAM_RT_CDM_BASE_IFE0) == 0);

    QcomCamIfe780BgCfg be_cfg;
    memset(&be_cfg, 0, sizeof(be_cfg));
    be_cfg.mod_base     = IFE780_STATS_AEC_BE_CFG;
    be_cfg.wm_id        = (uint8_t)IFE780_WM_STATS_AEC_BE;
    be_cfg.extended = 1U;
    be_cfg.h_num        = 64U;
    be_cfg.v_num        = 48U;
    be_cfg.rgn_width    = 64U;
    be_cfg.rgn_height   = 48U;
    be_cfg.dma_iova     = 0xA0000000ULL;
    assert(qcom_cam_ife780_emit_bg_stats(&buf, &be_cfg) == 0);

    QcomCamIfe780BgCfg awb_cfg = be_cfg;
    awb_cfg.mod_base     = IFE780_STATS_AWB_BG_CFG;
    awb_cfg.wm_id        = (uint8_t)IFE780_WM_STATS_AWB_BG;
    awb_cfg.extended = 1U;
    awb_cfg.dma_iova     = 0xA0020000ULL;
    assert(qcom_cam_ife780_emit_bg_stats(&buf, &awb_cfg) == 0);

    QcomCamIfe780Rs16Cfg rs_cfg;
    memset(&rs_cfg, 0, sizeof(rs_cfg));
    rs_cfg.h_num      = 8U;
    rs_cfg.v_num      = 308U;
    rs_cfg.rgn_width  = 548U;
    rs_cfg.rgn_height = 8U;
    rs_cfg.shift_bits = 10U;
    rs_cfg.frame_skip = 3U;
    rs_cfg.dma_iova   = 0xA0040000ULL;
    assert(qcom_cam_ife780_emit_rs16_stats(&buf, &rs_cfg) == 0);

    QcomCamIfe780Caf10Cfg caf_cfg;
    memset(&caf_cfg, 0, sizeof(caf_cfg));
    caf_cfg.h_num      = 15U;
    caf_cfg.v_num      = 11U;
    caf_cfg.rgn_width  = 256U;
    caf_cfg.rgn_height = 192U;
    caf_cfg.lut_bank   = 1U;
    caf_cfg.dma_iova   = 0xA0050000ULL;
    assert(qcom_cam_ife780_emit_caf10_stats(&buf, &caf_cfg) == 0);

    assert(qcom_cam_ife780_emit_bhist_stats(&buf, 0, 4096U, 3072U, 0U, 0xA0060000ULL) == 0);
    assert(qcom_cam_ife780_emit_ihist_stats(&buf, 4096U, 3072U, 1U, 0xA0070000ULL) == 0);
    assert(qcom_cam_ife780_emit_ltm_stats(&buf, 4096U, 3072U, 1U, 0xA0080000ULL) == 0);

    MockCdmState *st = (MockCdmState *)calloc(1U, sizeof(*st));
    assert(st != NULL);
    mock_cdm_replay(st, &buf);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_AEC_BE_CFG) == 0xFFFF0201U);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_AEC_BE_CFG + 0x04U) == 0x0F000000U);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_AWB_BG_CFG) == 0xFFFF0201U);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_AWB_BG_CFG + 0x04U) == 0x0F000000U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AWB_BG) + IFE780_WM_IMAGE_CFG_2) == (64U * 48U * 80U));
    assert(mock_ife_rd(st, 0U, IFE780_STATS_IHIST_BASE + 0x60U) == 0x00001001U);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_IHIST_BASE + 0x68U) == 0U);
    assert(mock_ife_rd(st, 0U, IFE780_STATS_IHIST_BASE + 0x6CU) == ((1381U << 16) | 1842U));
    assert(mock_ife_rd(st, 0U, IFE780_STATS_RS16_CFG + 0x0CU) == ((307U << 16) | 7U));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_RS) + IFE780_WM_FRAMEDROP_PER) == 2U);
    /* Verified verbatim from live SM8550 silicon & Xiaomi 13 golden kmsg (cam_vfe_bus_ver3_update_wm):
     *   - 1D BG/BE/CAF/BHIST stats WM11..16: IMAGE_CFG_0 = 0, IMAGE_CFG_2 = frame_bytes, WM_CFG = 0x10001, PACKER = PLAIN_64 (0x0A)
     *   - 1D RS16 stats WM18: IMAGE_CFG_0 = 0, IMAGE_CFG_2 = frame_bytes, WM_CFG = 0x10001, PACKER = PLAIN_32 (0x09)
     *   - 1D IHIST stats WM19: IMAGE_CFG_0 = 0, IMAGE_CFG_2 = 4096, WM_CFG = 0x10001, PACKER = PLAIN_16 (0x08)
     *   - 2D LTM_STATS WM26 (cam_vfe_bus_ver3.c:1271-1276): 15x13, stride = 64, WM_CFG = 0x1, PACKER = PLAIN_32 (0x09) */
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AEC_BE) + IFE780_WM_IMAGE_CFG_0) == 0U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AEC_BE) + IFE780_WM_IMAGE_CFG_2) == (64U * 48U * 80U));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AEC_BE) + IFE780_WM_CFG) == (IFE780_WM_CFG_EN | IFE780_WM_CFG_MODE_1D));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AEC_BE) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_64);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_AWB_BG) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_64);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_CAF) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_64);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_RS) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_32);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_IHIST) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_16);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_STATS_IHIST) + IFE780_WM_IMAGE_CFG_2) == IFE780_IHIST_BYTES);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_LTM_STATS) + IFE780_WM_IMAGE_CFG_0) == ((IFE780_LTM_DC_H << 16) | IFE780_LTM_DC_W));
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_LTM_STATS) + IFE780_WM_IMAGE_CFG_2) == 64U);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_LTM_STATS) + IFE780_WM_CFG) == IFE780_WM_CFG_EN);
    assert(mock_ife_rd(st, 0U, IFE780_WM_BASE(IFE780_WM_LTM_STATS) + IFE780_WM_PACKER_CFG) == IFE780_PACKER_PLAIN_32);
    free(st);

    /* Parse synthetic AEC_BE (80-byte cells, dark scene -> AE boosts exposure via qcom_cam_ae_step_from_hw_be!) */
    QcomCamIfe780BgExtendedCell *ext_cells = (QcomCamIfe780BgExtendedCell *)calloc(64U * 48U, sizeof(*ext_cells));
    assert(ext_cells != NULL);
    for (uint32_t i = 0U; i < 64U * 48U; i++) {
        const uint64_t cnt = 100ULL;
        ext_cells[i].unsat[0] = (cnt << 48) | (15360ULL * cnt); /* R = 15360 (18 bits, 60 in 10) */
        ext_cells[i].unsat[1] = (cnt << 48) | (15360ULL * cnt); /* Gr = 15360 */
        ext_cells[i].unsat[2] = (cnt << 48) | (15360ULL * cnt); /* Gb = 15360 */
        ext_cells[i].unsat[3] = (cnt << 48) | (15360ULL * cnt); /* B = 15360 */
        ext_cells[i].unsat[4] = (cnt << 48) | (15360ULL * cnt); /* Y */
    }
    QcomCamIfe780AecBeParsed be_parsed;
    assert(qcom_cam_ife780_parse_aec_be(ext_cells, 64U, 48U, 1, IFE780_BG_SHIFT_10BIT, &be_parsed) == 0);
    assert(be_parsed.valid == 1U && be_parsed.valid_cells == 3072U);
    assert(be_parsed.sat_ratio_q10 == 0U); /* The Y count never triggers saturation */
    assert(be_parsed.avg_luma10 >= 58U && be_parsed.avg_luma10 <= 62U);
    assert(be_parsed.ae_grid_luma8[120] == 15U); /* 60 >> 2 == 15 */

    QcomCamAeState ae;
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_4K_30, QCOM_CAM_ANTIBAND_50HZ);
    const uint64_t init_exp = (uint64_t)ae.cur_lines * (uint64_t)ae.cur_gain_q8;
    QcomCamAeDecision dec;
    assert(qcom_cam_ae_step_from_hw_be(&ae, be_parsed.ae_grid_luma8, be_parsed.p05_luma8,
                                      be_parsed.p98_luma8, be_parsed.sat_ratio_q10, 0U, &dec) == 1);
    assert((uint64_t)dec.shutter_lines * (uint64_t)dec.analog_gain_q8 > init_exp);
    free(ext_cells);

    /* Parse synthetic AWB_BG (24B regular, golden D50 IMX800 R/G=500/1024, B/G=600/1024 -> ~5000K!) */
    QcomCamIfe780BgRegularCell *reg_cells = (QcomCamIfe780BgRegularCell *)calloc(64U * 48U, sizeof(*reg_cells));
    assert(reg_cells != NULL);
    for (uint32_t i = 0U; i < 64U * 48U; i++) {
        reg_cells[i].r_sum  = (250U << 8) * 64U;
        reg_cells[i].gr_sum = (512U << 8) * 64U;
        reg_cells[i].gb_sum = (512U << 8) * 64U;
        reg_cells[i].b_sum  = (300U << 8) * 64U;
        reg_cells[i].r_cnt  = 64U;
        reg_cells[i].gr_cnt = 64U;
        reg_cells[i].gb_cnt = 64U;
        reg_cells[i].b_cnt  = 64U;
    }
    QcomCamIspConfig isp_cfg;
    qcom_cam_isp_default_config(&isp_cfg, QCOM_CAM_REAR_MAIN);
    QcomCamCompactStats cstats;
    QcomCamAwbState awb;
    qcom_cam_awb_init(&awb, QCOM_CAM_REAR_MAIN);
    isp_cfg.awb_state = &awb;
    assert(qcom_cam_ife780_parse_awb_bg(reg_cells, 64U, 48U, 0, IFE780_BG_SHIFT_10BIT, &isp_cfg, &cstats) == 0);
    assert(cstats.valid == 1U && cstats.bg_valid_zones == 3072U);
    qcom_cam_isp_awb_step(&awb, &isp_cfg, &cstats);
    assert(awb.cct_k >= 4700U && awb.cct_k <= 5700U); /* triglGAV1 makes D50 slightly warmer */
    free(reg_cells);

    /* Parse CAF10 ROI sharpness & drive AF FSM via qcom_cam_af_step_from_hw_caf() */
    QcomCamIfe780CafRoiCell caf_cells[9U * 7U];
    memset(caf_cells, 0, sizeof(caf_cells));
    /* High sharpness in center cell (4, 3), low elsewhere */
    for (uint32_t i = 0U; i < 63U; i++) {
        caf_cells[i].h1_meta_sum = (1000ULL << 39) | 500ULL;
        caf_cells[i].h1_sum_sq   = 20000ULL;
        caf_cells[i].v_meta_sum  = (1000ULL << 39) | 500ULL;
        caf_cells[i].v_sum_sq    = 20000ULL;
    }
    caf_cells[3U * 9U + 4U].h1_sum_sq = 4000000ULL;
    caf_cells[3U * 9U + 4U].v_sum_sq  = 4000000ULL;

    QcomCamAfRoi center_roi;
    qcom_cam_af_default_roi(&center_roi);
    const uint64_t center_score = qcom_cam_ife780_parse_caf10(caf_cells, 9U, 7U, &center_roi);
    const uint64_t full_score   = qcom_cam_ife780_parse_caf10(caf_cells, 9U, 7U, NULL);
    assert(center_score > full_score * 3U);

    QcomCamAfState af;
    qcom_cam_af_init(&af, QCOM_CAM_REAR_MAIN, NULL);
    qcom_cam_af_trigger(&af);
    uint16_t next_dac = af.cur_dac;
    for (uint32_t step = 0U; step < 64U && af.phase != QCOM_CAM_AF_LOCKED; step++) {
        const int32_t dist = (int32_t)af.cur_dac - 500;
        const uint64_t sc = 1000000ULL / (uint64_t)(10 + dist * dist);
        (void)qcom_cam_af_step_from_hw_caf(&af, sc, NULL, 512U, &next_dac);
    }
    assert(af.phase == QCOM_CAM_AF_LOCKED);
    assert(af.best_dac >= 485U && af.best_dac <= 515U);

    /* Dual-IFE saturating IHIST merge & LTM DC mean */
    QcomCamIfe780IHistOutput hl, hr, hm;
    memset(&hl, 0, sizeof(hl));
    memset(&hr, 0, sizeof(hr));
    hl.ch[0][10] = 40000U; hr.ch[0][10] = 40000U;
    hl.ch[1][20] = 1234U;  hr.ch[1][20] = 5678U;
    qcom_cam_ife780_merge_ihist(&hl, &hr, &hm);
    assert(hm.ch[0][10] == 65535U); /* Saturates cleanly at UINT16_MAX */
    assert(hm.ch[1][20] == 6912U);

    QcomCamIfe780LtmDcStats ltm;
    for (uint32_t r = 0U; r < IFE780_LTM_DC_H; r++) {
        for (uint32_t c = 0U; c < IFE780_LTM_DC_W; c++) {
            ltm.dc_grid[r][c] = 1200U;
        }
    }
    assert(qcom_cam_ife780_parse_ltm_dc_mean(&ltm) == 1200U);

    printf("  [PASS] test_hw_stats_emit_and_parse (AEC_BE->AE, AWB_BG->AWB, CAF10->AF, IHIST merge, LTM DC)\n");
}

/* =========================================================================
 * Test 6: Hardware RS16 AFD (50 Hz / 60 Hz / Static Aliasing / Flat / Spectral)
 *         + FLL-Invariant band_step across Dynamic FPS
 * ========================================================================= */
static void gen_rs16_flicker_frame(QcomCamIfe780Rs16Word *out, uint32_t h_num, uint32_t v_num,
                                   uint32_t rgn_w, uint32_t rgn_h,
                                   uint32_t flicker_hz, uint64_t pixel_clk_hz, uint32_t llp,
                                   uint64_t sof_ns, int add_static_edge)
{
    const int16_t *sin_lut = qcom_cam_ife780_afd_sin_q10_lut();
    /* Period in ns: 10,000,000 ns (100 Hz for 50 Hz mains) or 8,333,333 ns (120 Hz for 60 Hz mains) */
    const uint64_t t_flicker_ns = (flicker_hz == 50U) ? 10000000ULL
                                                      : ((flicker_hz == 60U) ? 8333333ULL : 0ULL);
    const uint64_t t_bin_ns = ((uint64_t)llp * (uint64_t)rgn_h * 1000000000ULL) / pixel_clk_hz;
    const uint16_t px_cnt   = (uint16_t)((rgn_w * rgn_h <= 65535U) ? (rgn_w * rgn_h) : 4096U);

    for (uint32_t v = 0U; v < v_num; v++) {
        /* Static scene brightness (optionally includes strong static step edge) */
        int32_t base_luma = 128;
        if (add_static_edge) {
            base_luma = (v < v_num / 2U) ? 80 : 180;
        }
        int32_t mod = 0;
        if (t_flicker_ns > 0ULL) {
            const uint64_t t_row_ns = sof_ns + (uint64_t)v * t_bin_ns;
            const uint32_t phi = (uint32_t)(((t_row_ns % t_flicker_ns) * 720ULL) / t_flicker_ns) % 720U;
            /* 20% sinusoidal AC flicker modulation */
            mod = (base_luma * (int32_t)sin_lut[phi]) / (5 * 1024);
        }
        int32_t luma = base_luma + mod;
        if (luma < 8)   luma = 8;
        if (luma > 240) luma = 240;

        /* Encode normalized luma into RS16 (row_sum / pixel_count in Q8 -> row_sum = luma * px_cnt / 256) */
        const uint16_t rsum = (uint16_t)(((uint32_t)luma * (uint32_t)px_cnt) >> 8);
        for (uint32_t h = 0U; h < h_num; h++) {
            out[v * h_num + h].row_sum     = rsum;
            out[v * h_num + h].pixel_count = px_cnt;
        }
    }
}

static void test_hw_afd_and_fll_invariant_band_step(void)
{
    /* 1. Verify verbatim 720-entry com.qti.stats.afd.so Q10 sine LUT */
    const int16_t *lut = qcom_cam_ife780_afd_sin_q10_lut();
    assert(lut[0] == 0 && lut[60] == 512 && lut[180] == 1024);
    assert(lut[360] == 0 && lut[420] == -512 && lut[540] == -1024);
    for (uint32_t i = 1U; i < 360U; i++) {
        assert(lut[i] == -lut[720U - i]); /* Exact odd symmetry */
    }

    /* 2. Verify FLL-invariant band_step across ALL 4 Xiaomi 13 sensors & dynamic FPS */
    uint32_t b50 = 0U, b60 = 0U;
    const QcomCamSensorModeDesc *m_imx_4k30  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN,  QCOM_CAM_MODE_VIDEO_4K_30);
    const QcomCamSensorModeDesc *m_imx_120   = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN,  QCOM_CAM_MODE_VIDEO_1080P_120);
    const QcomCamSensorModeDesc *m_imx_240   = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN,  QCOM_CAM_MODE_VIDEO_1080P_240);
    const QcomCamSensorModeDesc *m_tele_4k   = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_TELE,  QCOM_CAM_MODE_VIDEO_4K_30);
    const QcomCamSensorModeDesc *m_ultra_12m = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_STILL_4_3_30);
    const QcomCamSensorModeDesc *m_front_4x3 = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,      QCOM_CAM_MODE_STILL_4_3_30);
    assert(m_imx_4k30 && m_imx_120 && m_imx_240 && m_tele_4k && m_ultra_12m && m_front_4x3);

    qcom_cam_ife780_band_steps(m_imx_4k30->pixel_clk_hz, m_imx_4k30->line_length_pclk, &b50, &b60);
    assert(b50 == 2245U && b60 == 1871U);
    qcom_cam_ife780_band_steps(m_tele_4k->pixel_clk_hz, m_tele_4k->line_length_pclk, &b50, &b60);
    assert(b50 == 1351U && b60 == 1126U);
    qcom_cam_ife780_band_steps(m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, &b50, &b60);
    assert(b50 == 952U && b60 == 794U);
    qcom_cam_ife780_band_steps(m_front_4x3->pixel_clk_hz, m_front_4x3->line_length_pclk, &b50, &b60);
    assert(b50 == 784U && b60 == 654U); /* 95,986,080 / (120*1224) = 653.5 -> rounds to 654 */

    /* Crucial FLL-invariance proof: 1080p120 (FLL=5216) vs 1080p240 (FLL=2608) share IDENTICAL band_step! */
    QcomCamAeState ae120, ae240;
    qcom_cam_ae_init(&ae120, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_120, QCOM_CAM_ANTIBAND_50HZ);
    qcom_cam_ae_init(&ae240, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_240, QCOM_CAM_ANTIBAND_50HZ);
    assert(ae120.band_step_50hz == 6259U && ae120.band_step_60hz == 5216U);
    assert(ae240.band_step_50hz == ae120.band_step_50hz);
    assert(ae240.band_step_60hz == ae120.band_step_60hz);
    /* Extending FLL dynamically for low-light 15fps keeps band_step strictly unchanged! */
    const uint32_t old_b50 = ae120.band_step_50hz;
    const uint32_t old_b60 = ae120.band_step_60hz;
    qcom_cam_ae_update_dynamic_fll(&ae120, 10432U);
    assert(ae120.band_step_50hz == old_b50 && ae120.band_step_60hz == old_b60);
    assert(ae120.max_lines > 10000U);

    /* 3. Synthetic 50 Hz rolling-band RS16 AFD (OV13B10 12MP with high-contrast static step edge!) */
    QcomCamIfe780Rs16Word rs_buf[375U * 8U];
    QcomCamIfe780AfdCtx *afd = (QcomCamIfe780AfdCtx *)calloc(1U, sizeof(*afd));
    assert(afd != NULL);
    qcom_cam_ife780_afd_init(afd);
    QcomCamIfe780AfdResult res;
    for (uint32_t f = 0U; f < 5U; f++) {
        const uint64_t sof_ns = 1000000000ULL + (uint64_t)f * 33333333ULL; /* 30.0 fps */
        gen_rs16_flicker_frame(rs_buf, 8U, 375U, 500U, 8U, 50U,
                               m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, sof_ns, 1);
        assert(qcom_cam_ife780_afd_process_rs16(afd, rs_buf, 8U, NULL, 0U, 375U, 500U, 8U,
                                                m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk,
                                                sof_ns, &res) == 0);
    }
    assert(res.state == IFE780_AFD_LOCKED_50HZ);
    assert(res.antiband_mode == QCOM_CAM_ANTIBAND_50HZ);
    assert(res.ratio_50_q16 > res.ratio_60_q16 * 2U);
    assert(res.used_static_band == 0U);

    /* Verify AE hook applies HW AFD decision */
    qcom_cam_ae_apply_hw_afd(&ae120, res.antiband_mode);
    assert(ae120.antiband == QCOM_CAM_ANTIBAND_50HZ);

    /* 4. Synthetic 60 Hz rolling-band RS16 AFD (29.0 fps non-aliased + Dual-IFE 4+4 column split!) */
    qcom_cam_ife780_afd_init(afd);
    QcomCamIfe780Rs16Word rs_l[375U * 4U], rs_r[375U * 4U];
    for (uint32_t f = 0U; f < 5U; f++) {
        const uint64_t sof_ns = 2000000000ULL + (uint64_t)f * 34482758ULL; /* ~29.0 fps */
        gen_rs16_flicker_frame(rs_l, 4U, 375U, 500U, 8U, 60U,
                               m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, sof_ns, 1);
        gen_rs16_flicker_frame(rs_r, 4U, 375U, 500U, 8U, 60U,
                               m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, sof_ns, 1);
        assert(qcom_cam_ife780_afd_process_rs16(afd, rs_l, 4U, rs_r, 4U, 375U, 500U, 8U,
                                                m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk,
                                                sof_ns, &res) == 0);
    }
    assert(res.state == IFE780_AFD_LOCKED_60HZ);
    assert(res.antiband_mode == QCOM_CAM_ANTIBAND_60HZ);
    assert(res.ratio_60_q16 > res.ratio_50_q16 * 2U);

    /* 5. Synthetic 60 Hz @ EXACT 30.000 fps (33.333333 ms = 4 * T_60 aliasing -> static-band fallback!) */
    qcom_cam_ife780_afd_init(afd);
    for (uint32_t f = 0U; f < 5U; f++) {
        const uint64_t sof_ns = 3000000000ULL + (uint64_t)f * 33333332ULL; /* exact 4 * 8.333333 ms */
        gen_rs16_flicker_frame(rs_buf, 8U, 375U, 500U, 8U, 60U,
                               m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, sof_ns, 0);
        assert(qcom_cam_ife780_afd_process_rs16(afd, rs_buf, 8U, NULL, 0U, 375U, 500U, 8U,
                                                m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk,
                                                sof_ns, &res) == 0);
    }
    assert(res.used_static_band == 1U);
    assert(res.state == IFE780_AFD_LOCKED_60HZ);
    assert(res.antiband_mode == QCOM_CAM_ANTIBAND_60HZ);

    /* 6. Short-readout IMX800 4K30 (1.10 cycles @ 50Hz) rolling-band 50 Hz detection */
    qcom_cam_ife780_afd_init(afd);
    QcomCamIfe780Rs16Word rs_imx[308U * 8U];
    for (uint32_t f = 0U; f < 5U; f++) {
        const uint64_t sof_ns = 4000000000ULL + (uint64_t)f * 33333333ULL;
        gen_rs16_flicker_frame(rs_imx, 8U, 308U, 548U, 8U, 50U,
                               m_imx_4k30->pixel_clk_hz, m_imx_4k30->line_length_pclk, sof_ns, 1);
        assert(qcom_cam_ife780_afd_process_rs16(afd, rs_imx, 8U, NULL, 0U, 308U, 548U, 8U,
                                                m_imx_4k30->pixel_clk_hz, m_imx_4k30->line_length_pclk,
                                                sof_ns, &res) == 0);
    }
    assert(res.state == IFE780_AFD_LOCKED_50HZ);

    /* 7. Flicker-free static high-contrast edge scene MUST NOT false-lock! */
    qcom_cam_ife780_afd_init(afd);
    for (uint32_t f = 0U; f < 6U; f++) {
        const uint64_t sof_ns = 5000000000ULL + (uint64_t)f * 33333333ULL;
        gen_rs16_flicker_frame(rs_buf, 8U, 375U, 500U, 8U, 0U,
                               m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk, sof_ns, 1);
        assert(qcom_cam_ife780_afd_process_rs16(afd, rs_buf, 8U, NULL, 0U, 375U, 500U, 8U,
                                                m_ultra_12m->pixel_clk_hz, m_ultra_12m->line_length_pclk,
                                                sof_ns, &res) == 0);
    }
    assert(res.state == IFE780_AFD_DETECTING);
    assert(res.antiband_mode == QCOM_CAM_ANTIBAND_OFF);

    /* 8. Spectral sensor override locks in 1 frame even in 240fps HFR! */
    qcom_cam_ife780_afd_init(afd);
    qcom_cam_ife780_afd_set_spectral_hz(afd, 50U);
    assert(qcom_cam_ife780_afd_process_rs16(afd, rs_buf, 8U, NULL, 0U, 135U, 240U, 8U,
                                            m_imx_240->pixel_clk_hz, m_imx_240->line_length_pclk,
                                            6000000000ULL, &res) == 0);
    assert(res.state == IFE780_AFD_LOCKED_50HZ && res.used_spectral == 1U);
    free(afd);

    printf("  [PASS] test_hw_afd_and_fll_invariant_band_step (50Hz, 60Hz, 30fps static-band, IMX800 1.1cyc, flicker-free, spectral, FLL-invariant)\n");
}

int main(void)
{
    printf("Running cam_ife780_host tests (Titan 780 Full IFE 780 IPP, BUS_WR WM0..26, Dual-IFE, HW 3A/AFD/FD)...\n");
    test_dynamic_4sensor_router();
    test_dual_ife_striping();
    test_all_4_sensors_cdm_pipeline();
    test_bus_wr_ubwc_iosurface_and_irq();
    test_hw_stats_emit_and_parse();
    /* Dual-IFE 8192x6144 -> 4000x3000 regression check:
     * Official Xiaomi 13 Dual-IFE disables horizontal AA (Left H_PHASE_INIT=0, AA_H=0). */
    {
        QcomCamIfe780StripePlan plan4k;
        assert(qcom_cam_ife780_compute_stripes(8192U, 6144U, 4000U, 3000U, 1, 0, &plan4k) == 0);
        assert(plan4k.is_dual == 1U);
        assert(plan4k.left.mnds_y_phase_init == 0U);
        assert(plan4k.left.mnds_c_phase_init == 0U);

        QcomCamIfe780Router rtr4k;
        qcom_cam_ife780_router_init(&rtr4k);
        QcomCamIfe780Route rt4k;
        const QcomCamSensorModeDesc *md4k = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_FULL_RES);
        assert(md4k != NULL);
        assert(qcom_cam_ife780_router_alloc(&rtr4k, QCOM_CAM_REAR_MAIN, md4k, 1, &rt4k) == 0);
        assert(rt4k.is_dual_ife == 1U);
        uint32_t words4k[4096];
        QcomCamCdmBuf cbuf4k;
        QcomCamIfe780PipeCfg pcfg;
        memset(&pcfg, 0, sizeof(pcfg));
        pcfg.sensor_id = QCOM_CAM_REAR_MAIN;
        pcfg.in_w = 8192U; pcfg.in_h = 6144U;
        pcfg.enable_vid_out = 1U;
        pcfg.vid_out_w = 4000U; pcfg.vid_out_h = 3000U;
        pcfg.vid_is_10bit = 1U;
        for (uint32_t side = 0U; side < 2U; side++) {
            qcom_cam_cdm_buf_init(&cbuf4k, words4k, 4096U);
            pcfg.dual_ife_stripe = (uint8_t)(side + 1U);
            pcfg.stripe_geom = (side == 0U) ? &plan4k.left : &plan4k.right;
            assert(qcom_cam_ife780_emit_pipeline_cdm(&cbuf4k, &rt4k, &pcfg, (int)side, 1, 0, 0U) == 0);
            MockCdmState *st4k = (MockCdmState *)calloc(1U, sizeof(*st4k));
            assert(st4k != NULL);
            mock_cdm_replay(st4k, &cbuf4k);
            assert((mock_ife_rd(st4k, side, 0x9884U) & 0x000F0000U) == 0U);
            if (side == 0U) {
                assert(mock_ife_rd(st4k, 0U, 0x9870U) == 0U);
            }
            free(st4k);
        }
        /* AWB_BG with a non-zero Y channel keeps 100% valid zones */
        QcomCamIfe780BgExtendedCell *awb40 = (QcomCamIfe780BgExtendedCell *)calloc(64U * 48U, sizeof(*awb40));
        assert(awb40 != NULL);
        for (uint32_t i = 0U; i < 64U * 48U; i++) {
            const uint64_t cnt = 512ULL;
            awb40[i].unsat[0] = (cnt << 48) | ((250ULL << 8) * cnt);
            awb40[i].unsat[1] = (cnt << 48) | ((512ULL << 8) * cnt);
            awb40[i].unsat[2] = (cnt << 48) | ((512ULL << 8) * cnt);
            awb40[i].unsat[3] = (cnt << 48) | ((300ULL << 8) * cnt);
            awb40[i].unsat[4] = (cnt << 48) | ((400ULL << 8) * cnt);
        }
        QcomCamIspConfig icfg40;
        qcom_cam_isp_default_config(&icfg40, QCOM_CAM_REAR_MAIN);
        QcomCamCompactStats cs40;
        QcomCamAwbState awb_st40;
        qcom_cam_awb_init(&awb_st40, QCOM_CAM_REAR_MAIN);
        icfg40.awb_state = &awb_st40;
        assert(qcom_cam_ife780_parse_awb_bg(awb40, 64U, 48U, 1, IFE780_BG_SHIFT_10BIT, &icfg40, &cs40) == 0);
        assert(cs40.valid == 1U && cs40.bg_valid_zones == 3072U);
        free(awb40);
        printf("  [PASS] test_dual_ife_4000x3000_aa_and_40b_awb\n");
    }
    test_hw_afd_and_fll_invariant_band_step();
    printf("ALL cam_ife780_host TESTS PASSED!\n");
    return 0;
}
