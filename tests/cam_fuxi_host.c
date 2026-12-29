/*
 * cam_fuxi_host.c - Host ASan+UBSan tests for Xiaomi 13 (fuxi) 4-camera concurrent
 * SM8550 Titan 780 pipeline, refcounted clocks/GDSCs, L14B/BOB1 safety, shared-gyro OIS,
 * and lock-free 3-slot RAW10 + PDAF rings.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamPipeline.h"

typedef struct FakeFuxiHw {
    uint32_t tlmm_cfg[256];
    uint32_t tlmm_io[256];
    /* CSID slots: 0=CSID_LITE0, 1=CSID_LITE1, 2=CSID0, 3=CSID1 */
    uint32_t csid_rx_cfg0[4];
    uint32_t csid_rdi_cfg0[4][2];
    uint32_t csid_bd_st[4];
    uint32_t csid_top_st[4];
    uint32_t csid_rup_aup[4];
    uint32_t wrapper_io_path[3];
    /* VFE WM[23..24] for Full VFE0/1 and WM[0] for VFE_LITE0/1 */
    uint32_t vfe_full_addr[2][26];
    uint32_t vfe_full_cfg[2][26];
    uint32_t vfe_lite_addr[2];
    uint32_t vfe_lite_cfg[2];
    /* CAM_CC clock & GDSC state tracking */
    uint32_t titan_gdscr;
    uint32_t ife_gdscr[2];
    uint32_t ife_cbcr[2];
    uint32_t csid_cbcr;
    uint32_t ife_lite_cbcr;
    uint32_t mclk_cbcr[4]; /* MCLK1..4 */
    /* CSIPHY */
    uint32_t csiphy_wr_cnt[4]; /* 0, 1, 2, 4 -> index 0..3 */
    uint32_t csiphy2_last_addr;
    uint32_t csiphy2_last_val;
    /* CCI */
    uint32_t cci_addr7[2][2];
    uint16_t cci_reg[2][2];
    uint32_t cci_aon_wake_writes;
    uint32_t cci_rd_words[2][2][4];
    uint32_t cci_rd_level[2][2];
    uint32_t cci_rd_pos[2][2];
    uint32_t cci_wr_total;
    uint32_t cci_last_reset[2];
    uint32_t cci_global_resets[2];
    uint32_t cci_master_resets[2];
    uint8_t  ois_mode_reg[2];
    uint32_t ois_drift_writes[2];
    /* RPMh tracking (including L14B/BOB1 never-off safety and MM0 BCM vote) */
    uint32_t rpmh_last_addr;
    uint32_t rpmh_last_data;
    uint32_t rpmh_sends;
    uint32_t l14b_addr;
    uint32_t bob1_addr;
    uint32_t mm0_addr;
    uint32_t l14b_disable_writes;
    uint32_t bob1_disable_writes;
    uint32_t mm0_last_vote;
    uint32_t gcc_hf_axi_disabled;
    uint32_t titan_collapsed;
    uint32_t core_ahb_disabled;
} FakeFuxiHw;

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    put_le16(p, (uint16_t)(v & 0xFFFFU));
    put_le16(p + 2, (uint16_t)(v >> 16));
}

static void build_fuxi_cmd_db(uint8_t *db, FakeFuxiHw *h)
{
    memset(db, 0, 0x4000U);
    put_le32(db + 4U, 0x0C0330DBU);
    static const char *const names[] = {
        "xo.lvl", "mxc.lvl", "mmcx.lvl",
        "bobb2", "bobb1", "smpg4", "smpg6", "ldoe1", "ldoe3",
        "ldoc2", "ldoc1", "ldob11", "ldob14", "ldob16",
        "ldom2", "ldom4", "ldom7", "ldom5", "ldom1", "ldom3",
        "CN0", "MM0", "MM1",
    };
    const uint32_t n = (uint32_t)(sizeof(names) / sizeof(names[0]));
    put_le16(db + 8U, 1U);
    put_le16(db + 10U, 0U);
    put_le16(db + 12U, 0x400U);
    put_le16(db + 14U, (uint16_t)n);
    for (uint32_t i = 0; i < n; i++) {
        uint8_t *ent = db + 144U + 24U * i;
        const uint32_t addr = 0x40000U + 0x100U * i;
        memcpy(ent, names[i], strlen(names[i]));
        put_le32(ent + 16U, addr);
        if (strcmp(names[i], "ldob14") == 0) h->l14b_addr = addr;
        if (strcmp(names[i], "bobb1")  == 0) h->bob1_addr = addr;
        if (strcmp(names[i], "MM0")    == 0) h->mm0_addr  = addr;
        if (i < 3U) {
            put_le16(ent + 20U, 6U);
            put_le16(ent + 22U, (uint16_t)(8U * i));
            uint8_t *d = db + 144U + 0x400U + 8U * i;
            put_le16(d + 0U, 0x40U);
            put_le16(d + 2U, 0x80U);
            put_le16(d + 4U, 0x100U);
        }
    }
}

static int fuxi_csid_slot(uint32_t region)
{
    if (region == QCOM_CAM_REG_CSID_LITE0) return 0;
    if (region == QCOM_CAM_REG_CSID_LITE1) return 1;
    if (region == QCOM_CAM_REG_CSID0)      return 2;
    if (region == QCOM_CAM_REG_CSID1)      return 3;
    return -1;
}

static uint32_t fake_rd(void *ctx, uint32_t region, uint32_t off)
{
    FakeFuxiHw *h = (FakeFuxiHw *)ctx;
    if (region == QCOM_CAM_REG_APPS_RSC) {
        if (off == 0x0000U) return 0x00030000U;
        if (off == 0x0D00U + 672U * 2U + 0x28U) return 1U;
        if (off == 0x0D00U + 672U * 2U + 0x40U) return (1U << 16);
        return 0U;
    }
    if (region == QCOM_CAM_REG_GCC) return 1U;
    if (region == QCOM_CAM_REG_CAMCC) {
        if (off == CAMCC_TITAN_TOP_GDSCR + 4U ||
            off == CAMCC_IFE_0_GDSCR + 4U ||
            off == CAMCC_IFE_1_GDSCR + 4U) {
            return (1U << 16);
        }
        if (off == CAMCC_PLL0_BASE + CAMCC_PLL_MODE ||
            off == CAMCC_PLL3_BASE + CAMCC_PLL_MODE ||
            off == CAMCC_PLL4_BASE + CAMCC_PLL_MODE) {
            return (1U << 31) | 5U;
        }
        if (off == CAMCC_TITAN_TOP_GDSCR) return h->titan_gdscr;
        if (off == CAMCC_IFE_0_GDSCR) return h->ife_gdscr[0];
        if (off == CAMCC_IFE_1_GDSCR) return h->ife_gdscr[1];
        if (off == CAMCC_IFE_0_CBCR)  return h->ife_cbcr[0];
        if (off == CAMCC_IFE_1_CBCR)  return h->ife_cbcr[1];
        if (off == CAMCC_CSID_CBCR)   return h->csid_cbcr;
        if (off == CAMCC_IFE_LITE_CBCR) return h->ife_lite_cbcr;
        if (off == CAMCC_MCLK1_CBCR)  return h->mclk_cbcr[0];
        if (off == CAMCC_MCLK2_CBCR)  return h->mclk_cbcr[1];
        if (off == CAMCC_MCLK3_CBCR)  return h->mclk_cbcr[2];
        if (off == CAMCC_MCLK4_CBCR)  return h->mclk_cbcr[3];
        return 1U;
    }
    if (region == QCOM_CAM_REG_TLMM) {
        const uint32_t gpio = off / 0x1000U;
        if (gpio < 256U) return ((off & 0xFFFU) == 0U) ? h->tlmm_cfg[gpio] : h->tlmm_io[gpio];
        return 0U;
    }
    if (region == QCOM_CAM_REG_CCI0 || region == QCOM_CAM_REG_CCI1) {
        const uint32_t ci = (region == QCOM_CAM_REG_CCI1) ? 1U : 0U;
        if (off == CCI2_HW_VERSION) return 0x01020000U;
        if (off == CCI2_IRQ_STATUS_0) {
            uint32_t st = CCI2_IRQ_RST_DONE_ACK |
                          CCI2_IRQ_M0_HALT_ACK | CCI2_IRQ_M1_HALT_ACK |
                          CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M1_Q0_REPORT |
                          CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M1_RD_DONE;
            if (ci == 1U && h->cci_addr7[1][1] == 0x10U && h->cci_aon_wake_writes < 2U) {
                st |= CCI2_IRQ_M1_Q0_NACK_ERR;
            }
            return st;
        }
        for (uint32_t m = 0; m < 2U; m++) {
            if (off == CCI2_READ_BUF_LEVEL(m)) return h->cci_rd_level[ci][m];
            if (off == CCI2_READ_DATA(m)) {
                const uint32_t pos = h->cci_rd_pos[ci][m];
                if (pos < 4U) h->cci_rd_pos[ci][m]++;
                return (pos < 4U) ? h->cci_rd_words[ci][m][pos] : 0U;
            }
        }
        return 0U;
    }
    const int si = fuxi_csid_slot(region);
    if (si >= 0) {
        if (off == CSID780_HW_VERSION)        return 0x07080000U;
        if (off == CSID780_TOP_IRQ_STATUS)    return h->csid_top_st[si];
        if (off == CSID780_BUF_DONE_IRQ_STATUS) return h->csid_bd_st[si];
        return 0U;
    }
    if (region == QCOM_CAM_REG_APPS_SMMU) {
        if (off == 0x000U) return 1U; /* CLIENTPD=1 global bypass */
    }
    return 0U;
}

static void fake_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FakeFuxiHw *h = (FakeFuxiHw *)ctx;
    if (region == QCOM_CAM_REG_APPS_RSC) {
        const uint32_t tcs2 = 0x0D00U + 672U * 2U;
        /* APPS_RSC v3 offsets: caddr=+0x38, cdata=+0x3C, wait=+0x20 */
        if (off == tcs2 + 0x38U) h->rpmh_last_addr = val;
        if (off == tcs2 + 0x3CU) h->rpmh_last_data = val;
        if (off == tcs2 + 0x20U && val == 1U) {
            h->rpmh_sends++;
            if (h->l14b_addr != 0U && h->rpmh_last_addr == h->l14b_addr + 0x4U && h->rpmh_last_data == 0U) {
                h->l14b_disable_writes++;
            }
            if (h->bob1_addr != 0U && h->rpmh_last_addr == h->bob1_addr + 0x4U && h->rpmh_last_data == 0U) {
                h->bob1_disable_writes++;
            }
            if (h->mm0_addr != 0U && h->rpmh_last_addr == h->mm0_addr) {
                h->mm0_last_vote = h->rpmh_last_data;
            }
        }
        return;
    }
    if (region == QCOM_CAM_REG_GCC) {
        if (off == SM8550_GCC_CAM_HF_AXI_CBCR && (val & 1U) == 0U) h->gcc_hf_axi_disabled++;
        return;
    }
    if (region == QCOM_CAM_REG_CAMCC) {
        if (off == CAMCC_TITAN_TOP_GDSCR) {
            h->titan_gdscr = val;
            if ((val & 1U) != 0U) h->titan_collapsed++;
        }
        if (off == CAMCC_CORE_AHB_CBCR && (val & 1U) == 0U)   h->core_ahb_disabled++;
        if (off == CAMCC_IFE_0_GDSCR) h->ife_gdscr[0] = val;
        if (off == CAMCC_IFE_1_GDSCR) h->ife_gdscr[1] = val;
        if (off == CAMCC_IFE_0_CBCR)  h->ife_cbcr[0]  = val;
        if (off == CAMCC_IFE_1_CBCR)  h->ife_cbcr[1]  = val;
        if (off == CAMCC_CSID_CBCR)   h->csid_cbcr    = val;
        if (off == CAMCC_IFE_LITE_CBCR) h->ife_lite_cbcr = val;
        if (off == CAMCC_MCLK1_CBCR)  h->mclk_cbcr[0] = val;
        if (off == CAMCC_MCLK2_CBCR)  h->mclk_cbcr[1] = val;
        if (off == CAMCC_MCLK3_CBCR)  h->mclk_cbcr[2] = val;
        if (off == CAMCC_MCLK4_CBCR)  h->mclk_cbcr[3] = val;
        return;
    }
    if (region == QCOM_CAM_REG_TLMM) {
        const uint32_t gpio = off / 0x1000U;
        if (gpio < 256U) {
            if ((off & 0xFFFU) == 0U) h->tlmm_cfg[gpio] = val;
            else h->tlmm_io[gpio] = val;
        }
        return;
    }
    if (region == QCOM_CAM_REG_CCI0 || region == QCOM_CAM_REG_CCI1) {
        const uint32_t ci = (region == QCOM_CAM_REG_CCI1) ? 1U : 0U;
        if (off == CCI2_RESET_CMD) {
            h->cci_last_reset[ci] = val;
            if (val == CCI2_RESET_CMD_MASK) h->cci_global_resets[ci]++;
            else if (val == CCI2_RESET_CMD_M0_MASK || val == CCI2_RESET_CMD_M1_MASK) h->cci_master_resets[ci]++;
            return;
        }
        for (uint32_t m = 0; m < 2U; m++) {
            if (off == CCI2_Q_LOAD_DATA(m, 0U) || off == CCI2_Q_LOAD_DATA(m, 1U)) {
                const uint32_t cmd = val & 0xFU;
                if (cmd == CCI2_OP_SET_PARAM) {
                    const uint32_t addr7 = (val >> 4) & 0x7FU;
                    h->cci_addr7[ci][m] = addr7;
                    h->cci_rd_words[ci][m][0] = 0U;
                    h->cci_rd_words[ci][m][1] = 0U;
                    h->cci_rd_level[ci][m] = 1U;
                    h->cci_rd_pos[ci][m] = 0U;
                    if (ci == 0U && m == 1U && addr7 == 0x10U) {
                        h->cci_rd_words[ci][m][0] = (0x08U << 8) | (0x00U << 16);
                    } else if (ci == 1U && m == 1U && addr7 == 0x10U) {
                        h->cci_rd_words[ci][m][0] = (0x56U << 8) | (0x32U << 16) | (0x43U << 24);
                    } else if (ci == 0U && m == 0U && addr7 == 0x36U) {
                        h->cci_rd_words[ci][m][0] = (0x56U << 8) | (0x0DU << 16) | (0x42U << 24);
                    } else if (ci == 1U && m == 0U && addr7 == 0x2DU) {
                        h->cci_rd_words[ci][m][0] = (0x30U << 8) | (0xB1U << 16);
                    }
                } else if (cmd == CCI2_OP_WRITE) {
                    const uint32_t wlen = (val >> 4) & 0xFU;
                    const uint8_t b0 = (uint8_t)((val >> 8) & 0xFFU);
                    const uint8_t b1 = (uint8_t)((val >> 16) & 0xFFU);
                    const uint8_t b2 = (uint8_t)((val >> 24) & 0xFFU);
                    h->cci_wr_total++;
                    if (wlen >= 2U) {
                        h->cci_reg[ci][m] = (uint16_t)(((uint16_t)b0 << 8) | b1);
                    }
                    if (ci == 1U && m == 1U && h->cci_addr7[ci][m] == 0x18U) {
                        h->cci_aon_wake_writes++;
                    }
                    if (h->cci_addr7[ci][m] == FUXI_OIS_ROHM_ADDR7 && wlen >= 3U) {
                        const uint32_t oi = (ci == 0U) ? 0U : 1U;
                        const uint16_t r = h->cci_reg[ci][m];
                        if (r == 0xF020U || r == 0x6020U) h->ois_mode_reg[oi] = b2;
                        if (r == 0xF174U || r == 0xF176U) h->ois_drift_writes[oi]++;
                    }
                } else if (cmd == CCI2_OP_READ) {
                    const uint32_t rlen = (val >> 4) & 0xFFFU;
                    h->cci_rd_pos[ci][m] = 0U;
                    h->cci_rd_level[ci][m] = (1U + rlen + 3U) / 4U;
                    if (h->cci_addr7[ci][m] == FUXI_OIS_ROHM_ADDR7) {
                        const uint16_t r = h->cci_reg[ci][m];
                        h->cci_rd_words[ci][m][0] = 0U;
                        h->cci_rd_words[ci][m][1] = 0U;
                        if (r == 0xF024U || r == 0x6024U) {
                            h->cci_rd_words[ci][m][0] = (0x01U << 8);
                        } else if (r == 0xF01CU) {
                            const uint32_t fw = (ci == 0U) ? FUXI_OIS_FW_WIDE_SEMCO : FUXI_OIS_FW_TELE_SEMCO;
                            h->cci_rd_words[ci][m][0] = (((fw >> 24) & 0xFFU) << 8) |
                                                        (((fw >> 16) & 0xFFU) << 16) |
                                                        (((fw >> 8) & 0xFFU) << 24);
                            h->cci_rd_words[ci][m][1] = (fw & 0xFFU);
                        }
                    }
                }
            }
        }
        return;
    }
    if (region == QCOM_CAM_REG_CSID_WRAPPER) {
        if (off < 12U && (off & 3U) == 0U) h->wrapper_io_path[off / 4U] = val;
        return;
    }
    const int si = fuxi_csid_slot(region);
    if (si >= 0) {
        if (off == CSID780_RST_CMD)            h->csid_top_st[si] = CSID780_TOP_IRQ_RESET_DONE;
        if (off == CSID780_TOP_IRQ_CLEAR)      h->csid_top_st[si] &= ~val;
        if (off == CSID780_BUF_DONE_IRQ_CLEAR) h->csid_bd_st[si] &= ~val;
        if (off == CSID780_RX_CFG0)            h->csid_rx_cfg0[si] = val;
        if (off == CSID780_RDI_CFG0(0U))       h->csid_rdi_cfg0[si][0] = val;
        if (off == CSID780_RDI_CFG0(1U))       h->csid_rdi_cfg0[si][1] = val;
        if (off == CSID780_RUP_AUP_CMD)        h->csid_rup_aup[si] = val;
        return;
    }
    if (region == QCOM_CAM_REG_VFE0 || region == QCOM_CAM_REG_VFE1) {
        const uint32_t vi = (region == QCOM_CAM_REG_VFE1) ? 1U : 0U;
        for (uint32_t wm = 23U; wm <= 24U; wm++) {
            if (off == VFE780_BUS_WM_IMAGE_ADDR_EX(0, wm)) h->vfe_full_addr[vi][wm] = val;
            if (off == VFE780_BUS_WM_CFG_EX(0, wm))        h->vfe_full_cfg[vi][wm]  = val;
        }
        return;
    }
    if (region == QCOM_CAM_REG_VFE_LITE0 || region == QCOM_CAM_REG_VFE_LITE1) {
        const uint32_t vi = (region == QCOM_CAM_REG_VFE_LITE1) ? 1U : 0U;
        if (off == VFE780_BUS_WM_IMAGE_ADDR(0U)) h->vfe_lite_addr[vi] = val;
        if (off == VFE780_BUS_WM_CFG(0U))        h->vfe_lite_cfg[vi]  = val;
        return;
    }
    if (region == QCOM_CAM_REG_CSIPHY0) h->csiphy_wr_cnt[0]++;
    if (region == QCOM_CAM_REG_CSIPHY1) h->csiphy_wr_cnt[1]++;
    if (region == QCOM_CAM_REG_CSIPHY2) {
        h->csiphy_wr_cnt[2]++;
        h->csiphy2_last_addr = off;
        h->csiphy2_last_val  = val;
    }
    if (region == QCOM_CAM_REG_CSIPHY4) h->csiphy_wr_cnt[3]++;
}

static void fake_ud(void *ctx, uint32_t us) { (void)ctx; (void)us; }
static void fake_ms(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }

static void test_descriptors_and_tables(void)
{
    const QcomCamSensorDesc *imx  = qcom_cam_sensor_desc(QCOM_CAM_REAR_MAIN);
    const QcomCamSensorDesc *ov32 = qcom_cam_sensor_desc(QCOM_CAM_FRONT);
    const QcomCamSensorDesc *ov13 = qcom_cam_sensor_desc(QCOM_CAM_REAR_ULTRA);
    const QcomCamSensorDesc *s5k  = qcom_cam_sensor_desc(QCOM_CAM_REAR_TELE);
    assert(imx && ov32 && ov13 && s5k);
    assert(qcom_cam_sensor_desc(QCOM_CAM_SENSOR_COUNT) == NULL);

    /* Dedicated 1:1 CSID + VFE pipeline assignment (zero collisions!) */
    assert(imx->csid_region == QCOM_CAM_REG_CSID0 && imx->vfe_region == QCOM_CAM_REG_VFE0);
    assert(imx->csid_is_lite == 0U && imx->vfe_is_lite == 0U && imx->rdi0_wm == 23U && imx->rdi1_wm == 24U);
    assert(imx->csid_spi == SM8550_CAM_SPI_CSID0 && imx->vfe_spi == SM8550_CAM_SPI_VFE0);

    assert(s5k->csid_region == QCOM_CAM_REG_CSID1 && s5k->vfe_region == QCOM_CAM_REG_VFE1);
    assert(s5k->csid_is_lite == 0U && s5k->vfe_is_lite == 0U && s5k->rdi0_wm == 23U && s5k->rdi1_wm == 24U);
    assert(s5k->csid_spi == SM8550_CAM_SPI_CSID1 && s5k->vfe_spi == SM8550_CAM_SPI_VFE1);

    assert(ov13->csid_region == QCOM_CAM_REG_CSID_LITE0 && ov13->vfe_region == QCOM_CAM_REG_VFE_LITE0);
    assert(ov13->csid_is_lite == 1U && ov13->vfe_is_lite == 1U && ov13->rdi0_wm == 0U);
    assert(ov13->csid_spi == SM8550_CAM_SPI_CSID_LITE0);

    assert(ov32->csid_region == QCOM_CAM_REG_CSID_LITE1 && ov32->vfe_region == QCOM_CAM_REG_VFE_LITE1);
    assert(ov32->csid_is_lite == 1U && ov32->vfe_is_lite == 1U && ov32->rdi0_wm == 0U);
    assert(ov32->csid_spi == SM8550_CAM_SPI_CSID_LITE1);

    /* Cross-subsystem rail safety policy (L14B touch AVDD & BOB1 audio mic bias NEVER OFF!) */
    assert(qcom_cam_hw_rail_can_disable("ldob14") == 0);
    assert(qcom_cam_hw_rail_can_disable("bobb1")  == 0);
    assert(qcom_cam_hw_rail_can_disable("ldom2")  == 1);

    /* Register table sizes */
    uint32_t n1 = 0, n2 = 0, n3 = 0, n4 = 0, n5 = 0, n6 = 0, n7 = 0, n8 = 0, ncphy = 0;
    assert(qcom_cam_imx800_init_regs(&n1) && n1 == 167U);
    assert(qcom_cam_imx800_mode_regs(&n2) && n2 == 135U);
    assert(qcom_cam_ov32c_init_regs(&n3) && n3 == 1614U);
    assert(qcom_cam_ov32c_mode_regs(&n4) && n4 == 71U);
    assert(qcom_cam_ov13b10_init_regs(&n5) && n5 == 130U);
    assert(qcom_cam_ov13b10_mode_regs(&n6) && n6 == 52U);
    assert(qcom_cam_s5k3k1_init_regs(&n7) && n7 == 309U);
    assert(qcom_cam_s5k3k1_mode_regs(&n8) && n8 == 145U);
    assert(qcom_cam_csiphy_fuxi_cphy_regs(&ncphy) && ncphy == 109U);
}

static void test_4cam_concurrency_refcounts_and_safety(void)
{
    FakeFuxiHw hw;
    memset(&hw, 0, sizeof(hw));
    hw.tlmm_cfg[FUXI_CAM_GPIO_MCLK4]      = (1U << 11);
    hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SDA] = (1U << 11);
    hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SCL] = (1U << 11);

    uint8_t *cmd_db = (uint8_t *)calloc(1U, 0x4000U);
    assert(cmd_db != NULL);
    build_fuxi_cmd_db(cmd_db, &hw);

    const QcomCamOps ops = {
        &hw, fake_rd, fake_wr, fake_ud, fake_ms, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL
    };
    QcomCamPipeline *pipe = (QcomCamPipeline *)calloc(1U, sizeof(*pipe));
    assert(pipe != NULL);
    qcom_cam_pipeline_init(pipe, &ops);

    assert(qcom_cam_pipeline_bringup(pipe, cmd_db, 0x4000U, 2U) == 0);
    assert(pipe->powered_up == 1U && pipe->sensors_awake == 1U);
    assert(pipe->bringup.mm0_bcm_vote == SM8550_CAM_BCM_MM0_MULTI_VOTE); /* 0x0800 */
    assert((hw.mm0_last_vote & 0x3FFFU) == SM8550_CAM_BCM_MM0_MULTI_VOTE);
    assert(hw.cci_global_resets[0] == 1U && hw.cci_global_resets[1] == 1U);

    /* Verify all 4 sensors probed into streams[0..3] */
    assert(pipe->streams[0].probed == 1U && pipe->streams[0].chip_id == 0x0800U);
    assert(pipe->streams[1].probed == 1U && pipe->streams[1].chip_id == 0x563243U);
    assert(pipe->streams[2].probed == 1U && pipe->streams[2].chip_id == 0x560D42U);
    assert(pipe->streams[3].probed == 1U && pipe->streams[3].chip_id == 0x30B1U);

    /* CRITICAL SAFETY: Attempting to disable L14B (touch) or BOB1 (audio) MUST be blocked! */
    assert(qcom_cam_hw_rail_set_enable(&ops, &pipe->power, "ldob14", 0) == -1);
    assert(qcom_cam_hw_rail_set_enable(&ops, &pipe->power, "bobb1",  0) == -1);
    assert(pipe->power.never_off_blocked == 2U);
    assert(hw.l14b_disable_writes == 0U && hw.bob1_disable_writes == 0U);

    /* Allocate independent 3-slot RAW rings for ALL 4 streams + 3-slot PD rings for Wide & Tele! */
    const uint32_t raw_sz[4] = {
        (IMX800_RAW_BYTES  + 16383U) & ~16383U,
        (OV32C_RAW_BYTES   + 16383U) & ~16383U,
        (OV13B10_RAW_BYTES + 16383U) & ~16383U,
        (S5K3K1_RAW_BYTES  + 16383U) & ~16383U,
    };
    const uint32_t wide_pd_sz = (5488U * 616U + 16383U) & ~16383U;
    const uint32_t tele_pd_sz = (576U  * 504U + 16383U) & ~16383U;

    uint8_t *raw_va[4][3];
    uint64_t raw_pa[4][3];
    uint8_t *w_pd_va[3], *t_pd_va[3];
    uint64_t w_pd_pa[3], t_pd_pa[3];
    uint64_t next_pa = 0x200000000ULL;

    for (uint32_t st = 0U; st < 4U; st++) {
        for (uint32_t sl = 0U; sl < 3U; sl++) {
            raw_va[st][sl] = (uint8_t *)calloc(1U, raw_sz[st]);
            assert(raw_va[st][sl] != NULL);
            memset(raw_va[st][sl], (int)(0x40U + st * 0x10U + sl), 1024U);
            raw_pa[st][sl] = next_pa;
            next_pa += 0x02000000ULL;
        }
        assert(qcom_cam_pipeline_attach_raw_ring(pipe, st, raw_va[st], raw_pa[st], 3U, raw_sz[st]) == 0);
    }
    for (uint32_t sl = 0U; sl < 3U; sl++) {
        w_pd_va[sl] = (uint8_t *)calloc(1U, wide_pd_sz);
        t_pd_va[sl] = (uint8_t *)calloc(1U, tele_pd_sz);
        assert(w_pd_va[sl] && t_pd_va[sl]);
        memset(w_pd_va[sl], (int)(0xA0U + sl), 256U);
        memset(t_pd_va[sl], (int)(0xB0U + sl), 256U);
        w_pd_pa[sl] = next_pa; next_pa += 0x01000000ULL;
        t_pd_pa[sl] = next_pa; next_pa += 0x01000000ULL;
    }
    assert(qcom_cam_pipeline_attach_pd_ring(pipe, 0U, w_pd_va, w_pd_pa, 3U, wide_pd_sz) == 0);
    assert(qcom_cam_pipeline_attach_pd_ring(pipe, 3U, t_pd_va, t_pd_pa, 3U, tele_pd_sz) == 0);

    /* Start ALL 4 CAMERAS SIMULTANEOUSLY! */
    const uint32_t pre_m0 = hw.cci_master_resets[0];
    const uint32_t pre_m1 = hw.cci_master_resets[1];
    assert(qcom_cam_pipeline_start(pipe, 0U) == 0); /* Wide IMX800 (CSID0 + VFE0 WM23/24) */
    assert(qcom_cam_pipeline_start(pipe, 1U) == 0); /* Front OV32C (CSID_LITE1 + VFE_LITE1 WM0) */
    assert(qcom_cam_pipeline_start(pipe, 2U) == 0); /* Ultra OV13B10 (CSID_LITE0 + VFE_LITE0 WM0) */
    assert(qcom_cam_pipeline_start(pipe, 3U) == 0); /* Tele S5K3K1 (CSID1 + VFE1 WM23/24) */

    /* Zero global CCI resets during per-stream start (per-master resets ONLY!) */
    assert(hw.cci_global_resets[0] == 1U && hw.cci_global_resets[1] == 1U);
    assert(hw.cci_master_resets[0] == pre_m0 + 2U && hw.cci_master_resets[1] == pre_m1 + 2U);

    /* Verify dedicated hardware pipelines & dual-RDI WM routing */
    assert(hw.wrapper_io_path[0] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(hw.wrapper_io_path[1] == CSID780_WRAPPER_OUTPUT_IFE_EN);
    assert(pipe->streams[0].pd_active == 1U && pipe->streams[3].pd_active == 1U);
    assert(pipe->streams[1].pd_active == 0U && pipe->streams[2].pd_active == 0U);
    assert(hw.vfe_full_addr[0][23] == (uint32_t)(raw_pa[0][0] >> 8));
    assert(hw.vfe_full_addr[0][24] == (uint32_t)(w_pd_pa[0]   >> 8));
    assert(hw.vfe_full_addr[1][23] == (uint32_t)(raw_pa[3][0] >> 8));
    assert(hw.vfe_full_addr[1][24] == (uint32_t)(t_pd_pa[0]   >> 8));
    assert(hw.vfe_lite_addr[0]     == (uint32_t)(raw_pa[2][0] >> 8));
    assert(hw.vfe_lite_addr[1]     == (uint32_t)(raw_pa[1][0] >> 8));
    assert(hw.csid_rup_aup[2] == 0x00300030U && hw.csid_rup_aup[3] == 0x00300030U);

    /* Verify refcounts with all 4 cameras active */
    assert(pipe->power.active_sensor_mask == 0x0FU);
    assert(pipe->power.ref_ife_gdsc[0] == 1U && pipe->power.ref_ife_gdsc[1] == 1U);
    assert(pipe->power.ref_csid_clks == 2U && pipe->power.ref_ife_lite_clks == 2U);
    assert(pipe->power.ref_rear_vio_l2c == 3U && pipe->power.ref_titan_top_gdsc == 4U);

    /* Shared-gyro OIS coordination: Wide + Tele active -> Wide=Master(1), Tele=Slave(0) */
    assert(pipe->ois[QCOM_CAM_REAR_MAIN].gyro_is_master == 1U);
    assert(pipe->ois[QCOM_CAM_REAR_TELE].gyro_is_master == 0U);

    /* Verify AF-DAC drift applied on VCM step */
    pipe->eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_valid = 1U;
    pipe->eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_x[4]  = 45;
    pipe->eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_y[4]  = -30;
    const uint32_t pre_drift = hw.ois_drift_writes[0];
    assert(qcom_cam_pipeline_set_focus_dac(pipe, 0U, 512U) == 0);
    assert(hw.ois_drift_writes[0] >= pre_drift + 2U);

    /* Fire concurrent RAW + PD IRQs across ALL 4 streams & verify zero-tear 3-slot mailbox! */
    int raw_r = 0, pd_r = 0;
    hw.csid_bd_st[2] = CSID780_FULL_BUF_DONE_RDI(0U) | CSID780_FULL_BUF_DONE_RDI(1U); /* Wide */
    assert(qcom_cam_pipeline_isr_ex(pipe, 0U, &raw_r, &pd_r) == 1 && raw_r == 1 && pd_r == 1);
    assert(pipe->streams[0].hw_frames == 1U && pipe->streams[0].pd_frames == 1U);
    assert(hw.vfe_full_addr[0][23] == (uint32_t)(raw_pa[0][1] >> 8)); /* Swapped to slot 1 */
    assert(hw.vfe_full_addr[0][24] == (uint32_t)(w_pd_pa[1]   >> 8));

    /* Consumer pins slot 0 into cpu_slot; fire 2 more ISRs -> HW ping-pongs ONLY slots 1 & 2, never touching cpu_slot 0! */
    const uint8_t *pinned_va = NULL;
    uint32_t pinned_len = 0U;
    assert(qcom_cam_pipeline_acquire_raw_slot(pipe, 0U, &pinned_va, &pinned_len) == 0);
    assert(pinned_va == raw_va[0][0]);
    for (int k = 0; k < 2; k++) {
        hw.csid_bd_st[2] = CSID780_FULL_BUF_DONE_RDI(0U);
        assert(qcom_cam_pipeline_isr_ex(pipe, 0U, &raw_r, &pd_r) == 1 && raw_r == 1);
        assert(pipe->streams[0].raw_hw_slot != pipe->streams[0].raw_cpu_slot);
        assert(hw.vfe_full_addr[0][23] != (uint32_t)(raw_pa[0][0] >> 8));
    }

    /* Fire Tele (RAW+PD), Ultra (RAW), Front (RAW) */
    hw.csid_bd_st[3] = CSID780_FULL_BUF_DONE_RDI(0U) | CSID780_FULL_BUF_DONE_RDI(1U);
    assert(qcom_cam_pipeline_isr_ex(pipe, 3U, &raw_r, &pd_r) == 1 && raw_r == 1 && pd_r == 1);
    hw.csid_bd_st[0] = CSID780_LITE_BUF_DONE_RDI(0U);
    assert(qcom_cam_pipeline_isr_ex(pipe, 2U, &raw_r, &pd_r) == 1 && raw_r == 1 && pd_r == 0);
    hw.csid_bd_st[1] = CSID780_LITE_BUF_DONE_RDI(0U);
    assert(qcom_cam_pipeline_isr_ex(pipe, 1U, &raw_r, &pd_r) == 1 && raw_r == 1 && pd_r == 0);
    assert(pipe->streams[0].hw_frames == 3U && pipe->streams[0].pd_frames == 1U);
    assert(pipe->streams[1].hw_frames == 1U && pipe->streams[2].hw_frames == 1U);
    assert(pipe->streams[3].hw_frames == 1U && pipe->streams[3].pd_frames == 1U);

    /* Copy PD payload from Wide & Tele */
    uint8_t *pd_copy = (uint8_t *)calloc(1U, wide_pd_sz);
    assert(pd_copy != NULL);
    uint32_t copied = 0U;
    assert(qcom_cam_pipeline_copy_pd(pipe, 0U, pd_copy, wide_pd_sz, &copied) == 0);
    assert(copied == 5488U * 616U && pd_copy[0] == 0xA0U);
    assert(qcom_cam_pipeline_copy_pd(pipe, 3U, pd_copy, wide_pd_sz, &copied) == 0);
    assert(copied == 576U * 504U && pd_copy[0] == 0xB0U);
    free(pd_copy);

    /* Refcounted progressive teardown:
     * 1) Stop Wide: disables IFE0 & MCLK2, promotes Tele OIS to Master, keeps CSID_CBCR & IFE1 & IFE_LITE ON! */
    qcom_cam_pipeline_stop(pipe, 0U);
    assert(pipe->power.ref_ife_gdsc[0] == 0U && (hw.ife_gdscr[0] & 1U) == 1U);
    assert((hw.mclk_cbcr[1] & 1U) == 0U); /* MCLK2 off */
    assert(pipe->power.ref_ife_gdsc[1] == 1U && (hw.ife_gdscr[1] & 1U) == 0U); /* IFE1 still ON */
    assert(pipe->power.ref_csid_clks == 1U   && (hw.csid_cbcr & 1U) == 1U);    /* CSID_CBCR still ON for Tele */
    assert((hw.mclk_cbcr[2] & 1U) == 1U);                                       /* MCLK3 still ON */
    assert(pipe->ois[QCOM_CAM_REAR_TELE].gyro_is_master == 1U);                 /* Tele promoted to Master! */

    /* 2) Stop Tele: now disables IFE1 & CSID_CBCR, while IFE_LITE stays ON for Ultra + Front! */
    qcom_cam_pipeline_stop(pipe, 3U);
    assert(pipe->power.ref_ife_gdsc[1] == 0U && (hw.ife_gdscr[1] & 1U) == 1U);
    assert(pipe->power.ref_csid_clks == 0U   && (hw.csid_cbcr & 1U) == 0U);
    assert(pipe->power.ref_ife_lite_clks == 2U && (hw.ife_lite_cbcr & 1U) == 1U);

    /* 3) Stop Ultra: IFE_LITE stays ON for Front! */
    qcom_cam_pipeline_stop(pipe, 2U);
    assert(pipe->power.ref_ife_lite_clks == 1U && (hw.ife_lite_cbcr & 1U) == 1U);

    /* 4) Stop Front & Idle: IFE_LITE turns off, TITAN_TOP/HF_AXI/CORE_AHB/L14B/BOB1 NEVER disabled! */
    qcom_cam_pipeline_stop(pipe, 1U);
    assert(pipe->power.ref_ife_lite_clks == 0U && (hw.ife_lite_cbcr & 1U) == 0U);
    assert(pipe->power.active_sensor_mask == 0U);

    qcom_cam_pipeline_idle(pipe);
    assert(pipe->sensors_awake == 0U);
    assert(hw.gcc_hf_axi_disabled == 0U);
    assert(hw.titan_collapsed == 0U);
    assert(hw.core_ahb_disabled == 0U);
    assert(hw.l14b_disable_writes == 0U);
    assert(hw.bob1_disable_writes == 0U);

    for (uint32_t st = 0U; st < 4U; st++) {
        for (uint32_t sl = 0U; sl < 3U; sl++) free(raw_va[st][sl]);
    }
    for (uint32_t sl = 0U; sl < 3U; sl++) {
        free(w_pd_va[sl]);
        free(t_pd_va[sl]);
    }
    free(pipe);
    free(cmd_db);
}

static void test_unified_single_master_ae_and_3a_pipeline(void)
{
    /* 1. Verify unified single-master N+2 AE eliminates dual-AE oscillation on pipeline */
    FakeFuxiHw hw;
    memset(&hw, 0, sizeof(hw));
    const QcomCamOps ops = {
        &hw, fake_rd, fake_wr, fake_ud, fake_ms, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL
    };
    QcomCamPipeline *pipe = (QcomCamPipeline *)calloc(1U, sizeof(*pipe));
    assert(pipe != NULL);
    qcom_cam_pipeline_init(pipe, &ops);

    /* Dual-AE elimination: enabling AE auto MUST keep isp_cfg.ae_auto == 0! */
    assert(qcom_cam_pipeline_set_ae_auto(pipe, 0U, 1) == 0);
    assert(pipe->streams[0].ae.auto_enabled == 1U);
    assert(pipe->streams[0].isp_cfg.ae_auto == 0U);

    /* 2. Closed-loop 25-frame N+2 latency simulation: monotonic convergence, ZERO oscillation! */
    QcomCamAeState ae;
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);

    /* Simulated 2-frame CMOS group-hold pipeline delay */
    uint32_t hw_lines[32];
    uint32_t hw_gain[32];
    for (uint32_t i = 0U; i < 4U; i++) {
        hw_lines[i] = ae.cur_lines;
        hw_gain[i]  = ae.cur_gain_q8;
    }

    /* Scene flux chosen so initial exposure (2245 * 1024) yields dark frame (~14/255), target ~37/255 */
    const uint64_t scene_flux = 1635ULL; /* raw_luma8 = clamp(0..255, flux * lines * gain_q8 / 2^28) */
    int settled_at = -1;
    int prev_dir = 0;
    int sign_reversals_after_settle = 0;
    uint32_t prev_lines = ae.cur_lines;
    uint32_t prev_gain  = ae.cur_gain_q8;

    for (uint32_t f = 0U; f < 24U; f++) {
        const uint64_t exp_prod = (uint64_t)hw_lines[f] * (uint64_t)hw_gain[f];
        uint32_t raw_y8 = (uint32_t)((scene_flux * exp_prod) >> 28);
        if (raw_y8 > 255U) raw_y8 = 255U;
        if (raw_y8 < 1U)   raw_y8 = 1U;

        uint8_t grid[256];
        memset(grid, (int)raw_y8, sizeof(grid));

        QcomCamAeDecision dec;
        (void)qcom_cam_ae_step_unified(&ae, grid, raw_y8, raw_y8, 0U, f, &dec);

        /* Program N+2 sensor state */
        hw_lines[f + 2U] = dec.shutter_lines;
        hw_gain[f + 2U]  = dec.analog_gain_q8;

        /* 50 Hz anti-banding exact integer multiple whenever >= band_step_50hz */
        if (dec.shutter_lines >= ae.band_step_50hz) {
            assert((dec.shutter_lines % ae.band_step_50hz) == 0U);
        }

        if (dec.settled && settled_at < 0) settled_at = (int)f;
        if (settled_at >= 0) {
            int dir = 0;
            if (dec.shutter_lines > prev_lines || dec.analog_gain_q8 > prev_gain) dir = 1;
            else if (dec.shutter_lines < prev_lines || dec.analog_gain_q8 < prev_gain) dir = -1;
            if (dir != 0 && prev_dir != 0 && dir != prev_dir) sign_reversals_after_settle++;
            if (dir != 0) prev_dir = dir;
        }
        prev_lines = dec.shutter_lines;
        prev_gain  = dec.analog_gain_q8;
    }
    assert(settled_at >= 0 && settled_at < 16);
    assert(sign_reversals_after_settle == 0);
    assert(ae.settled == 1U);
    assert(ae.measured_luma8 >= ae.target_luma8 - 3U && ae.measured_luma8 <= ae.target_luma8 + 3U);

    /* Sudden 8x bright jump -> converges down cleanly with ZERO overshoot / oscillation */
    const uint64_t bright_flux = scene_flux * 8ULL;
    int bright_settled = -1;
    int bright_reversals = 0;
    prev_dir = 0;
    for (uint32_t f = 24U; f < 46U; f++) {
        const uint32_t slot = f & 31U;
        const uint64_t exp_prod = (uint64_t)hw_lines[slot] * (uint64_t)hw_gain[slot];
        uint32_t raw_y8 = (uint32_t)((bright_flux * exp_prod) >> 28);
        if (raw_y8 > 255U) raw_y8 = 255U;
        if (raw_y8 < 1U)   raw_y8 = 1U;
        uint8_t grid[256];
        memset(grid, (int)raw_y8, sizeof(grid));
        QcomCamAeDecision dec;
        (void)qcom_cam_ae_step_unified(&ae, grid, raw_y8, raw_y8, 0U, f, &dec);
        hw_lines[(f + 2U) & 31U] = dec.shutter_lines;
        hw_gain[(f + 2U) & 31U]  = dec.analog_gain_q8;
        if (dec.shutter_lines >= ae.band_step_50hz) {
            assert((dec.shutter_lines % ae.band_step_50hz) == 0U);
        }
        if (dec.settled && bright_settled < 0) bright_settled = (int)(f - 24U);
        if (bright_settled >= 0) {
            int dir = 0;
            if (dec.shutter_lines > prev_lines || dec.analog_gain_q8 > prev_gain) dir = 1;
            else if (dec.shutter_lines < prev_lines || dec.analog_gain_q8 < prev_gain) dir = -1;
            if (dir != 0 && prev_dir != 0 && dir != prev_dir) bright_reversals++;
            if (dir != 0) prev_dir = dir;
        }
        prev_lines = dec.shutter_lines;
        prev_gain  = dec.analog_gain_q8;
    }
    assert(bright_settled >= 0 && bright_settled < 20);
    assert(bright_reversals == 0);
    assert(ae.settled == 1U);

    /* 3. Verify 60 Hz anti-banding exact step quantization */
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_60HZ);
    uint8_t dark_grid[256];
    memset(dark_grid, 10, sizeof(dark_grid));
    for (uint32_t f = 0U; f < 6U; f++) {
        QcomCamAeDecision dec;
        (void)qcom_cam_ae_step_unified(&ae, dark_grid, 10U, 10U, 0U, f, &dec);
        if (dec.shutter_lines >= ae.band_step_60hz) {
            assert((dec.shutter_lines + ae.line_step - 1U) % ae.band_step_60hz < ae.line_step);
        }
    }

    /* 4. SatPrevSA highlight protection & DarkPrevSA shadow floor */
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);
    uint8_t mid_grid[256];
    memset(mid_grid, 55, sizeof(mid_grid));
    QcomCamAeDecision d_norm, d_sat, d_dark;
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 45U, 80U, 0U, 0U, &d_norm);
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 45U, 250U, 120U, 0U, &d_sat);
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 6U, 250U, 120U, 0U, &d_dark);
    assert(d_sat.target_luma8 < d_norm.target_luma8);  /* SatPrevSA pulls target down on clipped highlights */
    assert(d_dark.target_luma8 > d_sat.target_luma8);  /* DarkPrevSA prevents crushing dark shadows */

    /* 5. EV bias (+1.0 EV / -1.0 EV), AE Lock, Manual AE, and Custom AE Metering ROI */
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);
    QcomCamAeDecision d_ev0, d_evp, d_evm;
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 45U, 80U, 0U, 0U, &d_ev0);
    qcom_cam_ae_set_bias(&ae, 256); /* +1.0 EV */
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 45U, 80U, 0U, 1U, &d_evp);
    qcom_cam_ae_set_bias(&ae, -256); /* -1.0 EV */
    (void)qcom_cam_ae_step_unified(&ae, mid_grid, 45U, 80U, 0U, 2U, &d_evm);
    assert(d_evp.target_luma8 > d_ev0.target_luma8 + 20U);
    assert(d_evm.target_luma8 + 10U < d_ev0.target_luma8);

    /* AE Lock freezes exposure even on 4x brightness spike */
    qcom_cam_ae_set_bias(&ae, 0);
    qcom_cam_ae_set_lock(&ae, 1);
    const uint32_t lock_l = ae.cur_lines, lock_g = ae.cur_gain_q8;
    uint8_t bright_grid[256];
    memset(bright_grid, 220, sizeof(bright_grid));
    QcomCamAeDecision d_lk;
    assert(qcom_cam_ae_step_unified(&ae, bright_grid, 220U, 220U, 0U, 3U, &d_lk) == 0);
    assert(d_lk.locked == 1U && d_lk.hw_update == 0U && ae.cur_lines == lock_l && ae.cur_gain_q8 == lock_g);

    /* Manual AE holds exact shutter_ns & again_q8 */
    qcom_cam_ae_set_lock(&ae, 0);
    qcom_cam_ae_set_manual(&ae, 10000000ULL, 512U);
    const uint32_t man_l = ae.cur_lines, man_g = ae.cur_gain_q8;
    assert(ae.manual_mode == 1U && man_l > 100U && man_g >= 500U && man_g <= 524U);
    QcomCamAeDecision d_man;
    assert(qcom_cam_ae_step_unified(&ae, dark_grid, 10U, 10U, 0U, 4U, &d_man) == 0);
    assert(d_man.manual_mode == 1U && ae.cur_lines == man_l && ae.cur_gain_q8 == man_g);

    /* Custom AE Metering ROI: bright top-left (200) vs dark rest (20) */
    uint8_t roi_grid[256];
    for (uint32_t r = 0U; r < 16U; r++) {
        for (uint32_t c = 0U; c < 16U; c++) {
            roi_grid[r * 16U + c] = (r < 6U && c < 6U) ? 200U : 20U;
        }
    }
    qcom_cam_ae_init(&ae, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_30, QCOM_CAM_ANTIBAND_50HZ);
    QcomCamAeDecision d_cw, d_roi;
    (void)qcom_cam_ae_step_unified(&ae, roi_grid, 20U, 200U, 0U, 0U, &d_cw);
    QcomCamAeRoi tl_roi = { 0U, 0U, 24576U, 24576U, 1000U };
    assert(qcom_cam_ae_set_roi(&ae, &tl_roi) == 0);
    (void)qcom_cam_ae_step_unified(&ae, roi_grid, 20U, 200U, 0U, 1U, &d_roi);
    assert(d_cw.measured_luma8 < 70U && d_roi.measured_luma8 > 140U);

    /* 6. Pipeline 3A controls & telemetry snapshot */
    assert(qcom_cam_pipeline_set_ae_bias(pipe, 0U, 128) == 0);
    assert(qcom_cam_pipeline_set_ae_lock(pipe, 0U, 1) == 0);
    assert(qcom_cam_pipeline_set_awb_lock(pipe, 0U, 1) == 0);
    assert(qcom_cam_pipeline_set_isp_quality(pipe, 0U, QCOM_CAM_ISP_QUALITY_HQ_5X5) == 0);
    assert(qcom_cam_pipeline_set_orientation_compensate(pipe, 0U, 1, 1) == 0);
    QcomCamera3ATelemetry t3a;
    assert(qcom_cam_pipeline_get_3a_telemetry(pipe, 0U, &t3a) == 0);
    assert(t3a.ae_bias_q8 == 128 && t3a.ae_locked == 1U && t3a.awb_locked == 1U);
    assert(t3a.isp_quality == (uint8_t)QCOM_CAM_ISP_QUALITY_HQ_5X5 && t3a.orientation_comp == 1U);
    assert(t3a.wb_gains_q12[1] == 4096U && t3a.shutter_ns > 0ULL && t3a.again_q8 >= 256U);

    free(pipe);
}

int main(void)
{
    test_descriptors_and_tables();
    test_4cam_concurrency_refcounts_and_safety();
    test_unified_single_master_ae_and_3a_pipeline();
    printf("PASS cam_fuxi_host\n");
    return 0;
}
