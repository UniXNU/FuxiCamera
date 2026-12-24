/*
 * cam_fuxi_host.c - Host unit tests for Xiaomi 13 (fuxi) 4-sensor Titan 780 camera pipeline.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamPipeline.h"

typedef struct FakeFuxiHw {
    uint32_t tlmm_cfg[256];
    uint32_t tlmm_io[256];
    uint32_t csid_rx_cfg0[2];
    uint32_t csid_rdi_cfg0[2];
    uint32_t csid_bd_st[2];
    uint32_t csid_top_st[2];
    uint32_t csiphy_wr_cnt[4]; /* 0, 1, 2, 4 -> index 0..3 */
    uint32_t csiphy2_last_addr;
    uint32_t csiphy2_last_val;
    uint32_t cci_addr7[2][2];
    uint16_t cci_reg[2][2];
    uint32_t cci_aon_wake_writes;
    uint32_t cci_rd_words[2][2][4];
    uint32_t cci_rd_level[2][2];
    uint32_t cci_rd_pos[2][2];
    uint32_t cci_wr_total;
    uint8_t  ois_mode_reg[2];
    uint32_t ois_drift_writes[2];
    uint32_t rpmh_sends;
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

static void build_fuxi_cmd_db(uint8_t *db)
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
        memcpy(ent, names[i], strlen(names[i]));
        put_le32(ent + 16U, 0x40000U + 0x100U * i);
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
        if (off == CAMCC_TITAN_TOP_GDSCR + 4U) return (1U << 16);
        if (off == CAMCC_PLL0_BASE + CAMCC_PLL_MODE) return (1U << 31) | 5U;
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
            /* Simulate OV32C asleep on 0x10 until AON 0x18 wake sequence runs */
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
    if (region == QCOM_CAM_REG_CSID_LITE0 || region == QCOM_CAM_REG_CSID_LITE1) {
        const uint32_t si = (region == QCOM_CAM_REG_CSID_LITE1) ? 1U : 0U;
        if (off == CSID780_HW_VERSION) return 0x07080000U;
        if (off == CSID780_TOP_IRQ_STATUS) return h->csid_top_st[si];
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
        if (off == 0x0D00U + 672U * 2U + 0x10U) h->rpmh_sends++;
        return;
    }
    if (region == QCOM_CAM_REG_GCC) {
        if (off == SM8550_GCC_CAM_HF_AXI_CBCR && (val & 1U) == 0U) h->gcc_hf_axi_disabled++;
        return;
    }
    if (region == QCOM_CAM_REG_CAMCC) {
        if (off == CAMCC_TITAN_TOP_GDSCR && (val & 1U) != 0U) h->titan_collapsed++;
        if (off == CAMCC_CORE_AHB_CBCR && (val & 1U) == 0U) h->core_ahb_disabled++;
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
                        /* IMX800 chip ID 0x0800 (2B, byte 0 is dummy status) */
                        h->cci_rd_words[ci][m][0] = (0x08U << 8) | (0x00U << 16);
                    } else if (ci == 1U && m == 1U && addr7 == 0x10U) {
                        /* OV32C chip ID 0x563243 (3B) */
                        h->cci_rd_words[ci][m][0] = (0x56U << 8) | (0x32U << 16) | (0x43U << 24);
                    } else if (ci == 0U && m == 0U && addr7 == 0x36U) {
                        /* OV13B10 chip ID 0x560D42 (3B) */
                        h->cci_rd_words[ci][m][0] = (0x56U << 8) | (0x0DU << 16) | (0x42U << 24);
                    } else if (ci == 1U && m == 0U && addr7 == 0x2DU) {
                        /* S5K3K1 chip ID 0x30B1 (2B) */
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
    if (region == QCOM_CAM_REG_CSID_LITE0 || region == QCOM_CAM_REG_CSID_LITE1) {
        const uint32_t si = (region == QCOM_CAM_REG_CSID_LITE1) ? 1U : 0U;
        if (off == CSID780_RST_CMD) h->csid_top_st[si] = CSID780_TOP_IRQ_RESET_DONE;
        if (off == CSID780_TOP_IRQ_CLEAR) h->csid_top_st[si] &= ~val;
        if (off == CSID780_BUF_DONE_IRQ_CLEAR) h->csid_bd_st[si] &= ~val;
        if (off == CSID780_RX_CFG0) h->csid_rx_cfg0[si] = val;
        if (off == CSID780_RDI_CFG0(0U)) h->csid_rdi_cfg0[si] = val;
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
    const QcomCamSensorDesc *imx = qcom_cam_sensor_desc(QCOM_CAM_REAR_MAIN);
    const QcomCamSensorDesc *ov32 = qcom_cam_sensor_desc(QCOM_CAM_FRONT);
    const QcomCamSensorDesc *ov13 = qcom_cam_sensor_desc(QCOM_CAM_REAR_ULTRA);
    const QcomCamSensorDesc *s5k = qcom_cam_sensor_desc(QCOM_CAM_REAR_TELE);
    assert(imx && ov32 && ov13 && s5k);
    assert(qcom_cam_sensor_desc(QCOM_CAM_SENSOR_COUNT) == NULL);

    /* IMX800: CSIPHY2 3-trio C-PHY, CCI0 M1 @ 0x10, RST 118, BGGR */
    assert(imx->cci_idx == 0U && imx->cci_master == 1U && imx->i2c_addr7 == 0x10U);
    assert(imx->csiphy_id == 2U && imx->csiphy_region == QCOM_CAM_REG_CSIPHY2);
    assert(imx->is_cphy == 1U && imx->csi_lanes == 3U && imx->lane_assign == 0x0210U);
    assert(imx->reset_gpio == FUXI_CAM_GPIO_RST_WIDE && imx->mclk_hz == 19200000U);
    assert(imx->raw_width == 4384U && imx->raw_height == 2464U && imx->raw_stride == 5488U);
    assert(imx->bayer_fmt == QCOM_CAM_BAYER_BGGR && imx->expected_chip_id == 0x0800U);

    /* OV32C: CSIPHY4 4-lane D-PHY, CCI1 M1 @ 0x10 + AON 0x18, RST 120, BGGR */
    assert(ov32->cci_idx == 1U && ov32->cci_master == 1U && ov32->i2c_addr7 == 0x10U);
    assert(ov32->aon_i2c_addr7 == 0x18U);
    assert(ov32->csiphy_id == 4U && ov32->csiphy_region == QCOM_CAM_REG_CSIPHY4);
    assert(ov32->is_cphy == 0U && ov32->csi_lanes == 4U);
    assert(ov32->reset_gpio == FUXI_CAM_GPIO_RST_FRONT && ov32->mclk_hz == 19200000U);
    assert(ov32->raw_width == 3264U && ov32->raw_height == 1836U && ov32->raw_stride == 4080U);
    assert(ov32->bayer_fmt == QCOM_CAM_BAYER_BGGR && ov32->expected_chip_id == 0x563243U);

    /* OV13B10: CSIPHY0 4-lane D-PHY, CCI0 M0 @ 0x36, RST 117, BGGR */
    assert(ov13->cci_idx == 0U && ov13->cci_master == 0U && ov13->i2c_addr7 == 0x36U);
    assert(ov13->csiphy_id == 0U && ov13->csiphy_region == QCOM_CAM_REG_CSIPHY0);
    assert(ov13->is_cphy == 0U && ov13->csi_lanes == 4U);
    assert(ov13->reset_gpio == FUXI_CAM_GPIO_RST_ULTRA && ov13->mclk_hz == 19200000U);
    assert(ov13->raw_width == 2000U && ov13->raw_height == 1500U && ov13->raw_stride == 2512U);
    assert(ov13->bayer_fmt == QCOM_CAM_BAYER_BGGR && ov13->expected_chip_id == 0x560D42U);

    /* S5K3K1: CSIPHY1 4-lane D-PHY, CCI1 M0 @ 0x2D, RST 119, GBRG, 748.8 MHz DDR */
    assert(s5k->cci_idx == 1U && s5k->cci_master == 0U && s5k->i2c_addr7 == 0x2DU);
    assert(s5k->csiphy_id == 1U && s5k->csiphy_region == QCOM_CAM_REG_CSIPHY1);
    assert(s5k->is_cphy == 0U && s5k->csi_lanes == 4U);
    assert(s5k->reset_gpio == FUXI_CAM_GPIO_RST_TELE && s5k->mclk_hz == 19200000U);
    assert(s5k->link_freq_hz == 748800000ULL);
    assert(s5k->raw_width == 3648U && s5k->raw_height == 2052U && s5k->raw_stride == 4560U);
    assert(s5k->bayer_fmt == QCOM_CAM_BAYER_GBRG && s5k->expected_chip_id == 0x30B1U);
    assert(ov32->link_freq_hz == 843200000ULL && ov32->exposure_margin == 12U);

    /* Verify register tables are non-empty and well-formed */
    uint32_t n1 = 0, n2 = 0, n3 = 0, n4 = 0, n5 = 0, n6 = 0, n7 = 0, n8 = 0, ncphy = 0;
    const QcomCamSensorReg *t1 = qcom_cam_imx800_init_regs(&n1);
    const QcomCamSensorReg *t2 = qcom_cam_imx800_mode_regs(&n2);
    const QcomCamSensorReg *t3 = qcom_cam_ov32c_init_regs(&n3);
    const QcomCamSensorReg *t4 = qcom_cam_ov32c_mode_regs(&n4);
    const QcomCamSensorReg *t5 = qcom_cam_ov13b10_init_regs(&n5);
    const QcomCamSensorReg *t6 = qcom_cam_ov13b10_mode_regs(&n6);
    const QcomCamSensorReg *t7 = qcom_cam_s5k3k1_init_regs(&n7);
    const QcomCamSensorReg *t8 = qcom_cam_s5k3k1_mode_regs(&n8);
    const QcomCamCsiphyReg *cp = qcom_cam_csiphy_fuxi_cphy_regs(&ncphy);
    assert(t1 && n1 == 167U && t2 && n2 == 135U);
    assert(t3 && n3 == 1614U && t4 && n4 == 71U);
    assert(t5 && n5 == 130U && t6 && n6 == 52U);
    assert(t7 && n7 == 309U && t8 && n8 == 145U);
    assert(cp && ncphy == 109U);
    for (uint32_t i = 0; i < n1; i++) assert(t1[i].nbytes == 1U || t1[i].nbytes == 2U);
    for (uint32_t i = 0; i < n7; i++) assert(t7[i].nbytes == 1U || t7[i].nbytes == 2U);
}

static void test_pipeline_and_isp(void)
{
    FakeFuxiHw hw;
    memset(&hw, 0, sizeof(hw));
    hw.tlmm_cfg[FUXI_CAM_GPIO_MCLK4]      = (1U << 11);
    hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SDA] = (1U << 11);
    hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SCL] = (1U << 11);

    uint8_t *cmd_db = (uint8_t *)calloc(1U, 0x4000U);
    assert(cmd_db != NULL);
    build_fuxi_cmd_db(cmd_db);

    const QcomCamOps ops = { &hw, fake_rd, fake_wr, fake_ud, fake_ms, NULL, NULL, NULL, NULL };
    QcomCamPipeline pipe;
    qcom_cam_pipeline_init(&pipe, &ops);

    assert(qcom_cam_pipeline_bringup(&pipe, cmd_db, 0x4000U, 2U) == 0);
    assert(pipe.powered_up == 1U);
    assert(pipe.sensors_awake == 1U);
    assert(pipe.cci0_ver == 0x01020000U && pipe.cci1_ver == 0x01020000U);
    /* Verify all 4 fuxi sensors probed cleanly */
    assert(pipe.streams[0].probed == 1U && pipe.streams[0].chip_id == 0x0800U);
    assert(pipe.streams[1].probed == 1U && pipe.streams[1].chip_id == 0x563243U);
    assert(pipe.ultra_probed == 1U && pipe.ultra_chip_id == 0x560D42U);
    assert(pipe.tele_probed == 1U && pipe.tele_chip_id == 0x30B1U);
    /* Verify OV32C AON 0x18 wake sequence ran */
    assert(hw.cci_aon_wake_writes >= 2U);
    /* Verify AON GPIO 104 / 208 / 209 set bit 12 (EGPIO_ENABLE) when bit 11 (EGPIO_PRESENT) is set */
    assert((hw.tlmm_cfg[FUXI_CAM_GPIO_MCLK4] & (1U << 12)) != 0U);
    assert((hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SDA] & (1U << 12)) != 0U);
    assert((hw.tlmm_cfg[FUXI_CAM_GPIO_CCI1_1_SCL] & (1U << 12)) != 0U);
    assert((hw.tlmm_cfg[FUXI_CAM_GPIO_MCLK2] & (1U << 12)) == 0U);
    /* Verify fuxi AVDD/VANA GPIOs enabled during bringup */
    assert((hw.tlmm_io[FUXI_CAM_GPIO_AVDD1_WIDE] & (1U << 1)) != 0U);
    assert((hw.tlmm_io[FUXI_CAM_GPIO_AVDD2_WIDE] & (1U << 1)) != 0U);
    assert((hw.tlmm_io[FUXI_CAM_GPIO_VANA_ULTRA] & (1U << 1)) != 0U);
    assert((hw.tlmm_io[FUXI_CAM_GPIO_VANA_TELE]  & (1U << 1)) != 0U);

    /* Attach shared DMA to stream 0; verify stream 1 is rejected with -4 while stream 0 owns it */
    const uint32_t dma_bytes = (IMX800_RAW_BYTES + 16383U) & ~16383U;
    uint8_t *buf0 = (uint8_t *)calloc(1U, dma_bytes);
    uint8_t *buf1 = (uint8_t *)calloc(1U, dma_bytes);
    assert(buf0 && buf1);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 0U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == 0);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 1U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == -4);

    /* 1. Start Rear Wide IMX800 (3-trio C-PHY on CSIPHY2 + active MOVIE OIS) */
    assert(qcom_cam_pipeline_start(&pipe, 0U) == 0);
    assert(pipe.streams[0].streaming == 1);
    assert(pipe.ois[QCOM_CAM_REAR_MAIN].chip == QCOM_CAM_OIS_BU24721);
    assert(pipe.ois[QCOM_CAM_REAR_MAIN].mode == QCOM_CAM_OIS_MODE_MOVIE);
    assert(hw.ois_mode_reg[0] == 0x02U);
    assert(hw.csiphy_wr_cnt[2] == 112U);
    assert(hw.csiphy2_last_addr == CSIPHY_SM8550_CMN_CTRL(0U) && hw.csiphy2_last_val == 0x0EU);
    assert((hw.csid_rx_cfg0[0] & CSID780_RX_CFG0_PHY_MODE_CPHY) != 0U);
    assert(((hw.csid_rx_cfg0[0] >> 20) & 0xFU) == 3U); /* CSIPHY2 + 1 */
    assert((hw.csid_rx_cfg0[0] & 0xFU) == 2U);         /* 3 trios - 1 */

    /* Simulate AF-DAC drift enabled on Wide EEPROM & verify VCM move applies OIS drift */
    pipe.eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_valid = 1U;
    pipe.eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_x[4]  = 45;
    pipe.eeprom[QCOM_CAM_REAR_MAIN].ois_cal.drift_y[4]  = -30;
    const uint32_t pre_drift = hw.ois_drift_writes[0];
    assert(qcom_cam_pipeline_set_focus_dac(&pipe, 0U, 512U) == 0);
    assert(hw.ois_drift_writes[0] >= pre_drift + 2U);

    /* Simulate frame completion + ISP BGGR RAW10 -> NV12 & YUY2 */
    memset(buf0, 0x80, IMX800_RAW_BYTES);
    hw.csid_bd_st[0] = CSID780_LITE_BUF_DONE_RDI(0U);
    int ready = 0;
    assert(qcom_cam_pipeline_isr(&pipe, 0U, &ready) == 1 && ready == 1);
    uint8_t nv12[64U * 48U * 3U / 2U];
    uint8_t yuy2[64U * 48U * 2U];
    assert(qcom_cam_pipeline_copy_nv12(&pipe, 0U, nv12, 64U, 48U) == 0);
    assert(qcom_cam_pipeline_copy_yuy2(&pipe, 0U, yuy2, 64U, 48U) == 0);
    assert(nv12[0] > 16U && yuy2[0] > 16U);
    qcom_cam_pipeline_stop(&pipe, 0U);
    assert(pipe.ois[QCOM_CAM_REAR_MAIN].mode == QCOM_CAM_OIS_MODE_OFF);
    assert(hw.ois_mode_reg[0] == 0x01U);

    /* 1b. Start Rear Wide IMX800 via qcom_cam_pipeline_start_mode(STILL_4_3_30) -> active STILL OIS */
    const uint32_t dma_still = (IMX800_4X3_RAW_BYTES + 16383U) & ~16383U;
    uint8_t *sbuf0 = (uint8_t *)calloc(1U, dma_still);
    uint8_t *sbuf1 = (uint8_t *)calloc(1U, dma_still);
    assert(sbuf0 && sbuf1);
    assert(qcom_cam_pipeline_set_mode(&pipe, 0U, QCOM_CAM_MODE_STILL_4_3_30) == 0);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 0U, sbuf0, 0x200000000ULL, sbuf1, 0x202000000ULL, dma_still, 1) == 0);
    assert(qcom_cam_pipeline_start_mode(&pipe, 0U, QCOM_CAM_MODE_STILL_4_3_30) == 0);
    assert(pipe.ois[QCOM_CAM_REAR_MAIN].mode == QCOM_CAM_OIS_MODE_STILL);
    assert(hw.ois_mode_reg[0] == 0x02U);
    qcom_cam_pipeline_stop(&pipe, 0U);
    assert(qcom_cam_pipeline_set_mode(&pipe, 0U, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);
    free(sbuf0);
    free(sbuf1);

    /* 2. Switch Rear stream to Ultrawide OV13B10 (CSIPHY0 D-PHY) & verify unsupported 8K rejected */
    assert(qcom_cam_pipeline_select_rear(&pipe, QCOM_CAM_REAR_ULTRA) == 0);
    assert(qcom_cam_pipeline_set_mode(&pipe, 0U, QCOM_CAM_MODE_VIDEO_8K_30) == -2);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 0U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == 0);
    assert(qcom_cam_pipeline_start(&pipe, 0U) == 0);
    assert(hw.csiphy_wr_cnt[0] >= 115U);
    assert((hw.csid_rx_cfg0[0] & CSID780_RX_CFG0_PHY_MODE_CPHY) == 0U);
    assert(((hw.csid_rx_cfg0[0] >> 20) & 0xFU) == 1U); /* CSIPHY0 + 1 */
    assert((hw.csid_rx_cfg0[0] & 0xFU) == 3U);         /* 4 lanes - 1 */
    qcom_cam_pipeline_stop(&pipe, 0U);

    /* 3. Switch Rear stream to Telephoto S5K3K1 (CSIPHY1 D-PHY, GBRG) */
    assert(qcom_cam_pipeline_select_rear(&pipe, QCOM_CAM_REAR_TELE) == 0);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 0U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == 0);
    assert(qcom_cam_pipeline_start(&pipe, 0U) == 0);
    assert(hw.csiphy_wr_cnt[1] >= 115U);
    assert((hw.csid_rx_cfg0[0] & CSID780_RX_CFG0_PHY_MODE_CPHY) == 0U);
    assert(((hw.csid_rx_cfg0[0] >> 20) & 0xFU) == 2U); /* CSIPHY1 + 1 */
    assert((hw.csid_rx_cfg0[0] & 0xFU) == 3U);         /* 4 lanes - 1 */
    memset(buf0, 0x80, S5K3K1_RAW_BYTES);
    hw.csid_bd_st[0] = CSID780_LITE_BUF_DONE_RDI(0U);
    assert(qcom_cam_pipeline_isr(&pipe, 0U, &ready) == 1 && ready == 1);
    assert(qcom_cam_pipeline_copy_yuy2(&pipe, 0U, yuy2, 64U, 48U) == 0);
    assert(yuy2[0] > 16U);
    qcom_cam_pipeline_stop(&pipe, 0U);

    /* 4. Start Front OV32C (CSIPHY4 D-PHY) & verify M04 AON 1-lane RAW8 DT 0x2A */
    assert(qcom_cam_pipeline_attach_dma(&pipe, 1U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == 0);
    assert(qcom_cam_pipeline_start(&pipe, 1U) == 0);
    assert(hw.csiphy_wr_cnt[3] >= 115U);
    assert((hw.csid_rx_cfg0[1] & CSID780_RX_CFG0_PHY_MODE_CPHY) == 0U);
    assert(((hw.csid_rx_cfg0[1] >> 20) & 0xFU) == 5U); /* CSIPHY4 + 1 */
    assert((hw.csid_rx_cfg0[1] & 0xFU) == 3U);         /* 4 lanes - 1 */
    qcom_cam_pipeline_stop(&pipe, 1U);

    assert(qcom_cam_pipeline_set_mode(&pipe, 1U, QCOM_CAM_MODE_VIDEO_AON_15) == 0);
    assert(qcom_cam_pipeline_attach_dma(&pipe, 1U, buf0, 0x200000000ULL, buf1, 0x201000000ULL, dma_bytes, 1) == 0);
    assert(qcom_cam_pipeline_start(&pipe, 1U) == 0);
    assert((hw.csid_rx_cfg0[1] & 0xFU) == 0U);                 /* 1 lane - 1 */
    assert(((hw.csid_rdi_cfg0[1] >> 16) & 0x3FU) == CSID780_DT_RAW8);
    qcom_cam_pipeline_stop(&pipe, 1U);
    assert(qcom_cam_pipeline_set_mode(&pipe, 1U, QCOM_CAM_MODE_VIDEO_16_9_30) == 0);

    /* 5. Safe idle must NEVER collapse TITAN_TOP GDSC or gate HF_AXI / CORE_AHB */
    hw.gcc_hf_axi_disabled = 0U;
    hw.titan_collapsed     = 0U;
    hw.core_ahb_disabled   = 0U;
    qcom_cam_pipeline_idle(&pipe);
    assert(pipe.sensors_awake == 0U);
    assert(hw.gcc_hf_axi_disabled == 0U);
    assert(hw.titan_collapsed == 0U);
    assert(hw.core_ahb_disabled == 0U);

    free(buf0);
    free(buf1);
    free(cmd_db);
}

int main(void)
{
    test_descriptors_and_tables();
    test_pipeline_and_isp();
    printf("PASS cam_fuxi_host\n");
    return 0;
}
