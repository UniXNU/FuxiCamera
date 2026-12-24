/*
 * cam_focus_host.c - Host ASan+UBSan tests for Xiaomi 13 (fuxi) AK7314 VCM,
 * Rohm BU24721/BU24618 safe OIS centering, EEPROM parser/reader, integer CDAF
 * convergence, and multi-mode sensor register tables across all 4 sensors.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamPipeline.h"

typedef struct FocusMockBus {
    uint8_t  cur_addr7[2][2];
    uint16_t cur_reg[2][2];
    uint8_t  cur_reg_bytes[2][2];

    /* AK7314 VCM state per CCI (0=Wide on CCI0 M1, 1=Tele on CCI1 M0) */
    uint8_t  vcm_mode[2];
    uint16_t vcm_dac[2];
    uint32_t vcm_dac_writes[2];

    /* OIS state per CCI (0=Wide BU24721, 1=Tele BU24721 or BU24618) */
    int      tele_is_bu24618;
    uint32_t ois_fw_ver[2];
    uint8_t  ois_mode_reg[2];
    uint32_t ois_writes[2];
    uint32_t ois_flash_erase_attempts;

    /* Sensor mode register log */
    uint32_t sensor_wr_cnt;
    uint16_t last_vts_hi;
    uint16_t last_vts_lo;
    uint16_t last_s5k_vts;

    /* Simulated 112-byte EEPROM per sensor */
    uint8_t  eeprom_mem[QCOM_CAM_SENSOR_COUNT][FUXI_EEPROM_HDR_BYTES];
    int      eeprom_nack[QCOM_CAM_SENSOR_COUNT];

    /* Active CCI read staging */
    uint32_t rd_words[2][2][4];
    uint32_t rd_level[2][2];
    uint32_t rd_pos[2][2];
} FocusMockBus;

static void fill_eeprom_valid(uint8_t hdr[FUXI_EEPROM_HDR_BYTES],
                              uint16_t inf_dac, uint16_t macro_dac,
                              uint16_t rg_q10, uint16_t bg_q10, uint16_t gbgr_q10)
{
    memset(hdr, 0, FUXI_EEPROM_HDR_BYTES);
    /* Block 0: Module Info [0x00..0x24] */
    hdr[0x00] = 0x01U;
    hdr[0x01] = 0x05U; /* SEMCO vendor tag */
    hdr[0x02] = 0x22U; /* Year */
    hdr[0x24] = qcom_cam_eeprom_checksum(hdr, 0x01U, 0x23U);

    /* Block 1: AF Calibration [0x27..0x43] */
    if (macro_dac > inf_dac) {
        hdr[0x27] = 0x01U;
        hdr[0x2D] = (uint8_t)(inf_dac >> 8);
        hdr[0x2E] = (uint8_t)(inf_dac & 0xFFU);
        hdr[0x31] = (uint8_t)(macro_dac >> 8);
        hdr[0x32] = (uint8_t)(macro_dac & 0xFFU);
        hdr[0x43] = qcom_cam_eeprom_checksum(hdr, 0x28U, 0x42U);
    }

    /* Block 2: AWB Calibration [0x47..0x51] */
    hdr[0x47] = 0x01U;
    hdr[0x4B] = (uint8_t)(rg_q10 >> 8);
    hdr[0x4C] = (uint8_t)(rg_q10 & 0xFFU);
    hdr[0x4D] = (uint8_t)(bg_q10 >> 8);
    hdr[0x4E] = (uint8_t)(bg_q10 & 0xFFU);
    hdr[0x4F] = (uint8_t)(gbgr_q10 >> 8);
    hdr[0x50] = (uint8_t)(gbgr_q10 & 0xFFU);
    hdr[0x51] = qcom_cam_eeprom_checksum(hdr, 0x48U, 0x50U);
}

static void stage_read_bytes(FocusMockBus *b, uint32_t ci, uint32_t m, const uint8_t *src, uint32_t len)
{
    uint8_t raw[16] = { 0U };
    /* Byte 0 is CCI dummy status byte */
    for (uint32_t i = 0U; i < len && i < 15U; i++) raw[1U + i] = src[i];
    const uint32_t nwords = (1U + len + 3U) / 4U;
    for (uint32_t w = 0U; w < nwords; w++) {
        b->rd_words[ci][m][w] = (uint32_t)raw[w * 4U + 0U] |
                                ((uint32_t)raw[w * 4U + 1U] << 8) |
                                ((uint32_t)raw[w * 4U + 2U] << 16) |
                                ((uint32_t)raw[w * 4U + 3U] << 24);
    }
    b->rd_level[ci][m] = nwords;
    b->rd_pos[ci][m]   = 0U;
}

static int mock_eeprom_sensor(uint32_t ci, uint32_t m, uint8_t addr7)
{
    if (ci == 0U && m == 1U && addr7 == FUXI_EEPROM_WIDE_ADDR7)  return (int)QCOM_CAM_REAR_MAIN;
    if (ci == 0U && m == 0U && addr7 == FUXI_EEPROM_ULTRA_ADDR7) return (int)QCOM_CAM_REAR_ULTRA;
    if (ci == 1U && m == 0U && addr7 == FUXI_EEPROM_TELE_ADDR7)  return (int)QCOM_CAM_REAR_TELE;
    if (ci == 1U && m == 1U && addr7 == FUXI_EEPROM_FRONT_ADDR7) return (int)QCOM_CAM_FRONT;
    return -1;
}

static uint32_t bus_rd(void *ctx, uint32_t region, uint32_t off)
{
    FocusMockBus *b = (FocusMockBus *)ctx;
    if (region != QCOM_CAM_REG_CCI0 && region != QCOM_CAM_REG_CCI1) return 0U;
    const uint32_t ci = (region == QCOM_CAM_REG_CCI1) ? 1U : 0U;
    if (off == CCI2_HW_VERSION) return 0x01020000U;
    if (off == CCI2_IRQ_STATUS_0) {
        uint32_t st = CCI2_IRQ_RST_DONE_ACK |
                      CCI2_IRQ_M0_HALT_ACK | CCI2_IRQ_M1_HALT_ACK |
                      CCI2_IRQ_M0_Q0_REPORT | CCI2_IRQ_M1_Q0_REPORT |
                      CCI2_IRQ_M0_RD_DONE | CCI2_IRQ_M1_RD_DONE;
        /* Simulate BU24618 on Tele: NACK BU24721's 0xF050 / 0xF024 / 0xF01C */
        if (ci == 1U && b->cur_addr7[1][0] == FUXI_OIS_ROHM_ADDR7 && b->tele_is_bu24618) {
            if (b->cur_reg[1][0] == 0xF050U || b->cur_reg[1][0] == 0xF024U || b->cur_reg[1][0] == 0xF01CU) {
                st |= CCI2_IRQ_M0_Q0_NACK_ERR;
            }
        }
        /* Optional EEPROM NACK simulation */
        for (uint32_t m = 0U; m < 2U; m++) {
            const int sid = mock_eeprom_sensor(ci, m, b->cur_addr7[ci][m]);
            if (sid >= 0 && b->eeprom_nack[sid]) {
                st |= (m == 0U) ? CCI2_IRQ_M0_Q0_NACK_ERR : CCI2_IRQ_M1_Q0_NACK_ERR;
            }
        }
        return st;
    }
    for (uint32_t m = 0U; m < 2U; m++) {
        if (off == CCI2_READ_BUF_LEVEL(m)) return b->rd_level[ci][m];
        if (off == CCI2_READ_DATA(m)) {
            const uint32_t pos = b->rd_pos[ci][m];
            if (pos < 4U) b->rd_pos[ci][m]++;
            return (pos < 4U) ? b->rd_words[ci][m][pos] : 0U;
        }
    }
    return 0U;
}

static void bus_wr(void *ctx, uint32_t region, uint32_t off, uint32_t val)
{
    FocusMockBus *b = (FocusMockBus *)ctx;
    if (region != QCOM_CAM_REG_CCI0 && region != QCOM_CAM_REG_CCI1) return;
    const uint32_t ci = (region == QCOM_CAM_REG_CCI1) ? 1U : 0U;

    for (uint32_t m = 0U; m < 2U; m++) {
        if (off != CCI2_Q_LOAD_DATA(m, 0U) && off != CCI2_Q_LOAD_DATA(m, 1U)) continue;
        const uint32_t op = val & 0xFU;
        if (op == CCI2_OP_SET_PARAM) {
            b->cur_addr7[ci][m] = (uint8_t)((val >> 4) & 0x7FU);
            return;
        }
        if (op == CCI2_OP_WRITE) {
            const uint32_t len = (val >> 4) & 0xFU;
            uint8_t bytes[12] = { 0U };
            bytes[0] = (uint8_t)((val >> 8) & 0xFFU);
            bytes[1] = (uint8_t)((val >> 16) & 0xFFU);
            bytes[2] = (uint8_t)((val >> 24) & 0xFFU);
            /* Capture 4th byte on next load word if len == 4 by checking addr7 below */
            const uint8_t a7 = b->cur_addr7[ci][m];

            if (a7 == FUXI_VCM_AK7314_ADDR7) {
                const uint32_t vi = (ci == 0U) ? 0U : 1U;
                b->cur_reg[ci][m] = bytes[0];
                b->cur_reg_bytes[ci][m] = 1U;
                if (len == 2U && bytes[0] == 0x02U) {
                    b->vcm_mode[vi] = bytes[1];
                } else if (len == 3U && bytes[0] == 0x00U) {
                    const uint16_t raw = (uint16_t)(((uint16_t)bytes[1] << 8) | bytes[2]);
                    b->vcm_dac[vi] = (uint16_t)(raw >> 6);
                    b->vcm_dac_writes[vi]++;
                }
            } else if (a7 == FUXI_OIS_ROHM_ADDR7) {
                const uint32_t oi = (ci == 0U) ? 0U : 1U;
                const uint16_t reg = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
                b->cur_reg[ci][m] = reg;
                b->cur_reg_bytes[ci][m] = 2U;
                if (reg == 0xFF0FU || reg == 0x8000U) {
                    b->ois_flash_erase_attempts++;
                }
                if (len >= 3U) {
                    b->ois_writes[oi]++;
                    if (reg == 0xF020U || reg == 0x6020U) {
                        b->ois_mode_reg[oi] = bytes[2];
                    }
                }
            } else if (mock_eeprom_sensor(ci, m, a7) >= 0) {
                if (len == 2U) {
                    b->cur_reg[ci][m] = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
                    b->cur_reg_bytes[ci][m] = 2U;
                }
            } else {
                /* Sensor register write */
                const uint16_t reg = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
                b->cur_reg[ci][m] = reg;
                b->sensor_wr_cnt++;
                if (reg == 0x0340U && len == 3U) b->last_vts_hi = bytes[2];
                if (reg == 0x0341U && len == 3U) b->last_vts_lo = bytes[2];
                if (reg == 0x0340U && len == 4U) b->last_s5k_vts = bytes[2]; /* MSB captured; LSB in next word */
            }
            return;
        }
        if (op == CCI2_OP_READ) {
            const uint32_t len = (val >> 4) & 0xFU;
            const uint8_t a7 = b->cur_addr7[ci][m];
            const uint16_t reg = b->cur_reg[ci][m];
            uint8_t out[12] = { 0U };

            if (a7 == FUXI_VCM_AK7314_ADDR7 && reg == 0x84U) {
                const uint32_t vi = (ci == 0U) ? 0U : 1U;
                const uint16_t raw = (uint16_t)((b->vcm_dac[vi] & 0x3FFU) << 6);
                out[0] = (uint8_t)(raw >> 8);
                out[1] = (uint8_t)(raw & 0xFFU);
                stage_read_bytes(b, ci, m, out, len);
            } else if (a7 == FUXI_OIS_ROHM_ADDR7) {
                const uint32_t oi = (ci == 0U) ? 0U : 1U;
                if (reg == 0xF024U || reg == 0x6024U) {
                    out[0] = 0x01U; /* OIS Ready */
                } else if (reg == 0xF01CU) {
                    const uint32_t fw = b->ois_fw_ver[oi];
                    out[0] = (uint8_t)(fw >> 24);
                    out[1] = (uint8_t)(fw >> 16);
                    out[2] = (uint8_t)(fw >> 8);
                    out[3] = (uint8_t)(fw & 0xFFU);
                }
                stage_read_bytes(b, ci, m, out, len);
            } else {
                const int sid = mock_eeprom_sensor(ci, m, a7);
                if (sid >= 0) {
                    for (uint32_t i = 0U; i < len && (reg + i) < FUXI_EEPROM_HDR_BYTES; i++) {
                        out[i] = b->eeprom_mem[sid][reg + i];
                    }
                    stage_read_bytes(b, ci, m, out, len);
                }
            }
            return;
        }
    }
}

static void noop_ud(void *ctx, uint32_t us) { (void)ctx; (void)us; }
static void noop_ms(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }

static void fill_checker_raw10(uint8_t *raw, uint32_t w, uint32_t h, uint32_t stride,
                               uint16_t contrast)
{
    for (uint32_t y = 0U; y < h; y++) {
        uint8_t *row = raw + (size_t)y * stride;
        for (uint32_t x = 0U; x < w; x += 4U) {
            uint16_t p[4];
            for (uint32_t i = 0U; i < 4U; i++) {
                const uint32_t xx = x + i;
                const uint32_t blk = (((xx >> 2) ^ (y >> 2)) & 1U);
                p[i] = blk ? (uint16_t)(512U + contrast) : (uint16_t)(512U - contrast);
            }
            qcom_cam_raw10_pack4(row + (x >> 2) * 5U, p[0], p[1], p[2], p[3]);
        }
    }
}

static void test_vcm_ak7314(void)
{
    FocusMockBus bus;
    memset(&bus, 0, sizeof(bus));
    const QcomCamOps ops = { &bus, bus_rd, bus_wr, noop_ud, noop_ms, NULL, NULL, NULL, NULL };

    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_MAIN) == 1);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_TELE) == 1);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_ULTRA) == 0);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_FRONT) == 0);

    /* Init & set DAC + Hall readback on IMX800 Wide */
    assert(qcom_cam_vcm_init(&ops, QCOM_CAM_REAR_MAIN) == 0U);
    assert(bus.vcm_mode[0] == 0x00U);
    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_MAIN, 512U) == 0U);
    assert(bus.vcm_dac[0] == 512U);
    uint16_t hall = 0U;
    assert(qcom_cam_vcm_read_hall(&ops, QCOM_CAM_REAR_MAIN, &hall) == 0U);
    assert(hall == 512U);

    /* Smooth step ramp from 100 -> 600 must issue multiple intermediate writes */
    bus.vcm_dac_writes[0] = 0U;
    assert(qcom_cam_vcm_step_to(&ops, QCOM_CAM_REAR_MAIN, 100U, 600U) == 0U);
    assert(bus.vcm_dac[0] == 600U && bus.vcm_dac_writes[0] >= 8U);

    /* Clamping above 1023 */
    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_TELE, 2000U) == 0U);
    assert(bus.vcm_dac[1] == 1023U);

    /* Standby sets 0x02 = 0x40 */
    assert(qcom_cam_vcm_standby(&ops, QCOM_CAM_REAR_MAIN) == 0U);
    assert(bus.vcm_mode[0] == 0x40U);

    /* Fixed-focus sensors reject VCM commands cleanly */
    assert(qcom_cam_vcm_init(&ops, QCOM_CAM_FRONT) == CCI2_ERR_BAD_ARG);
    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_ULTRA, 400U) == CCI2_ERR_BAD_ARG);
}

static void test_ois_safe_centering(void)
{
    FocusMockBus bus;
    memset(&bus, 0, sizeof(bus));
    bus.ois_fw_ver[0] = 0x1A8F025BU; /* Official A1_OIS_FW */
    bus.ois_fw_ver[1] = 0x1A930253U; /* Official A2_OIS_FW */
    const QcomCamOps ops = { &bus, bus_rd, bus_wr, noop_ud, noop_ms, NULL, NULL, NULL, NULL };

    /* 1. Wide IMX800 BU24721 safe init + center hold */
    QcomCamOisInfo info;
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_REAR_MAIN, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24721);
    assert(info.mode == QCOM_CAM_OIS_MODE_CENTER);
    assert(info.fw_version == 0x1A8F025BU);
    assert(bus.ois_mode_reg[0] == 0x01U);
    assert(bus.ois_flash_erase_attempts == 0U);

    /* Switch BU24721 to stabilize (0x02) and off (0x00) */
    assert(qcom_cam_ois_set_mode(&ops, QCOM_CAM_REAR_MAIN, info.chip, QCOM_CAM_OIS_MODE_STABILIZE) == 0U);
    assert(bus.ois_mode_reg[0] == 0x02U);
    assert(qcom_cam_ois_set_mode(&ops, QCOM_CAM_REAR_MAIN, info.chip, QCOM_CAM_OIS_MODE_OFF) == 0U);
    assert(bus.ois_mode_reg[0] == 0x00U);

    /* 2. Tele S5K3K1 primary BU24721 */
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_REAR_TELE, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24721 && info.fw_version == 0x1A930253U);
    assert(bus.ois_flash_erase_attempts == 0U);

    /* 3. Tele S5K3K1 second-source BU24618 automatic fallback */
    bus.tele_is_bu24618 = 1;
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_REAR_TELE, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24618 && info.mode == QCOM_CAM_OIS_MODE_CENTER);
    assert(bus.ois_mode_reg[1] == 0x01U);
    assert(qcom_cam_ois_set_mode(&ops, QCOM_CAM_REAR_TELE, info.chip, QCOM_CAM_OIS_MODE_STABILIZE) == 0U);
    assert(bus.ois_mode_reg[1] == 0x02U);
    assert(bus.ois_flash_erase_attempts == 0U);

    /* 4. Fixed-lens sensors have no OIS */
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_FRONT, &info) == CCI2_ERR_BAD_ARG);
    assert(info.chip == QCOM_CAM_OIS_NONE);
}

static void test_eeprom_parse_and_read(void)
{
    FocusMockBus bus;
    memset(&bus, 0, sizeof(bus));
    const QcomCamOps ops = { &bus, bus_rd, bus_wr, noop_ud, noop_ms, NULL, NULL, NULL, NULL };

    fill_eeprom_valid(bus.eeprom_mem[QCOM_CAM_REAR_MAIN], 220U, 780U, 510U, 620U, 1020U);
    fill_eeprom_valid(bus.eeprom_mem[QCOM_CAM_REAR_TELE], 260U, 840U, 540U, 640U, 1018U);
    fill_eeprom_valid(bus.eeprom_mem[QCOM_CAM_REAR_ULTRA], 0U, 0U, 570U, 660U, 1024U);
    fill_eeprom_valid(bus.eeprom_mem[QCOM_CAM_FRONT], 0U, 0U, 600U, 650U, 1024U);

    QcomCamEepromCal cal;
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_MAIN, &cal) == 0U);
    assert(cal.present == 1U && cal.module_valid == 1U && cal.af_valid == 1U && cal.awb_valid == 1U);
    assert(cal.af_inf_dac == 220U && cal.af_macro_dac == 780U);
    assert(cal.af_hyperfocal_dac == 332U);
    assert(cal.awb_rg_q10 == 510U && cal.awb_bg_q10 == 620U && cal.awb_gbgr_q10 == 1020U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_TELE, &cal) == 0U);
    assert(cal.af_valid == 1U && cal.af_inf_dac == 260U && cal.af_macro_dac == 840U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_ULTRA, &cal) == 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 1U && cal.awb_rg_q10 == 570U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_FRONT, &cal) == 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 1U && cal.awb_rg_q10 == 600U);

    /* Corrupt AF checksum -> AF falls back to safe defaults while AWB remains valid */
    uint8_t bad[FUXI_EEPROM_HDR_BYTES];
    memcpy(bad, bus.eeprom_mem[QCOM_CAM_REAR_MAIN], sizeof(bad));
    bad[0x43] ^= 0x55U;
    assert(qcom_cam_eeprom_parse(QCOM_CAM_REAR_MAIN, bad, sizeof(bad), &cal) == 0);
    assert(cal.af_valid == 0U && cal.af_inf_dac == FUXI_VCM_DEFAULT_INF_DAC);
    assert(cal.awb_valid == 1U);

    /* EEPROM NACK -> safe defaults preserved */
    bus.eeprom_nack[QCOM_CAM_FRONT] = 1;
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_FRONT, &cal) != 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 0U && cal.awb_rg_q10 == 1024U);
}

static void test_cdaf_convergence(void)
{
    /* 1. Contrast metric sharply discriminates focused checkerboard vs blurry flat frame */
    const uint32_t w = 64U, h = 64U, s = 80U;
    uint8_t *sharp = (uint8_t *)calloc(1U, (size_t)s * h);
    uint8_t *blur  = (uint8_t *)calloc(1U, (size_t)s * h);
    assert(sharp && blur);
    fill_checker_raw10(sharp, w, h, s, 300U);
    fill_checker_raw10(blur,  w, h, s, 10U);

    const uint64_t s_sharp = qcom_cam_cdaf_score_raw10(sharp, w, h, s, QCOM_CAM_BAYER_BGGR);
    const uint64_t s_blur  = qcom_cam_cdaf_score_raw10(blur,  w, h, s, QCOM_CAM_BAYER_BGGR);
    assert(s_sharp > s_blur * 100ULL);
    free(sharp);
    free(blur);

    /* 2. Full coarse-to-fine hill climb converges within +/- 16 DAC of synthetic focus peak (520) */
    QcomCamEepromCal cal;
    qcom_cam_eeprom_defaults(&cal);
    cal.af_valid = 1U;
    cal.af_inf_dac = 200U;
    cal.af_macro_dac = 800U;
    cal.af_hyperfocal_dac = 320U;

    QcomCamAfState af;
    qcom_cam_af_init(&af, QCOM_CAM_REAR_MAIN, &cal);
    qcom_cam_af_trigger(&af);
    assert(af.phase == QCOM_CAM_AF_COARSE_SWEEP);

    const int32_t true_peak = 520;
    uint16_t next_dac = af.cur_dac;
    for (uint32_t step = 0U; step < 64U && af.phase != QCOM_CAM_AF_LOCKED; step++) {
        const int32_t err = (int32_t)af.cur_dac - true_peak;
        const uint64_t metric = 1000000ULL / (uint64_t)(100 + err * err);
        (void)qcom_cam_af_step(&af, metric, &next_dac);
    }
    assert(af.phase == QCOM_CAM_AF_LOCKED);
    assert(af.cur_dac >= 504U && af.cur_dac <= 536U);

    /* 3. Sustained >25% contrast drop re-triggers AF sweep */
    int moved = 0;
    for (uint32_t k = 0U; k < 4U; k++) {
        moved |= qcom_cam_af_step(&af, af.locked_score / 4ULL, &next_dac);
    }
    assert(moved == 1 && af.phase == QCOM_CAM_AF_COARSE_SWEEP);

    /* 4. Manual focus override locks DAC and disables automatic sweep */
    assert(qcom_cam_af_set_manual(&af, 640U) == 640U);
    assert(af.phase == QCOM_CAM_AF_MANUAL && af.auto_enabled == 0U && af.cur_dac == 640U);
    assert(qcom_cam_af_step(&af, 10ULL, &next_dac) == 0);
}

static void test_multi_mode_descriptors_and_tables(void)
{
    /* Verify all 4 sensors x 4 modes have valid dimensions, 16B-aligned strides, and fit in MAX_RAW_BYTES */
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        for (uint32_t m = 0U; m < QCOM_CAM_MODE_COUNT; m++) {
            const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc((QcomCamSensorId)s, (QcomCamModeId)m);
            assert(md != NULL);
            assert(md->raw_width >= 1280U && md->raw_height >= 720U);
            assert((md->raw_stride & 15U) == 0U);
            assert(md->raw_stride >= ((md->raw_width + 3U) / 4U) * 5U);
            assert(md->raw_bytes == md->raw_stride * md->raw_height);
            assert(md->raw_bytes <= QCOM_CAM_MAX_RAW_BYTES);
            assert(md->settle_cnt >= 19U && md->settle_cnt <= 35U);
            assert(md->max_fps == 30U || md->max_fps == 60U);
        }
    }

    /* Spot-check key Xiaomi 13 OS3.0.310.0 modes */
    const QcomCamSensorModeDesc *m_imx60 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_60);
    const QcomCamSensorModeDesc *m_imx43 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_4_3_30);
    const QcomCamSensorModeDesc *m_ov13_12m = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_STILL_4_3_30);
    const QcomCamSensorModeDesc *m_s5k60 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_TELE, QCOM_CAM_MODE_VIDEO_16_9_60);
    assert(m_imx60->max_fps == 60U && m_imx60->frame_length_lines == 3742U);
    assert(m_imx43->raw_width == 4096U && m_imx43->raw_height == 3072U);
    assert(m_ov13_12m->raw_width == 4000U && m_ov13_12m->raw_height == 3000U);
    assert(m_s5k60->max_fps == 60U && m_s5k60->frame_length_lines == 2250U);

    /* IMX800 chip ID mask 0xFF00 matches silicon revs 0x0800 and 0x0801, rejects 0x0900 */
    const uint8_t imx_rev0[2] = { 0x08U, 0x00U };
    const uint8_t imx_rev1[2] = { 0x08U, 0x01U };
    const uint8_t imx_bad[2]  = { 0x09U, 0x00U };
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_rev0, 2U) == 0);
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_rev1, 2U) == 0);
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_bad,  2U) == -2);

    /* Exercise streaming mode table writes (IMX800 60fps patch writes 0x0340=0x0E, 0x0341=0x9E) */
    FocusMockBus bus;
    memset(&bus, 0, sizeof(bus));
    const QcomCamOps ops = { &bus, bus_rd, bus_wr, noop_ud, noop_ms, NULL, NULL, NULL, NULL };
    uint32_t ok = 0U, err = 0U;
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 167U + 135U && bus.last_vts_hi == 0x0EU && bus.last_vts_lo == 0x9EU);

    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_STILL_4_3_30, &ok, &err) == 0U);
    assert(ok == 129U + 52U);

    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_TELE, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 309U + 145U);

    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_FRONT, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 1614U + 71U);
}

static void test_gain_formulas_ae_and_lsc(void)
{
    /* 1. Official Xiaomi 13 com.qti.sensor.fuxi_*.so RealToRegisterGain exact checks */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 256U)   == 0x0000U); /* 1.0x */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 512U)   == 0x2000U); /* 2.0x */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 1024U)  == 0x3000U); /* 4.0x */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 16384U) == 0x3F00U); /* 64.0x */
    assert(qcom_cam_sensor_gain_reg_to_q8(QCOM_CAM_REAR_MAIN, 0x3000U) == 1024U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 256U)  == 0x0100U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 1024U) == 0x0400U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 5000U) == 0x0FF0U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 256U)  == 0x0100U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 520U)  == 0x0200U); /* band [2..4) step 0x20 */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 1024U) == 0x0400U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 5000U) == 0x0F80U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 256U)  == 0x0020U); /* 1.0x */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 1024U) == 0x0080U); /* 4.0x */
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 4096U) == 0x0200U); /* 16.0x */
    assert(qcom_cam_sensor_gain_reg_to_q8(QCOM_CAM_REAR_TELE, 0x0080U) == 1024U);

    /* 2. Closed-loop AE + 50Hz/60Hz anti-banding never exceeds frame_length_lines - margin */
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        for (uint32_t m = 0U; m < QCOM_CAM_MODE_COUNT; m++) {
            const QcomCamSensorDesc *d = qcom_cam_sensor_desc((QcomCamSensorId)s);
            const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc((QcomCamSensorId)s, (QcomCamModeId)m);
            QcomCamAeState ae;
            qcom_cam_ae_init(&ae, (QcomCamSensorId)s, (QcomCamModeId)m, QCOM_CAM_ANTIBAND_50HZ);
            assert(ae.max_lines == md->frame_length_lines - d->exposure_margin);
            assert(ae.cur_lines <= ae.max_lines && ae.cur_lines >= ae.min_lines);

            /* Dark scene -> boosts exposure/gain smoothly while strictly respecting max_lines (FPS lock!) */
            uint32_t lines = ae.cur_lines, gain_q8 = ae.cur_gain_q8;
            for (int iter = 0; iter < 12; iter++) {
                (void)qcom_cam_ae_step(&ae, 40U, &lines, &gain_q8);
                assert(ae.cur_lines <= ae.max_lines);
                assert(ae.cur_gain_q8 <= ae.max_gain_q8);
            }
            assert(ae.cur_gain_q8 > 4U * 256U);

            /* 60Hz anti-banding snaps to multiples of band_step_60hz when lines >= step */
            qcom_cam_ae_set_antibanding(&ae, QCOM_CAM_ANTIBAND_60HZ);
            assert(qcom_cam_ae_step(&ae, 350U, &lines, &gain_q8) == 1);
            if (lines >= ae.band_step_60hz) {
                assert((lines % ae.band_step_60hz) == 0U);
            }

            /* Target mid-gray (256) settles cleanly without I2C churn */
            assert(qcom_cam_ae_step(&ae, 256U, &lines, &gain_q8) == 0 && ae.settled == 1U);
        }
    }

    /* 3. Official 17x13 EEPROM LSC mesh parser (0x60 flag, 0x65..0x74C nodes, 0x74D checksum) */
    uint8_t lsc_blk[FUXI_EEPROM_LSC_BLK_BYTES];
    memset(lsc_blk, 0, sizeof(lsc_blk));
    lsc_blk[0] = 0x01U; /* Valid flag @ 0x60 */
    for (uint32_t r = 0U; r < FUXI_EEPROM_LSC_H; r++) {
        for (uint32_t c = 0U; c < FUXI_EEPROM_LSC_W; c++) {
            const uint32_t idx = r * FUXI_EEPROM_LSC_W + c;
            const int32_t dr = (int32_t)r - 6;
            const int32_t dc = (int32_t)c - 8;
            /* Simulate realistic cos^4 optical falloff: 1000 at center, ~500 at corners */
            const uint16_t v = (uint16_t)(1000 - (dr * dr * 6 + dc * dc * 4));
            uint8_t *p = lsc_blk + 5U + idx * 8U;
            for (uint32_t ch = 0U; ch < 4U; ch++) {
                p[ch * 2U + 0U] = (uint8_t)(v >> 8);
                p[ch * 2U + 1U] = (uint8_t)(v & 0xFFU);
            }
        }
    }
    lsc_blk[0x6EDU] = qcom_cam_eeprom_checksum(lsc_blk, 1U, 0x6ECU);

    QcomCamLscTable lsc;
    assert(qcom_cam_eeprom_parse_lsc(QCOM_CAM_REAR_MAIN, lsc_blk, sizeof(lsc_blk), &lsc) == 0);
    assert(lsc.valid == 1U);
    const uint32_t cidx = 6U * FUXI_EEPROM_LSC_W + 8U;
    assert(lsc.gain_q10[0][cidx] == 1024U); /* Exact unity at optical center */
    assert(lsc.gain_q10[0][0] > 1800U);     /* Corners get strong corrective boost */
    assert(lsc.gain_q10[3][FUXI_EEPROM_LSC_NODES - 1U] > 1800U);

    /* Corrupt LSC checksum -> rejected cleanly */
    lsc_blk[0x6EDU] ^= 0x33U;
    assert(qcom_cam_eeprom_parse_lsc(QCOM_CAM_REAR_MAIN, lsc_blk, sizeof(lsc_blk), &lsc) == -3);
    assert(lsc.valid == 0U);
}

int main(void)
{
    test_vcm_ak7314();
    test_ois_safe_centering();
    test_eeprom_parse_and_read();
    test_cdaf_convergence();
    test_multi_mode_descriptors_and_tables();
    test_gain_formulas_ae_and_lsc();
    printf("PASS cam_focus_host\n");
    return 0;
}
