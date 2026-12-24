/*
 * cam_focus_host.c - Host ASan+UBSan tests for Xiaomi 13 (fuxi) AK7314 VCM,
 * complete 4-variant Rohm BU24721/BU24618 OIS + EEPROM calibration + AF drift +
 * shared gyro + 509 Hz Hall-QTimer EIS readback, integer CDAF, AE/LSC, and the
 * complete 27-mode official OS3.0.310.0 sensor matrix across all 4 sensors.
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomCamPipeline.h"

#define MOCK_EEPROM_SZ 0x3000U
#define MOCK_SRAM_SZ   0x5000U

typedef struct FocusMockBus {
    uint8_t  cur_addr7[2][2];
    uint16_t cur_reg[2][2];
    uint8_t  cur_reg_bytes[2][2];

    /* Multi-word CCI write accumulator per (cci, master) */
    uint8_t  wr_active[2][2];
    uint8_t  wr_buf[2][2][16];
    uint32_t wr_expected[2][2];
    uint32_t wr_got[2][2];

    /* AK7314 VCM state per CCI (0=Wide on CCI0 M1, 1=Tele on CCI1 M0) */
    uint8_t  vcm_mode[2];
    uint16_t vcm_dac[2];
    uint32_t vcm_dac_writes[2];

    /* OIS state per CCI (0=Wide BU24721, 1=Tele BU24721 or BU24618) */
    int      tele_is_bu24618;
    uint32_t ois_fw_ver[2];
    uint16_t ois_def_gain_x[2];
    uint16_t ois_def_gain_y[2];
    uint8_t  ois_mode_reg[2];
    uint8_t  ois_scene_filter_f18e[2];
    uint8_t  ois_scene_filter_f09a[2];
    uint8_t  ois_gyro_chan[2];
    int16_t  ois_gyro_off_x[2];
    int16_t  ois_gyro_off_y[2];
    int16_t  ois_drift_x[2];
    int16_t  ois_drift_y[2];
    uint16_t ois_gain_x_wr[2];
    uint16_t ois_gain_y_wr[2];
    uint8_t  ois_gyro_mode_2a[2];
    uint8_t  ois_gyro_ctrl_2c[2];
    uint8_t  ois_gyro_ctrl_2d[2];
    uint16_t ois_f1ca_wr[2];
    uint8_t  ois_f0aa_wr[2];
    uint16_t ois_bu24618_616c;
    uint8_t  ois_bu24618_post_boot;
    uint32_t ois_writes[2];
    uint32_t ois_flash_erase_attempts;

    /* BU24618 simulated SRAM & running firmware checksum */
    uint8_t  bu24618_dl_mode;
    uint8_t  bu24618_sram[MOCK_SRAM_SZ];
    uint32_t bu24618_sram_sum;
    uint32_t bu24618_sram_bytes;
    uint16_t bu24618_calib_wr[FUXI_OIS_BU24618_CALIB_WORDS];
    uint32_t bu24618_calib_wr_cnt;

    /* Hall FIFO (52B) & Raw Gyro (8B) readback buffers */
    uint8_t  hall_fifo[2][FUXI_OIS_HALL_BURST_BYTES];
    uint8_t  raw_gyro[2][8];

    /* IMX800 sensor-side OIS sync tracking */
    uint8_t  imx_sync_4110;
    uint8_t  imx_sync_3228;

    /* Sensor mode register log & S5K3K1 5 ms delay verification */
    uint32_t sensor_wr_cnt;
    uint32_t aon_wr_cnt;
    uint16_t last_vts_hi;
    uint16_t last_vts_lo;
    uint16_t last_s5k_vts;
    int      saw_s5k_6010_reset;
    uint32_t s5k_delay_after_6010_ms;
    int      saw_s5k_post_6010_reg;
    uint32_t total_msleep_ms;

    /* Simulated 12 KiB EEPROM per sensor (covers Header + Tele OIS 0x170E + Wide OIS 0x2B7E..0x2C49) */
    uint8_t  eeprom_mem[QCOM_CAM_SENSOR_COUNT][MOCK_EEPROM_SZ];
    int      eeprom_nack[QCOM_CAM_SENSOR_COUNT];

    /* Active CCI read staging (up to 64 words = 256 B) */
    uint32_t rd_words[2][2][64];
    uint32_t rd_level[2][2];
    uint32_t rd_pos[2][2];
} FocusMockBus;

static void put_be16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFU);
}

static void fill_eeprom_valid(uint8_t *mem, uint8_t mod_id,
                              uint16_t inf_dac, uint16_t macro_dac,
                              uint16_t rg_q10, uint16_t bg_q10, uint16_t gbgr_q10)
{
    memset(mem, 0, MOCK_EEPROM_SZ);
    /* Block 0: Module Info [0x00..0x24] */
    mem[0x00] = 0x01U;
    mem[0x01] = mod_id;
    mem[0x02] = 0x22U;
    mem[0x24] = qcom_cam_eeprom_checksum(mem, 0x01U, 0x23U);

    /* Block 1: AF Calibration [0x27..0x43] */
    if (macro_dac > inf_dac) {
        mem[0x27] = 0x01U;
        put_be16(mem + 0x2D, inf_dac);
        put_be16(mem + 0x31, macro_dac);
        mem[0x43] = qcom_cam_eeprom_checksum(mem, 0x28U, 0x42U);
    }

    /* Block 2: AWB Calibration [0x47..0x51] */
    mem[0x47] = 0x01U;
    put_be16(mem + 0x4B, rg_q10);
    put_be16(mem + 0x4D, bg_q10);
    put_be16(mem + 0x4F, gbgr_q10);
    mem[0x51] = qcom_cam_eeprom_checksum(mem, 0x48U, 0x50U);
}

static void fill_eeprom_ois_wide_semco(uint8_t *mem, int16_t off_x, int16_t off_y,
                                       uint16_t gain_x, uint16_t gain_y,
                                       const int16_t drift_x[9], const int16_t drift_y[9])
{
    mem[0x2BD1U] = 0x01U;
    put_be16(mem + 0x2BDDU, (uint16_t)off_x);
    put_be16(mem + 0x2BDFU, (uint16_t)off_y);
    put_be16(mem + 0x2BEBU, gain_x);
    put_be16(mem + 0x2BEDU, gain_y);
    mem[0x2C15U] = qcom_cam_eeprom_checksum(mem, 0x2BD2U, 0x2C14U);

    if (drift_x && drift_y) {
        mem[0x2C24U] = 0x01U;
        for (uint32_t i = 0U; i < 9U; i++) {
            put_be16(mem + 0x2C25U + i * 2U, (uint16_t)drift_x[i]);
            put_be16(mem + 0x2C37U + i * 2U, (uint16_t)drift_y[i]);
        }
        mem[0x2C49U] = qcom_cam_eeprom_checksum(mem, 0x2C25U, 0x2C48U);
    }
}

static void fill_eeprom_ois_wide_sunny(uint8_t *mem, int16_t off_x, int16_t off_y)
{
    mem[0x2B7EU] = 0x01U;
    put_be16(mem + 0x2B93U, (uint16_t)off_x);
    put_be16(mem + 0x2B95U, (uint16_t)off_y);
    mem[0x2BC9U] = qcom_cam_eeprom_checksum(mem, 0x2B7FU, 0x2BC8U);
}

static void fill_eeprom_ois_tele(uint8_t *mem, int16_t off_x, int16_t off_y,
                                 uint16_t gain_x, uint16_t gain_y,
                                 const int16_t drift_x[9], const int16_t drift_y[9])
{
    mem[0x170EU] = 0x01U;
    /* Populate distinctive words across 19-word BU24618 calib block 0x1712..0x1737 */
    for (uint32_t w = 0U; w < FUXI_OIS_BU24618_CALIB_WORDS; w++) {
        put_be16(mem + 0x1712U + w * 2U, (uint16_t)(0xA100U + w));
    }
    put_be16(mem + 0x171AU, (uint16_t)off_x);
    put_be16(mem + 0x171CU, (uint16_t)off_y);
    put_be16(mem + 0x1728U, gain_x);
    put_be16(mem + 0x172AU, gain_y);
    mem[0x1752U] = qcom_cam_eeprom_checksum(mem, 0x170FU, 0x1751U);

    if (drift_x && drift_y) {
        mem[0x1761U] = 0x01U;
        for (uint32_t i = 0U; i < 9U; i++) {
            put_be16(mem + 0x1762U + i * 2U, (uint16_t)drift_x[i]);
            put_be16(mem + 0x1774U + i * 2U, (uint16_t)drift_y[i]);
        }
        mem[0x1786U] = qcom_cam_eeprom_checksum(mem, 0x1762U, 0x1785U);
    }
}

static void stage_read_bytes(FocusMockBus *b, uint32_t ci, uint32_t m, const uint8_t *src, uint32_t len)
{
    uint8_t raw[140];
    memset(raw, 0, sizeof(raw));
    /* Byte 0 is CCI dummy status byte */
    for (uint32_t i = 0U; i < len && i < 136U; i++) raw[1U + i] = src[i];
    const uint32_t nwords = (1U + len + 3U) / 4U;
    for (uint32_t w = 0U; w < nwords && w < 64U; w++) {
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

static void commit_i2c_write(FocusMockBus *b, uint32_t ci, uint32_t m, const uint8_t *bytes, uint32_t len)
{
    const uint8_t a7 = b->cur_addr7[ci][m];

    /* NEVER allow BU24721 flash slave 0x50 (8-bit 0xA0) on Wide CCI0 M1 or Tele CCI1 M0 */
    if (a7 == FUXI_OIS_FLASH_ADDR7 && ((ci == 0U && m == 1U) || (ci == 1U && m == 0U))) {
        b->ois_flash_erase_attempts++;
        return;
    }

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
        return;
    }

    if (a7 == FUXI_OIS_ROHM_ADDR7) {
        const uint32_t oi = (ci == 0U) ? 0U : 1U;
        if (len < 2U) return;
        const uint16_t reg = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
        b->cur_reg[ci][m] = reg;
        b->cur_reg_bytes[ci][m] = 2U;
        if (reg == 0xFF0FU || reg == 0x8000U) {
            b->ois_flash_erase_attempts++;
        }
        if (len < 3U) return;
        b->ois_writes[oi]++;

        /* BU24618 SRAM download & calibration handling on Tele (ci == 1) */
        if (oi == 1U && b->tele_is_bu24618) {
            if (reg == 0xF010U && len == 3U && bytes[2] == 0x00U) {
                b->bu24618_dl_mode = 1U;
                b->bu24618_sram_sum = 0U;
                b->bu24618_sram_bytes = 0U;
                memset(b->bu24618_sram, 0, sizeof(b->bu24618_sram));
                return;
            }
            if (reg == 0xF006U && len == 3U && bytes[2] == 0x00U) {
                b->bu24618_dl_mode = 0U;
                b->ois_bu24618_post_boot = 1U;
                return;
            }
            if (reg >= 0x1DC0U && reg <= 0x1DE4U && len == 4U && ((reg - 0x1DC0U) & 1U) == 0U) {
                const uint32_t widx = (uint32_t)(reg - 0x1DC0U) / 2U;
                if (widx < FUXI_OIS_BU24618_CALIB_WORDS) {
                    b->bu24618_calib_wr[widx] = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
                    b->bu24618_calib_wr_cnt++;
                }
                return;
            }
            if (b->bu24618_dl_mode && reg < MOCK_SRAM_SZ) {
                const uint32_t n = len - 2U;
                for (uint32_t k = 0U; k < n && (uint32_t)reg + k < MOCK_SRAM_SZ; k++) {
                    b->bu24618_sram[reg + k] = bytes[2U + k];
                    b->bu24618_sram_sum += (uint32_t)bytes[2U + k];
                    b->bu24618_sram_bytes++;
                }
                return;
            }
            if (reg == 0x6020U) b->ois_mode_reg[oi] = bytes[2];
            if (reg == 0x602AU) b->ois_gyro_mode_2a[oi] = bytes[2];
            if (reg == 0x602CU) b->ois_gyro_ctrl_2c[oi] = bytes[2];
            if (reg == 0x602DU) b->ois_gyro_ctrl_2d[oi] = bytes[2];
            if (reg == 0x616CU && len == 4U) {
                b->ois_bu24618_616c = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
            }
            return;
        }

        /* BU24721 registers */
        if (reg == 0xF020U) b->ois_mode_reg[oi] = bytes[2];
        if (reg == 0xF18EU) b->ois_scene_filter_f18e[oi] = bytes[2];
        if (reg == 0xF09AU) b->ois_scene_filter_f09a[oi] = bytes[2];
        if (reg == 0xF09CU) b->ois_gyro_chan[oi] = bytes[2];
        if (reg == 0xF09DU && len == 4U) {
            const int16_t v = (int16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
            if (b->ois_gyro_chan[oi] == 0U) b->ois_gyro_off_x[oi] = v;
            else                            b->ois_gyro_off_y[oi] = v;
        }
        if (reg == 0xF174U && len == 4U) b->ois_drift_x[oi] = (int16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0xF176U && len == 4U) b->ois_drift_y[oi] = (int16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0xF07AU && len == 4U) b->ois_gain_x_wr[oi] = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0xF07CU && len == 4U) b->ois_gain_y_wr[oi] = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0xF02AU) b->ois_gyro_mode_2a[oi] = bytes[2];
        if (reg == 0xF02CU) b->ois_gyro_ctrl_2c[oi] = bytes[2];
        if (reg == 0xF02DU) b->ois_gyro_ctrl_2d[oi] = bytes[2];
        if (reg == 0xF1CAU && len == 4U) b->ois_f1ca_wr[oi] = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0xF0AAU) b->ois_f0aa_wr[oi] = bytes[2];
        return;
    }

    if (mock_eeprom_sensor(ci, m, a7) >= 0) {
        if (len == 2U) {
            b->cur_reg[ci][m] = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
            b->cur_reg_bytes[ci][m] = 2U;
        }
        return;
    }

    /* Sensor register write */
    if (len < 2U) return;
    const uint16_t reg = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
    b->cur_reg[ci][m] = reg;
    if (ci == 1U && m == 1U && a7 == 0x18U) {
        b->aon_wr_cnt++;
    } else {
        b->sensor_wr_cnt++;
    }
    if (ci == 0U && m == 1U && a7 == 0x10U && len == 3U) {
        if (reg == 0x4110U) b->imx_sync_4110 = bytes[2];
        if (reg == 0x3228U) b->imx_sync_3228 = bytes[2];
        if (reg == 0x0340U) b->last_vts_hi = bytes[2];
        if (reg == 0x0341U) b->last_vts_lo = bytes[2];
    }
    if (ci == 1U && m == 0U && a7 == 0x2DU && len == 4U) {
        const uint16_t wval = (uint16_t)(((uint16_t)bytes[2] << 8) | bytes[3]);
        if (reg == 0x0340U) b->last_s5k_vts = wval;
        if (reg == 0x6010U && wval == 0x0001U) {
            b->saw_s5k_6010_reset = 1;
            b->s5k_delay_after_6010_ms = 0U;
            b->saw_s5k_post_6010_reg = 0;
        } else if (b->saw_s5k_6010_reset && !b->saw_s5k_post_6010_reg) {
            b->saw_s5k_post_6010_reg = 1;
        }
    }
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
            if (pos < 64U) b->rd_pos[ci][m]++;
            return (pos < 64U) ? b->rd_words[ci][m][pos] : 0U;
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

        /* Continue accumulating multi-word CCI2_OP_WRITE payload bytes */
        if (b->wr_active[ci][m]) {
            for (uint32_t byte_i = 0U; byte_i < 4U && b->wr_got[ci][m] < b->wr_expected[ci][m]; byte_i++) {
                b->wr_buf[ci][m][b->wr_got[ci][m]++] = (uint8_t)((val >> (byte_i * 8U)) & 0xFFU);
            }
            if (b->wr_got[ci][m] >= b->wr_expected[ci][m]) {
                b->wr_active[ci][m] = 0U;
                commit_i2c_write(b, ci, m, b->wr_buf[ci][m], b->wr_expected[ci][m]);
            }
            return;
        }

        const uint32_t op = val & 0xFU;
        if (op == CCI2_OP_SET_PARAM) {
            b->cur_addr7[ci][m] = (uint8_t)((val >> 4) & 0x7FU);
            return;
        }
        if (op == CCI2_OP_WRITE) {
            const uint32_t len = (val >> 4) & 0xFU;
            b->wr_expected[ci][m] = len;
            b->wr_got[ci][m] = 0U;
            for (uint32_t byte_i = 1U; byte_i < 4U && b->wr_got[ci][m] < len; byte_i++) {
                b->wr_buf[ci][m][b->wr_got[ci][m]++] = (uint8_t)((val >> (byte_i * 8U)) & 0xFFU);
            }
            if (b->wr_got[ci][m] >= len) {
                commit_i2c_write(b, ci, m, b->wr_buf[ci][m], len);
            } else {
                b->wr_active[ci][m] = 1U;
            }
            return;
        }
        if (op == CCI2_OP_READ) {
            const uint32_t len = (val >> 4) & 0xFFFU;
            const uint8_t a7 = b->cur_addr7[ci][m];
            const uint16_t reg = b->cur_reg[ci][m];
            uint8_t out[128];
            memset(out, 0, sizeof(out));

            if (a7 == FUXI_VCM_AK7314_ADDR7 && reg == 0x84U) {
                const uint32_t vi = (ci == 0U) ? 0U : 1U;
                const uint16_t raw = (uint16_t)((b->vcm_dac[vi] & 0x3FFU) << 6);
                put_be16(out, raw);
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
                } else if (reg == 0xF008U && oi == 1U && b->tele_is_bu24618) {
                    /* Return REAL byte-sum of uploaded BU24618 SRAM bytes! */
                    const uint32_t cs = b->bu24618_sram_sum;
                    out[0] = (uint8_t)(cs >> 24);
                    out[1] = (uint8_t)(cs >> 16);
                    out[2] = (uint8_t)(cs >> 8);
                    out[3] = (uint8_t)(cs & 0xFFU);
                } else if (reg == 0xF07AU) {
                    put_be16(out, b->ois_def_gain_x[oi]);
                } else if (reg == 0xF07CU) {
                    put_be16(out, b->ois_def_gain_y[oi]);
                } else if ((reg == 0xF200U || reg == 0x6200U) && len == FUXI_OIS_HALL_BURST_BYTES) {
                    memcpy(out, b->hall_fifo[oi], FUXI_OIS_HALL_BURST_BYTES);
                } else if (reg == 0xF0E0U && len == 8U) {
                    memcpy(out, b->raw_gyro[oi], 8U);
                }
                stage_read_bytes(b, ci, m, out, len);
            } else {
                const int sid = mock_eeprom_sensor(ci, m, a7);
                if (sid >= 0) {
                    for (uint32_t i = 0U; i < len && (uint32_t)reg + i < MOCK_EEPROM_SZ; i++) {
                        out[i] = b->eeprom_mem[sid][reg + i];
                    }
                    stage_read_bytes(b, ci, m, out, len);
                }
            }
            return;
        }
    }
}

static void mock_ud(void *ctx, uint32_t us) { (void)ctx; (void)us; }
static void mock_ms(void *ctx, uint32_t ms)
{
    FocusMockBus *b = (FocusMockBus *)ctx;
    b->total_msleep_ms += ms;
    if (b->saw_s5k_6010_reset && !b->saw_s5k_post_6010_reg) {
        b->s5k_delay_after_6010_ms += ms;
    }
}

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
    FocusMockBus *bus = (FocusMockBus *)calloc(1U, sizeof(*bus));
    assert(bus != NULL);
    const QcomCamOps ops = { bus, bus_rd, bus_wr, mock_ud, mock_ms, NULL, NULL, NULL, NULL };

    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_MAIN) == 1);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_TELE) == 1);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_REAR_ULTRA) == 0);
    assert(qcom_cam_sensor_has_vcm(QCOM_CAM_FRONT) == 0);

    assert(qcom_cam_vcm_init(&ops, QCOM_CAM_REAR_MAIN) == 0U);
    assert(bus->vcm_mode[0] == 0x00U);
    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_MAIN, 512U) == 0U);
    assert(bus->vcm_dac[0] == 512U);
    uint16_t hall = 0U;
    assert(qcom_cam_vcm_read_hall(&ops, QCOM_CAM_REAR_MAIN, &hall) == 0U);
    assert(hall == 512U);

    bus->vcm_dac_writes[0] = 0U;
    assert(qcom_cam_vcm_step_to(&ops, QCOM_CAM_REAR_MAIN, 100U, 600U) == 0U);
    assert(bus->vcm_dac[0] == 600U && bus->vcm_dac_writes[0] >= 8U);

    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_TELE, 2000U) == 0U);
    assert(bus->vcm_dac[1] == 1023U);

    assert(qcom_cam_vcm_standby(&ops, QCOM_CAM_REAR_MAIN) == 0U);
    assert(bus->vcm_mode[0] == 0x40U);

    assert(qcom_cam_vcm_init(&ops, QCOM_CAM_FRONT) == CCI2_ERR_BAD_ARG);
    assert(qcom_cam_vcm_set_dac(&ops, QCOM_CAM_REAR_ULTRA, 400U) == CCI2_ERR_BAD_ARG);
    free(bus);
}

static void test_ois_all_4_variants_and_eis(void)
{
    /* 0. Verify OS3.0.310.0 camera.ko 4-entry BU24721 FW LUT */
    assert(qcom_cam_ois_fw_version_known(FUXI_OIS_FW_WIDE_SEMCO)    == 1U);
    assert(qcom_cam_ois_fw_version_known(FUXI_OIS_FW_TELE_SEMCO)    == 2U);
    assert(qcom_cam_ois_fw_version_known(FUXI_OIS_FW_FLAG3)         == 3U);
    assert(qcom_cam_ois_fw_version_known(FUXI_OIS_FW_WIDE_SUNNY_II) == 4U);
    assert(qcom_cam_ois_fw_version_known(0x12345678U)               == 0U);

    FocusMockBus *bus = (FocusMockBus *)calloc(1U, sizeof(*bus));
    assert(bus != NULL);
    const QcomCamOps ops = { bus, bus_rd, bus_wr, mock_ud, mock_ms, NULL, NULL, NULL, NULL };

    const int16_t wide_dx[9] = { -120, -90, -60, -30,   0,  30,  60,  90, 120 };
    const int16_t wide_dy[9] = {   80,  60,  40,  20,   0, -20, -40, -60, -80 };
    const int16_t tele_dx[9] = { -200, -150, -100, -50, 0,  50, 100, 150, 200 };
    const int16_t tele_dy[9] = {  100,   75,   50,  25, 0, -25, -50, -75,-100 };

    /* =====================================================================
     * Variant 1: Wide Semco (0x51, module_id 0x6C, BU24721, FW 0x1A8F025B)
     * ===================================================================== */
    bus->ois_fw_ver[0]     = FUXI_OIS_FW_WIDE_SEMCO;
    bus->ois_def_gain_x[0] = 0x1410U;
    bus->ois_def_gain_y[0] = 0x1750U;
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_MAIN], FUXI_MOD_ID_WIDE_SEMCO,
                      220U, 780U, 510U, 620U, 1020U);
    fill_eeprom_ois_wide_semco(bus->eeprom_mem[QCOM_CAM_REAR_MAIN], -42, 137,
                               0x1420U, 0x1760U, wide_dx, wide_dy);

    QcomCamEepromCal cal;
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_MAIN, &cal) == 0U);
    assert(cal.module_valid == 1U && cal.module_id == FUXI_MOD_ID_WIDE_SEMCO);
    assert(qcom_cam_eeprom_read_ois_cal(&ops, QCOM_CAM_REAR_MAIN, cal.module_id, &cal.ois_cal) == 0U);
    assert(cal.ois_cal.valid == 1U && cal.ois_cal.gain_valid == 1U && cal.ois_cal.drift_valid == 1U);
    assert(cal.ois_cal.variant == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO);
    assert(cal.ois_cal.gyro_offset_x == -42 && cal.ois_cal.gyro_offset_y == 137);
    assert(cal.ois_cal.gyro_gain_x == 0x1420U && cal.ois_cal.gyro_gain_y == 0x1760U);
    assert(cal.ois_cal.drift_x[0] == -120 && cal.ois_cal.drift_x[8] == 120);
    assert(cal.ois_cal.drift_y[0] == 80   && cal.ois_cal.drift_y[8] == -80);

    QcomCamOisInfo info;
    assert(qcom_cam_ois_init(&ops, QCOM_CAM_REAR_MAIN, &cal, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24721 && info.variant == QCOM_CAM_OIS_VARIANT_WIDE_SEMCO);
    assert(info.mode == QCOM_CAM_OIS_MODE_CENTER && info.fw_known == 1U && info.cal_applied == 1U);
    assert(info.fw_version == FUXI_OIS_FW_WIDE_SEMCO);
    assert(info.default_gain_x == 0x1410U && info.default_gain_y == 0x1750U);
    assert(bus->ois_gyro_off_x[0] == -42 && bus->ois_gyro_off_y[0] == 137);
    assert(bus->ois_f1ca_wr[0] == 0x3666U && bus->ois_f0aa_wr[0] == 0x0FU);
    assert(bus->ois_mode_reg[0] == 0x01U);
    assert(bus->imx_sync_4110 == 0x2CU && bus->imx_sync_3228 == 0x02U);
    assert(bus->ois_flash_erase_attempts == 0U);

    /* Active STILL (sceneFilterOff + enableOIS), MOVIE (enableOIS + sceneFilterOn + sceneRangeOn), OFF (+ syncOff) */
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_MAIN, &info, QCOM_CAM_OIS_MODE_STILL) == 0U);
    assert(info.mode == QCOM_CAM_OIS_MODE_STILL && bus->ois_mode_reg[0] == 0x02U);
    assert(bus->ois_scene_filter_f18e[0] == 0x79U && bus->ois_scene_filter_f09a[0] == 0x00U);
    assert(bus->ois_gain_x_wr[0] == 0x1400U && bus->ois_gain_y_wr[0] == 0x1780U);

    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_MAIN, &info, QCOM_CAM_OIS_MODE_MOVIE) == 0U);
    assert(info.mode == QCOM_CAM_OIS_MODE_MOVIE && bus->ois_mode_reg[0] == 0x02U);
    assert(bus->ois_scene_filter_f18e[0] == 0x00U && bus->ois_scene_filter_f09a[0] == 0x01U);

    /* 9-step AF-DAC drift interpolation (breakpoints [64,128,256,384,512,640,768,896,960]) */
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_MAIN, &info, &cal, 0U) == 0U);
    assert(bus->ois_drift_x[0] == -120 && bus->ois_drift_y[0] == 80);
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_MAIN, &info, &cal, 192U) == 0U);
    assert(bus->ois_drift_x[0] == -75 && bus->ois_drift_y[0] == 50); /* Midpoint of [128..256] */
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_MAIN, &info, &cal, 512U) == 0U);
    assert(bus->ois_drift_x[0] == 0 && bus->ois_drift_y[0] == 0);
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_MAIN, &info, &cal, 1023U) == 0U);
    assert(bus->ois_drift_x[0] == 120 && bus->ois_drift_y[0] == -80);

    /* Shared-gyro Master / Slave role switching */
    assert(qcom_cam_ois_set_gyro_role(&ops, QCOM_CAM_REAR_MAIN, &info, 1) == 0U);
    assert(info.gyro_is_master == 1U && bus->ois_gyro_mode_2a[0] == 0x00U);
    assert(bus->ois_gyro_ctrl_2c[0] == 0x40U && bus->ois_gyro_ctrl_2d[0] == 0xC1U);
    assert(qcom_cam_ois_set_gyro_role(&ops, QCOM_CAM_REAR_MAIN, &info, 0) == 0U);
    assert(info.gyro_is_master == 0U && bus->ois_gyro_mode_2a[0] == 0x04U);

    /* 509 Hz Hall FIFO 52B burst readback (0xF200) & QTimer reconstruction + eis15_sw + Raw Gyro (0xF0E0) */
    uint8_t *hf = bus->hall_fifo[0];
    memset(hf, 0, FUXI_OIS_HALL_BURST_BYTES);
    hf[0] = 0x04U; /* 4 samples */
    put_be16(hf + 1U,  (uint16_t)(int16_t)-100); put_be16(hf + 3U,  (uint16_t)(int16_t)200);
    put_be16(hf + 5U,  (uint16_t)(int16_t)-50);  put_be16(hf + 7U,  (uint16_t)(int16_t)100);
    put_be16(hf + 9U,  (uint16_t)(int16_t)25);   put_be16(hf + 11U, (uint16_t)(int16_t)-50);
    put_be16(hf + 13U, (uint16_t)(int16_t)300);  put_be16(hf + 15U, (uint16_t)(int16_t)-400);
    put_be16(hf + 17U, 40U); /* age_ticks = 40 <= 112 -> age_ns = 40 * 17667 = 706680 ns */

    QcomCamOisHallBatch hb;
    const uint64_t qtime0 = 1000000000ULL;
    assert(qcom_cam_ois_read_hall_samples(&ops, QCOM_CAM_REAR_MAIN, info.chip, qtime0, &hb) == 0U);
    assert(hb.count == 4U && hb.age_ticks == 40U);
    assert(hb.latest_ts_ns == qtime0 - 40ULL * FUXI_OIS_TICK_NS);
    assert(hb.samples[0].hall_x == -100 && hb.samples[0].hall_y == 200);
    assert(hb.samples[3].hall_x ==  300 && hb.samples[3].hall_y == -400);
    assert(hb.samples[3].timestamp_ns == hb.latest_ts_ns);
    assert(hb.samples[2].timestamp_ns == hb.samples[3].timestamp_ns - FUXI_OIS_SAMPLE_PERIOD_NS);
    assert(hb.samples[0].timestamp_ns == hb.latest_ts_ns - 3ULL * FUXI_OIS_SAMPLE_PERIOD_NS);

    /* Verify age_ticks > 112 clamped to 0 and monotonic jitter smoothing against prev_last_ts_ns */
    put_be16(hf + 17U, 200U); /* > 112 -> clamped to 0 */
    assert(qcom_cam_ois_parse_hall_packet(hf, FUXI_OIS_HALL_BURST_BYTES, qtime0, 0ULL, &hb) == 0);
    assert(hb.latest_ts_ns == qtime0);
    const uint64_t prev_ts = qtime0 - 500000ULL;
    assert(qcom_cam_ois_parse_hall_packet(hf, FUXI_OIS_HALL_BURST_BYTES, qtime0, prev_ts, &hb) == 0);
    assert(hb.samples[0].timestamp_ns > prev_ts);
    for (uint32_t k = 1U; k < hb.count; k++) {
        assert(hb.samples[k].timestamp_ns > hb.samples[k - 1U].timestamp_ns);
    }

    /* Verify eis15_sw Wide & Tele QTimer SOF offsets & Q16 Hall transform scales */
    const QcomCamOisEisParams *ep_w = qcom_cam_ois_eis_params(QCOM_CAM_REAR_MAIN);
    const QcomCamOisEisParams *ep_t = qcom_cam_ois_eis_params(QCOM_CAM_REAR_TELE);
    assert(ep_w && ep_t && qcom_cam_ois_eis_params(QCOM_CAM_FRONT) == NULL);
    assert(ep_w->ois_freq_hz == 509U && ep_w->ois_sof_offset_ns == -1513000);
    assert(ep_w->hall_x_scale_q16 == -888 && ep_w->hall_y_scale_q16 == -909);
    assert(ep_t->ois_freq_hz == 509U && ep_t->ois_sof_offset_ns == -374000);
    assert(ep_t->hall_x_scale_q16 == 2544 && ep_t->hall_y_scale_q16 == -2666);
    int32_t sx_q16 = 0, sy_q16 = 0;
    qcom_cam_ois_hall_to_shift_q16(QCOM_CAM_REAR_MAIN, 100, -50, &sx_q16, &sy_q16);
    assert(sx_q16 == -88800 && sy_q16 == 45450);

    /* Raw 8B gyro readback (0xF0E0) */
    put_be16(bus->raw_gyro[0] + 0U, (uint16_t)(int16_t)-321);
    put_be16(bus->raw_gyro[0] + 2U, (uint16_t)(int16_t)654);
    put_be16(bus->raw_gyro[0] + 4U, (uint16_t)(int16_t)-12);
    put_be16(bus->raw_gyro[0] + 6U, 0x0001U);
    QcomCamOisRawGyro rg;
    assert(qcom_cam_ois_read_raw_gyro(&ops, QCOM_CAM_REAR_MAIN, info.chip, &rg) == 0U);
    assert(rg.x == -321 && rg.y == 654 && rg.z == -12 && rg.status == 1);

    /* OIS OFF clears drift, enters center hold (0xF020=1), and runs IMX800 oisSyncOffSettings */
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_MAIN, &info, QCOM_CAM_OIS_MODE_OFF) == 0U);
    assert(info.mode == QCOM_CAM_OIS_MODE_OFF && bus->ois_mode_reg[0] == 0x01U);
    assert(bus->ois_drift_x[0] == 0 && bus->ois_drift_y[0] == 0);
    assert(bus->imx_sync_4110 == 0x01U && bus->imx_sync_3228 == 0x00U);

    /* Reject out-of-range gyro offset (|off| > 250) */
    fill_eeprom_ois_wide_semco(bus->eeprom_mem[QCOM_CAM_REAR_MAIN], 300, 10, 0x1400U, 0x1700U, NULL, NULL);
    QcomCamOisCal bad_cal;
    assert(qcom_cam_eeprom_read_ois_cal(&ops, QCOM_CAM_REAR_MAIN, FUXI_MOD_ID_WIDE_SEMCO, &bad_cal) == 0U);
    assert(bad_cal.valid == 0U);

    /* =====================================================================
     * Variant 2: Wide Sunny II (0x51, module_id 0x6F, BU24721_2, FW 0x1A940043)
     * ===================================================================== */
    bus->ois_fw_ver[0] = FUXI_OIS_FW_WIDE_SUNNY_II;
    bus->ois_f1ca_wr[0] = 0U;
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_MAIN], FUXI_MOD_ID_WIDE_SUNNY_II,
                      210U, 790U, 520U, 610U, 1024U);
    fill_eeprom_ois_wide_sunny(bus->eeprom_mem[QCOM_CAM_REAR_MAIN], 85, -190);
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_MAIN, &cal) == 0U);
    assert(cal.module_id == FUXI_MOD_ID_WIDE_SUNNY_II);
    assert(qcom_cam_eeprom_read_ois_cal(&ops, QCOM_CAM_REAR_MAIN, cal.module_id, &cal.ois_cal) == 0U);
    assert(cal.ois_cal.valid == 1U && cal.ois_cal.variant == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II);
    assert(cal.ois_cal.gyro_offset_x == 85 && cal.ois_cal.gyro_offset_y == -190);
    assert(cal.ois_cal.gain_valid == 0U && cal.ois_cal.drift_valid == 0U);

    assert(qcom_cam_ois_init(&ops, QCOM_CAM_REAR_MAIN, &cal, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24721 && info.variant == QCOM_CAM_OIS_VARIANT_WIDE_SUNNY_II);
    assert(info.fw_version == FUXI_OIS_FW_WIDE_SUNNY_II && info.fw_known == 1U && info.cal_applied == 1U);
    assert(bus->ois_gyro_off_x[0] == 85 && bus->ois_gyro_off_y[0] == -190);
    assert(bus->ois_f1ca_wr[0] == 0U); /* Sunny II oisfwinit does not write 0xF1CA */
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_MAIN, &info, &cal, 512U) == 0U);
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_MAIN, &info, QCOM_CAM_OIS_MODE_MOVIE) == 0U);
    assert(bus->ois_scene_filter_f18e[0] == 0x00U && bus->ois_scene_filter_f09a[0] == 0x01U);
    assert(bus->ois_flash_erase_attempts == 0U);

    /* =====================================================================
     * Variant 3: Tele Semco (0x54, module_id 0x6B, BU24721, FW 0x1A930253)
     * ===================================================================== */
    bus->tele_is_bu24618 = 0;
    bus->ois_fw_ver[1]   = FUXI_OIS_FW_TELE_SEMCO;
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_TELE], FUXI_MOD_ID_TELE_SEMCO,
                      260U, 840U, 540U, 640U, 1018U);
    fill_eeprom_ois_tele(bus->eeprom_mem[QCOM_CAM_REAR_TELE], -18, 77,
                         0x1430U, 0x1790U, tele_dx, tele_dy);
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_TELE, &cal) == 0U);
    assert(cal.module_id == FUXI_MOD_ID_TELE_SEMCO);
    assert(qcom_cam_eeprom_read_ois_cal(&ops, QCOM_CAM_REAR_TELE, cal.module_id, &cal.ois_cal) == 0U);
    assert(cal.ois_cal.valid == 1U && cal.ois_cal.gain_valid == 1U &&
           cal.ois_cal.drift_valid == 1U && cal.ois_cal.bu24618_valid == 1U);
    assert(cal.ois_cal.gyro_offset_x == -18 && cal.ois_cal.gyro_offset_y == 77);
    assert(qcom_cam_ois_init(&ops, QCOM_CAM_REAR_TELE, &cal, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24721 && info.variant == QCOM_CAM_OIS_VARIANT_TELE_SEMCO);
    assert(info.fw_version == FUXI_OIS_FW_TELE_SEMCO && info.fw_known == 1U && info.cal_applied == 1U);
    assert(bus->ois_f1ca_wr[1] == 0x4000U);
    assert(bus->ois_gyro_off_x[1] == -18 && bus->ois_gyro_off_y[1] == 77);
    assert(qcom_cam_ois_apply_af_drift(&ops, QCOM_CAM_REAR_TELE, &info, &cal, 384U) == 0U);
    assert(bus->ois_drift_x[1] == -50 && bus->ois_drift_y[1] == 25);
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_TELE, &info, QCOM_CAM_OIS_MODE_MOVIE) == 0U);
    assert(bus->ois_mode_reg[1] == 0x02U);
    assert(bus->ois_flash_erase_attempts == 0U);

    /* =====================================================================
     * Variant 4: Tele II BU24618 (0x54, module_id 0x72, SRAM 6556B + 0x0006CEBF)
     * ===================================================================== */
    bus->tele_is_bu24618 = 1;
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_TELE], FUXI_MOD_ID_TELE_SEMCO_II,
                      250U, 830U, 535U, 635U, 1020U);
    fill_eeprom_ois_tele(bus->eeprom_mem[QCOM_CAM_REAR_TELE], 12, -34,
                         0x1380U, 0x1680U, tele_dx, tele_dy);
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_TELE, &cal) == 0U);
    assert(cal.module_id == FUXI_MOD_ID_TELE_SEMCO_II);
    assert(qcom_cam_eeprom_read_ois_cal(&ops, QCOM_CAM_REAR_TELE, cal.module_id, &cal.ois_cal) == 0U);
    assert(cal.ois_cal.variant == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II);
    assert(cal.ois_cal.bu24618_valid == 1U);
    assert(cal.ois_cal.bu24618_words[4] == (uint16_t)(int16_t)12);   /* 0x171A -> 0x1DC8 */
    assert(cal.ois_cal.bu24618_words[5] == (uint16_t)(int16_t)-34);  /* 0x171C -> 0x1DCA */
    assert(cal.ois_cal.bu24618_words[11] == 0x1380U);                /* 0x1728 -> 0x1DD6 */
    assert(cal.ois_cal.bu24618_words[12] == 0x1680U);                /* 0x172A -> 0x1DD8 */

    assert(qcom_cam_ois_init(&ops, QCOM_CAM_REAR_TELE, &cal, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24618 && info.variant == QCOM_CAM_OIS_VARIANT_TELE_BU24618_II);
    assert(info.mode == QCOM_CAM_OIS_MODE_CENTER && info.fw_version == FUXI_OIS_FW_BU24618_CSUM);
    assert(info.fw_known == 1U && info.cal_applied == 1U);
    /* Verify EXACT 6,556 bytes uploaded and REAL checksum 0x0006CEBF achieved! */
    assert(bus->bu24618_sram_bytes == 4892U + 640U + 1024U);
    assert(bus->bu24618_sram_sum == FUXI_OIS_FW_BU24618_CSUM);
    assert(bus->bu24618_calib_wr_cnt == FUXI_OIS_BU24618_CALIB_WORDS);
    assert(bus->bu24618_calib_wr[0] == 0xA100U && bus->bu24618_calib_wr[18] == 0xA112U);
    assert(bus->bu24618_calib_wr[4] == (uint16_t)(int16_t)12);
    assert(bus->ois_bu24618_post_boot == 1U && bus->ois_mode_reg[1] == 0x01U);

    /* BU24618 modes, shared gyro Master -> Slave transition, and 0x6200 52B Hall read */
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_TELE, &info, QCOM_CAM_OIS_MODE_CENTER) == 0U);
    assert(bus->ois_bu24618_616c == 0x0780U);
    assert(qcom_cam_ois_set_mode_info(&ops, QCOM_CAM_REAR_TELE, &info, QCOM_CAM_OIS_MODE_STILL) == 0U);
    assert(bus->ois_mode_reg[1] == 0x02U);
    assert(qcom_cam_ois_set_gyro_role(&ops, QCOM_CAM_REAR_TELE, &info, 1) == 0U);
    assert(info.gyro_is_master == 1U && bus->ois_gyro_ctrl_2c[1] == 0x40U && bus->ois_gyro_ctrl_2d[1] == 0xC1U);
    assert(qcom_cam_ois_set_gyro_role(&ops, QCOM_CAM_REAR_TELE, &info, 0) == 0U);
    assert(info.gyro_is_master == 0U && bus->ois_gyro_mode_2a[1] == 0x04U);

    uint8_t *hf_t = bus->hall_fifo[1];
    memset(hf_t, 0, FUXI_OIS_HALL_BURST_BYTES);
    hf_t[0] = 0x02U;
    put_be16(hf_t + 1U, 150U); put_be16(hf_t + 3U, (uint16_t)(int16_t)-250);
    put_be16(hf_t + 5U, 175U); put_be16(hf_t + 7U, (uint16_t)(int16_t)-225);
    put_be16(hf_t + 9U, 10U);
    assert(qcom_cam_ois_read_hall_samples(&ops, QCOM_CAM_REAR_TELE, info.chip, 2000000000ULL, &hb) == 0U);
    assert(hb.count == 2U && hb.samples[0].hall_x == 150 && hb.samples[1].hall_y == -225);
    assert(hb.latest_ts_ns == 2000000000ULL - 10ULL * FUXI_OIS_TICK_NS);

    /* Backward-compatible qcom_cam_ois_init_center() fallback on BU24618 without EEPROM */
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_REAR_TELE, &info) == 0U);
    assert(info.chip == QCOM_CAM_OIS_BU24618 && info.mode == QCOM_CAM_OIS_MODE_CENTER);
    assert(bus->ois_flash_erase_attempts == 0U);

    /* Fixed-lens sensors have no OIS */
    assert(qcom_cam_ois_init_center(&ops, QCOM_CAM_FRONT, &info) == CCI2_ERR_BAD_ARG);
    assert(info.chip == QCOM_CAM_OIS_NONE);
    free(bus);
}

static void test_eeprom_parse_and_read(void)
{
    FocusMockBus *bus = (FocusMockBus *)calloc(1U, sizeof(*bus));
    assert(bus != NULL);
    const QcomCamOps ops = { bus, bus_rd, bus_wr, mock_ud, mock_ms, NULL, NULL, NULL, NULL };

    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_MAIN],  FUXI_MOD_ID_WIDE_SEMCO, 220U, 780U, 510U, 620U, 1020U);
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_TELE],  FUXI_MOD_ID_TELE_SEMCO, 260U, 840U, 540U, 640U, 1018U);
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_REAR_ULTRA], 0x07U, 0U, 0U, 570U, 660U, 1024U);
    fill_eeprom_valid(bus->eeprom_mem[QCOM_CAM_FRONT],      0x01U, 0U, 0U, 600U, 650U, 1024U);

    QcomCamEepromCal cal;
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_MAIN, &cal) == 0U);
    assert(cal.present == 1U && cal.module_valid == 1U && cal.af_valid == 1U && cal.awb_valid == 1U);
    assert(cal.module_id == FUXI_MOD_ID_WIDE_SEMCO);
    assert(cal.af_inf_dac == 220U && cal.af_macro_dac == 780U && cal.af_hyperfocal_dac == 332U);
    assert(cal.awb_rg_q10 == 510U && cal.awb_bg_q10 == 620U && cal.awb_gbgr_q10 == 1020U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_TELE, &cal) == 0U);
    assert(cal.af_valid == 1U && cal.af_inf_dac == 260U && cal.af_macro_dac == 840U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_REAR_ULTRA, &cal) == 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 1U && cal.awb_rg_q10 == 570U);

    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_FRONT, &cal) == 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 1U && cal.awb_rg_q10 == 600U);

    uint8_t bad[FUXI_EEPROM_HDR_BYTES];
    memcpy(bad, bus->eeprom_mem[QCOM_CAM_REAR_MAIN], sizeof(bad));
    bad[0x43] ^= 0x55U;
    assert(qcom_cam_eeprom_parse(QCOM_CAM_REAR_MAIN, bad, sizeof(bad), &cal) == 0);
    assert(cal.af_valid == 0U && cal.af_inf_dac == FUXI_VCM_DEFAULT_INF_DAC && cal.awb_valid == 1U);

    bus->eeprom_nack[QCOM_CAM_FRONT] = 1;
    assert(qcom_cam_eeprom_read(&ops, QCOM_CAM_FRONT, &cal) != 0U);
    assert(cal.af_valid == 0U && cal.awb_valid == 0U && cal.awb_rg_q10 == 1024U);
    free(bus);
}

static void test_cdaf_convergence(void)
{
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

    int moved = 0;
    for (uint32_t k = 0U; k < 4U; k++) {
        moved |= qcom_cam_af_step(&af, af.locked_score / 4ULL, &next_dac);
    }
    assert(moved == 1 && af.phase == QCOM_CAM_AF_COARSE_SWEEP);

    assert(qcom_cam_af_set_manual(&af, 640U) == 640U);
    assert(af.phase == QCOM_CAM_AF_MANUAL && af.auto_enabled == 0U && af.cur_dac == 640U);
    assert(qcom_cam_af_step(&af, 10ULL, &next_dac) == 0);
}

static void test_all_27_official_modes_and_fixes(void)
{
    /* 1. Verify the 2 sensor audit fixes: S5K3K1 link_freq 748.8 MHz & OV32C 843.2 MHz / margin 12 */
    const QcomCamSensorDesc *s5k = qcom_cam_sensor_desc(QCOM_CAM_REAR_TELE);
    const QcomCamSensorDesc *ov32 = qcom_cam_sensor_desc(QCOM_CAM_FRONT);
    assert(s5k->link_freq_hz == 748800000ULL);
    assert(ov32->link_freq_hz == 843200000ULL && ov32->exposure_margin == 12U);

    /* 2. Verify all 4 sensors x 4 core modes (0..3) remain 100% backward-compatible */
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        for (uint32_t m = 0U; m < QCOM_CAM_CORE_MODE_COUNT; m++) {
            const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc((QcomCamSensorId)s, (QcomCamModeId)m);
            assert(md != NULL);
            assert(md->raw_width >= 1280U && md->raw_height >= 720U);
            assert((md->raw_stride & 15U) == 0U);
            assert(md->raw_stride >= ((md->raw_width + 3U) / 4U) * 5U);
            assert(md->raw_bytes == md->raw_stride * md->raw_height);
            assert(md->raw_bytes <= QCOM_CAM_MAX_RAW_BYTES);
            assert(md->settle_cnt >= 19U && md->settle_cnt <= 35U);
            assert(md->max_fps == 30U || md->max_fps == 60U);
            assert(md->pixel_clk_hz > 0ULL && md->raw_dt == CSID780_DT_RAW10);
            assert(md->mount_roll_deg == ((s == QCOM_CAM_FRONT) ? 270U : 90U));
            assert(md->front_mirror == ((s == QCOM_CAM_FRONT) ? 1U : 0U));
        }
    }

    /* 3. Verify ALL 27 official Xiaomi OS3.0.310.0 modes across all 4 sensors */
    assert(qcom_cam_sensor_official_mode_count(QCOM_CAM_REAR_MAIN)  == 14U);
    assert(qcom_cam_sensor_official_mode_count(QCOM_CAM_REAR_ULTRA) ==  4U);
    assert(qcom_cam_sensor_official_mode_count(QCOM_CAM_REAR_TELE)  ==  4U);
    assert(qcom_cam_sensor_official_mode_count(QCOM_CAM_FRONT)      ==  5U);
    assert(qcom_cam_sensor_official_mode_count(QCOM_CAM_SENSOR_COUNT) == 0U);

    FocusMockBus *bus = (FocusMockBus *)calloc(1U, sizeof(*bus));
    assert(bus != NULL);
    const QcomCamOps ops = { bus, bus_rd, bus_wr, mock_ud, mock_ms, NULL, NULL, NULL, NULL };

    uint32_t total_official = 0U;
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        const uint32_t n = qcom_cam_sensor_official_mode_count((QcomCamSensorId)s);
        assert(qcom_cam_sensor_official_mode_desc((QcomCamSensorId)s, n) == NULL);
        for (uint32_t mi = 0U; mi < n; mi++) {
            const QcomCamSensorModeDesc *md = qcom_cam_sensor_official_mode_desc((QcomCamSensorId)s, mi);
            assert(md != NULL);
            assert(md->official_mode_idx == mi);
            assert(md->raw_width > 0U && md->raw_height > 0U);
            assert((md->raw_stride & 15U) == 0U);
            assert(md->raw_bytes == md->raw_stride * md->raw_height);
            assert(md->raw_bytes <= QCOM_CAM_MAX_FULL_RAW_BYTES);
            assert(md->pixel_clk_hz > 0ULL && md->op_pixel_clk_hz > 0ULL && md->link_freq_hz > 0ULL);
            assert(md->hdr_exp_count >= 1U && md->hdr_exp_count <= 3U);
            assert(md->raw_dt == CSID780_DT_RAW10 || md->raw_dt == CSID780_DT_RAW8);

            uint32_t dcnt = 0U;
            const QcomCamSensorReg *dregs = qcom_cam_sensor_official_mode_delta_regs((QcomCamSensorId)s, mi, &dcnt);
            assert(dregs != NULL);

            /* Exercise programming EVERY ONE of the 27 official modes! */
            bus->saw_s5k_6010_reset = 0;
            bus->s5k_delay_after_6010_ms = 0U;
            bus->saw_s5k_post_6010_reg = 0;
            bus->aon_wr_cnt = 0U;
            uint32_t ok = 0U, err = 0U;
            assert(qcom_cam_sensor_start_official_mode(&ops, (QcomCamSensorId)s, mi, 0U, &ok, &err) == 0U);
            assert(err == 0U && ok > 0U);

            if (s == QCOM_CAM_REAR_TELE) {
                /* Verify mandatory 5 ms delay immediately after init_regs[3] (0x6010 = 1)! */
                assert(bus->saw_s5k_6010_reset == 1 && bus->saw_s5k_post_6010_reg == 1);
                assert(bus->s5k_delay_after_6010_ms == 5U);
                assert(md->link_freq_hz == 748800000ULL && md->op_pixel_clk_hz == 599040000ULL);
                assert(md->pd_vc == 1U && md->pd_dt == 0x2BU && md->pd_width > 0U);
                assert(ok == 309U + 145U + dcnt);
            } else if (s == QCOM_CAM_FRONT && mi == 4U) {
                /* OV32C M04 AON mode writes 164 regs to AON slave 0x18 (RAW8 DT 0x2A, 1-lane) */
                assert(md->is_aon_mode == 1U && md->raw_dt == CSID780_DT_RAW8 && md->csi_lanes == 1U);
                assert(md->raw_width == 816U && md->raw_height == 612U && md->settle_cnt == 88U);
                assert(ok == 164U && bus->aon_wr_cnt >= 166U);
            } else if (s == QCOM_CAM_FRONT) {
                assert(md->link_freq_hz == 843200000ULL && md->op_pixel_clk_hz == 674560000ULL);
                assert(ok == 1614U + 71U + dcnt);
            } else if (s == QCOM_CAM_REAR_ULTRA) {
                assert(ok == 129U + 52U + dcnt);
            } else if (s == QCOM_CAM_REAR_MAIN) {
                const uint32_t base_n = (mi >= 8U && mi <= 12U) ? 133U : 135U;
                assert(ok == 167U + base_n + dcnt);
            }
            total_official++;
        }
    }
    assert(total_official == FUXI_TOTAL_OFFICIAL_MODE_COUNT);

    /* 4. Spot-check key extended QcomCamModeId modes (50MP, 8K30/8K24, 1080p120/240/480, 720p960, 2x ISZ, SHDR, 32MP, AON) */
    const QcomCamSensorModeDesc *m50  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_FULL_RES);
    const QcomCamSensorModeDesc *m8k  = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_8K_30);
    const QcomCamSensorModeDesc *m8k24 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_8K_24);
    const QcomCamSensorModeDesc *m120 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_120);
    const QcomCamSensorModeDesc *m240 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_240);
    const QcomCamSensorModeDesc *m480 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_480);
    const QcomCamSensorModeDesc *m960 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_720P_960);
    const QcomCamSensorModeDesc *misz = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_2X_ISZ);
    const QcomCamSensorModeDesc *msh2 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_STILL_SHDR_2EXP);
    const QcomCamSensorModeDesc *msh3 = qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_SHDR_3EXP);
    const QcomCamSensorModeDesc *m32  = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,     QCOM_CAM_MODE_STILL_FULL_RES);
    const QcomCamSensorModeDesc *maon = qcom_cam_sensor_mode_desc(QCOM_CAM_FRONT,     QCOM_CAM_MODE_VIDEO_AON_15);
    assert(m50  && m50->raw_width == 8192U && m50->raw_height == 6144U && m50->remosaic_type == 1U && m50->pd_width == 4096U);
    assert(m8k  && m8k->raw_width == 7680U && m8k->raw_height == 4320U && m8k->frame_length_lines == 6084U);
    assert(m8k24 && m8k24->frame_length_lines == 7605U && m8k24->max_fps == 24U);
    assert(m120 && m120->frame_length_lines == 5216U && m120->max_fps == 120U);
    assert(m240 && m240->frame_length_lines == 2608U && m240->max_fps == 240U);
    assert(m480 && m480->frame_length_lines == 1304U && m480->max_fps == 480U);
    assert(m960 && m960->max_fps == 960U && m960->settle_cnt == 19U && m960->link_freq_hz == 2980530000ULL);
    assert(misz && misz->remosaic_type == 1U && misz->pd_width == 2048U && misz->pd_height == 1536U);
    assert(msh2 && msh2->hdr_exp_count == 2U && msh2->pd_vc == 4U);
    assert(msh3 && msh3->hdr_exp_count == 3U && msh3->pd_dt == 0U);
    assert(m32  && m32->raw_width == 6528U && m32->raw_height == 4896U && m32->remosaic_type == 1U);
    assert(maon && maon->raw_dt == CSID780_DT_RAW8 && maon->is_aon_mode == 1U);
    assert(qcom_cam_sensor_mode_desc(QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_VIDEO_8K_30) == NULL);

    /* Verify FLL override on 8K24 (0x1DB5 = 7605) & 1080p120 (0x1460 = 5216) via start_stream_mode */
    uint32_t ok = 0U, err = 0U;
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_8K_24, &ok, &err) == 0U);
    assert(bus->last_vts_hi == 0x1DU && bus->last_vts_lo == 0xB5U);
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_1080P_120, &ok, &err) == 0U);
    assert(bus->last_vts_hi == 0x14U && bus->last_vts_lo == 0x60U);

    /* 5. Verify backward-compatible core mode write counts + S5K3K1 5 ms delay */
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_MAIN, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 167U + 135U && bus->last_vts_hi == 0x0EU && bus->last_vts_lo == 0x9EU);
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_ULTRA, QCOM_CAM_MODE_STILL_4_3_30, &ok, &err) == 0U);
    assert(ok == 129U + 52U);

    bus->saw_s5k_6010_reset = 0;
    bus->s5k_delay_after_6010_ms = 0U;
    bus->saw_s5k_post_6010_reg = 0;
    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_REAR_TELE, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 309U + 145U && bus->saw_s5k_6010_reset == 1 && bus->s5k_delay_after_6010_ms == 5U);
    assert(bus->last_s5k_vts == 2250U);

    assert(qcom_cam_sensor_start_stream_mode(&ops, QCOM_CAM_FRONT, QCOM_CAM_MODE_VIDEO_16_9_60, &ok, &err) == 0U);
    assert(ok == 1614U + 71U);

    /* IMX800 chip ID mask 0xFF00 */
    const uint8_t imx_rev0[2] = { 0x08U, 0x00U };
    const uint8_t imx_rev1[2] = { 0x08U, 0x01U };
    const uint8_t imx_bad[2]  = { 0x09U, 0x00U };
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_rev0, 2U) == 0);
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_rev1, 2U) == 0);
    assert(qcom_cam_sensor_validate_id(QCOM_CAM_REAR_MAIN, imx_bad,  2U) == -2);

    free(bus);
}

static void test_gain_formulas_ae_and_lsc(void)
{
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 256U)   == 0x0000U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 512U)   == 0x2000U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 1024U)  == 0x3000U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_MAIN, 16384U) == 0x3F00U);
    assert(qcom_cam_sensor_gain_reg_to_q8(QCOM_CAM_REAR_MAIN, 0x3000U) == 1024U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 256U)  == 0x0100U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 1024U) == 0x0400U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_FRONT, 5000U) == 0x0FF0U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 256U)  == 0x0100U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 520U)  == 0x0200U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 1024U) == 0x0400U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_ULTRA, 5000U) == 0x0F80U);

    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 256U)  == 0x0020U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 1024U) == 0x0080U);
    assert(qcom_cam_sensor_gain_q8_to_reg(QCOM_CAM_REAR_TELE, 4096U) == 0x0200U);
    assert(qcom_cam_sensor_gain_reg_to_q8(QCOM_CAM_REAR_TELE, 0x0080U) == 1024U);

    /* Closed-loop AE + 50Hz/60Hz anti-banding across ALL supported modes */
    for (uint32_t s = 0U; s < QCOM_CAM_SENSOR_COUNT; s++) {
        for (uint32_t m = 0U; m < QCOM_CAM_MODE_COUNT; m++) {
            const QcomCamSensorDesc *d = qcom_cam_sensor_desc((QcomCamSensorId)s);
            const QcomCamSensorModeDesc *md = qcom_cam_sensor_mode_desc((QcomCamSensorId)s, (QcomCamModeId)m);
            if (!md) continue;
            QcomCamAeState ae;
            qcom_cam_ae_init(&ae, (QcomCamSensorId)s, (QcomCamModeId)m, QCOM_CAM_ANTIBAND_50HZ);
            assert(ae.max_lines == md->frame_length_lines - d->exposure_margin);
            assert(ae.cur_lines <= ae.max_lines && ae.cur_lines >= ae.min_lines);

            uint32_t lines = ae.cur_lines, gain_q8 = ae.cur_gain_q8;
            for (int iter = 0; iter < 12; iter++) {
                (void)qcom_cam_ae_step(&ae, 40U, &lines, &gain_q8);
                assert(ae.cur_lines <= ae.max_lines);
                assert(ae.cur_gain_q8 <= ae.max_gain_q8);
            }
            assert(ae.cur_gain_q8 > 4U * 256U);

            qcom_cam_ae_set_antibanding(&ae, QCOM_CAM_ANTIBAND_60HZ);
            assert(qcom_cam_ae_step(&ae, 350U, &lines, &gain_q8) == 1);
            if (lines >= ae.band_step_60hz && ae.band_step_60hz > 0U) {
                assert((lines % ae.band_step_60hz) == 0U);
            }
            assert(qcom_cam_ae_step(&ae, 256U, &lines, &gain_q8) == 0 && ae.settled == 1U);
        }
    }

    uint8_t lsc_blk[FUXI_EEPROM_LSC_BLK_BYTES];
    memset(lsc_blk, 0, sizeof(lsc_blk));
    lsc_blk[0] = 0x01U;
    for (uint32_t r = 0U; r < FUXI_EEPROM_LSC_H; r++) {
        for (uint32_t c = 0U; c < FUXI_EEPROM_LSC_W; c++) {
            const uint32_t idx = r * FUXI_EEPROM_LSC_W + c;
            const int32_t dr = (int32_t)r - 6;
            const int32_t dc = (int32_t)c - 8;
            const uint16_t v = (uint16_t)(1000 - (dr * dr * 6 + dc * dc * 4));
            uint8_t *p = lsc_blk + 5U + idx * 8U;
            for (uint32_t ch = 0U; ch < 4U; ch++) {
                put_be16(p + ch * 2U, v);
            }
        }
    }
    lsc_blk[0x6EDU] = qcom_cam_eeprom_checksum(lsc_blk, 1U, 0x6ECU);

    QcomCamLscTable lsc;
    assert(qcom_cam_eeprom_parse_lsc(QCOM_CAM_REAR_MAIN, lsc_blk, sizeof(lsc_blk), &lsc) == 0);
    assert(lsc.valid == 1U);
    const uint32_t cidx = 6U * FUXI_EEPROM_LSC_W + 8U;
    assert(lsc.gain_q10[0][cidx] == 1024U);
    assert(lsc.gain_q10[0][0] > 1800U);
    assert(lsc.gain_q10[3][FUXI_EEPROM_LSC_NODES - 1U] > 1800U);

    lsc_blk[0x6EDU] ^= 0x33U;
    assert(qcom_cam_eeprom_parse_lsc(QCOM_CAM_REAR_MAIN, lsc_blk, sizeof(lsc_blk), &lsc) == -3);
    assert(lsc.valid == 0U);
}

int main(void)
{
    test_vcm_ak7314();
    test_ois_all_4_variants_and_eis();
    test_eeprom_parse_and_read();
    test_cdaf_convergence();
    test_all_27_official_modes_and_fixes();
    test_gain_formulas_ae_and_lsc();
    printf("PASS cam_focus_host\n");
    return 0;
}
