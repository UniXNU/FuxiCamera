/*
 * QcomCamCdm.c - Qualcomm SM8550 Titan 780 RT-CDM 2.1 hardware engine & binary command-buffer builder.
 */
#include "QcomCamCdm.h"

static inline uint32_t cdm_rd32(const QcomCamOps *ops, uint32_t region, uint32_t off)
{
    return ops->rd32(ops->ctx, region, off);
}

static inline void cdm_wr32(const QcomCamOps *ops, uint32_t region, uint32_t off, uint32_t val)
{
    ops->wr32(ops->ctx, region, off, val);
}

static inline void cdm_udelay(const QcomCamOps *ops, uint32_t us)
{
    if (ops->udelay) ops->udelay(ops->ctx, us);
}

static void cdm_barrier(const QcomCamCdmEngine *eng)
{
    if (eng && eng->dma_wmb) {
        eng->dma_wmb(eng->wmb_ctx);
    } else {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
}

static void cdm_clear_irq(const QcomCamOps *ops, uint32_t region, uint32_t fifo_idx, uint32_t bits)
{
    cdm_wr32(ops, region, QCOM_CAM_CDM_IRQ_CLEAR(fifo_idx), bits);
    cdm_wr32(ops, region, QCOM_CAM_CDM_IRQ_CLEAR_CMD(fifo_idx), 1U);
}

static int cdm_program_core_locked(QcomCamCdmEngine *eng)
{
    const QcomCamOps *ops = eng->ops;
    const uint32_t reg    = eng->region;

    /* Exact camera.ko cam_cdm_2_1 sequence (cam_hw_cdm_set_cdm_core_cfg +
     * cam_hw_cdm_set_cdm_blfifo_cfg + cam_hw_cdm_pause_core(0)):
     * camera.ko NEVER writes CDM_CGC_CFG (+0x14) or CDM_FE_CFG (+0x20). */
    cdm_wr32(ops, reg, QCOM_CAM_CDM_CORE_CFG, eng->core_cfg);
    for (uint32_t k = 0U; k < QCOM_CAM_CDM_FIFO_COUNT; k++) {
        cdm_wr32(ops, reg, QCOM_CAM_CDM_BL_FIFO_CFG(k), ((uint32_t)eng->fifo_depth[k] & 0xFFU) << 16);
        if (eng->fifo_depth[k] > 0U) {
            cdm_wr32(ops, reg, QCOM_CAM_CDM_IRQ_MASK(k), QCOM_CAM_CDM_IRQ_MASK_RUNTIME);
        } else {
            cdm_wr32(ops, reg, QCOM_CAM_CDM_IRQ_MASK(k), 0U);
        }
        eng->bl_tag[k] = 0U;
    }
    cdm_wr32(ops, reg, QCOM_CAM_CDM_CORE_EN, QCOM_CAM_CDM_CORE_EN_RUN);
    return 0;
}

/* camera.ko cam_hw_cdm_pause_core (0x67c78): CORE_EN = 3, the core stays enabled. With the enable bit off (2) a reset never
 * reports RST_DONE. CDM 2.1 has no status register for the pause (cdm_status = 0), so there is nothing to wait for. */
static void cdm_pause(const QcomCamCdmEngine *eng)
{
    cdm_wr32(eng->ops, eng->region, QCOM_CAM_CDM_CORE_EN, QCOM_CAM_CDM_CORE_EN_RUN | QCOM_CAM_CDM_CORE_EN_PAUSE);
}

/* camera.ko cam_hw_cdm_deinit (0x6c7ec..0x6c9bc) and cam_hw_cdm_handle_error_info (0x6b530..0x6b664): the core plus every
 * FIFO in use, 0x9 with one FIFO. */
static uint32_t cdm_flush_bits(const QcomCamCdmEngine *eng)
{
    uint32_t bits = QCOM_CAM_CDM_RST_SW;
    for (uint32_t k = 0U; k < QCOM_CAM_CDM_FIFO_COUNT; k++) {
        if (eng->fifo_depth[k] > 0U) bits |= QCOM_CAM_CDM_RST_FIFO(k);
    }
    return bits;
}

/* camera.ko cam_hw_cdm_reset_hw (0x6af1c..0x6b04c): the interrupt handler completes the reset, 300 ms at most. The handler
 * takes RST_DONE out of the status register, so the status alone does not tell; it does when no handler is installed yet. */
#define CDM_RESET_POLL_US 50U
#define CDM_RESET_POLLS   (300000U / CDM_RESET_POLL_US)
static int cdm_reset_raw(QcomCamCdmEngine *eng, uint32_t rst_bits)
{
    const QcomCamOps *ops = eng->ops;
    const uint32_t region = eng->region;
    __atomic_store_n(&eng->rst_done, 0U, __ATOMIC_RELEASE);
    for (uint32_t k = 0U; k < QCOM_CAM_CDM_FIFO_COUNT; k++) {
        if (eng->fifo_depth[k] > 0U) cdm_wr32(ops, region, QCOM_CAM_CDM_IRQ_MASK(k), QCOM_CAM_CDM_IRQ_MASK_RUNTIME);
    }
    cdm_wr32(ops, region, QCOM_CAM_CDM_RST_CMD, rst_bits);

    for (uint32_t i = 0U; i < CDM_RESET_POLLS; i++) {
        if (__atomic_load_n(&eng->rst_done, __ATOMIC_ACQUIRE) != 0U) return 0;
        const uint32_t st = cdm_rd32(ops, region, QCOM_CAM_CDM_IRQ_STATUS(0U));
        if ((st & QCOM_CAM_CDM_IRQ_RST_DONE) != 0U) {
            cdm_clear_irq(ops, region, 0U, st);
            return 0;
        }
        cdm_udelay(ops, CDM_RESET_POLL_US);
    }
    return -2;
}

int qcom_cam_cdm_init(QcomCamCdmEngine *eng, const QcomCamOps *ops, uint32_t region,
                      const uint8_t fifo_depths[QCOM_CAM_CDM_FIFO_COUNT],
                      void (*dma_wmb)(void *ctx), void *wmb_ctx)
{
    if (!eng || !ops || !ops->rd32 || !ops->wr32) return -1;
    for (size_t i = 0U; i < sizeof(*eng); i++) ((uint8_t *)eng)[i] = 0U;

    uint32_t total_slots = 0U;
    if (fifo_depths) {
        for (uint32_t k = 0U; k < QCOM_CAM_CDM_FIFO_COUNT; k++) {
            eng->fifo_depth[k] = fifo_depths[k];
            total_slots += (uint32_t)fifo_depths[k];
        }
    } else {
        /* Stock DT default (kalama-camera.dtsi): fifo-depths = <64 0 0 0>. */
        eng->fifo_depth[0] = (uint8_t)QCOM_CAM_CDM_TOTAL_FIFO_SLOTS;
        total_slots = QCOM_CAM_CDM_TOTAL_FIFO_SLOTS;
    }
    if (total_slots == 0U || total_slots > QCOM_CAM_CDM_TOTAL_FIFO_SLOTS) return -1;

    eng->ops      = ops;
    eng->dma_wmb  = dma_wmb;
    eng->wmb_ctx  = wmb_ctx;
    eng->region   = region;
    eng->core_cfg = QCOM_CAM_CDM_CORE_CFG_RT_PRI; /* Strict PRI arbitration (CORE_CFG[16] = 0) */

    eng->hw_version = cdm_rd32(ops, region, QCOM_CAM_CDM_HW_VERSION);
    if (eng->hw_version != QCOM_CAM_CDM_HW_VERSION_2_1) return -3;

    if (cdm_reset_raw(eng, QCOM_CAM_CDM_RST_SW) != 0) return -2;
    (void)cdm_program_core_locked(eng);
    eng->initialized = 1U;
    return 0;
}

int qcom_cam_cdm_reset(QcomCamCdmEngine *eng, int full_fifo_reset)
{
    if (!eng || !eng->ops) return -1;
    const int rc = cdm_reset_raw(eng, full_fifo_reset ? cdm_flush_bits(eng) : QCOM_CAM_CDM_RST_SW);
    /* A core whose reset timed out goes on running too (cam_hw_cdm_pause_core(0) at 0x6b044). */
    (void)cdm_program_core_locked(eng);
    if (rc != 0) eng->rst_timeouts++;
    return rc;
}

int qcom_cam_cdm_reset_embedded(const QcomCamOps *ops, uint32_t region)
{
    if (!ops || !ops->rd32 || !ops->wr32) return -1;
    if (region != QCOM_CAM_REG_BPS && region != QCOM_CAM_REG_IPE0) return -1;
    /* Proven in camera.ko cam_ipe_process_cmd (0x1195e8) & cam_bps_process_cmd (0x120e70):
     * Embedded CDM sits at +0x0000; error recovery ONLY writes 0x7F to CDM_RST_CMD (+0x0010)
     * and polls CDM_IRQ_STATUS (+0x0044) bit 0 (never writes CDM_IRQ_MASK at +0x0030). */
    cdm_wr32(ops, region, QCOM_CAM_CDM_RST_CMD, QCOM_CAM_CDM_RST_ALL);
    for (uint32_t i = 0U; i < 2000U; i++) {
        const uint32_t st = cdm_rd32(ops, region, QCOM_CAM_CDM_IRQ_STATUS(0U));
        if ((st & QCOM_CAM_CDM_IRQ_RST_DONE) != 0U) {
            cdm_clear_irq(ops, region, 0U, st);
            return 0;
        }
        cdm_udelay(ops, 50U);
    }
    return -2;
}

void qcom_cam_cdm_dump_diag(const QcomCamCdmEngine *eng, QcomCamCdmDiag *out)
{
    if (!eng || !eng->ops || !out) return;
    const QcomCamOps *ops = eng->ops;
    const uint32_t reg    = eng->region;

    out->debug_status         = cdm_rd32(ops, reg, QCOM_CAM_CDM_DEBUG_STATUS);
    out->wait_status          = cdm_rd32(ops, reg, QCOM_CAM_CDM_WAIT_STATUS);
    out->comp_wait_status0    = cdm_rd32(ops, reg, QCOM_CAM_CDM_COMP_WAIT_STATUS0);
    out->comp_wait_status1    = cdm_rd32(ops, reg, QCOM_CAM_CDM_COMP_WAIT_STATUS1);
    out->current_bl_base      = cdm_rd32(ops, reg, QCOM_CAM_CDM_CURRENT_BL_BASE);
    out->current_bl_len       = cdm_rd32(ops, reg, QCOM_CAM_CDM_CURRENT_BL_LEN);
    out->current_ahb_base     = cdm_rd32(ops, reg, QCOM_CAM_CDM_CURRENT_USED_AHB_BASE);
    out->last_ahb_addr        = cdm_rd32(ops, reg, QCOM_CAM_CDM_LAST_AHB_ADDR);
    out->last_ahb_data        = cdm_rd32(ops, reg, QCOM_CAM_CDM_LAST_AHB_DATA);
    out->last_bad_ahb_addr    = cdm_rd32(ops, reg, QCOM_CAM_CDM_LAST_BAD_AHB_ADDR);
    out->last_bad_ahb_data    = cdm_rd32(ops, reg, QCOM_CAM_CDM_LAST_BAD_AHB_DATA);
    out->icl_status           = cdm_rd32(ops, reg, QCOM_CAM_CDM_ICL_STATUS);
    out->icl_last_inv_bl_base = cdm_rd32(ops, reg, QCOM_CAM_CDM_ICL_LAST_INV_BL_BASE);
    for (uint32_t i = 0U; i < 4U; i++) {
        out->icl_data[i] = cdm_rd32(ops, reg, QCOM_CAM_CDM_ICL_DATA(i));
    }
}

int qcom_cam_cdm_pause_and_recover(QcomCamCdmEngine *eng, QcomCamCdmDiag *diag_out)
{
    if (!eng || !eng->ops) return -1;
    if (diag_out) qcom_cam_cdm_dump_diag(eng, diag_out);

    cdm_pause(eng);
    return qcom_cam_cdm_reset(eng, 1);
}

/* Recover when the interrupt handler counted an error since the last call. Returns 1 when it did. */
int qcom_cam_cdm_recover_error(QcomCamCdmEngine *eng)
{
    if (!eng || !eng->ops) return 0;
    const uint32_t cnt = __atomic_load_n(&eng->err_cnt, __ATOMIC_ACQUIRE);
    if (cnt == eng->err_handled) return 0;
    eng->err_handled = cnt;
    eng->err_pending = qcom_cam_cdm_fifo_pending(eng, 0U);
    (void)qcom_cam_cdm_pause_and_recover(eng, &eng->err_diag);
    return 1;
}

uint32_t qcom_cam_cdm_fifo_pending(const QcomCamCdmEngine *eng, uint32_t fifo_idx)
{
    if (!eng || !eng->ops || fifo_idx >= QCOM_CAM_CDM_FIFO_COUNT) return 0U;
    const uint32_t off   = (fifo_idx < 2U) ? QCOM_CAM_CDM_BL_FIFO_PEND_RB0 : QCOM_CAM_CDM_BL_FIFO_PEND_RB1;
    const uint32_t shift = (fifo_idx & 1U) * 16U;
    return (cdm_rd32(eng->ops, eng->region, off) >> shift) & 0x1FFU;
}

int qcom_cam_cdm_submit_bl(QcomCamCdmEngine *eng, uint32_t fifo_idx,
                           const QcomCamCdmBlEntry *bls, uint32_t bl_cnt)
{
    if (!eng || !eng->initialized || !bls || bl_cnt == 0U || fifo_idx >= QCOM_CAM_CDM_FIFO_COUNT) {
        return -1;
    }
    const uint32_t depth = (uint32_t)eng->fifo_depth[fifo_idx];
    if (depth == 0U || bl_cnt > depth) return -1;

    for (uint32_t i = 0U; i < bl_cnt; i++) {
        if (bls[i].byte_len == 0U || bls[i].byte_len > QCOM_CAM_CDM_MAX_BL_BYTES ||
            (bls[i].byte_len & 3U) != 0U || (bls[i].iova & 3U) != 0U) {
            return -1;
        }
    }

    const uint32_t pending = qcom_cam_cdm_fifo_pending(eng, fifo_idx);
    if (pending + bl_cnt > depth) {
        /* Unmask BL_DONE temporarily so caller can sleep until FIFO slot opens. */
        const uint32_t mask = cdm_rd32(eng->ops, eng->region, QCOM_CAM_CDM_IRQ_MASK(fifo_idx));
        cdm_wr32(eng->ops, eng->region, QCOM_CAM_CDM_IRQ_MASK(fifo_idx), mask | QCOM_CAM_CDM_IRQ_BL_DONE);
        return -4;
    }

    /* Ensure all command-buffer & DMI LUT writes are visible to SMMU before kicking CDM. */
    cdm_barrier(eng);

    const QcomCamOps *ops = eng->ops;
    const uint32_t reg    = eng->region;
    const uint32_t tag_mod = (depth > 1U) ? (depth - 1U) : 1U;
    for (uint32_t i = 0U; i < bl_cnt; i++) {
        const uint32_t tag = (uint32_t)eng->bl_tag[fifo_idx];
        const uint32_t len_reg = ((bls[i].byte_len - 1U) & 0xFFFFFU) |
                                 (((uint32_t)bls[i].arb_en & 1U) << 20) |
                                 ((tag & 0xFFU) << 24);
        cdm_wr32(ops, reg, QCOM_CAM_CDM_BL_FIFO_BASE(fifo_idx), bls[i].iova);
        cdm_wr32(ops, reg, QCOM_CAM_CDM_BL_FIFO_LEN(fifo_idx),  len_reg);
        cdm_barrier(eng);
        cdm_wr32(ops, reg, QCOM_CAM_CDM_BL_FIFO_STORE(fifo_idx), 1U);
        eng->bl_tag[fifo_idx] = (uint8_t)((tag + 1U) % tag_mod);
    }
    return 0;
}

int qcom_cam_cdm_handle_irq(QcomCamCdmEngine *eng, QcomCamCdmIrqEvent *ev)
{
    if (!eng || !eng->ops || !ev) return 0;
    for (size_t i = 0U; i < sizeof(*ev); i++) ((uint8_t *)ev)[i] = 0U;

    const QcomCamOps *ops = eng->ops;
    const uint32_t reg    = eng->region;
    const uint32_t ctx    = cdm_rd32(ops, reg, QCOM_CAM_CDM_IRQ_CONTEXT_STATUS);
    ev->ctx_status = ctx;
    if ((ctx & 0x0FU) == 0U) return 0;

    uint32_t usr_data = 0U;
    int usr_loaded = 0;
    for (uint32_t k = 0U; k < QCOM_CAM_CDM_FIFO_COUNT; k++) {
        if ((ctx & (1U << k)) == 0U) continue;
        const uint32_t st = cdm_rd32(ops, reg, QCOM_CAM_CDM_IRQ_STATUS(k));
        ev->fifo_status[k] = st;
        if (st == 0U) continue;

        cdm_clear_irq(ops, reg, k, st);
        ev->handled = 1;

        if ((st & QCOM_CAM_CDM_IRQ_RST_DONE) != 0U) {
            ev->rst_done_mask |= (uint8_t)(1U << k);
            __atomic_store_n(&eng->rst_done, 1U, __ATOMIC_RELEASE);
        }
        if ((st & QCOM_CAM_CDM_IRQ_INLINE_IRQ) != 0U) {
            if (!usr_loaded) {
                usr_data = cdm_rd32(ops, reg, QCOM_CAM_CDM_USR_DATA);
                usr_loaded = 1;
            }
            ev->inline_cookie[k] = (uint8_t)((usr_data >> (k * 8U)) & 0xFFU);
            ev->inline_mask |= (uint8_t)(1U << k);
        }
        if ((st & QCOM_CAM_CDM_IRQ_BL_DONE) != 0U) {
            ev->bl_done_mask |= (uint8_t)(1U << k);
            /* Re-mask BL_DONE during normal streaming (cdm21_spec.md Section 2.3). */
            const uint32_t mask = cdm_rd32(ops, reg, QCOM_CAM_CDM_IRQ_MASK(k));
            if ((mask & QCOM_CAM_CDM_IRQ_BL_DONE) != 0U) {
                cdm_wr32(ops, reg, QCOM_CAM_CDM_IRQ_MASK(k), mask & ~QCOM_CAM_CDM_IRQ_BL_DONE);
            }
        }
        if ((st & QCOM_CAM_CDM_IRQ_ERR_MASK) != 0U) {
            ev->err_mask |= (uint8_t)(1U << k);
            eng->err_status = st;
            __atomic_add_fetch(&eng->err_cnt, 1U, __ATOMIC_RELEASE);
        }
    }
    return ev->handled;
}

/* ---- Binary CDM 2.1 Command-Buffer Builder ---- */
void qcom_cam_cdm_buf_init(QcomCamCdmBuf *buf, uint32_t *words, uint32_t cap_words)
{
    if (!buf) return;
    buf->words     = words;
    buf->cap_words = cap_words;
    buf->len_words = 0U;
    buf->error     = (!words && cap_words > 0U) ? -1 : 0;
}

uint32_t qcom_cam_cdm_buf_bytes(const QcomCamCdmBuf *buf)
{
    return buf ? (buf->len_words * 4U) : 0U;
}

static int cdm_reserve(QcomCamCdmBuf *buf, uint32_t need_words)
{
    if (!buf || !buf->words || buf->error != 0) return -1;
    if (need_words > buf->cap_words - buf->len_words) {
        buf->error = -2;
        return -2;
    }
    return 0;
}

static inline void cdm_push(QcomCamCdmBuf *buf, uint32_t w)
{
    buf->words[buf->len_words++] = w;
}

int qcom_cam_cdm_emit_change_base(QcomCamCdmBuf *buf, uint32_t cam_ahb_base)
{
    if (cam_ahb_base > 0x00FFFFFFU) return -1;
    const int rc = cdm_reserve(buf, 1U);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_CHANGE_BASE << 24) | (cam_ahb_base & 0x00FFFFFFU));
    return 0;
}

int qcom_cam_cdm_emit_reg_cont(QcomCamCdmBuf *buf, uint32_t reg_offset,
                               const uint32_t *values, uint32_t count)
{
    if (!values || count == 0U || count > 0xFFFFU || reg_offset > 0x00FFFFFFU) return -1;
    const int rc = cdm_reserve(buf, 2U + count);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_REG_CONT << 24) | (count & 0xFFFFU));
    cdm_push(buf, reg_offset & 0x00FFFFFFU);
    for (uint32_t i = 0U; i < count; i++) {
        cdm_push(buf, values[i]);
    }
    return 0;
}

int qcom_cam_cdm_emit_reg_random(QcomCamCdmBuf *buf, const QcomCamCdmRegPair *pairs, uint32_t count)
{
    if (!pairs || count == 0U || count > 0xFFFFU) return -1;
    for (uint32_t i = 0U; i < count; i++) {
        if (pairs[i].offset > 0x00FFFFFFU) return -1;
    }
    const int rc = cdm_reserve(buf, 1U + 2U * count);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_REG_RANDOM << 24) | (count & 0xFFFFU));
    for (uint32_t i = 0U; i < count; i++) {
        cdm_push(buf, pairs[i].offset & 0x00FFFFFFU);
        cdm_push(buf, pairs[i].value);
    }
    return 0;
}

int qcom_cam_cdm_emit_dmi(QcomCamCdmBuf *buf, uint8_t dmi_opcode, uint32_t lut_iova_32,
                          uint32_t byte_len, uint8_t dmi_sel, uint32_t dmi_cfg_off)
{
    if (dmi_opcode != QCOM_CAM_CDM_OP_DMI &&
        dmi_opcode != QCOM_CAM_CDM_OP_DMI_32 &&
        dmi_opcode != QCOM_CAM_CDM_OP_DMI_64) {
        return -1;
    }
    if (byte_len == 0U || byte_len > QCOM_CAM_CDM_MAX_DMI_BYTES || (byte_len & 3U) != 0U) return -1;
    if (dmi_opcode == QCOM_CAM_CDM_OP_DMI_64 && (byte_len & 7U) != 0U) return -1;
    if (dmi_cfg_off > 0x00FFFFFFU) return -1;

    const int rc = cdm_reserve(buf, 3U);
    if (rc != 0) return rc;
    /* Exact SM8550 RT-CDM 2.1 DMI header (verified in 1868/1868 Xiaomi 13 golden cam-isp packets
     * & cam_cdm_write_dmi @ 0x6078c): bits[23:20]=dmiDataOffset(2 -> +0x08),
     * bits[19:16]=dmiAddrOffset(1 -> +0x04) relative to DMI_CFG -> 0x21 << 16! */
    cdm_push(buf, ((uint32_t)dmi_opcode << 24) | (0x21U << 16) | ((byte_len - 1U) & 0xFFFFU));
    cdm_push(buf, lut_iova_32);
    cdm_push(buf, ((uint32_t)dmi_sel << 24) | (dmi_cfg_off & 0x00FFFFFFU));
    return 0;
}

int qcom_cam_cdm_emit_buff_indirect(QcomCamCdmBuf *buf, uint32_t indirect_iova_32, uint32_t byte_len)
{
    if (byte_len == 0U || byte_len > QCOM_CAM_CDM_MAX_DMI_BYTES ||
        (byte_len & 3U) != 0U || (indirect_iova_32 & 3U) != 0U) {
        return -1;
    }
    const int rc = cdm_reserve(buf, 2U);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_BUFF_INDIRECT << 24) | ((byte_len - 1U) & 0xFFFFU));
    cdm_push(buf, indirect_iova_32);
    return 0;
}

int qcom_cam_cdm_emit_gen_irq(QcomCamCdmBuf *buf, uint32_t fifo_idx, uint8_t cookie, int arb_en)
{
    if (fifo_idx >= QCOM_CAM_CDM_FIFO_COUNT) return -1;
    const int rc = cdm_reserve(buf, 2U);
    if (rc != 0) return rc;
    const uint32_t arb_bits = arb_en ? (((fifo_idx & 3U) << 1) | 1U) : 0U;
    cdm_push(buf, (QCOM_CAM_CDM_OP_GEN_IRQ << 24) | arb_bits);
    cdm_push(buf, (uint32_t)cookie << (fifo_idx * 8U));
    return 0;
}

int qcom_cam_cdm_emit_wait_event(QcomCamCdmBuf *buf, int implicit_wait, uint8_t event_id,
                                 uint8_t event_mask, uint32_t reg_offset, uint32_t expected_data)
{
    if (reg_offset > 0x00FFFFFFU) return -1;
    const int rc = cdm_reserve(buf, 3U);
    if (rc != 0) return rc;
    const uint32_t w0 = (QCOM_CAM_CDM_OP_WAIT_EVENT << 24) |
                        (implicit_wait ? (1U << 23) : 0U) |
                        ((uint32_t)event_id << 8) |
                        (uint32_t)event_mask;
    cdm_push(buf, w0);
    cdm_push(buf, reg_offset & 0x00FFFFFFU);
    cdm_push(buf, expected_data);
    return 0;
}

int qcom_cam_cdm_emit_perf_ctrl(QcomCamCdmBuf *buf, uint32_t perf_ctrl_mask)
{
    if (perf_ctrl_mask > 0x00FFFFFFU) return -1;
    const int rc = cdm_reserve(buf, 1U);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_PERF_CTRL << 24) | (perf_ctrl_mask & 0x00FFFFFFU));
    return 0;
}

int qcom_cam_cdm_emit_wait_comp_event(QcomCamCdmBuf *buf, uint32_t mask1, uint32_t mask2)
{
    const int rc = cdm_reserve(buf, 3U);
    if (rc != 0) return rc;
    cdm_push(buf, QCOM_CAM_CDM_OP_WAIT_COMP_EVENT << 24);
    cdm_push(buf, mask1);
    cdm_push(buf, mask2);
    return 0;
}

int qcom_cam_cdm_emit_clear_comp_event(QcomCamCdmBuf *buf, uint32_t mask1, uint32_t mask2)
{
    const int rc = cdm_reserve(buf, 3U);
    if (rc != 0) return rc;
    cdm_push(buf, QCOM_CAM_CDM_OP_CLEAR_COMP_EVENT << 24);
    cdm_push(buf, mask1);
    cdm_push(buf, mask2);
    return 0;
}

int qcom_cam_cdm_emit_wait_prefetch_disable(QcomCamCdmBuf *buf, uint8_t event_id,
                                            uint32_t mask1, uint32_t mask2)
{
    const int rc = cdm_reserve(buf, 3U);
    if (rc != 0) return rc;
    cdm_push(buf, (QCOM_CAM_CDM_OP_WAIT_PREFETCH_DISABLE << 24) | ((uint32_t)event_id << 8));
    cdm_push(buf, mask1);
    cdm_push(buf, mask2);
    return 0;
}

int qcom_cam_cdm_emit_swd_dmi(QcomCamCdmBuf *buf, int is_64bit, uint8_t dmi_sel,
                              uint32_t dmi_cfg_off, const uint32_t *payload_words, uint32_t word_cnt)
{
    if (!payload_words || word_cnt == 0U || word_cnt > (QCOM_CAM_CDM_MAX_DMI_BYTES / 4U)) return -1;
    if (is_64bit && (word_cnt & 1U) != 0U) return -1;
    if (dmi_cfg_off > 0x00FFFFFFU) return -1;

    const int rc = cdm_reserve(buf, 3U + word_cnt);
    if (rc != 0) return rc;
    const uint32_t byte_len = word_cnt * 4U;
    const uint32_t op = is_64bit ? QCOM_CAM_CDM_OP_SWD_DMI_64 : QCOM_CAM_CDM_OP_SWD_DMI_32;
    cdm_push(buf, (op << 24) | ((byte_len - 1U) & 0xFFFFU));
    cdm_push(buf, 0U);
    cdm_push(buf, ((uint32_t)dmi_sel << 24) | (dmi_cfg_off & 0x00FFFFFFU));
    for (uint32_t i = 0U; i < word_cnt; i++) {
        cdm_push(buf, payload_words[i]);
    }
    return 0;
}

int qcom_cam_cdm_emit_csid_rup(QcomCamCdmBuf *buf, uint32_t csid_cam_base, uint32_t rup_aup_cmd)
{
    if (qcom_cam_cdm_emit_change_base(buf, csid_cam_base) != 0) return -1;
    return qcom_cam_cdm_emit_reg_cont(buf, QCOM_CAM_CDM_CSID_RUP_AUP_OFF, &rup_aup_cmd, 1U);
}

uint32_t qcom_cam_cdm_next_lut_bank(uint32_t frame_seq)
{
    return frame_seq & 1U;
}

int qcom_cam_cdm_emit_lut_bank_sel(QcomCamCdmBuf *buf, uint32_t module_base, uint32_t lut_bank)
{
    const uint32_t val = lut_bank & 1U;
    return qcom_cam_cdm_emit_reg_cont(buf, module_base + QCOM_CAM_CDM_MOD_LUT_BANK_SEL_OFF, &val, 1U);
}

int qcom_cam_cdm_emit_module_lut_header(QcomCamCdmBuf *buf, uint32_t module_base,
                                        uint32_t module_cfg, uint32_t core_cfg, uint32_t lut_bank)
{
    uint32_t hdr[3];
    hdr[0] = module_cfg;
    hdr[1] = core_cfg;
    hdr[2] = lut_bank & 1U;
    return qcom_cam_cdm_emit_reg_cont(buf, module_base + QCOM_CAM_CDM_MOD_CFG_OFF, hdr, 3U);
}
