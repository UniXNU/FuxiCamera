/*
 * QcomCamCdm.h - Qualcomm SM8550 Titan 780 RT-CDM 2.1 hardware engine & binary command-buffer builder.
 *
 * Covers standalone RT-CDM0..4 (0x0AC25000..0x0AC29000, HW_VERSION=0x20010000, GIC_SPI 456/663/701/348/349)
 * plus embedded CDM 2.1 reset/MMIO definitions inside BPS 680 (0x0AC2C000) and IPE0 680 (0x0AC42000).
 * Every register offset, bitfield, opcode, and CHANGE_BASE 24-bit ID is verified verbatim from
 * camera.ko, kalama-camera.dtsi, camera.qcom.so, and cdm21_spec.md.
 */
#ifndef QCOM_CAM_CDM_H
#define QCOM_CAM_CDM_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- CDM 2.1 Hardware Version & FIFO Limits ---- */
#define QCOM_CAM_CDM_HW_VERSION_2_1        0x20010000U
#define QCOM_CAM_CDM_FIFO_COUNT            4U
#define QCOM_CAM_CDM_TOTAL_FIFO_SLOTS      64U
#define QCOM_CAM_CDM_MAX_BL_BYTES          1048576U /* 20-bit LEN_MINUS_1 -> 1 MiB max per BL */
#define QCOM_CAM_CDM_MAX_DMI_BYTES         65536U   /* 16-bit (byte_len - 1) -> 64 KiB max per DMI/Indirect */

/* ---- Client Handle Packing (camera.ko cam_cdm_process_cmd 0x66060..0x66084) ---- */
#define QCOM_CAM_CDM_MAKE_HANDLE(hw_idx, prio_fifo, slot) \
    ((((uint32_t)(hw_idx) & 0xFU) << 16) | (((uint32_t)(prio_fifo) & 0xFU) << 8) | ((uint32_t)(slot) & 0xFFU))

/* ---- Complete CDM 2.1 MMIO Register Map (+0x000 .. +0x3FC, camera.ko cam_cdm_2_1_reg_offset) ---- */
#define QCOM_CAM_CDM_HW_VERSION            0x0000U
#define QCOM_CAM_CDM_TITAN_VERSION         0x0004U
#define QCOM_CAM_CDM_RST_CMD               0x0010U
#define QCOM_CAM_CDM_CGC_CFG               0x0014U
#define QCOM_CAM_CDM_CORE_CFG              0x0018U
#define QCOM_CAM_CDM_CORE_EN               0x001CU
#define QCOM_CAM_CDM_FE_CFG                0x0020U
#define QCOM_CAM_CDM_IRQ_CONTEXT_STATUS    0x002CU
#define QCOM_CAM_CDM_BL_FIFO_RB            0x0060U
#define QCOM_CAM_CDM_BL_FIFO_BASE_RB       0x0064U
#define QCOM_CAM_CDM_BL_FIFO_LEN_RB        0x0068U
#define QCOM_CAM_CDM_BL_FIFO_PEND_RB0      0x006CU /* [8:0]=FIFO0, [24:16]=FIFO1 */
#define QCOM_CAM_CDM_BL_FIFO_PEND_RB1      0x0070U /* [8:0]=FIFO2, [24:16]=FIFO3 */
#define QCOM_CAM_CDM_USR_DATA              0x0080U /* 4x8b cookies: [7:0]..[31:24] */
#define QCOM_CAM_CDM_WAIT_STATUS           0x0084U
#define QCOM_CAM_CDM_COMP_WAIT_STATUS0     0x0088U
#define QCOM_CAM_CDM_COMP_WAIT_STATUS1     0x008CU
#define QCOM_CAM_CDM_SCRATCH(i)            (0x0090U + 4U * (i)) /* i = 0..11 */
#define QCOM_CAM_CDM_LAST_AHB_ADDR         0x00D0U
#define QCOM_CAM_CDM_LAST_AHB_DATA         0x00D4U
#define QCOM_CAM_CDM_CORE_DBUG             0x00D8U
#define QCOM_CAM_CDM_LAST_BAD_AHB_ADDR     0x00E0U
#define QCOM_CAM_CDM_LAST_BAD_AHB_DATA     0x00E4U
#define QCOM_CAM_CDM_CURRENT_BL_BASE       0x00E8U
#define QCOM_CAM_CDM_CURRENT_BL_LEN        0x00ECU
#define QCOM_CAM_CDM_CURRENT_USED_AHB_BASE 0x00F0U
#define QCOM_CAM_CDM_DEBUG_STATUS          0x00F4U
#define QCOM_CAM_CDM_BUS_MISR_CFG0         0x0100U
#define QCOM_CAM_CDM_BUS_MISR_CFG1         0x0104U
#define QCOM_CAM_CDM_BUS_MISR_RD_VAL       0x0108U
#define QCOM_CAM_CDM_PERF_MON_BASE         0x0110U
#define QCOM_CAM_CDM_ICL_DATA(i)           (0x01C0U + 4U * (i)) /* i = 0..3 */
#define QCOM_CAM_CDM_ICL_LAST_INV_BL_BASE  0x01D0U
#define QCOM_CAM_CDM_ICL_STATUS            0x01D8U

/* Per-FIFO Context Registers (k = 0..3, stride = 0x100) */
#define QCOM_CAM_CDM_IRQ_MASK(k)           (0x0030U + 0x0100U * (k))
#define QCOM_CAM_CDM_IRQ_CLEAR(k)          (0x0034U + 0x0100U * (k))
#define QCOM_CAM_CDM_IRQ_CLEAR_CMD(k)      (0x0038U + 0x0100U * (k))
#define QCOM_CAM_CDM_IRQ_SET(k)            (0x003CU + 0x0100U * (k))
#define QCOM_CAM_CDM_IRQ_SET_CMD(k)        (0x0040U + 0x0100U * (k))
#define QCOM_CAM_CDM_IRQ_STATUS(k)         (0x0044U + 0x0100U * (k))
#define QCOM_CAM_CDM_BL_FIFO_BASE(k)       (0x0050U + 0x0100U * (k))
#define QCOM_CAM_CDM_BL_FIFO_LEN(k)        (0x0054U + 0x0100U * (k))
#define QCOM_CAM_CDM_BL_FIFO_STORE(k)      (0x0058U + 0x0100U * (k))
#define QCOM_CAM_CDM_BL_FIFO_CFG(k)        (0x005CU + 0x0100U * (k))

/* Embedded BPS 680 (0x0AC2C000) & IPE0 680 (0x0AC42000) TOP reset/status offsets alongside +0x0000 CDM */
#define QCOM_CAM_BPS_TOP_RST_CMD           0x0508U
#define QCOM_CAM_BPS_TOP_IRQ_STATUS        0x050CU
#define QCOM_CAM_IPE0_TOP_RST_CMD          0x1008U
#define QCOM_CAM_IPE0_TOP_IRQ_STATUS       0x100CU

/* Register bitfields */
#define QCOM_CAM_CDM_RST_SW                (1U << 0)
#define QCOM_CAM_CDM_RST_FIFO(k)           (1U << (3U + (k)))
#define QCOM_CAM_CDM_RST_ALL               0x0000007FU

#define QCOM_CAM_CDM_CORE_CFG_RT_PRI       0x0000011FU /* AHB_BURST=15, BURST_EN=1, STOP_ON_ERR=1, ARB=0 (PRI) */
#define QCOM_CAM_CDM_CORE_CFG_ARB_RR       (1U << 16)
#define QCOM_CAM_CDM_CORE_CFG_IMPLICIT_WT  (1U << 17)

#define QCOM_CAM_CDM_CORE_EN_RUN           (1U << 0)
#define QCOM_CAM_CDM_CORE_EN_PAUSE         (1U << 1)
#define QCOM_CAM_CDM_CORE_EN_PAUSED_ST     (1U << 5)

#define QCOM_CAM_CDM_IRQ_RST_DONE          (1U << 0)
#define QCOM_CAM_CDM_IRQ_INLINE_IRQ        (1U << 1)
#define QCOM_CAM_CDM_IRQ_BL_DONE           (1U << 2)
#define QCOM_CAM_CDM_IRQ_INVALID_CMD_ERR   (1U << 16)
#define QCOM_CAM_CDM_IRQ_AHB_BUS_ERR       (1U << 17)
#define QCOM_CAM_CDM_IRQ_FIFO_OVERFLOW_ERR (1U << 18)
#define QCOM_CAM_CDM_IRQ_ERR_MASK          0x00070000U
#define QCOM_CAM_CDM_IRQ_MASK_RESET        (QCOM_CAM_CDM_IRQ_RST_DONE | QCOM_CAM_CDM_IRQ_ERR_MASK)
#define QCOM_CAM_CDM_IRQ_MASK_RUNTIME      (QCOM_CAM_CDM_IRQ_RST_DONE | QCOM_CAM_CDM_IRQ_INLINE_IRQ | QCOM_CAM_CDM_IRQ_ERR_MASK)

/* ---- CDM 2.1 Binary Command Buffer Opcodes (W0[31:24], cdm21_spec.md Section 3.1) ---- */
#define QCOM_CAM_CDM_OP_DMI                   0x01U
#define QCOM_CAM_CDM_OP_REG_CONT              0x03U
#define QCOM_CAM_CDM_OP_REG_RANDOM            0x04U
#define QCOM_CAM_CDM_OP_BUFF_INDIRECT         0x05U
#define QCOM_CAM_CDM_OP_GEN_IRQ               0x06U
#define QCOM_CAM_CDM_OP_WAIT_EVENT            0x07U
#define QCOM_CAM_CDM_OP_CHANGE_BASE           0x08U
#define QCOM_CAM_CDM_OP_PERF_CTRL             0x09U
#define QCOM_CAM_CDM_OP_DMI_32                0x0AU
#define QCOM_CAM_CDM_OP_DMI_64                0x0BU
#define QCOM_CAM_CDM_OP_WAIT_COMP_EVENT       0x0CU
#define QCOM_CAM_CDM_OP_CLEAR_COMP_EVENT      0x0DU
#define QCOM_CAM_CDM_OP_WAIT_PREFETCH_DISABLE 0x0EU
#define QCOM_CAM_CDM_OP_SWD_DMI_32            0x73U
#define QCOM_CAM_CDM_OP_SWD_DMI_64            0x74U

/* ---- Complete 17-Client Titan reg-cam-base IDs (relative to 0x0AC00000, kalama-camera.dtsi) ---- */
#define QCOM_CAM_CDM_BASE_IFE0             0x062000U
#define QCOM_CAM_CDM_BASE_IFE1             0x071000U
#define QCOM_CAM_CDM_BASE_IFE2             0x080000U
#define QCOM_CAM_CDM_BASE_IFE_LITE0        0x0CA000U
#define QCOM_CAM_CDM_BASE_IFE_LITE1        0x0CE000U
#define QCOM_CAM_CDM_BASE_SFE0             0x09E000U
#define QCOM_CAM_CDM_BASE_SFE1             0x0A6000U
#define QCOM_CAM_CDM_BASE_CSID_TOP         0x0B6000U
#define QCOM_CAM_CDM_BASE_CSID0            0x0B7000U
#define QCOM_CAM_CDM_BASE_CSID1            0x0B9000U
#define QCOM_CAM_CDM_BASE_CSID2            0x0BB000U
#define QCOM_CAM_CDM_BASE_CSID_LITE0       0x0CA000U
#define QCOM_CAM_CDM_BASE_CSID_LITE1       0x0CE000U
#define QCOM_CAM_CDM_BASE_BPS              0x02C000U
#define QCOM_CAM_CDM_BASE_IPE0             0x042000U
#define QCOM_CAM_CDM_BASE_JPEG_ENC0        0x02A000U
#define QCOM_CAM_CDM_BASE_JPEG_DMA0        0x02B000U

/* ---- RT-CDM 2.1 CHANGE_BASE IDs (reg-cam-base - rt-wrapper-base) ----
 * Verified verbatim from Xiaomi 13 camera.ko cam_vfe_top_ver4_mux_get_base (0xbb970..0xbb984),
 * cam_ife_csid_get_base (0x78350..0x78364), and kalama-camera.dtsi rt-wrapper-base:
 *   - RT-CDM0..2 (Full IFE0..2, SFE0..1, CSID0..2) live inside RT wrapper @ 0x062000
 *   - RT-CDM3..4 (IFE_LITE0..1, CSID_LITE0..1) live inside Lite RT wrapper @ 0x0CA000
 * Passing raw 0x062000 to RT-CDM0 adds 0x062000 twice (0x0ACC4xxx unmapped -> NOC hard reset!). */
#define QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE  0x062000U
#define QCOM_CAM_CDM_RT_WRAPPER_LITE_BASE  0x0CA000U
#define QCOM_CAM_RT_CDM_BASE_IFE0          (QCOM_CAM_CDM_BASE_IFE0       - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x000000 */
#define QCOM_CAM_RT_CDM_BASE_IFE1          (QCOM_CAM_CDM_BASE_IFE1       - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x00F000 */
#define QCOM_CAM_RT_CDM_BASE_IFE2          (QCOM_CAM_CDM_BASE_IFE2       - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x01E000 */
#define QCOM_CAM_RT_CDM_BASE_SFE0          (QCOM_CAM_CDM_BASE_SFE0       - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x03C000 */
#define QCOM_CAM_RT_CDM_BASE_SFE1          (QCOM_CAM_CDM_BASE_SFE1       - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x044000 */
#define QCOM_CAM_RT_CDM_BASE_CSID_TOP      (QCOM_CAM_CDM_BASE_CSID_TOP   - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x054000 */
#define QCOM_CAM_RT_CDM_BASE_CSID0         (QCOM_CAM_CDM_BASE_CSID0      - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x055000 */
#define QCOM_CAM_RT_CDM_BASE_CSID1         (QCOM_CAM_CDM_BASE_CSID1      - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x057000 */
#define QCOM_CAM_RT_CDM_BASE_CSID2         (QCOM_CAM_CDM_BASE_CSID2      - QCOM_CAM_CDM_RT_WRAPPER_FULL_BASE) /* 0x059000 */
#define QCOM_CAM_RT_CDM_BASE_IFE_LITE0     (QCOM_CAM_CDM_BASE_IFE_LITE0  - QCOM_CAM_CDM_RT_WRAPPER_LITE_BASE) /* 0x000000 */
#define QCOM_CAM_RT_CDM_BASE_IFE_LITE1     (QCOM_CAM_CDM_BASE_IFE_LITE1  - QCOM_CAM_CDM_RT_WRAPPER_LITE_BASE) /* 0x004000 */
#define QCOM_CAM_RT_CDM_BASE_CSID_LITE0    (QCOM_CAM_CDM_BASE_CSID_LITE0 - QCOM_CAM_CDM_RT_WRAPPER_LITE_BASE) /* 0x000000 */
#define QCOM_CAM_RT_CDM_BASE_CSID_LITE1    (QCOM_CAM_CDM_BASE_CSID_LITE1 - QCOM_CAM_CDM_RT_WRAPPER_LITE_BASE) /* 0x004000 */

/* Titan 780 CSID RUP_AUP_CMD offset (used by qcom_cam_cdm_emit_csid_rup) */
#define QCOM_CAM_CDM_CSID_RUP_AUP_OFF      0x0018U
/* Standard Titan 780 distributed DMI/IQ module header offsets relative to module_base */
#define QCOM_CAM_CDM_MOD_DMI_CFG_OFF       0x0008U
#define QCOM_CAM_CDM_MOD_CFG_OFF           0x0058U
#define QCOM_CAM_CDM_MOD_CORE_CFG_OFF      0x005CU
#define QCOM_CAM_CDM_MOD_LUT_BANK_SEL_OFF  0x0060U

typedef struct QcomCamCdmBuf {
    uint32_t *words;
    uint32_t  cap_words;
    uint32_t  len_words;
    int32_t   error;
} QcomCamCdmBuf;

typedef struct QcomCamCdmRegPair {
    uint32_t offset;
    uint32_t value;
} QcomCamCdmRegPair;

typedef struct QcomCamCdmBlEntry {
    uint32_t iova;
    uint32_t byte_len;
    uint8_t  arb_en;
    uint8_t  pad[3];
} QcomCamCdmBlEntry;

typedef struct QcomCamCdmDiag {
    uint32_t debug_status;
    uint32_t wait_status;
    uint32_t comp_wait_status0;
    uint32_t comp_wait_status1;
    uint32_t current_bl_base;
    uint32_t current_bl_len;
    uint32_t current_ahb_base;
    uint32_t last_ahb_addr;
    uint32_t last_ahb_data;
    uint32_t last_bad_ahb_addr;
    uint32_t last_bad_ahb_data;
    uint32_t icl_status;
    uint32_t icl_last_inv_bl_base;
    uint32_t icl_data[4];
} QcomCamCdmDiag;

typedef struct QcomCamCdmIrqEvent {
    uint32_t ctx_status;
    uint32_t fifo_status[QCOM_CAM_CDM_FIFO_COUNT];
    uint8_t  inline_cookie[QCOM_CAM_CDM_FIFO_COUNT];
    uint8_t  inline_mask;
    uint8_t  bl_done_mask;
    uint8_t  rst_done_mask;
    uint8_t  err_mask;
    int      handled;
} QcomCamCdmIrqEvent;

typedef struct QcomCamCdmEngine {
    const QcomCamOps *ops;
    void            (*dma_wmb)(void *ctx);
    void             *wmb_ctx;
    uint32_t          region;
    uint32_t          hw_version;
    uint32_t          core_cfg;
    uint8_t           fifo_depth[QCOM_CAM_CDM_FIFO_COUNT];
    uint8_t           bl_tag[QCOM_CAM_CDM_FIFO_COUNT];
    uint8_t           initialized;
    uint8_t           pad[3];
    uint32_t          rst_done;     /* Set by the interrupt handler, waited for by the reset */
    uint32_t          rst_timeouts;
    uint32_t          err_cnt;
    uint32_t          err_status;   /* IRQ_STATUS of the last error */
    uint32_t          err_handled;  /* err_cnt at the last recovery */
    uint32_t          err_pending;  /* Command buffers in FIFO 0 at the last recovery from an error */
    QcomCamCdmDiag    err_diag;     /* Registers at that point, before the reset clears them */
} QcomCamCdmEngine;

/* ---- Hardware Engine Lifecycle, Submission, IRQ & Recovery ---- */
int      qcom_cam_cdm_init(QcomCamCdmEngine *eng, const QcomCamOps *ops, uint32_t region,
                           const uint8_t fifo_depths[QCOM_CAM_CDM_FIFO_COUNT],
                           void (*dma_wmb)(void *ctx), void *wmb_ctx);
int      qcom_cam_cdm_reset(QcomCamCdmEngine *eng, int full_fifo_reset);
int      qcom_cam_cdm_reset_embedded(const QcomCamOps *ops, uint32_t region);
void     qcom_cam_cdm_dump_diag(const QcomCamCdmEngine *eng, QcomCamCdmDiag *out);
int      qcom_cam_cdm_pause_and_recover(QcomCamCdmEngine *eng, QcomCamCdmDiag *diag_out);
int      qcom_cam_cdm_recover_error(QcomCamCdmEngine *eng);
uint32_t qcom_cam_cdm_fifo_pending(const QcomCamCdmEngine *eng, uint32_t fifo_idx);
int      qcom_cam_cdm_submit_bl(QcomCamCdmEngine *eng, uint32_t fifo_idx,
                                const QcomCamCdmBlEntry *bls, uint32_t bl_cnt);
int      qcom_cam_cdm_handle_irq(QcomCamCdmEngine *eng, QcomCamCdmIrqEvent *ev);

/* ---- Binary CDM 2.1 Command-Buffer Builder ---- */
void     qcom_cam_cdm_buf_init(QcomCamCdmBuf *buf, uint32_t *words, uint32_t cap_words);
uint32_t qcom_cam_cdm_buf_bytes(const QcomCamCdmBuf *buf);

int      qcom_cam_cdm_emit_change_base(QcomCamCdmBuf *buf, uint32_t cam_ahb_base);
int      qcom_cam_cdm_emit_reg_cont(QcomCamCdmBuf *buf, uint32_t reg_offset,
                                    const uint32_t *values, uint32_t count);
int      qcom_cam_cdm_emit_reg_random(QcomCamCdmBuf *buf, const QcomCamCdmRegPair *pairs, uint32_t count);
int      qcom_cam_cdm_emit_dmi(QcomCamCdmBuf *buf, uint8_t dmi_opcode, uint32_t lut_iova_32,
                               uint32_t byte_len, uint8_t dmi_sel, uint32_t dmi_cfg_off);
int      qcom_cam_cdm_emit_buff_indirect(QcomCamCdmBuf *buf, uint32_t indirect_iova_32, uint32_t byte_len);
int      qcom_cam_cdm_emit_gen_irq(QcomCamCdmBuf *buf, uint32_t fifo_idx, uint8_t cookie, int arb_en);
int      qcom_cam_cdm_emit_wait_event(QcomCamCdmBuf *buf, int implicit_wait, uint8_t event_id,
                                      uint8_t event_mask, uint32_t reg_offset, uint32_t expected_data);
int      qcom_cam_cdm_emit_perf_ctrl(QcomCamCdmBuf *buf, uint32_t perf_ctrl_mask);
int      qcom_cam_cdm_emit_wait_comp_event(QcomCamCdmBuf *buf, uint32_t mask1, uint32_t mask2);
int      qcom_cam_cdm_emit_clear_comp_event(QcomCamCdmBuf *buf, uint32_t mask1, uint32_t mask2);
int      qcom_cam_cdm_emit_wait_prefetch_disable(QcomCamCdmBuf *buf, uint8_t event_id,
                                                 uint32_t mask1, uint32_t mask2);
int      qcom_cam_cdm_emit_swd_dmi(QcomCamCdmBuf *buf, int is_64bit, uint8_t dmi_sel,
                                   uint32_t dmi_cfg_off, const uint32_t *payload_words, uint32_t word_cnt);

/* Titan 780 atomic CSID RUP_AUP_CMD & ping-pong LUT bank helpers */
int      qcom_cam_cdm_emit_csid_rup(QcomCamCdmBuf *buf, uint32_t csid_cam_base, uint32_t rup_aup_cmd);
uint32_t qcom_cam_cdm_next_lut_bank(uint32_t frame_seq);
int      qcom_cam_cdm_emit_lut_bank_sel(QcomCamCdmBuf *buf, uint32_t module_base, uint32_t lut_bank);
int      qcom_cam_cdm_emit_module_lut_header(QcomCamCdmBuf *buf, uint32_t module_base,
                                             uint32_t module_cfg, uint32_t core_cfg, uint32_t lut_bank);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_CDM_H */
