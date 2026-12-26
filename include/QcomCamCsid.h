/*
 * QcomCamCsid.h - Qualcomm SM8550 Titan 780 CSID0/1/2 (Full IPP/PPP/RDI) & CSID_LITE0/1 CSI-2 decoder.
 */
#ifndef QCOM_CAM_CSID_H
#define QCOM_CAM_CSID_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CSID780_HW_VERSION            0x0000U
#define CSID780_RST_CFG               0x000CU
#define CSID780_RST_MODE              (1U << 0)
#define CSID780_RST_LOCATION          (1U << 4)
#define CSID780_RST_CMD               0x0010U
#define CSID780_SELECT_HW_RST         (1U << 0)
#define CSID780_SELECT_IRQ_RST        (1U << 2)
#define CSID780_IRQ_CMD               0x0014U
#define CSID780_IRQ_CMD_CLEAR         (1U << 0)
#define CSID780_RUP_AUP_CMD           0x0018U
#define CSID780_RUP_AUP_IPP           0x00010001U /* RUP bit[0] | AUP bit[16] */
#define CSID780_RUP_AUP_PPP           0x00040004U /* RUP bit[2] | AUP bit[18] */
#define CSID780_RUP_AUP_RDI(rdi)      ((1U << 4 | 1U << 20) << (rdi))

#define CSID780_WRAPPER_IO_PATH_CFG0(k) (0x0000U + 0x0004U * (k))
#define CSID780_WRAPPER_OUTPUT_IFE_EN   0x00000101U /* OUTPUT_IFE_EN (0x100) | INTERNAL_CSID (1) */

#define CSID780_TOP_IRQ_STATUS        0x007CU
#define CSID780_TOP_IRQ_RESET_DONE    (1U << 0)
#define CSID780_TOP_IRQ_RX            (1U << 2)
#define CSID780_TOP_IRQ_IPP           (1U << 4)
#define CSID780_TOP_IRQ_PPP           (1U << 6)
#define CSID780_TOP_IRQ_RDI_SHIFT     8U
#define CSID780_TOP_IRQ_RDI(i)        (1U << (CSID780_TOP_IRQ_RDI_SHIFT + (i)))
/* Verified verbatim in Xiaomi 13 camera.ko cam_ife_csid_780_cmn_reg_info+0x264 = 0x2000
 * and cam_ife_csid_ver2_start (0x83b48): TOP_IRQ bit 13 routes BUF_DONE (0x008C) to CSID IRQ! */
#define CSID780_TOP_IRQ_BUF_DONE      (1U << 13)
#define CSID780_TOP_IRQ_MASK          0x0080U
#define CSID780_TOP_IRQ_CLEAR         0x0084U

#define CSID780_BUF_DONE_IRQ_STATUS   0x008CU
#define CSID780_BUF_DONE_IRQ_MASK     0x0090U
#define CSID780_BUF_DONE_IRQ_CLEAR    0x0094U
#define CSID780_LITE_BUF_DONE_SHIFT   1U
#define CSID780_FULL_BUF_DONE_SHIFT   14U
#define CSID780_LITE_BUF_DONE_RDI(i)  (1U << (CSID780_LITE_BUF_DONE_SHIFT + (i)))
#define CSID780_FULL_BUF_DONE_RDI(i)  (1U << (CSID780_FULL_BUF_DONE_SHIFT + (i)))
/* Full IFE780 BUS_WR hardwired comp_grp 0..11 BUF_DONE bits (vfe780_bus_hw_info WM[0..26].comp_grp):
 *   0=VIDEO_FULL (WM0..3), 1=DISPLAY_FULL (WM4..7), 2=FD (WM8..9), 3=PIXEL_RAW/LTM (WM10,26),
 *   4=BE0/BHIST0 (WM11..12), 5=TINTLESS_BG (WM13), 6=AWB_BG/BFW (WM14..15), 7=CAF (WM16),
 *   8=BHIST (WM17), 9=BAYER_RS (WM18), 10=IHIST (WM19), 11=PDAF (WM20..22). */
#define CSID780_FULL_BUF_DONE_COMP(g) (1U << (g))

#define CSID780_RX_IRQ_STATUS         0x009CU
#define CSID780_RX_IRQ_MASK           0x00A0U
#define CSID780_RX_IRQ_CLEAR          0x00A4U

#define CSID780_IPP_IRQ_STATUS        0x00ACU
#define CSID780_IPP_IRQ_MASK          0x00B0U
#define CSID780_IPP_IRQ_CLEAR         0x00B4U
#define CSID780_IPP_IRQ_SET           0x00B8U

#define CSID780_PPP_IRQ_STATUS        0x00CCU
#define CSID780_PPP_IRQ_MASK          0x00D0U
#define CSID780_PPP_IRQ_CLEAR         0x00D4U
#define CSID780_PPP_IRQ_SET           0x00D8U

#define CSID780_RDI_IRQ_STATUS(i)     (0x00ECU + 0x10U * (i))
#define CSID780_RDI_IRQ_MASK(i)       (0x00F0U + 0x10U * (i))
#define CSID780_RDI_IRQ_CLEAR(i)      (0x00F4U + 0x10U * (i))

#define CSID780_PATH_IRQ_SOF           (1U << 2)
#define CSID780_PATH_IRQ_EOF           (1U << 3)
#define CSID780_PATH_IRQ_EPOCH0        (1U << 4)
#define CSID780_PATH_IRQ_EPOCH1        (1U << 5)
#define CSID780_PATH_IRQ_FIFO_OVERFLOW (1U << 12)
#define CSID780_PATH_IRQ_INPUT_EOF     (1U << 13)
#define CSID780_PATH_IRQ_RUP_DONE      (1U << 23)
#define CSID780_RDI_IRQ_RUP_DONE       CSID780_PATH_IRQ_RUP_DONE

#define CSID780_RX_CFG0               0x0200U
#define CSID780_RX_CFG0_PHY_MODE_CPHY (1U << 24)
#define CSID780_RX_CFG1               0x0204U
#define CSID780_RX_CFG1_ECC_EN        (1U << 0)
#define CSID780_RX_CFG1_VC_MODE       (1U << 2)
#define CSID780_RX_TOTAL_PKTS_RCVD    0x020CU

/* Full CSID 780 IPP (+0x0300) and PPP (+0x0B00) pixel paths (camera.ko cam_ife_csid_780_{ipp,ppp}_reg_info) */
#define CSID780_IPP_BASE              0x0300U
#define CSID780_PPP_BASE              0x0B00U
#define CSID780_PXL_CFG0(b)           ((b) + 0x00U)
#define CSID780_PXL_CTRL(b)           ((b) + 0x04U)
#define CSID780_PXL_MULTI_VC_DT0(b)   ((b) + 0x08U)
#define CSID780_PXL_MULTI_VC_DT1(b)   ((b) + 0x0CU)
#define CSID780_PXL_CFG1(b)           ((b) + 0x10U)
#define CSID780_PXL_H_CROP(b)         ((b) + 0x18U)
#define CSID780_PXL_V_CROP(b)         ((b) + 0x1CU)
#define CSID780_PXL_FRM_DROP_PAT(b)   ((b) + 0x30U)
#define CSID780_PXL_FRM_DROP_PER(b)   ((b) + 0x34U)
#define CSID780_PXL_IRQ_SUB_PAT(b)    ((b) + 0x38U)
#define CSID780_PXL_IRQ_SUB_PER(b)    ((b) + 0x3CU)
#define CSID780_PXL_EPOCH0_CFG(b)     ((b) + 0x48U)
#define CSID780_PXL_EPOCH1_CFG(b)     ((b) + 0x4CU)
#define CSID780_PXL_FMT_MEAS_CFG0(b)  ((b) + 0x5CU)
#define CSID780_PXL_FMT_MEAS_H(b)     ((b) + 0x64U)
#define CSID780_PXL_FMT_MEAS_V(b)     ((b) + 0x68U)
#define CSID780_PXL_TS_CURR0_SOF(b)   ((b) + 0x98U)
#define CSID780_PXL_TS_CURR1_SOF(b)   ((b) + 0x9CU)
#define CSID780_PXL_TS_PREV0_SOF(b)   ((b) + 0xA0U)
#define CSID780_PXL_TS_PREV1_SOF(b)   ((b) + 0xA4U)
#define CSID780_PXL_TS_CURR0_EOF(b)   ((b) + 0xA8U)
#define CSID780_PXL_TS_CURR1_EOF(b)   ((b) + 0xACU)
#define CSID780_PXL_TS_PREV0_EOF(b)   ((b) + 0xB0U)
#define CSID780_PXL_TS_PREV1_EOF(b)   ((b) + 0xB4U)

#define CSID780_PXL_CFG0_FMT_MEAS_EN  (1U << 1)
#define CSID780_PXL_CFG0_TS_EN        (1U << 6)
#define CSID780_PXL_CFG0_TS_STB_EOF   (1U << 8)
#define CSID780_PXL_CFG0_EN           (1U << 31)
#define CSID780_PXL_CFG1_H_CROP_EN    (1U << 0)
#define CSID780_PXL_CFG1_V_CROP_EN    (1U << 1)
#define CSID780_PXL_CTRL_RESUME_FRAME 1U
#define CSID780_PXL_CTRL_HALT_FRAME   2U
#define CSID780_PXL_CTRL_HALT_IMMED   3U

#define CSID780_RDI_CFG0(i)           (0x0500U + 0x100U * (i))
#define CSID780_RDI_CTRL(i)           (0x0504U + 0x100U * (i))
#define CSID780_RDI_CFG1(i)           (0x0510U + 0x100U * (i))
#define CSID780_RDI_IRQ_SUB_PAT(i)    (0x0548U + 0x100U * (i))
#define CSID780_RDI_IRQ_SUB_PER(i)    (0x054CU + 0x100U * (i))
#define CSID780_RDI_TS_CURR0_SOF(i)   (0x0594U + 0x100U * (i))
#define CSID780_RDI_TS_CURR1_SOF(i)   (0x0598U + 0x100U * (i))
#define CSID780_RDI_TS_PREV0_SOF(i)   (0x059CU + 0x100U * (i))
#define CSID780_RDI_TS_PREV1_SOF(i)   (0x05A0U + 0x100U * (i))
#define CSID780_RDI_TS_CURR0_EOF(i)   (0x05A4U + 0x100U * (i))
#define CSID780_RDI_TS_CURR1_EOF(i)   (0x05A8U + 0x100U * (i))
#define CSID780_RDI_TS_PREV0_EOF(i)   (0x05ACU + 0x100U * (i))
#define CSID780_RDI_TS_PREV1_EOF(i)   (0x05B0U + 0x100U * (i))

#define CSID780_RDI_CFG0_TS_EN        (1U << 6)
#define CSID780_RDI_CFG0_TS_STB_SEL   (1U << 8)
#define CSID780_RDI_CFG0_EN           (1U << 31)
#define CSID780_RDI_CTRL_START        (1U << 0)

/* Decode format encodings verified from camera.ko cam_ife_csid_get_format_ipp_ppp (0x776d8) */
#define CSID780_DECODE_RAW6           0x0U
#define CSID780_DECODE_RAW8           0x1U
#define CSID780_DECODE_RAW10          0x2U
#define CSID780_DECODE_RAW12          0x3U
#define CSID780_DECODE_RAW14          0x4U
#define CSID780_DECODE_RAW16          0x5U
#define CSID780_DECODE_RAW20          0x6U
#define CSID780_DECODE_PLAIN16        0xDU
#define CSID780_DECODE_PAYLOAD_ONLY   0xFU

#define CSID780_DT_RAW8               0x2AU
#define CSID780_DT_RAW10              0x2BU
#define CSID780_DT_RAW12              0x2CU
#define CSID780_DT_PDAF               0x30U
#define CSID780_PHY_SEL_BASE_IDX      1U

/* 19.2 MHz Always-On QTimer domain shared across CSID780 SOF latch, CNTVCT_EL0, and QSH Gyro */
#define CSID780_QTIMER_FREQ_HZ        19200000ULL

typedef enum QcomCamCsidPath {
    QCOM_CAM_CSID_PATH_IPP  = 0,
    QCOM_CAM_CSID_PATH_PPP  = 1,
    QCOM_CAM_CSID_PATH_RDI0 = 2,
    QCOM_CAM_CSID_PATH_RDI1 = 3,
    QCOM_CAM_CSID_PATH_RDI2 = 4,
    QCOM_CAM_CSID_PATH_RDI3 = 5,
    QCOM_CAM_CSID_PATH_RDI4 = 6
} QcomCamCsidPath;

typedef struct QcomCamCsidPxlConfig {
    uint8_t  csiphy_id;
    uint8_t  lane_cnt;
    uint16_t lane_assign;
    uint8_t  vc;
    uint8_t  data_type;
    uint8_t  decode_format;  /* CSID780_DECODE_RAW10 (0x2), RAW12 (0x3), RAW8 (0x1) */
    uint8_t  is_cphy;
    uint8_t  is_ppp;         /* 0 = IPP (+0x0300), 1 = PPP (+0x0B00) */
    uint8_t  h_crop_en;
    uint8_t  v_crop_en;
    uint8_t  ts_stb_eof;     /* 0 = latch 19.2 MHz QTimer on SOF (default), 1 = EOF */
    uint16_t first_pixel;
    uint16_t last_pixel;
    uint16_t first_line;
    uint16_t last_line;
    uint16_t epoch0_line;    /* 0 -> auto height/2 */
    uint16_t epoch1_line;    /* 0 -> auto height-32 */
} QcomCamCsidPxlConfig;

typedef struct QcomCamCsidConfig {
    uint8_t  csiphy_id;
    uint8_t  lane_cnt;
    uint16_t lane_assign;
    uint8_t  rdi;
    uint8_t  vc;
    uint8_t  data_type;
    uint8_t  is_cphy;
} QcomCamCsidConfig;

typedef struct QcomCamCsidIrqEvent {
    uint32_t top_status;
    uint32_t rx_status;
    uint32_t buf_done_status;
    uint32_t rdi_status;
    uint32_t rdi_statuses[4];
    uint32_t buf_done_rdi_mask;
    uint32_t rup_done_rdi_mask;
    int      reset_done;
    int      rup_done;
    int      buf_done;
    int      handled;
    uint32_t ipp_status;
    uint32_t ppp_status;
    int      ipp_sof;
    int      ipp_eof;
    int      ipp_epoch0;
    int      ipp_rup_done;
    int      ppp_rup_done;
} QcomCamCsidIrqEvent;

/* Full CSID0/1/2 IPP/PPP + 19.2 MHz QTimer SOF/EOF APIs */
int      qcom_cam_csid_reset_ex(const QcomCamOps *ops, uint32_t region, int is_lite,
                                int enable_ipp, int enable_ppp, uint32_t rdi_mask,
                                uint32_t buf_done_mask, volatile int32_t *external_rst_done,
                                uint32_t *out_version);
int      qcom_cam_csid_configure_pxl(const QcomCamOps *ops, uint32_t region, uint8_t csid_hw_idx,
                                     const QcomCamCsidPxlConfig *cfg, int configure_rx, int enable);
void     qcom_cam_csid_stop_pxl(const QcomCamOps *ops, uint32_t region, int is_ppp, int immediate);
void     qcom_cam_csid_rup_aup_ex(const QcomCamOps *ops, uint32_t region,
                                  int include_ipp, int include_ppp, uint32_t rdi_mask);
int      qcom_cam_csid_handle_irq_ex(const QcomCamOps *ops, uint32_t region, int is_lite,
                                     int check_ipp, int check_ppp, uint32_t rdi_mask,
                                     QcomCamCsidIrqEvent *ev);
int      qcom_cam_csid_read_sof_qtimer(const QcomCamOps *ops, uint32_t region, QcomCamCsidPath path,
                                       uint64_t *out_curr_ticks, uint64_t *out_prev_ticks);
int      qcom_cam_csid_read_eof_qtimer(const QcomCamOps *ops, uint32_t region, QcomCamCsidPath path,
                                       uint64_t *out_curr_ticks, uint64_t *out_prev_ticks);
uint64_t qcom_cam_csid_qtimer_to_ns(uint64_t ticks);

/* Multi-RDI & Full/Lite CSID (CSID0/1/2 + CSID_LITE0/1) APIs */
int  qcom_cam_csid_reset_multi(const QcomCamOps *ops, uint32_t region, int is_lite, uint32_t rdi_mask,
                               volatile int32_t *external_rst_done, uint32_t *out_version);
void qcom_cam_csid_configure_multi(const QcomCamOps *ops, uint32_t region, uint8_t csid_hw_idx, int is_lite,
                                   const QcomCamCsidConfig *rdi_cfgs, uint32_t rdi_cnt, int enable);
/* Configure an auxiliary RDI path (e.g. RDI1 PDAF) alongside an active IPP path without rewriting RX_CFG0/1. */
void qcom_cam_csid_configure_rdi_aux(const QcomCamOps *ops, uint32_t region,
                                     const QcomCamCsidConfig *cfg, int enable);
void qcom_cam_csid_stop_multi(const QcomCamOps *ops, uint32_t region, uint32_t rdi_mask);
void qcom_cam_csid_rup_aup_mask(const QcomCamOps *ops, uint32_t region, uint32_t rdi_mask);
int  qcom_cam_csid_handle_irq_multi(const QcomCamOps *ops, uint32_t region, int is_lite,
                                    uint32_t rdi_mask, QcomCamCsidIrqEvent *ev);

/* Backward-compatible single-RDI CSID_LITE APIs */
int  qcom_cam_csid_reset(const QcomCamOps *ops, uint32_t region, uint8_t rdi,
                         volatile int32_t *external_rst_done, uint32_t *out_version);
void qcom_cam_csid_configure_stream(const QcomCamOps *ops, uint32_t region,
                                    const QcomCamCsidConfig *cfg, int enable);
void qcom_cam_csid_stop(const QcomCamOps *ops, uint32_t region, uint8_t rdi);
void qcom_cam_csid_rup_aup(const QcomCamOps *ops, uint32_t region, uint8_t rdi);
int  qcom_cam_csid_handle_irq(const QcomCamOps *ops, uint32_t region, uint8_t rdi,
                              QcomCamCsidIrqEvent *ev);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_CSID_H */
