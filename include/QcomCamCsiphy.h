/*
 * QcomCamCsiphy.h - Qualcomm SM8550 CSIPHY 3PH Gen2 D-PHY and C-PHY receiver driver.
 */
#ifndef QCOM_CAM_CSIPHY_H
#define QCOM_CAM_CSIPHY_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CSIPHY_SM8550_CMN_OFF         0x1000U
#define CSIPHY_SM8550_CMN_CTRL(n)     (CSIPHY_SM8550_CMN_OFF + 4U * (n))
#define CSIPHY_SM8550_DEFAULT_TIMER   400000000ULL /* 400 MHz CSIxPHYTIMER */
#define CSIPHY_SM8550_DEFAULT_SETTLE  0x1DU

typedef enum QcomCamCsiphyParamType {
    CSIPHY_PARAM_DEFAULT           = 0,
    CSIPHY_PARAM_SETTLE_CNT_LOWER  = 1,
    CSIPHY_PARAM_SETTLE_CNT_HIGHER = 2,
} QcomCamCsiphyParamType;

typedef struct QcomCamCsiphyReg {
    uint16_t addr;
    uint8_t  val;
    uint8_t  delay_us;
    uint8_t  type;
} QcomCamCsiphyReg;

uint8_t qcom_cam_csiphy_settle_cnt(uint64_t link_freq_hz, uint64_t timer_clk_hz);
uint8_t qcom_cam_csiphy_lane_mask(uint8_t lane_cnt, const uint8_t *lane_pos);

void qcom_cam_csiphy_enable_with_settle(const QcomCamOps *ops, uint32_t region,
                                        uint8_t lane_cnt, const uint8_t *lane_pos,
                                        uint8_t settle_cnt);
void qcom_cam_csiphy_enable(const QcomCamOps *ops, uint32_t region,
                            uint8_t lane_cnt, const uint8_t *lane_pos,
                            uint64_t link_freq_hz, uint64_t timer_clk_hz);
void qcom_cam_csiphy_enable_cphy(const QcomCamOps *ops, uint32_t region);
void qcom_cam_csiphy_disable(const QcomCamOps *ops, uint32_t region);

const QcomCamCsiphyReg *qcom_cam_csiphy_sm8550_regs(uint32_t *out_count);
const QcomCamCsiphyReg *qcom_cam_csiphy_fuxi_cphy_regs(uint32_t *out_count);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_CSIPHY_H */
