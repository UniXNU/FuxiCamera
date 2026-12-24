/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * FuxiAppleH16CamIn.h - Public kernel entry point and telemetry/diagnostics for the
 * pure-kernel AppleH16CamIn / AppleH16CamInUserClient bridge in UniXNU/FuxiCamera.
 */
#ifndef FUXI_APPLE_H16_CAMIN_H
#define FUXI_APPLE_H16_CAMIN_H

#include <stdint.h>
#include "FuxiAppleH16Abi.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Telemetry exported for board diagnostics:
 *   [0]  service state (1 = registered, <0 = error, 0 = not started)
 *   [1]  active platformID (e.g. 0x63 V57AP or h16-plat= override)
 *   [2]  user-client opens
 *   [3]  PowerOn count (fPowerUpCount)
 *   [4]  externalMethod calls total
 *   [5]  SEL 10 (ISP_SendCommand) calls
 *   [6]  SEL 6  (ISP_SendBuffers) items queued
 *   [7]  async buffer completions delivered via sendAsyncResult64
 *   [8]  SEL 54 (StartCamera) calls
 *   [9]  SEL 55 (StopCamera) calls
 *   [10] SEL 81 (PreMapClientSurface) calls
 *   [11] SEL 96 (SetStrobeState) calls
 *   [12] last SEL 10 CISP_CMD opcode
 *   [13] last externalMethod selector
 *   [14] active streaming channel mask
 *   [15] IOSurfaceRoot resolved (1/0)
 */
extern volatile int32_t native_h16_stats[16];

/* Register AppleH16CamIn + AppleH16CamInUserClient on /arm-io/isp (late-init safe). */
void fuxi_apple_h16_camin_start(void);

/* Copy snapshot of the 16 summary counters above. */
void fuxi_apple_h16_get_stats(int32_t out_stats[16]);

/* Copy chronological snapshot (oldest -> newest) of up to 64 (sel/op, ch, rc) events. */
uint32_t fuxi_apple_h16_get_diag_ring(FuxiH16DiagEntry *out_entries, uint32_t max_entries);

/* Format compact bounded opcode histogram + recent ops + fail counters (freestanding). */
uint32_t fuxi_apple_h16_format_diag(char *out_buf, uint32_t max_len);

#ifdef __cplusplus
}
#endif

#endif /* FUXI_APPLE_H16_CAMIN_H */
