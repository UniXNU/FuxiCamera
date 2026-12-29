/*
 * QcomCamJpeg.h - JPEG encoder core of Titan 780 (jpegenc0, 0x0AC2A000).
 *
 * Reset, start and interrupt registers: MiCode camera-kernel cam_jpeg_enc_780_hw_info_ver_4_2_0.h and jpeg_enc_core.c.
 * Image registers: CamX::JPEGEncConfig::Execute (camera.qcom.so 0xc4ad40) for a linear NV12 image without scaling; the
 * addresses in this file's comments are of that library.
 *
 * The core writes the entropy-coded data and the EOI marker. The markers before them are the caller's, as in
 * CamX::JPEGEXIFComposer (EmitFrameHeader 0x1257520, EmitScanHeader 0x1257c40).
 */
#ifndef QCOM_CAM_JPEG_H
#define QCOM_CAM_JPEG_H

#include "QcomCamHw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Interrupt status bits (cam_jpeg_enc_780_hw_info_ver_4_2_0.h) */
#define QCOM_CAM_JPEG_IRQ_FRAME_DONE   0x00000001U
#define QCOM_CAM_JPEG_IRQ_BUS_ERROR    0x00000800U
#define QCOM_CAM_JPEG_IRQ_RESET_ACK    0x10000000U
#define QCOM_CAM_JPEG_IRQ_VIOLATION    0x20000000U
#define QCOM_CAM_JPEG_IRQ_ERROR        (QCOM_CAM_JPEG_IRQ_BUS_ERROR | QCOM_CAM_JPEG_IRQ_VIOLATION)

#define QCOM_CAM_JPEG_QUANT_COUNT      64U
#define QCOM_CAM_JPEG_HEADER_BYTES     589U  /* SOI, DQT, SOF0, DHT, SOS */
#define QCOM_CAM_JPEG_STRIDE_ALIGN     64U   /* CMPhoto's RowAlignment for its encoder input (24A446 0x1a65457f0) */

typedef struct QcomCamJpegImage {
    uint32_t        width;         /* even */
    uint32_t        height;        /* even */
    uint32_t        stride;        /* of both planes */
    uint32_t        luma_iova;
    uint32_t        chroma_iova;   /* Cb first */
    uint32_t        out_iova;
    const uint16_t *luma_quant;    /* 64 entries of 1 to 255, by rows */
    const uint16_t *chroma_quant;
} QcomCamJpegImage;

/* The bytes the core is told it may write for an image (register 0x0E8). */
uint32_t qcom_cam_jpeg_limit(uint32_t width, uint32_t height);

/* 0 when the core takes an image of this geometry. */
int      qcom_cam_jpeg_check(uint32_t width, uint32_t height, uint32_t stride);

/* 0 once the core's clock runs. Its registers must not be read or written before. */
int      qcom_cam_jpeg_clock(const QcomCamOps *ops, int on);
void     qcom_cam_jpeg_reset(const QcomCamOps *ops);
int      qcom_cam_jpeg_program(const QcomCamOps *ops, const QcomCamJpegImage *img);
void     qcom_cam_jpeg_start(const QcomCamOps *ops);
void     qcom_cam_jpeg_stop(const QcomCamOps *ops);

/* The pending interrupt bits, acknowledged. With FRAME_DONE, *out_bytes is the size of the data. */
uint32_t qcom_cam_jpeg_irq(const QcomCamOps *ops, uint32_t *out_bytes);

/* The markers of a 4:2:0 image up to its first entropy-coded byte; their size, or 0 when cap is too small. */
size_t   qcom_cam_jpeg_header(uint8_t *out, size_t cap, uint32_t width, uint32_t height,
                              const uint16_t *luma_quant, const uint16_t *chroma_quant);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CAM_JPEG_H */
