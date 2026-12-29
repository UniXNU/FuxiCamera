/*
 * QcomCamJpeg.c - JPEG encoder core of Titan 780. Sources of the values: QcomCamJpeg.h.
 */
#include "QcomCamJpeg.h"

/* cam_jpeg_enc_780_hw_info_ver_4_2_0.h */
#define JPEG_RESET_CMD        0x008U
#define JPEG_CORE_CFG         0x00CU
#define JPEG_HW_CMD           0x010U
#define JPEG_INT_MASK         0x018U
#define JPEG_INT_CLR          0x01CU
#define JPEG_INT_STATUS       0x020U
#define JPEG_ENCODE_SIZE      0x180U
#define JPEG_RESET_ALL        0x200320D3U
#define JPEG_CMD_START        0x00000001U
#define JPEG_CMD_STOP         0x00000002U

#define JPEG_IN_LUMA          0x038U
#define JPEG_IN_CHROMA        0x044U
#define JPEG_OUT              0x0CCU
#define JPEG_TABLE_SELECT     0x298U
#define JPEG_TABLE_OFFSET     0x29CU
#define JPEG_TABLE_DATA       0x2A0U
#define JPEG_TABLE_QUANT      0x011U  /* the luma table, then the chroma table */

#define JPEG_MCU              16U     /* 4:2:0 */

/* Width x height x 3 of the largest image this driver sends, the end of the last range jpeg_parts() covers. */
#define JPEG_MAX_SAMPLES      0x3FFFFFEU

typedef struct JpegReg {
    uint16_t off;
    uint32_t val;
} JpegReg;

/* The registers after the geometry that Execute writes for every image. 0x27C to 0x294 are a scale of 1. */
static const JpegReg kJpegFixed[] QCOM_CAM_RO_DATA = {
    { 0x14CU, 0U }, { 0x150U, 0U }, { 0x154U, 0U }, { 0x158U, 0U }, { 0x15CU, 0U },
    { 0x27CU, 0x00200000U }, { 0x280U, 0x00200000U }, { 0x284U, 0x00200000U },
    { 0x28CU, 0x00200000U }, { 0x290U, 0x00200000U }, { 0x294U, 0x00200000U },
    { 0x160U, 0U }, { 0x164U, 0U }, { 0x168U, 0U }, { 0x16CU, 0U },
    { 0x170U, 0U }, { 0x174U, 0U }, { 0x178U, 0U }, { 0x17CU, 0U },
};

/* The tables of ITU-T T.81 Annex K, which CamX writes to every file (camera.qcom.so 0x3B1939 to 0x3B1C87): class and
 * identifier, 16 code counts, the symbols. */
static const uint8_t kJpegHuffman[] QCOM_CAM_RO_DATA = {
    0x00,
    0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x10,
    0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D,
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7,
    0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5,
    0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
    0x01,
    0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x11,
    0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0x77,
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0,
    0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
    0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5,
    0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
    0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8,
    0xF9, 0xFA,
};

/* The row-order index of each zigzag position (camera.qcom.so 0x3B175C). */
static const uint8_t kJpegZigzag[QCOM_CAM_JPEG_QUANT_COUNT] QCOM_CAM_RO_DATA = {
     0,  1,  8, 16,  9,  2,  3, 10, 17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
};

static inline uint32_t jrd(const QcomCamOps *ops, uint32_t off)
{
    return ops->rd32(ops->ctx, QCOM_CAM_REG_JPEG_ENC0, off);
}

static inline void jwr(const QcomCamOps *ops, uint32_t off, uint32_t val)
{
    ops->wr32(ops->ctx, QCOM_CAM_REG_JPEG_ENC0, off, val);
}

uint32_t qcom_cam_jpeg_limit(uint32_t width, uint32_t height)
{
    return (uint32_t)(((uint64_t)width * height * 3ULL) >> 1);
}

int qcom_cam_jpeg_check(uint32_t width, uint32_t height, uint32_t stride)
{
    if (width < JPEG_MCU || height < JPEG_MCU || ((width | height) & 1U) != 0U) return -1;
    if (stride < width || stride > 0xFFFFU || (stride % QCOM_CAM_JPEG_STRIDE_ALIGN) != 0U) return -1;
    if (height > 0xFFFFU || (uint64_t)width * height * 3ULL >= JPEG_MAX_SAMPLES) return -1;
    return 0;
}

/* The number of parts the output buffer is given as (0xC4B4AC to 0xC4B740). */
static uint32_t jpeg_parts(uint32_t samples)
{
    for (uint32_t i = 0U; i < 7U; i++) {
        if (samples < (0x40000U << i)) return 4U << i;
    }
    return 4U << 8;
}

int qcom_cam_jpeg_clock(const QcomCamOps *ops, int on)
{
    int rc = 0;
    if (ops->hw_lock) ops->hw_lock(ops->ctx);
    if (on) {
        /* kalama-camera.dtsi jpegenc0: 600 MHz; camcc-kalama.c ftbl_cam_cc_jpeg_clk_src: PLL0_OUT_EVEN / 1 */
        qcom_cam_rcg2_set(ops, CAMCC_JPEG_CLK_SRC, 2U, 1U, 0U, 0U);
        /* bit 31: CLK_OFF */
        if ((qcom_cam_enable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_JPEG_CBCR) & 0x80000000U) != 0U) rc = -1;
    } else {
        qcom_cam_disable_cbcr(ops, QCOM_CAM_REG_CAMCC, CAMCC_JPEG_CBCR);
        qcom_cam_rcg2_set(ops, CAMCC_JPEG_CLK_SRC, 0U, 1U, 0U, 0U);
    }
    if (ops->hw_unlock) ops->hw_unlock(ops->ctx);
    return rc;
}

/* cam_jpeg_enc_reset_hw */
void qcom_cam_jpeg_reset(const QcomCamOps *ops)
{
    jwr(ops, JPEG_INT_MASK, 0U);
    jwr(ops, JPEG_INT_CLR, 0xFFFFFFFFU);
    jwr(ops, JPEG_INT_MASK, 0xFFFFFFFFU);
    jwr(ops, JPEG_RESET_CMD, JPEG_RESET_ALL);
}

static void jpeg_quant(const QcomCamOps *ops, const uint16_t *table)
{
    for (uint32_t i = 0U; i < QCOM_CAM_JPEG_QUANT_COUNT; i++) {
        jwr(ops, JPEG_TABLE_DATA, table[i] < 2U ? 0xFFFFU : 0x10000U / table[i]);
    }
}

int qcom_cam_jpeg_program(const QcomCamOps *ops, const QcomCamJpegImage *img)
{
    if (!ops || !img || !img->luma_quant || !img->chroma_quant) return -1;
    const uint32_t w = img->width, h = img->height, stride = img->stride;
    if (qcom_cam_jpeg_check(w, h, stride) != 0) return -1;
    if (((img->luma_iova | img->chroma_iova) % QCOM_CAM_JPEG_STRIDE_ALIGN) != 0U) return -1;

    const uint32_t limit  = qcom_cam_jpeg_limit(w, h);
    const uint32_t parts  = jpeg_parts(w * h * 3U);
    const uint32_t part   = limit / parts;
    const uint32_t chroma = ((h / 2U - 1U) << 16) | (w - 1U);
    const uint32_t cols   = (w + JPEG_MCU - 1U) / JPEG_MCU - 1U;
    const uint32_t rows   = (h + JPEG_MCU - 1U) / JPEG_MCU - 1U;

    jwr(ops, JPEG_CORE_CFG, 0x01080013U);
    jwr(ops, JPEG_INT_MASK, 0xFFFFFFFFU);
    jwr(ops, 0x024U, 0x0B2321F0U); /* linear, two planes, 4:2:0, Cb first */
    jwr(ops, 0x060U, ((h - 1U) << 16) | (w - 1U));
    jwr(ops, 0x064U, stride);
    jwr(ops, 0x068U, chroma);
    jwr(ops, 0x06CU, stride);
    jwr(ops, 0x070U, chroma);
    jwr(ops, 0x08CU, stride);
    for (uint32_t off = 0x074U; off <= 0x088U; off += 4U) jwr(ops, off, 0U);
    jwr(ops, 0x0C0U, 0x150110F0U);
    jwr(ops, 0x0E8U, limit);
    jwr(ops, 0x0F4U, part);
    jwr(ops, 0x100U, 0U);
    jwr(ops, 0x10CU, 0U);
    jwr(ops, 0x118U, part);
    jwr(ops, 0x124U, parts);
    jwr(ops, 0x130U, (((w << 9) + 0x000F0000U) & 0xFFF00000U) | (((h >> 4) + 15U) & 0xFFF0U));
    jwr(ops, 0x13CU, 0x083U);
    jwr(ops, 0x140U, (rows << 16) | (cols & 0x1FFFU));
    jwr(ops, 0x2E8U, rows);
    for (uint32_t i = 0U; i < sizeof(kJpegFixed) / sizeof(kJpegFixed[0]); i++) {
        jwr(ops, kJpegFixed[i].off, kJpegFixed[i].val);
    }

    jwr(ops, JPEG_TABLE_OFFSET, 0U);
    jwr(ops, JPEG_TABLE_SELECT, JPEG_TABLE_QUANT);
    jpeg_quant(ops, img->luma_quant);
    jpeg_quant(ops, img->chroma_quant);
    jwr(ops, JPEG_TABLE_SELECT, 0U);

    jwr(ops, JPEG_HW_CMD, 0x770U);
    jwr(ops, JPEG_IN_LUMA + 4U, 0U);
    jwr(ops, JPEG_IN_LUMA, img->luma_iova);
    jwr(ops, JPEG_IN_CHROMA + 4U, 0U);
    jwr(ops, JPEG_IN_CHROMA, img->chroma_iova);
    jwr(ops, 0x054U, 0U);
    jwr(ops, 0x050U, 0U);
    for (uint32_t i = 0U; i < 2U; i++) { /* both buffers of a pair, as Execute's list has them */
        jwr(ops, JPEG_OUT, img->out_iova);
        jwr(ops, JPEG_OUT + 4U, 0U);
        jwr(ops, JPEG_OUT + 8U, 0U);
    }
    return 0;
}

void qcom_cam_jpeg_start(const QcomCamOps *ops)
{
    jwr(ops, JPEG_HW_CMD, JPEG_CMD_START);
}

void qcom_cam_jpeg_stop(const QcomCamOps *ops)
{
    jwr(ops, JPEG_HW_CMD, JPEG_CMD_STOP);
}

uint32_t qcom_cam_jpeg_irq(const QcomCamOps *ops, uint32_t *out_bytes)
{
    const uint32_t status = jrd(ops, JPEG_INT_STATUS);
    if (status == 0U) return 0U;
    jwr(ops, JPEG_INT_CLR, status);
    if ((status & QCOM_CAM_JPEG_IRQ_FRAME_DONE) != 0U && out_bytes) *out_bytes = jrd(ops, JPEG_ENCODE_SIZE);
    return status;
}

static uint8_t *put16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
    return p + 2;
}

size_t qcom_cam_jpeg_header(uint8_t *out, size_t cap, uint32_t width, uint32_t height,
                            const uint16_t *luma_quant, const uint16_t *chroma_quant)
{
    if (!out || !luma_quant || !chroma_quant || cap < QCOM_CAM_JPEG_HEADER_BYTES) return 0U;
    uint8_t *p = put16(out, 0xFFD8U);

    p = put16(p, 0xFFDBU);
    p = put16(p, 2U + 2U * (1U + QCOM_CAM_JPEG_QUANT_COUNT));
    for (uint32_t t = 0U; t < 2U; t++) {
        const uint16_t *q = t == 0U ? luma_quant : chroma_quant;
        *p++ = (uint8_t)t;
        for (uint32_t i = 0U; i < QCOM_CAM_JPEG_QUANT_COUNT; i++) *p++ = (uint8_t)q[kJpegZigzag[i]];
    }

    p = put16(p, 0xFFC0U);
    p = put16(p, 8U + 3U * 3U);
    *p++ = 8U;
    p = put16(p, height);
    p = put16(p, width);
    *p++ = 3U;
    for (uint32_t c = 1U; c <= 3U; c++) {
        *p++ = (uint8_t)c;
        *p++ = c == 1U ? 0x22U : 0x11U;
        *p++ = c == 1U ? 0U : 1U;
    }

    p = put16(p, 0xFFC4U);
    p = put16(p, 2U + (uint32_t)sizeof(kJpegHuffman));
    for (uint32_t i = 0U; i < sizeof(kJpegHuffman); i++) *p++ = kJpegHuffman[i];

    p = put16(p, 0xFFDAU);
    p = put16(p, 6U + 2U * 3U);
    *p++ = 3U;
    for (uint32_t c = 1U; c <= 3U; c++) {
        *p++ = (uint8_t)c;
        *p++ = c == 1U ? 0x00U : 0x11U;
    }
    *p++ = 0U;
    *p++ = 63U;
    *p++ = 0U;
    return (size_t)(p - out);
}
