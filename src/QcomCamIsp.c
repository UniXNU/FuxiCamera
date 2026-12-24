/*
 * QcomCamIsp.c - Pure-integer MIPI CSI-2 packed RAW10 ISP pipeline grounded in
 * official Xiaomi 13 (fuxi) OS3.0.310.0.WMCCNXM Chromatix tuning binaries:
 *   - com.qti.tuned.fuxi_semco_imx800_wide.bin
 *   - com.qti.tuned.fuxi_sunny_ov32c_front.bin
 *   - com.qti.tuned.fuxi_ofilm_ov13b10_ultra.bin
 *   - com.qti.tuned.fuxi_semco_s5k3k1_tele.bin
 *
 * Every black level, AWB refPtV1 locus, cc14_ipe_v2 3x3 CCM, gamma15_ipe_v2 tone curve,
 * and cst12_ife YCbCr matrix below is extracted verbatim and quantized to pure integer
 * fixed-point (-mgeneral-regs-only safe, 0 B in __TEXT,__const via QCOM_CAM_RO_DATA).
 */
#include "QcomCamIsp.h"
#include "QcomCamFocus.h"

/* Legacy 256-entry sRGB 2.2 gamma LUT (retained for qcom_cam_gamma_lut compatibility) */
static const uint8_t kGammaLut[256] QCOM_CAM_RO_DATA = {
      0, 13, 22, 28, 34, 38, 42, 46, 50, 53, 56, 59, 61, 64, 66, 69,
     71, 73, 75, 77, 79, 81, 83, 85, 86, 88, 90, 92, 93, 95, 96, 98,
     99,101,102,104,105,106,108,109,110,112,113,114,115,117,118,119,
    120,121,122,124,125,126,127,128,129,130,131,132,133,134,135,136,
    137,138,139,140,141,142,143,144,145,146,147,148,148,149,150,151,
    152,153,154,155,155,156,157,158,159,159,160,161,162,163,163,164,
    165,166,167,167,168,169,170,170,171,172,173,173,174,175,175,176,
    177,178,178,179,180,180,181,182,182,183,184,184,185,186,186,187,
    188,188,189,190,190,191,192,192,193,193,194,195,195,196,197,197,
    198,198,199,200,200,201,201,202,203,203,204,204,205,206,206,207,
    207,208,208,209,210,210,211,211,212,212,213,213,214,215,215,216,
    216,217,217,218,218,219,219,220,220,221,222,222,223,223,224,224,
    225,225,226,226,227,227,228,228,229,229,230,230,231,231,232,232,
    233,233,234,234,235,235,236,236,237,237,238,238,238,239,239,240,
    240,241,241,242,242,243,243,244,244,245,245,246,246,246,247,247,
    248,248,249,249,250,250,251,251,251,252,252,253,253,254,254,255
};

/*
 * Official per-sensor 257-knot Chromatix gamma15_ipe_v2 normal-lux curves
 * (10-bit linear 0..1023 -> 8-bit 0..255 with 2-bit sub-knot interpolation).
 */
static const uint8_t kChromatixGamma[QCOM_CAM_SENSOR_COUNT][257] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 gamma15_ipe_v2 eid=1335 (lux 155..235) */
    {
          0U,   3U,   6U,   8U,  11U,  14U,  17U,  20U,  23U,  26U,  29U,  31U,  34U,  37U,  40U,  43U,
         46U,  49U,  52U,  55U,  58U,  60U,  63U,  66U,  69U,  72U,  74U,  77U,  80U,  82U,  85U,  87U,
         90U,  92U,  95U,  97U, 100U, 102U, 105U, 107U, 109U, 111U, 113U, 115U, 117U, 119U, 121U, 123U,
        125U, 127U, 128U, 130U, 132U, 133U, 135U, 137U, 138U, 140U, 141U, 142U, 144U, 145U, 147U, 148U,
        149U, 150U, 152U, 153U, 154U, 155U, 157U, 158U, 159U, 160U, 161U, 162U, 164U, 165U, 166U, 167U,
        168U, 169U, 170U, 171U, 172U, 173U, 174U, 175U, 176U, 178U, 179U, 180U, 181U, 182U, 183U, 184U,
        184U, 185U, 186U, 187U, 188U, 189U, 190U, 191U, 191U, 192U, 193U, 194U, 194U, 195U, 196U, 197U,
        197U, 198U, 198U, 199U, 200U, 200U, 201U, 201U, 202U, 203U, 203U, 204U, 205U, 205U, 206U, 206U,
        207U, 208U, 208U, 209U, 209U, 210U, 211U, 211U, 212U, 212U, 213U, 213U, 214U, 214U, 215U, 215U,
        216U, 216U, 217U, 217U, 218U, 218U, 219U, 220U, 220U, 220U, 221U, 221U, 222U, 222U, 223U, 223U,
        224U, 224U, 225U, 225U, 225U, 226U, 226U, 227U, 227U, 228U, 228U, 228U, 229U, 229U, 230U, 230U,
        231U, 231U, 232U, 232U, 232U, 233U, 233U, 234U, 234U, 235U, 235U, 235U, 236U, 236U, 236U, 237U,
        237U, 238U, 238U, 238U, 239U, 239U, 239U, 240U, 240U, 240U, 241U, 241U, 241U, 242U, 242U, 242U,
        243U, 243U, 243U, 244U, 244U, 244U, 244U, 245U, 245U, 245U, 245U, 246U, 246U, 246U, 247U, 247U,
        247U, 247U, 248U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U, 250U, 250U, 250U, 251U, 251U,
        251U, 251U, 252U, 252U, 252U, 252U, 253U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U, 255U,
        255U,
    },
    /* QCOM_CAM_FRONT: OV32C gamma15_ipe_v2 eid=1235 (lux 160..240) */
    {
          0U,   3U,   7U,  10U,  14U,  17U,  21U,  24U,  27U,  31U,  34U,  38U,  41U,  44U,  48U,  51U,
         54U,  57U,  60U,  63U,  66U,  69U,  72U,  75U,  78U,  80U,  83U,  85U,  87U,  89U,  92U,  94U,
         96U,  98U, 100U, 102U, 104U, 106U, 108U, 109U, 111U, 113U, 115U, 117U, 119U, 121U, 122U, 124U,
        126U, 128U, 129U, 131U, 133U, 134U, 136U, 138U, 139U, 141U, 142U, 144U, 145U, 146U, 148U, 149U,
        150U, 152U, 153U, 154U, 155U, 156U, 157U, 158U, 159U, 160U, 161U, 162U, 163U, 164U, 165U, 166U,
        167U, 168U, 169U, 170U, 170U, 171U, 172U, 173U, 174U, 175U, 176U, 177U, 177U, 178U, 179U, 180U,
        181U, 182U, 182U, 183U, 184U, 185U, 185U, 186U, 187U, 188U, 188U, 189U, 190U, 190U, 191U, 192U,
        193U, 193U, 194U, 195U, 195U, 196U, 197U, 197U, 198U, 199U, 199U, 200U, 200U, 201U, 202U, 202U,
        203U, 204U, 204U, 205U, 206U, 206U, 207U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 211U, 212U,
        212U, 213U, 213U, 214U, 214U, 215U, 215U, 216U, 216U, 217U, 217U, 217U, 218U, 218U, 219U, 219U,
        220U, 220U, 221U, 221U, 222U, 222U, 222U, 223U, 223U, 224U, 224U, 225U, 225U, 226U, 226U, 226U,
        227U, 227U, 228U, 228U, 229U, 229U, 229U, 230U, 230U, 231U, 231U, 231U, 232U, 232U, 233U, 233U,
        233U, 234U, 234U, 235U, 235U, 235U, 236U, 236U, 237U, 237U, 237U, 238U, 238U, 239U, 239U, 239U,
        240U, 240U, 240U, 241U, 241U, 241U, 242U, 242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 245U,
        245U, 245U, 246U, 246U, 246U, 247U, 247U, 247U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U,
        250U, 250U, 251U, 251U, 251U, 252U, 252U, 252U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U,
        255U,
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 gamma15_ipe_v2 eid=1235 (lux 239..349) */
    {
          0U,   3U,   6U,  10U,  13U,  15U,  18U,  21U,  23U,  26U,  28U,  31U,  33U,  36U,  38U,  41U,
         43U,  46U,  48U,  51U,  53U,  55U,  58U,  60U,  63U,  65U,  67U,  70U,  72U,  74U,  76U,  79U,
         81U,  83U,  85U,  88U,  90U,  92U,  94U,  96U,  99U, 101U, 103U, 105U, 107U, 109U, 111U, 113U,
        115U, 117U, 119U, 121U, 122U, 124U, 126U, 128U, 129U, 131U, 133U, 134U, 136U, 137U, 139U, 141U,
        142U, 144U, 145U, 146U, 148U, 149U, 150U, 152U, 153U, 154U, 156U, 157U, 158U, 160U, 161U, 162U,
        163U, 165U, 166U, 167U, 168U, 169U, 170U, 171U, 172U, 173U, 175U, 176U, 177U, 178U, 179U, 180U,
        181U, 182U, 183U, 184U, 185U, 186U, 186U, 187U, 188U, 189U, 190U, 191U, 191U, 192U, 193U, 194U,
        194U, 195U, 196U, 197U, 197U, 198U, 199U, 199U, 200U, 201U, 202U, 202U, 203U, 204U, 204U, 205U,
        206U, 207U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 211U, 212U, 212U, 213U, 213U, 214U, 214U,
        215U, 215U, 216U, 216U, 217U, 217U, 218U, 218U, 219U, 219U, 219U, 220U, 220U, 221U, 221U, 222U,
        222U, 223U, 223U, 223U, 224U, 224U, 225U, 225U, 226U, 226U, 226U, 227U, 227U, 228U, 228U, 229U,
        229U, 229U, 230U, 230U, 231U, 231U, 231U, 232U, 232U, 232U, 233U, 233U, 234U, 234U, 234U, 235U,
        235U, 235U, 236U, 236U, 237U, 237U, 237U, 238U, 238U, 238U, 239U, 239U, 239U, 240U, 240U, 240U,
        241U, 241U, 241U, 242U, 242U, 242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 245U, 245U, 245U,
        246U, 246U, 246U, 246U, 247U, 247U, 247U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 250U, 250U,
        250U, 251U, 251U, 251U, 251U, 252U, 252U, 252U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 255U,
        255U,
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 gamma15_ipe_v2 eid=1277 (lux 163..253) */
    {
          0U,   4U,   7U,  11U,  14U,  17U,  20U,  23U,  26U,  28U,  31U,  34U,  36U,  39U,  42U,  44U,
         47U,  50U,  52U,  55U,  58U,  60U,  63U,  65U,  68U,  71U,  73U,  76U,  78U,  81U,  83U,  85U,
         88U,  90U,  92U,  95U,  97U,  99U, 101U, 104U, 106U, 108U, 110U, 112U, 115U, 117U, 119U, 121U,
        123U, 125U, 127U, 128U, 130U, 132U, 134U, 135U, 137U, 139U, 140U, 142U, 144U, 145U, 147U, 148U,
        150U, 151U, 153U, 154U, 156U, 157U, 158U, 160U, 161U, 163U, 164U, 165U, 167U, 168U, 169U, 171U,
        172U, 173U, 175U, 176U, 177U, 178U, 180U, 181U, 182U, 183U, 184U, 185U, 187U, 188U, 189U, 190U,
        191U, 192U, 193U, 194U, 195U, 196U, 197U, 198U, 199U, 200U, 201U, 202U, 202U, 203U, 204U, 205U,
        205U, 206U, 207U, 208U, 208U, 209U, 210U, 210U, 211U, 212U, 212U, 213U, 214U, 214U, 215U, 216U,
        216U, 217U, 218U, 218U, 219U, 219U, 220U, 221U, 221U, 222U, 222U, 223U, 223U, 224U, 224U, 225U,
        225U, 226U, 226U, 226U, 227U, 227U, 228U, 228U, 229U, 229U, 229U, 230U, 230U, 231U, 231U, 232U,
        232U, 233U, 233U, 234U, 234U, 234U, 235U, 235U, 236U, 236U, 236U, 237U, 237U, 237U, 238U, 238U,
        238U, 238U, 239U, 239U, 239U, 239U, 240U, 240U, 240U, 240U, 241U, 241U, 241U, 241U, 242U, 242U,
        242U, 242U, 243U, 243U, 243U, 244U, 244U, 244U, 244U, 244U, 245U, 245U, 245U, 245U, 246U, 246U,
        246U, 246U, 247U, 247U, 247U, 247U, 248U, 248U, 248U, 248U, 248U, 249U, 249U, 249U, 249U, 249U,
        250U, 250U, 250U, 250U, 250U, 250U, 251U, 251U, 251U, 251U, 251U, 251U, 251U, 252U, 252U, 252U,
        252U, 252U, 252U, 253U, 253U, 253U, 253U, 253U, 254U, 254U, 254U, 254U, 254U, 254U, 255U, 255U,
        255U,
    },
};

/*
 * Official per-sensor 10-point Chromatix refPtV1 AWB reference illuminant locus
 * (Q10 fixed-point R/G and B/G ratios, ordered cool -> warm:
 *  7500K D75, 6500K D65, 5500K D55, 5000K D50, 4200K CW, 4000K TL84, 3500K U30, 2850K A, 2300K H, 1900K).
 */
typedef struct QcomCamRefPt {
    uint16_t rg_q10;
    uint16_t bg_q10;
    uint16_t cct_k;
} QcomCamRefPt;

static const QcomCamRefPt kChromatixRefPts[QCOM_CAM_SENSOR_COUNT][10] QCOM_CAM_RO_DATA = {
    /* IMX800 (com.qti.tuned.fuxi_semco_imx800_wide.bin refPtV1 eid=212) */
    {
        {  225U,  922U, 7500U }, {  373U,  680U, 6500U }, {  406U,  641U, 5500U },
        {  475U,  573U, 5000U }, {  476U,  412U, 4200U }, {  522U,  428U, 4000U },
        {  568U,  443U, 3500U }, {  756U,  365U, 2850U }, {  953U,  301U, 2300U },
        { 1398U,  205U, 1900U },
    },
    /* OV32C (com.qti.tuned.fuxi_sunny_ov32c_front.bin refPtV1 eid=214) */
    {
        {  238U, 1098U, 7500U }, {  500U,  795U, 6500U }, {  544U,  733U, 5500U },
        {  609U,  639U, 5000U }, {  621U,  500U, 4200U }, {  640U,  494U, 4000U },
        {  659U,  489U, 3500U }, {  885U,  459U, 2850U }, { 1060U,  414U, 2300U },
        { 1323U,  383U, 1900U },
    },
    /* OV13B10 (com.qti.tuned.fuxi_ofilm_ov13b10_ultra.bin refPtV1 eid=214) */
    {
        {  228U, 1140U, 7500U }, {  435U,  823U, 6500U }, {  466U,  782U, 5500U },
        {  561U,  678U, 5000U }, {  607U,  519U, 4200U }, {  621U,  529U, 4000U },
        {  635U,  538U, 3500U }, {  916U,  457U, 2850U }, { 1167U,  389U, 2300U },
        { 1485U,  273U, 1900U },
    },
    /* S5K3K1 (com.qti.tuned.fuxi_semco_s5k3k1_tele.bin refPtV1 eid=210) */
    {
        {  197U, 1058U, 7500U }, {  428U,  802U, 6500U }, {  466U,  751U, 5500U },
        {  557U,  659U, 5000U }, {  559U,  477U, 4200U }, {  600U,  500U, 4000U },
        {  641U,  523U, 3500U }, {  877U,  417U, 2850U }, { 1100U,  349U, 2300U },
        { 1459U,  241U, 1900U },
    },
};

/*
 * Official per-sensor 5-CCT Chromatix cc14_ipe_v2 sRGB 3x3 CCMs (Q10 fixed-point,
 * every row sums to EXACTLY 1024 so neutral gray R=G=B is preserved with zero tint).
 */
typedef struct QcomCamCcmAnchor {
    uint16_t cct_k;
    int16_t  m[9];
} QcomCamCcmAnchor;

static const QcomCamCcmAnchor kChromatixCcm[QCOM_CAM_SENSOR_COUNT][5] QCOM_CAM_RO_DATA = {
    /* QCOM_CAM_REAR_MAIN: IMX800 cc14_ipe_v2 (lux 155..235) */
    {
        { 2500U, {  1212,   141,  -329,  -388,  1341,    71,   -67, -1593,  2684 } },
        { 3000U, {  1052,   -55,    27,  -417,  1252,   189,  -173,  -642,  1839 } },
        { 3900U, {  1395,  -369,    -2,  -127,  1068,    83,    87,  -798,  1735 } },
        { 5000U, {  1556,  -436,   -96,  -253,  1620,  -343,   -59,  -791,  1874 } },
        { 6500U, {  1629,  -484,  -121,  -197,  1471,  -250,     0,  -651,  1675 } },
    },
    /* QCOM_CAM_FRONT: OV32C cc14_ipe_v2 (lux 205..335) */
    {
        { 2500U, {  2267,  -910,  -333,  -366,  1800,  -410,  -612,  -202,  1838 } },
        { 2925U, {  2621, -1122,  -475,  -265,  1857,  -568,  -494,  -165,  1683 } },
        { 3925U, {  2206, -1096,   -86,  -308,  1802,  -470,  -319,  -536,  1879 } },
        { 5125U, {  2255,  -862,  -369,  -357,  1775,  -394,  -253,  -409,  1686 } },
        { 6400U, {  2250,  -879,  -347,  -380,  1744,  -340,  -254,  -332,  1610 } },
    },
    /* QCOM_CAM_REAR_ULTRA: OV13B10 cc14_ipe_v2 (lux 239..349) */
    {
        { 2500U, {  1312,  -628,   340,  -199,   956,   267,  -166, -1076,  2266 } },
        { 2975U, {  1340,  -460,   144,  -224,  1180,    68,   -99,  -968,  2091 } },
        { 3950U, {  1512,  -710,   222,  -236,  1350,   -90,   -76,  -682,  1782 } },
        { 5000U, {  1712,  -860,   172,  -122,  1305,  -159,   123,  -673,  1574 } },
        { 6500U, {  1706,  -771,    89,  -131,  1444,  -289,     2,  -554,  1576 } },
    },
    /* QCOM_CAM_REAR_TELE: S5K3K1 cc14_ipe_v2 (lux 225..325) */
    {
        { 2500U, {  1641,  -410,  -207,  -342,  1436,   -70,  -312,  -551,  1887 } },
        { 3000U, {  1394,  -257,  -113,  -333,  1490,  -133,  -170,  -637,  1831 } },
        { 3900U, {  1541,  -432,   -85,  -243,  1410,  -143,    14,  -721,  1731 } },
        { 5000U, {  1590,  -421,  -145,  -283,  1534,  -227,    28,  -754,  1750 } },
        { 6500U, {  1522,  -337,  -161,  -300,  1582,  -258,     1,  -659,  1682 } },
    },
};

/* Official per-sensor 10-bit black level (bls12_ife_v2 / demuxblklevel14_ife_v2) */
static const uint16_t kBlackLevel10[QCOM_CAM_SENSOR_COUNT] QCOM_CAM_RO_DATA = {
    64U, /* IMX800 */
    64U, /* OV32C (16352/256 + 2 -> 64) */
    65U, /* OV13B10 */
    64U, /* S5K3K1 */
};

const uint8_t *qcom_cam_gamma_lut(void)
{
    return kGammaLut;
}

const uint8_t *qcom_cam_isp_sensor_gamma_lut(QcomCamSensorId id)
{
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    return kChromatixGamma[idx];
}

uint16_t qcom_cam_isp_black_level10(QcomCamSensorId id)
{
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    return kBlackLevel10[idx];
}

void qcom_cam_isp_golden_d50(QcomCamSensorId id, uint16_t *out_rg_q10, uint16_t *out_bg_q10)
{
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    /* Slot 3 in Chromatix refPtV1 is the D50 (5000K) golden module reference */
    if (out_rg_q10) *out_rg_q10 = kChromatixRefPts[idx][3].rg_q10;
    if (out_bg_q10) *out_bg_q10 = kChromatixRefPts[idx][3].bg_q10;
}

void qcom_cam_isp_default_config(QcomCamIspConfig *cfg, QcomCamSensorId id)
{
    if (!cfg) return;
    for (size_t i = 0U; i < sizeof(*cfg); i++) ((uint8_t *)cfg)[i] = 0U;
    const QcomCamSensorDesc *d = qcom_cam_sensor_desc(id);
    cfg->sensor_id        = d ? d->id : QCOM_CAM_REAR_MAIN;
    cfg->bayer_fmt        = d ? d->bayer_fmt : QCOM_CAM_BAYER_BGGR;
    cfg->use_ccm          = 1U;
    cfg->use_sensor_gamma = 1U;
    cfg->use_bt709        = 0U;
    cfg->full_range       = 0U;
    cfg->wb_auto          = 1U;
    cfg->ae_auto          = 1U;
    cfg->wb_temp_k        = 5000U;
    cfg->brightness_offset = 0;
    cfg->digital_gain_q8  = 256U;
}

size_t qcom_cam_nv12_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U || (width & 1U) || (height & 1U)) return 0U;
    return (size_t)width * (size_t)height + ((size_t)width * (size_t)height) / 2U;
}

size_t qcom_cam_yuy2_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U || (width & 1U)) return 0U;
    return (size_t)width * (size_t)height * 2U;
}

size_t qcom_cam_bgra_bytes(uint32_t width, uint32_t height)
{
    if (width == 0U || height == 0U) return 0U;
    return (size_t)width * (size_t)height * 4U;
}

uint8_t qcom_cam_raw10_px8(const uint8_t *row, uint32_t x)
{
    return row[(x >> 2) * 5U + (x & 3U)];
}

uint16_t qcom_cam_raw10_px10(const uint8_t *row, uint32_t x)
{
    const size_t base = (size_t)(x >> 2) * 5U;
    const uint32_t lane = x & 3U;
    return (uint16_t)(((uint32_t)row[base + lane] << 2) |
                      ((uint32_t)(row[base + 4U] >> (lane * 2U)) & 0x03U));
}

void qcom_cam_raw10_pack4(uint8_t out[5], uint16_t p0, uint16_t p1, uint16_t p2, uint16_t p3)
{
    out[0] = (uint8_t)((p0 >> 2) & 0xFFU);
    out[1] = (uint8_t)((p1 >> 2) & 0xFFU);
    out[2] = (uint8_t)((p2 >> 2) & 0xFFU);
    out[3] = (uint8_t)((p3 >> 2) & 0xFFU);
    out[4] = (uint8_t)((p0 & 3U) | ((p1 & 3U) << 2) | ((p2 & 3U) << 4) | ((p3 & 3U) << 6));
}

static inline uint8_t clamp_u8(int32_t v)
{
    if (v < 0) return 0U;
    if (v > 255) return 255U;
    return (uint8_t)v;
}

static inline int32_t clamp_10(int32_t v)
{
    if (v < 0) return 0;
    if (v > 1023) return 1023;
    return v;
}

static inline void split_bayer(QcomCamBayerFmt fmt, int32_t p00, int32_t p01,
                               int32_t p10, int32_t p11,
                               int32_t *out_r, int32_t *out_g, int32_t *out_b)
{
    switch (fmt) {
    case QCOM_CAM_BAYER_GRBG:
        *out_g = (p00 + p11) >> 1; *out_r = p01; *out_b = p10;
        break;
    case QCOM_CAM_BAYER_BGGR:
        *out_b = p00; *out_g = (p01 + p10) >> 1; *out_r = p11;
        break;
    case QCOM_CAM_BAYER_RGGB:
        *out_r = p00; *out_g = (p01 + p10) >> 1; *out_b = p11;
        break;
    case QCOM_CAM_BAYER_GBRG:
    default:
        *out_g = (p00 + p11) >> 1; *out_b = p01; *out_r = p10;
        break;
    }
}

uint32_t qcom_cam_isp_estimate_cct(QcomCamSensorId id, uint32_t rg_q10, uint32_t bg_q10)
{
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    const QcomCamRefPt *pts = kChromatixRefPts[idx];

    uint32_t best_i = 3U; /* D50 default */
    uint64_t best_d2 = ~0ULL;
    for (uint32_t i = 0U; i < 10U; i++) {
        const int64_t dr = (int64_t)rg_q10 - (int64_t)pts[i].rg_q10;
        const int64_t db = (int64_t)bg_q10 - (int64_t)pts[i].bg_q10;
        const uint64_t d2 = (uint64_t)(dr * dr + db * db);
        if (d2 < best_d2) {
            best_d2 = d2;
            best_i = i;
        }
    }
    return pts[best_i].cct_k;
}

void qcom_cam_isp_wb_gains_for_cct(QcomCamSensorId id, uint32_t cct_k,
                                   uint32_t *out_rg_gain_q8, uint32_t *out_bg_gain_q8)
{
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    const QcomCamRefPt *pts = kChromatixRefPts[idx];
    uint32_t rg_q10, bg_q10;

    /* refPtV1 is ordered descending by CCT: pts[0]=7500K .. pts[9]=1900K */
    if (cct_k >= pts[0].cct_k) {
        rg_q10 = pts[0].rg_q10;
        bg_q10 = pts[0].bg_q10;
    } else if (cct_k <= pts[9].cct_k) {
        rg_q10 = pts[9].rg_q10;
        bg_q10 = pts[9].bg_q10;
    } else {
        rg_q10 = pts[3].rg_q10;
        bg_q10 = pts[3].bg_q10;
        for (uint32_t i = 0U; i < 9U; i++) {
            const uint32_t c_hi = pts[i].cct_k;
            const uint32_t c_lo = pts[i + 1U].cct_k;
            if (cct_k <= c_hi && cct_k >= c_lo && c_hi > c_lo) {
                const uint32_t num = c_hi - cct_k;
                const uint32_t den = c_hi - c_lo;
                rg_q10 = (uint32_t)((int32_t)pts[i].rg_q10 +
                    (((int32_t)pts[i + 1U].rg_q10 - (int32_t)pts[i].rg_q10) * (int32_t)num) / (int32_t)den);
                bg_q10 = (uint32_t)((int32_t)pts[i].bg_q10 +
                    (((int32_t)pts[i + 1U].bg_q10 - (int32_t)pts[i].bg_q10) * (int32_t)num) / (int32_t)den);
                break;
            }
        }
    }

    if (rg_q10 < 128U) rg_q10 = 128U;
    if (bg_q10 < 128U) bg_q10 = 128U;
    /* gain = (1 / (R/G)) in Q8 = (1024 * 256) / rg_q10 */
    uint32_t gr = (1024U * 256U) / rg_q10;
    uint32_t gb = (1024U * 256U) / bg_q10;
    if (gr < 128U) gr = 128U;
    if (gr > 1024U) gr = 1024U;
    if (gb < 128U) gb = 128U;
    if (gb > 1024U) gb = 1024U;
    if (out_rg_gain_q8) *out_rg_gain_q8 = gr;
    if (out_bg_gain_q8) *out_bg_gain_q8 = gb;
}

void qcom_cam_isp_interp_ccm(QcomCamSensorId id, uint32_t cct_k, int16_t out_ccm_q10[9])
{
    if (!out_ccm_q10) return;
    const unsigned idx = ((unsigned)id < (unsigned)QCOM_CAM_SENSOR_COUNT) ? (unsigned)id : 0U;
    const QcomCamCcmAnchor *anc = kChromatixCcm[idx];

    if (cct_k <= anc[0].cct_k) {
        for (uint32_t k = 0U; k < 9U; k++) out_ccm_q10[k] = anc[0].m[k];
        return;
    }
    if (cct_k >= anc[4].cct_k) {
        for (uint32_t k = 0U; k < 9U; k++) out_ccm_q10[k] = anc[4].m[k];
        return;
    }

    for (uint32_t i = 0U; i < 4U; i++) {
        if (cct_k >= anc[i].cct_k && cct_k <= anc[i + 1U].cct_k) {
            const int32_t num = (int32_t)(cct_k - anc[i].cct_k);
            const int32_t den = (int32_t)(anc[i + 1U].cct_k - anc[i].cct_k);
            for (uint32_t k = 0U; k < 9U; k++) {
                const int32_t v0 = anc[i].m[k];
                const int32_t v1 = anc[i + 1U].m[k];
                out_ccm_q10[k] = (int16_t)(v0 + ((v1 - v0) * num) / den);
            }
            /* Enforce exact row-sum == 1024 after integer interpolation */
            for (uint32_t r = 0U; r < 3U; r++) {
                const int32_t rsum = (int32_t)out_ccm_q10[r * 3U + 0U] +
                                     (int32_t)out_ccm_q10[r * 3U + 1U] +
                                     (int32_t)out_ccm_q10[r * 3U + 2U];
                out_ccm_q10[r * 3U + r] = (int16_t)(out_ccm_q10[r * 3U + r] + (1024 - rsum));
            }
            return;
        }
    }
}

typedef struct IspRuntime {
    QcomCamBayerFmt        fmt;
    int32_t                blk10;
    uint32_t               gain_r;
    uint32_t               gain_g;
    uint32_t               gain_b;
    uint8_t                use_ccm;
    uint8_t                use_bt709;
    uint8_t                full_range;
    int32_t                brightness;
    int16_t                ccm[9];
    const uint8_t         *gamma257;
    const QcomCamLscTable *lsc;
    uint32_t               raw_w;
    uint32_t               raw_h;
} IspRuntime;

static inline uint32_t sample_lsc_q10(const uint16_t mesh[FUXI_EEPROM_LSC_NODES],
                                      uint32_t sx, uint32_t sy, uint32_t raw_w, uint32_t raw_h)
{
    /* Bilinear interpolation on 17x13 mesh in Q8 fractional coordinates */
    const uint32_t ux8 = (raw_w > 1U) ? ((sx * ((FUXI_EEPROM_LSC_W - 1U) << 8)) / (raw_w - 1U)) : 0U;
    const uint32_t uy8 = (raw_h > 1U) ? ((sy * ((FUXI_EEPROM_LSC_H - 1U) << 8)) / (raw_h - 1U)) : 0U;
    uint32_t ix = ux8 >> 8;
    uint32_t iy = uy8 >> 8;
    const uint32_t fx = ux8 & 0xFFU;
    const uint32_t fy = uy8 & 0xFFU;
    if (ix >= FUXI_EEPROM_LSC_W - 1U) ix = FUXI_EEPROM_LSC_W - 2U;
    if (iy >= FUXI_EEPROM_LSC_H - 1U) iy = FUXI_EEPROM_LSC_H - 2U;

    const uint32_t row0 = iy * FUXI_EEPROM_LSC_W + ix;
    const uint32_t row1 = row0 + FUXI_EEPROM_LSC_W;
    const uint32_t top = ((uint32_t)mesh[row0] * (256U - fx) + (uint32_t)mesh[row0 + 1U] * fx + 128U) >> 8;
    const uint32_t bot = ((uint32_t)mesh[row1] * (256U - fx) + (uint32_t)mesh[row1 + 1U] * fx + 128U) >> 8;
    return (top * (256U - fy) + bot * fy + 128U) >> 8;
}

static void prepare_isp_runtime(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                IspRuntime *rt, QcomCamIspMetrics *out_metrics)
{
    rt->fmt        = cfg->bayer_fmt;
    rt->blk10      = (int32_t)qcom_cam_isp_black_level10(cfg->sensor_id);
    rt->use_ccm    = cfg->use_ccm;
    rt->use_bt709  = cfg->use_bt709;
    rt->full_range = cfg->full_range;
    rt->brightness = cfg->brightness_offset;
    if (rt->brightness < -64) rt->brightness = -64;
    if (rt->brightness >  64) rt->brightness =  64;
    rt->gamma257   = cfg->use_sensor_gamma ? qcom_cam_isp_sensor_gamma_lut(cfg->sensor_id) : NULL;
    rt->lsc        = (cfg->lsc && cfg->lsc->valid) ? cfg->lsc : NULL;
    rt->raw_w      = raw_w;
    rt->raw_h      = raw_h;

    /* 30x16 10-bit grid sample for auto-exposure, gray-world AWB, and CCT estimation */
    uint64_t sum_r = 1ULL, sum_g = 1ULL, sum_b = 1ULL;
    uint32_t samples = 0U;
    for (uint32_t gy = 1U; gy < 17U; gy++) {
        uint32_t sy = ((gy * raw_h) / 18U) & ~1U;
        if (sy + 1U >= raw_h) sy = (raw_h - 2U) & ~1U;
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + raw_stride;
        for (uint32_t gx = 1U; gx < 31U; gx++) {
            uint32_t sx = ((gx * raw_w) / 32U) & ~1U;
            if (sx + 1U >= raw_w) sx = (raw_w - 2U) & ~1U;
            int32_t p00 = (int32_t)qcom_cam_raw10_px10(r0, sx)      - rt->blk10;
            int32_t p01 = (int32_t)qcom_cam_raw10_px10(r0, sx + 1U) - rt->blk10;
            int32_t p10 = (int32_t)qcom_cam_raw10_px10(r1, sx)      - rt->blk10;
            int32_t p11 = (int32_t)qcom_cam_raw10_px10(r1, sx + 1U) - rt->blk10;
            if (p00 < 0) p00 = 0;
            if (p01 < 0) p01 = 0;
            if (p10 < 0) p10 = 0;
            if (p11 < 0) p11 = 0;
            int32_t rr, gg, bb;
            split_bayer(rt->fmt, p00, p01, p10, p11, &rr, &gg, &bb);
            sum_r += (uint64_t)rr;
            sum_g += (uint64_t)gg;
            sum_b += (uint64_t)bb;
            samples++;
        }
    }

    const uint32_t avg_g10 = (uint32_t)(sum_g / ((uint64_t)samples + 1ULL));
    uint32_t gain_g;
    if (cfg->ae_auto) {
        /* Target linear green mean = 256 (1/4 of 10-bit full scale -> mid-gray after gamma) */
        gain_g = (avg_g10 >= 16U) ? ((256U * 256U) / avg_g10) : (16U * 256U);
        if (gain_g < 128U) gain_g = 128U;        /* Allow 0.5x attenuation for bright scenes */
        if (gain_g > 12U * 256U) gain_g = 12U * 256U;
    } else {
        gain_g = cfg->digital_gain_q8 ? cfg->digital_gain_q8 : 256U;
        if (gain_g < 64U) gain_g = 64U;
        if (gain_g > 16U * 256U) gain_g = 16U * 256U;
    }

    /* Optional module-to-golden EEPROM AWB correction ratio (Q10, 1024 = 1.0) */
    uint32_t cal_r_q10 = 1024U;
    uint32_t cal_b_q10 = 1024U;
    if (cfg->eeprom_rg_q10 >= 200U && cfg->golden_rg_q10 >= 200U) {
        cal_r_q10 = ((uint32_t)cfg->golden_rg_q10 * 1024U) / (uint32_t)cfg->eeprom_rg_q10;
        if (cal_r_q10 < 768U)  cal_r_q10 = 768U;
        if (cal_r_q10 > 1365U) cal_r_q10 = 1365U;
    }
    if (cfg->eeprom_bg_q10 >= 200U && cfg->golden_bg_q10 >= 200U) {
        cal_b_q10 = ((uint32_t)cfg->golden_bg_q10 * 1024U) / (uint32_t)cfg->eeprom_bg_q10;
        if (cal_b_q10 < 768U)  cal_b_q10 = 768U;
        if (cal_b_q10 > 1365U) cal_b_q10 = 1365U;
    }

    uint32_t gain_r, gain_b, cct_k;
    if (cfg->wb_auto) {
        const uint32_t rg_q10 = (uint32_t)((sum_r * 1024ULL) / (sum_g + 1ULL));
        const uint32_t bg_q10 = (uint32_t)((sum_b * 1024ULL) / (sum_g + 1ULL));
        cct_k = qcom_cam_isp_estimate_cct(cfg->sensor_id, rg_q10, bg_q10);

        gain_r = (uint32_t)(((uint64_t)gain_g * sum_g) / (sum_r + 1ULL));
        gain_b = (uint32_t)(((uint64_t)gain_g * sum_g) / (sum_b + 1ULL));
        gain_r = (uint32_t)(((uint64_t)gain_r * cal_r_q10 + 512ULL) >> 10);
        gain_b = (uint32_t)(((uint64_t)gain_b * cal_b_q10 + 512ULL) >> 10);
        if (gain_r < gain_g / 2U) gain_r = gain_g / 2U;
        if (gain_r > gain_g * 3U) gain_r = gain_g * 3U;
        if (gain_b < gain_g / 2U) gain_b = gain_g / 2U;
        if (gain_b > gain_g * 3U) gain_b = gain_g * 3U;
    } else {
        cct_k = cfg->wb_temp_k ? cfg->wb_temp_k : 5000U;
        if (cct_k < 1900U) cct_k = 1900U;
        if (cct_k > 8500U) cct_k = 8500U;
        uint32_t rg_g8 = 256U, bg_g8 = 256U;
        qcom_cam_isp_wb_gains_for_cct(cfg->sensor_id, cct_k, &rg_g8, &bg_g8);
        gain_r = (uint32_t)(((uint64_t)gain_g * rg_g8 * cal_r_q10) >> 18);
        gain_b = (uint32_t)(((uint64_t)gain_g * bg_g8 * cal_b_q10) >> 18);
    }

    rt->gain_r = gain_r;
    rt->gain_g = gain_g;
    rt->gain_b = gain_b;

    if (rt->use_ccm) {
        qcom_cam_isp_interp_ccm(cfg->sensor_id, cct_k, rt->ccm);
    } else {
        rt->ccm[0] = 1024; rt->ccm[1] = 0;    rt->ccm[2] = 0;
        rt->ccm[3] = 0;    rt->ccm[4] = 1024; rt->ccm[5] = 0;
        rt->ccm[6] = 0;    rt->ccm[7] = 0;    rt->ccm[8] = 1024;
    }

    if (out_metrics) {
        out_metrics->est_cct_k  = cct_k;
        out_metrics->gain_r_q8  = gain_r;
        out_metrics->gain_g_q8  = gain_g;
        out_metrics->gain_b_q8  = gain_b;
        out_metrics->avg_luma10 = avg_g10;
        for (uint32_t k = 0U; k < 9U; k++) out_metrics->ccm_q10[k] = rt->ccm[k];
    }
}

static inline uint8_t apply_gamma10(const IspRuntime *rt, int32_t v10)
{
    if (v10 <= 0) return 0U;
    if (v10 >= 1023) return 255U;
    if (rt->gamma257) {
        const uint32_t idx  = (uint32_t)v10 >> 2;
        const uint32_t frac = (uint32_t)v10 & 3U;
        const uint32_t g0   = rt->gamma257[idx];
        const uint32_t g1   = rt->gamma257[idx + 1U];
        return (uint8_t)((g0 * (4U - frac) + g1 * frac + 2U) >> 2);
    }
    return kGammaLut[(uint32_t)v10 >> 2];
}

static inline void debayer_px_rgb_rt(const uint8_t *r0, const uint8_t *r1, uint32_t sx, uint32_t sy,
                                     const IspRuntime *rt,
                                     uint8_t *out_r, uint8_t *out_g, uint8_t *out_b)
{
    int32_t p00 = (int32_t)qcom_cam_raw10_px10(r0, sx)      - rt->blk10;
    int32_t p01 = (int32_t)qcom_cam_raw10_px10(r0, sx + 1U) - rt->blk10;
    int32_t p10 = (int32_t)qcom_cam_raw10_px10(r1, sx)      - rt->blk10;
    int32_t p11 = (int32_t)qcom_cam_raw10_px10(r1, sx + 1U) - rt->blk10;
    if (p00 < 0) p00 = 0;
    if (p01 < 0) p01 = 0;
    if (p10 < 0) p10 = 0;
    if (p11 < 0) p11 = 0;

    int32_t rl, gl, bl;
    split_bayer(rt->fmt, p00, p01, p10, p11, &rl, &gl, &bl);

    if (rt->lsc) {
        const uint32_t lr  = sample_lsc_q10(rt->lsc->gain_q10[0], sx, sy, rt->raw_w, rt->raw_h);
        const uint32_t lgr = sample_lsc_q10(rt->lsc->gain_q10[1], sx, sy, rt->raw_w, rt->raw_h);
        const uint32_t lgb = sample_lsc_q10(rt->lsc->gain_q10[2], sx, sy, rt->raw_w, rt->raw_h);
        const uint32_t lb  = sample_lsc_q10(rt->lsc->gain_q10[3], sx, sy, rt->raw_w, rt->raw_h);
        rl = (int32_t)(((uint32_t)rl * lr + 512U) >> 10);
        gl = (int32_t)(((uint32_t)gl * ((lgr + lgb) >> 1) + 512U) >> 10);
        bl = (int32_t)(((uint32_t)bl * lb + 512U) >> 10);
    }

    rl = clamp_10((int32_t)(((uint32_t)rl * rt->gain_r + 128U) >> 8));
    gl = clamp_10((int32_t)(((uint32_t)gl * rt->gain_g + 128U) >> 8));
    bl = clamp_10((int32_t)(((uint32_t)bl * rt->gain_b + 128U) >> 8));

    int32_t rc = rl, gc = gl, bc = bl;
    if (rt->use_ccm) {
        const int16_t *m = rt->ccm;
        rc = clamp_10((m[0] * rl + m[1] * gl + m[2] * bl + 512) >> 10);
        gc = clamp_10((m[3] * rl + m[4] * gl + m[5] * bl + 512) >> 10);
        bc = clamp_10((m[6] * rl + m[7] * gl + m[8] * bl + 512) >> 10);
    }

    *out_r = apply_gamma10(rt, rc);
    *out_g = apply_gamma10(rt, gc);
    *out_b = apply_gamma10(rt, bc);
}

static inline uint8_t rgb_to_y(const IspRuntime *rt, int32_t r, int32_t g, int32_t b)
{
    int32_t y;
    if (rt->use_bt709) {
        y = rt->full_range
            ? ((54 * r + 183 * g + 18 * b + 128) >> 8)
            : (((47 * r + 157 * g + 16 * b + 128) >> 8) + 16);
    } else {
        /* Matches Chromatix cst12_ife BT.601 coefficients */
        y = rt->full_range
            ? ((77 * r + 150 * g + 29 * b + 128) >> 8)
            : (((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
    }
    return clamp_u8(y + rt->brightness);
}

static inline void rgb_to_uv(const IspRuntime *rt, int32_t r, int32_t g, int32_t b,
                             uint8_t *out_u, uint8_t *out_v)
{
    int32_t u, v;
    if (rt->use_bt709) {
        if (rt->full_range) {
            u = ((-29 * r - 99 * g + 128 * b + 128) >> 8) + 128;
            v = ((128 * r - 116 * g - 12 * b + 128) >> 8) + 128;
        } else {
            u = ((-26 * r - 86 * g + 112 * b + 128) >> 8) + 128;
            v = ((112 * r - 102 * g - 10 * b + 128) >> 8) + 128;
        }
    } else {
        if (rt->full_range) {
            /* Exact cst12_ife BT.601 full-range: [-43, -85, 128] / [128, -107, -21] */
            u = ((-43 * r - 85 * g + 128 * b + 128) >> 8) + 128;
            v = ((128 * r - 107 * g - 21 * b + 128) >> 8) + 128;
        } else {
            u = ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
            v = ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
        }
    }
    *out_u = clamp_u8(u);
    *out_v = clamp_u8(v);
}

int qcom_cam_isp_process_raw10_to_nv12_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *y_dst, uint32_t y_stride,
                                               uint8_t *uv_dst, uint32_t uv_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !y_dst || !uv_dst || raw_w < 4U || raw_h < 4U ||
        dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;
    if (y_stride < dst_w || uv_stride < dst_w) return -3;

    IspRuntime rt;
    prepare_isp_runtime(raw, raw_w, raw_h, raw_stride, cfg, &rt, out_metrics);

    const uint32_t step_x = ((raw_w - 2U) << 16) / dst_w;
    const uint32_t step_y = ((raw_h - 2U) << 16) / dst_h;

    for (uint32_t dy = 0U; dy < dst_h; dy++) {
        uint32_t sy = ((dy * step_y) >> 16) & ~1U;
        if (sy + 1U >= raw_h) sy = (raw_h - 2U) & ~1U;
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + raw_stride;
        uint8_t *y_row  = y_dst + (size_t)dy * (size_t)y_stride;
        uint8_t *uv_row = ((dy & 1U) == 0U) ? (uv_dst + (size_t)(dy >> 1) * (size_t)uv_stride) : NULL;

        uint32_t fx = 0U;
        for (uint32_t dx = 0U; dx < dst_w; dx++, fx += step_x) {
            uint32_t sx = (fx >> 16) & ~1U;
            if (sx + 1U >= raw_w) sx = (raw_w - 2U) & ~1U;
            uint8_t r8, g8, b8;
            debayer_px_rgb_rt(r0, r1, sx, sy, &rt, &r8, &g8, &b8);
            y_row[dx] = rgb_to_y(&rt, r8, g8, b8);
            if (uv_row && ((dx & 1U) == 0U)) {
                rgb_to_uv(&rt, r8, g8, b8, &uv_row[dx], &uv_row[dx + 1U]);
            }
        }
    }
    return 0;
}

int qcom_cam_isp_process_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!nv12_dst || dst_w < 2U || dst_h < 2U || (dst_w & 1U) || (dst_h & 1U)) {
        return -1;
    }
    uint8_t *uv_plane = nv12_dst + (size_t)dst_w * (size_t)dst_h;
    return qcom_cam_isp_process_raw10_to_nv12_strided(
        raw, raw_w, raw_h, raw_stride, cfg,
        nv12_dst, dst_w, uv_plane, dst_w, dst_w, dst_h, out_metrics);
}

int qcom_cam_isp_process_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !yuy2_dst || raw_w < 4U || raw_h < 4U ||
        dst_w < 2U || dst_h < 1U || (dst_w & 1U)) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;

    IspRuntime rt;
    prepare_isp_runtime(raw, raw_w, raw_h, raw_stride, cfg, &rt, out_metrics);

    const uint32_t step_x = ((raw_w - 2U) << 16) / dst_w;
    const uint32_t step_y = ((raw_h - 2U) << 16) / dst_h;

    for (uint32_t dy = 0U; dy < dst_h; dy++) {
        uint32_t sy = ((dy * step_y) >> 16) & ~1U;
        if (sy + 1U >= raw_h) sy = (raw_h - 2U) & ~1U;
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + raw_stride;
        uint8_t *dst_row = yuy2_dst + (size_t)dy * dst_w * 2U;

        uint32_t fx = 0U;
        for (uint32_t dx = 0U; dx < dst_w; dx += 2U) {
            uint32_t sx0 = (fx >> 16) & ~1U;
            fx += step_x;
            uint32_t sx1 = (fx >> 16) & ~1U;
            fx += step_x;
            if (sx0 + 1U >= raw_w) sx0 = (raw_w - 2U) & ~1U;
            if (sx1 + 1U >= raw_w) sx1 = (raw_w - 2U) & ~1U;

            uint8_t r0p, g0p, b0p, r1p, g1p, b1p;
            debayer_px_rgb_rt(r0, r1, sx0, sy, &rt, &r0p, &g0p, &b0p);
            debayer_px_rgb_rt(r0, r1, sx1, sy, &rt, &r1p, &g1p, &b1p);

            const int32_t rm = ((int32_t)r0p + (int32_t)r1p) >> 1;
            const int32_t gm = ((int32_t)g0p + (int32_t)g1p) >> 1;
            const int32_t bm = ((int32_t)b0p + (int32_t)b1p) >> 1;
            uint8_t u8, v8;
            rgb_to_uv(&rt, rm, gm, bm, &u8, &v8);

            dst_row[dx * 2U + 0U] = rgb_to_y(&rt, r0p, g0p, b0p);
            dst_row[dx * 2U + 1U] = u8;
            dst_row[dx * 2U + 2U] = rgb_to_y(&rt, r1p, g1p, b1p);
            dst_row[dx * 2U + 3U] = v8;
        }
    }
    return 0;
}

int qcom_cam_isp_process_raw10_to_bgra_strided(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                               uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                               uint8_t *bgra_dst, uint32_t bgra_stride,
                                               uint32_t dst_w, uint32_t dst_h,
                                               QcomCamIspMetrics *out_metrics)
{
    if (!raw || !cfg || !bgra_dst || raw_w < 4U || raw_h < 4U || dst_w < 1U || dst_h < 1U) {
        return -1;
    }
    const uint32_t min_stride = ((raw_w + 3U) / 4U) * 5U;
    if (raw_stride < min_stride) return -2;
    if ((uint64_t)bgra_stride < (uint64_t)dst_w * 4ULL) return -3;

    IspRuntime rt;
    prepare_isp_runtime(raw, raw_w, raw_h, raw_stride, cfg, &rt, out_metrics);

    const uint32_t step_x = ((raw_w - 2U) << 16) / dst_w;
    const uint32_t step_y = ((raw_h - 2U) << 16) / dst_h;

    for (uint32_t dy = 0U; dy < dst_h; dy++) {
        uint32_t sy = ((dy * step_y) >> 16) & ~1U;
        if (sy + 1U >= raw_h) sy = (raw_h - 2U) & ~1U;
        const uint8_t *r0 = raw + (size_t)sy * raw_stride;
        const uint8_t *r1 = r0 + raw_stride;
        uint8_t *dst_row = bgra_dst + (size_t)dy * (size_t)bgra_stride;

        uint32_t fx = 0U;
        for (uint32_t dx = 0U; dx < dst_w; dx++, fx += step_x) {
            uint32_t sx = (fx >> 16) & ~1U;
            if (sx + 1U >= raw_w) sx = (raw_w - 2U) & ~1U;
            uint8_t r8, g8, b8;
            debayer_px_rgb_rt(r0, r1, sx, sy, &rt, &r8, &g8, &b8);
            dst_row[dx * 4U + 0U] = clamp_u8((int32_t)b8 + rt.brightness);
            dst_row[dx * 4U + 1U] = clamp_u8((int32_t)g8 + rt.brightness);
            dst_row[dx * 4U + 2U] = clamp_u8((int32_t)r8 + rt.brightness);
            dst_row[dx * 4U + 3U] = 0xFFU;
        }
    }
    return 0;
}

int qcom_cam_isp_process_raw10_to_bgra(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                       uint32_t raw_stride, const QcomCamIspConfig *cfg,
                                       uint8_t *bgra_dst, uint32_t dst_w, uint32_t dst_h,
                                       QcomCamIspMetrics *out_metrics)
{
    if (!bgra_dst || dst_w < 1U || dst_h < 1U || dst_w > (0xFFFFFFFFU / 4U)) {
        return -1;
    }
    return qcom_cam_isp_process_raw10_to_bgra_strided(
        raw, raw_w, raw_h, raw_stride, cfg,
        bgra_dst, dst_w * 4U, dst_w, dst_h, out_metrics);
}

int qcom_cam_debayer_raw10_to_nv12(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *nv12_dst, uint32_t dst_w, uint32_t dst_h)
{
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.bayer_fmt = fmt;
    return qcom_cam_isp_process_raw10_to_nv12(raw, raw_w, raw_h, raw_stride, &cfg,
                                              nv12_dst, dst_w, dst_h, NULL);
}

int qcom_cam_debayer_raw10_to_yuy2(const uint8_t *raw, uint32_t raw_w, uint32_t raw_h,
                                   uint32_t raw_stride, QcomCamBayerFmt fmt,
                                   uint8_t *yuy2_dst, uint32_t dst_w, uint32_t dst_h)
{
    QcomCamIspConfig cfg;
    qcom_cam_isp_default_config(&cfg, QCOM_CAM_REAR_MAIN);
    cfg.bayer_fmt = fmt;
    return qcom_cam_isp_process_raw10_to_yuy2(raw, raw_w, raw_h, raw_stride, &cfg,
                                              yuy2_dst, dst_w, dst_h, NULL);
}
