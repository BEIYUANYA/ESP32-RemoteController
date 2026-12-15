#include "calib.h"
#include "at24c02.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "CALIB";

/* AT24C02 一页 8 字节，写不能跨页。56 = 7 页，从 0x30 开始正好一路排到 0x67：
 *   0x00 开机计数 / 0x18 nRF24 / 0x20 开关(ui) / 0x30 起归校准用 */
#define CAL_EEPROM_ADDR   0x0030
#define CAL_MAGIC         0xC1
#define CAL_VER           1
#define CAL_DATA_SIZE     56

/* 默认值 = 改造前写死的 200~3900，所以升级固件后手感不变 */
#define CAL_DEF_MIN       200
#define CAL_DEF_MAX       3900
#define CAL_DEF_CENTER    2048
#define CAL_DEF_DZ        60

/* 防呆上下限：记录/微调之后统一夹到这个范围里，
 * 一次误操作不会把映射搞成除以 0 或者整根不动 */
#define CAL_RAW_LO        100
#define CAL_RAW_HI        3995
#define CAL_MIN_SPAN      600     /* 上下限至少差这么多 */
#define CAL_CENTER_GUARD  150     /* 中位离两端至少这么远 */
#define CAL_DZ_MAX        300

typedef struct {
    uint8_t      magic;
    uint8_t      ver;
    uint8_t      crc;
    uint8_t      pad0;
    calib_axis_t knob[2];
    calib_axis_t stick[2][2];
    uint8_t      knob_inv;      /* bit0 左旋钮 bit1 右旋钮 */
    uint8_t      stick_inv;     /* bit0 左X bit1 左Y bit2 右X bit3 右Y */
    uint8_t      stick_swap;    /* bit0 左摇杆 bit1 右摇杆 */
    uint8_t      pad1;
} calib_data_t;

_Static_assert(sizeof(calib_data_t) == CAL_DATA_SIZE, "校准块必须正好 56 字节（7 页）");

static calib_data_t s_cal;
static bool         s_dirty = false;

/* ================================================================
 *  索引与默认值
 * ================================================================ */

bool calib_is_stick(calib_item_t it)
{
    return (it == CAL_STICK_L || it == CAL_STICK_R);
}

static calib_axis_t *axis_ptr(calib_item_t it, int axis)
{
    switch (it) {
    case CAL_KNOB_L:  return &s_cal.knob[0];
    case CAL_KNOB_R:  return &s_cal.knob[1];
    case CAL_STICK_L: return &s_cal.stick[0][axis & 1];
    case CAL_STICK_R: return &s_cal.stick[1][axis & 1];
    default:          return NULL;
    }
}

const calib_axis_t *calib_axis(calib_item_t it, int axis)
{
    return axis_ptr(it, axis);
}

static void axis_default(calib_axis_t *a)
{
    a->rmin   = CAL_DEF_MIN;
    a->rmax   = CAL_DEF_MAX;
    a->center = CAL_DEF_CENTER;
    a->dz     = CAL_DEF_DZ;
}

/* ================================================================
 *  反向 / 交换位
 * ================================================================ */

static bool inv_get(calib_item_t it, int axis)
{
    if (it == CAL_KNOB_L || it == CAL_KNOB_R) {
        return ((s_cal.knob_inv >> (int)it) & 1) != 0;
    }
    if (!calib_is_stick(it)) return false;
    int bit = ((int)it - CAL_STICK_L) * 2 + (axis & 1);
    return ((s_cal.stick_inv >> bit) & 1) != 0;
}

static void inv_set(calib_item_t it, int axis, bool on)
{
    if (it == CAL_KNOB_L || it == CAL_KNOB_R) {
        uint8_t m = (uint8_t)(1u << (int)it);
        s_cal.knob_inv = on ? (uint8_t)(s_cal.knob_inv | m)
                            : (uint8_t)(s_cal.knob_inv & ~m);
        return;
    }
    if (!calib_is_stick(it)) return;
    int bit = ((int)it - CAL_STICK_L) * 2 + (axis & 1);
    uint8_t m = (uint8_t)(1u << bit);
    s_cal.stick_inv = on ? (uint8_t)(s_cal.stick_inv | m)
                         : (uint8_t)(s_cal.stick_inv & ~m);
}

bool calib_inv(calib_item_t it, int axis)
{
    return inv_get(it, axis);
}

bool calib_swap(calib_item_t it)
{
    if (!calib_is_stick(it)) return false;
    return ((s_cal.stick_swap >> ((int)it - CAL_STICK_L)) & 1) != 0;
}

int calib_phy_axis(calib_item_t it, int axis)
{
    axis &= 1;
    return calib_swap(it) ? (1 - axis) : axis;
}

bool calib_toggle_inv(calib_item_t it, int axis)
{
    bool on = !inv_get(it, axis);
    inv_set(it, axis, on);
    s_dirty = true;
    return on;
}

bool calib_toggle_swap(calib_item_t it)
{
    if (!calib_is_stick(it)) return false;
    uint8_t m = (uint8_t)(1u << ((int)it - CAL_STICK_L));
    s_cal.stick_swap = (uint8_t)(s_cal.stick_swap ^ m);
    s_dirty = true;
    return calib_swap(it);
}

/* ================================================================
 *  夹紧
 * ================================================================ */

static void axis_clamp(calib_axis_t *a)
{
    if (a->rmin < CAL_RAW_LO) a->rmin = CAL_RAW_LO;
    if (a->rmax > CAL_RAW_HI) a->rmax = CAL_RAW_HI;

    /* 跨度不够就先撑开上限，撑到顶了就反过来往下推下限 */
    if ((int)a->rmax < (int)a->rmin + CAL_MIN_SPAN) {
        a->rmax = (uint16_t)(a->rmin + CAL_MIN_SPAN);
    }
    if (a->rmax > CAL_RAW_HI) {
        a->rmax = CAL_RAW_HI;
        a->rmin = (uint16_t)(CAL_RAW_HI - CAL_MIN_SPAN);
    }

    /* 中位离两端至少 CAL_CENTER_GUARD，保证两边都有映射空间 */
    if ((int)a->center < (int)a->rmin + CAL_CENTER_GUARD) {
        a->center = (uint16_t)(a->rmin + CAL_CENTER_GUARD);
    }
    if ((int)a->center > (int)a->rmax - CAL_CENTER_GUARD) {
        a->center = (uint16_t)(a->rmax - CAL_CENTER_GUARD);
    }

    /* 死区不能吃掉半边的行程 */
    int dz_max = (int)a->center - (int)a->rmin - 10;
    int dz_max2 = (int)a->rmax - (int)a->center - 10;
    if (dz_max2 < dz_max) dz_max = dz_max2;
    if (dz_max < 0) dz_max = 0;
    if (dz_max > CAL_DZ_MAX) dz_max = CAL_DZ_MAX;
    if (a->dz > (uint16_t)dz_max) a->dz = (uint16_t)dz_max;
}

static void clamp_all(void)
{
    for (int i = 0; i < 2; i++) {
        axis_clamp(&s_cal.knob[i]);
        axis_clamp(&s_cal.stick[i][0]);
        axis_clamp(&s_cal.stick[i][1]);
    }
}

/* ================================================================
 *  映射
 * ================================================================ */

/**
 * @param center_mode 摇杆 true（中位 250 + 死区），旋钮 false（纯线性）
 */
static uint16_t map_axis(const calib_axis_t *a, int raw, bool center_mode)
{
    int rmin = (int)a->rmin;
    int rmax = (int)a->rmax;
    int v;

    if (raw < 0) return center_mode ? CAL_SCALE_MID : 0;

    if (!center_mode) {
        int span = rmax - rmin;
        if (span < 1) span = 1;
        v = (raw - rmin) * CAL_SCALE / span;
        if (v < 0) v = 0;
        if (v > CAL_SCALE) v = CAL_SCALE;
        return (uint16_t)v;
    }

    int lo_end = (int)a->center - (int)a->dz;
    int hi_beg = (int)a->center + (int)a->dz;

    if (raw < lo_end) {
        int span = lo_end - rmin;
        if (span < 1) span = 1;
        v = (raw - rmin) * CAL_SCALE_MID / span;
        if (v < 0) v = 0;
        if (v > CAL_SCALE_MID) v = CAL_SCALE_MID;
    } else if (raw > hi_beg) {
        int span = rmax - hi_beg;
        if (span < 1) span = 1;
        v = CAL_SCALE_MID + (raw - hi_beg) * CAL_SCALE_MID / span;
        if (v < CAL_SCALE_MID) v = CAL_SCALE_MID;
        if (v > CAL_SCALE) v = CAL_SCALE;
    } else {
        v = CAL_SCALE_MID;
    }
    return (uint16_t)v;
}

uint16_t calib_value(calib_item_t it, int axis, int raw)
{
    const calib_axis_t *a = calib_axis(it, axis);
    if (a == NULL) return 0;

    uint16_t v = map_axis(a, raw, calib_is_stick(it));
    if (inv_get(it, axis)) v = (uint16_t)(CAL_SCALE - v);
    return v;
}

uint16_t calib_pct(calib_item_t it, int axis, int raw)
{
    /* 500 份 → 100 份，四舍五入 */
    uint16_t v = calib_value(it, axis, raw);
    return (uint16_t)((v * 2u + 5u) / 10u);
}

/* ================================================================
 *  记录与微调
 * ================================================================ */

void calib_record_min(calib_item_t it, int axis, int raw)
{
    calib_axis_t *a = axis_ptr(it, axis);
    if (a == NULL || raw < 0 || raw > 4095) return;
    a->rmin = (uint16_t)raw;
    axis_clamp(a);
    s_dirty = true;
    ESP_LOGI(TAG, "记录下限：%s%s = %u（区间 %u~%u）",
             it == CAL_KNOB_L ? "左旋钮" : it == CAL_KNOB_R ? "右旋钮" :
             it == CAL_STICK_L ? "左摇杆" : "右摇杆",
             calib_is_stick(it) ? (axis ? " Y" : " X") : "",
             (unsigned)a->rmin, (unsigned)a->rmin, (unsigned)a->rmax);
}

void calib_record_max(calib_item_t it, int axis, int raw)
{
    calib_axis_t *a = axis_ptr(it, axis);
    if (a == NULL || raw < 0 || raw > 4095) return;
    a->rmax = (uint16_t)raw;
    axis_clamp(a);
    s_dirty = true;
    ESP_LOGI(TAG, "记录上限：%s%s = %u（区间 %u~%u）",
             it == CAL_KNOB_L ? "左旋钮" : it == CAL_KNOB_R ? "右旋钮" :
             it == CAL_STICK_L ? "左摇杆" : "右摇杆",
             calib_is_stick(it) ? (axis ? " Y" : " X") : "",
             (unsigned)a->rmax, (unsigned)a->rmin, (unsigned)a->rmax);
}

void calib_record_center(calib_item_t it, int axis, int raw)
{
    if (!calib_is_stick(it)) return;
    calib_axis_t *a = axis_ptr(it, axis);
    if (a == NULL || raw < 0 || raw > 4095) return;
    a->center = (uint16_t)raw;
    axis_clamp(a);
    s_dirty = true;
    ESP_LOGI(TAG, "记录中位：%s%s = %u",
             it == CAL_STICK_L ? "左摇杆" : "右摇杆",
             axis ? " Y" : " X", (unsigned)a->center);
}

void calib_set_limit(calib_item_t it, int axis, bool is_max, int delta)
{
    calib_axis_t *a = axis_ptr(it, axis);
    if (a == NULL) return;

    if (is_max) {
        int v = (int)a->rmax + delta;
        if (v < CAL_RAW_LO) v = CAL_RAW_LO;
        if (v > CAL_RAW_HI) v = CAL_RAW_HI;
        a->rmax = (uint16_t)v;
    } else {
        int v = (int)a->rmin + delta;
        if (v < CAL_RAW_LO) v = CAL_RAW_LO;
        if (v > CAL_RAW_HI) v = CAL_RAW_HI;
        a->rmin = (uint16_t)v;
    }
    axis_clamp(a);
    s_dirty = true;
}

void calib_set_dz(calib_item_t it, int delta)
{
    if (!calib_is_stick(it)) return;
    for (int axis = 0; axis < 2; axis++) {
        calib_axis_t *a = axis_ptr(it, axis);
        int v = (int)a->dz + delta;
        if (v < 0) v = 0;
        if (v > CAL_DZ_MAX) v = CAL_DZ_MAX;
        a->dz = (uint16_t)v;
        axis_clamp(a);
    }
    s_dirty = true;
}

void calib_reset(calib_item_t it)
{
    if (it == CAL_KNOB_L || it == CAL_KNOB_R) {
        axis_default(&s_cal.knob[it]);
        inv_set(it, 0, false);
    } else if (calib_is_stick(it)) {
        int si = (int)it - CAL_STICK_L;
        axis_default(&s_cal.stick[si][0]);
        axis_default(&s_cal.stick[si][1]);
        inv_set(it, 0, false);
        inv_set(it, 1, false);
        s_cal.stick_swap = (uint8_t)(s_cal.stick_swap & ~(1u << si));
    } else {
        return;
    }

    /* 左摇杆出厂就是反的（改造前那句 100 - pct），恢复默认要恢复成这样 */
    if (it == CAL_STICK_L) {
        inv_set(it, 0, true);
        inv_set(it, 1, true);
    }
    s_dirty = true;
    ESP_LOGI(TAG, "恢复默认：部件 %d", (int)it);
}

void calib_reset_all(void)
{
    for (int i = 0; i < (int)CAL_ITEM_COUNT; i++) {
        calib_reset((calib_item_t)i);
    }
    s_dirty = true;
}

/* ================================================================
 *  EEPROM
 * ================================================================ */

static uint8_t cal_crc(const calib_data_t *d)
{
    const uint8_t *p = (const uint8_t *)d;
    uint8_t c = 0x5A;
    for (size_t i = 0; i < sizeof(*d); i++) {
        if (i == 2) continue;                       /* 跳过 crc 自己 */
        c = (uint8_t)(((c << 1) | (c >> 7)) ^ p[i]);
    }
    return c;
}

bool calib_dirty(void)
{
    return s_dirty;
}

esp_err_t calib_save(void)
{
    calib_data_t tmp = s_cal;
    tmp.magic = CAL_MAGIC;
    tmp.ver   = CAL_VER;
    tmp.crc   = cal_crc(&tmp);

    const uint8_t *p = (const uint8_t *)&tmp;
    for (int i = 0; i < CAL_DATA_SIZE / 8; i++) {
        /* at24c02_write 每次只写一页（内部已经延时 5ms 等编程结束） */
        esp_err_t r = at24c02_write((uint16_t)(CAL_EEPROM_ADDR + i * 8), p + i * 8, 8);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "校准值写入失败（页 %d）", i);
            return r;
        }
    }
    s_dirty = false;
    ESP_LOGI(TAG, "校准值已保存到 EEPROM 0x%02X", CAL_EEPROM_ADDR);
    return ESP_OK;
}

esp_err_t calib_init(void)
{
    /* 先铺默认值：读不出来也照样能用 */
    memset(&s_cal, 0, sizeof(s_cal));
    s_cal.magic = CAL_MAGIC;
    s_cal.ver   = CAL_VER;
    for (int i = 0; i < 2; i++) {
        axis_default(&s_cal.knob[i]);
        axis_default(&s_cal.stick[i][0]);
        axis_default(&s_cal.stick[i][1]);
    }
    s_cal.knob_inv   = 0x00;
    s_cal.stick_inv  = 0x03;        /* 左摇杆 X/Y 反向：保持改造前的手感 */
    s_cal.stick_swap = 0x00;
    s_dirty = false;

    uint8_t buf[CAL_DATA_SIZE];
    esp_err_t r = at24c02_read(CAL_EEPROM_ADDR, buf, sizeof(buf));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "校准值读取失败(0x%x)，用默认值", r);
        return r;
    }

    calib_data_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != CAL_MAGIC) {
        ESP_LOGW(TAG, "校准值没有魔数(0x%02X)，用默认值", tmp.magic);
        return ESP_ERR_NOT_FOUND;
    }
    if (tmp.ver != CAL_VER) {
        ESP_LOGW(TAG, "校准值版本 %u 不认识，用默认值", tmp.ver);
        return ESP_ERR_INVALID_VERSION;
    }
    if (tmp.crc != cal_crc(&tmp)) {
        ESP_LOGW(TAG, "校准值校验失败，用默认值");
        return ESP_ERR_INVALID_CRC;
    }

    s_cal = tmp;
    clamp_all();                /* 旧数据也过一遍，越界就拉回来 */
    s_dirty = false;

    ESP_LOGI(TAG, "校准值已读回：左旋钮 %u~%u 右旋钮 %u~%u "
                  "左摇杆X %u~%u(中%u) 左摇杆Y %u~%u(中%u)",
             s_cal.knob[0].rmin, s_cal.knob[0].rmax,
             s_cal.knob[1].rmin, s_cal.knob[1].rmax,
             s_cal.stick[0][0].rmin, s_cal.stick[0][0].rmax, s_cal.stick[0][0].center,
             s_cal.stick[0][1].rmin, s_cal.stick[0][1].rmax, s_cal.stick[0][1].center);
    return ESP_OK;
}
