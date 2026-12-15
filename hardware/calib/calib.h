/**
 * @file calib.h
 * @brief 摇杆 / 旋钮校准：量程、中位、死区、反向、交换 XY
 *
 * 为什么需要它：
 *   四个电位器（左右摇杆 X/Y、左右旋钮）的个体差异很大——行程打不满、
 *   中位不落在中点、两半行程不对称、接线上来就是反的。原来是一条写死的
 *   200~3900 → 0~100 的映射，谁也修不了。
 *
 * 两种刻度：
 *   校准页（给人看）：0~500。摇杆每轴中位固定 250。
 *   正常输出（给遥控用）：0~100。由同一套映射直接换算，绘制代码不用改。
 *
 * 采样在外面做：本模块不依赖 ADC，调用方把 adc 原始值传进来，
 *   这样「校准页读原始值」和「遥控页读数」走的是同一段映射。
 *
 * 存储：AT24C02 0x30 起 56 字节（7 个 8 字节页，逐页写）。
 */
#ifndef CALIB_H
#define CALIB_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/** 四个可校准部件。前两个是旋钮（没有中位），后两个是摇杆 */
typedef enum {
    CAL_KNOB_L = 0,
    CAL_KNOB_R,
    CAL_STICK_L,
    CAL_STICK_R,
    CAL_ITEM_COUNT,
} calib_item_t;

/** 校准页刻度：旋钮 0~500，摇杆每轴 0~500、中位 250 */
#define CAL_SCALE       500
#define CAL_SCALE_MID   250

/** 一个轴的可调参数（8 字节，正好一页） */
typedef struct {
    uint16_t rmin;      /* 记录到的原始最小值 */
    uint16_t rmax;      /* 记录到的原始最大值 */
    uint16_t center;    /* 中位原始值（旋钮不用） */
    uint16_t dz;        /* 中位死区，单位是原始计数 */
} calib_axis_t;

/**
 * @brief 上电读回校准值；没有有效数据就用默认值
 *
 * 默认值 = 改造前的行为（200/3900/2048/60，左摇杆两轴反向）。
 * 读失败也不致命，界面照常能进。
 */
esp_err_t calib_init(void);

/** 把当前校准值写回 EEPROM（7 次页写）。改完参数由界面调用 */
esp_err_t calib_save(void);

/** 还有没落盘的改动 */
bool calib_dirty(void);

/** 某个轴的只读参数；it/axis 越界返回 NULL */
const calib_axis_t *calib_axis(calib_item_t it, int axis);

/** 是否摇杆（旋钮没有中位/死区） */
bool calib_is_stick(calib_item_t it);

/**
 * @brief 这个「输出轴」实际该去读哪个物理轴
 *
 * 开了「交换 XY」时返回 1-axis。旋钮永远返回 axis。
 */
int calib_phy_axis(calib_item_t it, int axis);

/** 原始值 → 0~500（校准页显示用）。raw < 0（读失败）返回中位/0 */
uint16_t calib_value(calib_item_t it, int axis, int raw);

/** 原始值 → 0~100（正常遥控输出用） */
uint16_t calib_pct(calib_item_t it, int axis, int raw);

/* ---- 记录：把当前采样值直接设成该项，然后整体夹紧 ---- */

void calib_record_min(calib_item_t it, int axis, int raw);
void calib_record_max(calib_item_t it, int axis, int raw);
/** 摇杆中位；旋钮没有中位，调用无效 */
void calib_record_center(calib_item_t it, int axis, int raw);

/** 手动微调下限/上限（界面长按连发时 delta = ±10） */
void calib_set_limit(calib_item_t it, int axis, bool is_max, int delta);

/** 手动微调死区（原始计数，夹在 0~300 且不能吃掉半个行程） */
void calib_set_dz(calib_item_t it, int delta);

/** 下面几个返回改动之后的状态 */
bool calib_toggle_inv(calib_item_t it, int axis);
bool calib_toggle_swap(calib_item_t it);      /* 旋钮调用返回 false */
bool calib_inv(calib_item_t it, int axis);
bool calib_swap(calib_item_t it);

/** 单项恢复默认（左摇杆恢复后仍然是两轴反向） */
void calib_reset(calib_item_t it);
void calib_reset_all(void);

#endif /* CALIB_H */
