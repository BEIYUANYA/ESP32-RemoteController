/**
 * @file attitude_pub.h
 * @brief 姿态快照：把 100Hz 解算任务的结果交给界面任务读
 *
 * 为什么单独一层：ahrs.c 是纯算法，不认识任务；ui.c 是纯显示，不认识 IMU。
 * 两边都只依赖这个小结构，谁也不用 include 谁。
 *
 *   main.c 的 imu_attitude_task  →  attitude_publish()
 *   ui.c 的 姿态界面 / HOME 温度行 →  attitude_get()
 *
 * 写的一方 100Hz、读的一方 ~30Hz，读写不是同一个任务，所以内部用临界区
 * 复制整块快照 —— 否则界面可能读到「新的 pitch + 旧的 yaw」这种跨帧混搭。
 * 临界区只有几十纳秒，对 100Hz 采样没有影响。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 一帧姿态快照（单位：度 / 摄氏度） */
typedef struct {
    float    pitch;     /**< 俯仰，[-90, +90]，抬头为正 */
    float    roll;      /**< 横滚，(-180, +180]，右倾为正 */
    float    yaw;       /**< 偏航，(-180, +180]，无绝对参考，上电朝向即 0 */
    float    temp_c;    /**< IMU 片上温度，℃（BMI160 的测温，不是环境温度） */
    bool     valid;     /**< 是否已经出过至少一帧有效姿态 */
    uint32_t seq;       /**< 发布计数，只增不减，读侧可用来看有没有更新 */
} attitude_snapshot_t;

/**
 * @brief 发布一帧姿态（由 IMU 任务调用）
 *
 * 传进来的 seq 会被忽略，由本函数自己填。
 */
void attitude_publish(const attitude_snapshot_t *s);

/**
 * @brief 取最近一帧姿态
 *
 * @param out 拷到这里；为 NULL 时不拷贝，只返回状态
 * @return true  已有有效姿态，*out 被填好
 * @return false 上电后还没出过有效帧（IMU 没接 / 还没对准），*out 不动
 */
bool attitude_get(attitude_snapshot_t *out);

/**
 * @brief IMU 是否可用（等价于「出过至少一帧有效姿态」）
 */
bool attitude_available(void);

/**
 * @brief 请求「把当前朝向记为 Yaw = 0」（界面按键触发）
 *
 * 六轴系统没有绝对航向，Yaw 只能在设备**静止时**人为定一个零点。
 * 界面按下 L_UP 时调它，由 IMU 任务在下一拍消费掉并调 ahrs_reset_yaw()。
 * 之所以不直接调 ahrs_*：ahrs 的状态体在 IMU 任务栈上，跨任务读写四元数
 * 会把解算打断。请求只置一个标志，动作仍在解算线程里做。
 */
void attitude_request_yaw_reset(void);

/**
 * @brief 消费一次「归零」请求（由 IMU 任务调用）
 *
 * @return true 表示这次需要做一次归零；标志读完即清。
 */
bool attitude_take_yaw_reset(void);

#ifdef __cplusplus
}
#endif
