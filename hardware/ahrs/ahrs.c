/**
 * @file ahrs.c
 * @brief Mahony 互补滤波 + 陀螺零偏静态标定/静止跟踪 的姿态解算实现
 *
 * ---------------------------------------------------------------
 * 算法
 * ---------------------------------------------------------------
 * Mahony 滤波（Robert Mahony, T. Hamel, J.-M. Pflimlin, 2008）是显式互补滤波
 * 在 SO(3) 上的形式。核心思想只有一句话：
 *
 *     「陀螺仪短期准但会漂，加速度计长期准但很吵，
 *       用加速度计测出的重力方向去纠正陀螺的积分。」
 *
 * 每帧做四件事：
 *
 *   1. 由当前四元数推算「重力应该在机体系的哪个方向」
 *   2. 与加速度计实测的方向做叉乘 —— 叉乘结果就是姿态误差（轴 = 旋转轴，
 *      模长 = 夹角的正弦），这是 SO(3) 上比「角度差」更干净的表达
 *   3. 用这个误差去修正角速度：比例项立刻拉一把，积分项慢慢学出残差
 *   4. 用修正后的角速度积分四元数，归一化
 *
 * 相比 Madgwick，Mahony 只有 Kp/Ki 两个参数、没有梯度下降的步长问题，
 * 调参直觉更清楚；计算量也略小（无开方迭代），代价是收敛稍慢一点点。
 *
 * ---------------------------------------------------------------
 * 六轴系统测不到 Yaw —— 误差向量的 Z 分量恒为 0
 * ---------------------------------------------------------------
 * 上面第 2 步的叉乘里，加速度计只提供重力方向，而重力方向绕 Z 轴旋转时
 * 不变，所以误差向量的 Z 分量**恒等于 0**。这意味着两件事：
 *
 *   - Ki 积分项在 Z 轴上永远是 0，它**修不了**偏航漂移
 *   - 偏航漂移只能靠别的手段压：本文件用「上电静态标定 + 静止时在线跟踪」
 *     把陀螺零偏估准（见下面的零偏章节）
 *
 * 别再往 Ki 上打主意加增益了，那条路是死的。
 *
 * ---------------------------------------------------------------
 * 每帧的处理顺序（顺序本身是有讲究的）
 * ---------------------------------------------------------------
 *     ┌ 原始加速度
 *     │    ├ 模长可信度（线性加速度污染）
 *     │    └ 归一化 → 方向低通 → 抖动度量 → 抖动折扣
 *     ├ 原始角速度
 *     │    ├ 零偏标定 / 静止跟踪（都作用在**原始**读数上）
 *     │    ├ 减零偏
 *     │    ├ 静止检测 → 若静止则冻结
 *     │    ├ 死区
 *     │    └ 低通
 *     └ 两者汇合 → 叉乘误差 → Mahony 修正 → 积分 → 归一化
 *
 * 关键点：**零偏标定和静止跟踪必须看原始读数**。如果它们看的是已经减过
 * 零偏、过了死区和低通的信号，那就在用自己的输出去修自己的输入，零偏会
 * 一路滑到 0，看起来「很稳定」，实际上整个漂移量都被吃进了姿态里。
 *
 * ---------------------------------------------------------------
 * 四元数约定
 * ---------------------------------------------------------------
 * q = (w, x, y, z)，Hamilton 乘法，q 表示**机体系 → 世界系**的旋转。
 * 世界系取 NED 式的「Z 轴向上」（和加速度计静止时 az=+1 一致）。
 */

#include "ahrs.h"

#include "esp_check.h"
#include "esp_log.h"

#include <inttypes.h>
#include <math.h>
#include <string.h>

static const char *TAG = "AHRS";

#define DEG_TO_RAD      (3.14159265358979f / 180.0f)
#define RAD_TO_DEG      (180.0f / 3.14159265358979f)
#define TWO_PI          (6.28318530717959f)

/* ---------------------------------------------------------------
 * 加速度可信度
 * ------------------------------------------------------------- */

/* 可信度拐点（|a| 的单位是 g）：
 *   [1.10, 1.35] 与 [0.70, 0.90] 之间线性过渡，内侧满信、外侧完全不信任。
 * 阈值放宽一点是有意的 —— 走路时的线性加速度常到 ±0.3 g，
 * 如果只在 1.0 g 附近才信任，那设备一动就等于没有加速度计。
 *
 * 代价要说清楚：0.3 g 的横向加速度对应约 17° 的方向偏差，而 |a| 只有
 * 1.044 g，还在满信区间内 —— **持续**的线性加速度这个判据拦不住，
 * 它拦的是冲击和振动这类模长变化明显的。持续线性加速度只能靠外部信息
 * （轮速、足端接触）来屏蔽，本库不猜。 */
#define TRUST_FULL_LO   0.90f
#define TRUST_FULL_HI   1.10f
#define TRUST_ZERO_LO   0.70f
#define TRUST_ZERO_HI   1.35f

/**
 * @brief 由加速度模长给出「这帧能不能当纯重力用」的可信度 0~1
 *
 * 静止时 |a| 恒为 1 g。出现线性加速度（走动、晃动、自由落体、离心）时
 * |a| ≠ 1 g，此时加速度计测到的方向**不再是重力方向**。硬拿它去修姿态，
 * 滤波器会被拽着倾斜，松手后要好几秒才爬回来 —— 这是六轴姿态最常见的
 * 「一动就歪」现象的根源。
 *
 * 所以这里按可信度把重力修正量按比例缩到 0，宁可这一帧不修正。
 */
static float accel_trust(float a_norm)
{
    if (a_norm <= TRUST_ZERO_LO || a_norm >= TRUST_ZERO_HI) {
        return 0.0f;
    }
    if (a_norm >= TRUST_FULL_LO && a_norm <= TRUST_FULL_HI) {
        return 1.0f;
    }
    if (a_norm < TRUST_FULL_LO) {
        return (a_norm - TRUST_ZERO_LO) / (TRUST_FULL_LO - TRUST_ZERO_LO);
    }
    return (TRUST_ZERO_HI - a_norm) / (TRUST_ZERO_HI - TRUST_FULL_HI);
}

/* ---------------------------------------------------------------
 * 内部工具
 * ------------------------------------------------------------- */

/** 三轴里任何一个不是有限数就值得丢弃这帧：NaN 一旦进四元数就再也出不来 */
static bool sample_is_finite(const ahrs_sample_t *s)
{
    return isfinite(s->ax) && isfinite(s->ay) && isfinite(s->az) &&
           isfinite(s->gx) && isfinite(s->gy) && isfinite(s->gz);
}

static float clampf01(float v)
{
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

/**
 * @brief 一阶低通的系数：y += alpha·(x − y)
 *
 * 由截止频率和实际 dt 算出，所以采样周期抖动时截止频率**不会**跟着变
 * （用固定 alpha 的话，任务被拖慢一次滤波就变强一次）。
 */
static float lpf_alpha(float cutoff_hz, float dt_s)
{
    float tau = 1.0f / (TWO_PI * cutoff_hz);
    return dt_s / (tau + dt_s);
}

/**
 * @brief 用一帧加速度做初始对准：直接由重力算出 Roll/Pitch，Yaw 置 0
 *
 * 少了这一步，滤波器要从单位四元数开始花好几秒爬向真实姿态，而且爬的
 * 过程中 Yaw 会先乱转再稳定。上电就对准可以立刻得到正确的水平基准。
 *
 * Yaw 没有绝对参考（六轴系统的固有限制，见 ahrs.h 顶部说明），只能置 0：
 * 这个「零点」的具体朝向取决于上电时的摆放，之后的变化量才是有意义的。
 *
 * 注意它**不碰陀螺零偏**：零偏是传感器的物理属性，跟姿态朝向无关，
 * 重新对准时把它丢掉是没道理的（原来的实现在这里清零，是早期把
 * 「Ki 积分项」和「物理零偏」混成一个字段留下的痕迹）。
 */
static void align_from_accel(ahrs_t *a, float ax, float ay, float az)
{
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1e-6f) {
        return;
    }
    ax /= n;
    ay /= n;
    az /= n;

    /* 与 ahrs_get_euler() 的提取公式互为逆运算，见那里的注释 */
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    /* ZYX 欧拉角（yaw = 0）→ 四元数：
     *     w = cp·cr   x = cp·sr   y = sp·cr   z = -sp·sr */
    float cr = cosf(roll  * 0.5f), sr = sinf(roll  * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

    a->q.w =  cp * cr;
    a->q.x =  cp * sr;
    a->q.y =  sp * cr;
    a->q.z = -sp * sr;

    /* 积分项是基于旧姿态攒出来的，姿态一换就不成立了，清掉 */
    a->integral[0] = 0.0f;
    a->integral[1] = 0.0f;
    a->integral[2] = 0.0f;
}

/* ---------------------------------------------------------------
 * 陀螺零偏：上电静态标定
 * ------------------------------------------------------------- */

/**
 * @brief 这一帧够不够安静，可以计入标定均值
 *
 * 「安静」= 三轴角速度都小 + 加速度模长接近 1 g。
 * 不安静的帧只是**跳过**，不会让整个窗口作废 —— 轻微碰桌子不该让人白等。
 */
static bool cal_sample_quiet(const float g[3], float a_norm)
{
    for (int i = 0; i < 3; i++) {
        if (fabsf(g[i]) > AHRS_CAL_GYRO_TOL_DPS) {
            return false;
        }
    }
    return fabsf(a_norm - 1.0f) <= AHRS_CAL_ACCEL_TOL_G;
}

/**
 * @brief 这一帧是不是「确实在动」，需要把整个标定窗口作废
 *
 * 和 cal_sample_quiet 的区别见 ahrs.h 里软/硬阈值那段说明。
 */
static bool cal_sample_moved(const float g[3], float a_norm)
{
    for (int i = 0; i < 3; i++) {
        if (fabsf(g[i]) > AHRS_CAL_GYRO_HARD_DPS) {
            return true;
        }
    }
    return fabsf(a_norm - 1.0f) > AHRS_CAL_ACCEL_HARD_G;
}

/**
 * @brief 标定状态机 —— 每帧调一次，攒够安静样本就把均值定为陀螺零偏
 *
 * 均值而不是单帧：白噪声按 √N 衰减，200 个样本能把噪声压到 1/14，
 * 剩下的残差就是零偏本身的温漂了。
 */
static void gyro_calibrate_step(ahrs_t *a, const float g_raw[3], float a_norm, float dt_s)
{
    if (a->cal_done) {
        return;
    }

    if (cal_sample_moved(g_raw, a_norm)) {
        /* 真的动了：这一段读数里混着真实转动，不能当零偏。
         * 窗口作废重来，但**保留**已有估计 —— 上一次算出来的值仍然比 0 强，
         * 后面新的安静窗口攒够样本后自然会把它覆盖掉。 */
        a->cal_sum[0] = a->cal_sum[1] = a->cal_sum[2] = 0.0f;
        a->cal_count   = 0;
        a->cal_valid_s = 0.0f;
        a->cal_restarts++;
        return;
    }

    if (!cal_sample_quiet(g_raw, a_norm)) {
        return;     /* 只是有点吵，跳过这一帧 */
    }

    a->cal_sum[0] += g_raw[0];
    a->cal_sum[1] += g_raw[1];
    a->cal_sum[2] += g_raw[2];
    a->cal_count++;
    a->cal_valid_s += dt_s;

    /* 攒到最小样本数就先用滑动均值顶着，不必等标定走完 ——
     * 否则开机头两秒 Yaw 会带着完整零偏积出肉眼可见的转角。 */
    if (a->cal_count >= AHRS_CAL_MIN_SAMPLES) {
        float inv = 1.0f / (float)a->cal_count;
        a->gyro_bias[0] = a->cal_sum[0] * inv;
        a->gyro_bias[1] = a->cal_sum[1] * inv;
        a->gyro_bias[2] = a->cal_sum[2] * inv;
    }

    if (a->cal_valid_s >= AHRS_CAL_TIME_S) {
        a->cal_done = true;
        ESP_LOGI(TAG, "陀螺零偏标定完成 (%.1f s / %" PRIu32 " 样本): "
                      "%.3f %.3f %.3f °/s",
                 (double)a->cal_valid_s, a->cal_count,
                 (double)a->gyro_bias[0], (double)a->gyro_bias[1],
                 (double)a->gyro_bias[2]);
    }
}

/* ---------------------------------------------------------------
 * 静止检测与在线零偏跟踪
 * ------------------------------------------------------------- */

/**
 * @brief 判定当前是否静止（带迟滞）
 *
 * @param g_comp  已减去零偏的角速度（°/s）
 * @param a_norm  加速度模长（g）
 * @param shake   抖动度量
 *
 * 三个条件同时满足才算静止：
 *   - 补偿后的三轴角速度都小于 AHRS_STILL_GYRO_DPS（真的没在转）
 *   - 加速度模长接近 1 g（没有线性加速度）
 *   - 方向不抖（没有振动）
 *
 * 进入需要连续满足 AHRS_STILL_ENTER_S，退出则是立刻的 —— 迟滞方向选在
 * 「难进易出」这一侧：误判成静止会吃掉真实转动，代价比多等 0.2 s 大得多。
 */
static void stillness_step(ahrs_t *a, const float g_comp[3],
                           float a_norm, float shake, float dt_s)
{
    bool gyro_ok = true;
    for (int i = 0; i < 3; i++) {
        if (fabsf(g_comp[i]) > AHRS_STILL_GYRO_DPS) {
            gyro_ok = false;
        }
    }
    bool accel_ok = fabsf(a_norm - 1.0f) <= AHRS_STILL_ACCEL_TOL_G;
    bool shake_ok = shake <= AHRS_STILL_SHAKE_MAX;

    if (gyro_ok && accel_ok && shake_ok) {
        a->still_time_s += dt_s;
    } else {
        a->still_time_s = 0.0f;
    }

    a->still = (a->still_time_s >= AHRS_STILL_ENTER_S);
}

/**
 * @brief 静止时的零偏在线跟踪：bias 朝原始角速度慢速收敛
 *
 * 时间常数 AHRS_BIAS_TRACK_TAU_S 的一阶跟踪。慢是刻意的 —— 比真实转动的
 * 时间尺度慢一个数量级，才不会把「转了一下」学成「零偏变了」。
 *
 * 必须吃**原始**读数，理由见文件头「每帧的处理顺序」。
 */
static void bias_track_step(ahrs_t *a, const float g_raw[3], float dt_s)
{
    float k = dt_s / AHRS_BIAS_TRACK_TAU_S;
    for (int i = 0; i < 3; i++) {
        a->gyro_bias[i] += (g_raw[i] - a->gyro_bias[i]) * k;
    }
}

/* ---------------------------------------------------------------
 * 生命周期
 * ------------------------------------------------------------- */

esp_err_t ahrs_init(ahrs_t *a)
{
    ESP_RETURN_ON_FALSE(a, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");

    memset(a, 0, sizeof(*a));
    a->q.w = 1.0f;              /* 单位四元数 = 姿态归零 */
    a->kp  = AHRS_DEFAULT_KP;
    a->ki  = AHRS_DEFAULT_KI;
    a->initialized = true;
    a->aligned     = false;     /* 等第一帧可信的加速度来做初始对准 */

    return ESP_OK;
}

esp_err_t ahrs_reset(ahrs_t *a)
{
    ESP_RETURN_ON_FALSE(a, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    float kp = a->kp, ki = a->ki;

    /* 零偏标定是传感器的物理属性，跟姿态无关 —— 复位姿态时把它一起丢掉，
     * 等于每次复位都重新漂一遍。所以先把整块标定状态存下来再 memset。 */
    float    bias[3];
    float    cal_sum[3];
    float    cal_valid_s  = a->cal_valid_s;
    uint32_t cal_count    = a->cal_count;
    uint32_t cal_restarts = a->cal_restarts;
    bool     cal_done     = a->cal_done;
    memcpy(bias,    a->gyro_bias, sizeof(bias));
    memcpy(cal_sum, a->cal_sum,   sizeof(cal_sum));

    memset(a, 0, sizeof(*a));

    a->q.w = 1.0f;
    a->kp  = kp;
    a->ki  = ki;
    a->initialized = true;
    a->aligned     = false;     /* 等下一次可信加速度重新对准 */

    memcpy(a->gyro_bias, bias,    sizeof(bias));
    memcpy(a->cal_sum,   cal_sum, sizeof(cal_sum));
    a->cal_valid_s  = cal_valid_s;
    a->cal_count    = cal_count;
    a->cal_restarts = cal_restarts;
    a->cal_done     = cal_done;

    return ESP_OK;
}

esp_err_t ahrs_realign(ahrs_t *a, const ahrs_sample_t *s)
{
    ESP_RETURN_ON_FALSE(a && s, ESP_ERR_INVALID_ARG, TAG, "参数为 NULL");
    ESP_RETURN_ON_FALSE(sample_is_finite(s), ESP_ERR_INVALID_ARG, TAG, "样本含 NaN/Inf");

    align_from_accel(a, s->ax, s->ay, s->az);
    a->accel_trust = accel_trust(sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az));
    a->aligned     = true;

    return ESP_OK;
}

esp_err_t ahrs_set_gains(ahrs_t *a, float kp, float ki)
{
    ESP_RETURN_ON_FALSE(a, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    ESP_RETURN_ON_FALSE(kp > 0.0f && ki > 0.0f, ESP_ERR_INVALID_ARG, TAG,
                        "增益必须 > 0 (kp=%f ki=%f)", (double)kp, (double)ki);

    a->kp = kp;
    a->ki = ki;
    return ESP_OK;
}

esp_err_t ahrs_calibrate_gyro(ahrs_t *a)
{
    ESP_RETURN_ON_FALSE(a, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");

    a->cal_done     = false;
    a->cal_sum[0]   = a->cal_sum[1] = a->cal_sum[2] = 0.0f;
    a->cal_count    = 0;
    a->cal_valid_s  = 0.0f;
    a->gyro_bias[0] = a->gyro_bias[1] = a->gyro_bias[2] = 0.0f;

    return ESP_OK;
}

esp_err_t ahrs_get_gyro_bias(const ahrs_t *a, float bias_dps[3])
{
    ESP_RETURN_ON_FALSE(a && bias_dps, ESP_ERR_INVALID_ARG, TAG, "参数为 NULL");

    bias_dps[0] = a->gyro_bias[0];
    bias_dps[1] = a->gyro_bias[1];
    bias_dps[2] = a->gyro_bias[2];
    return ESP_OK;
}

bool ahrs_is_still(const ahrs_t *a)
{
    return a && a->still;
}

esp_err_t ahrs_reset_yaw(ahrs_t *a)
{
    ESP_RETURN_ON_FALSE(a, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    ESP_RETURN_ON_FALSE(a->initialized, ESP_ERR_INVALID_STATE, TAG, "ahrs_init() 尚未调用");

    ahrs_euler_t e;
    esp_err_t err = ahrs_get_euler(a, &e);
    if (err != ESP_OK) {
        return err;
    }

    /* 在世界系里左乘一个绕 Z 轴转 -yaw 的四元数：
     *     q_delta = (cos(ψ/2), 0, 0, −sin(ψ/2))
     * 左乘 = 在**世界系**里施加旋转，正好抵掉当前的偏航角。
     * Roll/Pitch 不受影响（绕竖直轴的旋转不改变重力在机体系里的方向）。 */
    float half   = e.yaw * 0.5f * DEG_TO_RAD;
    float dw     = cosf(half);
    float dz     = -sinf(half);

    float q0 = a->q.w, q1 = a->q.x, q2 = a->q.y, q3 = a->q.z;

    a->q.w = dw * q0 - dz * q3;
    a->q.x = dw * q1 - dz * q2;
    a->q.y = dw * q2 + dz * q1;
    a->q.z = dw * q3 + dz * q0;

    /* 归一化：上面的乘法理论上保模长，但浮点误差会累积，
     * 而四元数一旦不归一化，姿态就开始整体「缩放」失真。 */
    float n = sqrtf(a->q.w * a->q.w + a->q.x * a->q.x +
                    a->q.y * a->q.y + a->q.z * a->q.z);
    if (n < 1e-6f) {
        return ESP_ERR_INVALID_STATE;
    }
    float inv = 1.0f / n;
    a->q.w *= inv;
    a->q.x *= inv;
    a->q.y *= inv;
    a->q.z *= inv;

    return ESP_OK;
}

/* ---------------------------------------------------------------
 * 主循环
 * ------------------------------------------------------------- */

esp_err_t ahrs_update(ahrs_t *a, const ahrs_sample_t *s, float dt_s)
{
    ESP_RETURN_ON_FALSE(a && s, ESP_ERR_INVALID_ARG, TAG, "参数为 NULL");
    ESP_RETURN_ON_FALSE(a->initialized, ESP_ERR_INVALID_STATE, TAG, "ahrs_init() 尚未调用");

    /* dt 必须为正且不能太大。负的 dt 会让积分反向，几秒的 dt 会让四元数
     * 一拍转出几十度 —— 两种都会让姿态彻底失真，且事后无法察觉。
     * 注意这里用 `!(dt_s > 0)` 而不是 `dt_s <= 0`：NaN 与任何数比较都是 false，
     * 前者能把 NaN 一起挡住。 */
    if (!(dt_s > 0.0f) || dt_s > AHRS_MAX_DT_S) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_RETURN_ON_FALSE(sample_is_finite(s), ESP_ERR_INVALID_ARG, TAG, "样本含 NaN/Inf");

    /* ---- 1. 原始量。后面所有估计（标定、静止、跟踪）都只吃原始读数 ---- */
    float       g_raw[3] = { s->gx, s->gy, s->gz };     /* °/s */
    float       ax = s->ax, ay = s->ay, az = s->az;
    float       a_norm   = sqrtf(ax * ax + ay * ay + az * az);

    /* ---- 2. 加速度：模长可信度 → 归一化 ---- */
    float trust_mag = accel_trust(a_norm);
    bool  dir_ok    = (a_norm > 1e-6f);

    if (dir_ok) {
        float inv = 1.0f / a_norm;
        ax *= inv;
        ay *= inv;
        az *= inv;
    } else {
        trust_mag = 0.0f;           /* 三轴全零：没有方向信息可用 */
        ax = ay = az = 0.0f;
    }

    /* ---- 3. 方向低通 + 抖动度量 ----
     * 振动会让重力方向高频乱摆，低通把它平均掉；「原始 − 低通」的残差
     * 正好是**这一帧摆了多大**，直接拿来当抖动度量，不需要额外的方差窗口。 */
    float shake = 0.0f;
    if (dir_ok) {
        if (!a->a_lpf_valid) {
            a->a_lpf[0] = ax;
            a->a_lpf[1] = ay;
            a->a_lpf[2] = az;
            a->a_lpf_valid = true;
        } else {
            float dx = ax - a->a_lpf[0];
            float dy = ay - a->a_lpf[1];
            float dz = az - a->a_lpf[2];
            shake = sqrtf(dx * dx + dy * dy + dz * dz);

            /* 用运行时判断而不是 #if：AHRS_ACCEL_LPF_HZ 是浮点常量，
             * 预处理器的 #if 只认整数，写 `#if AHRS_ACCEL_LPF_HZ > 0` 编不过。
             * 条件是编译期常量，优化之后等于没有分支。 */
            if (AHRS_ACCEL_LPF_HZ > 0.0f) {
                float alpha = lpf_alpha(AHRS_ACCEL_LPF_HZ, dt_s);
                float nx = a->a_lpf[0] + alpha * dx;
                float ny = a->a_lpf[1] + alpha * dy;
                float nz = a->a_lpf[2] + alpha * dz;
                /* 两个单位向量做线性插值，结果模长略小于 1，归一化回来 ——
                 * 下面要拿它跟单位重力方向做叉乘，模长不修正会让误差项系统性偏小 */
                float n = sqrtf(nx * nx + ny * ny + nz * nz);
                if (n > 1e-6f) {
                    float inv = 1.0f / n;
                    a->a_lpf[0] = nx * inv;
                    a->a_lpf[1] = ny * inv;
                    a->a_lpf[2] = nz * inv;
                }
            }
        }
        ax = a->a_lpf[0];
        ay = a->a_lpf[1];
        az = a->a_lpf[2];
    }
    a->shake = shake;

    /* 抖动折扣：抖得越厉害越不信这一帧的加速度方向。
     * 注意它和模长可信度是**两个独立的失效模式** —— 振动可以做到模长纹丝不动
     * 而方向来回摆，只查 |a| 是查不出来的。 */
    float trust_shake = clampf01(1.0f - shake / AHRS_SHAKE_SCALE);
    float trust       = trust_mag * trust_shake;
    a->accel_trust    = trust;

    /* ---- 4. 首次拿到可信数据就做初始对准 ---- */
    if (!a->aligned && trust >= 0.5f) {
        align_from_accel(a, ax, ay, az);
        a->aligned = true;
    }

    /* ---- 5. 陀螺零偏：上电标定（吃原始读数） ---- */
    gyro_calibrate_step(a, g_raw, a_norm, dt_s);

    /* ---- 6. 零偏补偿 ---- */
    float g_comp[3];
    for (int i = 0; i < 3; i++) {
        g_comp[i] = g_raw[i] - a->gyro_bias[i];
    }

    /* ---- 7. 静止检测 → 在线跟踪零偏（吃原始读数） ---- */
    stillness_step(a, g_comp, a_norm, shake, dt_s);
    if (a->still) {
        bias_track_step(a, g_raw, dt_s);
    }

    /* ---- 8. 死区 ---- */
    for (int i = 0; i < 3; i++) {
        if (fabsf(g_comp[i]) < AHRS_GYRO_DEADBAND_DPS) {
            g_comp[i] = 0.0f;
        }
    }

    /* ---- 9. 角速度低通 ---- */
    if (AHRS_GYRO_LPF_HZ > 0.0f) {
        if (!a->g_lpf_valid) {
            a->g_lpf[0] = g_comp[0];
            a->g_lpf[1] = g_comp[1];
            a->g_lpf[2] = g_comp[2];
            a->g_lpf_valid = true;
        } else {
            float alpha = lpf_alpha(AHRS_GYRO_LPF_HZ, dt_s);
            for (int i = 0; i < 3; i++) {
                a->g_lpf[i] += alpha * (g_comp[i] - a->g_lpf[i]);
            }
        }
        g_comp[0] = a->g_lpf[0];
        g_comp[1] = a->g_lpf[1];
        g_comp[2] = a->g_lpf[2];
    }

    /* ---- 10. 静止时冻结姿态积分 ----
     * 放在低通**之后**：低通的状态里还留着历史值，先冻结再滤波的话
     * 输出会先按滤波器的尾巴衰减一段，冻结就不硬。 */
    if (a->still) {
        g_comp[0] = g_comp[1] = g_comp[2] = 0.0f;
    }

    /* ---- 11. 由当前四元数推算重力方向（机体系） ----
     * 就是 R(q)ᵀ · (0,0,1)，展开后只剩下面这三项。 */
    float q0 = a->q.w, q1 = a->q.x, q2 = a->q.y, q3 = a->q.z;
    float vx = 2.0f * (q1 * q3 - q0 * q2);
    float vy = 2.0f * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    /* ---- 12. 误差 = 实测重力方向 × 估算重力方向 ----
     * 叉乘的模长 = sin(夹角)，方向 = 让估算值转向实测值所需要的旋转轴。
     * 乘 trust 表示「这帧有多信得过」。
     * 注意 ez 恒为 0 —— 见文件头「六轴系统测不到 Yaw」那一段。 */
    float ex = (ay * vz - az * vy) * trust;
    float ey = (az * vx - ax * vz) * trust;
    float ez = (ax * vy - ay * vx) * trust;

    /* ---- 13. 积分项：压 Roll/Pitch 的长期残差 ----
     * 累积的是**未乘 kp** 的误差，和比例项分工不同。 */
    a->integral[0] += a->ki * ex * dt_s;
    a->integral[1] += a->ki * ey * dt_s;
    a->integral[2] += a->ki * ez * dt_s;

    /* ---- 14. 角速度换算成 rad/s，再叠加 Mahony 修正 ---- */
    float gx = g_comp[0] * DEG_TO_RAD + a->kp * ex + a->integral[0];
    float gy = g_comp[1] * DEG_TO_RAD + a->kp * ey + a->integral[1];
    float gz = g_comp[2] * DEG_TO_RAD + a->kp * ez + a->integral[2];

    /* ---- 15. 一阶积分 q̇ = ½·q ⊗ (0, ω) ----
     * 展开 Hamilton 乘法后就是下面四行。dt 很小时一阶欧拉够用；
     * 本库建议的 100 Hz 下每步转角不到 1°，截断误差可忽略。 */
    float hdt = 0.5f * dt_s;
    float nw = q0 + (-q1 * gx - q2 * gy - q3 * gz) * hdt;
    float nx = q1 + ( q0 * gx + q2 * gz - q3 * gy) * hdt;
    float ny = q2 + ( q0 * gy - q1 * gz + q3 * gx) * hdt;
    float nz = q3 + ( q0 * gz + q1 * gy - q2 * gx) * hdt;

    /* ---- 16. 归一化。不归一化的话模长会随步数漂移，姿态会「缩放」失真 ---- */
    float n = sqrtf(nw * nw + nx * nx + ny * ny + nz * nz);
    if (n < 1e-6f) {
        return ahrs_reset(a);
    }
    float inv = 1.0f / n;
    a->q.w = nw * inv;
    a->q.x = nx * inv;
    a->q.y = ny * inv;
    a->q.z = nz * inv;

    return ESP_OK;
}

/* ---------------------------------------------------------------
 * 输出
 * ------------------------------------------------------------- */

esp_err_t ahrs_get_euler(const ahrs_t *a, ahrs_euler_t *e)
{
    ESP_RETURN_ON_FALSE(a && e, ESP_ERR_INVALID_ARG, TAG, "参数为 NULL");
    ESP_RETURN_ON_FALSE(a->initialized, ESP_ERR_INVALID_STATE, TAG, "ahrs_init() 尚未调用");

    float q0 = a->q.w, q1 = a->q.x, q2 = a->q.y, q3 = a->q.z;

    /* ZYX 欧拉角提取。atan2 自带象限判断，roll/yaw 落在 (-180, 180]。
     * 分母里的 1-2(q1²+q2²) 等项在对应角度附近不会同时为零，无需特判。 */
    e->roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                     1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;

    /* pitch 走 asin，定义域只有 [-1,1]。浮点误差可能让实参探出界一点点，
     * 一旦越界 asinf 返回 NaN，整个输出就废了，所以必须先夹紧。 */
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    e->pitch = asinf(sinp) * RAD_TO_DEG;

    e->yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                    1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;

    return ESP_OK;
}

esp_err_t ahrs_get_quat(const ahrs_t *a, ahrs_quat_t *q)
{
    ESP_RETURN_ON_FALSE(a && q, ESP_ERR_INVALID_ARG, TAG, "参数为 NULL");
    ESP_RETURN_ON_FALSE(a->initialized, ESP_ERR_INVALID_STATE, TAG, "ahrs_init() 尚未调用");

    *q = a->q;
    return ESP_OK;
}
