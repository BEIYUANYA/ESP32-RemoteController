/**
 * @file attitude_pub.c
 * @brief 姿态快照的单生产者 / 多消费者搬运（实现见 attitude_pub.h）
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "attitude_pub.h"

/* 自旋锁：临界区里只做一次结构体拷贝，持锁时间是几个 32 位读写的量级，
 * 比关中断轻，也不会阻塞写的一方太久。 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static attitude_snapshot_t s_snap;              /* 最近一帧，全部字段受 s_lock 保护 */
static uint32_t            s_seq  = 0;
static bool                s_have = false;      /* 出过有效帧就算 true，之后不再回退 */

void attitude_publish(const attitude_snapshot_t *s)
{
    if (s == NULL || !s->valid) {
        return;
    }

    taskENTER_CRITICAL(&s_lock);
    s_snap = *s;
    s_snap.seq = ++s_seq;
    s_snap.valid = true;
    s_have = true;
    taskEXIT_CRITICAL(&s_lock);
}

bool attitude_get(attitude_snapshot_t *out)
{
    bool have;

    taskENTER_CRITICAL(&s_lock);
    have = s_have;
    if (have && out != NULL) {
        *out = s_snap;
    }
    taskEXIT_CRITICAL(&s_lock);

    return have;
}

bool attitude_available(void)
{
    return attitude_get(NULL);
}

/* 「当前朝向记为 0」的请求标志。bool 的读写本身就是原子的，
 * 这里不需要再套临界区 —— 最坏情况是晚一拍生效。 */
static volatile bool s_yaw_reset_req = false;

void attitude_request_yaw_reset(void)
{
    s_yaw_reset_req = true;
}

bool attitude_take_yaw_reset(void)
{
    if (!s_yaw_reset_req) {
        return false;
    }
    s_yaw_reset_req = false;
    return true;
}
