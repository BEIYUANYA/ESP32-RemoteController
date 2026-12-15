/**
 * @file nrf_rc.h
 * @brief 2.4G（nRF24L01+）遥控协议：本机做主机，外部设备做从机
 *
 * 一句话：本机每 50ms 发一帧「摇杆 + 旋钮 + 拨杆 + 上方按钮」，
 * 外部设备收到后**用 ACK 载荷回一句**（Enhanced ShockBurst 的 ACK payload），
 * 不需要另开一个反向通道，也不会和上行撞车。
 *
 * 上行帧（主机 → 从机）固定 12 字节，从机按固定长度收：
 *
 *   [0] 0x59 'Y'      帧头
 *   [1] 0x01          协议版本
 *   [2] seq           序号，每发一帧 +1（0~255 循环）
 *   [3] 左摇杆 X      0~100
 *   [4] 左摇杆 Y      0~100
 *   [5] 右摇杆 X      0~100
 *   [6] 右摇杆 Y      0~100
 *   [7] 左旋钮        0~100
 *   [8] 右旋钮        0~100
 *   [9] 拨杆位        bit0..3 = 拨杆 1~4，1 = 在上/有效
 *  [10] 上方按钮位    bit0..3 = 按钮 1~4，1 = 按下
 *  [11] CRC8         覆盖 [0]~[10]，多项式 0x07、初值 0x00
 *
 * 下行帧（从机 → 主机，走 ACK 载荷）固定 8 字节：
 *
 *   [0] 0xA5          帧头
 *   [1] 0x01          协议版本
 *   [2] seq           回显收到的那一帧的序号
 *   [3] status        0 = 正常，其余由从机自定义
 *   [4..6] data[3]    从机自定义
 *   [7] CRC8          覆盖 [0]~[6]
 *
 * 射频参数：通道取「设置 → 2.4G 设置」里的 channel；地址 5 字节
 *   {0x59, 0x4B, 0x51, channel, 0x01}，收发两端必须一致。
 * 从机侧怎么把回包塞进 ACK：见同目录 协议说明.md。
 */
#ifndef NRF_RC_H
#define NRF_RC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NRF_RC_UP_LEN      12      /**< 上行帧长度（固定） */
#define NRF_RC_DOWN_LEN    8       /**< 下行帧长度（固定，ACK 载荷） */
#define NRF_RC_MAGIC_UP    0x59
#define NRF_RC_MAGIC_DOWN  0xA5
#define NRF_RC_VERSION     0x01

/** 一帧上行数据（都是无量纲百分比，0~100） */
typedef struct {
    uint8_t ljx;        /**< 左摇杆 X */
    uint8_t ljy;        /**< 左摇杆 Y */
    uint8_t rjx;        /**< 右摇杆 X */
    uint8_t rjy;        /**< 右摇杆 Y */
    uint8_t knl;        /**< 左旋钮 */
    uint8_t knr;        /**< 右旋钮 */
    uint8_t lever;      /**< 拨杆位，bit0..3 */
    uint8_t button;     /**< 上方按钮位，bit0..3 */
} nrf_rc_input_t;

/** 从机回的那一句（已校验过 CRC 和帧头） */
typedef struct {
    uint8_t seq;        /**< 回显的主机序号，拿来和对端通没通对上 */
    uint8_t status;     /**< 0 = 正常 */
    uint8_t data[3];    /**< 从机自定义 */
    uint32_t age_ms;    /**< 距收到多少毫秒 */
} nrf_rc_reply_t;

/**
 * @brief 配好链路（地址、pipe0、ACK 载荷宽度）并进入待机
 *
 * 必须在 nrf24_init() + 通道/功率/重发参数之后调用；会打开 pipe0、
 * 把 pipe0 的 RX 载荷宽度设成 NRF_RC_DOWN_LEN（决定 ACK 能带多长的回包）。
 *
 * @param channel 射频通道（和「2.4G 设置」一致）
 * @param rx_pipe_mask 其余要打开的接收 pipe（会强制 OR 上 pipe0）
 */
esp_err_t nrf_rc_begin(uint8_t channel, uint8_t rx_pipe_mask);

/** 退出遥控页：断电、清统计 */
void nrf_rc_end(void);

/**
 * @brief 发一帧，并顺便收从机塞在 ACK 里的回包
 *
 * 阻塞到收到 ACK 或重传超限（最坏几十毫秒，配合 50ms 周期没问题）。
 * @return true = TX_DS（从机收到了）
 */
bool nrf_rc_send(const nrf_rc_input_t *in);

/** 取最近一次从机回包；没有或太旧返回 false */
bool nrf_rc_last_reply(nrf_rc_reply_t *out);

/**
 * @brief 统计
 * @param sent/ok/fail/replies 可传 NULL
 */
void nrf_rc_stats(uint32_t *sent, uint32_t *ok, uint32_t *fail, uint32_t *replies);

/** 本机当前用的 5 字节发送地址（调试用） */
const uint8_t *nrf_rc_address(void);

/**
 * @brief 按上面的帧格式组一帧（主机侧和 BLE 侧共用，保证两种链路字节一致）
 *
 * @param in  输入量（0~100 的百分比 + 位图）
 * @param seq 序号，调用方自己维护
 * @param out 输出缓冲，长度 NRF_RC_UP_LEN
 */
void nrf_rc_build_frame(const nrf_rc_input_t *in, uint8_t seq, uint8_t *out);

/** CRC8（多项式 0x07、初值 0x00），BLE 侧校验共用 */
uint8_t nrf_rc_crc8(const uint8_t *d, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* NRF_RC_H */
