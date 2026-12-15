/**
 * @file nrf24.h
 * @brief nRF24L01+ 2.4G 无线驱动（SPI，内部管 CSN/CE 输出 + IRQ 输入）
 *
 * 硬件连接：
 *   SPI2 总线（MOSI/SCK/MISO）由 spi_init() 初始化
 *   CSN = GPIO14   SPI 片选（低有效），本组件自己管
 *   CE  = GPIO15   芯片使能（高有效），本组件自己管
 *   IRQ = GPIO16   中断输入（低有效，开漏需上拉），本组件自己管
 *
 * ⚠️ IRQ 是 nRF24 专属的中断引脚，属于设备功能，
 *   放在 nrf24 组件内部管理（不再放到 gpio 总线层）。
 *   当前初始化为普通 GPIO 输入 + 上拉，后续需要时再加中断回调。
 *
 * nRF24L01+ 特点：
 *   - 2.4GHz ISM 频段，125 个通道 (0~124)
 *   - 三种速率：250Kbps / 1Mbps / 2Mbps
 *   - 地址宽度：3 / 4 / 5 字节
 *   - 数据通道：6 个接收 pipe (P0~P5) + 1 个 TX 通道
 *   - Enhanced ShockBurst：自动 ACK + 自动重传
 *   - 最大 payload：32 字节
 *   - PA 功率：0 / -6 / -12 / -18 dBm（+20dBm 仅限 PA 版）
 *
 * 典型使用流程：
 *   初始化 → 配好参数（地址/通道/速率/功率/重传）→ set_mode_rx()/set_mode_tx()
 *   RX 模式：循环调用 nrf24_available() 检查 → nrf24_read() 取数据
 *   TX 模式：nrf24_write(addr, data, len) 发送，返回成功/失败
 */
#ifndef NRF24_H
#define NRF24_H

#include "esp_err.h"
#include "driver/spi_master.h"
#include <stdbool.h>
#include <stdint.h>

/* ========== 常量 ========== */

/** 最大 payload 长度 */
#define NRF24_MAX_PAYLOAD   32

/** 射频通道范围 */
#define NRF24_CH_MIN        0
#define NRF24_CH_MAX        124

/** 数据通道编号 */
#define NRF24_PIPE_0    0
#define NRF24_PIPE_1    1
#define NRF24_PIPE_2    2
#define NRF24_PIPE_3    3
#define NRF24_PIPE_4    4
#define NRF24_PIPE_5    5
#define NRF24_PIPE_ALL  0x3F   /* 6 个 pipe 全开：bit0=P0 ... bit5=P5 */

/* ========== 枚举 ========== */

/** 射频数据速率 */
typedef enum {
    NRF24_RATE_250K = 0,
    NRF24_RATE_1M   = 1,
    NRF24_RATE_2M   = 2,
} nrf24_rate_t;

/** PA 发射功率（dBm） */
typedef enum {
    NRF24_PA_MINUS18 = 0,   /**< -18 dBm (约 16μW) */
    NRF24_PA_MINUS12 = 1,   /**< -12 dBm (约 63μW) */
    NRF24_PA_MINUS6  = 2,   /**< -6 dBm  (约 0.25mW) */
    NRF24_PA_0       = 3,   /**< 0 dBm   (约 1mW) */
    NRF24_PA_PLUS20  = 4,   /**< +20 dBm (PA 版可达 100mW)，需硬件支持 */
} nrf24_pa_t;

/** 地址宽度 */
typedef enum {
    NRF24_AW_3B = 3,
    NRF24_AW_4B = 4,
    NRF24_AW_5B = 5,
} nrf24_aw_t;

/** 工作模式 */
typedef enum {
    NRF24_MODE_POWERDOWN = 0,   /**< 掉电，电流 0.1μA，寄存器保持 */
    NRF24_MODE_STANDBY   = 1,   /**< 待机，电流 22μA，快速切 RX/TX */
    NRF24_MODE_RX        = 2,   /**< 接收，电流 12.3mA @2Mbps */
    NRF24_MODE_TX        = 3,   /**< 发射，电流 11.3mA @0dBm */
} nrf24_mode_t;

/** 中断标志（STATUS 寄存器） */
#define NRF24_FLAG_RX_DR    0x40    /* 收到数据（RX FIFO 非空） */
#define NRF24_FLAG_TX_DS    0x20    /* 发送完成（收到 ACK 或 EN_AA=0） */
#define NRF24_FLAG_MAX_RT   0x10    /* 重传超限，需手动清除才能继续 */
#define NRF24_FLAG_ALL      (NRF24_FLAG_RX_DR | NRF24_FLAG_TX_DS | NRF24_FLAG_MAX_RT)

/* ========== API ========== */

/**
 * @brief 初始化 nRF24L01+
 *
 * 内部步骤：
 *   1. 配置 CSN/CE 为输出（CSN=高，CE=低，空闲状态）
 *   2. 配置 IRQ 为输入 + 上拉
 *   3. 挂载 SPI2 上的 nRF24 设备（10MHz, MODE 0）
 *   4. 读 STATUS 确认芯片在（读到 0xFF 说明通信失败）
 *
 * 依赖：SPI 总线必须先初始化（spi_init()）。
 *
 * @return ESP_OK 芯片存在，ESP_ERR_NOT_FOUND SPI 通信失败
 */
esp_err_t nrf24_init(void);

/* --- 基础配置 --- */

/** 写地址宽度（3/4/5 字节），影响所有 pipe */
esp_err_t nrf24_set_address_width(nrf24_aw_t width);

/** 设射频通道 0~124（2.4GHz + CH*1MHz） */
esp_err_t nrf24_set_channel(uint8_t channel);

/** 设数据速率 */
esp_err_t nrf24_set_data_rate(nrf24_rate_t rate);

/** 设 PA 发射功率 */
esp_err_t nrf24_set_pa_level(nrf24_pa_t pa);

/**
 * @brief 设自动重传参数
 * @param delay_us  每次重传间隔（250~4000μs，步进 250μs）
 * @param count     最大重传次数（0~15），0 = 不重传
 */
esp_err_t nrf24_set_retries(uint16_t delay_us, uint8_t count);

/**
 * @brief 开启指定接收 pipe 的自动 ACK
 * @param pipe_mask  位掩码，bit0=P0 ... bit5=P5，或用 NRF24_PIPE_ALL
 */
esp_err_t nrf24_enable_auto_ack(uint8_t pipe_mask);

/**
 * @brief 设置指定 pipe 为接收地址 + 固定 payload 宽度
 * @param pipe        pipe 编号 0~5
 * @param addr        地址数组，长度 = 地址宽度
 * @param addr_len    地址宽度（3/4/5）
 * @param payload_len 固定 payload 长度（0 = 动态，需配套开启动态 payload）
 *
 * pipe 0 和 pipe 1 必须用完整地址（最多 5 字节）；
 * pipe 2~5 可以共享 pipe 1 的高 3/4 字节，只需写最低那 1 字节不同即可。
 */
esp_err_t nrf24_set_rx_pipe(uint8_t pipe, const uint8_t *addr, uint8_t addr_len, uint8_t payload_len);

/** 启用/禁用指定 pipe 为接收（P0~P5），默认全开 */
esp_err_t nrf24_enable_rx_pipe(uint8_t pipe_mask);

/** 设置发送地址（发送时用这个地址） */
esp_err_t nrf24_set_tx_address(const uint8_t *addr, uint8_t addr_len);

/* --- 模式控制 --- */

/**
 * @brief 设置工作模式
 *
 * 切换规则：
 *   POWERDOWN → STANDBY：写 CONFIG 寄存器 + 拉 CE=0
 *   STANDBY → RX：拉 CE=1 + CONFIG.PRIM_RX=1
 *   STANDBY → TX：写 payload + 拉 CE 10μs 脉冲（自动回到 STANDBY）
 *   RX/TX → POWERDOWN：拉 CE=0 + CONFIG.PWR_UP=0
 *
 * @note TX 模式是"一次性"的——发完自动回到 STANDBY，无需手动切。
 *       只有 RX 是持续监听状态。
 */
esp_err_t nrf24_set_mode(nrf24_mode_t mode);

/* --- 中断 & 状态 --- */

/** 读 STATUS 寄存器（含 RX_DR / TX_DS / MAX_RT / RX_P_NO） */
uint8_t nrf24_read_status(void);

/** 清中断标志（写 1 清除），通常发完/收完/超时都要清 */
esp_err_t nrf24_clear_flags(uint8_t flags);

/**
 * @brief 判断 RX FIFO 里是否有数据
 * @return true = 有数据，false = 空
 */
bool nrf24_available(void);

/** 读 RX FIFO 状态寄存器 bit0 = RX_EMPTY，bit1 = RX_FULL */
uint8_t nrf24_read_fifo_status(void);

/** 读 OBSERVE_TX 寄存器：bit0~3=ARC（本包重传次数），bit4~7=PLOS（丢包计数器） */
uint8_t nrf24_read_observe_tx(void);

/** 读当前接收到的数据来自哪个 pipe（0~5，若 RX FIFO 空返回 7） */
uint8_t nrf24_read_rx_pipe_number(void);

/* --- 发送 --- */

/**
 * @brief 发送数据（阻塞式）
 *
 * 内部流程：
 *   1. 切到 STANDBY 模式（CE=0）
 *   2. 设置 TX 地址（若和上一次相同可跳过）
 *   3. W_TX_PAYLOAD 写数据到 TX FIFO
 *   4. CE 拉高 ≥10μs 触发发射
 *   5. 轮询 STATUS 等待 TX_DS / MAX_RT 置位（timeout 默认 100ms）
 *   6. CE 拉低回到 STANDBY，清标志
 *
 * @param addr   目标地址（长度 = 已设的地址宽度）
 * @param data   待发送数据
 * @param len    长度（≤ NRF24_MAX_PAYLOAD）
 *
 * @retval ESP_OK       发送成功（TX_DS 置位）
 * @retval ESP_ERR_TIMEOUT  超时（未收到 ACK / 重传超限）
 * @retval ESP_FAIL        MAX_RT 置位（重传全部失败）
 */
esp_err_t nrf24_write(const uint8_t *addr, const uint8_t *data, uint8_t len);

/* --- 接收 --- */

/**
 * @brief 从 RX FIFO 读出数据
 *
 * 前提：已调用 nrf24_set_mode(NRF24_MODE_RX) 进入接收模式，
 *   且 nrf24_available() 返回 true。
 *
 * @param buf   输出缓冲区
 * @param buf_size  缓冲区大小（建议 NRF24_MAX_PAYLOAD）
 * @param out_len   实际读到的长度
 * @param out_pipe  输出：数据来自哪个 pipe（0~5），NULL 可不关心
 */
esp_err_t nrf24_read(uint8_t *buf, uint8_t buf_size, uint8_t *out_len, uint8_t *out_pipe);

/** 清空 RX FIFO（丢弃所有已收到未读的数据） */
esp_err_t nrf24_flush_rx(void);

/** 清空 TX FIFO（丢弃所有待发送数据） */
esp_err_t nrf24_flush_tx(void);

#endif /* NRF24_H */