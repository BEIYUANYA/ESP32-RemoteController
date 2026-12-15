/**
 * @file uart_ctrl.h
 * @brief 上位机通过 UART0 控制遥控器的协议层
 *
 * CONFIG_ESP_CONSOLE_NONE=y，应用层自己安装 UART0 驱动：
 *   TX(GPIO43) 发日志，RX(GPIO44) 收控制帧。
 *
 * 控制模式是“显式进入/退出”：
 *   - 只有收到 MODE=ENTER 后 s_active 才为 true；
 *   - 进入后本地 8 键、4 摇杆、顶部圆、拨杆、旋钮全部失效：
 *     8 键和 4 摇杆由 MODE=RUN 帧提供，
 *     顶部圆/拨杆/旋钮由 MODE=AUX 帧提供（没收到 AUX 时回中立）；
 *   - 收到 MODE=EXIT 或重启后恢复本地控制；
 *   - 未进入控制时收到的 RUN 帧直接丢弃；没有自动超时。
 *
 * 协议帧：
 *   字节  内容
 *   ----  ----------
 *     0   帧头1 = 0x55
 *     1   帧头2 = 0xAA
 *     2   MODE  (0=退出控制  1=进入控制  2=控制中持续帧  其他=保留)
 *     3   KEY_BYTE  (bit0=L_up  bit1=L_down  bit2=L_left  bit3=L_right
 *                   bit4=R_up  bit5=R_down  bit6=R_left  bit7=R_right)
 *   4-5   左摇杆 X (uint16 小端, 0~100 百分比)
 *   6-7   左摇杆 Y (uint16 小端, 0~100 百分比)
 *   8-9   右摇杆 X (uint16 小端, 0~100 百分比)
 *  10-11  右摇杆 Y (uint16 小端, 0~100 百分比)
 *  12     CHECKSUM (前 12 字节累加和, 取低 8 位)
 *  13     帧尾 = 0x0D (CR)
 *
 *  MODE=AUX(0x08) 帧复用同样 14 字节布局：
 *    3      bit0~3=顶部圆按下，bit4~7=拨杆向上
 *    4-5    左旋钮 0~100  6-7 右旋钮 0~100
 *
 *  长度：14 字节/帧
 */
#ifndef UART_CTRL_H
#define UART_CTRL_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#define UC_FRAME_LEN       14
#define UC_FRAME_HEAD1     0x55
#define UC_FRAME_HEAD2     0xAA
#define UC_FRAME_TAIL      0x0D

#define UC_MODE_EXIT       0x00
#define UC_MODE_ENTER      0x01
#define UC_MODE_RUN        0x02
#define UC_MODE_RESET      0x03    /* byte3: 0=重启  1=回 HOME */
#define UC_MODE_GOTO       0x04    /* byte3=页面 ID，byte4-5=item/子项 */
#define UC_MODE_SET        0x05    /* byte3=参数 ID，byte4-5=值 */
#define UC_MODE_DUMP       0x06    /* 请求帧缓存：固件同时发 UART + 存 SD 卡 */
#define UC_MODE_QUERY      0x07    /* byte3=查询 ID；回复 "QUERY 名称=值" 文本 */
#define UC_MODE_AUX        0x08    /* 顶部按键/拨杆/旋钮：byte3=位图，4-7=两旋钮 */

/* UC_MODE_QUERY 的 byte3 */
#define UC_QUERY_BOOT_COUNT     0
#define UC_QUERY_UPTIME_S       1
#define UC_QUERY_RESET_REASON   2
#define UC_QUERY_FREE_HEAP      3
#define UC_QUERY_MIN_FREE_HEAP  4
#define UC_QUERY_RTC_TIME       5
#define UC_QUERY_CONTROL_ACTIVE 6
#define UC_QUERY_SD_MOUNTED     7

/* 固件内部命令（由 UI 任务消费；不进协议字节） */
#define UC_CMD_NONE        0
#define UC_CMD_GOTO        1
#define UC_CMD_SET         2

esp_err_t uart_ctrl_init(void);

bool     uart_ctrl_is_active(void);
uint8_t  uart_ctrl_get_mode(void);

bool     uart_ctrl_get_keys(bool out_keys[8]);
bool     uart_ctrl_get_joy_pct(int16_t out_pct[2][2]);

/* MODE=AUX 的补充输入：顶部 4 圆、4 拨杆、2 旋钮（0~100）。
 * 本次控制会话里还没收到过 AUX 帧时返回 false，调用方用中立值。 */
bool     uart_ctrl_get_aux(bool out_top[4], bool out_lever[4],
                           int16_t out_knob_pct[2]);

/* UI 任务每帧调用：取一条 GOTO/SET 命令，没有返回 false */
bool     uart_ctrl_take_command(uint8_t *cmd, uint8_t *arg, uint16_t *value);

bool     uart_ctrl_pop_msg_pulse(void);

void     uart_ctrl_screen_dump(void);
/* 截屏中（含拷快照）：UI 暂停周期性重绘，避免截到清屏中途 */
bool     uart_ctrl_is_dumping(void);
/* UI 整屏/整块重绘前后置位，截屏会等这次绘制画完再拷快照 */
void     uart_ctrl_set_ui_busy(bool busy);

/* ---- BLE/LAN 等外部通道喂数据 ----
 * 外部模块（ble_rc、未来的 TCP bridge）把收到的原始字节喂进来，
 * uart_ctrl 内部自己找 0x55 0xAA 帧头并解析。线程安全。 */
void     uart_ctrl_feed_raw(const uint8_t *data, int len);

/* ---- 日志二次输出 hook ----
 * 注册一个 callback，uart_ctrl 的每条日志（ESP_LOG / printf）在发 UART 的同时
 * 也调一下这个 callback，让 ble_rc 通过 BLE notify 给 PC。
 * sink=NULL 取消注册。回调里不要做阻塞操作（notify 本身是非阻塞的）。 */
typedef void (*uart_ctrl_log_sink_t)(const char *buf, int len);
void     uart_ctrl_set_log_sink(uart_ctrl_log_sink_t sink);

#endif /* UART_CTRL_H */