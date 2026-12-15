/**
 * @file ui.h
 * @brief 遥控器默认界面：把全部输入状态图形化显示在 TFT 上
 *
 * 竖屏 170x320，从上到下分七块：
 *   0. 顶部状态栏      右上角电池图标 + 电压（GPIO8 两个 100k 分压），左侧留空
 *   1. 四个圆          PCA9555 P02/P00/P16/P15（空心=松开，实心=按下）
 *   2. 两个横向滑块    电位器 GPIO8、GPIO5，数值显示在轨道下方
 *   3. 四个竖向拨杆    PCA9555 P03/P01/P07/P14（上半实心=向上，下半实心=向下）
 *   4. 两个二维摇杆    左 = GPIO6/GPIO7，右 = GPIO1/GPIO2；X 值在框上方、
 *                      Y 值在框外侧竖排（数字正立）
 *   5. 八个实体按键    左右两个十字，各 4 个（上/下/左/右）
 *   6. 底部进度条      当前按下的键里最长的按住时长（0~3 秒）
 *
 * 界面里不显示引脚号文字，对应关系看 UI界面说明.md。
 * 配色全部在 ui_theme.h，改颜色只改那一个文件。
 *
 * ============================================================
 *  三个界面（状态机）
 * ============================================================
 *  DEFAULT  —— 上面七块全部输入状态
 *     长按 L_LEFT + R_RIGHT 3s ──► SETTINGS
 *  SETTINGS —— 标题栏 "SET" + 菜单列表 + 底部进度条
 *     R_UP / R_DOWN   选择
 *     L_UP            确定（进入选中项）
 *     L_DOWN          长按 3s 退出设置（进度条显示按住时长）
 *     选中 "USB DISK" + L_UP ──► USB
 *  USB      —— 标题栏 "USB DISK" + 状态 + 底部进度条
 *     进入即开启虚拟 U 盘（/sdcard 挂载，PC 出现盘符）
 *     L_DOWN 按一下    关闭 U 盘并返回 SETTINGS
 *
 * 依赖 tft（画图）、adc（滑块/摇杆/电量）、pca9555（圆点/拨杆/按键）、
 *      usb_msc（设置页的虚拟 U 盘开关）。
 * 界面任务约 33Hz 轮询，只在状态变化时重绘对应元素，避免整屏刷新闪烁。
 */
#ifndef UI_H
#define UI_H

#include "esp_err.h"

/**
 * @brief 画静态框架并启动刷新任务
 *
 * 会先整屏清黑再画底色、边框、电池图标、控件框架，然后创建 `ui_task`。
 * 依赖：tft_init() / adc_init() / pca9555_init() 已经成功。
 */
esp_err_t ui_init(void);

/**
 * @brief 把开机时读回的开关/配置状态应用到硬件
 *
 * ui_init() 跑在 nrf24_init() 之前（主流程里 TFT/UI 属于第 5 组、nRF24 在后面），
 * 所以「2.4G 开关关着就断电」这类动作不能放在 ui_init 里——会被 nrf24_init
 * 的默认 STANDBY 覆盖。main 在 nrf24_init() 之后调用这个函数。
 *
 * 依赖 at24c02 已经初始化（ui_init 里已经读过一遍，这里读的是 2.4G 参数）。
 */
void ui_apply_power_state(void);

/**
 * @brief 网页配置模式下强制重画当前页面
 *
 * main.c 在 web_cfg_start() 之后调用：这时 STA 的 SSID / IP 才刚确定，
 * 而 ui_init() 早先画的页面里 SSID 还是空的。
 */
void ui_webcfg_refresh(void);

#endif /* UI_H */