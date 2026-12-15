/**
 * @file ui.c
 * @brief 遥控器默认界面实�? *
 * 设计思路�? *   静态层（底色、边框、十字线、标签）只画一次；
 *   动态层（圆点、滑块、拨杆、摇杆、按键）每次读数后和上次比对�? *   只有变化的元素才重绘。这�?33Hz 刷新也不会闪�? *
 * 控件和硬件引脚的对应关系全部集中在文件开头几张表里，
 * 以后接线变了只改表，不用碰绘制代码�? */
#include "ui.h"
#include "ui_about_qr.h"
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pins.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tft.h"
#include "ui_theme.h"
#include "adc.h"
#include "pca9555.h"
#include "usb_msc.h"
#include "web_cfg.h"
#include "usb_detect.h"
#include "at24c02.h"
#include "sd3078.h"
#include "rtc_batt.h"
#include "power_mgmt.h"
#include "calib.h"
#include "fwupdate.h"
#include "firmware_version.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "buzzer.h"
#include "font.h"
#include "nrf24.h"
#include "nrf_rc.h"
#include "ble_link.h"
#include "ble_remote.h"
#include "ble_rc.h"
#include "bt_remote_cfg.h"
#include "wifi_link.h"
#include "nvs.h"
#include "mqtt_cfg.h"
#include "mail_cfg.h"
#include "logfile.h"
#include "attitude_pub.h"
#include "bmi160.h"
#include "backlight.h"
#include "ws2812.h"
#include "uart_ctrl.h"
#include "ff.h"
#include "esp_netif.h"
#include "esp_chip_info.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

static const char *TAG = "UI";

/* ================================================================
 *  布局（竖�?170x320，逻辑坐标�? * ================================================================ */

/* ---- 字号层级 ----
 * 只有 16 / 24 号会�?.fnt 字库，能画中文；12 号是内建点阵 ASCII�? * 遇到中文字节只会画空白。所以规则很简单：**含中文的字符串只能用 H1/H2**�? *   H1 24  页面标题、菜单项、U 盘状态行   （cjk24.fnt，界面子�?33 字）
 *   H2 16  说明文字、按键提�?            （cjk16.fnt，全�?GB2312�? *   SM 12  �?ASCII：版本号、电池电压、调试行
 */
#define UI_F_H1     24
#define UI_F_H2     16
#define UI_F_SM     12

/* ---- 0. 顶部状态栏：右上角电池图（batt.img），电压在图标左侧，电量/充电条在图标下方 ---- */
#define ST_BAT_ICON_X   126     /* 电池图标左上角（40x24，右边缘 165） */
#define ST_BAT_ICON_Y   3
#define ST_BAT_ICON_W   40
#define ST_BAT_ICON_H   24
#define ST_BAT_TIP_W    4       /* 旧版画框用的笔头宽度，保留宏但不再使用 */
#define BAT_VOLT_X1     (ST_BAT_ICON_X - 4)   /* 旧版电压文字右边界（保留宏） */
/* 电池图标内部的透明框（相对图标 3..31 × 3..20），百分数写在这里 */
#define BAT_INNER_X1    (ST_BAT_ICON_X + 3)
#define BAT_INNER_Y1    (ST_BAT_ICON_Y + 3)
#define BAT_INNER_X2    (ST_BAT_ICON_X + 31)
#define BAT_INNER_Y2    (ST_BAT_ICON_Y + 20)
#define BAT_BAR_Y1      (ST_BAT_ICON_Y + ST_BAT_ICON_H + 2)  /* y=29 */
#define BAT_BAR_Y2      (BAT_BAR_Y1 + 3)                     /* y=32，4px 高 */
#define ST_TEXT_X       3       /* 非 HOME 页顶部 "V58 B:12" 的左上角 */
#define ST_TEXT_Y       4
#define ST_TEXT_FONT    UI_F_H2 /* 16 号（原来 12 号，顶栏放大�?*/

/* ================================================================
 *  ★★�?启动器页面清单：改名�?/ 加页面就改这�?★★�? *
 *  顺序 = HOME �?R 左右翻页的顺序，也是页码点从左到右的顺序�? *  每一行三列，按同一个下标对齐：
 *
 *    name  ：图标下面居中显示的名字�?4 号，HOME 和「功能开发中」页表头共用�? *    glyph ：SD 卡没这张图时，画在屏幕中间的 ASCII 占位�? *    file  ：SD 卡上�?/assets/icons/<file>.img
 *
 *  名字里可以有汉字，但必须已经�?cjk24.fnt 里——加/改汉字后要重�? *  `python python_tools/生成字库.py --chars-from hardware/ui/ui.c ...` 重新生成字库�? *  （纯英文/数字不受字库影响。）
 * ================================================================ */
typedef enum {
    HOME_RF24 = 0,      /* nRF24 2.4G 遥控 */
    HOME_BT,            /* 蓝牙遥控 */
    HOME_MQTT,          /* MQTT */
    HOME_SD,            /* SD 卡浏览器 */
    HOME_ATT,           /* 姿态角（BMI160 + AHRS） */
    HOME_SETTINGS,      /* 设置（保持在最后） */
    HOME_COUNT,
} home_item_t;

static const char *const s_home_name[HOME_COUNT] = {
    "NRF",
    "蓝牙遥控",
    "MQTT",
    "SD卡",
    "姿态",
    "设置",
};

static const char *const s_home_glyph[HOME_COUNT] = {
    "NRF",
    "BT",
    "MQTT",
    "SD",
    "ATT",
    "SET",
};

static const char *const s_home_file[HOME_COUNT] = {
    "rf24",
    "bt",
    "mqtt",
    "sd",
    "att",
    "set",
};

/* 电池：单节锂电，经两�?100k 电阻分压后进 ADC，所以实测电压是 ADC �?2 �?*/
#define BAT_DIVIDER     2

/* ---- 实测标定（2026-11-01，两块表笔值）----
 *   显示 3.80V 实测 3.974V（+174mV）
 *   显示 4.00V 实测 4.130V（+130mV）
 * 误差基本不随电压变化 → 以**固定偏置**为主，按 +150mV 标定；
 * 若以后在别的电压点发现系统性偏移，再改 GAIN 做一元线性修正。
 *   mv = 计算值 × GAIN/1000 + OFFSET
 */
#define BAT_CAL_OFFSET_MV   0
#define BAT_CAL_GAIN        1094
#define BAT_ADC_MV_MAX  3300    /* ADC 满量�?3.3V */
#define BAT_MV_EMPTY    3500    /* 图标空格对应电压 */
#define BAT_MV_FULL     4200    /* 图标满格对应电压 */
#define BAT_MV_LOW      3400    /* 低于此电压图标变�?*/

/* ---- 1. 顶部四个圆（顶部留出 31px 给状态栏�?---- */
#define TOP_Y       41
#define TOP_R       10
static const uint16_t s_top_x[4] = { 22, 63, 104, 145 };

/* ---- 2. 两个横向滑块（数值显示在轨道下方�?---- */
#define SL_Y1       57
#define SL_Y2       71
#define SL_W        72
#define SL_VAL_Y    73
static const uint16_t s_sl_x[2] = { 10, 88 };

/* ---- 3. 四个竖向拨杆 ---- */
#define LV_Y1       89
#define LV_Y2       141
#define LV_W        28
static const uint16_t s_lv_x[4] = { 12, 51, 90, 129 };

/* ---- 4. 两个二维摇杆：X 值在框上方，Y 值在框外侧竖�?---- */
#define JS_Y1       159
#define JS_SIZE     60
#define JS_MARGIN   9           /* 旋钮中心离边框的最小距�?*/
#define JS_KNOB_R   6
#define JS_XTEXT_Y  141         /* 上方 X 值文字位置（16 号到 156，摇杆框 159 起） */
static const uint16_t s_js_x[2] = { 12, 96 };

/* ---- 5. 八个实体按键：左右两个十字（�?�?�?右） ---- */
#define KEY_R       8           /* 圆半�?*/
#define KEY_GAP     22          /* 十字臂长（圆心到圆心�?*/
#define KEY_LEFT_CX 46          /* 左十字中�?*/
#define KEY_RIGHT_CX 124        /* 右十字中�?*/
#define KEY_CY      252         /* 十字中心高度 */

/* ---- 6. 底部按住时长进度�?---- */
#define BAR_X1      12
#define BAR_Y1      296
#define BAR_W       146
#define BAR_H       7
#define BAR_HOLD_MS 3000        /* 满格对应的按住时长：3 �?*/

/* ================================================================
 *  输入映射
 * ================================================================ */

/* 下表填的是「port*8 + pin」的位序号，不是丝印。
 *   P0x → 0..7，P1x → 8..15（P14=12 P15=13 P16=14 P17=15）。
 *   以前写成 16 / 15 / 17 / 14 是照丝印填的，移位 ≥16 直接读不到，
 *   表现是上面第 3 个圆一直亮、第 3 个拨杆永远朝下。 */

/** 顶部四个圆：P02 / P00 / P16 / P15 */
static const uint8_t s_top_bit[4] = { 2, 0, 14, 13 };

/** 四个拨杆：P03 / P01 / P17 / P14 */
static const uint8_t s_lever_bit[4] = { 3, 1, 15, 12 };

/**
 * 八个实体按键：实物是左右两个"十字"排列，每个十�?4 个圆分别�? *   �?(0,-1)、下 (0,+1)、左 (-1,0)、右 (+1,0)
 * 这里直接给出每个圆的屏幕坐标和对应的 PCA9555 位�? *
 *   左十字：�?L_UP(P05) �?L_DOWN(P06) �?L_LEFT(P04) �?L_RIGHT(P07)
 *   右十字：�?R_UP(P12) �?R_DOWN(P11) �?R_LEFT(P10) �?R_RIGHT(P13)
 *
 * 具体功能对应关系以后再说，这里只管显示�? */
typedef struct {
    uint16_t x;         /* 圆心 X */
    uint16_t y;         /* 圆心 Y */
    uint8_t  bit;       /* PCA9555 位：port*8 + pin */
} key_slot_t;

static const key_slot_t s_key_slot[8] = {
    /* 左十�?*/
    { KEY_LEFT_CX,  (uint16_t)(KEY_CY - KEY_GAP), 5  },   /* �?L_UP    P05 */
    { KEY_LEFT_CX,  (uint16_t)(KEY_CY + KEY_GAP), 6  },   /* �?L_DOWN  P06 */
    { (uint16_t)(KEY_LEFT_CX - KEY_GAP),  KEY_CY, 4  },   /* �?L_LEFT  P04 */
    { (uint16_t)(KEY_LEFT_CX + KEY_GAP),  KEY_CY, 7  },   /* �?L_RIGHT P07 */
    /* 右十�?*/
    { KEY_RIGHT_CX, (uint16_t)(KEY_CY - KEY_GAP), 10 },   /* �?R_UP    P12 */
    { KEY_RIGHT_CX, (uint16_t)(KEY_CY + KEY_GAP), 9  },   /* �?R_DOWN  P11 */
    { (uint16_t)(KEY_RIGHT_CX - KEY_GAP), KEY_CY, 8  },   /* �?R_LEFT  P10 */
    { (uint16_t)(KEY_RIGHT_CX + KEY_GAP), KEY_CY, 11 },   /* �?R_RIGHT P13 */
};

/** 两个滑块 = 两个旋钮：左=GPIO8，右=GPIO5 */
static const int s_slider_ch[2] = { ADC1_CH_KNOB_L, ADC1_CH_KNOB_R };

/** 两个摇杆的 X/Y 通道：左=GPIO7/GPIO6，右=GPIO2/GPIO1 */
static const int s_joy_ch[2][2] = {
    { ADC1_CH_STICK_L_X, ADC1_CH_STICK_L_Y },   /* 左摇杆：GPIO7 = X，GPIO6 = Y */
    { ADC1_CH_STICK_R_X, ADC1_CH_STICK_R_Y },   /* 右摇杆：GPIO2 = X，GPIO1 = Y */
};

/** 拨杆电平�?=向上（如果实物反过来，把这个改成 0�?*/
#define LEVER_HIGH_IS_UP    1

/* ================================================================
 *  状态缓�? * ================================================================ */
typedef struct {
    bool     top[4];
    uint16_t slider[2];         /* 0~100 */
    bool     lever[4];          /* true = 向上 */
    int16_t  knob[2][2];        /* 旋钮中心像素坐标 */
    bool     key[8];
} ui_cache_t;

static ui_cache_t s_cache;

/* 平滑值单位是 1/500（和 calib_value 一样），最后才折成 0~100 显示/发送。
 * 用 0~100 存会卡在整数上，小幅度移动显示不动，手感发涩。 */
#define SM_SCALE   500
static int32_t s_sm_slider[2] = { SM_SCALE / 2, SM_SCALE / 2 };
static int32_t s_sm_joy[2][2] = { { SM_SCALE / 2, SM_SCALE / 2 },
                                  { SM_SCALE / 2, SM_SCALE / 2 } };

/* 一阶低通的时间常数（毫秒）。
 * 原来写的是每帧 `(old*2 + new) / 3`：帧间隔 30~50ms 时时间常数约 120ms，
 * 推杆像隔着一层棉花——这就是「几个 ADC 响应不迅速」的来源。
 * 现在按**实际经过的时间**算 alpha = dt/(tau+dt)，tau 取 12ms，
 * 只压掉 ADC 的高频抖动，手一动立刻跟。 */
#define SM_TAU_MS   12

static int32_t smooth_step(int32_t cur, int32_t target, uint32_t dt_ms)
{
    if (dt_ms == 0)   dt_ms = 1;
    if (dt_ms > 200)  dt_ms = 200;      /* 卡顿/切页回来别一帧跳变 */
    return cur + ((target - cur) * (int32_t)dt_ms) / (SM_TAU_MS + (int32_t)dt_ms);
}

/** 1/500 → 0~100，四舍五入 */
static uint16_t sm_to_pct(int32_t v)
{
    if (v < 0) v = 0;
    if (v > SM_SCALE) v = SM_SCALE;
    return (uint16_t)((v * 2 + 5) / 10);
}

/* ================================================================
 *  界面状态机
 * ================================================================ */
typedef enum {
    UI_STATE_HOME = 0,          /* 启动器：一屏一个大图标（开机页�?*/
    UI_STATE_DEFAULT,           /* 2.4G 遥控界面：显示全部输�?*/
    UI_STATE_SETTINGS,          /* 设置界面：菜单列�?*/
    UI_STATE_USB,               /* 设置 �?USB DISK：虚�?U �?*/
    UI_STATE_WEBCFG,            /* 设置 > 网页配置：AP + HTTP 配置网页 */
    UI_STATE_RF24_CFG,          /* 设置 �?2.4G 设置：通道/PA/重传/Pipe */
    UI_STATE_BT_CFG,            /* 设置 �?蓝牙遥控设置：名�?功率/间隔/重连/清配�?*/
    UI_STATE_BT_MODE,           /* 蓝牙遥控：先选「自主广播 / 自主选择」 */
    UI_STATE_BT_REMOTE,         /* 蓝牙遥控 > 自主选择：BLE 主机，扫描列表连对端 */
    UI_STATE_ABOUT,             /* 设置 > 关于：网盘二维码 */
    UI_STATE_BT_HOST,           /* 上位机：页面保留，BLE 功能已移�?*/
    UI_STATE_WIFI,              /* WIFI：开关 + SD 卡热点列表 */
    UI_STATE_MQTT,              /* MQTT：broker + 订阅/发布 */
    UI_STATE_MAIL_CFG,          /* 设置 > 邮件设置 */
    UI_STATE_SD_BROWSER,        /* SD 卡文件浏览器 */
    UI_STATE_BUZZER_CFG,        /* 设置 > 蜂鸣器设置 */
    UI_STATE_BOOT_MUSIC,        /* 设置 > 开机音乐 */
    UI_STATE_CALIB,             /* 设置 > 摇杆旋钮校准：选部件 */
    UI_STATE_CALIB_KNOB,        /* 校准左/右旋钮 */
    UI_STATE_CALIB_STICK,       /* 校准左/右摇杆 */
    UI_STATE_FW_UPDATE,         /* 开机发现卡上有新固件：提示 / 升级进度 */
    UI_STATE_IMU_ATT,           /* 姿态角界面：BMI160 + Mahony，十字准线 + 旋转 A */
    UI_STATE_PLACEHOLDER,       /* 设置 > 尚未实现的功能页（占位） */
    UI_STATE_MODULES_LIST,      /* 设置 > 模块信息：子菜单列表 */
    UI_STATE_MODULES_DETAIL,    /* 设置 > 模块信息 > 详情页 */
    UI_STATE_POWER_CFG,         /* 设置 > 电源管理 */
    UI_STATE_EE_MAP,            /* 模块信息 > AT24C02 > 地址映射表 */
    UI_STATE_WIRELESS,          /* 设置 > 无线设置：2.4G / 蓝牙 / WiFi 子菜单 */
    UI_STATE_PCA_TABLE,         /* 模块信息 > PCA9555 > IO 电平网格 */
    UI_STATE_PASS_ENTER,        /* 设置 > 密码设置：输入密码（8 位 hex） */
    UI_STATE_PASS_MENU,         /* 设置 > 密码设置：功能菜单（修改密码） */
    UI_STATE_PASS_EDIT,         /* 设置 > 密码设置 > 修改密码：编辑 8 位 */
} ui_state_t;

static ui_state_t s_state = UI_STATE_HOME;

/* 蓝牙两种页面各自是否已经启动（用来决定离开时要不要停）�? * 栈本身由 ble_link 懒加载，只会初始化一次，不随页面来回 init/deinit�? * 上位机页不跑蓝牙，所以没有对应的 active 标志�?*/
static bool s_bt_remote_active = false;

/* 蓝牙遥控配置（存 SD �?/sdcard/config/bt_remote.cfg�?*/
static bt_remote_cfg_t s_bt_cfg;

/* HOME 启动器的实现放在设置页之后（要用 clear_key_state / draw_bar_frame 等）�? * 这里先声明，设置页退出和占位页返回都要回到它�?*/
static void draw_home(void);
static void draw_home_corners(void);
static void enter_home(void);
static void enter_bt_mode(void);
static void bt_mode_step(uint32_t now_ms, bool combo_fired);
static void draw_bt_mode_screen(void);
static void enter_bt_remote(void);
static void enter_about(void);
static void about_step(uint32_t now_ms, bool combo_fired);
static void enter_bt_host(void);
static void leave_bt_host(void);
static void bt_host_step(uint32_t now_ms, bool combo_fired);
static void draw_host_screen(void);
static void host_ui_sync(void);
static void enter_wifi(void);
static void wifi_step(uint32_t now_ms, bool combo_fired);
static void draw_wifi_screen(void);
static void wifi_badge_draw(void);
static void wifi_badge_sync(void);
static void bt_badge_draw(void);
static void bt_badge_sync(void);
static void enter_mqtt(void);
static void mqtt_step(uint32_t now_ms, bool combo_fired);
static void draw_mqtt_screen(void);
static void leave_mqtt(void);
static void enter_sd_browser(void);
static void sd_browser_step(uint32_t now_ms);
static void enter_boot_music(void);
static void boot_music_step(uint32_t now_ms);
static void draw_boot_music(void);
static void leave_boot_music(void);

static void enter_att(void);
static void att_step(uint32_t now_ms);

static void enter_modules_info(void);
static void modules_list_step(uint32_t now_ms, bool combo_fired);
static void modules_detail_step(uint32_t now_ms, bool combo_fired);
static void draw_modules_detail(void);
static void enter_ee_map(void);
static void draw_ee_map(void);
static void ee_map_step(uint32_t now_ms);

static void enter_pca_table(void);
static void draw_pca_table(void);
static void pca_table_step(uint32_t now_ms);

static void enter_wireless(void);

static void enter_calib(void);
static void calib_list_step(uint32_t now_ms);
static void calib_knob_step(uint32_t now_ms);
static void calib_stick_step(uint32_t now_ms);

static void fwupdate_step(uint32_t now_ms);
static void draw_fw_prompt(void);

/**
 * 画启动器/未接入页的整屏图标�? * @param idx   0~HOME_COUNT-1：去 SD 卡找 icons/<name>.img�?1：只用文�? * @param glyph 找不到图片时画在屏幕正中�?ASCII 占位�? */
static void draw_icon_image(int idx, const char *glyph);

/** 设置页的「清除开机次�?」确认框（实现在设置页那一节） */
static void draw_confirm_dlg(const char *title, int sel_idx);

/* ================================================================
 *  蜂鸣器提示音
 *
 *  规则（设置页「蜂鸣器」项可开关，默认开）：
 *    - 短按任意�?          �?�?1 �? *    - 切换界面（进出设置、进出子页面、进 U 盘页�?�?�?2 �? *      （触发切换的那一下不再额外响，所以总声数正好是 2�? *
 *  实现：用一�?oneshot 定时器在「响 60ms / �?90ms」两相之间来回切�? *  待响声数 s_beep_left 计数；播放途中再来请求只累加计数，不打断当前这一声�? * ================================================================ */
#define BEEP_ON_MS      60      /* 每一声的时长 */
#define BEEP_GAP_MS     90      /* 两声之间的间隔（足够听出是两声） */
#define BEEP_MAX        4       /* 一次最多排这么多声，防止刷�?*/

static bool s_beep_on = true;
/* 五档音调：跨度拉到 200Hz~8kHz（驱动上限），低档更低、高档更高，
 * 档位 2 仍是 2kHz（人耳最敏感，保持原来的默认手感） */

/* 音调改成「数字频率」设置：直接存 Hz，不再用固定档位。
 * 范围 100（buzzer.c 下限）~ 8000（驱动上限）。 */
#define BUZZER_HZ_MIN     100
#define BUZZER_HZ_MAX     8000
static uint16_t s_buzzer_hz_val = 2000;     /* 当前设置频率（默认 2000Hz） */
/* DQ = 数字量音调（按钮/拨杆），AQ = 模拟量音调（旋钮/摇杆基线） */
static uint16_t s_buzzer_dq_hz = 700;       /* 数字量音调（默认 700Hz） */
static uint16_t s_buzzer_aq_hz = 4500;      /* 模拟量音调（默认 4500Hz） */
static uint8_t  s_buzzer_vol   = 100;       /* 音量 0~100%（占空比 0~128，50% 最响） */

/* 遥控输入提示音（**常驻**：任何页面/任何状态都响，只受蜂鸣器总开关控制）：
 *   - 顶部四个圆按钮、四个拨杆：状态一变响一下
 *   - 两个旋钮、两个摇杆：每过一个「档位」响一下，转得越快响得越密，
 *     模拟旋转编码器的段落感
 *   - 音调有两种设置（设置 > 蜂鸣器 里切）：
 *       数字量 = 按钮/拨杆中低音(700Hz)、旋钮/摇杆高音(4500Hz)
 *       模拟量 = 按输入档位连续变调（档位越靠右/上音越高，250~4500Hz）
 * 注意：**不能再单独调 buzzer_set_freq()**。蜂鸣器只有一个 LEDC 定时器，
 * 和按键提示音（beep_play）共用，两套定时器互相改频率会导致「提示音和按键音
 * 音调不一样 / 互相打断」。所以频率切换统一走一个源：
 *   s_beep_pending_hz != 0 表示下一次 beep_play() 改用该频率（播完自动恢复）；
 * 输入音直接复用 beep_play() 的同一套定时器。 */
#define IN_BEEP_LOW_HZ      700     /* 中低音（数字量：按钮/拨杆） */
#define IN_BEEP_HIGH_HZ     4500    /* 高音（数字量：旋钮/摇杆段落） */
#define IN_BEEP_LOW_MS      25      /* 按钮/拨杆：短促一声 */
#define IN_BEEP_HIGH_MS     6       /* 旋钮/摇杆：很短，连续转像"哒哒哒" */
#define IN_KNOB_STEP        10      /* 旋钮每 10% 一档（100% 满行程约 10 档，段落感更粗） */
#define IN_STICK_STEP       10      /* 摇杆每 10% 一档（约 10 档，段落感更粗） */

/* 音调模式：
 *   0 = 数字量：按钮/拨杆用中低音(700Hz)，旋钮/摇杆段落用高音(4500Hz)
 *   1 = 模拟量：按输入档位（0~20）线性变调，档位越靠右/越靠上音越高
 * 两种模式的选择存 EEPROM SW 块 buf[7] 的高位（见 prefs_save_switches）。 */
static uint8_t s_buzzer_tone_mode = 0;      /* 0=数字量 1=模拟量 */
#define IN_ANA_HZ_MIN   250
#define IN_ANA_HZ_MAX   4500
static int zone_of(int pct);

/* 把「模拟量」输入值（0~100）→ 频率：按 20 档线性映射到 250..4500Hz */
static uint32_t in_beep_analog_hz(int pct)
{
    int z = zone_of(pct);
    int maxz = 100 / IN_KNOB_STEP;
    if (z < 0) z = 0;
    if (z > maxz) z = maxz;
    /* 模拟量变调范围：底 = AQ 音调，顶 = 8000Hz */
    uint32_t lo = s_buzzer_aq_hz;
    if (lo > 7000) lo = 7000;
    return lo + (uint32_t)(8000u - lo) * (uint32_t)z / (uint32_t)maxz;
}

/* 下面这几个函数在文件后半段实现，设置菜单/2.4G 页都要提前引用�? * FW32 �?2.4G / 蓝牙 不再有常驻开关：进对应页面自动开，离开自动关�?*/
static void rf24_power_enter(void);
static void rf24_power_leave(void);
static void prefs_save_switches(void);
static void ui_prefs_load(void);
static esp_timer_handle_t s_beep_timer = NULL;
static int s_beep_left = 0;             /* 还欠几声 */
static bool s_beep_phase_on = false;    /* 当前处在"�?还是"�?这一�?*/
static volatile int s_beep_req = 0;     /* 本拍待响几声（key_task 写，ui_task 取） */
/* 下一次 beep_play() 要用的频率（0 = 用当前档位的音调）。
 * 只有 beep_play() 里能改 LEDC 频率，其他地方一律不碰。 */
static uint32_t s_beep_pending_hz = 0;
static uint32_t s_beep_pending_ms = 0;       /* 本拍输入音要用的时长（0=默认） */
static uint32_t s_beep_on_ms = BEEP_ON_MS;   /* 当前这一声的时长（默认按键音） */

static void beep_phase_cb(void *arg)
{
    (void)arg;

    if (s_beep_phase_on) {
        /* 一声响完：关，若还欠声就进入间隔相 */
        buzzer_off();
        s_beep_phase_on = false;
        s_beep_left--;
        s_beep_on_ms = BEEP_ON_MS;
        if (s_beep_left > 0) {
            esp_timer_start_once(s_beep_timer, (uint64_t)BEEP_GAP_MS * 1000);
        }
    } else {
        /* 间隔结束：下一�?*/
        buzzer_on();
        s_beep_phase_on = true;
        esp_timer_start_once(s_beep_timer, (uint64_t)s_beep_on_ms * 1000);
    }
}

static void beep_ensure_timer(void)
{
    if (s_beep_timer) return;
    const esp_timer_create_args_t args = {
        .callback = beep_phase_cb,
        .name = "beep_seq",
        .dispatch_method = ESP_TIMER_TASK,
    };
    esp_timer_create(&args, &s_beep_timer);
}

/** 播 n 声；hz = 0 用当前音调档位，非 0 则这一声用它（播完恢复档位音调） */
static void beep_play_hz(int n, uint32_t hz, uint32_t on_ms)
{
    if (n <= 0) return;
    beep_ensure_timer();

    if (s_beep_left > 0) {
        /* 正在播：只累加，不打断（正在响的这一声音调不变） */
        s_beep_left += n;
        if (s_beep_left > BEEP_MAX) s_beep_left = BEEP_MAX;
        return;
    }
    s_beep_left = n > BEEP_MAX ? BEEP_MAX : n;
    /* 每次都由这里统一设置频率：开机音乐会临时改 PWM 频率，
     * 播完后如果直接 buzzer_on()，按键音会沿用最后一个音符的频率，
     * 听起来就像“音调每次开机都回到默认”。 */
    buzzer_set_freq(hz ? hz : s_buzzer_hz_val);
    buzzer_on();
    s_beep_phase_on = true;
    s_beep_on_ms = on_ms ? on_ms : BEEP_ON_MS;
    esp_timer_stop(s_beep_timer);
    esp_timer_start_once(s_beep_timer, (uint64_t)s_beep_on_ms * 1000);
}

/** 播 n 声（按键音，用当前档位音调 + 默认时长） */
static void beep_play(int n)
{
    beep_play_hz(n, 0, BEEP_ON_MS);
}

/** 请求响 n 声；开关关着就当没这回事 */
static void beep_request(int n)
{
    if (!s_beep_on) return;
    /* 正在放开机音效时不要插进去，否则两个都想抢 PWM，听着像卡带 */
    if (buzzer_melody_busy()) return;
    if (n > s_beep_req) s_beep_req = n;
}

/** 输入提示音（按钮/拨杆/旋钮/摇杆）：和按键音共用同一套定时器，
 * 只多一个「这次用什么频率、响多久」的请求。 */
static void in_beep_request(uint32_t hz, uint32_t ms)
{
    if (!s_beep_on) return;
    if (buzzer_melody_busy()) return;
    s_beep_pending_hz = hz;
    if (s_beep_pending_ms < ms) s_beep_pending_ms = ms;
    if (s_beep_req < 1) s_beep_req = 1;
}

/** ui_task 每拍取一次待响请求 */
static void beep_flush(void)
{
    int n = s_beep_req;
    uint32_t hz = s_beep_pending_hz;
    uint32_t ms = s_beep_pending_ms;
    s_beep_req = 0;
    s_beep_pending_hz = 0;
    s_beep_pending_ms = 0;
    if (n > 0 && s_beep_on && !buzzer_melody_busy()) {
        beep_play_hz(n, hz, ms);
    }
}
/** 立刻掐掉正在播的提示音序列：清队列 + 停定时器 + 关 PWM（切页/关开关时用） */
static void beep_cancel(void)
{
    s_beep_req = 0;
    s_beep_left = 0;
    if (s_beep_timer) esp_timer_stop(s_beep_timer);
    s_beep_phase_on = false;
    buzzer_off();
}


/* 按键下标：和 s_key_slot[] 的顺序一致（左十�?�?�?�?右，右十�?�?�?�?右） */
#define KEY_IDX_L_UP        0       /* P05 */
#define KEY_IDX_L_DOWN      1       /* P06 */
#define KEY_IDX_L_LEFT      2       /* P04 */
#define KEY_IDX_L_RIGHT     3       /* P07 */
#define KEY_IDX_R_UP        4       /* P12 */
#define KEY_IDX_R_DOWN      5       /* P11 */
#define KEY_IDX_R_LEFT      6       /* P10 */
#define KEY_IDX_R_RIGHT     7       /* P13 */

/* 默认界面长按 L_LEFT + R_RIGHT 3s 进设置；设置界面长按 L_DOWN 3s 退�?*/
#define MENU_ENTER_MS       3000
#define KEY_LONG_THRESHOLD_MS  500

/**
 * @brief 单按键状态机：消�?+ 短按/长按事件
 *
 * 状�?0：空闲，读到"按下"后进状�?1
 * 状�?1：消抖确认，再拍还按着才进状�?2，否则回 0（毛刺）
 * 状�?2：已按下计时，松手时根据时长�?single_flag / long_flag，回 0
 *
 * 参�?STM32 HAL 项目（key.c）的状态机写法，移植到 ESP32�? *   - 每拍调一�?key_scan()�?0ms 周期�? *   - 事件标志�?key_single/key_long 用完即清
 *   - 组合键直接看两个键的 long_flag（都�?3s 同时触发=组合长按�? */
typedef struct {
    uint8_t  state;        /* 0=idle, 1=debounce, 2=pressed */
    uint32_t press_ms;     /* 进入状�?2 的时�?*/
    bool     single_flag;  /* 松手时置位（长短按都算，组合键/静音除外） */
    bool     long_flag;    /* 按下�?KEY_LONG_THRESHOLD_MS 后置位（持续按着期间每拍�?true�?*/
    bool     last_raw;     /* 上一拍的原始 PCA 值（用于边沿判断�?*/
    bool     mute_release; /* 这一按是被 clear_key_state() 半路接管的，松手时不发事件 */
    /* 短按事件计数：每�?松手且算短按"�?+1，只增不清零�?     * 蜂鸣器用它判�?有新的一下按�?——不能用 single_flag 的上升沿�?     * 因为默认界面上没人消�?single_flag，它会一直挂着，第二下就没有沿了�?*/
    uint32_t single_cnt;
} key_state_t;

static key_state_t s_key[8];

/* ---- 顶部四圆 / 四个拨杆的提示音 ----
 * 这两组没有按键状态机，只有电平，所以自己消抖：连续 3 拍（10ms×3=30ms）
 * 电平一致才算真的变化，否则 PCA9555 偶发读花会"咔咔"连响。
 * 顶部四圆在**按下**时响（和视觉上圆点变亮同一时刻）；
 * 拨杆上下两个方向都响（用户拨动一下就有一声确认）。 */
static bool    s_edge_seeded = false;   /* 第一次读到电平只记状态，不响 */
static bool    s_top_val[4];            /* 消抖后的当前状态 */
static bool    s_lever_val[4];
static uint8_t s_top_same[4];
static uint8_t s_lever_same[4];

/** 跑一次按键状态机：对所�?8 个键更新事件标志 */
static void key_scan(const bool raw[8], uint32_t now_ms)
{
    for (int i = 0; i < 8; i++) {
        key_state_t *k = &s_key[i];
        bool pressed = raw[i];

        switch (k->state) {
            case 0:
                if (pressed) {
                    k->state = 1;
                    k->last_raw = true;
                }
                break;

            case 1:
                if (pressed) {
                    k->state = 2;
                    k->press_ms = now_ms;
                    k->last_raw = true;
                } else {
                    k->state = 0;   /* 毛刺，消抖 */
                    k->last_raw = false;
                    k->mute_release = false;
                }
                break;

            case 2: {
                if (pressed) {
                    if (!k->long_flag && (now_ms - k->press_ms) >= KEY_LONG_THRESHOLD_MS) {
                        k->long_flag = true;
                    }
                    k->last_raw = true;
                } else {
                    uint32_t held = now_ms - k->press_ms;
                    k->state = 0;
                    k->last_raw = false;
                    /* 抬起即触发：长短按都算一次事件。
                     * 以前是 held < 500ms 才置位，按住稍微久一点（比如 0.6s）
                     * 松手就什么都不发 —— 表现就是「按了没反应，再按一下才行」。
                     * 唯一例外是组合键 L_LEFT + R_RIGHT 按住 3s：那是独立事件，
                     * 那两个键按够 3s 松开不再额外补一次单击。 */
                    bool combo_key = (i == KEY_IDX_L_LEFT || i == KEY_IDX_R_RIGHT);
                    if (!k->mute_release && !(combo_key && held >= MENU_ENTER_MS)) {
                        k->single_flag = true;
                        k->single_cnt++;
                    }
                    k->mute_release = false;
                    k->long_flag = false;
                }
                break;
            }
        }
    }
}

/** 读某键短按事件，读完即清 */
static bool key_single(int i)
{
    if (s_key[i].single_flag) {
        s_key[i].single_flag = false;
        return true;
    }
    return false;
}

/* ================================================================
 *  统一按键语义（所有页面都按这一套）：
 *
 *    R上/R下/R左/R右  选择：上一条 / 下一条（左右也当上/下用）
 *    L上              确认：进入、执行、记录
 *    L下              返回：退出、取消、删除/上一级
 *    L左 / L右        参数减 / 加、开关切换
 *
 *  右手只负责选，左手负责确认/返回/调值。页面统一调用下面 6 个语义函数，
 *  不再直接碰 KEY_IDX_*。
 * ================================================================ */
static bool key_nav_up(void)
{
    bool a = key_single(KEY_IDX_R_UP);
    bool b = key_single(KEY_IDX_R_LEFT);   /* 两个都要读掉，不能 || 短路 */
    return a || b;
}
static bool key_nav_down(void)
{
    bool a = key_single(KEY_IDX_R_DOWN);
    bool b = key_single(KEY_IDX_R_RIGHT);
    return a || b;
}
static bool key_dec(void)      { return key_single(KEY_IDX_L_LEFT); }
static bool key_inc(void)      { return key_single(KEY_IDX_L_RIGHT); }
static bool key_ok(void)       { return key_single(KEY_IDX_L_UP); }
static bool key_back(void)     { return key_single(KEY_IDX_L_DOWN); }

/* 长按连发：按住 L左/L右 超过 KEY_LONG_THRESHOLD_MS 后，每 60ms 走一步。
 * 短按仍走 key_dec()/key_inc()（松手那一刻给一次事件），长按期间由这里补步。 */
#define KEY_REPEAT_MS   60
static uint32_t s_key_rep_ms[2] = { 0, 0 };   /* 0=L左 1=L右 */

typedef enum { KREP_NONE = 0, KREP_DEC, KREP_INC } krep_t;
static krep_t key_repeat_step(uint32_t now_ms)
{
    krep_t out = KREP_NONE;
    for (int i = 0; i < 2; i++) {
        int idx = (i == 0) ? KEY_IDX_L_LEFT : KEY_IDX_L_RIGHT;
        bool held = (s_key[idx].state == 2);
        if (!held) { s_key_rep_ms[i] = 0; continue; }
        if (!s_key[idx].long_flag) continue;         /* 还没到长按阈值 */
        if (s_key_rep_ms[i] == 0) { s_key_rep_ms[i] = now_ms; continue; }
        if ((uint32_t)(now_ms - s_key_rep_ms[i]) >= KEY_REPEAT_MS) {
            s_key_rep_ms[i] = now_ms;
            out = (i == 0) ? KREP_DEC : KREP_INC;
        }
    }
    return out;
}
/** L左/L右 任一（两个都读掉，不短路） */
static bool key_any_adjust(void)
{
    bool a = key_dec();
    bool b = key_inc();
    return a || b;
}
/** 保留的空函数：R 左右现在是导航键，没有「未使用键」要清 */
static void key_flush_unused(void) { }

/** 组合�?L_LEFT + R_RIGHT：两键都已按下并且同时按着才计时，都满 3s 后松手触�?*/
static bool combo_long_consume(uint32_t now_ms)
{
    static uint32_t combo_start_ms = 0;
    static bool     combo_armed = false;

    bool left_pressed  = (s_key[KEY_IDX_L_LEFT].state  == 2);
    bool right_pressed = (s_key[KEY_IDX_R_RIGHT].state == 2);

    if (left_pressed && right_pressed) {
        if (combo_start_ms == 0) {
            combo_start_ms = now_ms;
        }
        if (!combo_armed && (now_ms - combo_start_ms) >= MENU_ENTER_MS) {
            combo_armed = true;
        }
        return false;
    }

    /* 至少一个松开�?*/
    if (combo_armed) {
        combo_armed = false;
        combo_start_ms = 0;
        return true;
    }
    combo_start_ms = 0;
    return false;
}

/** 组合键按住时长（用于底部进度条），没按全时返�?0 */
static uint32_t combo_held_ms(uint32_t now_ms)
{
    static uint32_t combo_start_ms = 0;
    bool left_pressed  = (s_key[KEY_IDX_L_LEFT].state  == 2);
    bool right_pressed = (s_key[KEY_IDX_R_RIGHT].state == 2);

    if (left_pressed && right_pressed) {
        if (combo_start_ms == 0) {
            combo_start_ms = now_ms;
        }
        uint32_t held = now_ms - combo_start_ms;
        return held > MENU_ENTER_MS ? MENU_ENTER_MS : held;
    }
    combo_start_ms = 0;
    return 0;
}


/* ================================================================
 *  工具函数
 * ================================================================ */

/** 数值居中显示：先擦�?clear_w 宽的一小块，再把数值居中写进去 */
static void draw_value_center(uint16_t cx, uint16_t y, uint16_t clear_w, const char *s)
{
    uint16_t w = font_text_width(s, UI_F_H2);
    tft_fill_rect((uint16_t)(cx - clear_w / 2), y,
                  (uint16_t)(cx + clear_w / 2 - 1), (uint16_t)(y + UI_F_H2 - 1),
                  UI_COLOR_BG);
    tft_show_string((uint16_t)(cx - w / 2), y, s, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);
}

/** 竖排数值：每个字符一行，字符本身不旋转（数字仍是正的）�? *  右摇杆右边只�?18px，放不下 16/24 号竖排，所以固定用 12 �?ASCII�?*/
static void draw_value_column(uint16_t x, uint16_t cy, const char *s)
{
    uint16_t n  = (uint16_t)strlen(s);
    uint16_t y0 = (uint16_t)(cy - n * (UI_F_SM / 2));

    /* 固定擦一列，竖排位数变化时不会留残影 */
    tft_fill_rect((uint16_t)(x - 1), (uint16_t)(cy - 20),
                  (uint16_t)(x + UI_F_SM / 2), (uint16_t)(cy + 20), UI_COLOR_BG);
    for (uint16_t i = 0; i < n; i++) {
        tft_show_char(x, (uint16_t)(y0 + i * UI_F_SM), s[i],
                      UI_COLOR_VALUE, UI_COLOR_BG, UI_F_SM, 0);
    }
}

/** 多次采样求平均，失败返回 -1 */
static int adc_avg(int channel)
{
    int sum = 0;
    int n   = 0;
    for (int i = 0; i < 4; i++) {
        int v = adc_read_raw(channel);
        if (v >= 0) {
            sum += v;
            n++;
        }
    }
    return n ? sum / n : -1;
}

/** 原始�?0~4095 �?百分�?0~100（两端留 200 死区，覆盖电位器打不满的情况�?*/
/* raw_to_pct() 已经删掉：原来那条 200~3900 → 0~100 的写死映射现在由
 * calib_pct() 按每个部件各自的校准表来算（见 hardware/calib/）。 */

/** 两个 RGB565 颜色�?t�?~100）线性插值，�?565 空间里分通道�?*/
static uint16_t lerp565(uint16_t c1, uint16_t c2, uint8_t t)
{
    int r1 = (c1 >> 11) & 0x1F, g1 = (c1 >> 5) & 0x3F, b1 = c1 & 0x1F;
    int r2 = (c2 >> 11) & 0x1F, g2 = (c2 >> 5) & 0x3F, b2 = c2 & 0x1F;

    int r = r1 + (r2 - r1) * t / 100;
    int g = g1 + (g2 - g1) * t / 100;
    int b = b1 + (b2 - b1) * t / 100;

    return (uint16_t)((r << 11) | (g << 5) | b);
}

/** 按百分比给滑块上色：0% �?�?50% 青绿 �?100% 红（锚点颜色�?ui_theme.h�?*/
static uint16_t level_color(uint16_t pct)
{
    if (pct > 100) pct = 100;

    if (pct < 50) {
        return lerp565(UI_COLOR_SLIDER_0, UI_COLOR_SLIDER_50, (uint8_t)(pct * 2));
    }
    return lerp565(UI_COLOR_SLIDER_50, UI_COLOR_SLIDER_100, (uint8_t)((pct - 50) * 2));
}

/** 按住时长的进度条配色�?% �?�?50% �?�?100% 红（越久越危险） */
static uint16_t hold_color(uint16_t pct)
{
    if (pct > 100) pct = 100;

    if (pct < 50) {
        return lerp565(UI_COLOR_BAR_0, UI_COLOR_BAR_50, (uint8_t)(pct * 2));
    }
    return lerp565(UI_COLOR_BAR_50, UI_COLOR_BAR_100, (uint8_t)((pct - 50) * 2));
}

/** 电池电压动态配色：4 段线性插值 */
static uint8_t s_bat_zone = 1;  /* 电池区 0=红 1=黄 2=绿 */

static uint16_t battery_color(uint16_t mv)
{
    /* 滞回�障状态：上升阈值偏高，下降阈值偏低 */
    switch (s_bat_zone) {
    case 0:
        if (mv > UI_BATTERY_MV_YELLOW + UI_BATTERY_HYSTERESIS) s_bat_zone = 1;
        break;
    case 1:
        if (mv > UI_BATTERY_MV_GREEN + UI_BATTERY_HYSTERESIS)  s_bat_zone = 2;
        else if (mv < UI_BATTERY_MV_RED - UI_BATTERY_HYSTERESIS) s_bat_zone = 0;
        break;
    case 2:
        if (mv < UI_BATTERY_MV_YELLOW - UI_BATTERY_HYSTERESIS) s_bat_zone = 1;
        break;
    }

    /* 3 锚点平滑渐变：红\ufffd黄\ufffd绿 */
    if (mv <= UI_BATTERY_MV_RED)       return UI_COLOR_BATTERY_RED;
    if (mv >= UI_BATTERY_MV_GREEN)     return UI_COLOR_BATTERY_GREEN;
    if (mv <= UI_BATTERY_MV_YELLOW) {
        uint8_t t = (uint8_t)((mv - UI_BATTERY_MV_RED) * 100 / (UI_BATTERY_MV_YELLOW - UI_BATTERY_MV_RED));
        return lerp565(UI_COLOR_BATTERY_RED, UI_COLOR_BATTERY_YELLOW, t);
    }
    uint8_t t = (uint8_t)((mv - UI_BATTERY_MV_YELLOW) * 100 / (UI_BATTERY_MV_GREEN - UI_BATTERY_MV_YELLOW));
    return lerp565(UI_COLOR_BATTERY_YELLOW, UI_COLOR_BATTERY_GREEN, t);
}

/** 温度动态配色：4 段线性插值 */
static uint16_t temp_color(float tc)
{
    int t = (int)(tc * 10 + 0.5f);
    if (t <= UI_TEMP_CRIT_C * 10)       return UI_COLOR_TEMP_COOL;
    if (t <= UI_TEMP_WARN_C * 10) {
        uint8_t k = (uint8_t)((t - UI_TEMP_CRIT_C * 10) * 100 / ((UI_TEMP_WARN_C - UI_TEMP_CRIT_C) * 10));
        return lerp565(UI_COLOR_TEMP_COOL, UI_COLOR_TEMP_OK, k);
    }
    if (t <= UI_TEMP_HOT_C * 10) {
        uint8_t k = (uint8_t)((t - UI_TEMP_WARN_C * 10) * 100 / ((UI_TEMP_HOT_C - UI_TEMP_WARN_C) * 10));
        return lerp565(UI_COLOR_TEMP_OK, UI_COLOR_TEMP_WARN, k);
    }
    return UI_COLOR_TEMP_HOT;
}

/* ================================================================
 *  静态框�? * ================================================================ */

/** 底部按住时长进度条：底槽 + 边框（默认界�?/ 设置界面共用�?*/
static void draw_bar_frame(void)
{
    tft_fill_rect((uint16_t)(BAR_X1 + 1), (uint16_t)(BAR_Y1 + 1),
                  (uint16_t)(BAR_X1 + BAR_W - 2), (uint16_t)(BAR_Y1 + BAR_H - 2), UI_COLOR_PANEL);
    tft_draw_rect(BAR_X1, BAR_Y1,
                  (uint16_t)(BAR_X1 + BAR_W - 1), (uint16_t)(BAR_Y1 + BAR_H - 1), UI_COLOR_FRAME);
}

/* ---- 全屏图标（启动器 + 未接入页共用�?----
 * 图标就是**一整屏的图**�?70x320），大部分透明、只有中间有内容�? * 所以不画任何框和底板：整块屏幕都让给图片，顶栏 / 页码�?/ 进度�?/
 * 调试行作为前景压在图片上面�? * 图片优先�?SD 卡读�?sdcard/assets/icons/<name>.img），找不到或格式不对
 * 就退回屏幕正中的 ASCII 占位�?—�?实现在下�?HOME 段里（draw_icon_image）�?*/

/** 底部状态栏（进度条下方，y=307~318）：居中显示 OK / 错误 */
#define DBG_Y    307
#define DBG_W    170
#define DBG_FONT UI_F_SM        /* �?ASCII，只用内建点�?*/
static char s_dbg_prev[24] = {0};

/** 电池上次画到的电压（10mV 一档）�?xFFFF = 还没画过；进度条上次的百分比�?xFF = 还没画过 */
static uint16_t s_bat_mv = 0xFFFF;
static uint16_t s_bar_pct = 0xFF;
static bool     s_charging = false;   /* 充电检测结果；电池图标动画也用它 */

/* ---- 电源管理 / 休眠 ---- */
static uint8_t       s_user_bl = 80;      /* 用户设置的亮度（休眠调暗前的值） */
static volatile bool s_dimmed = false;    /* 休眠中：背光 10%，页面逻辑停止 */
static volatile bool s_wake_pending = false;
static uint32_t      s_last_activity_ms = 0;

/**
 * 整屏重画之前必须调一次�? *
 * 每个动态元素都缓存着"上次画过的�?，值没变就跳过绘制�? * tft_fill_screen() 把屏幕擦干净了，但缓存还记着旧值，于是
 * update_battery / update_dbg_line / update_bar 会以�?已经画过"而集体跳过—�? * 表现就是整屏重画后电量格�?--OK---、进度条凭空消失�? */
static void invalidate_screen_cache(void)
{
    s_dbg_prev[0] = 0;      /* 调试行：强制重画 */
    s_bat_mv = 0xFFFF;      /* 电量：强制重�?*/
    s_bar_pct = 0xFF;       /* 进度条：强制重画 */
}

/* 调试行的状态码�? = 常规自检，其余由蓝牙页面显式指定（纯 ASCII�?*/
#define DBG_OK          0
#define DBG_BLE_SCAN    1
#define DBG_BLE_CONN    2
#define DBG_BLE_READY   3
#define DBG_BLE_WAIT    4
#define DBG_BLE_ERR     5
#define DBG_BLE_ADV     6       /* 自主广播模式：正在等对端连进来 */

static void update_dbg_line(uint16_t code)
{
    const char *msg;
    uint16_t color;

    if (code != DBG_OK) {
        switch (code) {
        case DBG_BLE_SCAN:  msg = "BLE SCAN";  color = UI_COLOR_DIM;       break;
        case DBG_BLE_CONN:  msg = "BLE CONN";  color = UI_COLOR_DIM;       break;
        case DBG_BLE_READY: msg = "BLE READY"; color = UI_COLOR_PRESS;     break;
        case DBG_BLE_WAIT:  msg = "BLE WAIT";  color = UI_COLOR_DIM;       break;
        case DBG_BLE_ADV:   msg = "BLE ADV";   color = UI_COLOR_DIM;       break;
        default:            msg = "BLE ERR";   color = UI_COLOR_KEY_PRESS; break;
        }
    } else if (!usb_msc_is_active()) {
        msg = "SD ERR";
        color = UI_COLOR_KEY_PRESS;
    } else if (font_status() != ESP_OK) {
        msg = "FNT ERR";
        color = UI_COLOR_KEY_PRESS;
    } else {
        msg = "---OK---";
        color = UI_COLOR_DIM;
    }

    if (strcmp(msg, s_dbg_prev) == 0) {
        return;
    }
    strcpy(s_dbg_prev, msg);

    uint16_t w = font_text_width(msg, DBG_FONT);
    uint16_t x = (uint16_t)((DBG_W - w) / 2);

    tft_fill_rect(0, DBG_Y, (uint16_t)(DBG_W - 1), 318, UI_COLOR_BG);
    tft_show_string(x, DBG_Y, msg, color, UI_COLOR_BG, DBG_FONT, 0);
}

/** 调试行显示任意 ASCII（遥控界面显示对端发来的帧） */
static void update_dbg_text(const char *msg, uint16_t color)
{
    if (strcmp(msg, s_dbg_prev) == 0) {
        return;
    }
    strcpy(s_dbg_prev, msg);

    uint16_t w = font_text_width(msg, DBG_FONT);
    uint16_t x = (uint16_t)((DBG_W - w) / 2);

    tft_fill_rect(0, DBG_Y, (uint16_t)(DBG_W - 1), 318, UI_COLOR_BG);
    tft_show_string(x, DBG_Y, msg, color, UI_COLOR_BG, DBG_FONT, 0);
}

/**
 * 遥控界面底部：把对端最近一帧画出来（两台机器互连时拨摇杆，数字会跟着变）。
 * 还没收到 / 超过 1 秒没更新，就退回 "BLE READY"。
 */
static void dbg_show_frame(const uint8_t *f, bool valid)
{
    if (!valid || f == NULL) {
        update_dbg_text("BLE READY", UI_COLOR_PRESS);
        return;
    }

    /* 两端都用同一个组帧函数，帧头/版本/CRC 对不上就是别的设备乱发的 */
    if (f[0] != NRF_RC_MAGIC_UP || f[1] != NRF_RC_VERSION ||
        nrf_rc_crc8(f, NRF_RC_UP_LEN - 1) != f[NRF_RC_UP_LEN - 1]) {
        update_dbg_text("RX BAD FRAME", UI_COLOR_KEY_PRESS);
        return;
    }

    /* 12 字节帧：摇杆 4 个十进制 + 旋钮 2 个十六进制 + 拨杆/按钮位图。
     * 一行 170px、12 号字约 24 字符，这样正好塞得下。 */
    char buf[32];
    snprintf(buf, sizeof(buf), "RX %u,%u %u,%u %02X%02X %02X%02X",
             (unsigned)f[3], (unsigned)f[4], (unsigned)f[5], (unsigned)f[6],
             (unsigned)f[7], (unsigned)f[8], (unsigned)f[9], (unsigned)f[10]);
    update_dbg_text(buf, UI_COLOR_DIM);
}

/**
 * 顶部状态栏：右上角电池图标（电量由 update_battery 填）+ 左侧版本�?开机次数�? * 启动器（HOME）和 2.4G 遥控页共用这一段，保证两页顶栏完全一致�? */
static void battery_badge_draw(void);   /* 实现在 wifi 图标缩略图代码之后 */

static void draw_top_status(bool with_text)
{
    /* 电池图标（batt.img 缩略图；读不到时退回白色线框） */
    battery_badge_draw();

    if (!with_text) {
        return;
    }

    char hdr[24];
    uint32_t bc = at24c02_boot_count();
    snprintf(hdr, sizeof(hdr), "V%s B:%lu", FW_VERSION, (unsigned long)bc);
    tft_show_string(ST_TEXT_X, ST_TEXT_Y, hdr,
                    UI_COLOR_TEXT, UI_COLOR_BG, ST_TEXT_FONT, 0);
}

/* ================================================================
 *  顶栏第二行的 WiFi 小图�? *
 *  只在 WiFi 开着的时候出现（关着就把那块擦成背景色）�? *      开着 + 已连�?  白图�? *      开着 + 没连�?  灰图�?+ 一道红斜线
 *      关着            什么都不画
 *
 *  全部用圆�?+ 圆点手工画（不占 flash 存图）：
 *  三根上半圆（半径 3 / 6 / 9）共用圆心，圆心处一个实心点�? *  半圆是按 x 扫描、y = sqrt(r² - x²) 逐点打的，没有浮点�? *
 *  位置由各页面在整屏重画时�?wifi_badge_place() 指定�? *  HOME / 鼠标 / 上位机放在左上角（顶栏下面那条空带）�? *  2.4G 遥控页因为顶部有一排圆，往右挪到第一个和第二个圆中间的空档�? *  带表头的子页（设置、WiFi 页等）不显示，避免压�?24 号标题�? * ================================================================ */
#define WB_W    20      /* 图标框宽（含擦除底色�?*/
#define WB_H    15      /* 图标框高 */
/* HOME 顶部三行的固定 y：电池图标 3..26 / 电量条 29..32 / 时间 35..50 / 温度 55..70 */
#define WB_TIME_Y   35
#define WB_TEMP_Y   55
#define WB_MAX_CELLS (WB_W * WB_H)

static uint16_t s_wb_x = 2;
static uint16_t s_wb_y = 29;
static bool     s_wb_show = true;
static int8_t   s_wb_st = -1;   /* 上次画的状态码�?1 = 没画�?/ 位置失效 */

/* 时间显示（WiFi 图标右边）：只有 HOME / 鼠标页那种「图标在最左边」的布局
 * 才放得下—�?.4G 页图标往右挪过，右边就是顶部那排圆，没地方�?*/
static bool s_wb_time = true;
static char s_wb_time_shown[24];    /* 屏幕上当前显示的那串时间，空 = 没显�?*/

/* 第三行：只保留右端的 IMU 片上温度（地理位置显示已删除）。
 * 只有 HOME 页有这块空地；鼠标页内容从 y=40 就开始了，放不下。 */
static bool s_wb_loc = false;

/* 第三行**右端**：IMU 片上温度（"28.3C"）。
 * 温度实际占多少像素是量出来的（见 wifi_temp_reserve），不写死——
 * 写死 56 会挤掉城市名：「中国 山东 青岛」= 6 字 96px + 2 空格 16px = 112px，
 * 只剩 104px 就整行静默不画了（FW47 的 bug）。 */
#define WB_TEMP_MIN   20                /* 没 IMU 时右边也留一点，别贴着屏幕边 */
static char s_wb_temp_shown[16];    /* 屏幕上当前显示的温度，空 = 没显�?*/

/** 0 = 关（只擦不画），1 = 开着没连上，2 = 已连�?*/
static int wifi_badge_code(void)
{
    if (!wifi_link_enabled()) return 0;
    return (wifi_link_state() == WIFI_ST_CONNECTED) ? 2 : 1;
}

/* SW 开关块（共享 bt_remote_cfg.c 的定义） */
#define UI_SW_EEPROM_ADDR   0x20
#define UI_SW_EEPROM_MAGIC  0x5753u

static uint8_t ui_sw_crc_local(const uint8_t *buf)
{
    uint8_t c = 0xA5;
    for (int i = 3; i < 8; i++) c = (uint8_t)(c ^ buf[i]);
    return c;
}

static uint8_t ui_bt_on_from_eeprom(void)
{
    uint8_t buf[8] = {0};
    if (at24c02_read(UI_SW_EEPROM_ADDR, buf, sizeof(buf)) != ESP_OK) {
        return 1;
    }
    uint16_t magic = (uint16_t)(buf[0] | (buf[1] << 8));
    if (magic != UI_SW_EEPROM_MAGIC || buf[2] != ui_sw_crc_local(buf)) {
        return 1;
    }
    return (buf[4] == 1) ? 1 : 0;
}

/** BT 状态码：0 = 关, 1 = 开着没连, 2 = 已连 */
static int bt_badge_code(void)
{
    if (!ui_bt_on_from_eeprom()) return 0;
    if (ble_link_ready()) {
        if (ble_rc_connected()) return 2;
        if (ble_remote_state() == BLE_REMOTE_READY) return 2;
    }
    return 1;
}

/* ---------------- 优先�?SD 卡上的大图标缩小 ---------------- *
 *
 *  大图�?/sdcard/assets/icons/wifi.img �?170x320 的整屏图（IMG1 �?+
 *  大端 RGB565，透明处写成背景色或品红键）。这里把它里�?*真正的内�?*
 *  裁出来（扫一遍找非背景像素的包围盒），再按等比例缩到 20x15 的框里，
 *  每个目标像素取源块内「有内容的像素」的平均色，边缘不会糊成一团�? *
 *  缩略图很小（20x15），算好后常驻内�?RAM；原图读完即释放�? *  没有 wifi.img / 读失�?/ 图里全是底色 �?退回下面手绘的圆弧图标�? * ================================================================ */
#define WB_ICON_PATH      "/sdcard/assets/icons/wifi.img"
#define WB_ICON_NOWIFI    "/sdcard/assets/icons/NoWifi.img"
#define WB_ICON_RETRY_MS  10000      /* 读失败后多久再试一次（开机可能卡还没挂好） */

static uint16_t s_wb_ic_px[WB_W * WB_H];
static uint8_t  s_wb_ic_mask[WB_W * WB_H];
static uint8_t  s_wb_ic_w, s_wb_ic_h;
static int8_t   s_wb_ic_state = 0;      /* 0 没试过 / 1 可用 / 2 失败 */
static int8_t   s_wb_ic_kind = 0;       /* 1 = wifi.img，2 = NoWifi.img */
static uint32_t s_wb_ic_try_ms;

/* ---------------- 小尺寸状态图标（24x24，WiFi/BT 三态） ---------------- *
 *  这些是预先缩好的小图，直接读像素不做裁切缩放；
 *  透明像素 = 0xF81F（品红 key），绘制时跳过 */
#define SB_ICON_W   24
#define SB_ICON_H   24
#define BT_ICON_W   20
#define BT_ICON_H   20
#define SB_GAP      4
#define SB_ICON_RETRY_MS 10000

#define WIFI_ICON_CLOSE     "/sdcard/assets/icons/wifi_close.img"
#define WIFI_ICON_UNCONNECT "/sdcard/assets/icons/wifi_unconnect.img"
#define WIFI_ICON_CONNECT   "/sdcard/assets/icons/wifi_connect.img"

/* BT 小图标独立尺寸 */
#define BT_ICON_CLOSE       "/sdcard/assets/icons/蓝牙_close.img"
#define BT_ICON_UNCONNECT   "/sdcard/assets/icons/蓝牙_unconnect.img"
#define BT_ICON_CONNECT     "/sdcard/assets/icons/蓝牙_connect.img"

#define NRF_ICON_OFF        "/sdcard/assets/icons/nrf_signal_off.img"
#define NRF_ICON_ON         "/sdcard/assets/icons/nrf_signal_on.img"

static uint16_t s_nrf_px[SB_ICON_W * SB_ICON_H];
static uint8_t  s_nrf_mask[SB_ICON_W * SB_ICON_H];
static int8_t   s_nrf_state = 0;
static int8_t   s_nrf_kind = 0;
static uint32_t s_nrf_try_ms;
static uint16_t s_nrf_x = 2;
static uint16_t s_nrf_y = 4;
static bool     s_nrf_show = false;
static int8_t   s_nrf_st = -1;

static uint16_t s_wb_sb_px[SB_ICON_W * SB_ICON_H];
static uint8_t  s_wb_sb_mask[SB_ICON_W * SB_ICON_H];
static int8_t   s_wb_sb_state = 0;
static int8_t   s_wb_sb_kind = 0;
static uint32_t s_wb_sb_try_ms;

static uint16_t s_bt_x = 0;
static uint16_t s_bt_y = 29;
static uint16_t s_bt_sb_px[SB_ICON_W * SB_ICON_H];
static uint8_t  s_bt_sb_mask[SB_ICON_W * SB_ICON_H];
static int8_t   s_bt_sb_state = 0;
static int8_t   s_bt_sb_kind = 0;
static uint32_t s_bt_sb_try_ms;
static bool     s_bt_show = true;
static int8_t   s_bt_st = -1;

/** 这个像素算「没内容」吗：品红透明键，或者和背景色差得不�?*/
static bool wb_blank(uint16_t c)
{
    if (c == 0xF81F) {
        return true;
    }
    int r  = (c >> 11) & 0x1F, g  = (c >> 5) & 0x3F, b  = c & 0x1F;
    int r0 = (UI_COLOR_BG >> 11) & 0x1F, g0 = (UI_COLOR_BG >> 5) & 0x3F,
        b0 = UI_COLOR_BG & 0x1F;
    return (abs(r - r0) <= 2) && (abs(g - g0) <= 2) && (abs(b - b0) <= 2);
}

/** 按行块读：每次最�?WB_CHUNK_ROWS 行，读满返回 true */
#define WB_CHUNK_ROWS   8

static bool wb_read_rows(FILE *f, uint16_t w, int y0, int rows, uint8_t *buf)
{
    if (fseek(f, 12L + (long)y0 * w * 2, SEEK_SET) != 0) {
        return false;
    }
    size_t want = (size_t)rows * w * 2;
    return fread(buf, 1, want, f) == want;
}

/**
 * 读大图标 �?裁包围盒 �?等比例缩�?20x15；成功返�?true
 *
 * **不整图缓�?*：整�?170x320x2 = 106KB，这块板�?PSRAM 没挂上，内部 RAM
 * 拿不出这么大一块连续空间。改成按 8 行一块流式读两遍（第一遍找包围盒，
 * 第二遍把每个内容像素累加到对应的目标格），峰值内存只有几 KB�? */
static bool wifi_badge_load_icon(const char *path)
{
    s_wb_ic_state = 2;
    s_wb_ic_try_ms = (uint32_t)(esp_timer_get_time() / 1000);

    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return false;
    }

    uint8_t hdr[12] = {0};
    bool ok = (fread(hdr, 1, sizeof(hdr), f) == sizeof(hdr))
              && memcmp(hdr, "IMG1", 4) == 0;
    uint16_t w = 0, h = 0;
    if (ok) {
        w = (uint16_t)(hdr[4] | (hdr[5] << 8));
        h = (uint16_t)(hdr[6] | (hdr[7] << 8));
        ok = (hdr[8] == 2 && w > 0 && h > 0 && w <= 320 && h <= 320);
    }
    if (!ok) {
        fclose(f);
        return false;
    }

    uint8_t *buf = malloc((size_t)WB_CHUNK_ROWS * w * 2);
    if (buf == NULL) {
        fclose(f);
        return false;
    }

    /* ---- 第一遍：找内容包围盒 ---- */
    int bx1 = w, by1 = h, bx2 = -1, by2 = -1;
    for (int y0 = 0; y0 < h; y0 += WB_CHUNK_ROWS) {
        int rows = (h - y0 < WB_CHUNK_ROWS) ? (h - y0) : WB_CHUNK_ROWS;
        if (!wb_read_rows(f, w, y0, rows, buf)) {
            free(buf);
            fclose(f);
            return false;
        }
        for (int r = 0; r < rows; r++) {
            const uint8_t *row = buf + (size_t)r * w * 2;
            for (int x = 0; x < w; x++) {
                uint16_t c = (uint16_t)((row[x * 2] << 8) | row[x * 2 + 1]);
                if (wb_blank(c)) continue;
                if (x < bx1) bx1 = x;
                if (x > bx2) bx2 = x;
                if (y0 + r < by1) by1 = y0 + r;
                if (y0 + r > by2) by2 = y0 + r;
            }
        }
    }
    if (bx2 < bx1 || by2 < by1) {
        free(buf);                  /* 图里全是底色，缩小了也是空的 */
        fclose(f);
        return false;
    }

    int bw = bx2 - bx1 + 1;
    int bh = by2 - by1 + 1;

    /* 等比例塞�?20x15（先按宽度算，太高就改按高度算） */
    int tw = WB_W;
    int th = (bh * WB_W) / bw;
    if (th > WB_H) {
        th = WB_H;
        tw = (bw * WB_H) / bh;
    }
    if (tw < 1) tw = 1;
    if (th < 1) th = 1;

    /* ---- 第二遍：每个内容像素累加到它落到的那一�?---- */
    static uint32_t rs[WB_MAX_CELLS], gs[WB_MAX_CELLS], bs[WB_MAX_CELLS];
    static uint16_t ink[WB_MAX_CELLS], total[WB_MAX_CELLS];
    memset(rs, 0, sizeof(rs));
    memset(gs, 0, sizeof(gs));
    memset(bs, 0, sizeof(bs));
    memset(ink, 0, sizeof(ink));
    memset(total, 0, sizeof(total));

    for (int y0 = by1; y0 <= by2; y0 += WB_CHUNK_ROWS) {
        int rows = (by2 - y0 + 1 < WB_CHUNK_ROWS) ? (by2 - y0 + 1) : WB_CHUNK_ROWS;
        if (!wb_read_rows(f, w, y0, rows, buf)) {
            free(buf);
            fclose(f);
            return false;
        }
        for (int r = 0; r < rows; r++) {
            int sy = y0 + r;
            int ty = ((sy - by1) * th) / bh;
            if (ty >= th) ty = th - 1;
            const uint8_t *row = buf + (size_t)r * w * 2;
            for (int sx = bx1; sx <= bx2; sx++) {
                int tx = ((sx - bx1) * tw) / bw;
                if (tx >= tw) tx = tw - 1;
                size_t o = (size_t)ty * WB_W + tx;
                total[o]++;
                uint16_t c = (uint16_t)((row[sx * 2] << 8) | row[sx * 2 + 1]);
                if (wb_blank(c)) continue;
                rs[o] += (c >> 11) & 0x1F;
                gs[o] += (c >> 5) & 0x3F;
                bs[o] += c & 0x1F;
                ink[o]++;
            }
        }
    }
    free(buf);
    fclose(f);

    for (int ty = 0; ty < th; ty++) {
        for (int tx = 0; tx < tw; tx++) {
            size_t o = (size_t)ty * WB_W + tx;
            /* 格内至少 1/3 有内容才算实心：细笔画缩小后不会整根消失 */
            if (ink[o] == 0 || ink[o] * 3 < total[o]) {
                s_wb_ic_mask[o] = 0;
                continue;
            }
            s_wb_ic_mask[o] = 1;
            s_wb_ic_px[o] = (uint16_t)(((rs[o] / ink[o]) << 11) |
                                       ((gs[o] / ink[o]) << 5) |
                                       (bs[o] / ink[o]));
        }
    }

    s_wb_ic_w = (uint8_t)tw;
    s_wb_ic_h = (uint8_t)th;
    s_wb_ic_state = 1;
    ESP_LOGI(TAG, "WiFi 图标：%s %ux%u -> %dx%d（框 %d,%d %dx%d）",
             path, w, h, tw, th, bx1, by1, bw, bh);
    return true;
}

/**
 * 直接加载小状态图标（WiFi 24x24 / BT 20x20）：
 *  不做包围盒检测 / 裁切缩放——Python 脚本已经按目标尺寸输出了。
 *  透明像素 = 0xF81F（品红 key），mask 置 0。
 *
 *  stride = 目标缓冲区的行宽（px_out / mask_out 每行多少格），
 *  必须和绘制时用的行宽一致。WiFi 用 SB_ICON_W，BT 也用 SB_ICON_W
 *  （BT 图只有 20 宽，放在 24 宽的格子里，右侧 4 格空着）。
 *  以前这里按图本身的宽度 w 写、绘制却按 SB_ICON_W 读，
 *  20x20 的蓝牙图就被斜着错位，屏上成了雪花——这就是那个 bug。
 */
static bool load_small_icon(const char *path,
                            uint16_t *px_out, uint8_t *mask_out,
                            uint8_t stride, uint8_t rows,
                            uint8_t *w_out, uint8_t *h_out)
{
    FILE *f = fopen(path, "rb");
    if (f == NULL) return false;

    uint8_t hdr[12] = {0};
    bool ok = (fread(hdr, 1, sizeof(hdr), f) == sizeof(hdr))
              && memcmp(hdr, "IMG1", 4) == 0;
    uint16_t w = 0, h = 0;
    if (ok) {
        w = (uint16_t)(hdr[4] | (hdr[5] << 8));
        h = (uint16_t)(hdr[6] | (hdr[7] << 8));
        ok = (hdr[8] == 2 && w > 0 && h > 0 && w <= stride && h <= rows);
    }
    if (!ok) {
        fclose(f);
        return false;
    }

    uint8_t *buf = malloc((size_t)w * h * 2);
    if (buf == NULL) { fclose(f); return false; }
    ok = (fread(buf, 1, (size_t)w * h * 2, f) == (size_t)w * h * 2);
    fclose(f);
    if (!ok) { free(buf); return false; }

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            size_t i = (size_t)(y * w + x) * 2;
            size_t o = (size_t)y * stride + x;
            uint16_t c = (uint16_t)((buf[i] << 8) | buf[i + 1]);
            px_out[o] = c;
            mask_out[o] = (c == 0xF81F) ? 0 : 1;
        }
    }
    free(buf);
    *w_out = (uint8_t)w;
    *h_out = (uint8_t)h;
    return true;
}

static void wifi_small_load(int kind)
{
    const char *path = NULL;
    switch (kind) {
        case 1: path = WIFI_ICON_CLOSE; break;
        case 2: path = WIFI_ICON_UNCONNECT; break;
        case 3: path = WIFI_ICON_CONNECT; break;
        default: path = NULL; break;
    }
    if (path == NULL) { s_wb_sb_state = 2; return; }
    uint8_t tmp_w = 0, tmp_h = 0;
    s_wb_sb_state = load_small_icon(path, s_wb_sb_px, s_wb_sb_mask,
                                     SB_ICON_W, SB_ICON_H,
                                     &tmp_w, &tmp_h) ? 1 : 2;
    if (s_wb_sb_state == 1) { s_wb_ic_w = tmp_w; s_wb_ic_h = tmp_h; }
    s_wb_sb_try_ms = (uint32_t)(esp_timer_get_time() / 1000);
}

static void bt_small_load(int kind)
{
    const char *path = NULL;
    switch (kind) {
        case 1: path = BT_ICON_CLOSE; break;
        case 2: path = BT_ICON_UNCONNECT; break;
        case 3: path = BT_ICON_CONNECT; break;
        default: path = NULL; break;
    }
    if (path == NULL) { s_bt_sb_state = 2; return; }
    uint8_t tmp_w = 0, tmp_h = 0;
    s_bt_sb_state = load_small_icon(path, s_bt_sb_px, s_bt_sb_mask,
                                     SB_ICON_W, SB_ICON_H,
                                     &tmp_w, &tmp_h) ? 1 : 2;
    (void)tmp_w; (void)tmp_h;
    s_bt_sb_try_ms = (uint32_t)(esp_timer_get_time() / 1000);
}

static void nrf_small_load(int kind)
{
    const char *path = (kind == 2) ? NRF_ICON_ON : NRF_ICON_OFF;
    uint8_t tmp_w = 0, tmp_h = 0;
    s_nrf_state = load_small_icon(path, s_nrf_px, s_nrf_mask,
                                   SB_ICON_W, SB_ICON_H,
                                   &tmp_w, &tmp_h) ? 1 : 2;
    s_nrf_try_ms = (uint32_t)(esp_timer_get_time() / 1000);
    ESP_LOGD(TAG, "NRF icon load: kind=%d state=%d w=%d h=%d",
             kind, s_nrf_state, tmp_w, tmp_h);
}

/* ---------------- 电池图标：batt.img 缩略到 40x24 ----------------
 * 电池 PNG 是白色线框（内部透明），缩成 40x24 后贴到右上角；
 * 电压文字画在图标左侧、电量条画在图标下方，均不与白色线框重叠。
 * 读不到 batt.img 时退回一个细线框，保证界面仍可用。 */
#define BAT_ICON_PATH       "/sdcard/assets/icons/batt.img"
#define BAT_ICON_RETRY_MS   10000

static uint16_t s_bat_ic_px[ST_BAT_ICON_W * ST_BAT_ICON_H];
static uint8_t  s_bat_ic_mask[ST_BAT_ICON_W * ST_BAT_ICON_H];
static uint8_t  s_bat_ic_w, s_bat_ic_h;
static int8_t   s_bat_ic_state = 0;     /* 0 没试过 / 1 可用 / 2 失败 */
static uint32_t s_bat_ic_try_ms;

static void battery_badge_load(void)
{
    s_bat_ic_state = 2;

    FILE *f = fopen(BAT_ICON_PATH, "rb");
    if (f == NULL) {
        return;
    }

    uint8_t hdr[12] = {0};
    uint16_t w = 0, h = 0;
    bool ok = (fread(hdr, 1, sizeof(hdr), f) == sizeof(hdr))
              && (memcmp(hdr, "IMG1", 4) == 0);
    if (ok) {
        w = (uint16_t)(hdr[4] | (hdr[5] << 8));
        h = (uint16_t)(hdr[6] | (hdr[7] << 8));
        ok = (hdr[8] == 2 && w > 0 && h > 0
              && w <= tft_width() && h <= tft_height());
    }
    if (!ok) {
        fclose(f);
        return;
    }

    uint8_t *buf = malloc((size_t)WB_CHUNK_ROWS * w * 2);
    if (buf == NULL) {
        fclose(f);
        return;
    }

    /* 第一遍：找内容包围盒 */
    int bx1 = w, bx2 = -1, by1 = h, by2 = -1;
    for (int y0 = 0; y0 < h; y0 += WB_CHUNK_ROWS) {
        int rows = (h - y0 < WB_CHUNK_ROWS) ? (h - y0) : WB_CHUNK_ROWS;
        if (!wb_read_rows(f, w, y0, rows, buf)) {
            free(buf);
            fclose(f);
            return;
        }
        for (int r = 0; r < rows; r++) {
            const uint8_t *row = buf + (size_t)r * w * 2;
            for (int x = 0; x < w; x++) {
                uint16_t c = (uint16_t)((row[x * 2] << 8) | row[x * 2 + 1]);
                if (wb_blank(c)) continue;
                if (x < bx1) bx1 = x;
                if (x > bx2) bx2 = x;
                if (y0 + r < by1) by1 = y0 + r;
                if (y0 + r > by2) by2 = y0 + r;
            }
        }
    }
    if (bx2 < bx1 || by2 < by1) {
        free(buf);
        fclose(f);
        return;
    }

    int bw = bx2 - bx1 + 1;
    int bh = by2 - by1 + 1;
    int tw = ST_BAT_ICON_W;
    int th = (bh * ST_BAT_ICON_W) / bw;
    if (th > ST_BAT_ICON_H) {
        th = ST_BAT_ICON_H;
        tw = (bw * ST_BAT_ICON_H) / bh;
    }
    if (tw < 1) tw = 1;
    if (th < 1) th = 1;

    /* 第二遍：最近邻采样，每目标行只读一次源行 */
    static uint8_t rowbuf[170 * 2];
    memset(s_bat_ic_mask, 0, sizeof(s_bat_ic_mask));
    for (int ty = 0; ty < th; ty++) {
        int sy = by1 + (int)(((long)(ty * 2 + 1) * bh) / (2 * th));
        if (sy > by2) sy = by2;
        if (fseek(f, 12L + (long)sy * w * 2, SEEK_SET) != 0 ||
            fread(rowbuf, 1, (size_t)w * 2, f) != (size_t)w * 2) {
            free(buf);
            fclose(f);
            return;
        }
        for (int tx = 0; tx < tw; tx++) {
            int sx = bx1 + (int)(((long)(tx * 2 + 1) * bw) / (2 * tw));
            if (sx > bx2) sx = bx2;
            uint16_t c = (uint16_t)((rowbuf[sx * 2] << 8) | rowbuf[sx * 2 + 1]);
            if (wb_blank(c)) continue;
            size_t o = (size_t)ty * ST_BAT_ICON_W + tx;
            s_bat_ic_mask[o] = 1;
            s_bat_ic_px[o] = c;
        }
    }

    free(buf);
    fclose(f);

    s_bat_ic_w = (uint8_t)tw;
    s_bat_ic_h = (uint8_t)th;
    s_bat_ic_state = 1;
    ESP_LOGI(TAG, "电池图标：%s -> %dx%d（内容 %dx%d）",
             BAT_ICON_PATH, tw, th, bw, bh);
}

/** 画电池图标；tint != 0 且正在充电时，白色部分有一段从左到右扫过变色 */
static void battery_badge_draw_tint(uint16_t tint)
{
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_bat_ic_state != 1 &&
        (s_bat_ic_state == 0 || (uint32_t)(now - s_bat_ic_try_ms) > BAT_ICON_RETRY_MS)) {
        s_bat_ic_try_ms = now;
        battery_badge_load();
    }

    if (s_bat_ic_state == 1) {
        uint16_t ox = (uint16_t)(ST_BAT_ICON_X + (ST_BAT_ICON_W - s_bat_ic_w) / 2);
        uint16_t oy = (uint16_t)(ST_BAT_ICON_Y + (ST_BAT_ICON_H - s_bat_ic_h) / 2);

        /* 充电扫光：12px 宽的色带从左到右移动，走过去后白色恢复 */
        int sweep_w = 12;
        int span = (int)s_bat_ic_w + sweep_w;
        int sx = (int)((now / 30) % (uint32_t)span) - sweep_w;
        bool animate = (tint != 0) && s_charging;

        /* 成功加载后先擦框，避免上一帧残留 */
        tft_fill_rect(ST_BAT_ICON_X, ST_BAT_ICON_Y,
                      (uint16_t)(ST_BAT_ICON_X + ST_BAT_ICON_W - 1),
                      (uint16_t)(ST_BAT_ICON_Y + ST_BAT_ICON_H - 1), UI_COLOR_BG);
        for (int ty = 0; ty < s_bat_ic_h; ty++) {
            for (int tx = 0; tx < s_bat_ic_w; tx++) {
                size_t o = (size_t)ty * ST_BAT_ICON_W + tx;
                if (s_bat_ic_mask[o] == 0) continue;
                uint16_t c = s_bat_ic_px[o];
                if (animate && tx >= sx && tx < sx + sweep_w) {
                    c = tint;
                }
                tft_draw_point((uint16_t)(ox + tx), (uint16_t)(oy + ty), c);
            }
        }
    } else {
        /* 没有 batt.img：细白线框 + 笔头，保证能看到电池轮廓 */
        tft_draw_rect(ST_BAT_ICON_X, ST_BAT_ICON_Y,
                      (uint16_t)(ST_BAT_ICON_X + ST_BAT_ICON_W - 1),
                      (uint16_t)(ST_BAT_ICON_Y + ST_BAT_ICON_H - 1), UI_COLOR_TEXT);
        tft_fill_rect((uint16_t)(ST_BAT_ICON_X + ST_BAT_ICON_W),
                      (uint16_t)(ST_BAT_ICON_Y + 7),
                      (uint16_t)(ST_BAT_ICON_X + ST_BAT_ICON_W + 2),
                      (uint16_t)(ST_BAT_ICON_Y + ST_BAT_ICON_H - 8), UI_COLOR_TEXT);
    }
}

static void battery_badge_draw(void)
{
    battery_badge_draw_tint(0);
}

/** 画一段上半圆（圆心为圆点位置，向上凸�?*/
static void wifi_arc(uint16_t cx, uint16_t cy, uint8_t r, uint16_t color)
{
    int rr = (int)r * (int)r;
    for (int dx = -(int)r; dx <= (int)r; dx++) {
        int q = rr - dx * dx;
        int yy = 0;
        while ((yy + 1) * (yy + 1) <= q) {
            yy++;
        }
        tft_draw_point((uint16_t)((int)cx + dx), (uint16_t)((int)cy - yy), color);
    }
}

/** 时间文字区（WiFi 图标右边那条）：x/y 都是闭区�?*/
static void wifi_time_rect(uint16_t *tx, uint16_t *ty, uint16_t *tw, uint16_t *th)
{
    /* 时间整行居中：擦除也按整行来，不受 WiFi 图标位置影响 */
    *tx = 0;
    *ty = WB_TIME_Y;
    *tw = tft_width();
    *th = 16;
}

/** 把时间按 "MM-DD HH:MM:SS" 写进 dst；系统时间无效返回 false。
 *  年也记录在 SD3078 里，但屏幕不显示年。 */
static bool wifi_time_str(char *dst, size_t n)
{
    struct tm tm;
    if (!sd3078_system_time_valid(&tm)) {
        return false;
    }
    snprintf(dst, n, "%02d-%02d %02d:%02d:%02d",
             tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    return true;
}

/** 擦掉时间文字区（图标右边整条），并把「当前显示」记成空 */
static void wifi_time_erase(void)
{
    if (!s_wb_time) {
        return;
    }
    uint16_t tx, ty, tw, th;
    wifi_time_rect(&tx, &ty, &tw, &th);
    if (tw == 0) {
        return;
    }
    tft_fill_rect(tx, ty, (uint16_t)(tx + tw - 1), (uint16_t)(ty + th - 1), UI_COLOR_BG);
    s_wb_time_shown[0] = '\0';
}

/** 画时间；时间永久显示，和 WiFi 连没连上无关 */
static void wifi_time_draw(void)
{
    if (!s_wb_time) {
        return;
    }
    wifi_time_erase();

    char buf[24];
    if (!wifi_time_str(buf, sizeof(buf))) {
        return;                 /* 连上了但还没对时完：先不显示 */
    }
    uint16_t tx, ty, tw, th;
    wifi_time_rect(&tx, &ty, &tw, &th);
    uint16_t w = font_text_width(buf, 16);
    if (w > tw) {
        return;                 /* 放不下就干脆不画，别画一�?*/
    }
    /* 整行居中，白色显眼 */
    font_draw_utf8((uint16_t)((tft_width() - w) / 2), ty, buf,
                   UI_COLOR_VALUE, UI_COLOR_BG, 16);
    snprintf(s_wb_time_shown, sizeof(s_wb_time_shown), "%s", buf);
}

/* ---- 第三行：位置（IP 定位�?---- */

/** 位置文字区（第三行整条，x/y 都是闭区间） */
static void wifi_loc_rect(uint16_t *tx, uint16_t *ty, uint16_t *tw, uint16_t *th)
{
    *tx = 4;
    *ty = WB_TEMP_Y;
    *tw = (uint16_t)(tft_width() > *tx + 2 ? tft_width() - *tx - 2 : 0);
    *th = 16;
}

/** 擦掉第三行，并把「当前显示」记成空 */
static void wifi_loc_erase(void)
{
    if (!s_wb_loc) {
        return;
    }
    uint16_t tx, ty, tw, th;
    wifi_loc_rect(&tx, &ty, &tw, &th);
    if (tw == 0) {
        return;
    }
    tft_fill_rect(tx, ty, (uint16_t)(tx + tw - 1), (uint16_t)(ty + th - 1), UI_COLOR_BG);
    s_wb_temp_shown[0] = '\0';      /* 整条都擦了，温度也得重画 */
}

/** 当前温度文本（"28.3C"）；没有 IMU 时返回空串 */
static void wifi_temp_text(char *buf, size_t n)
{
    attitude_snapshot_t snap;
    if (attitude_get(&snap)) {
        snprintf(buf, n, "%.1fC", snap.temp_c);
    } else {
        buf[0] = '\0';
    }
}

/** 右端要给温度留多少像素：实测文字宽度 + 6px 间隔 */
static uint16_t wifi_temp_reserve(void)
{
    char buf[16];
    wifi_temp_text(buf, sizeof(buf));
    if (buf[0] == '\0') {
        return WB_TEMP_MIN;
    }
    uint16_t w = (uint16_t)(font_text_width(buf, UI_F_H2) + 6);
    return (w < WB_TEMP_MIN) ? WB_TEMP_MIN : w;
}

/**
 * @brief 画第三行右端的 IMU 片上温度（如 "28.3C"）
 *
 * 地理位置显示已删除，第三行左边留空，只保留右端温度。
 *
 * @param force true = 不管变没变都重画（擦过整行之后必须用它）
 */
static void wifi_temp_draw(bool force)
{
    if (!s_wb_loc) {
        return;
    }

    char buf[16];
    wifi_temp_text(buf, sizeof(buf));

    if (!force && strcmp(buf, s_wb_temp_shown) == 0) {
        return;                     /* 内容没变，一个像素都不动 */
    }
    snprintf(s_wb_temp_shown, sizeof(s_wb_temp_shown), "%s", buf);

    uint16_t th      = 16;
    uint16_t ty      = WB_TEMP_Y;
    uint16_t reserve = wifi_temp_reserve();     /* 和城市名那边用的是同一个宽度 */
    uint16_t tx0     = (uint16_t)(tft_width() > reserve ? tft_width() - reserve : 0);
    tft_fill_rect(tx0, ty, (uint16_t)(tft_width() - 1), (uint16_t)(ty + th - 1),
                  UI_COLOR_BG);

    if (buf[0] == '\0') {
        return;                     /* 没有 IMU：右边留空 */
    }

    attitude_snapshot_t snap2;
    uint16_t w = font_text_width(buf, UI_F_H2);
    uint16_t tc = (attitude_get(&snap2)) ? temp_color(snap2.temp_c) : UI_COLOR_BAR_50;
    tft_show_string((uint16_t)(tft_width() - 4 - w), ty, buf,
                    tc, UI_COLOR_BG, UI_F_H2, 0);
}

/** 第三行只画右端温度；地理位置显示已删除 */
static void wifi_loc_draw(void)
{
    if (!s_wb_loc) {
        return;
    }
    wifi_loc_erase();
    wifi_temp_draw(true);
}

static void wifi_badge_draw(void)
{
    int code = wifi_badge_code();
    s_wb_st = (int8_t)code;
    if (!s_wb_show) return;

    uint16_t x = s_wb_x;
    uint16_t y = s_wb_y;

    tft_fill_rect(x, y, (uint16_t)(x + SB_ICON_W - 1), (uint16_t)(y + SB_ICON_H - 1), UI_COLOR_BG);
    wifi_time_draw();
    wifi_loc_draw();

    int want_sb = code + 1;
    if (s_wb_sb_state != 1 || s_wb_sb_kind != want_sb) {
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        bool stale = (s_wb_sb_state != 1) &&
                     (s_wb_sb_state == 0 ||
                      (uint32_t)(now - s_wb_sb_try_ms) > SB_ICON_RETRY_MS);
        bool kind_mismatch = (s_wb_sb_state == 1 && s_wb_sb_kind != want_sb);
        if (stale || kind_mismatch) {
            wifi_small_load(want_sb);
            if (s_wb_sb_state == 1) s_wb_sb_kind = (int8_t)want_sb;
        }
    }

    if (s_wb_sb_state == 1) {
        for (int ty = 0; ty < SB_ICON_H; ty++) {
            for (int tx = 0; tx < SB_ICON_W; tx++) {
                size_t o = (size_t)ty * SB_ICON_W + tx;
                if (s_wb_sb_mask[o] == 0) continue;
                tft_draw_point((uint16_t)(x + tx), (uint16_t)(y + ty), s_wb_sb_px[o]);
            }
        }
    } else if (code != 0) {
        int want = (code == 1) ? 2 : 1;
        if (s_wb_ic_state != 1 || s_wb_ic_kind != want) {
            uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
            bool stale = (s_wb_ic_state != 1) &&
                         (s_wb_ic_state == 0 ||
                          (uint32_t)(now - s_wb_ic_try_ms) > WB_ICON_RETRY_MS);
            bool kind_mismatch = (s_wb_ic_state == 1 && s_wb_ic_kind != want);
            if (stale || kind_mismatch) {
                s_wb_ic_kind = 0;
                wifi_badge_load_icon(want == 2 ? WB_ICON_NOWIFI : WB_ICON_PATH);
                if (s_wb_ic_state == 1) s_wb_ic_kind = (int8_t)want;
            }
        }

        bool used_image = (s_wb_ic_state == 1);
        if (used_image) {
            uint16_t ox = (uint16_t)(x + (SB_ICON_W - s_wb_ic_w) / 2);
            uint16_t oy = (uint16_t)(y + (SB_ICON_H - s_wb_ic_h) / 2);
            for (int ty = 0; ty < s_wb_ic_h; ty++) {
                for (int tx = 0; tx < s_wb_ic_w; tx++) {
                    size_t o = (size_t)ty * WB_W + tx;
                    if (s_wb_ic_mask[o] == 0) continue;
                    tft_draw_point((uint16_t)(ox + tx), (uint16_t)(oy + ty), s_wb_ic_px[o]);
                }
            }
        } else {
            uint16_t cx = (uint16_t)(x + SB_ICON_W / 2);
            uint16_t cy = (uint16_t)(y + SB_ICON_H - 2);
            uint16_t fg = (code == 2) ? UI_COLOR_VALUE : UI_COLOR_TEXT;
            wifi_arc(cx, cy, 3, fg);
            wifi_arc(cx, cy, 6, fg);
            wifi_arc(cx, cy, 9, fg);
            tft_fill_circle(cx, cy, 1, fg);
            if (code == 1) {
                tft_draw_line((uint16_t)(x + 1), (uint16_t)(y + SB_ICON_H - 1),
                              (uint16_t)(x + SB_ICON_W - 2), (uint16_t)(y + 1), UI_COLOR_BAR_100);
            }
        }
    }
}

static void bt_badge_draw(void)
{
    int code = bt_badge_code();
    s_bt_st = (int8_t)code;
    if (!s_bt_show) return;

    uint16_t x = s_bt_x;
    uint16_t y = s_bt_y;

    tft_fill_rect(x, y, (uint16_t)(x + BT_ICON_W - 1), (uint16_t)(y + BT_ICON_H - 1), UI_COLOR_BG);

    int want_sb = code + 1;
    if (s_bt_sb_state != 1 || s_bt_sb_kind != want_sb) {
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        bool stale = (s_bt_sb_state != 1) &&
                     (s_bt_sb_state == 0 ||
                      (uint32_t)(now - s_bt_sb_try_ms) > SB_ICON_RETRY_MS);
        bool kind_mismatch = (s_bt_sb_state == 1 && s_bt_sb_kind != want_sb);
        if (stale || kind_mismatch) {
            bt_small_load(want_sb);
            if (s_bt_sb_state == 1) s_bt_sb_kind = (int8_t)want_sb;
        }
    }

    if (s_bt_sb_state == 1) {
        for (int ty = 0; ty < BT_ICON_H; ty++) {
            for (int tx = 0; tx < BT_ICON_W; tx++) {
                size_t o = (size_t)ty * SB_ICON_W + tx;
                if (s_bt_sb_mask[o] == 0) continue;
                tft_draw_point((uint16_t)(x + tx), (uint16_t)(y + ty), s_bt_sb_px[o]);
            }
        }
    }
}

static void bt_badge_sync(void)
{
    int code = bt_badge_code();
    if ((int8_t)code != s_bt_st) {
        bt_badge_draw();
    }
}

static int nrf_badge_code(void)
{
    nrf_rc_reply_t rp;
    if (nrf_rc_last_reply(&rp)) return 2;
    return 1;
}

static void nrf_badge_draw(void)
{
    int code = nrf_badge_code();
    s_nrf_st = (int8_t)code;
    if (!s_nrf_show) return;

    uint16_t x = s_nrf_x;
    uint16_t y = s_nrf_y;

    tft_fill_rect(x, y, (uint16_t)(x + SB_ICON_W - 1),
                  (uint16_t)(y + SB_ICON_H - 1), UI_COLOR_BG);

    int want_sb = code;
    if (s_nrf_state != 1 || s_nrf_kind != want_sb) {
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        bool stale = (s_nrf_state != 1) &&
                     (s_nrf_state == 0 ||
                      (uint32_t)(now - s_nrf_try_ms) > SB_ICON_RETRY_MS);
        bool kind_mismatch = (s_nrf_state == 1 && s_nrf_kind != want_sb);
        if (stale || kind_mismatch) {
            nrf_small_load(want_sb);
            if (s_nrf_state == 1) s_nrf_kind = (int8_t)want_sb;
        }
    }

    if (s_nrf_state == 1) {
        for (int ty = 0; ty < SB_ICON_H; ty++) {
            for (int tx = 0; tx < SB_ICON_W; tx++) {
                size_t o = (size_t)ty * SB_ICON_W + tx;
                if (s_nrf_mask[o] == 0) continue;
                tft_draw_point((uint16_t)(x + tx), (uint16_t)(y + ty), s_nrf_px[o]);
            }
        }
    }
}

static void nrf_badge_sync(void)
{
    if (!s_nrf_show) return;
    int code = nrf_badge_code();
    if ((int8_t)code != s_nrf_st) {
        nrf_badge_draw();
    }
}

/** 状态没变就不重画；时间精确到秒，所以每帧比对一次字符串 */
static void wifi_badge_sync(void)
{
    /* 不管显示不显示，都让 wifi 模块把 SNTP 的收尾做掉 */
    wifi_link_clock_poll();

    int code = wifi_badge_code();
    if ((int8_t)code != s_wb_st) {
        wifi_badge_draw();
        return;
    }

    /* 第三行右端的温度跟 WiFi 没关系，没开 WiFi 也要刷新 */
    if (s_wb_show && s_wb_loc) {
        wifi_temp_draw(false);
    }

    if (!s_wb_show || !s_wb_time) {
        return;
    }

    /* 时间永久显示：来源是开机时 SD3078 设好的系统时钟，每秒更新 */
    char cur[24];
    if (!wifi_time_str(cur, sizeof(cur))) {
        if (s_wb_time_shown[0] != '\0') {
            wifi_time_erase();
        }
        return;
    }
    if (strcmp(cur, s_wb_time_shown) != 0) {
        wifi_time_draw();
    }

    bt_badge_sync();
}

/**
 * @brief 页面整屏重画时调用：定好图标位置并立刻画一次
 * @param loc 这块页面上有没有第三行空地放温度（目前只有 HOME 有）
 */
static void wifi_badge_place(uint16_t x, uint16_t y, bool loc)
{
    s_wb_x = x;
    s_wb_y = y;
    s_wb_show = true;
    s_wb_time_shown[0] = '\0';
    s_wb_temp_shown[0] = '\0';
    /* 顶栏第二行右半边留给时间：只有图标贴左边放时才有这条空间�?     * 2.4G 页图标在 x=33，右边全是顶部圆，不放时间�?*/
    s_wb_time = (x <= 4);
    s_wb_loc = loc && s_wb_time;

    s_bt_x = (uint16_t)(x + SB_ICON_W + SB_GAP);
    s_bt_y = (uint16_t)(y + (SB_ICON_H - BT_ICON_H) / 2);
    s_bt_show = true;
    s_bt_st = -1;
    s_bt_sb_state = 0;
    s_bt_sb_kind = 0;

    wifi_badge_draw();
    bt_badge_draw();
}

static void draw_static(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    /* ---- 顶部状态栏：电池图标在右上，NRF 遥控页不再显示版本号+开机次�?---- */
    draw_top_status(false);

    /* NRF 遥控页不再显示 WiFi 图标；s_wb_show 置 false 让 wifi_badge_sync 也跳过 */
    s_wb_show = false;
    s_bt_show = false;
    tft_fill_rect(s_wb_x, s_wb_y, (uint16_t)(s_wb_x + SB_ICON_W - 1),
                  (uint16_t)(s_wb_y + SB_ICON_H - 1), UI_COLOR_BG);
    tft_fill_rect(s_bt_x, s_bt_y, (uint16_t)(s_bt_x + SB_ICON_W - 1),
                  (uint16_t)(s_bt_y + SB_ICON_H - 1), UI_COLOR_BG);
    s_wb_time = false;
    s_wb_loc  = false;

    s_nrf_x = 2;
    s_nrf_y = 4;
    s_nrf_show = true;
    s_nrf_st = -1;
    s_nrf_state = 0;
    s_nrf_kind = 0;
    nrf_badge_draw();

    /* ---- 顶部四个按钮：白色描边 ---- */
    for (int i = 0; i < 4; i++) {
        tft_draw_circle(s_top_x[i], TOP_Y, TOP_R, UI_COLOR_VALUE);
    }

    /* ---- 两个滑块：只有轨道，数值由 update_sliders 画在下方 ---- */
    for (int i = 0; i < 2; i++) {
        uint16_t x1 = s_sl_x[i];
        uint16_t x2 = (uint16_t)(x1 + SL_W - 1);
        tft_fill_rect((uint16_t)(x1 + 1), (uint16_t)(SL_Y1 + 1),
                      (uint16_t)(x2 - 1), (uint16_t)(SL_Y2 - 1), UI_COLOR_PANEL);
        tft_draw_rect(x1, SL_Y1, x2, SL_Y2, UI_COLOR_FRAME);
    }

    /* ---- 四个拨杆：外�?+ 中间分隔�?---- */
    uint16_t lv_mid = (uint16_t)((LV_Y1 + LV_Y2) / 2);
    for (int i = 0; i < 4; i++) {
        uint16_t x1 = s_lv_x[i];
        uint16_t x2 = (uint16_t)(x1 + LV_W - 1);
        tft_fill_rect((uint16_t)(x1 + 1), (uint16_t)(LV_Y1 + 1),
                      (uint16_t)(x2 - 1), (uint16_t)(LV_Y2 - 1), UI_COLOR_PANEL);
        tft_draw_rect(x1, LV_Y1, x2, LV_Y2, UI_COLOR_FRAME);
        tft_draw_line(x1, lv_mid, x2, lv_mid, UI_COLOR_FRAME);
    }

    /* ---- 两个摇杆：空心方�?+ 十字�?---- */
    for (int i = 0; i < 2; i++) {
        uint16_t x1 = s_js_x[i];
        uint16_t x2 = (uint16_t)(x1 + JS_SIZE - 1);
        uint16_t y2 = (uint16_t)(JS_Y1 + JS_SIZE - 1);
        uint16_t cx = (uint16_t)(x1 + JS_SIZE / 2);
        uint16_t cy = (uint16_t)(JS_Y1 + JS_SIZE / 2);

        tft_fill_rect((uint16_t)(x1 + 1), (uint16_t)(JS_Y1 + 1),
                      (uint16_t)(x2 - 1), (uint16_t)(y2 - 1), UI_COLOR_PANEL);
        tft_draw_rect(x1, (uint16_t)JS_Y1, x2, y2, UI_COLOR_JOY_FRAME);
        tft_draw_line((uint16_t)(x1 + 4), cy, (uint16_t)(x2 - 4), cy, UI_COLOR_JOY_CROSS);
        tft_draw_line(cx, (uint16_t)(JS_Y1 + 4), cx, (uint16_t)(y2 - 4), UI_COLOR_JOY_CROSS);
    }

    /* ---- 八个实体按键：左右两个十字，�?4 个空心圆 ---- */
    for (int i = 0; i < 8; i++) {
        tft_draw_circle(s_key_slot[i].x, s_key_slot[i].y, KEY_R, UI_COLOR_IDLE);
    }

    /* ---- 底部按住时长进度条：底槽 + 边框 ---- */
    draw_bar_frame();
}

/* ================================================================
 *  动态元�? * ================================================================ */

static void update_top(const bool pressed[4])
{
    for (int i = 0; i < 4; i++) {
        if (pressed[i] == s_cache.top[i]) {
            continue;
        }
        s_cache.top[i] = pressed[i];
        /* 只填内圈（半径-2），外圈描边保留白色 */
        uint16_t color;
        if (pressed[i]) {
            /* 最左(0)和最右(3)按下=红色，中间两个(1,2)按下=蓝色 */
            color = (i == 0 || i == 3) ? UI_COLOR_KEY_PRESS : UI_COLOR_SLIDER_0;
        } else {
            color = UI_COLOR_BG;   /* 松开=挖空 */
        }
        tft_fill_circle(s_top_x[i], TOP_Y, (uint8_t)(TOP_R - 2), color);
    }
}

static void update_sliders(const uint16_t pct[2])
{
    for (int i = 0; i < 2; i++) {
        if (pct[i] == s_cache.slider[i]) {
            continue;
        }
        s_cache.slider[i] = pct[i];

        uint16_t x1 = (uint16_t)(s_sl_x[i] + 2);
        uint16_t x2 = (uint16_t)(s_sl_x[i] + SL_W - 3);
        uint16_t y1 = (uint16_t)(SL_Y1 + 2);
        uint16_t y2 = (uint16_t)(SL_Y2 - 2);

        /* 先清轨道，再画彩色填充部�?*/
        tft_fill_rect(x1, y1, x2, y2, UI_COLOR_PANEL);
        uint16_t filled = (uint16_t)((x2 - x1 + 1) * pct[i] / 100);
        if (filled > 0) {
            tft_fill_rect(x1, y1, (uint16_t)(x1 + filled - 1), y2, level_color(pct[i]));
        }

        /* 轨道下方显示数�?*/
        char buf[8];
        snprintf(buf, sizeof(buf), "%u", (unsigned)pct[i]);
        draw_value_center((uint16_t)(s_sl_x[i] + SL_W / 2), SL_VAL_Y, 26, buf);
    }
}

static void update_levers(const bool up[4])
{
    uint16_t mid = (uint16_t)((LV_Y1 + LV_Y2) / 2);

    for (int i = 0; i < 4; i++) {
        if (up[i] == s_cache.lever[i]) {
            continue;
        }
        s_cache.lever[i] = up[i];

        uint16_t x1 = (uint16_t)(s_lv_x[i] + 2);
        uint16_t x2 = (uint16_t)(s_lv_x[i] + LV_W - 3);

        /* 上半实心 = 向上；下半实�?= 向下；另一半恢复底�?*/
        tft_fill_rect(x1, (uint16_t)(LV_Y1 + 2), x2, (uint16_t)(mid - 2),
                      up[i] ? UI_COLOR_LEVER_UP : UI_COLOR_PANEL);
        tft_fill_rect(x1, (uint16_t)(mid + 2), x2, (uint16_t)(LV_Y2 - 2),
                      up[i] ? UI_COLOR_PANEL : UI_COLOR_LEVER_DOWN);
    }
}

static void update_joysticks(const int16_t pos[2][2])
{
    for (int i = 0; i < 2; i++) {
        int16_t x = pos[i][0];
        int16_t y = pos[i][1];
        if (x == s_cache.knob[i][0] && y == s_cache.knob[i][1]) {
            continue;
        }
        s_cache.knob[i][0] = x;
        s_cache.knob[i][1] = y;

        uint16_t x1 = s_js_x[i];
        uint16_t y2 = (uint16_t)(JS_Y1 + JS_SIZE - 1);
        uint16_t cx = (uint16_t)(x1 + JS_SIZE / 2);
        uint16_t cy = (uint16_t)(JS_Y1 + JS_SIZE / 2);

        /* 清内�?�?重画十字�?�?画旋�?*/
        tft_fill_rect((uint16_t)(x1 + 1), (uint16_t)(JS_Y1 + 1),
                      (uint16_t)(x1 + JS_SIZE - 2), (uint16_t)(y2 - 1), UI_COLOR_PANEL);
        tft_draw_line((uint16_t)(x1 + 4), cy, (uint16_t)(x1 + JS_SIZE - 5), cy, UI_COLOR_JOY_CROSS);
        tft_draw_line(cx, (uint16_t)(JS_Y1 + 4), cx, (uint16_t)(y2 - 4), UI_COLOR_JOY_CROSS);
        tft_fill_circle((uint16_t)x, (uint16_t)y, JS_KNOB_R, UI_COLOR_KNOB);
    }
}

/** 摇杆数值上次显示值，0xFF = 还没画过 */
static uint8_t s_joy_x[2] = { 0xFF, 0xFF };
static uint8_t s_joy_y[2] = { 0xFF, 0xFF };

/**
 * 摇杆数值：
 *   X（横向轴）显示在摇杆框上方，横排�? *   Y（竖向轴）显示在框外侧（左摇杆在左边、右摇杆在右边），每个数字一行竖排�? */
static void update_joy_text(const uint16_t pct[2][2])
{
    for (int i = 0; i < 2; i++) {
        char buf[8];

        if ((uint8_t)pct[i][0] != s_joy_x[i]) {
            s_joy_x[i] = (uint8_t)pct[i][0];
            snprintf(buf, sizeof(buf), "%u", (unsigned)pct[i][0]);
            draw_value_center((uint16_t)(s_js_x[i] + JS_SIZE / 2), JS_XTEXT_Y, 28, buf);
        }

        if ((uint8_t)pct[i][1] != s_joy_y[i]) {
            s_joy_y[i] = (uint8_t)pct[i][1];
            snprintf(buf, sizeof(buf), "%u", (unsigned)pct[i][1]);
            uint16_t col_x = (i == 0) ? (uint16_t)(s_js_x[0] - 8)
                                      : (uint16_t)(s_js_x[1] + JS_SIZE + 2);
            draw_value_column(col_x, (uint16_t)(JS_Y1 + JS_SIZE / 2), buf);
        }
    }
}

/** 电池电压（mV）：单节锂电经两�?100k 分压，ADC 读到的是一�?*/
static uint16_t read_battery_mv(void)
{
    static uint16_t s_last_mv = 0;
    int raw = adc_avg(ADC1_CH_BATTERY);
    if (raw < 0) {
        /* ADC 偶发读失败：返回上一次有效电压，不能返回 0 ——
         * 0mV 会被 battery_color() 判成红色，100% 显示时闪一下红就是这个原因。 */
        return s_last_mv ? s_last_mv : 3500;
    }
    uint32_t mv = (uint32_t)raw * BAT_ADC_MV_MAX * BAT_DIVIDER / 4095;
    mv = mv * BAT_CAL_GAIN / 1000 + BAT_CAL_OFFSET_MV;
    if (mv < 1000 || mv > 6000) {
        /* 明显异常（尖峰/掉地）也丢弃，避免闪色 */
        return s_last_mv ? s_last_mv : 3500;
    }
    s_last_mv = (uint16_t)mv;
    return (uint16_t)mv;
}

/* ---- Charging detect (VBUS 5V): poll once per second ----
 * usb_detect_is_plugged() pulls GPIO17 low for 1ms to reset the thyristor,
 * about 1.3ms per call, so do NOT call it every frame. When the state
 * changes the battery cache is invalidated to force a redraw. */
static bool    s_chg_last = false;
static uint8_t s_chg_same = 0;
static int64_t s_chg_poll_us = 0;

static void battery_charge_poll(void)
{
    int64_t now = esp_timer_get_time();
    if (s_chg_poll_us != 0 && now - s_chg_poll_us < 1000000) {
        return;
    }
    s_chg_poll_us = now;
    bool charging = usb_detect_is_plugged();

    /* 可控硅检测偶发翻转：连续 2 次读数一致才认，避免反复重建放电会话 */
    if (charging == s_chg_last) {
        if (s_chg_same < 2) s_chg_same++;
    } else {
        s_chg_last = charging;
        s_chg_same = 0;
    }
    if (s_chg_same >= 1 && charging != s_charging) {
        s_charging = charging;
        s_bat_mv = 0xFFFF;      /* redraw even if mV unchanged: bolt on/off */
        ESP_LOGI(TAG, "charge detect: VBUS %s", charging ? "plugged" : "unplugged");
    }
}

/* Lightning bolt inside the battery box: 7 px wide, 16 px tall.
 * Drawn BEFORE the voltage text so the text stays on top (layer order:
 * voltage > battery frame > bolt). No flash storage needed. */
static void draw_charge_bolt(uint16_t x0, uint16_t y0)
{
    static const uint8_t rows[16][2] = {
        {4, 4}, {3, 4}, {3, 4}, {2, 4}, {2, 5}, {1, 5}, {0, 5}, {1, 4},
        {2, 3}, {2, 3}, {2, 3}, {1, 2}, {1, 2}, {0, 1}, {0, 1}, {0, 0},
    };
    for (uint8_t r = 0; r < 16; r++) {
        tft_fill_rect((uint16_t)(x0 + rows[r][0]), (uint16_t)(y0 + r),
                      (uint16_t)(x0 + rows[r][1]), (uint16_t)(y0 + r),
                      UI_COLOR_BATTERY_CHARGE);
    }
}

static void update_battery(uint16_t mv)
{
    /* 明显无效的电压（0/掉地）不参与显示：否则会画成 0% 红色闪一下 */
    if (mv < 1000 || mv > 6000) return;
    uint16_t shown = (uint16_t)(mv / 10 * 10);
    /* 不充电时走滞回：电压变化不超过 ±HYSTERESIS 就不重画。
     * 充电时每帧都要重画（滑动动画），充电状态切换由 battery_charge_poll()
     * 把 s_bat_mv 置 0xFFFF 强制刷新一次。 */
    if (!s_charging) {
        if (s_bat_mv != 0xFFFF) {
            int diff = (int)shown - (int)s_bat_mv;
            if (diff < 0) diff = -diff;
            if (diff <= UI_BATTERY_HYSTERESIS) return;
        }
    }
    s_bat_mv = shown;

    /* 低压报警（可配置）优先于电压渐变色 */
    uint16_t bcol = power_mgmt_is_low(shown, s_charging)
                        ? UI_COLOR_BATTERY_LOW
                        : battery_color(shown);

    /* 电池图标重画：充电时白色部分有一段从左到右扫过变色，循环往复；
     * 不充电时重画成纯白（顺便把上一帧的扫光颜色恢复）。
     * 原来的图标下方电量条已删除。 */
    battery_badge_draw_tint(s_charging ? bcol : 0);

    /* 图标内部透明框（写百分数）先擦干净 */
    tft_fill_rect(BAT_INNER_X1, BAT_INNER_Y1, BAT_INNER_X2, BAT_INNER_Y2, UI_COLOR_BG);

    /* 电压换算成百分数，填进电池图标内部的透明框（12 号 ASCII，不压白边） */
    uint16_t pct = power_mgmt_bar_pct(shown);
    char buf[8];
    snprintf(buf, sizeof(buf), "%u%%", pct);
    uint16_t tw = (uint16_t)(strlen(buf) * (UI_F_SM / 2));
    uint16_t tx = (uint16_t)(BAT_INNER_X1 +
                             ((BAT_INNER_X2 - BAT_INNER_X1 + 1) > tw
                                  ? ((BAT_INNER_X2 - BAT_INNER_X1 + 1) - tw) / 2
                                  : 0));
    uint16_t ty = (uint16_t)(BAT_INNER_Y1 +
                             ((BAT_INNER_Y2 - BAT_INNER_Y1 + 1) - UI_F_SM) / 2);
    tft_show_string(tx, ty, buf, bcol, UI_COLOR_BG, UI_F_SM, 0);
}

static void update_keys(const bool pressed[8])
{
    for (int i = 0; i < 8; i++) {
        if (pressed[i] == s_cache.key[i]) {
            continue;
        }
        s_cache.key[i] = pressed[i];
        tft_fill_circle(s_key_slot[i].x, s_key_slot[i].y,
                        (uint8_t)(KEY_R - 2),
                        pressed[i] ? UI_COLOR_KEY_PRESS : UI_COLOR_KEY_RELEASE);
    }
}

static void update_bar(uint32_t held_ms)
{
    uint16_t pct;
    if (held_ms >= BAR_HOLD_MS) {
        pct = 100;
    } else {
        pct = (uint16_t)(held_ms * 100 / BAR_HOLD_MS);
    }
    if (pct == s_bar_pct) {
        return;
    }
    s_bar_pct = pct;

    uint16_t x1 = (uint16_t)(BAR_X1 + 2);
    uint16_t x2 = (uint16_t)(BAR_X1 + BAR_W - 3);
    uint16_t y1 = (uint16_t)(BAR_Y1 + 2);
    uint16_t y2 = (uint16_t)(BAR_Y1 + BAR_H - 3);

    tft_fill_rect(x1, y1, x2, y2, UI_COLOR_PANEL);
    uint16_t filled = (uint16_t)((x2 - x1 + 1) * pct / 100);
    if (filled > 0) {
        tft_fill_rect(x1, y1, (uint16_t)(x1 + filled - 1), y2, hold_color(pct));
    }
}

/* ================================================================
 *  设置界面：标题栏 + 菜单列表
 *
 *  �?出设置都只用一个手势：长按 L_LEFT + R_RIGHT 3 秒�? * ================================================================ */

#define SET_HEADER_H    32      /* 表头色带高度：容得下 24 号标题（y 4..27�?*/
#define SET_ROW_X       8
#define SET_ROW_W       154
#define SET_ROW_Y0      42      /* 第一行顶�?*/
/* 行高：10 项（含模块信息）必须塞在进度条(290)以上。
 * 24px = 24 号字本身的高度，10 项 240，顶部 42 → 底部 282，不再压进度条。 */
#define SET_ROW_H       28      /* 24 号字上下留 2px，白色选中框不压字 */
/* 一屏最多 10 行；第 11 项起靠 s_menu_top 滚动，避免压到 y=290 的进度条 */
#define SET_VIEW_ROWS   9

typedef enum {
    MENU_ITEM_USB = 0,          /* U盘连接 */
    MENU_ITEM_WEBCFG,           /* 网页配置（AP 热点 + 配置网页） */
    MENU_ITEM_WIRELESS,         /* 无线设置：2.4G / 蓝牙 / WiFi */
    MENU_ITEM_CALIB,            /* 校准 */
    MENU_ITEM_BUZZER,           /* 蜂鸣器设置子页 */
    MENU_ITEM_BOOT_MUSIC,       /* 开机音乐子页 */
    MENU_ITEM_BOOT_RESET,       /* 清除开机次数 */
    MENU_ITEM_MODULES,          /* 模块信息：各硬件状态 */
    MENU_ITEM_POWER,            /* 电源管理：电压阈值 / 亮度 / 休眠 / 续航 */
    MENU_ITEM_MAIL,             /* 邮件设置 */
    MENU_ITEM_PASS,             /* 密码设置（进入需输入 8 位密码） */
    MENU_ITEM_ABOUT,            /* 关于：网盘二维码（放列表最后） */
    MENU_ITEM_COUNT,
} menu_item_t;

static const char *s_menu_name[MENU_ITEM_COUNT] = {
    "U盘连接",
    "网页配置",
    "无线设置",
    "校准",
    "蜂鸣器",
    "开机音乐",
    "清除开机次数",
    "模块信息",
    "电源管理",
    "邮件设置",
    "密码设置",
    "关于",
};

static int s_menu_sel = 0;
static int s_menu_top = 0;
static esp_err_t s_usb_err = ESP_OK;
static bool s_sett_confirm = false;
static int  s_sett_confirm_sel = 1;

/** 表头色带 + 标题 */
static void draw_header(const char *title)
{
    uint16_t w = tft_width();

    tft_fill_rect(0, 0, (uint16_t)(w - 1), (uint16_t)(SET_HEADER_H - 1), UI_COLOR_PANEL);
    tft_draw_line(0, SET_HEADER_H, (uint16_t)(w - 1), SET_HEADER_H, UI_COLOR_FRAME);
    font_draw_utf8(6, 4, title, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H1);

    /* 表头页不�?WiFi 图标�?4 号标题最长能顶到 x=150，右边放 20px 图标会压字�?     * 位置标记�?-1，回�?HOME 时强制重画一次�?*/
    s_wb_show = false;
    s_wb_st = -1;
}

/** 16 号表头：模块详情页的标题（模块名较长，24 号容易超出 170px） */
static void draw_header_h2(const char *title)
{
    uint16_t w = tft_width();
    tft_fill_rect(0, 0, (uint16_t)(w - 1), (uint16_t)(SET_HEADER_H - 1), UI_COLOR_PANEL);
    tft_draw_line(0, SET_HEADER_H, (uint16_t)(w - 1), SET_HEADER_H, UI_COLOR_FRAME);
    font_draw_utf8(6, 8, title, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H2);
    s_wb_show = false;
    s_wb_st = -1;
}

/** 选中行左侧的绿色实心指示条（3px，和原来的绿色箭头同色） */
static void draw_sel_marker(uint16_t x, uint16_t y1, uint16_t y2)
{
    tft_fill_rect(x, y1, (uint16_t)(x + 2), y2, UI_COLOR_PRESS);
}

/**
 * 列表右侧滚动条：整条 = 全部条目，白色滑块 = 当前视口。
 * x 固定在最右边 163..165，行内容最右到 162，不会压字。
 */
static void draw_list_scrollbar(int total, int top, int visible,
                                uint16_t y0, uint16_t y1)
{
    const uint16_t x = 163;
    if (total <= visible || total <= 0 || visible <= 0) {
        return;
    }
    uint16_t span = (uint16_t)(y1 - y0 + 1);
    tft_fill_rect(x, y0, (uint16_t)(x + 2), y1, UI_COLOR_PANEL);
    tft_draw_line(x, y0, x, y1, UI_COLOR_FRAME);

    uint16_t th = (uint16_t)((uint32_t)span * (uint32_t)visible / (uint32_t)total);
    if (th < 10) th = 10;
    int max_top = total - visible;
    if (max_top < 1) max_top = 1;
    int ty = (int)y0 + (int)((uint32_t)(span - th) * (uint32_t)top / (uint32_t)max_top);
    tft_fill_rect((uint16_t)(x + 1), (uint16_t)ty,
                  (uint16_t)(x + 2), (uint16_t)(ty + th - 1), UI_COLOR_VALUE);
}

/** 一行菜单：24 号名称，左对齐；选中行加左右竖线 + 右侧箭头。
 *  slot 是屏幕上的第几行（0..SET_VIEW_ROWS-1），idx 是菜单真实下标。 */
static void draw_menu_row_at(int slot, int idx)
{
    uint16_t y1 = (uint16_t)(SET_ROW_Y0 + slot * SET_ROW_H);
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y2 = (uint16_t)(y1 + SET_ROW_H - 1);
    bool sel = (idx == s_menu_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

    tft_fill_rect(SET_ROW_X, y1, (uint16_t)(tft_width() - 1), y2, bg);
    if (sel) {
        draw_sel_marker(SET_ROW_X, y1, y2);
    }
    font_draw_utf8((uint16_t)(SET_ROW_X + 8), (uint16_t)(y1 + 2),
                   s_menu_name[idx], fg, bg, UI_F_H1);

}

/** 把选中项夹进可视窗口；返回是否发生了滚动 */
static bool menu_view_clamp(void)
{
    int old_top = s_menu_top;
    int max_top = (MENU_ITEM_COUNT > SET_VIEW_ROWS) ? MENU_ITEM_COUNT - SET_VIEW_ROWS : 0;
    if (s_menu_sel < s_menu_top) s_menu_top = s_menu_sel;
    if (s_menu_sel >= s_menu_top + SET_VIEW_ROWS) s_menu_top = s_menu_sel - SET_VIEW_ROWS + 1;
    if (s_menu_top < 0) s_menu_top = 0;
    if (s_menu_top > max_top) s_menu_top = max_top;
    return s_menu_top != old_top;
}

static void draw_settings(void)
{
    menu_view_clamp();

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("设置");

    for (int slot = 0; slot < SET_VIEW_ROWS; slot++) {
        int idx = s_menu_top + slot;
        if (idx >= MENU_ITEM_COUNT) break;
        draw_menu_row_at(slot, idx);
    }
    draw_list_scrollbar(MENU_ITEM_COUNT, s_menu_top, SET_VIEW_ROWS,
                        SET_ROW_Y0, (uint16_t)(SET_ROW_Y0 + SET_VIEW_ROWS * SET_ROW_H - 1));

    /* 不写任何按键提示文字，页面上只留菜单本身 */

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/* ================================================================
 *  U 盘界�? *
 *  运行期不再切挂载点（会死锁，�?usb_msc.h 的说明），改成：
 *    普通模式下进这一�?�?显示说明，按 L_UP 置标志并重启 �?U 盘模式；
 *    U 盘模式开机会直接停在这一页，长按 L_DOWN 清标志并重启 �?普通模式�? *  U 盘模式下应用没有 /sdcard（字库也读不到），所以整页只�?ASCII 绘制�? *  不能依赖 .fnt�? * ================================================================ */

#define USB_LINE_X      8
#define USB_STATUS_Y0   44      /* 第一行状�?*/
#define USB_LINE_H      32      /* 24 号行�?*/
#define USB_MID_Y       176     /* 中部提示 */
#define USB_MID_LH      20

/** 一行「标�? 值」：标签灰、值上色，读起来有重点（仅普通模式用，需要字库） */
static void draw_label_value(uint16_t y, const char *label, const char *value, uint16_t vc)
{
    font_draw_utf8(USB_LINE_X, y, label, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H1);
    font_draw_utf8((uint16_t)(USB_LINE_X + font_text_width(label, UI_F_H1)), y,
                   value, vc, UI_COLOR_BG, UI_F_H1);
}

/** 一�?ASCII（U 盘模式下字库不可用，只能走内置字模） */
static void draw_ascii_line(uint16_t y, const char *s, uint16_t fc, uint8_t size)
{
    tft_show_string(USB_LINE_X, y, s, fc, UI_COLOR_BG, size, 0);
}

/**
 * @param pc_mode 画的是「U 盘模式」页（卡在电脑手里）还是普通模式下的说明页
 */
static void draw_usb_screen(bool pc_mode)
{
    char buf[40];

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    if (pc_mode) {
        /* ---- U 盘模式：SD 卡已经交给电脑，应用侧没有字�?---- */
        draw_header("USB DISK");
        draw_ascii_line(USB_STATUS_Y0, "SD CARD IS ON PC", UI_COLOR_PRESS, UI_F_H2);

        uint32_t mb = usb_msc_capacity_mb();
        snprintf(buf, sizeof(buf), "SIZE: %lu MB", (unsigned long)mb);
        draw_ascii_line((uint16_t)(USB_STATUS_Y0 + USB_LINE_H), buf, UI_COLOR_VALUE, UI_F_H1);

        draw_ascii_line((uint16_t)(USB_STATUS_Y0 + USB_LINE_H * 2),
                        "PC CAN READ / WRITE", UI_COLOR_TEXT, UI_F_H2);

        /* 按键提示已按需求去掉；进度条框保留 */

        /* 只画进度条框，不写按键提示文�?*/
        draw_bar_frame();
        s_bar_pct = 0xFF;
        update_bar(0);
        update_dbg_line(0);
        return;
    }

    /* ---- 普通模式：这一页只是入口说�?---- */
    draw_header("U盘连接");

    bool sd_ok = usb_msc_is_active();
    draw_label_value(USB_STATUS_Y0, "SD卡:", sd_ok ? "正常" : "失败",
                     sd_ok ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);

    draw_label_value((uint16_t)(USB_STATUS_Y0 + USB_LINE_H), "U盘",
                     usb_msc_is_active() ? "已连接" : "未挂载", UI_COLOR_TEXT);
    if (sd_ok) {
        snprintf(buf, sizeof(buf), "%luMB", (unsigned long)usb_msc_capacity_mb());
    } else {
        snprintf(buf, sizeof(buf), "--");
    }
    draw_label_value((uint16_t)(USB_STATUS_Y0 + USB_LINE_H * 2), "容量:", buf,
                     UI_COLOR_VALUE);

    font_draw_utf8(USB_LINE_X, (uint16_t)(USB_STATUS_Y0 + USB_LINE_H * 3), "/sdcard",
                    UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H1);
    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/* ================================================================
 *  占位页：2.4G / 蓝牙 / WIFI / 摇杆旋钮校准
 *  先只把页面和进出按键跑通，功能后面再填�? * ================================================================ */

#define PH_STATUS_Y     226     /* "功能开发中" 一行（16 号）：图标内容到 y212，往下让开 */
#define PH_HINT_Y       252     /* "L下返�? 一行（16 号），仍在进度条 290 之上 */

/* 这两个由进入方填写：设置页的占位项用菜单名，HOME 图标用图标名/图标字形 */
static const char *s_ph_title = "功能开发中";
static const char *s_ph_glyph = "?";
static int s_ph_icon_idx = -1;     /* >=0 = 有对�?SD 图片�?1 = 只用文字 */
static bool s_ph_from_home = false;     /* true = 返回 HOME，false = 回设置列�?*/

/** 居中画一�?16 号中文（bc 要和它压着的底色一致，否则会看到一条底色块�?*/
static void draw_text_center(uint16_t y, const char *s, uint16_t fc, uint16_t bc)
{
    uint16_t w = font_text_width(s, UI_F_H2);
    font_draw_utf8((uint16_t)((tft_width() - w) / 2), y, s, fc, bc, UI_F_H2);
}

/* 图标内容中心：和 will_SD/assets/icons/生成图标.py �?--cy 保持一致（屏幕中线 160，偏�?18px�?*/
#define ICON_ART_CY         142

static void draw_placeholder_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    /* 和启动器一样：整屏让给图标，占位字在屏幕正中，两行状态字压在下方�?       图标�?170x320 整屏的（透明像素换成背景色，等于把已画的内容擦掉），
       所以必须先贴图、再画表头，顺序反了表头会被整块抹掉�?*/
    draw_icon_image(s_ph_icon_idx, s_ph_glyph);
    draw_header(s_ph_title);
    draw_text_center(PH_STATUS_Y, "功能开发中", UI_COLOR_TEXT, UI_COLOR_BG);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/** 默认界面的整页重画（开机和从设置返回时用） */
static void draw_default(void)
{
    draw_static();

    bool none[8] = { false };
    update_top(none);
    update_keys(none);

    uint16_t half[2] = { 50, 50 };
    update_sliders(half);

    uint16_t joy_mid[2][2] = { { 50, 50 }, { 50, 50 } };
    update_joy_text(joy_mid);

    /* 缓存先当�?全部向上"，这样下面按"全部向下"画一次才会真正落�?*/
    for (int i = 0; i < 4; i++) {
        s_cache.lever[i] = true;
    }
    update_levers(none);
    update_bar(0);
    update_battery(read_battery_mv());
    update_dbg_line(0);
}

/** 清掉所�?上次画过"的缓存，再整页重画默认界�?*/
static void reset_default(void)
{
    memset(&s_cache, 0, sizeof(s_cache));
    s_bar_pct = 0xFF;
    s_joy_x[0] = s_joy_x[1] = 0xFF;
    s_joy_y[0] = s_joy_y[1] = 0xFF;
    s_bat_mv = 0xFFFF;
    draw_default();
}

/** 切页时清按键状态；single_cnt 不清（它只增，用来给蜂鸣器数新按下的次数�?*/
static void clear_key_state(void)
{
    /* 切页那一刻**还按着**的键，记成「已按下」并打上 mute_release：
     * 它松开时不补事件，状态机也不会把它当成一次全新的按下。
     * 否则用来进这一页的那一下会被新页面再吃一次（表现：一进文件列表
     * 就自己打开第一项、一进 SD 浏览器就连进两层）。 */
    uint16_t pca  = 0xFFFF;
    bool     have = (pca9555_read_inputs(&pca) == ESP_OK);
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);

    for (int i = 0; i < 8; i++) {
        bool held = have && (((pca >> s_key_slot[i].bit) & 1) == 0);

        s_key[i].state        = held ? 2 : 0;
        s_key[i].press_ms     = held ? now_ms : 0;
        s_key[i].single_flag  = false;
        s_key[i].long_flag    = false;
        s_key[i].last_raw     = held;
        s_key[i].mute_release = held;
    }
}

/* ================================================================
 *  休眠（无操作超时 -> 背光 10%，任意 8 键按下沿唤醒）
 * ================================================================ */
#define UI_DIM_PERCENT  10

static void ui_note_activity(void)
{
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (now_ms == 0) now_ms = 1;
    s_last_activity_ms = now_ms;
}

/** 这些页面/状态不休眠：会阻塞、会误操作或正在被上位机驱动 */
static bool sleep_blocked(void)
{
    if (uart_ctrl_is_active()) return true;
    if (usb_msc_is_usb_visible()) return true;
    switch (s_state) {
    case UI_STATE_USB:
    case UI_STATE_WEBCFG:
    case UI_STATE_FW_UPDATE:
    case UI_STATE_CALIB:
    case UI_STATE_CALIB_KNOB:
    case UI_STATE_CALIB_STICK:
        return true;
    default:
        return false;
    }
}

static void ui_enter_dim(void)
{
    if (s_dimmed) return;
    s_user_bl = backlight_get_percent();
    if (s_user_bl < UI_DIM_PERCENT) s_user_bl = UI_DIM_PERCENT;
    backlight_set_percent(UI_DIM_PERCENT);
    clear_key_state();
    s_wake_pending = false;
    s_dimmed = true;
    ESP_LOGI(TAG, "进入休眠：背光 %u%% -> %u%%",
             (unsigned)s_user_bl, (unsigned)UI_DIM_PERCENT);
}

static void ui_exit_dim(void)
{
    if (!s_dimmed) return;
    backlight_set_percent(s_user_bl ? s_user_bl : 80);
    clear_key_state();
    s_dimmed = false;
    s_wake_pending = false;
    ui_note_activity();
    ESP_LOGI(TAG, "退出休眠：背光恢复 %u%%", (unsigned)s_user_bl);
}

/* ================================================================
 *  HOME 启动器：一屏一个大图标
 *
 *  布局（竖�?170x320，页面上不写任何文字）：
 *      y  0.. 22  顶部状态栏（电�?/ 版本 / 开机次数）—�?与遥控页完全一�? *      y 30..255  154x226 大图标框，把剩余空间全部占满
 *                 （当前用 ASCII 占位，以后贴 icons.bin 位图�? *      y271       5 个页码点，当前页实心绿、其余空�? *      y290..304  按住时长进度�? *      y307..318  调试�?---OK---
 *
 *  按键�? *      R_LEFT / R_RIGHT（R_UP / R_DOWN 也行�? 左右循环切换 5 个图�? *      L_UP                                     进入选中的功�? *      L_DOWN / L_LEFT / L_RIGHT                本页不用，读�? *
 *  5 个图标：2.4G遥控 / 蓝牙遥控 / WIFI / 蓝牙模拟鼠标 / 设置
 *  已接通的只有 2.4G遥控（复用原来的输入总览页）和设置（原设置菜单）�? *  蓝牙、WIFI、鼠标的协议栈还没接入，进入后是「功能开发中」页，L_DOWN 退回�? *  三个遥控类页面统一用「长�?L_LEFT + R_RIGHT 3 秒」退�?HOME�? * ================================================================ */
/* 页面的名�?/ 占位�?/ 图标文件名统一放在文件顶部「启动器页面清单」那一�?*/
#define HOME_NAME_Y     232     /* 页面名称（24 号）：图标内容到 y225 之下、页码点 274 之上 */
#define HOME_DOT_Y      274     /* 图标之下、进度条 290 之上 */
#define HOME_DOT_R      3
#define HOME_DOT_GAP    16

static int s_home_sel = 0;

/* ================================================================
 *  启动器图标图片：有图用图，没图用�? *
 *  文件�?sdcard/assets/icons/<name>.img，名字见 s_home_file[]�? *  格式：规范第四节 IMG1 —�?12 字节头（"IMG1" + w(u16 LE) + h(u16 LE)
 *        + fmt(2=RGB565+品红透明�? + 3 字节保留），后面 w×h �?RGB565
 *        **大端**像素�? *  透明：约定像素�?0xF81F（纯品红）为透明，贴图时替换成背景色�? *        屏幕上和"没画"完全一样（背景本来就是纯色）�? *
 *  **不缓存整张图，边读边�?*�?70×320 一�?108.8KB，而这块板�?PSRAM
 *  初始化不到（日志 "PSRAM init: NOT FOUND"），内部 RAM 空闲虽有 130KB�? *  但最大的连续块实测只�?90KB 左右—�?08800 B 的整张图申请一定失败，
 *  表现就是"文字正常、图标全没了"。现在改成从 SD 一次读 16 行（�?5.4KB
 *  静态缓冲）、把品红换成背景色后直接推屏，常�?RAM 只有 5.4KB�? *  �?PSRAM、堆碎片都无关�? *  读不�?/ 头不�?/ 尺寸超屏 �?退回文字，并记住失败（失败不缓存，
 *  卡插回来重新进页面会再试一次）�? *  新加图标只要�?s_home_file[] 里加名字，逻辑完全一样�? * ================================================================ */
#define ICON_DIR            "/sdcard/assets/icons/"
#define ICON_TRANSPARENT    0xF81Fu
#define ICON_BAND_ROWS      16          /* 一次读 16 行：170×16×2 = 5.4KB */

static uint8_t s_icon_state[HOME_COUNT];    /* 0=没试�?1=能读 2=这次失败 */
/* 解出来的整屏图缓存（PSRAM，每张 170x320x2）：切 HOME 页时不再读 SD */
static uint8_t *s_icon_cache[HOME_COUNT];

/** 兼容旧调用点：图片不再驻�?RAM，切�?HOME 时无事可�?*/
static void icon_release(void)
{
}

/** 边读边贴�?idx 张图；成功返�?true */
static bool icon_stream(const char *path, int idx)
{
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        return false;
    }

    static uint8_t s_band[ICON_BAND_ROWS * 170 * 2];
    uint8_t hdr[12] = {0};
    bool ok = (fread(hdr, 1, sizeof(hdr), f) == sizeof(hdr))
              && (memcmp(hdr, "IMG1", 4) == 0);

    uint16_t w = 0, h = 0;
    if (ok) {
        w = (uint16_t)(hdr[4] | (hdr[5] << 8));
        h = (uint16_t)(hdr[6] | (hdr[7] << 8));
        /* fmt 只认 2（RGB565 + 品红透明键）；尺寸不能超过屏幕，否则贴图会写�?*/
        ok = (hdr[8] == 2 && w > 0 && h > 0
              && w <= tft_width() && h <= tft_height());
    }

    size_t line = (size_t)w * 2;
    /* 一行都不能越过静态缓冲；正常 170 宽时 16 行刚好，异常宽时自动减行 */
    size_t rows = (line > 0) ? sizeof(s_band) / line : 0;
    if (rows == 0) {
        ok = false;
    } else if (rows > ICON_BAND_ROWS) {
        rows = ICON_BAND_ROWS;
    }

    uint16_t x0 = 0, y0 = 0;
    if (ok) {
        x0 = (uint16_t)((tft_width() - w) / 2);
        y0 = (uint16_t)((tft_height() - h) / 2);
    }

    /* 已经解过：直接从 PSRAM 贴，省掉 SD 的 7 次读+转换 */
    if (ok && idx >= 0 && idx < HOME_COUNT && s_icon_cache[idx] != NULL) {
        tft_set_window(x0, y0, (uint16_t)(x0 + w - 1), (uint16_t)(y0 + h - 1));
        tft_write_buffer(s_icon_cache[idx], (size_t)w * h * 2);
        fclose(f);
        return true;
    }

    /* 第一次读：顺便把转换后的整张图留在 PSRAM 里 */
    uint8_t *cache = NULL;
    if (ok && idx >= 0 && idx < HOME_COUNT) {
        cache = heap_caps_malloc((size_t)w * h * 2,
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }

    if (ok) {
        tft_set_window(x0, y0, (uint16_t)(x0 + w - 1), (uint16_t)(y0 + h - 1));
    }

    uint16_t done = 0;
    while (ok && done < h) {
        size_t n = (h - done < rows) ? (size_t)(h - done) : rows;
        if (fseek(f, 12L + (long)done * (long)line, SEEK_SET) != 0 ||
            fread(s_band, 1, n * line, f) != n * line) {
            ok = false;
            break;
        }
        /* 品红换成背景色；同一像素先算 v 再写回，原地转换安全 */
        for (size_t i = 0; i < n * (size_t)w; i++) {
            uint16_t v = (uint16_t)((s_band[i * 2] << 8) | s_band[i * 2 + 1]);
            if (v == ICON_TRANSPARENT) {
                v = UI_COLOR_BG;
            }
            s_band[i * 2] = (uint8_t)(v >> 8);
            s_band[i * 2 + 1] = (uint8_t)(v & 0xFF);
        }
        if (cache != NULL) {
            memcpy(cache + (size_t)done * line, s_band, n * line);
        }
        tft_write_buffer(s_band, n * line);
        done = (uint16_t)(done + n);
    }
    fclose(f);

    if (cache != NULL) {
        if (ok) {
            s_icon_cache[idx] = cache;
        } else {
            heap_caps_free(cache);
        }
    }

    if (ok) {
        ESP_LOGI(TAG, "图标 %s 已加载 %ux%u 位置=%u,%u",
                 path, (unsigned)w, (unsigned)h, (unsigned)x0, (unsigned)y0);
    } else {
        ESP_LOGW(TAG, "图标 %s 不可用（%ux%u 格式=%u）-> 改用文字",
                 path, (unsigned)w, (unsigned)h, hdr[8]);
    }
    return ok;
}

static void draw_icon_image(int idx, const char *glyph)
{
    if (idx >= 0 && idx < HOME_COUNT && s_icon_state[idx] != 2) {
        char path[48];
        snprintf(path, sizeof(path), ICON_DIR "%s.img", s_home_file[idx]);
        if (icon_stream(path, idx)) {
            s_icon_state[idx] = 1;
            return;
        }
        s_icon_state[idx] = 2;
    }

    /* 没有图片：在图片内容的位置（中间偏上，中�?y=142）画 ASCII 占位字，
       和真图视觉位置一致，换图时不会跳一�?*/
    uint16_t w = font_text_width(glyph, UI_F_H1);
    tft_show_string((uint16_t)((tft_width() - w) / 2),
                    (uint16_t)(ICON_ART_CY - UI_F_H1 / 2),
                    glyph, UI_COLOR_PRESS, UI_COLOR_BG, UI_F_H1, 0);
}

/** 页码点：整排在屏宽内居中，当前页实心绿、其余空�?*/
static void draw_home_dots(void)
{
    uint16_t span = (uint16_t)((HOME_COUNT - 1) * HOME_DOT_GAP);
    uint16_t x0 = (uint16_t)((tft_width() - span) / 2);

    /* 先清掉整条点带（切页时点数一样，但实�?空心位置变了�?*/
    tft_fill_rect(0, (uint16_t)(HOME_DOT_Y - HOME_DOT_R - 3),
                  (uint16_t)(tft_width() - 1),
                  (uint16_t)(HOME_DOT_Y + HOME_DOT_R + 3), UI_COLOR_BG);

    for (int i = 0; i < HOME_COUNT; i++) {
        uint16_t x = (uint16_t)(x0 + i * HOME_DOT_GAP);
        if (i == s_home_sel) {
            tft_fill_circle(x, HOME_DOT_Y, HOME_DOT_R, UI_COLOR_PRESS);
        } else {
            tft_draw_circle(x, HOME_DOT_Y, HOME_DOT_R, UI_COLOR_IDLE);
        }
    }
}

/**
 * 整页重画：图片是全屏的（大部分透明），切页时没法只擦一小块�? * 干脆整屏重来一次�?70x320 �?20MHz 下约 43ms，一次切页一帧，看不出来�? * 顺序：底�?�?图标�?�?顶栏 �?页码�?�?进度�?�?调试行，
 * 后画的都压在图片上面，所以图片可以随便画满整屏�? */
static void draw_home_corners(void)
{
    char buf[16];

    /* 只擦左右两小块，别碰中间的 ---OK--- */
    tft_fill_rect(0, DBG_Y, 36, 318, UI_COLOR_BG);
    tft_fill_rect((uint16_t)(tft_width() - 46), DBG_Y,
                  (uint16_t)(tft_width() - 1), 318, UI_COLOR_BG);

    snprintf(buf, sizeof(buf), "V%s", FW_VERSION);
    tft_show_string(2, DBG_Y, buf, UI_COLOR_DIM, UI_COLOR_BG, UI_F_SM, 0);

    snprintf(buf, sizeof(buf), "B:%lu", (unsigned long)at24c02_boot_count());
    uint16_t w = (uint16_t)(strlen(buf) * (UI_F_SM / 2));
    tft_show_string((uint16_t)(tft_width() - w - 2), DBG_Y, buf,
                    UI_COLOR_DIM, UI_COLOR_BG, UI_F_SM, 0);
}

static void draw_home(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_icon_image(s_home_sel, s_home_glyph[s_home_sel]);
    draw_top_status(false);     /* 版本/开机次数改到左下/右下角 */
    wifi_badge_place(1, 7, true);    /* 中心与右侧电池图标齐平（y=7）；时间第二行居中，温度第三行 */

    /* 页面名称：图标和页码点之间的空档里居中（24 号）
       注意 HOME_NAME_Y 是文字顶边，24 号字�?24px�?28..251，离页码�?271 还有 20px */
    {
        /* 必须�?font_draw_utf8：tft_show_string 只认 ASCII，汉字会被当成空�?           （之前名字只显示 NRF / WIFI 就是这个原因�?*/
        const char *nm = s_home_name[s_home_sel];
        uint16_t nw = font_text_width(nm, UI_F_H1);
        font_draw_utf8((uint16_t)((tft_width() - nw) / 2), HOME_NAME_Y, nm,
                       UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H1);
    }
    draw_home_dots();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_battery(read_battery_mv());
    update_dbg_line(0);
    draw_home_corners();
}

/**
 * 切回启动器。这里不出声：发声由调用方按场景决定
 * （状态切换两声、按键后短按本来就会响一声）�? */
static void enter_home(void)
{
    /* 离开功能页：外设一律断�?停链路。BLE 栈不 deinit（反�?init/deinit
     * 会碎片化内部 RAM），只停广播、停扫描、断开连接�?*/
    rf24_power_leave();
    if (s_bt_remote_active) {
        ble_remote_stop();
        s_bt_remote_active = false;
    }

    s_state = UI_STATE_HOME;
    clear_key_state();
    s_bat_mv = 0xFFFF;      /* 丢掉旧电量缓存，回来时强制重填一�?*/
    draw_home();
    ESP_LOGI(TAG, "进入 主界面，选中=%d", s_home_sel);
}

static void enter_settings(void);   /* 定义在下�?*/

/** L_UP：进入当前图标对应的功能�?*/
static void home_activate(void)
{
    /* 离开启动器：图标 108.8KB 只在 HOME 用得着，先还回去给后面的页�?     * （BLE 栈约 50-80KB，内�?RAM 只有 ~320KB，不还容�?malloc 失败�?*/
    icon_release();

    switch ((home_item_t)s_home_sel) {
    case HOME_RF24:
        ESP_LOGI(TAG, "主界面 -> 2.4G遥控");
        s_state = UI_STATE_DEFAULT;
        clear_key_state();
        rf24_power_enter();         /* 进页自动开 */
        reset_default();
        beep_request(2);
        break;

    case HOME_BT:
        ESP_LOGI(TAG, "主界面 -> 蓝牙遥控");
        enter_bt_mode();
        break;

    case HOME_MQTT:
        ESP_LOGI(TAG, "主界面 -> MQTT");
        enter_mqtt();
        break;

    case HOME_SD:
        ESP_LOGI(TAG, "主界面 -> SD卡浏览");
        enter_sd_browser();
        break;

    case HOME_ATT:
        ESP_LOGI(TAG, "主界面 -> 姿态角");
        enter_att();
        break;

    case HOME_SETTINGS:
        ESP_LOGI(TAG, "主界面 -> 设置");
        enter_settings();
        break;

    default:
        break;
    }
}

static void home_step(void)
{
    int old = s_home_sel;

    /* 右十字四个方向都收：左右是主操作，上下也给，免得按错方向没反�?*/
    if (key_nav_up()) {
        s_home_sel = (s_home_sel + HOME_COUNT - 1) % HOME_COUNT;
    }
    if (key_nav_down()) {
        s_home_sel = (s_home_sel + 1) % HOME_COUNT;
    }
    if (s_home_sel != old) {
        draw_home();        /* 全屏图不能只擦一小块，整页重�?*/
    }

    if (key_ok()) {
        home_activate();
        return;
    }

    /* 本页用不到的键读掉，免得页面切走后被下一页当成新事件 */
    (void)key_dec();
    (void)key_inc();
    (void)key_back();
    key_flush_unused();
    update_bar(0);
}

static void enter_settings(void)
{
    s_state = UI_STATE_SETTINGS;
    s_menu_sel = 0;
    s_menu_top = 0;
    clear_key_state();
    draw_settings();
    beep_request(2);        /* 切页：两�?*/
    ESP_LOGI(TAG, "进入 设置");
}

static void leave_settings(void)
{
    beep_request(2);        /* 切页：两�?*/
    ESP_LOGI(TAG, "离开 设置 -> 主界面");
    enter_home();
}

/* ================================================================
 *  关于页（设置 > 关于）：网盘二维码
 *
 *  二维码内容在 ui_about_qr.h 里（33x33，版本 4，ECC-M）。屏幕是深色
 *  底，二维码必须带白底和 quiet zone 才扫得出来，所以这里先铺一块
 *  白板再逐模块画黑块。
 * ================================================================ */
#define ABOUT_QR_SCALE  4       /* 每个模块 4x4 像素：33×4 = 132px 宽 */
#define ABOUT_QR_QUIET  8       /* 白边 2 个模块，扫描器要求至少留白 */
#define ABOUT_QR_Y      44

static void draw_about_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("关于");

    uint16_t qw = (uint16_t)(UI_ABOUT_QR_SIZE * ABOUT_QR_SCALE + ABOUT_QR_QUIET * 2);
    uint16_t qx = (uint16_t)((tft_width() - qw) / 2);
    uint16_t qy = ABOUT_QR_Y;

    /* 白底 + 留白：模块用纯黑，对比度最大 */
    tft_fill_rect(qx, qy, (uint16_t)(qx + qw - 1), (uint16_t)(qy + qw - 1),
                  UI_COLOR_VALUE);

    for (int r = 0; r < UI_ABOUT_QR_SIZE; r++) {
        for (int c = 0; c < UI_ABOUT_QR_SIZE; c++) {
            if ((s_about_qr[r][c / 8] & (0x80 >> (c % 8))) == 0) continue;
            uint16_t x = (uint16_t)(qx + ABOUT_QR_QUIET + c * ABOUT_QR_SCALE);
            uint16_t y = (uint16_t)(qy + ABOUT_QR_QUIET + r * ABOUT_QR_SCALE);
            tft_fill_rect(x, y,
                          (uint16_t)(x + ABOUT_QR_SCALE - 1),
                          (uint16_t)(y + ABOUT_QR_SCALE - 1),
                          UI_RGB(0x000000));
        }
    }

    const char *line1 = "ESP32 遥控器资料";
    const char *line2 = "扫码打开网盘";
    uint16_t y1 = (uint16_t)(qy + qw + 10);
    uint16_t w1 = font_text_width(line1, UI_F_H2);
    uint16_t w2 = font_text_width(line2, UI_F_H2);
    font_draw_utf8((uint16_t)((tft_width() - w1) / 2), y1, line1,
                   UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
    font_draw_utf8((uint16_t)((tft_width() - w2) / 2), (uint16_t)(y1 + 20), line2,
                   UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_about(void)
{
    s_state = UI_STATE_ABOUT;
    clear_key_state();
    draw_about_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 关于（网盘二维码）");
}

static void about_step(uint32_t now_ms, bool combo_fired)
{
    (void)now_ms;
    if (combo_fired || key_back()) {
        beep_request(2);
        /* 回设置列表，光标停在「关于」这一行 */
        s_state = UI_STATE_SETTINGS;
        draw_settings();
        ESP_LOGI(TAG, "离开 关于 -> 设置");
        return;
    }
    update_bar(0);
}

/* ================================================================
 *  模块信息：子菜单列表 + 详情页（每秒刷新动态数据）
 * ================================================================ */

#define MOD_ROW_X0      10
#define MOD_ROW_Y0      42
#define MOD_ROW_H       27
#define MOD_ROW_W       150
#define MOD_VIEW_ROWS   9       /* 9 行 ×27 = 243，42..284，不压 290 的进度条 */
#define MOD_BODY_Y1     (MOD_ROW_Y0 + MOD_VIEW_ROWS * MOD_ROW_H - 1)
#define MOD_SBAR_X      162     /* 右侧滚动条（行右边界 159） */
#define MOD_SBAR_W      4
#define MOD_DETAIL_ROW_Y0   42
#define MOD_DETAIL_ROW_H    20
#define MOD_REFRESH_MS      1000
/* 列表页的模块在/不在状态很少变，按键换行时不要每次都 probe；
 * 进页面强制刷一次，之后最多 5 秒刷一次。 */
#define MOD_LIST_REFRESH_MS 5000

typedef enum {
    MOD_BMI160 = 0,
    MOD_AT24C02,
    MOD_SD3078,
    MOD_PCA9555,
    MOD_NRF24,
    MOD_WIFI,
    MOD_BLE,
    MOD_SDCARD,
    MOD_TFT,
    MOD_WS2812,
    MOD_SYS,
    MOD_COUNT,
} mod_item_t;

static const char *s_mod_name[MOD_COUNT] = {
    "BMI160",
    "AT24C02",
    "SD3078",
    "PCA9555",
    "nRF24L01+",
    "WiFi",
    "BLE 蓝牙",
    "SD卡",
    "TFT",
    "WS2812 RGB",
    "系统信息",
};

static int s_mod_sel = 0;
static int s_mod_top = 0;          /* 列表视口第一项的下标 */
static int s_mod_dcur = 0;         /* 详情页选中行 */
static int s_mod_dtop = 0;         /* 详情页视口第一行 */
static int s_mod_detail_idx = 0;
static uint32_t s_mod_last_refresh = 0;

/* 列表页的模块状态缓存：按键换行时不要每次都去 probe I2C/SPI/SD，
 * 否则每按一下键都要等所有模块探测完才重画，手感明显发卡。 */
static bool     s_mod_ok[MOD_COUNT];
static uint32_t s_mod_list_ms = 0;

static bool mod_detect_bmi160(void) {
    bmi160_handle_t h = bmi160_get_handle();
    if (h == NULL) return false;
    uint8_t st = 0;
    return bmi160_read_pmu_status(h, &st) == ESP_OK;
}
static bool mod_detect_at24c02(void) {
    uint8_t b = 0;
    return at24c02_read(0x00, &b, 1) == ESP_OK;
}
static bool mod_detect_sd3078(void) { return sd3078_present(); }
static bool mod_detect_pca9555(void) {
    uint16_t v; return pca9555_read_inputs(&v) == ESP_OK;
}
static bool mod_detect_nrf24(void) {
    uint8_t st = nrf24_read_status(); return st != 0xFF;
}
static bool mod_detect_wifi(void) {
    return wifi_link_state() != WIFI_ST_OFF;
}
static bool mod_detect_ble(void) { return ble_link_ready(); }
static bool mod_detect_sdcard(void) { return usb_msc_is_active(); }
static bool mod_detect_tft(void) { return tft_width() == 170; }
static bool mod_detect_ws2812(void) { return ws2812_get_count() > 0; }
static bool mod_detect_sys(void) { return true; }

static bool (*const s_mod_detect[MOD_COUNT])(void) = {
    mod_detect_bmi160, mod_detect_at24c02, mod_detect_sd3078,
    mod_detect_pca9555, mod_detect_nrf24, mod_detect_wifi,
    mod_detect_ble, mod_detect_sdcard, mod_detect_tft,
    mod_detect_ws2812, mod_detect_sys,
};

static void mod_refresh_list(void)
{
    for (int i = 0; i < MOD_COUNT; i++) {
        s_mod_ok[i] = s_mod_detect[i]();
    }
    s_mod_list_ms = (uint32_t)(esp_timer_get_time() / 1000);
}

static const char *mod_status_tag(bool ok)
{
    if (!ok) return "[FAIL]";
    return "[OK]";
}

static uint16_t mod_status_color(bool ok)
{
    return ok ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS;
}

static void draw_modules_list(void)
{
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_mod_list_ms == 0 || (uint32_t)(now - s_mod_list_ms) >= MOD_LIST_REFRESH_MS) {
        mod_refresh_list();
    }

    /* 选中项始终落在视口内（和 SD 卡列表同样的做法） */
    if (s_mod_sel < s_mod_top) s_mod_top = s_mod_sel;
    if (s_mod_sel >= s_mod_top + MOD_VIEW_ROWS) {
        s_mod_top = s_mod_sel - MOD_VIEW_ROWS + 1;
    }
    int max_top = (MOD_COUNT > MOD_VIEW_ROWS) ? MOD_COUNT - MOD_VIEW_ROWS : 0;
    if (s_mod_top > max_top) s_mod_top = max_top;
    if (s_mod_top < 0) s_mod_top = 0;

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("模块信息");

    /* 表头右侧：序号/总数（12 号 ASCII） */
    char page[16];
    snprintf(page, sizeof(page), "%d/%d",
             MOD_COUNT ? s_mod_sel + 1 : 0, MOD_COUNT);
    uint16_t pw = font_text_width(page, UI_F_SM);
    tft_show_string((uint16_t)(tft_width() - 4 - pw), 11, page,
                    UI_COLOR_TEXT, UI_COLOR_PANEL, UI_F_SM, 0);

    for (int i = s_mod_top; i < MOD_COUNT && i < s_mod_top + MOD_VIEW_ROWS; i++) {
        uint16_t y1 = (uint16_t)(MOD_ROW_Y0 + (i - s_mod_top) * MOD_ROW_H);
        uint16_t y2 = (uint16_t)(y1 + MOD_ROW_H - 1);
        uint16_t x2 = (uint16_t)(MOD_ROW_X0 + MOD_ROW_W - 1);
        bool sel = (i == s_mod_sel);
        bool ok = s_mod_ok[i];
        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

        tft_fill_rect(MOD_ROW_X0, y1, x2, y2, bg);
        if (sel) {
            draw_sel_marker(MOD_ROW_X0, y1, y2);
        }
        font_draw_utf8((uint16_t)(MOD_ROW_X0 + 6), (uint16_t)(y1 + 2), s_mod_name[i], fg, bg, UI_F_H2);
        const char *tag = mod_status_tag(ok);
        uint16_t tg = mod_status_color(ok);
        uint16_t tw = font_text_width(tag, UI_F_H2);
        font_draw_utf8((uint16_t)(x2 - tw + 1), (uint16_t)(y1 + 2), tag, tg, bg, UI_F_H2);
    }

    /* 右侧滚动条：整条 = 全部模块，滑块 = 当前 9 行视口 */
    tft_fill_rect(MOD_SBAR_X, MOD_ROW_Y0, (uint16_t)(MOD_SBAR_X + MOD_SBAR_W - 1),
                  MOD_BODY_Y1, UI_COLOR_BG);
    if (MOD_COUNT > MOD_VIEW_ROWS) {
        tft_fill_rect(MOD_SBAR_X, MOD_ROW_Y0, (uint16_t)(MOD_SBAR_X + MOD_SBAR_W - 1),
                      MOD_BODY_Y1, UI_COLOR_PANEL);
        int view_h = MOD_VIEW_ROWS * MOD_ROW_H;
        int total  = MOD_COUNT * MOD_ROW_H;
        int th = view_h * view_h / total;
        if (th < 14) th = 14;
        int ty = MOD_ROW_Y0 + s_mod_top * MOD_ROW_H * view_h / total;
        if (ty + th > MOD_BODY_Y1 + 1) ty = MOD_BODY_Y1 + 1 - th;
        if (ty < MOD_ROW_Y0) ty = MOD_ROW_Y0;
        tft_fill_rect(MOD_SBAR_X, (uint16_t)ty,
                      (uint16_t)(MOD_SBAR_X + MOD_SBAR_W - 1),
                      (uint16_t)(ty + th - 1), UI_COLOR_FRAME);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void modules_list_step(uint32_t now_ms, bool combo_fired)
{
    (void)now_ms;
    int old = s_mod_sel;

    if (key_nav_up()) {
        s_mod_sel = (s_mod_sel - 1 + MOD_COUNT) % MOD_COUNT;
    }
    if (key_nav_down()) {
        s_mod_sel = (s_mod_sel + 1) % MOD_COUNT;
    }
    if (s_mod_sel != old) {
        draw_modules_list();
        ESP_LOGI(TAG, "模块信息：选中 %d/%d，视口首项 %d",
                 s_mod_sel + 1, MOD_COUNT, s_mod_top);
    }

    if (key_ok()) {
        beep_request(1);
        s_mod_detail_idx = s_mod_sel;
        s_state = UI_STATE_MODULES_DETAIL;
        s_mod_dcur = 0;
        s_mod_dtop = 0;
        clear_key_state();
        s_mod_last_refresh = 0;
        draw_modules_detail();      /* 原来漏了这句，进详情页是空白的 */
        return;
    }

    if (combo_fired || key_back()) {
        beep_request(1);
        s_state = UI_STATE_SETTINGS;
        draw_settings();
        ESP_LOGI(TAG, "离开 模块信息 -> 设置");
        return;
    }
    update_bar(0);
}

/* ========== 详情页：可选中行 + 可改参数 ========== */
/*
 * 每页先 build 成一个 key/value 行数组，再统一画可见视口。
 * 这样引脚、EEPROM 映射这种几十行的内容也能放下：R上/R下选行，
 * 选中项自动滚入视口；带 edit 的行用 R左/R右改值，L下返回。
 */

static void fit_text(char *dst, size_t dstsz, const char *src, uint16_t max_px, uint8_t font);
static void ui_ctrl_set(uint8_t id, uint16_t value);   /* 定义在文件后半段 */
static int  ui_ctrl_clamp(int v, int lo, int hi);

#define MOD_DETAIL_VIEW_ROWS 11
#define MOD_DETAIL_MAX_ROWS  64

typedef enum {
    MI_NONE = 0,
    MI_BEEP,
    MI_TONE,
    MI_MUSIC_ON,
    MI_WIFI,
    MI_RF24_CH,
    MI_RF24_PA,
    MI_RF24_RETRY,
    MI_RF24_DELAY,
    MI_RF24_PIPE,
    MI_BACKLIGHT,
    MI_RGB,
    MI_BATT_DLG,       /* 不是左右改值，选中后按 L上 打开三选项对话框 */
    MI_RTC_CHG,        /* SD3078 充电开关：L上 打开二次确认框 */
    MI_EE_MAP,         /* AT24C02：L上 打开地址映射表 */
} mod_edit_t;

typedef struct {
    /* key 必须存副本：校准行是在函数里 snprintf 到栈缓冲再传进来的，
     * 存指针会在函数返回后变成悬空指针。 */
    char        key[28];
    char        val[40];
    uint16_t    color;
    uint8_t     edit;      /* mod_edit_t，0 = 只读 */
    int32_t     v;         /* 编辑用当前数值 */
} mod_row_t;

static mod_row_t s_mod_rows[MOD_DETAIL_MAX_ROWS];
static int       s_mod_row_count = 0;
/* 上一次已经画到屏上的行，用于每秒刷新时只重画变了的行 */
static mod_row_t s_mod_prev[MOD_DETAIL_MAX_ROWS];
static int       s_mod_prev_n = 0;
static int       s_mod_prev_sel = -1;
static int       s_mod_prev_top = -1;
static uint8_t   s_mod_rgb_preset = 0;
static bool      s_batt_dlg = false;
static int       s_batt_dlg_sel = 0;   /* 0=取消 1=不同电池 2=相同电池 */
static bool      s_rtc_chg_dlg = false; /* SD3078 充电二次确认框 */
static int       s_rtc_chg_sel = 1;     /* 0=确认 1=取消（和 draw_confirm_dlg 一致） */

static void mr_clear(void)
{
    s_mod_row_count = 0;
}

static mod_row_t *mr_new(const char *key, uint16_t color, uint8_t edit, int32_t v)
{
    if (s_mod_row_count >= MOD_DETAIL_MAX_ROWS) return NULL;
    mod_row_t *r = &s_mod_rows[s_mod_row_count++];
    snprintf(r->key, sizeof(r->key), "%s", (key && *key) ? key : "--");
    r->color = color;
    r->edit  = edit;
    r->v     = v;
    r->val[0] = '\0';
    return r;
}

static void mr_add(const char *key, const char *val, uint16_t color)
{
    mod_row_t *r = mr_new(key, color, MI_NONE, 0);
    if (r) snprintf(r->val, sizeof(r->val), "%s", (val && *val) ? val : "--");
}

static void mr_addf(const char *key, uint16_t color, const char *fmt, ...)
{
    mod_row_t *r = mr_new(key, color, MI_NONE, 0);
    if (!r) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(r->val, sizeof(r->val), fmt, ap);
    va_end(ap);
}

static void mr_edit(const char *key, const char *val, uint16_t color,
                    uint8_t edit, int32_t v)
{
    mod_row_t *r = mr_new(key, color, edit, v);
    if (r) snprintf(r->val, sizeof(r->val), "%s", (val && *val) ? val : "--");
}

/* 挂 I2C 的模块都先列这两根线 */
static void mr_add_i2c_pins(void)
{
    mr_add("GPIO10 SCL", "I2C时钟", UI_COLOR_VALUE);
    mr_add("GPIO9 SDA",  "I2C数据", UI_COLOR_VALUE);
}

/* ---------------- 各模块行内容 ---------------- */

static void mod_build_bmi160(void)
{
    bmi160_handle_t imu = bmi160_get_handle();
    char buf[40];
    uint8_t err = 0;
    bool ok = (imu != NULL);
    if (ok) bmi160_read_err_reg(imu, &err);

    mr_add_i2c_pins();
    snprintf(buf, sizeof(buf), "0x%02X", ok ? bmi160_get_addr(imu) : 0);
    mr_add("I2C地址", buf, ok ? UI_COLOR_VALUE : UI_COLOR_KEY_PRESS);

    snprintf(buf, sizeof(buf), "0x%02X %s", ok ? 0xD1 : 0, ok && err == 0 ? "OK" : "CHK");
    mr_add("WHO_AM_I", buf, ok ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);

    float temp = 0;
    if (ok) bmi160_read_temperature(imu, &temp);
    snprintf(buf, sizeof(buf), "%.1f C", temp);
    mr_add("芯片温度", buf, UI_COLOR_VALUE);

    float ax, ay, az, gx, gy, gz;
    ax = ay = az = gx = gy = gz = 0;
    if (ok) {
        bmi160_read_accel_g(imu, &ax, &ay, &az);
        bmi160_read_gyro_dps(imu, &gx, &gy, &gz);
    }
    snprintf(buf, sizeof(buf), "%.3f g", ax);
    mr_add("加速度X", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%.3f g", ay);
    mr_add("加速度Y", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%.3f g", az);
    mr_add("加速度Z", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%.2f /s", gx);
    mr_add("角速度X", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%.2f /s", gy);
    mr_add("角速度Y", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%.2f /s", gz);
    mr_add("角速度Z", buf, UI_COLOR_VALUE);

    uint8_t pmu = 0;
    bool pmu_ok = false;
    if (ok && bmi160_read_pmu_status(imu, &pmu) == ESP_OK) pmu_ok = true;
    snprintf(buf, sizeof(buf), "0x%02X", pmu);
    mr_add("PMU状态", buf, pmu_ok ? UI_COLOR_VALUE : UI_COLOR_KEY_PRESS);
}

static void mr_add_calib_axis(const char *name, uint16_t addr, const calib_axis_t *a)
{
    char key[24];
    if (!a) return;
    snprintf(key, sizeof(key), "0x%02X %s最小", addr, name);      mr_addf(key, UI_COLOR_VALUE, "%u", a->rmin);
    snprintf(key, sizeof(key), "0x%02X %s最大", (unsigned)(addr + 2), name); mr_addf(key, UI_COLOR_VALUE, "%u", a->rmax);
    snprintf(key, sizeof(key), "0x%02X %s中点", (unsigned)(addr + 4), name); mr_addf(key, UI_COLOR_VALUE, "%u", a->center);
    snprintf(key, sizeof(key), "0x%02X %s死区", (unsigned)(addr + 6), name); mr_addf(key, UI_COLOR_VALUE, "%u", a->dz);
}

static void mod_build_at24c02(void)
{
    uint8_t ee[0x68];
    bool ok = (at24c02_read(0x00, ee, sizeof(ee)) == ESP_OK);

    mr_add_i2c_pins();
    mr_add("I2C地址", "0x50", UI_COLOR_VALUE);
    mr_edit("地址映射", "查看", UI_COLOR_PRESS, MI_EE_MAP, 0);
    if (!ok) {
        mr_add("EEPROM", "读取失败", UI_COLOR_KEY_PRESS);
        return;
    }

    uint32_t magic, boot;
    memcpy(&magic, ee + 0x00, 4);
    memcpy(&boot,  ee + 0x04, 4);
    mr_addf("0x00 魔数", UI_COLOR_VALUE, "%08lX", (unsigned long)magic);
    mr_addf("0x04 次数", UI_COLOR_VALUE, "%lu", (unsigned long)boot);

    uint16_t wmagic;
    memcpy(&wmagic, ee + 0x08, 2);
    mr_addf("0x08 WiFi魔数", UI_COLOR_VALUE, "%04X", (unsigned)wmagic);
    mr_edit("0x0A WiFi开关", ee[0x0A] ? "开" : "关",
            UI_COLOR_VALUE, MI_WIFI, ee[0x0A]);

    /* 0x10..0x17：SD3078 纽扣电池长期档案 */
    uint16_t bmagic, bmv, bsmv, bday;
    memcpy(&bmagic, ee + 0x10, 2);
    memcpy(&bmv,     ee + 0x12, 2);
    memcpy(&bsmv,    ee + 0x14, 2);
    memcpy(&bday,    ee + 0x16, 2);
    mr_addf("0x10 电池魔数", UI_COLOR_VALUE, "%04X", (unsigned)bmagic);
    mr_addf("0x12 最新电压", UI_COLOR_VALUE, "%u", (unsigned)bmv);
    mr_addf("0x14 初始电压", UI_COLOR_VALUE, "%u", (unsigned)bsmv);
    mr_addf("0x16 起始日", UI_COLOR_VALUE, "%u", (unsigned)bday);

    static const int pa_dbm[4] = { -18, -12, -6, 0 };
    uint16_t nmagic;
    memcpy(&nmagic, ee + 0x18, 2);
    char val[16];
    mr_addf("0x18 2.4G魔数", UI_COLOR_VALUE, "%04X", (unsigned)nmagic);
    snprintf(val, sizeof(val), "%u", ee[0x1A]);
    mr_edit("0x1A 射频通道", val, UI_COLOR_VALUE, MI_RF24_CH, ee[0x1A]);
    snprintf(val, sizeof(val), "%ddBm", pa_dbm[ee[0x1B] & 3]);
    mr_edit("0x1B 发射功率", val, UI_COLOR_VALUE, MI_RF24_PA, ee[0x1B]);
    snprintf(val, sizeof(val), "%u", ee[0x1C]);
    mr_edit("0x1C 重传次数", val, UI_COLOR_VALUE, MI_RF24_RETRY, ee[0x1C]);
    uint16_t rd = (uint16_t)(ee[0x1D] | (ee[0x1E] << 8));
    snprintf(val, sizeof(val), "%u", rd);
    mr_edit("0x1D 重传间隔", val, UI_COLOR_VALUE, MI_RF24_DELAY, rd);
    snprintf(val, sizeof(val), "0x%02X", ee[0x1F]);
    mr_edit("0x1F 接收管道", val, UI_COLOR_VALUE, MI_RF24_PIPE, ee[0x1F]);

    uint16_t smagic;
    memcpy(&smagic, ee + 0x20, 2);
    mr_addf("0x20 开关魔数", UI_COLOR_VALUE, "%04X", (unsigned)smagic);
    mr_addf("0x22 开关校验", UI_COLOR_VALUE, "%02X", ee[0x22]);
    snprintf(val, sizeof(val), "%u%%", (unsigned)backlight_get_percent());
    mr_edit("0x23 背光", val, UI_COLOR_VALUE,
            MI_BACKLIGHT, backlight_get_percent());
    mr_edit("0x25 蜂鸣器", ee[0x25] ? "开" : "关",
            UI_COLOR_VALUE, MI_BEEP, ee[0x25]);
    snprintf(val, sizeof(val), "%s%u",
             ee[0x26] < 2 ? "低" : (ee[0x26] == 2 ? "中" : "高"), ee[0x26]);
    mr_edit("0x26 音调", val, UI_COLOR_VALUE, MI_TONE, ee[0x26]);
    if (ee[0x27] == 0) snprintf(val, sizeof(val), "关");
    else snprintf(val, sizeof(val), "开%u", (unsigned)(ee[0x27] - 1));
    mr_edit("0x27 开机音乐", val, UI_COLOR_VALUE, MI_MUSIC_ON, ee[0x27]);

    mr_addf("0x30 校准魔数", UI_COLOR_VALUE, "%02X", ee[0x30]);
    mr_addf("0x31 校准版本", UI_COLOR_VALUE, "%02X", ee[0x31]);
    mr_addf("0x32 校准校验", UI_COLOR_VALUE, "%02X", ee[0x32]);

    mr_add_calib_axis("左旋", 0x34, calib_axis(CAL_KNOB_L, 0));
    mr_add_calib_axis("右旋", 0x3C, calib_axis(CAL_KNOB_R, 0));
    mr_add_calib_axis("左杆X", 0x44, calib_axis(CAL_STICK_L, 0));
    mr_add_calib_axis("左杆Y", 0x4C, calib_axis(CAL_STICK_L, 1));
    mr_add_calib_axis("右杆X", 0x54, calib_axis(CAL_STICK_R, 0));
    mr_add_calib_axis("右杆Y", 0x5C, calib_axis(CAL_STICK_R, 1));

    uint8_t kinv = (uint8_t)((calib_inv(CAL_KNOB_L, 0) ? 1 : 0) |
                             (calib_inv(CAL_KNOB_R, 0) ? 2 : 0));
    uint8_t sinv = (uint8_t)((calib_inv(CAL_STICK_L, 0) ? 1 : 0) |
                             (calib_inv(CAL_STICK_L, 1) ? 2 : 0) |
                             (calib_inv(CAL_STICK_R, 0) ? 4 : 0) |
                             (calib_inv(CAL_STICK_R, 1) ? 8 : 0));
    uint8_t swp  = (uint8_t)((calib_swap(CAL_STICK_L) ? 1 : 0) |
                             (calib_swap(CAL_STICK_R) ? 2 : 0));
    mr_addf("0x64 旋钮反向", UI_COLOR_VALUE, "0x%02X", (unsigned)kinv);
    mr_addf("0x65 摇杆反向", UI_COLOR_VALUE, "0x%02X", (unsigned)sinv);
    mr_addf("0x66 摇杆交换", UI_COLOR_VALUE, "0x%02X", (unsigned)swp);
}

static void fmt_remain_days(int days, char *buf, size_t n)
{
    if (days < 0) snprintf(buf, n, "--");
    else if (days == 0) snprintf(buf, n, "已耗尽");
    else if (days >= 365) snprintf(buf, n, "%.1f年", (float)days / 365.0f);
    else snprintf(buf, n, "%d天", days);
}

static void mod_build_sd3078(void)
{
    sd3078_time_t t;
    bool t_ok = (sd3078_read_time(&t) == ESP_OK);
    uint16_t mv = 0;
    bool v_ok = (sd3078_read_vbat_mv(&mv) == ESP_OK);
    char buf[48];

    mr_add_i2c_pins();
    mr_add("I2C地址", "0x32", UI_COLOR_VALUE);
    mr_add("VBAT", "CR1220纽扣电池", UI_COLOR_VALUE);

    if (t_ok) {
        snprintf(buf, sizeof(buf), "%02d-%02d %02d:%02d:%02d",
                 t.month, t.day, t.hour, t.minute, t.second);
        mr_add("时间", buf, UI_COLOR_PRESS);
    } else {
        mr_add("时间", "未设置", UI_COLOR_KEY_PRESS);
    }

    if (v_ok) {
        snprintf(buf, sizeof(buf), "%u mV", mv);
        mr_add("VBAT电压", buf, UI_COLOR_VALUE);
    } else {
        mr_add("VBAT电压", "--", UI_COLOR_KEY_PRESS);
    }

    /* 纽扣电池充电开关：默认关，按 L上 弹二次确认框后再切换 */
    mr_edit("充电", power_mgmt_rtc_charge_enabled() ? "已开启" : "已关闭",
            UI_COLOR_PRESS, MI_RTC_CHG,
            power_mgmt_rtc_charge_enabled() ? 1 : 0);
    mr_add("晶振", "32.768kHz", UI_COLOR_VALUE);

    if (v_ok && mv > 0) {
        uint32_t pct = 0;
        if (mv >= 3000) pct = 100;
        else if (mv >= 1800) pct = (uint32_t)(mv - 1800) * 100 / 1200;
        snprintf(buf, sizeof(buf), "%u%% %.2fV", (unsigned)pct, mv / 1000.0f);
        mr_add("电池余量", buf,
               pct < 20 ? UI_COLOR_KEY_PRESS : UI_COLOR_VALUE);
    } else {
        mr_add("电池余量", "--", UI_COLOR_KEY_PRESS);
    }

    /* 长期档案：30 分钟采样一次，AT24C02 0x10 保存起始电压/起始日 */
    rtc_batt_info_t bi;
    rtc_batt_get(&bi);
    if (bi.valid) {
        const char *st = (bi.mv >= 3000) ? "良好"
                       : (bi.mv >= 2900) ? "一般"
                       : (bi.mv >= 2800) ? "偏低" : "低";
        mr_add("电池状态", st, UI_COLOR_VALUE);
        mr_addf("已用天数", UI_COLOR_VALUE, "%d天", bi.days_used);
        char rb[20];
        fmt_remain_days(bi.remain_days, rb, sizeof(rb));
        mr_add("预计剩余", rb, UI_COLOR_VALUE);
        mr_addf("置信度", UI_COLOR_VALUE, "%d%%", bi.confidence);
    } else {
        mr_add("电池状态", "--", UI_COLOR_KEY_PRESS);
        mr_add("已用天数", "--", UI_COLOR_KEY_PRESS);
        mr_add("预计剩余", "--", UI_COLOR_KEY_PRESS);
        mr_add("置信度", "--", UI_COLOR_KEY_PRESS);
    }
    mr_edit("更换电池?", "确认", UI_COLOR_PRESS, MI_BATT_DLG, 0);
}

static void mod_build_pca9555(void)
{
    uint16_t pca = 0xFFFF;
    bool ok = (pca9555_read_inputs(&pca) == ESP_OK);
    char buf[32];
    char label[8];

    mr_add_i2c_pins();
    mr_add("I2C地址", "0x20", UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "0x%04X", pca);
    mr_add("输入16位", buf, ok ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);
    mr_add("引脚扩展", "16bit IO", UI_COLOR_VALUE);
    mr_add("总线速率", "100kHz", UI_COLOR_VALUE);

    for (int i = 0; i < 16; i++) {
        uint8_t bit = ok ? (uint8_t)((pca >> i) & 1) : 0;
        snprintf(label, sizeof(label), "P%02d", i);
        mr_add(label, bit ? "1" : "0",
               (ok && bit) ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);
    }
}

static void mod_build_nrf24(void)
{
    char buf[32];
    uint8_t st = nrf24_read_status();
    uint8_t fifo = nrf24_read_fifo_status();
    uint8_t observe_tx = nrf24_read_observe_tx();

    mr_add("GPIO12 SCK",  "SPI时钟", UI_COLOR_VALUE);
    mr_add("GPIO11 MOSI", "SPI主出", UI_COLOR_VALUE);
    mr_add("GPIO13 MISO", "SPI主入", UI_COLOR_VALUE);
    mr_add("GPIO14 CSN",  "片选", UI_COLOR_VALUE);
    mr_add("GPIO15 CE",   "使能", UI_COLOR_VALUE);
    mr_add("GPIO16 IRQ",  "中断", UI_COLOR_VALUE);

    snprintf(buf, sizeof(buf), "0x%02X", st);
    mr_add("STATUS", buf, st != 0xFF ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);
    mr_add("当前模式", "STANDBY", UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "0x%02X / %u", fifo, observe_tx);
    mr_add("FIFO/ARD", buf, UI_COLOR_VALUE);

    /* 可改参数和 EEPROM 里的一致，改完立即生效并落盘 */
    uint8_t ee[8];
    if (at24c02_read(0x18, ee, sizeof(ee)) == ESP_OK) {
        snprintf(buf, sizeof(buf), "%u", ee[2]);
        mr_edit("射频通道", buf, UI_COLOR_VALUE, MI_RF24_CH, ee[2]);
        static const int nrf_pa_dbm[4] = { -18, -12, -6, 0 };
        snprintf(buf, sizeof(buf), "%ddBm", nrf_pa_dbm[ee[3] & 3]);
        mr_edit("发射功率", buf, UI_COLOR_VALUE, MI_RF24_PA, ee[3]);
        snprintf(buf, sizeof(buf), "%u", ee[4]);
        mr_edit("重传次数", buf, UI_COLOR_VALUE, MI_RF24_RETRY, ee[4]);
        uint16_t rd = (uint16_t)(ee[5] | (ee[6] << 8));
        snprintf(buf, sizeof(buf), "%uus", rd);
        mr_edit("重传间隔", buf, UI_COLOR_VALUE, MI_RF24_DELAY, rd);
        snprintf(buf, sizeof(buf), "0x%02X", ee[7]);
        mr_edit("接收管道", buf, UI_COLOR_VALUE, MI_RF24_PIPE, ee[7]);
    }
    mr_add("数据速率", "1Mbps GFSK", UI_COLOR_VALUE);
}

static void mod_build_wifi(void)
{
    wifi_state_t ws = wifi_link_state();
    bool en = wifi_link_enabled();

    mr_edit("WiFi开关", en ? "开" : "关",
            en ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS, MI_WIFI, en ? 1 : 0);

    const char *state_str = "--";
    if (ws == WIFI_ST_CONNECTED) state_str = "已连接";
    else if (ws == WIFI_ST_CONNECTING) state_str = "连接中";
    else if (ws == WIFI_ST_OFF) state_str = "关";
    else if (ws == WIFI_ST_FAIL) state_str = "失败";
    mr_add("连接状态", state_str,
           ws == WIFI_ST_CONNECTED ? UI_COLOR_PRESS : UI_COLOR_VALUE);

    mr_add("当前SSID", wifi_link_cur_ssid()[0] ? wifi_link_cur_ssid() : "(无)", UI_COLOR_VALUE);
    mr_add("记住SSID", wifi_link_last_ssid()[0] ? wifi_link_last_ssid() : "(无)", UI_COLOR_VALUE);
    mr_add("SNTP对时", wifi_link_clock_ready() ? "已同步" : "未同步",
           wifi_link_clock_ready() ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);
    mr_add("SD热点表", wifi_link_ap_status() > 0 ? "有" : "无", UI_COLOR_VALUE);
    mr_add("接线", "板载无外部", UI_COLOR_VALUE);
}

static void mod_build_ble(void)
{
    char buf[64];
    bool ready = ble_link_ready();

    mr_add("协议栈", ready ? "已初始化" : "未初始化",
           ready ? UI_COLOR_PRESS : UI_COLOR_KEY_PRESS);

    const char *mac = ble_link_own_mac_str();
    if (!mac) {
        snprintf(buf, sizeof(buf), "--");
    } else {
        size_t n = 0;
        for (const char *p = mac; *p && n + 1 < sizeof(buf); p++) {
            if (*p != ':') buf[n++] = *p;
        }
        buf[n] = '\0';
    }
    mr_add("MAC", buf, ready ? UI_COLOR_VALUE : UI_COLOR_KEY_PRESS);
    mr_add("当前身份", "PUBLIC", UI_COLOR_VALUE);
    mr_add("发射功率", "3dBm", UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%d", ble_link_bond_count());
    mr_add("配对设备", buf, UI_COLOR_VALUE);
    mr_add("接线", "板载无外部", UI_COLOR_VALUE);
}

static void mod_build_sdcard(void)
{
    FATFS *fs_ptr = NULL;
    DWORD nclst = 0;
    uint64_t total_bytes = 0, free_bytes = 0;
    bool ok = (f_getfree("0:", &nclst, &fs_ptr) == FR_OK && fs_ptr != NULL);
    char buf[32];

    mr_add("GPIO42 CLK",  "时钟22欧", UI_COLOR_VALUE);
    mr_add("GPIO38 CMD",  "命令", UI_COLOR_VALUE);
    mr_add("GPIO41 DAT0", "数据", UI_COLOR_VALUE);
    mr_add("挂载点", "/sdcard", UI_COLOR_VALUE);

    if (ok) {
        total_bytes = (uint64_t)fs_ptr->n_fatent * fs_ptr->csize * fs_ptr->ssize;
        free_bytes  = (uint64_t)nclst * fs_ptr->csize * fs_ptr->ssize;
        uint32_t total_mb = (uint32_t)(total_bytes / 1048576ULL);
        uint32_t free_mb  = (uint32_t)(free_bytes  / 1048576ULL);
        snprintf(buf, sizeof(buf), "%lu MB", (unsigned long)total_mb);
        mr_add("总容量", buf, UI_COLOR_VALUE);
        snprintf(buf, sizeof(buf), "%lu MB", (unsigned long)free_mb);
        mr_add("剩余", buf, UI_COLOR_VALUE);
        snprintf(buf, sizeof(buf), "%.1f%%",
                 total_bytes > 0 ? (1.0f - (float)free_bytes / (float)total_bytes) * 100.0f : 0);
        mr_add("已用", buf, UI_COLOR_VALUE);
    } else {
        mr_add("总容量", "--", UI_COLOR_KEY_PRESS);
        mr_add("剩余", "--", UI_COLOR_KEY_PRESS);
        mr_add("已用", "--", UI_COLOR_KEY_PRESS);
    }
    mr_add("接口", "SDMMC 1-bit", UI_COLOR_VALUE);
    mr_add("文件系统", "FAT32", UI_COLOR_VALUE);
}

static void mod_build_tft(void)
{
    char buf[32];

    mr_add("GPIO12 SCK",  "SPI时钟", UI_COLOR_VALUE);
    mr_add("GPIO11 MOSI", "SPI数据", UI_COLOR_VALUE);
    mr_add("GPIO18 CS",   "片选", UI_COLOR_VALUE);
    mr_add("GPIO21 DC",   "命令/数据", UI_COLOR_VALUE);
    mr_add("GPIO47 RST",  "复位", UI_COLOR_VALUE);
    mr_add("GPIO39 BLK",  "背光PWM", UI_COLOR_VALUE);

    mr_add("控制器", "ST7789", UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%d x %d", tft_width(), tft_height());
    mr_add("分辨率", buf, UI_COLOR_PRESS);
    mr_add("SPI速率", "40MHz DMA", UI_COLOR_VALUE);
    mr_add("帧缓存", "PSRAM", UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%d%%", backlight_get_percent());
    mr_edit("背光", buf, UI_COLOR_PRESS, MI_BACKLIGHT, backlight_get_percent());
}

static void mr_add_rgb_name(char *out, size_t n, uint8_t p)
{
    static const char *names[] = { "灭", "红", "绿", "蓝", "黄", "白" };
    snprintf(out, n, "%s", names[p <= 5 ? p : 0]);
}

static void mod_build_ws2812(void)
{
    char buf[16];

    mr_add("GPIO48 DIN", "灯珠数据", UI_COLOR_VALUE);
    mr_add("协议", "WS2812B", UI_COLOR_VALUE);
    mr_add("灯珠数量", ws2812_get_count() > 0 ? "1" : "0", UI_COLOR_VALUE);
    mr_add("颜色格式", "G-R-B 24bit", UI_COLOR_VALUE);
    mr_add("RMT外设", "TX", UI_COLOR_VALUE);
    mr_add_rgb_name(buf, sizeof(buf), s_mod_rgb_preset);
    mr_edit("RGB预设", buf, UI_COLOR_PRESS, MI_RGB, s_mod_rgb_preset);
}

static void mod_build_sys(void)
{
    char buf[48];

    mr_add("固件版本", FW_VERSION, UI_COLOR_PRESS);
    mr_add("编译日期", __DATE__, UI_COLOR_VALUE);
    mr_add("编译时间", __TIME__, UI_COLOR_VALUE);
    mr_add("芯片", "ESP32-S3", UI_COLOR_VALUE);

    uint32_t flash_bytes = 0;
    esp_flash_get_size(esp_flash_default_chip, &flash_bytes);
    uint32_t psram_bytes = (uint32_t)esp_psram_get_size();
    snprintf(buf, sizeof(buf), "%luMB/%luMB",
             (unsigned long)(flash_bytes >> 20), (unsigned long)(psram_bytes >> 20));
    mr_add("Flash配置", buf, UI_COLOR_VALUE);

    snprintf(buf, sizeof(buf), "%lu B", (unsigned long)esp_get_free_heap_size());
    mr_add("剩余堆", buf, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "%lu B",
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT));
    mr_add("最大连续堆", buf, UI_COLOR_VALUE);

    int64_t up = esp_timer_get_time() / 1000000;
    snprintf(buf, sizeof(buf), "%lld:%02d:%02d",
             (long long)(up / 3600), (int)((up % 3600) / 60), (int)(up % 60));
    mr_add("运行时长", buf, UI_COLOR_VALUE);

    const char *rr_str = "unknown";
    esp_reset_reason_t rr = esp_reset_reason();
    switch (rr) {
        case ESP_RST_POWERON: rr_str = "上电"; break;
        case ESP_RST_SW: rr_str = "软件"; break;
        case ESP_RST_PANIC: rr_str = "崩溃"; break;
        case ESP_RST_INT_WDT: rr_str = "中断看门狗"; break;
        case ESP_RST_TASK_WDT: rr_str = "任务看门狗"; break;
        case ESP_RST_WDT: rr_str = "看门狗"; break;
        case ESP_RST_BROWNOUT: rr_str = "欠压"; break;
        case ESP_RST_DEEPSLEEP: rr_str = "深睡唤醒"; break;
        case ESP_RST_USB: rr_str = "USB"; break;
        default: break;
    }
    mr_add("上次重启", rr_str, UI_COLOR_VALUE);
}

static void mod_detail_build(void)
{
    mr_clear();
    switch (s_mod_detail_idx) {
    case MOD_BMI160:  mod_build_bmi160();  break;
    case MOD_AT24C02: mod_build_at24c02(); break;
    case MOD_SD3078:  mod_build_sd3078();  break;
    case MOD_PCA9555: mod_build_pca9555(); break;
    case MOD_NRF24:   mod_build_nrf24();   break;
    case MOD_WIFI:    mod_build_wifi();    break;
    case MOD_BLE:     mod_build_ble();     break;
    case MOD_SDCARD:  mod_build_sdcard();  break;
    case MOD_TFT:     mod_build_tft();     break;
    case MOD_WS2812:  mod_build_ws2812();  break;
    case MOD_SYS:     mod_build_sys();     break;
    default: break;
    }
    if (s_mod_row_count <= 0) mr_add("错误", "无内容", UI_COLOR_KEY_PRESS);
}

/* ---------------- 绘制 ---------------- */

static void mod_detail_clamp(void)
{
    if (s_mod_row_count <= 0) {
        s_mod_dcur = 0;
        s_mod_dtop = 0;
        return;
    }
    s_mod_dcur = (s_mod_dcur % s_mod_row_count + s_mod_row_count) % s_mod_row_count;
    if (s_mod_dcur < s_mod_dtop) s_mod_dtop = s_mod_dcur;
    if (s_mod_dcur >= s_mod_dtop + MOD_DETAIL_VIEW_ROWS) {
        s_mod_dtop = s_mod_dcur - MOD_DETAIL_VIEW_ROWS + 1;
    }
    int max_top = (s_mod_row_count > MOD_DETAIL_VIEW_ROWS)
                ? s_mod_row_count - MOD_DETAIL_VIEW_ROWS : 0;
    if (s_mod_dtop > max_top) s_mod_dtop = max_top;
    if (s_mod_dtop < 0) s_mod_dtop = 0;
}

static void mod_detail_draw_page_indicator(void)
{
    if (s_mod_row_count <= 0) return;
    uint16_t w = tft_width();
    char pg[16];
    snprintf(pg, sizeof(pg), "%d/%d", s_mod_dcur + 1, s_mod_row_count);
    uint16_t pw = font_text_width(pg, UI_F_SM);
    tft_fill_rect((uint16_t)(w - 44), 6, (uint16_t)(w - 1), 22, UI_COLOR_PANEL);
    tft_show_string((uint16_t)(w - 4 - pw), 9, pg, UI_COLOR_TEXT, UI_COLOR_PANEL, UI_F_SM, 0);
}

static void mod_detail_draw_row_at(int idx, int slot, bool sel)
{
    if (idx < 0 || idx >= s_mod_row_count) return;
    uint16_t w = tft_width();
    bool scroll = (s_mod_row_count > MOD_DETAIL_VIEW_ROWS);
    uint16_t right = (uint16_t)(w - (scroll ? 9 : 4));
    mod_row_t *r = &s_mod_rows[idx];
    uint16_t y = (uint16_t)(MOD_DETAIL_ROW_Y0 + slot * MOD_DETAIL_ROW_H);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(2, (uint16_t)(y - 1), (uint16_t)(w - 1),
                  (uint16_t)(y + MOD_DETAIL_ROW_H - 2), bg);
    if (sel) tft_fill_rect(2, (uint16_t)(y + 3), 4,
                           (uint16_t)(y + MOD_DETAIL_ROW_H - 4), UI_COLOR_PRESS);

    uint16_t kw = font_text_width(r->key, UI_F_H2);
    uint16_t label_end = (uint16_t)(MOD_ROW_X0 + kw);
    font_draw_utf8(MOD_ROW_X0, y, r->key,
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    if (label_end + 4 >= right) return;
    uint16_t val_max = (uint16_t)(right - label_end - 4);
    char trimmed[48];
    fit_text(trimmed, sizeof(trimmed), r->val, val_max, UI_F_H2);
    uint16_t vw = font_text_width(trimmed, UI_F_H2);
    uint16_t vx = (uint16_t)(right - vw);
    if (vx < label_end + 4) vx = (uint16_t)(label_end + 4);
    /* 值颜色统一：可改 = 绿，只读 = 白（不再用状态色，避免误以为能点） */
    uint16_t vc = r->edit ? UI_COLOR_PRESS : UI_COLOR_VALUE;
    font_draw_utf8(vx, y, trimmed, vc, bg, UI_F_H2);
}

static bool mod_row_same(const mod_row_t *a, const mod_row_t *b)
{
    return a->color == b->color && a->edit == b->edit && a->v == b->v &&
           strcmp(a->key, b->key) == 0 && strcmp(a->val, b->val) == 0;
}

static void mod_detail_draw_rows(void)
{
    uint16_t w = tft_width();
    bool scroll = (s_mod_row_count > MOD_DETAIL_VIEW_ROWS);
    int view = (s_mod_row_count < MOD_DETAIL_VIEW_ROWS)
             ? s_mod_row_count : MOD_DETAIL_VIEW_ROWS;

    tft_fill_rect(0, MOD_DETAIL_ROW_Y0, (uint16_t)(w - 1),
                  (uint16_t)(MOD_DETAIL_ROW_Y0 + MOD_DETAIL_VIEW_ROWS * MOD_DETAIL_ROW_H - 1),
                  UI_COLOR_BG);

    for (int i = 0; i < view; i++) {
        int idx = s_mod_dtop + i;
        if (idx >= s_mod_row_count) break;
        mod_detail_draw_row_at(idx, i, idx == s_mod_dcur);
    }

    /* 右侧滚动条：滑块 = 当前 11 行视口 */
    uint16_t sb_x = (uint16_t)(w - 6);
    uint16_t body_bottom = (uint16_t)(MOD_DETAIL_ROW_Y0 + MOD_DETAIL_VIEW_ROWS * MOD_DETAIL_ROW_H - 1);
    /* 不滚动的时候千万别清这条：值右对齐到 w-4，滚动条槽在 w-6..w-4，
     * 会正好把最后一个字符最右边的 2 列擦掉（"0x20" 看起来像 "0x2C"）。 */
    if (scroll) {
        tft_fill_rect(sb_x, MOD_DETAIL_ROW_Y0, (uint16_t)(sb_x + 2), body_bottom, UI_COLOR_PANEL);
        int view_h = MOD_DETAIL_VIEW_ROWS * MOD_DETAIL_ROW_H;
        int total  = s_mod_row_count * MOD_DETAIL_ROW_H;
        int th = view_h * view_h / total;
        if (th < 14) th = 14;
        int ty = MOD_DETAIL_ROW_Y0 + s_mod_dtop * MOD_DETAIL_ROW_H * view_h / total;
        if (ty + th > body_bottom + 1) ty = body_bottom + 1 - th;
        if (ty < MOD_DETAIL_ROW_Y0) ty = MOD_DETAIL_ROW_Y0;
        tft_fill_rect(sb_x, (uint16_t)ty, (uint16_t)(sb_x + 2),
                      (uint16_t)(ty + th - 1), UI_COLOR_FRAME);
    }
}

static void mod_detail_draw_footer(void)
{
}

/* ---- 「电池已更换?」三选项对话框：样式照搬清除开机次数的确认框 ---- */
static void draw_batt_dlg(void)
{
    const uint16_t x1 = 14, x2 = 155, y1 = 72, y2 = 240;

    tft_fill_rect(x1, y1, x2, y2, UI_COLOR_FRAME);
    tft_fill_rect((uint16_t)(x1 + 2), (uint16_t)(y1 + 2),
                  (uint16_t)(x2 - 2), (uint16_t)(y2 - 2), UI_COLOR_PANEL);

    const char *title = "电池已更换?";
    uint16_t tw = font_text_width(title, UI_F_H2);
    font_draw_utf8((uint16_t)((tft_width() - tw) / 2), (uint16_t)(y1 + 12),
                   title, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H2);

    const char *labels[3] = { "取消", "不同电池", "相同电池" };
    for (int i = 0; i < 3; i++) {
        bool on = (i == s_batt_dlg_sel);
        uint16_t bx1 = 24, bx2 = 145;
        uint16_t by1 = (uint16_t)(y1 + 42 + i * 34);
        uint16_t by2 = (uint16_t)(by1 + 26);
        uint16_t fg = on ? UI_COLOR_PRESS : UI_COLOR_TEXT;
        uint16_t bg = on ? UI_COLOR_PANEL : UI_COLOR_BG;

        tft_fill_rect(bx1, by1, bx2, by2, bg);
        tft_draw_rect(bx1, by1, bx2, by2, on ? UI_COLOR_PRESS : UI_COLOR_FRAME);
        if (on) {
            tft_draw_rect((uint16_t)(bx1 + 1), (uint16_t)(by1 + 1),
                          (uint16_t)(bx2 - 1), (uint16_t)(by2 - 1), UI_COLOR_PRESS);
        }
        uint16_t lw = font_text_width(labels[i], UI_F_H2);
        font_draw_utf8((uint16_t)(bx1 + (bx2 - bx1 + 1 - lw) / 2),
                       (uint16_t)(by1 + 5), labels[i], fg, bg, UI_F_H2);
    }
}

static void batt_dlg_step(void)
{
    bool up   = key_nav_up();
    bool down = key_nav_down();
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    if (up) {
        s_batt_dlg_sel = (s_batt_dlg_sel + 2) % 3;
        draw_batt_dlg();
    }
    if (down) {
        s_batt_dlg_sel = (s_batt_dlg_sel + 1) % 3;
        draw_batt_dlg();
    }

    if (key_ok()) {
        int sel = s_batt_dlg_sel;
        s_batt_dlg = false;
        if (sel == 1) {
            rtc_batt_new_battery();
        } else if (sel == 2) {
            rtc_batt_same_battery();
        }
        beep_request(sel == 0 ? 1 : 2);
        draw_modules_detail();
    } else if (key_back()) {
        s_batt_dlg = false;
        beep_request(1);
        draw_modules_detail();
    }
}

/* SD3078 充电开关：和「清除开机次数」一样的二次确认框。
 * sel=0 确认 / sel=1 取消（draw_confirm_dlg 的约定），默认停在取消。 */
static void rtc_chg_dlg_step(void)
{
    bool up   = key_nav_up();
    bool down = key_nav_down();
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    bool target = !power_mgmt_rtc_charge_enabled();
    const char *title = target ? "开启RTC充电?" : "关闭RTC充电?";

    if (up && s_rtc_chg_sel != 1) {
        s_rtc_chg_sel = 1;
        draw_confirm_dlg(title, s_rtc_chg_sel);
        beep_request(1);
    }
    if (down && s_rtc_chg_sel != 0) {
        s_rtc_chg_sel = 0;
        draw_confirm_dlg(title, s_rtc_chg_sel);
        beep_request(1);
    }

    if (key_ok()) {
        bool do_it = (s_rtc_chg_sel == 0);
        s_rtc_chg_dlg = false;
        if (do_it) {
            power_mgmt_set_rtc_charge(target);
            /* 跟随 power_mgmt 的实际状态，不能用 target：
             * CR1220 不可充，target=开 会被 power_mgmt 拒绝成「关」，
             * 若这里仍按 target 调 enable_charge()，硬件就真的开始充电了。 */
            bool real = power_mgmt_rtc_charge_enabled();
            if (real) {
                sd3078_enable_charge();
            } else {
                sd3078_disable_charge();
            }
            ESP_LOGI(TAG, "SD3078 充电 -> %s（请求=%s）",
                     real ? "开" : "关", target ? "开" : "关");
            beep_request(2);
        } else {
            beep_request(1);
        }
        draw_modules_detail();
        return;
    }
    if (key_back()) {
        s_rtc_chg_dlg = false;
        beep_request(1);
        draw_modules_detail();
    }
}

static void draw_modules_detail(void)
{
    if (s_mod_detail_idx == MOD_AT24C02) {
        enter_ee_map();
        return;
    }
    if (s_mod_detail_idx == MOD_PCA9555) {
        enter_pca_table();
        return;
    }

    s_batt_dlg = false;
    s_rtc_chg_dlg = false;
    bool ok = s_mod_detect[s_mod_detail_idx]();
    ESP_LOGI(TAG, "模块详情：%s", s_mod_name[s_mod_detail_idx]);

    char title[48];
    snprintf(title, sizeof(title), "%s %s", s_mod_name[s_mod_detail_idx], mod_status_tag(ok));

    /* 读 EEPROM/SD + 逐行画字都算“UI 忙”，截屏要等这一整轮结束 */
    uart_ctrl_set_ui_busy(true);
    mod_detail_build();
    mod_detail_clamp();

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    /* 模块名 + 状态在 24 号下容易超出 170px，详情页标题统一用 16 号 */
    draw_header_h2(title);
    mod_detail_draw_page_indicator();
    mod_detail_draw_rows();
    mod_detail_draw_footer();

    if (s_mod_detail_idx == MOD_PCA9555) {
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);

    s_mod_prev_n   = s_mod_row_count;
    s_mod_prev_sel = s_mod_dcur;
    s_mod_prev_top = s_mod_dtop;
    memcpy(s_mod_prev, s_mod_rows, sizeof(mod_row_t) * (size_t)s_mod_row_count);
    uart_ctrl_set_ui_busy(false);
}

/* 改当前选中行的值；返回 true 表示确实改了 */
static bool mod_detail_adjust(int dir)
{
    if (s_mod_dcur < 0 || s_mod_dcur >= s_mod_row_count) return false;
    mod_row_t *r = &s_mod_rows[s_mod_dcur];
    if (!r->edit) return false;

    switch (r->edit) {
    case MI_BEEP:
        ui_ctrl_set(0, r->v ? 0 : 1);
        break;
    case MI_TONE: {
        int v = (int)(r->v + (dir > 0 ? 1 : -1));
        if (v < 0) v = 4;
        if (v > 4) v = 0;
        ui_ctrl_set(1, (uint16_t)v);
        break;
    }
    case MI_MUSIC_ON:
        ui_ctrl_set(3, r->v ? 0 : 1);
        break;
    case MI_WIFI:
        ui_ctrl_set(5, wifi_link_enabled() ? 0 : 1);
        break;
    case MI_RF24_CH: {
        int v = ui_ctrl_clamp((int)r->v + dir, 0, 124);
        ui_ctrl_set(6, (uint16_t)v);
        break;
    }
    case MI_RF24_PA: {
        int v = ui_ctrl_clamp((int)r->v + dir, 0, 3);
        ui_ctrl_set(7, (uint16_t)v);
        break;
    }
    case MI_RF24_RETRY: {
        int v = ui_ctrl_clamp((int)r->v + dir, 0, 15);
        ui_ctrl_set(8, (uint16_t)v);
        break;
    }
    case MI_RF24_DELAY: {
        static const uint16_t steps[8] = { 250, 500, 750, 1000, 1500, 2000, 3000, 4000 };
        int idx = 0;
        for (int i = 0; i < 8; i++) if (steps[i] == r->v) { idx = i; break; }
        idx = ui_ctrl_clamp(idx + dir, 0, 7);
        ui_ctrl_set(9, (uint16_t)idx);
        break;
    }
    case MI_RF24_PIPE: {
        int v = ui_ctrl_clamp((int)r->v + dir, 1, 0x3F);
        ui_ctrl_set(10, (uint16_t)v);
        break;
    }
    case MI_BACKLIGHT: {
        int v = ui_ctrl_clamp((int)backlight_get_percent() + dir * 5, 4, 100);
        ui_ctrl_set(2, (uint16_t)v);
        break;
    }
    case MI_RGB: {
        int v = ((int)s_mod_rgb_preset + (dir > 0 ? 1 : -1) + 6) % 6;
        s_mod_rgb_preset = (uint8_t)v;
        ui_ctrl_set(11, (uint16_t)v);
        break;
    }
    default:
        return false;
    }
    return true;
}

static void mod_detail_refresh_body(void)
{
    /* 注意：这里是和"上一次真正画到屏上的状态"比，不能读当前 s_mod_dcur —
     * 按键处理已经把它改过了，读当前值会永远认为选中没变。 */
    int old_n   = s_mod_prev_n;
    int old_sel = s_mod_prev_sel;
    int old_top = s_mod_prev_top;

    uart_ctrl_set_ui_busy(true);
    mod_detail_build();
    mod_detail_clamp();

    /* 行数或视口位置变了才整块重画；否则只重画选中变化和值变化的行，
     * 静态页（比如 AT24C02）每秒 0 次 SD 读字模，既不闪也不卡。 */
    bool full = (old_n != s_mod_row_count) ||
                (old_top != s_mod_dtop) ||
                (old_sel < 0);

    if (full) {
        mod_detail_draw_page_indicator();
        mod_detail_draw_rows();
    } else {
        int view = (s_mod_row_count < MOD_DETAIL_VIEW_ROWS)
                 ? s_mod_row_count : MOD_DETAIL_VIEW_ROWS;
        if (old_sel != s_mod_dcur) {
            if (old_sel >= s_mod_dtop && old_sel < s_mod_dtop + view)
                mod_detail_draw_row_at(old_sel, old_sel - s_mod_dtop, false);
            if (s_mod_dcur >= s_mod_dtop && s_mod_dcur < s_mod_dtop + view)
                mod_detail_draw_row_at(s_mod_dcur, s_mod_dcur - s_mod_dtop, true);
        }
        for (int i = 0; i < view; i++) {
            int idx = s_mod_dtop + i;
            if (idx >= s_mod_row_count) break;
            if (idx < old_n && !mod_row_same(&s_mod_rows[idx], &s_mod_prev[idx])) {
                mod_detail_draw_row_at(idx, i, idx == s_mod_dcur);
            } else if (idx >= old_n) {
                mod_detail_draw_row_at(idx, i, idx == s_mod_dcur);
            }
        }
        if (old_sel != s_mod_dcur) mod_detail_draw_page_indicator();
    }

    if (s_mod_detail_idx == MOD_PCA9555) {
    }

    s_mod_prev_n   = s_mod_row_count;
    s_mod_prev_sel = s_mod_dcur;
    s_mod_prev_top = s_mod_dtop;
    memcpy(s_mod_prev, s_mod_rows, sizeof(mod_row_t) * (size_t)s_mod_row_count);
    uart_ctrl_set_ui_busy(false);
}

static void modules_detail_step(uint32_t now_ms, bool combo_fired)
{
    uint32_t now = (uint32_t)(now_ms & 0xFFFFFFFF);
    bool dirty = false;

    /* 电池/充电对话框是模态的：只处理它自己的按键 */
    if (s_batt_dlg) {
        batt_dlg_step();
        return;
    }
    if (s_rtc_chg_dlg) {
        rtc_chg_dlg_step();
        return;
    }

    if (key_nav_up()) {
        s_mod_dcur--;
        mod_detail_clamp();
        dirty = true;
        beep_request(1);
        ESP_LOGI(TAG, "详情选中 %d/%d", s_mod_dcur + 1, s_mod_row_count);
    }
    if (key_nav_down()) {
        s_mod_dcur++;
        mod_detail_clamp();
        dirty = true;
        beep_request(1);
        ESP_LOGI(TAG, "详情选中 %d/%d", s_mod_dcur + 1, s_mod_row_count);
    }
    bool k_right = key_inc();
    bool k_left  = key_dec();
    key_flush_unused();
    if (k_right || k_left) {
        int dir = k_right ? 1 : -1;
        if (mod_detail_adjust(dir)) {
            dirty = true;
            beep_request(1);
        }
    }

    /* 「更换电池?」/「充电」/「地址映射」行：R上执行动作 */
    if (key_ok()) {
        if (s_mod_dcur >= 0 && s_mod_dcur < s_mod_row_count) {
            uint8_t ed = s_mod_rows[s_mod_dcur].edit;
            if (ed == MI_BATT_DLG) {
                s_batt_dlg = true;
                s_batt_dlg_sel = 0;         /* 默认停留在「取消」 */
                beep_request(1);
                draw_batt_dlg();
                return;
            }
            if (ed == MI_RTC_CHG) {
                s_rtc_chg_dlg = true;
                s_rtc_chg_sel = 1;          /* 默认「取消」 */
                beep_request(1);
                draw_confirm_dlg(power_mgmt_rtc_charge_enabled()
                                     ? "关闭RTC充电?" : "开启RTC充电?",
                                 s_rtc_chg_sel);
                return;
            }
            if (ed == MI_EE_MAP) {
                enter_ee_map();
                return;
            }
        }
    }

    /* 截屏会先拷一整帧快照：这期间别重画，否则快照可能截到半张 */
    if (!uart_ctrl_is_dumping() && now - s_mod_last_refresh >= MOD_REFRESH_MS) {
        s_mod_last_refresh = now;
        dirty = true;
    }

    if (dirty) {
        if (uart_ctrl_is_dumping()) {
            /* 截屏中：只重建数据，不碰帧缓存 */
            mod_detail_build();
            mod_detail_clamp();
        } else {
            mod_detail_refresh_body();
        }
    }

    if (combo_fired || key_back()) {
        beep_request(1);
        s_state = UI_STATE_MODULES_LIST;
        clear_key_state();
        draw_modules_list();
        ESP_LOGI(TAG, "离开 模块详情 -> 子菜单");
        return;
    }
    update_bar(0);
}


static void enter_modules_info(void)
{
    s_state = UI_STATE_MODULES_LIST;
    s_mod_sel = 0;
    s_mod_top = 0;
    s_mod_list_ms = 0;          /* 进页面强制刷新一次状态 */
    clear_key_state();
    draw_modules_list();
    beep_request(1);
    ESP_LOGI(TAG, "进入 模块信息");
}

/* ================================================================
 *  AT24C02 地址分配表（模块信息 > AT24C02）
 *
 *  前三行保留引脚：GPIO10 SCL / GPIO9 SDA / I2C 地址。
 *  下面是一张三列表：
 *    地址列：每行一个地址（00,01,02,...87），连续显示，每行都有横线
 *    名称列：按条目纵向合并，文字在合并格上下左右居中
 *    数值列：同名称列，按条目纵向合并
 *  未使用的地址：名称和数值列各占独立一格（占一行），内部空着
 *  地址列横线每行都画；名称/数值列横线只在合并格底部画
 *  右侧滚动条，R上/R下 滚动（每次 4 行），L下 返回模块列表。
 * ================================================================ */
typedef struct {
    uint8_t     start;
    uint8_t     len;
    const char *name;
} ee_map_entry_t;

static const ee_map_entry_t s_ee_map[] = {
    { 0x00, 4, "开机魔数" },
    { 0x04, 4, "开机次数" },
    { 0x08, 2, "WiFi魔数" },
    { 0x0A, 1, "WiFi开关" },
    { 0x10, 2, "电池魔数" },
    { 0x12, 2, "最新电压" },
    { 0x14, 2, "初始电压" },
    { 0x16, 2, "起始日" },
    { 0x18, 2, "2.4G魔数" },
    { 0x1A, 1, "射频通道" },
    { 0x1B, 1, "发射功率" },
    { 0x1C, 1, "重传次数" },
    { 0x1D, 2, "重传间隔" },
    { 0x1F, 1, "接收管道" },
    { 0x20, 2, "开关魔数" },
    { 0x22, 1, "开关校验" },
    { 0x23, 1, "背光" },
    { 0x25, 1, "蜂鸣器" },
    { 0x26, 1, "音调" },
    { 0x27, 1, "开机音乐" },
    { 0x28, 2, "蓝牙后缀" },
    { 0x30, 1, "校准魔数" },
    { 0x31, 1, "校准版本" },
    { 0x32, 1, "校准校验" },
    { 0x34, 2, "左旋钮最小" },
    { 0x36, 2, "左旋钮最大" },
    { 0x38, 2, "左旋钮中位" },
    { 0x3A, 2, "左旋钮死区" },
    { 0x3C, 2, "右旋钮最小" },
    { 0x3E, 2, "右旋钮最大" },
    { 0x40, 2, "右旋钮中位" },
    { 0x42, 2, "右旋钮死区" },
    { 0x44, 2, "左杆X最小" },
    { 0x46, 2, "左杆X最大" },
    { 0x48, 2, "左杆X中位" },
    { 0x4A, 2, "左杆X死区" },
    { 0x4C, 2, "左杆Y最小" },
    { 0x4E, 2, "左杆Y最大" },
    { 0x50, 2, "左杆Y中位" },
    { 0x52, 2, "左杆Y死区" },
    { 0x54, 2, "右杆X最小" },
    { 0x56, 2, "右杆X最大" },
    { 0x58, 2, "右杆X中位" },
    { 0x5A, 2, "右杆X死区" },
    { 0x5C, 2, "右杆Y最小" },
    { 0x5E, 2, "右杆Y最大" },
    { 0x60, 2, "右杆Y中位" },
    { 0x62, 2, "右杆Y死区" },
    { 0x64, 1, "反向L1" },
    { 0x65, 1, "反向L2" },
    { 0x66, 1, "反向L3" },
    { 0x68, 8, "电源配置" },
    { 0x70, 8, "续航校准" },
    { 0x78, 8, "放电会话" },
    { 0x80, 2, "充电魔数" },
    { 0x82, 1, "充电校验" },
    { 0x83, 1, "RTC充电" },
};

#define EE_MAP_COUNT    ((int)(sizeof(s_ee_map) / sizeof(s_ee_map[0])))
#define EE_TOTAL_ADDR   0x88
#define EE_VIEW_ROWS    8
#define EE_ROW_H        24
#define EE_ROW_Y0       100
#define EE_COL_A0       0
#define EE_COL_A1       24
#define EE_COL_N0       24
#define EE_COL_N1       104
#define EE_COL_V0       104
#define EE_COL_V1       164      /* 数值列 60px：容得下 8 位十六进制(A5A5A5A5) */

static int s_ee_row = 0;

/** 这个地址属于哪个条目范围（起始地址或中间字节都算）；返回条目索引，否则 -1 */
static int ee_entry_of(int addr)
{
    for (int i = 0; i < EE_MAP_COUNT; i++) {
        int start = s_ee_map[i].start;
        if (addr >= start && addr < start + s_ee_map[i].len) return i;
    }
    return -1;
}

static uint16_t ee_get_u16(const uint8_t *ee, int off)
{
    return (uint16_t)(ee[off] | ((uint16_t)ee[off + 1] << 8));
}

static uint32_t ee_get_u32(const uint8_t *ee, int off)
{
    return (uint32_t)ee[off] | ((uint32_t)ee[off + 1] << 8) |
           ((uint32_t)ee[off + 2] << 16) | ((uint32_t)ee[off + 3] << 24);
}

/** 按条目的起始地址格式化数值 */
static void ee_value_str(const uint8_t *ee, bool ok, int start, char *buf, size_t n)
{
    if (!ok) { snprintf(buf, n, "--"); return; }

    switch (start) {
    case 0x00: snprintf(buf, n, "%08lX", (unsigned long)ee_get_u32(ee, 0x00)); break;
    case 0x04: snprintf(buf, n, "%lu",   (unsigned long)ee_get_u32(ee, 0x04)); break;
    case 0x08: snprintf(buf, n, "%04X",  (unsigned)ee_get_u16(ee, 0x08));     break;
    case 0x0A: snprintf(buf, n, "%s", ee[0x0A] ? "开" : "关");               break;
    case 0x10: snprintf(buf, n, "%04X",  (unsigned)ee_get_u16(ee, 0x10));     break;
    case 0x12: snprintf(buf, n, "%u",    (unsigned)ee_get_u16(ee, 0x12));     break;
    case 0x14: snprintf(buf, n, "%u",    (unsigned)ee_get_u16(ee, 0x14));     break;
    case 0x16: snprintf(buf, n, "%u",    (unsigned)ee_get_u16(ee, 0x16));     break;
    case 0x18: snprintf(buf, n, "%04X",  (unsigned)ee_get_u16(ee, 0x18));     break;
    case 0x1A: snprintf(buf, n, "%u",    (unsigned)ee[0x1A]);                 break;
    case 0x1B: {
        static const int pa_dbm[4] = { -18, -12, -6, 0 };
        snprintf(buf, n, "%ddBm", pa_dbm[ee[0x1B] & 3]); break;
    }
    case 0x1C: snprintf(buf, n, "%u", (unsigned)ee[0x1C]); break;
    case 0x1D: snprintf(buf, n, "%u", (unsigned)ee_get_u16(ee, 0x1D)); break;
    case 0x1F: snprintf(buf, n, "0x%02X", ee[0x1F]); break;
    case 0x20: snprintf(buf, n, "%04X", (unsigned)ee_get_u16(ee, 0x20)); break;
    case 0x22: snprintf(buf, n, "%02X", ee[0x22]); break;
    case 0x23: snprintf(buf, n, "%u%%", (unsigned)backlight_get_percent()); break;
    case 0x25: snprintf(buf, n, "%s", ee[0x25] ? "开" : "关"); break;
    case 0x26: snprintf(buf, n, "%u", (unsigned)ee[0x26]); break;
    case 0x27:
        if (ee[0x27] == 0) snprintf(buf, n, "关");
        else snprintf(buf, n, "开%u", (unsigned)(ee[0x27] - 1));
        break;
    case 0x28:
        if (ee[0x28] == 'B') snprintf(buf, n, "ESP_0x%02X", (unsigned)ee[0x29]);
        else snprintf(buf, n, "未设置");
        break;
    case 0x30: snprintf(buf, n, "%02X", ee[0x30]); break;
    case 0x31: snprintf(buf, n, "%02X", ee[0x31]); break;
    case 0x32: snprintf(buf, n, "%02X", ee[0x32]); break;
    case 0x34: case 0x36: case 0x38: case 0x3A:
    case 0x3C: case 0x3E: case 0x40: case 0x42:
    case 0x44: case 0x46: case 0x48: case 0x4A:
    case 0x4C: case 0x4E: case 0x50: case 0x52:
    case 0x54: case 0x56: case 0x58: case 0x5A:
    case 0x5C: case 0x5E: case 0x60: case 0x62:
        snprintf(buf, n, "%u", (unsigned)ee_get_u16(ee, start)); break;
    case 0x64: case 0x65: case 0x66:
        snprintf(buf, n, "%02X", ee[start]); break;
    case 0x68: case 0x70: case 0x78:
        snprintf(buf, n, "%04X", (unsigned)ee_get_u16(ee, start)); break;
    case 0x80: snprintf(buf, n, "%04X", (unsigned)ee_get_u16(ee, 0x80)); break;
    case 0x82: snprintf(buf, n, "%02X", ee[0x82]); break;
    case 0x83: snprintf(buf, n, "%s", ee[0x83] ? "开" : "关"); break;
    default:   snprintf(buf, n, "--"); break;
    }
}

static bool ee_str_is_ascii(const char *s)
{
    while (*s) {
        if ((unsigned char)*s >= 0x80) return false;
        s++;
    }
    return true;
}

/** 前三行：左侧标签 + 右侧值 */
static void ee_draw_pin_row(uint16_t y, const char *key, const char *val)
{
    font_draw_utf8(6, y, key, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    uint16_t vw = font_text_width(val, UI_F_H2);
    font_draw_utf8((uint16_t)(EE_COL_V1 - vw), y, val,
                   UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
}

static void draw_ee_map(void)
{
    int max_row = (EE_TOTAL_ADDR > EE_VIEW_ROWS) ? EE_TOTAL_ADDR - EE_VIEW_ROWS : 0;
    if (s_ee_row > max_row) s_ee_row = max_row;
    if (s_ee_row < 0) s_ee_row = 0;

    uint8_t ee[EE_TOTAL_ADDR];
    bool ok = (at24c02_read(0x00, ee, sizeof(ee)) == ESP_OK);

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    char title[32];
    snprintf(title, sizeof(title), "AT24C02 %s",
             mod_status_tag(s_mod_detect[MOD_AT24C02]()));
    draw_header_h2(title);

    ee_draw_pin_row(36, "GPIO10 SCL", "I2C时钟");
    ee_draw_pin_row(56, "GPIO9 SDA",  "I2C数据");
    ee_draw_pin_row(76, "I2C地址",   "0x50");
    uint16_t grid = UI_COLOR_VALUE;      /* 地址和网格线统一用白色 */
    uint16_t y1 = EE_ROW_Y0;
    uint16_t y2 = (uint16_t)(EE_ROW_Y0 + EE_VIEW_ROWS * EE_ROW_H - 1);

    /* 先清空表格区，再画网格线，最后画字。字用背景色填充自己的矩形，
     * 所以必须在网格线之后画，否则竖线会压掉字符边缘。 */
    tft_fill_rect(EE_COL_A0, 96, EE_COL_V1, y2, UI_COLOR_BG);

    tft_draw_line(EE_COL_A0, 96, EE_COL_V1, 96, grid);          /* 表头分隔线 */
    tft_draw_line(EE_COL_A0, y1, EE_COL_A0, y2, grid);          /* 左外框 */
    tft_draw_line(EE_COL_V1, y1, EE_COL_V1, y2, grid);          /* 右外框 */
    tft_draw_line(EE_COL_A0, y2, EE_COL_V1, y2, grid);          /* 底边 */
    tft_draw_line(EE_COL_A1, y1, EE_COL_A1, y2, grid);          /* 地址/名称分隔 */
    tft_draw_line(EE_COL_N1, y1, EE_COL_N1, y2, grid);          /* 名称/数值分隔 */

    /* 横线：地址列每行一条；名称/数值列只在条目结束（或空地址）画一条，
     * 合并单元格内部保持干净。 */
    for (int r = 0; r < EE_VIEW_ROWS; r++) {
        int addr = s_ee_row + r;
        if (addr >= EE_TOTAL_ADDR) break;
        uint16_t row_bot = (uint16_t)(EE_ROW_Y0 + r * EE_ROW_H + EE_ROW_H);
        if (row_bot >= y2) continue;
        tft_draw_line(EE_COL_A0, row_bot, EE_COL_A1, row_bot, grid);
        int ei = ee_entry_of(addr);
        if (ei < 0 || addr == s_ee_map[ei].start + s_ee_map[ei].len - 1) {
            tft_draw_line(EE_COL_N0, row_bot, EE_COL_V1, row_bot, grid);
        }
    }

    /* 地址列（白色） */
    for (int r = 0; r < EE_VIEW_ROWS; r++) {
        int addr = s_ee_row + r;
        if (addr >= EE_TOTAL_ADDR) break;
        char ab[4];
        snprintf(ab, sizeof(ab), "%02X", (unsigned)addr);
        tft_show_string((uint16_t)(EE_COL_A0 + (EE_COL_A1 - EE_COL_A0 - 16) / 2),
                        (uint16_t)(EE_ROW_Y0 + r * EE_ROW_H + (EE_ROW_H - UI_F_H2) / 2),
                        ab, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);
    }

    /* 合并单元格的名称/数值：只画可见部分，文字在可见区域里居中。
     * 以前从条目起点算 gy2，条目很长时会把背景和文字画到进度条/调试行上。 */
    for (int i = 0; i < EE_MAP_COUNT; i++) {
        int start = s_ee_map[i].start;
        int last  = start + s_ee_map[i].len - 1;
        int vs = (start > s_ee_row) ? start : s_ee_row;
        int ve = last;
        int view_last = s_ee_row + EE_VIEW_ROWS - 1;
        if (ve > view_last) ve = view_last;
        if (vs > ve) continue;

        uint16_t gy1 = (uint16_t)(EE_ROW_Y0 + (vs - s_ee_row) * EE_ROW_H);
        uint16_t gy2 = (uint16_t)(EE_ROW_Y0 + (ve - s_ee_row + 1) * EE_ROW_H - 1);

        /* 名称 */
        {
            char nm[40];
            fit_text(nm, sizeof(nm), s_ee_map[i].name,
                     (uint16_t)(EE_COL_N1 - EE_COL_N0 - 8), UI_F_H2);
            uint16_t nw = font_text_width(nm, UI_F_H2);
            uint16_t nx = (uint16_t)(EE_COL_N0 + (EE_COL_N1 - EE_COL_N0 - nw) / 2);
            int ny = (int)gy1 + ((int)(gy2 - gy1 + 1) - UI_F_H2) / 2;
            if (ny < (int)gy1) ny = gy1;
            if (ny + UI_F_H2 > (int)gy2 + 1) ny = (int)gy2 + 1 - UI_F_H2;
            font_draw_utf8(nx, (uint16_t)ny, nm,
                           UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
        }

        /* 数值 */
        {
            char vv[24];
            ee_value_str(ee, ok, start, vv, sizeof(vv));
            /* 数值列宽 60px。按实际像素宽选字号：
             *   "A5A5A5A5"（8 位十六进制）用 12 号（每字符约 7px，共 56px）
             *   "0x50"、"176" 这些用 16 号
             * 以前固定 16 号再 fit_text，8 位值会被截成 "A5A..."，
             * 看不出魔数到底是 0xA5A5A5A5 还是别的。 */
            uint16_t avail = (uint16_t)(EE_COL_V1 - EE_COL_V0 - 4);
            uint8_t  fnt   = UI_F_H2;
            bool     ascii = ee_str_is_ascii(vv);
            if (ascii && font_text_width(vv, UI_F_SM) <= avail &&
                font_text_width(vv, UI_F_H2) > avail) {
                fnt = UI_F_SM;
            }
            if (font_text_width(vv, fnt) <= avail) {
                uint16_t vw = font_text_width(vv, fnt);
                uint16_t vx = (uint16_t)(EE_COL_V0 + (EE_COL_V1 - EE_COL_V0 - vw) / 2);
                int vy = (int)gy1 + ((int)(gy2 - gy1 + 1) - fnt) / 2;
                if (vy < (int)gy1) vy = gy1;
                if (vy + fnt > (int)gy2 + 1) vy = (int)gy2 + 1 - fnt;
                tft_show_string(vx, (uint16_t)vy, vv,
                                UI_COLOR_VALUE, UI_COLOR_BG, fnt, 0);
            } else {
                /* 注意：fit_text 的 src/dst 不能是同一个缓冲区——它会先写 dst[0]，
                 * 把源字符串清空，结果画出来是空白（0x00 的 A5A5A5A5 就这样消失过）。 */
                char vt[24];
                fit_text(vt, sizeof(vt), vv, avail, UI_F_H2);
                uint16_t vw = font_text_width(vt, UI_F_H2);
                uint16_t vx = (uint16_t)(EE_COL_V0 + (EE_COL_V1 - EE_COL_V0 - vw) / 2);
                int vy = (int)gy1 + ((int)(gy2 - gy1 + 1) - UI_F_H2) / 2;
                if (vy < (int)gy1) vy = gy1;
                if (vy + UI_F_H2 > (int)gy2 + 1) vy = (int)gy2 + 1 - UI_F_H2;
                font_draw_utf8(vx, (uint16_t)vy, vt,
                               UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
            }
        }
    }

    /* 右侧滚动条 */
    {
        uint16_t sx = 166;
        tft_fill_rect(sx, y1, (uint16_t)(sx + 1), y2, UI_COLOR_PANEL);
        int view_h = EE_VIEW_ROWS * EE_ROW_H;
        int total  = EE_TOTAL_ADDR * EE_ROW_H;
        int th = view_h * view_h / total;
        if (th < 14) th = 14;
        int ty = EE_ROW_Y0 + s_ee_row * EE_ROW_H * view_h / total;
        if (ty + th > y2 + 1) ty = y2 + 1 - th;
        if (ty < EE_ROW_Y0) ty = EE_ROW_Y0;
        tft_fill_rect(sx, (uint16_t)ty, (uint16_t)(sx + 1),
                      (uint16_t)(ty + th - 1), UI_COLOR_FRAME);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_ee_map(void)
{
    s_state = UI_STATE_EE_MAP;
    s_ee_row = 0;
    clear_key_state();
    draw_ee_map();
    beep_request(2);
    ESP_LOGI(TAG, "进入 AT24C02 地址表");
}

static void ee_map_step(uint32_t now_ms)
{
    (void)now_ms;
    int max_row = (EE_TOTAL_ADDR > EE_VIEW_ROWS) ? EE_TOTAL_ADDR - EE_VIEW_ROWS : 0;
    bool moved = false;

    if (key_nav_up()) {
        s_ee_row = (s_ee_row - 4 + max_row + 1) % (max_row + 1);
        moved = true;
    }
    if (key_nav_down()) {
        s_ee_row = (s_ee_row + 4) % (max_row + 1);
        moved = true;
    }
    if (moved) {
        draw_ee_map();
        beep_request(1);
    }

    (void)key_ok();
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    if (key_back()) {
        s_state = UI_STATE_MODULES_LIST;
        clear_key_state();
        draw_modules_list();
        beep_request(1);
        return;
    }
    update_bar(0);
}

#define PCA_COLS        4
#define PCA_ROWS        4
#define PCA_IO_COUNT    16

#define PCA_X0          2
#define PCA_X1          168
#define PCA_Y0          96
#define PCA_Y1          284      /* 停在底部进度条/调试行之前，别让它们压到表格 */

static void draw_pca_table(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    char title[32];
    snprintf(title, sizeof(title), "PCA9555 %s",
             mod_status_tag(s_mod_detect[MOD_PCA9555]()));
    draw_header_h2(title);

    bool ok = s_mod_detect[MOD_PCA9555]();
    uint16_t pca = 0xFFFF;
    if (ok) pca9555_read_inputs(&pca);

    char buf[32];
    snprintf(buf, sizeof(buf), "SCL=GPIO17 SDA=GPIO18");
    tft_show_string(6, 40, buf, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "I2C=0x20  Rate=400kHz");
    tft_show_string(6, 58, buf, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "Input=0x%04X", ok ? pca : 0xFFFF);
    tft_show_string(6, 76, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);

    /* 内部网格用灰蓝，外框用白色；字符全放在格子中间的安全区里，
     * 字号也按格宽选（P00 用 12 号，电平用 24 号），不再压线。 */
    uint16_t cell_w = (uint16_t)((PCA_X1 - PCA_X0) / PCA_COLS);
    uint16_t cell_h = (uint16_t)((PCA_Y1 - PCA_Y0) / PCA_ROWS);

    tft_draw_line(PCA_X0, PCA_Y0, PCA_X1, PCA_Y0, UI_COLOR_VALUE);
    tft_draw_line(PCA_X0, PCA_Y1, PCA_X1, PCA_Y1, UI_COLOR_VALUE);
    tft_draw_line(PCA_X0, PCA_Y0, PCA_X0, PCA_Y1, UI_COLOR_VALUE);
    tft_draw_line(PCA_X1, PCA_Y0, PCA_X1, PCA_Y1, UI_COLOR_VALUE);

    for (int c = 1; c < PCA_COLS; c++) {
        uint16_t x = (uint16_t)(PCA_X0 + c * cell_w);
        tft_draw_line(x, PCA_Y0, x, PCA_Y1, UI_COLOR_FRAME);
    }
    for (int r = 1; r < PCA_ROWS; r++) {
        uint16_t y = (uint16_t)(PCA_Y0 + r * cell_h);
        tft_draw_line(PCA_X0, y, PCA_X1, y, UI_COLOR_FRAME);
    }

    for (int i = 0; i < PCA_IO_COUNT; i++) {
        int r = i / PCA_COLS;
        int c = i % PCA_COLS;
        uint16_t cx = (uint16_t)(PCA_X0 + c * cell_w);
        uint16_t cy = (uint16_t)(PCA_Y0 + r * cell_h);

        char pin[6];
        snprintf(pin, sizeof(pin), "P%d%d", i / 10, i % 10);
        uint16_t pw = font_text_width(pin, UI_F_SM);
        uint16_t px = (uint16_t)(cx + (cell_w - pw) / 2);
        font_draw_utf8(px, (uint16_t)(cy + 4), pin,
                       UI_COLOR_TEXT, UI_COLOR_BG, UI_F_SM);

        uint8_t bit = ok ? (uint8_t)((pca >> i) & 1) : 0;
        char val[2] = { (char)('0' + bit), '\0' };
        uint16_t vc = bit ? TFT_GREEN : TFT_RED;
        uint16_t vw = font_text_width(val, UI_F_H1);
        uint16_t vx = (uint16_t)(cx + (cell_w - vw) / 2);
        font_draw_utf8(vx, (uint16_t)(cy + cell_h - 27), val,
                       vc, UI_COLOR_BG, UI_F_H1);
    }
}

static uint32_t s_pca_refresh_ms = 0;
static int32_t  s_pca_shown = -1;      /* 上次画出来的 16 位输入值 */
static int8_t   s_pca_shown_ok = -1;   /* 上次读取是否成功 */

static void enter_pca_table(void)
{
    s_state = UI_STATE_PCA_TABLE;
    s_pca_refresh_ms = 0;
    s_pca_shown = -1;
    s_pca_shown_ok = -1;
    clear_key_state();
    draw_pca_table();
    beep_request(2);
    ESP_LOGI(TAG, "进入 PCA9555 IO 网格");
}

static void pca_table_step(uint32_t now_ms)
{
    if (key_back() || key_nav_up() || key_nav_down() || key_ok()) {
        s_state = UI_STATE_MODULES_LIST;
        clear_key_state();
        draw_modules_list();
        beep_request(1);
        return;
    }
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    /* 实时刷新 IO 电平：每 100ms 读一次，值变了才重画（不闪） */
    if (s_pca_refresh_ms == 0 ||
        (uint32_t)(now_ms - s_pca_refresh_ms) >= 100) {
        s_pca_refresh_ms = now_ms;
        bool ok = s_mod_detect[MOD_PCA9555]();
        uint16_t pca = 0xFFFF;
        if (ok) pca9555_read_inputs(&pca);
        if ((int32_t)pca != s_pca_shown || (int8_t)ok != s_pca_shown_ok) {
            s_pca_shown = (int32_t)pca;
            s_pca_shown_ok = ok ? 1 : 0;
            draw_pca_table();
        }
    }
    update_bar(0);
}

static void enter_usb_screen(void)
{
    s_state = UI_STATE_USB;
    clear_key_state();

    s_usb_err = usb_msc_start();
    ESP_LOGI(TAG, "[USB] enter: pc_mode=%d, start=0x%x, cap=%luMB",
             (int)usb_msc_is_usb_visible(), (unsigned)s_usb_err,
             (unsigned long)usb_msc_capacity_mb());

    draw_usb_screen(usb_msc_is_usb_visible());
    beep_request(2);        /* 切页：两�?*/
}

/** U 盘模�?�?普通模式：清标志后重启 */
static void leave_usb_screen(void)
{
    ESP_LOGI(TAG, "leave USB DISK: clear pc-mode flag, reboot to normal mode");
    usb_msc_set_pc_mode(false);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

/** 普通模�?�?U 盘模式：置标志后重启 */
static void enter_pc_mode(void)
{
    ESP_LOGI(TAG, "enter USB DISK mode: set pc-mode flag, reboot");
    usb_msc_set_pc_mode(true);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

/** 网页配置模式页面：
 * 联网方式（NVS webcfg/net_mode）：0=AP热点 1=STA同网。
 * AP 页显示热点名/密码/192.168.4.1；STA 页显示连接的 SSID + 拿到的 IP。 */
static void draw_webcfg_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();

    char buf[40];

    if (!web_cfg_mode_requested()) {
        /* 普通模式下的入口页：两个选项（热点AP / 同网STA）+ 说明 */
        draw_header_h2("网页配置");
        web_cfg_net_t nm = web_cfg_get_net_mode();
        uint16_t x0 = 8;
        uint16_t x1 = (uint16_t)(tft_width() - 9);
        for (int i = 0; i < 2; i++) {
            uint16_t y1 = (uint16_t)(40 + i * 26);
            uint16_t y2 = (uint16_t)(y1 + 24 - 1);
            bool sel = (i == (nm == WEB_CFG_NET_STA ? 1 : 0));
            uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
            uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
            tft_fill_rect(x0, y1, x1, y2, bg);
            if (sel) draw_sel_marker(x0, y1, y2);
            font_draw_utf8((uint16_t)(x0 + 8), (uint16_t)(y1 + 4),
                           i == 0 ? "热点AP" : "同网STA", fg, bg, UI_F_H2);
        }
        if (nm == WEB_CFG_NET_STA) {
            font_draw_utf8(8, 104, "遥控器连路由器", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
            snprintf(buf, sizeof(buf), "SSID %s", wifi_link_last_ssid());
            font_draw_utf8(8, 126, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
            font_draw_utf8(8, 150, "电脑连同一网络", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
            font_draw_utf8(8, 172, "进入后显示IP", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        } else {
            font_draw_utf8(8, 104, "手机连遥控器热点", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
            snprintf(buf, sizeof(buf), "热点 %s", web_cfg_ap_ssid());
            font_draw_utf8(8, 126, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
            snprintf(buf, sizeof(buf), "密码 %s", web_cfg_ap_pass());
            font_draw_utf8(8, 148, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
            font_draw_utf8(8, 172, "地址 192.168.4.1", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        }
        font_draw_utf8(8, 262, "R上下选择 L上进入", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
        draw_bar_frame();
        s_bar_pct = 0xFF;
        update_bar(0);
        update_dbg_line(0);
        return;
    }

    draw_header_h2("网页配置模式");
    web_cfg_net_t nm = web_cfg_get_net_mode();

    if (nm == WEB_CFG_NET_STA) {
        font_draw_utf8(6, 46, "模式 同网STA", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        snprintf(buf, sizeof(buf), "SSID %s", web_cfg_sta_ssid());
        font_draw_utf8(6, 68, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);

        font_draw_utf8(6, 92, "地址", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        if (web_cfg_sta_connected()) {
            snprintf(buf, sizeof(buf), "http://%s", web_cfg_ip_str());
            font_draw_utf8(6, 112, buf, UI_COLOR_PRESS, UI_COLOR_BG, UI_F_H2);
        } else {
            font_draw_utf8(6, 112, "连接中...", UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
        }

        font_draw_utf8(6, 140, "电脑连同一个网络", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 160, "浏览器打开地址", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    } else {
        font_draw_utf8(6, 46, "AP热点", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 66, web_cfg_ap_ssid(), UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);

        font_draw_utf8(6, 92, "密码", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 112, web_cfg_ap_pass(), UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);

        font_draw_utf8(6, 138, "地址", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 158, "http://192.168.4.1", UI_COLOR_PRESS, UI_COLOR_BG, UI_F_H2);

        font_draw_utf8(6, 186, "手机连接热点后", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 204, "浏览器打开配置页", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);

        if (web_cfg_mode_requested()) {
            snprintf(buf, sizeof(buf), "客户端 %d", web_cfg_client_count());
            font_draw_utf8(6, 232, buf, UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
        }
    }

    if (web_cfg_mode_requested()) {
        font_draw_utf8(6, 262, "长按L下3秒退出", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    } else {
        font_draw_utf8(6, 232, "L上进入", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8(6, 256, "R左右 切换AP/同网", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}
void ui_webcfg_refresh(void)
{
    if (s_state == UI_STATE_WEBCFG) {
        draw_webcfg_screen();
    }
}

/** 普通模式 → 网页配置模式：置标志后重启（与 U 盘模式互斥） */
static void enter_webcfg_mode(void)
{
    ESP_LOGI(TAG, "enter WEB CONFIG mode: set webcfg flag, reboot");
    web_cfg_set_mode(true);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

static void enter_webcfg_screen(void)
{
    s_state = UI_STATE_WEBCFG;
    clear_key_state();
    draw_webcfg_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 网页配置模式页面（AP=%s）", web_cfg_ap_ssid());
}
static void enter_placeholder(int item)
{
    s_ph_title = s_menu_name[item];
    s_ph_glyph = "?";
    s_ph_icon_idx = -1;
    s_ph_from_home = false;
    s_state = UI_STATE_PLACEHOLDER;
    clear_key_state();
    draw_placeholder_screen();
    beep_request(2);        /* 切页：两�?*/
    ESP_LOGI(TAG, "进入 占位页：%s（来自设置）", s_ph_title);
}

static void leave_placeholder(void)
{
    clear_key_state();
    beep_request(2);        /* 切页：两�?*/
    if (s_ph_from_home) {
        /* �?HOME 图标进来的，退回启动器（图标停在原来那个） */
        s_ph_from_home = false;
        ESP_LOGI(TAG, "离开 占位页 -> 主界面");
        enter_home();
        return;
    }
    s_state = UI_STATE_SETTINGS;
    /* 回上一级：整页重画菜单，光标停在刚进来的那一�?*/
    draw_settings();
    ESP_LOGI(TAG, "离开 占位页 -> 设置，菜单=%d", s_menu_sel);
}

static void enter_rf24_cfg(void);
static void enter_bt_cfg(void);
static void enter_buzzer_cfg(void);
static void draw_buzzer_cfg(void);

/* 蜂鸣器设置子页布局 */
#define BUZ_ROW_X0      12
#define BUZ_ROW_Y0      46
#define BUZ_ROW_H       50
#define BUZ_ROW_COUNT   4
static uint8_t s_buzzer_sel = 0;

/** 音调数字颜色：蓝(低) → 绿(中) → 黄 → 红(高) */
static uint16_t buz_freq_color(uint16_t hz)
{
    if (hz < 1000) return UI_COLOR_SLIDER_0;        /* 蓝 */
    if (hz < 3000) return UI_COLOR_PRESS;           /* 绿 */
    if (hz < 5500) return UI_COLOR_BAR_50;          /* 黄 */
    return UI_COLOR_BAR_100;                        /* 红 */
}

/** 试响：无论总开关开没开都响（用户主动按的），用当前频率 */
static void buzzer_play_tone(int n)
{
    if (n <= 0) return;
    beep_ensure_timer();
    if (s_beep_left > 0) { s_beep_left = BEEP_MAX; return; }
    s_beep_left = n > BEEP_MAX ? BEEP_MAX : n;
    buzzer_set_freq(s_buzzer_hz_val);
    buzzer_on();
    s_beep_phase_on = true;
    s_beep_on_ms = BEEP_ON_MS;
    esp_timer_stop(s_beep_timer);
    esp_timer_start_once(s_beep_timer, (uint64_t)BEEP_ON_MS * 1000);
}

static void enter_buzzer_cfg(void)
{
    s_buzzer_sel = 0;
    s_state = UI_STATE_BUZZER_CFG;
    clear_key_state();
    draw_buzzer_cfg();
    ESP_LOGI(TAG, "进入 蜂鸣器设置：开关=%d 音调=%uHz DQ=%uHz AQ=%uHz 模式=%s",
             (int)s_beep_on, (unsigned)s_buzzer_hz_val,
             (unsigned)s_buzzer_dq_hz, (unsigned)s_buzzer_aq_hz,
             s_buzzer_tone_mode ? "模拟量" : "数字量");
}

static void leave_buzzer_cfg(void)
{
    beep_cancel();
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 蜂鸣器设置 -> 设置（开关=%d 音调=%uHz 模式=%s）",
             (int)s_beep_on, (unsigned)s_buzzer_hz_val,
             s_buzzer_tone_mode ? "模拟量" : "数字量");
}

static void draw_buzzer_cfg(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("蜂鸣器设置");

    uint16_t x0 = BUZ_ROW_X0;
    uint16_t x1 = (uint16_t)(tft_width() - 13);

    for (int i = 0; i < BUZ_ROW_COUNT; i++) {
        uint16_t y1 = (uint16_t)(BUZ_ROW_Y0 + i * BUZ_ROW_H);
        uint16_t y2 = (uint16_t)(y1 + BUZ_ROW_H - 1);
        bool sel = (i == s_buzzer_sel);
        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

        tft_fill_rect(x0, y1, x1, y2, bg);
        if (sel) draw_sel_marker(x0, y1, y2);

        /* 统一字号：标签 16 号，数值 16 号；一行显示，互不重叠 */
        uint16_t ty = (uint16_t)(y1 + (BUZ_ROW_H - UI_F_H2) / 2);

        if (i == 0) {
            /* 音量：0~100%，颜色按大小显示 */
            font_draw_utf8((uint16_t)(x0 + 10), ty, "音量", fg, bg, UI_F_H2);
            char vol_buf[16];
            snprintf(vol_buf, sizeof(vol_buf), "%u%%", (unsigned)s_buzzer_vol);
            uint16_t vw = font_text_width(vol_buf, UI_F_H2);
            uint16_t vc = s_buzzer_vol < 30 ? UI_COLOR_IDLE
                        : (s_buzzer_vol < 70 ? UI_COLOR_PRESS : UI_COLOR_BAR_50);
            if (s_buzzer_vol == 0) vc = UI_COLOR_KEY_PRESS;
            font_draw_utf8((uint16_t)(x1 - 10 - vw), ty, vol_buf, vc, bg, UI_F_H2);
        } else if (i == 1) {
            font_draw_utf8((uint16_t)(x0 + 10), ty, "音调", fg, bg, UI_F_H2);
            char freq_buf[16];
            snprintf(freq_buf, sizeof(freq_buf), "%uHz", (unsigned)s_buzzer_hz_val);
            uint16_t fw = font_text_width(freq_buf, UI_F_H2);
            font_draw_utf8((uint16_t)(x1 - 10 - fw), ty, freq_buf,
                           buz_freq_color(s_buzzer_hz_val), bg, UI_F_H2);
        } else if (i == 2) {
            font_draw_utf8((uint16_t)(x0 + 10), ty, "DQ数字量", fg, bg, UI_F_H2);
            char dq_buf[16];
            snprintf(dq_buf, sizeof(dq_buf), "%uHz", (unsigned)s_buzzer_dq_hz);
            uint16_t dw = font_text_width(dq_buf, UI_F_H2);
            font_draw_utf8((uint16_t)(x1 - 10 - dw), ty, dq_buf,
                           buz_freq_color(s_buzzer_dq_hz), bg, UI_F_H2);
        } else if (i == 3) {
            font_draw_utf8((uint16_t)(x0 + 10), ty, "AQ模拟量", fg, bg, UI_F_H2);
            char aq_buf[16];
            snprintf(aq_buf, sizeof(aq_buf), "%uHz", (unsigned)s_buzzer_aq_hz);
            uint16_t aw = font_text_width(aq_buf, UI_F_H2);
            font_draw_utf8((uint16_t)(x1 - 10 - aw), ty, aq_buf,
                           buz_freq_color(s_buzzer_aq_hz), bg, UI_F_H2);
        }
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}
static void buzzer_cfg_step(uint32_t now_ms)
{
    if (key_nav_up()) {
        if (s_buzzer_sel > 0) s_buzzer_sel--; else s_buzzer_sel = BUZ_ROW_COUNT - 1;
        draw_buzzer_cfg();
        beep_request(1);
    }
    if (key_nav_down()) {
        if (s_buzzer_sel < BUZ_ROW_COUNT - 1) s_buzzer_sel++; else s_buzzer_sel = 0;
        draw_buzzer_cfg();
        beep_request(1);
    }
    key_flush_unused();

    if (s_buzzer_sel == 0) {
        /* 音量行：L 左右 ±5%，长按连发（与音调行同逻辑）；到 0 自动禁用发声 */
        int step = 0;
        if (key_dec()) step = -5;
        if (key_inc()) step = +5;
        krep_t r = key_repeat_step(now_ms);
        if (r == KREP_DEC) step = -5;
        else if (r == KREP_INC) step = +5;
        if (step != 0) {
            int v = (int)s_buzzer_vol + step;
            if (v < 0) v = 0;
            if (v > 100) v = 100;
            if (v != (int)s_buzzer_vol) {
                s_buzzer_vol = (uint8_t)v;
                buzzer_set_volume(s_buzzer_vol);
                if (s_buzzer_vol == 0) beep_cancel();
                prefs_save_switches();
                draw_buzzer_cfg();
                buzzer_play_tone(1);
                ESP_LOGI(TAG, "蜂鸣器音量 -> %u%%", (unsigned)s_buzzer_vol);
            }
        }
    } else if (s_buzzer_sel == 1) {
        /* 音调：短按 ±50Hz；长按连发，每 60ms 再走一步，按住越快越大 */
        int step = 0;
        if (key_dec()) step = -50;
        if (key_inc()) step = +50;
        krep_t r = key_repeat_step(now_ms);
        if (r == KREP_DEC) step = -50;
        else if (r == KREP_INC) step = +50;
        if (step != 0) {
            int v = (int)s_buzzer_hz_val + step;
            if (v < BUZZER_HZ_MIN) v = BUZZER_HZ_MIN;
            if (v > BUZZER_HZ_MAX) v = BUZZER_HZ_MAX;
            if (v != (int)s_buzzer_hz_val) {
                s_buzzer_hz_val = (uint16_t)v;
                buzzer_set_freq(s_buzzer_hz_val);
                prefs_save_switches();
                draw_buzzer_cfg();
                buzzer_play_tone(1);
            }
        }
    } else {
        /* DQ / AQ 行：L 左右调频率，长按连发，短按 ±50Hz */
        uint16_t *freq = (s_buzzer_sel == 2) ? &s_buzzer_dq_hz : &s_buzzer_aq_hz;
        int step = 0;
        if (key_dec()) step = -50;
        if (key_inc()) step = +50;
        krep_t r = key_repeat_step(now_ms);
        if (r == KREP_DEC) step = -50;
        else if (r == KREP_INC) step = +50;
        if (step != 0) {
            int v = (int)*freq + step;
            if (v < BUZZER_HZ_MIN) v = BUZZER_HZ_MIN;
            if (v > BUZZER_HZ_MAX) v = BUZZER_HZ_MAX;
            if (v != (int)*freq) {
                *freq = (uint16_t)v;
                prefs_save_switches();
                draw_buzzer_cfg();
                /* 试响：DQ 行用 DQ 音，AQ 行用 AQ 音 */
                beep_ensure_timer();
                if (s_beep_left == 0) {
                    s_beep_left = 1;
                    buzzer_set_freq(*freq);
                    buzzer_on();
                    s_beep_phase_on = true;
                    s_beep_on_ms = BEEP_ON_MS;
                    esp_timer_stop(s_beep_timer);
                    esp_timer_start_once(s_beep_timer, (uint64_t)BEEP_ON_MS * 1000);
                }
            }
        }
    }

    if (key_ok()) buzzer_play_tone(2);

    if (key_back()) leave_buzzer_cfg();
}
/* ================================================================
 *  电源管理页（设置 > 电源管理）
 *
 *  9 行 × 27px：y=40..282，避开 y=290 的进度条。
 *  0~5 可改：电压上限/下限、低压报警开关、报警阈值、亮度、休眠；
 *  6~8 只读：当前电压、预计剩余、本次开机。只读行用 16 号值避免压标签。
 * ================================================================ */
static void enter_mail_cfg(void);
static void mail_cfg_step(uint32_t now_ms);

#define PWR_ROW_X0      12
#define PWR_ROW_Y0      40
#define PWR_ROW_H       27
#define PWR_ROW_COUNT   9

static int      s_pwr_sel = 0;
static uint32_t s_pwr_last_sec = 0;

static const char *s_pwr_label[PWR_ROW_COUNT] = {
    "电压上限", "电压下限", "低压报警", "报警阈值",
    "屏幕亮度", "休眠时间", "当前电压", "预计使用", "本次开机",
};

static const char *s_pwr_sleep_name[POWER_SLEEP_GEARS] = {
    "1分", "3分", "5分", "10分", "永久",
};

static uint16_t pwr_mv_now(void)
{
    return read_battery_mv();
}

static void pwr_fmt_mv(char *buf, size_t n, uint16_t mv)
{
    snprintf(buf, n, "%u.%02uV", mv / 1000, (mv % 1000) / 10);
}

/** 第 row 行要显示的值；返回是否用 16 号字（只读行） */
static bool pwr_value_str(int row, char *buf, size_t n)
{
    const power_cfg_t *cfg = power_mgmt_cfg();

    switch (row) {
    case 0: pwr_fmt_mv(buf, n, cfg->full_mv);  return false;
    case 1: pwr_fmt_mv(buf, n, cfg->empty_mv); return false;
    case 2: snprintf(buf, n, "%s", cfg->low_alarm ? "开" : "关"); return false;
    case 3: pwr_fmt_mv(buf, n, cfg->low_mv);   return false;
    case 4: snprintf(buf, n, "%u%%", (unsigned)backlight_get_percent()); return false;
    case 5: snprintf(buf, n, "%s", s_pwr_sleep_name[cfg->sleep_idx]); return false;
    case 6: pwr_fmt_mv(buf, n, pwr_mv_now());  return true;
    case 7: {
        uint32_t min = 0;
        if (s_charging) {
            snprintf(buf, n, "充电中");
        } else if (power_mgmt_remaining_min(pwr_mv_now(), s_charging, &min)) {
            if (min >= 60) {
                snprintf(buf, n, "%lu小时%lu分",
                         (unsigned long)(min / 60), (unsigned long)(min % 60));
            } else {
                snprintf(buf, n, "%lu分", (unsigned long)min);
            }
        } else {
            snprintf(buf, n, "--");
        }
        return true;
    }
    case 8: {
        uint32_t s = power_mgmt_uptime_s();
        snprintf(buf, n, "%lu:%02lu:%02lu",
                 (unsigned long)(s / 3600),
                 (unsigned long)((s / 60) % 60),
                 (unsigned long)(s % 60));
        return true;
    }
    default: snprintf(buf, n, "--"); return true;
    }
}

static void draw_pwr_row_at(int slot, int idx)
{
    uint16_t y1 = (uint16_t)(PWR_ROW_Y0 + slot * PWR_ROW_H);
    uint16_t y2 = (uint16_t)(y1 + PWR_ROW_H - 1);
    uint16_t x2 = (uint16_t)(tft_width() - 6);
    bool sel = (idx == s_pwr_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    tft_fill_rect(6, y1, (uint16_t)(tft_width() - 1), y2, bg);

    if (sel) {
        draw_sel_marker(6, y1, y2);
    }

    font_draw_utf8(PWR_ROW_X0, (uint16_t)(y1 + 6), s_pwr_label[idx],
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    char val[24];
    bool small = pwr_value_str(idx, val, sizeof(val));
    uint16_t fh = small ? UI_F_H2 : UI_F_H1;
    uint16_t vw = font_text_width(val, fh);
    uint16_t vx = (uint16_t)(x2 - 4 > vw ? x2 - 4 - vw : PWR_ROW_X0);
    uint16_t vy = small ? (uint16_t)(y1 + 6) : (uint16_t)(y1 + 2);
    font_draw_utf8(vx, vy, val, sel ? UI_COLOR_PRESS : UI_COLOR_VALUE, bg, fh);
}

static void draw_pwr_rows(void)
{
    for (int slot = 0; slot < PWR_ROW_COUNT; slot++) {
        draw_pwr_row_at(slot, slot);
    }
}

static void draw_pwr_info_rows(void)
{
    for (int i = 6; i < PWR_ROW_COUNT; i++) {
        draw_pwr_row_at(i, i);
    }
}

static void draw_power_cfg(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("电源管理");
    draw_pwr_rows();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_power_cfg(void)
{
    s_pwr_sel = 0;
    s_pwr_last_sec = 0;
    s_state = UI_STATE_POWER_CFG;
    clear_key_state();
    draw_power_cfg();
    beep_request(2);
    ESP_LOGI(TAG, "进入 电源管理");
}

static void leave_power_cfg(void)
{
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 电源管理 -> 设置");
}

static void power_cfg_step(uint32_t now_ms)
{
    int old = s_pwr_sel;
    bool moved = false;
    bool changed = false;

    if (key_nav_up()) {
        s_pwr_sel = (s_pwr_sel - 1 + PWR_ROW_COUNT) % PWR_ROW_COUNT; moved = true;
    }
    if (key_nav_down()) {
        s_pwr_sel = (s_pwr_sel + 1) % PWR_ROW_COUNT; moved = true;
    }
    if (moved) {
        draw_pwr_row_at(old, old);
        draw_pwr_row_at(s_pwr_sel, s_pwr_sel);
        beep_request(1);
    }

    /* 只读行（6~8）不接受左右键 */
    if (s_pwr_sel <= 5) {
        /* 分开读，避免 || 短路漏掉一个 key_single 的消费 */
        bool left  = key_dec();
        bool right = key_inc();
        if (left || right) {
            const power_cfg_t *cfg = power_mgmt_cfg();
            switch (s_pwr_sel) {
            case 0: {
                uint16_t v = cfg->full_mv;
                v = (uint16_t)(right ? v + 50 : (v > 3800 ? v - 50 : v));
                if (v > 4300) v = 4300;
                changed = power_mgmt_set_full_mv(v);
                break;
            }
            case 1: {
                uint16_t v = cfg->empty_mv;
                v = (uint16_t)(right ? v + 50 : (v > 3000 ? v - 50 : v));
                if (v > 3800) v = 3800;
                changed = power_mgmt_set_empty_mv(v);
                break;
            }
            case 2:
                power_mgmt_set_low_alarm(left);   /* 左=关，右=开 */
                changed = true;
                break;
            case 3: {
                uint16_t v = cfg->low_mv;
                v = (uint16_t)(right ? v + 50 : (v > 3000 ? v - 50 : v));
                if (v > 3800) v = 3800;
                power_mgmt_set_low_mv(v);
                changed = true;
                break;
            }
            case 4: {
                int v = backlight_get_percent();
                v += right ? 5 : -5;
                if (v < 4) v = 4;
                if (v > 100) v = 100;
                backlight_set_percent((uint8_t)v);
                s_user_bl = (uint8_t)v;
                prefs_save_switches();
                changed = true;
                break;
            }
            case 5: {
                int v = cfg->sleep_idx;
                v += right ? 1 : -1;
                if (v < 0) v = 0;
                if (v >= POWER_SLEEP_GEARS) v = POWER_SLEEP_GEARS - 1;
                power_mgmt_set_sleep_idx((uint8_t)v);
                changed = true;
                break;
            }
            default: break;
            }

            if (changed) {
                power_mgmt_save_cfg();
                beep_request(1);
                ESP_LOGI(TAG, "电源参数：上限=%umV 下限=%umV 低报=%d(%umV) 亮度=%u%% 休眠=%s",
                         power_mgmt_cfg()->full_mv, power_mgmt_cfg()->empty_mv,
                         (int)power_mgmt_cfg()->low_alarm, power_mgmt_cfg()->low_mv,
                         (unsigned)backlight_get_percent(),
                         s_pwr_sleep_name[power_mgmt_cfg()->sleep_idx]);
                /* 阈值/亮度变了：整页重画，所有行都跟着更新 */
                draw_power_cfg();
            }
        }
    } else {
        (void)key_dec();
        (void)key_inc();
    }
    key_flush_unused();

    if (key_back()) {
        leave_power_cfg();
        return;
    }
    (void)key_ok();

    /* 只读行每秒刷新 */
    if (s_pwr_last_sec == 0 || (uint32_t)(now_ms - s_pwr_last_sec) >= 1000) {
        s_pwr_last_sec = now_ms;
        draw_pwr_info_rows();
    }

    update_bar(0);
}

/* ================================================================
 *  设置 > 邮件设置（精简版）
 *
 *  只放 4 项：开关 / 授权码状态 / 发送测试 / 返回。
 *  SMTP 服务器、端口、账号、发件人、收件人、主题等复杂项
 *  全部在 SD 卡 /sdcard/config/mail/mail.cfg 里手改。
 *  授权码只显示「已设置/未设置」，绝不把内容画到屏幕上。
 *  每次成功发信，会在 /sdcard/config/mail/sent/ 生成一个记录文件。
 * ================================================================ */
#define MAIL_ROW_X0      10
#define MAIL_ROW_Y0      44
#define MAIL_ROW_H       40
#define MAIL_ROW_COUNT   4

static int  s_mail_sel = 0;
static bool s_mail_editing = false;     /* 授权码编辑中 */
static char s_mail_edit_buf[MAIL_PASS_LEN];
static int  s_mail_edit_pos = 0;
static bool s_mail_sending = false;
static uint32_t s_mail_send_ms = 0;
static bool s_mail_send_tried = false;
static const char *s_mail_label[MAIL_ROW_COUNT] = {
    "开关", "授权码", "发送测试", "返回",
};

static void mail_cfg_draw_row(int i)
{
    const mail_cfg_t *c = mail_cfg_get();
    uint16_t x0 = MAIL_ROW_X0;
    uint16_t x1 = (uint16_t)(tft_width() - 13);
    uint16_t y1 = (uint16_t)(MAIL_ROW_Y0 + i * MAIL_ROW_H);
    bool sel = (i == s_mail_sel);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

    tft_fill_rect(x0, y1, x1, (uint16_t)(y1 + MAIL_ROW_H - 1), bg);
    if (sel) draw_sel_marker(x0, y1, (uint16_t)(y1 + MAIL_ROW_H - 1));
    font_draw_utf8((uint16_t)(x0 + 4), (uint16_t)(y1 + 12), s_mail_label[i], fg, bg, UI_F_H2);

    char val[32] = "";
    switch (i) {
    case 0: snprintf(val, sizeof(val), "%s", c->enabled ? "开" : "关"); break;
    case 1: snprintf(val, sizeof(val), "%s", mail_cfg_has_pass() ? "已设置" : "未设置"); break;
    case 2: snprintf(val, sizeof(val), "%s", s_mail_sending ? "发送中..." :
                                         (s_mail_send_tried ? "已发送" : "按确认发送")); break;
    case 3: val[0] = '\0'; break;
    default: break;
    }
    if (val[0]) {
        uint16_t vw = font_text_width(val, UI_F_H2);
        uint16_t vc = UI_COLOR_VALUE;
        if (i == 0 && c->enabled) vc = UI_COLOR_PRESS;
        if (i == 1) vc = mail_cfg_has_pass() ? UI_COLOR_PRESS : UI_COLOR_BAR_100;
        if (i == 2 && s_mail_sending) vc = UI_COLOR_BAR_50;
        font_draw_utf8((uint16_t)(x1 - 8 - vw), (uint16_t)(y1 + 12), val, vc, bg, UI_F_H2);
    }
}

static void draw_mail_cfg(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    /* 24 号字库没有「邮」(U+90AE)，用 16 号表头 */
    draw_header_h2("邮件设置");
    for (int i = 0; i < MAIL_ROW_COUNT; i++) mail_cfg_draw_row(i);

    /* 底部提示：其余设置去 SD 卡改 */
    font_draw_utf8(8, 244, "其余设置:SD卡", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    font_draw_utf8(8, 264, "mail/mail.cfg", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
    if (s_mail_editing) {
        draw_text_center((uint16_t)(tft_height() - 40), s_mail_edit_buf,
                         UI_COLOR_VALUE, UI_COLOR_BG);
    }
}

static void enter_mail_cfg(void)
{
    mail_cfg_load();
    s_mail_sel = 0;
    s_mail_editing = false;
    s_mail_sending = false;
    s_mail_send_tried = false;
    s_state = UI_STATE_MAIL_CFG;
    clear_key_state();
    draw_mail_cfg();
    beep_request(2);
    ESP_LOGI(TAG, "进入 邮件设置：enabled=%d host=%s:%u to=%s",
             (int)mail_cfg_get()->enabled, mail_cfg_get()->smtp_host,
             (unsigned)mail_cfg_get()->smtp_port, mail_cfg_get()->to);
}

static void leave_mail_cfg(void)
{
    s_mail_editing = false;
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 邮件设置 -> 设置");
}

static void mail_cfg_step(uint32_t now_ms)
{
    /* 发送中：等结果（mail_cfg_send 是阻塞的，放在独立任务里跑） */
    if (s_mail_sending) {
        /* 结果通过 s_mail_send_done 带回（见 mail_send_task） */
        extern volatile int s_mail_send_done;
        if (s_mail_send_done != 0) {
            s_mail_sending = false;
            s_mail_send_tried = true;
            bool ok = (s_mail_send_done == 1);
            s_mail_send_done = 0;
            ESP_LOGI(TAG, "测试邮件%s", ok ? "发送成功" : "发送失败");
            draw_mail_cfg();
            beep_request(ok ? 2 : 1);
        }
        update_battery(read_battery_mv());
        update_bar(0);
        return;
    }

    bool moved = false;
    if (key_nav_up()) {
        s_mail_sel = (s_mail_sel - 1 + MAIL_ROW_COUNT) % MAIL_ROW_COUNT; moved = true;
    }
    if (key_nav_down()) {
        s_mail_sel = (s_mail_sel + 1) % MAIL_ROW_COUNT; moved = true;
    }
    if (moved) {
        draw_mail_cfg();
        beep_request(1);
    }

    if (s_mail_sel == 0 && key_any_adjust()) {
        mail_cfg_set_enabled(!mail_cfg_get()->enabled);
        draw_mail_cfg();
        beep_request(1);
        return;
    }

    if (key_ok()) {
        if (s_mail_sel == 1) {
            s_mail_edit_buf[0] = '\0';
            s_mail_edit_pos = 0;
            s_mail_editing = true;
            draw_mail_cfg();
            beep_request(1);
            return;
        }
        if (s_mail_sel == 2) {
            if (!mail_cfg_ready()) {
                ESP_LOGW(TAG, "邮件未配置完整，不能发送");
                beep_request(1);
            } else {
                extern volatile int s_mail_send_done;
                s_mail_send_done = 0;
                extern void mail_send_test_task(void *arg);
                if (xTaskCreate(mail_send_test_task, "mail_send", 8192, NULL, 3, NULL) != pdPASS) {
                    ESP_LOGE(TAG, "发送任务创建失败");
                    beep_request(1);
                } else {
                    s_mail_sending = true;
                    draw_mail_cfg();
                    beep_request(1);
                }
            }
            return;
        }
        if (s_mail_sel == 3) {
            leave_mail_cfg();
            return;
        }
    }

    if (s_mail_editing) {
        if (key_dec() && s_mail_edit_pos > 0) s_mail_edit_pos--;
        if (key_inc() && s_mail_edit_pos < (int)strlen(s_mail_edit_buf)) s_mail_edit_pos++;
        key_flush_unused();
        if (key_ok()) {
            s_mail_edit_buf[s_mail_edit_pos] = '\0';
            mail_cfg_set_field(MAIL_FIELD_PASS, s_mail_edit_buf);
            s_mail_editing = false;
            draw_mail_cfg();
            beep_request(2);
            return;
        }
    }

    if (key_back()) {
        if (s_mail_editing) {
            s_mail_editing = false;
            draw_mail_cfg();
            beep_request(1);
            return;
        }
        leave_mail_cfg();
        return;
    }

    update_bar(0);
}

/* ================================================================
 *  密码设置（8 位 uint8 十六进制，存 NVS webcfg/pass）
 *   输入页：R 左右选哪一位，L 左右 ±1（长按连发），L 上 确认
 *   主菜单：修改密码 / 返回
 *   编辑页：同输入页的编辑方式，L 上 保存
 * ================================================================ */
static uint8_t s_pass_cur[WEB_CFG_PASS_LEN];   /* 输入页当前键入（4 位） */
static uint8_t s_pass_edit[WEB_CFG_PASS_LEN];  /* 编辑页当前编辑（4 位） */
static int     s_pass_pos = 0;      /* 当前选中的位 0..7 */
static int     s_pass_menu_sel = 0; /* 0=修改密码 1=返回 */
static int     s_pass_wrong = 0;    /* 输入错误提示计数 */

static void pass_draw_fields(uint8_t *val, int pos, const char *title, bool error)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header_h2(title);
    /* 4 位横向居中排开：每格 30px、间距 6px，总宽 138px 居中 */
    const uint16_t y = 62;
    const uint16_t cw = 30, gap = 6;
    uint16_t x0 = (uint16_t)((tft_width() - (cw * 4 + gap * 3)) / 2);
    for (int i = 0; i < 4; i++) {
        uint16_t x = (uint16_t)(x0 + i * (cw + gap));
        bool sel = (i == pos);
        char b[4];
        snprintf(b, sizeof(b), "%02X", (unsigned)val[i]);
        /* 选中：实心绿色块（醒目）；未选中：背景色 + 细边框 */
        uint16_t bg = sel ? UI_COLOR_PRESS : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
        tft_fill_rect(x, y, (uint16_t)(x + cw - 1), (uint16_t)(y + 22), bg);
        if (!sel) {
            tft_draw_rect(x, y, (uint16_t)(x + cw - 1), (uint16_t)(y + 22),
                          UI_COLOR_FRAME);
        }
        font_draw_utf8((uint16_t)(x + (cw - 16) / 2), (uint16_t)(y + 3),
                       b, fg, bg, UI_F_H2);
    }
    if (error) {
        draw_text_center(110, "密码错误", UI_COLOR_BAR_100, UI_COLOR_BG);
    }
    font_draw_utf8(6, 150, "R左右选择 L左右修改", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    font_draw_utf8(6, 176, "长按L更快  L上确认", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    font_draw_utf8(6, 202, "L下返回", UI_COLOR_DIM, UI_COLOR_BG, UI_F_H2);
    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void draw_pass_enter(void)
{
    pass_draw_fields(s_pass_cur, s_pass_pos, "输入密码", s_pass_wrong != 0);
}

static void draw_pass_menu(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header_h2("密码设置");
    for (int i = 0; i < 2; i++) {
        uint16_t y1 = (uint16_t)(46 + i * 40);
        uint16_t y2 = (uint16_t)(y1 + 38);
        bool sel = (i == s_pass_menu_sel);
        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
        tft_fill_rect(8, y1, (uint16_t)(tft_width() - 9), y2, bg);
        if (sel) draw_sel_marker(8, y1, y2);
        font_draw_utf8(16, (uint16_t)(y1 + 10), i == 0 ? "修改密码" : "返回",
                       fg, bg, UI_F_H2);
    }
    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void draw_pass_edit(void)
{
    pass_draw_fields(s_pass_edit, s_pass_pos, "修改密码", false);
}

/* 编辑 8 位：R 左右选位、L 左右改值（长按连发）。返回 1 表示有变化。 */
static bool pass_field_step(uint32_t now_ms, uint8_t *val)
{
    bool changed = false;
    if (key_nav_up()) {
        if (s_pass_pos > 0) s_pass_pos--;
        changed = true;
    }
    if (key_nav_down()) {
        if (s_pass_pos < WEB_CFG_PASS_LEN - 1) s_pass_pos++;
        changed = true;
    }
    int step = 0;
    if (key_dec()) step = -1;
    if (key_inc()) step = +1;
    krep_t r = key_repeat_step(now_ms);
    if (r == KREP_DEC) step = -1;
    else if (r == KREP_INC) step = +1;
    if (step != 0) {
        int v = (int)val[s_pass_pos] + step;
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        if (v != (int)val[s_pass_pos]) {
            val[s_pass_pos] = (uint8_t)v;
            changed = true;
        }
    }
    key_flush_unused();
    return changed;
}

static void enter_pass_enter(void)
{
    s_pass_pos = 0;
    s_pass_wrong = 0;
    memset(s_pass_cur, 0, sizeof(s_pass_cur));
    s_state = UI_STATE_PASS_ENTER;
    clear_key_state();
    draw_pass_enter();
    beep_request(2);
    ESP_LOGI(TAG, "进入 密码设置（输入密码）");
}

static void leave_pass_to_settings(void)
{
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
}

static void pass_enter_step(uint32_t now_ms)
{
    bool changed = pass_field_step(now_ms, s_pass_cur);
    if (changed) {
        draw_pass_enter();
        beep_request(1);
    }
    if (key_ok()) {
        uint8_t want[8];
        web_cfg_pass_get(want);
        if (memcmp(want, s_pass_cur, WEB_CFG_PASS_LEN) == 0) {
            s_pass_menu_sel = 0;
            s_state = UI_STATE_PASS_MENU;
            clear_key_state();
            draw_pass_menu();
            beep_request(2);
        } else {
            s_pass_wrong = 1;
            s_pass_pos = 0;
            memset(s_pass_cur, 0, sizeof(s_pass_cur));
            draw_pass_enter();
            beep_request(1);
            ESP_LOGW(TAG, "密码输入错误");
        }
        return;
    }
    if (key_back()) {
        leave_pass_to_settings();
        return;
    }
    update_bar(0);
}

static void pass_menu_step(uint32_t now_ms)
{
    (void)now_ms;
    if (key_nav_up() || key_nav_down()) {
        s_pass_menu_sel = s_pass_menu_sel == 0 ? 1 : 0;
        draw_pass_menu();
        beep_request(1);
    }
    key_flush_unused();
    if (key_ok()) {
        if (s_pass_menu_sel == 0) {
            web_cfg_pass_get(s_pass_edit);
            s_pass_pos = 0;
            s_state = UI_STATE_PASS_EDIT;
            clear_key_state();
            draw_pass_edit();
            beep_request(2);
        } else {
            leave_pass_to_settings();
        }
        return;
    }
    if (key_back()) {
        leave_pass_to_settings();
    }
    update_bar(0);
}

static void pass_edit_step(uint32_t now_ms)
{
    bool changed = pass_field_step(now_ms, s_pass_edit);
    if (changed) {
        draw_pass_edit();
        beep_request(1);
    }
    if (key_ok()) {
        web_cfg_pass_set(s_pass_edit);
        ESP_LOGI(TAG, "密码已保存");
        s_state = UI_STATE_PASS_MENU;
        clear_key_state();
        draw_pass_menu();
        beep_request(2);
        return;
    }
    if (key_back()) {
        s_state = UI_STATE_PASS_MENU;
        clear_key_state();
        draw_pass_menu();
        beep_request(1);
    }
    update_bar(0);
}

/* 发送测试邮件的后台任务：跑阻塞的 SMTP 流程，结果写 s_mail_send_done */
volatile int s_mail_send_done = 0;
void mail_send_test_task(void *arg)
{
    (void)arg;
    char body[128];
    struct tm tm;
    time_t now = time(NULL);
    localtime_r(&now, &tm);
    snprintf(body, sizeof(body),
             "ESP32 遥控器测试邮件\n时间: %04d-%02d-%02d %02d:%02d:%02d\n"
             "WiFi: 已连接\n",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec);
    esp_err_t r = mail_cfg_send(NULL, NULL, body);
    s_mail_send_done = (r == ESP_OK) ? 1 : -1;
    vTaskDelete(NULL);
}
/* ================================================================
 *  姿态角界面（BMI160 + Mahony，参考 six1 的姿态页）
 *
 *  布局（170x320）：
 *
 *    [0..31]   表头「姿态」
 *    [40..157] 118×118 的方框 + 贯穿的十字准线，框里一个用线段画的字母 A
 *    [166..248] 四行读数：俯仰 / 横滚 / 偏航 / 温度
 *    [256]     底部按键提示
 *    [290]     进度条（和其它页一致）
 *
 *  A 的三个自由度正好对应三个角：
 *      yaw   → 字母的**朝向**（0° = 正立，顺时针为正）
 *      roll  → 中心点左右移动（右倾为正 → 往右）
 *      pitch → 中心点上下移动（抬头为正 → 往上；屏幕 y 向下，所以取反）
 *  活动范围要按「A 的外接圆」往回收，不能直接用半个方框：
 *  A 绕自己中心一转，最远点离中心约 25px（含笔画粗细），满偏时如果让中心
 *  正好压在框边上，笔画就会画到框外 —— 而每 60ms 的擦除只覆盖框附近那一块，
 *  框外那截永远擦不掉，屏幕上就留下一条永久的绿色痕迹。
 *  所以活动半径 = 半个方框 − 外接圆半径 − 2px 余量，A 转到哪都在框里。
 *
 *  刷新策略：整页只在进页面时画一次，之后每 60ms 只重画方框那一小块
 *  （125×123 ≈ 30KB，约 12ms 总线时间），四行数字按字符串比对，
 *  变了才重画。这样 100Hz 的姿态数据看着是连续转的，又不会把 UI 任务拖死。
 * ================================================================ */

#define ATT_BOX_X       15
#define ATT_BOX_Y       32
#define ATT_BOX_SIDE    140
#define ATT_A_R         25          /* 字母 A 的外接圆半径（含笔画），yaw 转到哪都出不了这个圈 */
#define ATT_TRAVEL      ((float)(ATT_BOX_SIDE / 2 - ATT_A_R - 2))   /* 中心点最大偏移 32px */
#define ATT_MAX_DEG     45.0f       /* 达到满偏移所需的角度，超过夹紧到边上 */
#define ATT_CX          ((float)(ATT_BOX_X + ATT_BOX_SIDE / 2))
#define ATT_CY          ((float)(ATT_BOX_Y + ATT_BOX_SIDE / 2))

/* 字母 A 的本地坐标（未旋转时正立，原点 = 中心点） */
#define ATT_A_H         20          /* 顶点到中心的竖直距离 */
#define ATT_A_W         14          /* 底边半宽 */
#define ATT_A_FOOT      18          /* 底边到中心的距离 */
#define ATT_A_BAR       4           /* 横杠到中心的距离 */
#define ATT_A_THICK     3           /* 笔画粗细（像素）：2px 在大屏上偏细 */

/* 四行读数 */
#define ATT_ROW_Y0      188
#define ATT_ROW_H       20
#define ATT_ROW_X       8           /* 文字左边 */
#define ATT_VAL_X       162         /* 数值右对齐边界 */
#define ATT_HINT_Y      276

#define ATT_REDRAW_MS   60          /* 方框重画周期：约 16fps，够连续了 */

static char s_att_shown[4][16];     /* 屏幕上当前显示的四行数值，空 = 还没画 */
static uint32_t s_att_draw_ms = 0;

/* ==================== 空心彩色立方体 ====================
 * 替代原来的那个旋转 A：
 *   · 8 顶点本地坐标 → 按 roll/pitch/yaw 欧拉角旋转 → 正交投影到屏幕
 *   · 12 条棱，每条一种彩虹色，按深度排序后绘制（远→近覆盖）
 *   · 跟随姿态翻滚 */

#define ATT_CUBE_SCALE      42.0f   /* 立方体半边长（像素） */
#define ATT_CUBE_THICK      3       /* 棱线粗（像素） */

static const float s_cube_v[8][3] = {
    {-1, -1, -1}, {+1, -1, -1}, {+1, +1, -1}, {-1, +1, -1},
    {-1, -1, +1}, {+1, -1, +1}, {+1, +1, +1}, {-1, +1, +1},
};

static const int s_cube_e[12][3] = {
    /* 后面 (z=-1)  4 条 */
    {0,1, 0}, {1,2, 1}, {2,3, 2}, {3,0, 3},
    /* 前面 (z=+1)  4 条 */
    {4,5, 4}, {5,6, 5}, {6,7, 6}, {7,4, 7},
    /* 立柱 (前-后)  4 条 */
    {0,4, 8}, {1,5, 9}, {2,6,10}, {3,7,11},
};

static const uint16_t s_cube_color[12] = {
    UI_RGB(0xFF3228), UI_RGB(0xFF8C28), UI_RGB(0xFFE632), UI_RGB(0x00DC78),
    UI_RGB(0x50C8FF), UI_RGB(0x005AFF), UI_RGB(0x5032E6), UI_RGB(0xE628B4),
    UI_RGB(0xFFFFFF), UI_RGB(0xB8E632), UI_RGB(0x28E6B4), UI_RGB(0xFF5A46),
};

static float s_cube_p[8][3];

static void cube_project(const attitude_snapshot_t *a)
{
    float rr  = a->roll  * 0.017453292f;
    float pp  = a->pitch * 0.017453292f;
    float yy  = a->yaw   * 0.017453292f;
    float cr  = cosf(rr),  sr = sinf(rr);   /* roll → 绕 Y 轴 */
    float cp  = cosf(pp),  sp = sinf(pp);   /* pitch → 绕 X 轴 */
    float cyw = cosf(yy), syw = sinf(yy);

    for (int i = 0; i < 8; i++) {
        float x = s_cube_v[i][0];
        float y = s_cube_v[i][1];
        float z = s_cube_v[i][2];

        /* roll：绕 Y */
        float nx = x * cr + z * sr;
        float ny = y;
        float nz = -x * sr + z * cr;
        x = nx; y = ny; z = nz;
        /* pitch：绕 X */
        nx = x;
        ny = y * cp - z * sp;
        nz = y * sp + z * cp;
        x = nx; y = ny; z = nz;
        /* yaw：绕 Z */
        nx = x * cyw - y * syw;
        ny = x * syw + y * cyw;

        s_cube_p[i][0] = ATT_CX + nx * ATT_CUBE_SCALE;
        s_cube_p[i][1] = ATT_CY + ny * ATT_CUBE_SCALE;
        s_cube_p[i][2] = nz;
    }
}

static void att_draw_cube(const attitude_snapshot_t *a)
{
    cube_project(a);

    float depth[12];
    for (int i = 0; i < 12; i++) {
        depth[i] = (s_cube_p[s_cube_e[i][0]][2] + s_cube_p[s_cube_e[i][1]][2]) * 0.5f;
    }

    int order[12] = {0,1,2,3,4,5,6,7,8,9,10,11};
    for (int i = 0; i < 11; i++) {
        int best = i;
        for (int j = i + 1; j < 12; j++) {
            if (depth[order[j]] < depth[order[best]]) best = j;
        }
        if (best != i) {
            int t = order[i]; order[i] = order[best]; order[best] = t;
        }
    }

    for (int k = 0; k < 12; k++) {
        int idx = order[k];
        int a0  = s_cube_e[idx][0];
        int a1  = s_cube_e[idx][1];
        uint16_t color = s_cube_color[s_cube_e[idx][2]];

        int16_t x0 = (int16_t)lroundf(s_cube_p[a0][0]);
        int16_t y0 = (int16_t)lroundf(s_cube_p[a0][1]);
        int16_t x1 = (int16_t)lroundf(s_cube_p[a1][0]);
        int16_t y1 = (int16_t)lroundf(s_cube_p[a1][1]);

        int dx = x1 - x0, dy = y1 - y0;
        int len2 = dx * dx + dy * dy;
        if (len2 == 0) continue;
        float inv_len = 1.0f / sqrtf((float)len2);
        float npx = -(float)dy * inv_len;
        float npy =  (float)dx * inv_len;

        for (int tk = 0; tk < ATT_CUBE_THICK; tk++) {
            float o = (float)tk - (float)(ATT_CUBE_THICK - 1) * 0.5f;
            int16_t ox = (int16_t)lroundf(npx * o);
            int16_t oy = (int16_t)lroundf(npy * o);
            tft_draw_line(
                (uint16_t)(x0 + ox), (uint16_t)(y0 + oy),
                (uint16_t)(x1 + ox), (uint16_t)(y1 + oy),
                color);
        }
    }
}

/** 重画方框那一块（擦掉旧立方体，画准线、方框、新立方体） */
static void att_draw_box(int frame)
{
    attitude_snapshot_t snap;
    bool have = attitude_get(&snap);

    /* 没有 IMU：整块只画一次（"未检测到IMU"），之后不用每 60ms 重刷，
     * 否则那条提示会被反复擦掉再画、还可能闪 */
    if (!have && !frame) {
        return;
    }

    uint16_t x1 = (uint16_t)(ATT_BOX_X - 3);
    uint16_t y1 = (uint16_t)(ATT_BOX_Y - 3);
    uint16_t x2 = (uint16_t)(ATT_BOX_X + ATT_BOX_SIDE + 2);
    uint16_t y2 = (uint16_t)(ATT_BOX_Y + ATT_BOX_SIDE + 2);
    if (x2 > (uint16_t)(tft_width() - 1)) x2 = (uint16_t)(tft_width() - 1);

    tft_fill_rect(x1, y1, x2, y2, UI_COLOR_BG);

    /* 十字准线：贯穿方框（不整屏，免得压到表头和数字），交点 = 框中心 */
    tft_draw_line(ATT_BOX_X, (uint16_t)ATT_CY,
                  (uint16_t)(ATT_BOX_X + ATT_BOX_SIDE - 1), (uint16_t)ATT_CY,
                  UI_COLOR_PANEL);
    tft_draw_line((uint16_t)ATT_CX, ATT_BOX_Y,
                  (uint16_t)ATT_CX, (uint16_t)(ATT_BOX_Y + ATT_BOX_SIDE - 1),
                  UI_COLOR_PANEL);

    /* 外框 */
    tft_draw_rect(ATT_BOX_X, ATT_BOX_Y,
                  (uint16_t)(ATT_BOX_X + ATT_BOX_SIDE - 1),
                  (uint16_t)(ATT_BOX_Y + ATT_BOX_SIDE - 1), UI_COLOR_FRAME);

    if (!have) {
        const char *msg = "未检测到IMU";
        uint16_t w = font_text_width(msg, UI_F_H2);
        font_draw_utf8((uint16_t)((tft_width() - w) / 2),
                       (uint16_t)(ATT_CY - UI_F_H2 / 2),
                       msg, UI_COLOR_IDLE, UI_COLOR_BG, UI_F_H2);
        return;
    }

    att_draw_cube(&snap);
}

/** 画一行读数：左边中文标签，右边数值（右对齐） */
static void att_draw_row(uint16_t y, const char *label, const char *val, uint16_t vc)
{
    tft_fill_rect(0, y, (uint16_t)(tft_width() - 1), (uint16_t)(y + UI_F_H2 - 1),
                  UI_COLOR_BG);

    font_draw_utf8(ATT_ROW_X, y, label, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);

    uint16_t w = font_text_width(val, UI_F_H2);
    tft_show_string((uint16_t)(ATT_VAL_X - w), y, val, vc, UI_COLOR_BG, UI_F_H2, 0);

    /* 底部一条细线，四行看起来是一张表 */
    tft_draw_line(0, (uint16_t)(y + UI_F_H2 + 2),
                  (uint16_t)(tft_width() - 1), (uint16_t)(y + UI_F_H2 + 2),
                  UI_COLOR_PANEL);
}

/** 整页重画 */
static void draw_att_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("姿态");

    s_wb_show = false;              /* 表头页不显示 WiFi 图标（draw_header 已处理） */

    att_draw_box(1);

    for (int i = 0; i < 4; i++) {
        s_att_shown[i][0] = '\0';
    }
    s_att_draw_ms = 0;              /* 强制下一拍把四行数字填上 */

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_att(void)
{
    s_state = UI_STATE_IMU_ATT;
    clear_key_state();
    draw_att_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 姿态角界面（传感器可用=%d）", (int)attitude_available());
}

static void att_step(uint32_t now_ms)
{
    attitude_snapshot_t snap;
    bool have = attitude_get(&snap);

    /* ---- 方框：限速重画 ---- */
    if (now_ms - s_att_draw_ms >= ATT_REDRAW_MS) {
        s_att_draw_ms = now_ms;
        att_draw_box(0);
    }

    /* ---- 四行数字：字符串变了才重画 ---- */
    char buf[4][16];
    if (have) {
        snprintf(buf[0], sizeof(buf[0]), "%+.1f", snap.pitch);
        snprintf(buf[1], sizeof(buf[1]), "%+.1f", snap.roll);
        snprintf(buf[2], sizeof(buf[2]), "%+.1f", snap.yaw);
        snprintf(buf[3], sizeof(buf[3]), "%.1fC", snap.temp_c);
    } else {
        snprintf(buf[0], sizeof(buf[0]), "--");
        snprintf(buf[1], sizeof(buf[1]), "--");
        snprintf(buf[2], sizeof(buf[2]), "--");
        snprintf(buf[3], sizeof(buf[3]), "--");
    }

    static const char *const labels[4] = { "俯仰", "横滚", "偏航", "温度" };
    for (int i = 0; i < 4; i++) {
        if (strcmp(buf[i], s_att_shown[i]) == 0) {
            continue;
        }
        snprintf(s_att_shown[i], sizeof(s_att_shown[i]), "%s", buf[i]);
        uint16_t vc = UI_COLOR_VALUE;
        att_draw_row((uint16_t)(ATT_ROW_Y0 + i * ATT_ROW_H), labels[i], buf[i], vc);
    }

    /* ---- 按键 ---- */
    if (key_ok()) {
        attitude_request_yaw_reset();
        beep_request(1);
    }
    if (key_back()) {
        beep_request(2);
        enter_home();
        return;
    }
    (void)key_nav_up();
    (void)key_nav_down();
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    update_bar(0);
}

/** 选中项被 L_UP 确定 */
static void activate_menu_item(void)
{
    switch ((menu_item_t)s_menu_sel) {
    case MENU_ITEM_USB:
        enter_usb_screen();
        break;
    case MENU_ITEM_WEBCFG:
        enter_webcfg_screen();
        break;
    case MENU_ITEM_WIRELESS:
        enter_wireless();
        break;
    case MENU_ITEM_BUZZER:
        enter_buzzer_cfg();
        break;
    case MENU_ITEM_BOOT_MUSIC:
        enter_boot_music();
        break;
    case MENU_ITEM_CALIB:
        enter_calib();
        break;
    case MENU_ITEM_BOOT_RESET:
        s_sett_confirm = true;
        s_sett_confirm_sel = 1;
        draw_confirm_dlg("清除开机次数", s_sett_confirm_sel);
        break;
    case MENU_ITEM_ABOUT:
        enter_about();
        break;
    case MENU_ITEM_MODULES:
        enter_modules_info();
        break;
    case MENU_ITEM_POWER:
        enter_power_cfg();
        break;
    case MENU_ITEM_MAIL:
        enter_mail_cfg();
        break;
    case MENU_ITEM_PASS:
        enter_pass_enter();
        break;
    default:
        break;
    }
}

/* ================================================================
 *  设置界面 / U 盘界面的按键处理
 * ================================================================ */

/**
 * 设置列表：右侧十字（上下左右都算）移动光标，L_UP 确定�? * 退出设置：单击 L_DOWN 返回 HOME（各子页也统一�?L_DOWN 返回上一级）�? * 长按 L_LEFT + R_RIGHT 在本页被忽略——那组手势是 HOME / 遥控类页面专属�? */
static void settings_step(uint32_t now_ms, bool combo_fired)
{
    /* ---- 确认框打开时，按键只归它用 ---- */
    if (s_sett_confirm) {
        bool moved = false;

        (void)key_dec();
        (void)key_inc();
        key_flush_unused();

        if (key_nav_up()) {
            if (s_sett_confirm_sel != 0) { s_sett_confirm_sel = 0; moved = true; }
        }
        if (key_nav_down()) {
            if (s_sett_confirm_sel != 1) { s_sett_confirm_sel = 1; moved = true; }
        }
        if (moved) {
            draw_confirm_dlg("清除开机次数", s_sett_confirm_sel);
            beep_request(1);
        }

        if (key_ok()) {
            bool do_reset = (s_sett_confirm_sel == 0);
            s_sett_confirm = false;
            if (do_reset) {
                at24c02_reset_boot_count();
                /* 开机次数清了，旧日志的序号就对不上了：一起清掉，重新开一个
                 * （新文件叫 0_未联网.log，联网后会改名成真实时间） */
                logfile_clear_all(0);
                ESP_LOGI(TAG, "开机计数已清零，日志已清空");
                beep_request(2);
            } else {
                beep_request(1);
            }
            draw_settings();
            return;
        }

        if (key_back()) {
            s_sett_confirm = false;
            beep_request(1);
            draw_settings();
            return;
        }

        update_bar(0);
        return;
    }

    int old = s_menu_sel;
    int old_top = s_menu_top;

    if (key_nav_up()) {
        s_menu_sel = (s_menu_sel - 1 + MENU_ITEM_COUNT) % MENU_ITEM_COUNT;
    }
    if (key_nav_down()) {
        s_menu_sel = (s_menu_sel + 1) % MENU_ITEM_COUNT;
    }
    key_flush_unused();
    (void)key_dec();
    (void)key_inc();
    if (s_menu_sel != old) {
        menu_view_clamp();
        if (s_menu_top != old_top) {
            /* 视口滚动了：整页重画最稳，避免旧行残影 */
            draw_settings();
        } else {
            draw_menu_row_at(old - s_menu_top, old);
            draw_menu_row_at(s_menu_sel - s_menu_top, s_menu_sel);
        }
    }

    if (key_ok()) {
        activate_menu_item();
        return;
    }

    (void)combo_fired;

    if (key_back()) {
        ESP_LOGI(TAG, "退出 设置（按 R下）");
        leave_settings();
        return;
    }

    update_bar(0);
}

/* ================================================================
 *  设置 > 无线设置：子菜单（2.4G / 蓝牙 / WiFi）
 * ================================================================ */

typedef enum {
    WIRELESS_ITEM_RF24 = 0,
    WIRELESS_ITEM_BT,
    WIRELESS_ITEM_WIFI,
    WIRELESS_ITEM_COUNT,
} wireless_item_t;

static const char *s_wireless_name[WIRELESS_ITEM_COUNT] = {
    "2.4G设置",
    "蓝牙设置",
    "WIFI设置",
};

static int s_wl_sel = 0;
static int s_wl_top = 0;

static void draw_wireless(void)
{
    int wl_max_top = (WIRELESS_ITEM_COUNT > SET_VIEW_ROWS)
                     ? WIRELESS_ITEM_COUNT - SET_VIEW_ROWS : 0;
    if (s_wl_sel < s_wl_top) s_wl_top = s_wl_sel;
    if (s_wl_sel >= s_wl_top + SET_VIEW_ROWS)
        s_wl_top = s_wl_sel - SET_VIEW_ROWS + 1;
    if (s_wl_top < 0) s_wl_top = 0;
    if (s_wl_top > wl_max_top) s_wl_top = wl_max_top;

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("无线设置");

    for (int slot = 0; slot < SET_VIEW_ROWS; slot++) {
        int idx = s_wl_top + slot;
        if (idx >= WIRELESS_ITEM_COUNT) break;
        int y1 = SET_ROW_Y0 + slot * SET_ROW_H;
        int x2 = SET_ROW_X + SET_ROW_W - 1;
        int y2 = y1 + SET_ROW_H - 1;
        bool sel = (idx == s_wl_sel);

        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
        tft_fill_rect(SET_ROW_X, (uint16_t)y1, (uint16_t)(tft_width() - 1), (uint16_t)y2, bg);
        if (sel) {
            draw_sel_marker(SET_ROW_X, y1, y2);
        }
        font_draw_utf8((uint16_t)(SET_ROW_X + 8), (uint16_t)(y1 + 2),
                       s_wireless_name[idx], fg, bg, UI_F_H1);
    }
    draw_list_scrollbar(WIRELESS_ITEM_COUNT, s_wl_top, SET_VIEW_ROWS,
                        SET_ROW_Y0, (uint16_t)(SET_ROW_Y0 + SET_VIEW_ROWS * SET_ROW_H - 1));

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
}

static void activate_wireless_item(void)
{
    switch ((wireless_item_t)s_wl_sel) {
    case WIRELESS_ITEM_RF24:   enter_rf24_cfg();  break;
    case WIRELESS_ITEM_BT:     enter_bt_cfg();    break;
    case WIRELESS_ITEM_WIFI:   enter_wifi();      break;
    default: break;
    }
}

static void wireless_step(uint32_t now_ms, bool combo_fired)
{
    (void)now_ms; (void)combo_fired;

    int old = s_wl_sel;
    int old_top = s_wl_top;

    if (key_nav_up())
        s_wl_sel = (s_wl_sel - 1 + WIRELESS_ITEM_COUNT) % WIRELESS_ITEM_COUNT;
    if (key_nav_down())
        s_wl_sel = (s_wl_sel + 1) % WIRELESS_ITEM_COUNT;

    int wl_max_top = (WIRELESS_ITEM_COUNT > SET_VIEW_ROWS)
                     ? WIRELESS_ITEM_COUNT - SET_VIEW_ROWS : 0;
    if (s_wl_sel < s_wl_top) s_wl_top = s_wl_sel;
    if (s_wl_sel >= s_wl_top + SET_VIEW_ROWS)
        s_wl_top = s_wl_sel - SET_VIEW_ROWS + 1;
    if (s_wl_top < 0) s_wl_top = 0;
    if (s_wl_top > wl_max_top) s_wl_top = wl_max_top;

    if (s_wl_sel != old || s_wl_top != old_top) {
        draw_wireless();
        beep_request(1);
        return;
    }

    if (key_ok()) {
        activate_wireless_item();
        return;
    }

    if (key_back()) {
        ESP_LOGI(TAG, "退出 无线设置");
        s_state = UI_STATE_SETTINGS;
        s_menu_sel = MENU_ITEM_WIRELESS;
        draw_settings();
        return;
    }

    update_bar(0);
}

static void enter_wireless(void)
{
    s_wl_sel = 0;
    s_wl_top = 0;
    s_state = UI_STATE_WIRELESS;
    draw_wireless();
}

/**
 * 占位页退出（WIFI / 摇杆校准等未实现页面）：
 *   - 无论�?HOME 图标进还是从设置菜单进，统一单击 L_DOWN 退�? *     HOME �?�?�?HOME；设置菜单进 �?回设置列表（leave_placeholder 内部处理�? */
static void placeholder_step(uint32_t now_ms, bool combo_fired)
{
    (void)combo_fired;

    if (key_back()) {
        leave_placeholder();
        return;
    }
    update_bar(0);
}

/* ================================================================
 *  遥控界面复用�?.4G 默认页和蓝牙遥控页画的是同一套输入总览
 *
 *  原来采样和绘制都塞在 ui_frame() �?DEFAULT 分支里；蓝牙遥控连上
 *  之后要画一模一样的界面，所以拆�?read / draw 两个函数�? * ================================================================ */

typedef struct {
    bool     top[4];
    uint16_t slider[2];
    bool     lever[4];
    int16_t  pos[2][2];
    uint16_t joy_pct[2][2];
} remote_view_t;

/* 旋钮/摇杆的段落音：记录各轴上次的档位（0~20），
 * 每跨过 IN_KNOB_STEP 的整数倍就响一声高音，转得越快越密。 */
/* 初值必须等于中点 50 所在的档位：zone_of(50) = 50 / IN_KNOB_STEP。
 * 以前写死 10 是 IN_KNOB_STEP=5 时代的值，改成 10 后 zone_of(50)=5 ≠ 10，
 * 开机第一拍/切页后第一次采样就会被误判成"换了档"，静止时自己响一声。 */
static int s_knob_zone[2] = { 50 / IN_KNOB_STEP, 50 / IN_KNOB_STEP };
static int s_joy_zone[2][2] = { { 50 / IN_KNOB_STEP, 50 / IN_KNOB_STEP },
                                { 50 / IN_KNOB_STEP, 50 / IN_KNOB_STEP } };

static int zone_of(int pct)
{
    int z = pct / IN_KNOB_STEP;
    if (z < 0) z = 0;
    if (z > 100 / IN_KNOB_STEP) z = 100 / IN_KNOB_STEP;
    return z;
}

static void remote_read(remote_view_t *v)
{
    bool uc_active = uart_ctrl_is_active();

    /* 上位机的顶部圆/拨杆/旋钮（MODE=AUX）。本次会话还没收到 AUX 帧时
     * uc_aux=false，下面按中立值处理。 */
    bool    uc_top[4]   = { false };
    bool    uc_lever[4] = { false };
    int16_t uc_knob[2]  = { 50, 50 };
    bool    uc_aux = uart_ctrl_get_aux(uc_top, uc_lever, uc_knob);

    uint16_t pca = 0xFFFF;
    if (!uc_active) {
        pca9555_read_inputs(&pca);
    }

    for (int i = 0; i < 4; i++) {
        if (uc_active) {
            /* 上位机控制中：顶部圆、四个拨杆由 AUX 帧提供 */
            v->top[i]   = uc_aux && uc_top[i];
            v->lever[i] = uc_aux && uc_lever[i];
        } else {
            v->top[i] = (((pca >> s_top_bit[i]) & 1) == 0);
            bool high = (((pca >> s_lever_bit[i]) & 1) != 0);
            v->lever[i] = LEVER_HIGH_IS_UP ? high : !high;
        }
    }

    /* 平滑按实际帧间隔算，而不是「每帧固定比例」——帧率一变时间常数就变，
     * 这就是之前手感时快时慢、整体还发滞的原因 */
    static int64_t s_last_us;
    int64_t now_us = esp_timer_get_time();
    uint32_t dt_ms = (s_last_us == 0) ? 16u
                                      : (uint32_t)((now_us - s_last_us) / 1000);
    s_last_us = now_us;

    /* 原始值一律先过校准表（calib_*）：量程、中位、死区、反向、交换 XY
     * 都在那边，遥控页和校准页看到的是同一套结果。
     * 读通道失败（-1）就沿用上一次的平滑值，不再假装是 50。 */
    for (int i = 0; i < 2; i++) {
        if (uc_active) {
            /* 上位机控制：旋钮值来自 AUX 帧，和控制摇杆一样做平滑；
             * 还没收到 AUX 时回中 */
            if (uc_aux) {
                int32_t target = (int32_t)uc_knob[i] * (SM_SCALE / 100);
                if (target < 0) target = 0;
                if (target > SM_SCALE) target = SM_SCALE;
                s_sm_slider[i] = smooth_step(s_sm_slider[i], target, dt_ms);
            } else {
                s_sm_slider[i] = SM_SCALE / 2;
            }
            v->slider[i] = sm_to_pct(s_sm_slider[i]);

            continue;
        }
        int raw = adc_avg(s_slider_ch[i]);
        if (raw >= 0) {
            s_sm_slider[i] = smooth_step(
                s_sm_slider[i], calib_value((calib_item_t)(CAL_KNOB_L + i), 0, raw),
                dt_ms);
        }
        v->slider[i] = sm_to_pct(s_sm_slider[i]);

    }

    int16_t travel = (int16_t)(JS_SIZE / 2 - JS_MARGIN);

    /* 先查有没有上位机摇杆 override，有的话就不用读 ADC */
    int16_t uc_joy_pct[2][2];
    bool uc_has_joy = uart_ctrl_get_joy_pct(uc_joy_pct);

    for (int i = 0; i < 2; i++) {
        calib_item_t it = (calib_item_t)(CAL_STICK_L + i);
        for (int axis = 0; axis < 2; axis++) {
            if (uc_has_joy) {
                /* 上位机控制：百分比 ×5 直接映射到 SM 标度 */
                int32_t target = (int32_t)uc_joy_pct[i][axis] * (SM_SCALE / 100);
                if (target < 0) target = 0;
                if (target > SM_SCALE) target = SM_SCALE;
                s_sm_joy[i][axis] = smooth_step(
                    s_sm_joy[i][axis], target, dt_ms);
            } else {
                /* 正常本地硬件：ADC → 校准表 → 平滑 */
                int phy = calib_phy_axis(it, axis);
                int raw = adc_avg(s_joy_ch[i][phy]);
                if (raw >= 0) {
                    s_sm_joy[i][axis] = smooth_step(
                        s_sm_joy[i][axis], calib_value(it, axis, raw), dt_ms);
                }
            }
            v->joy_pct[i][axis] = sm_to_pct(s_sm_joy[i][axis]);

        }
        /* 直角坐标系：右 = 大、上 = 大，和校准页方框里的方向一致。
         * 屏幕 Y 是往下增大的，所以纵轴这里取负。 */
        v->pos[i][0] = (int16_t)(s_js_x[i] + JS_SIZE / 2
                                 + (int32_t)(v->joy_pct[i][0] - 50) * travel / 50);
        v->pos[i][1] = (int16_t)(JS_Y1 + JS_SIZE / 2
                                 - (int32_t)(v->joy_pct[i][1] - 50) * travel / 50);
    }

    /* 用户动了摇杆/旋钮/拨杆也算活动，避免操作中进休眠。
     * 阈值取得比 ADC 噪声大，静止时不会一直续命。 */
    static remote_view_t s_act_prev;
    static bool s_act_prev_ok = false;
    if (s_act_prev_ok) {
        bool act = false;
        for (int i = 0; i < 2 && !act; i++) {
            int d = (int)v->slider[i] - (int)s_act_prev.slider[i];
            if (d < 0) d = -d;
            if (d >= 3) act = true;
        }
        for (int i = 0; i < 2 && !act; i++) {
            for (int a = 0; a < 2 && !act; a++) {
                int d = (int)v->joy_pct[i][a] - (int)s_act_prev.joy_pct[i][a];
                if (d < 0) d = -d;
                if (d >= 5) act = true;
            }
        }
        for (int i = 0; i < 4 && !act; i++) {
            if (v->lever[i] != s_act_prev.lever[i]) act = true;
        }
        if (act) ui_note_activity();
    }
    s_act_prev = *v;
    s_act_prev_ok = true;
}

static void remote_draw(const remote_view_t *v, uint32_t now_ms)
{
    bool key_active[8];
    uint32_t max_held = 0;
    for (int i = 0; i < 8; i++) {
        key_active[i] = (s_key[i].state != 0);
        if (s_key[i].state == 2) {
            uint32_t held = now_ms - s_key[i].press_ms;
            if (held > max_held) max_held = held;
        }
    }

    update_top(v->top);
    update_sliders(v->slider);
    update_levers(v->lever);
    update_joysticks(v->pos);
    update_joy_text(v->joy_pct);
    update_keys(key_active);
    update_bar(max_held);
    update_battery(read_battery_mv());
}

/* ================================================================
 *  遥控数据帧（2.4G 和蓝牙共用同一套字节）
 *
 *  摇杆 4 个 + 旋钮 2 个 + 拨杆 4 个 + 上方按钮 4 个，12 字节。
 *  2.4G 走 nRF24 的 12 字节上行帧，蓝牙走同一个组帧函数（notify），
 *  对端只写一份解析代码就能同时支持两种链路。
 *  协议字节定义见 hardware/nrf_rc/nrf_rc.h 和 协议说明.md。
 * ================================================================ */

#define NRF_SEND_MS 50

static uint32_t s_rf24_send_ms;

static void rc_input_build(const remote_view_t *v, nrf_rc_input_t *in)
{
    memset(in, 0, sizeof(*in));
    in->ljx = (uint8_t)v->joy_pct[0][0];
    in->ljy = (uint8_t)v->joy_pct[0][1];
    in->rjx = (uint8_t)v->joy_pct[1][0];
    in->rjy = (uint8_t)v->joy_pct[1][1];
    in->knl = (uint8_t)v->slider[0];
    in->knr = (uint8_t)v->slider[1];
    for (int i = 0; i < 4; i++) {
        if (v->lever[i]) in->lever  |= (uint8_t)(1u << i);
        if (v->top[i])   in->button |= (uint8_t)(1u << i);
    }
}

/* ================================================================
 *  蓝牙遥控数据帧（广播模式和扫描模式共用）
 *
 *  直接复用 2.4G 的 12 字节帧：摇杆 4 + 旋钮 2 + 拨杆位 + 上方按钮位 + CRC8，
 *  和 nrf_rc 的上行帧逐字节一致，对端写一份解析代码就能两种链路通吃。
 * ================================================================ */
/* 遥控帧发送周期：两种模式共用（20 帧/秒，够摇杆跟手） */
#define BTX_SEND_MS     50

_Static_assert(BLE_RC_FRAME_LEN == NRF_RC_UP_LEN, "BLE 和 2.4G 帧长度必须一致");
_Static_assert(BLE_REMOTE_FRAME_LEN == NRF_RC_UP_LEN, "BLE 和 2.4G 帧长度必须一致");

static uint8_t s_bt_frame_seq;

static void bt_payload_build(const remote_view_t *v, uint8_t out[BLE_RC_FRAME_LEN])
{
    nrf_rc_input_t in;
    rc_input_build(v, &in);
    nrf_rc_build_frame(&in, ++s_bt_frame_seq, out);
}

/* ================================================================
 *  蓝牙遥控方式选择页：自主选择 / 蓝牙鼠标（入口保留）
 *
 *    R 四向：换选项    L上：进入    L下：回启动器
 *    自主广播不再是页面：蓝牙开关一开就常驻广播，谁都能搜到、能连。
 *    蓝牙鼠标页已删除，入口保留，选中后只提示，不再进页面。
 * ================================================================ */
#define BTC_ROW_X       8
#define BTC_ROW_W       154
#define BTC_ROW_Y0      52
#define BTC_ROW_H       44
#define BTC_ITEM_COUNT  2

static const char *s_btc_name[BTC_ITEM_COUNT] = {
    "自主选择连接",
    "蓝牙鼠标",
};
static int  s_btc_sel = 0;
static bool s_bt_mode_confirm = false;
static int  s_bt_mode_confirm_sel = 1;   /* 0=确认 1=取消（默认停取消） */

static void draw_bt_mode_row(int idx)
{
    uint16_t x1 = BTC_ROW_X;
    uint16_t x2 = (uint16_t)(BTC_ROW_X + BTC_ROW_W - 1);
    uint16_t y1 = (uint16_t)(BTC_ROW_Y0 + idx * BTC_ROW_H);
    uint16_t y2 = (uint16_t)(y1 + BTC_ROW_H - 1);
    bool sel = (idx == s_btc_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }
    /* 16 号（cjk16 全字集），不用 24 号 */
    font_draw_utf8((uint16_t)(x1 + 10),
                   (uint16_t)(y1 + (BTC_ROW_H - UI_F_H2) / 2),
                   s_btc_name[idx], fg, bg, UI_F_H2);
}

static void draw_bt_mode_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("蓝牙遥控");

    for (int i = 0; i < BTC_ITEM_COUNT; i++) {
        draw_bt_mode_row(i);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_bt_mode(void)
{
    /* 先读开关——可能用户从没进过蓝牙设置页，s_bt_cfg 之前全是 0 */
    bt_remote_cfg_load(&s_bt_cfg);

    s_state = UI_STATE_BT_MODE;
    s_btc_sel = 0;
    clear_key_state();

    if (!s_bt_cfg.bt_on) {
        /* 蓝牙开关关着：弹确认框问要不要打开 */
        s_bt_mode_confirm = true;
        s_bt_mode_confirm_sel = 1;  /* 默认停取消 */
        s_btc_sel = 0;
        draw_bt_mode_screen();
        draw_confirm_dlg("蓝牙开关已关闭\n是否开启？", s_bt_mode_confirm_sel);
        beep_request(1);
        ESP_LOGI(TAG, "蓝牙开关关，弹确认框");
        return;
    }

    s_bt_mode_confirm = false;
    draw_bt_mode_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 蓝牙遥控（选择方式）");
}

static void bt_mode_step(uint32_t now_ms, bool combo_fired)
{
    if (combo_fired) {
        beep_request(2);
        enter_home();
        return;
    }

    /* ---- 蓝牙开关关时弹出的确认框 ---- */
    if (s_bt_mode_confirm) {
        (void)key_dec();
        (void)key_inc();
        key_flush_unused();
        if (key_nav_up()) {
            if (s_bt_mode_confirm_sel != 0) {
                s_bt_mode_confirm_sel = 0;
                draw_confirm_dlg("蓝牙开关已关闭\n是否开启？", s_bt_mode_confirm_sel);
                beep_request(1);
            }
        }
        if (key_nav_down()) {
            if (s_bt_mode_confirm_sel != 1) {
                s_bt_mode_confirm_sel = 1;
                draw_confirm_dlg("蓝牙开关已关闭\n是否开启？", s_bt_mode_confirm_sel);
                beep_request(1);
            }
        }
        if (key_ok()) {
            if (s_bt_mode_confirm_sel == 0) {
                bt_remote_cfg_enable(&s_bt_cfg, 1);
                ESP_LOGI(TAG, "蓝牙开关开启（用户确认），继续进蓝牙遥控");
                /* 直接显示方式选择页，s_btc_sel 已经是 0 */
                s_bt_mode_confirm = false;
                ble_link_init();
                char bta_name[12];
                bt_remote_cfg_name(&s_bt_cfg, bta_name, sizeof(bta_name));
                ble_rc_set_tx_power(s_bt_cfg.tx_power);
                ble_rc_start(bta_name);   /* 蓝牙一开就常驻广播 */
                draw_bt_mode_screen();
                beep_request(2);
            } else {
                ESP_LOGI(TAG, "蓝牙开关确认框：用户取消，回 HOME");
                s_bt_mode_confirm = false;
                enter_home();
            }
        } else if (key_back()) {
            s_bt_mode_confirm = false;
            ESP_LOGI(TAG, "蓝牙开关确认框：用户取消，回 HOME");
            enter_home();
        }
        update_bar(0);
        return;
    }

    int old = s_btc_sel;
    if (key_nav_up()) s_btc_sel = (s_btc_sel - 1 + BTC_ITEM_COUNT) % BTC_ITEM_COUNT;
    if (key_nav_down()) s_btc_sel = (s_btc_sel + 1) % BTC_ITEM_COUNT;
    if (s_btc_sel != old) {
        draw_bt_mode_row(old);
        draw_bt_mode_row(s_btc_sel);
        beep_request(1);
    }

    if (key_ok()) {
        if (s_btc_sel == 0) {
            ESP_LOGI(TAG, "蓝牙遥控 -> 自主选择连接");
            enter_bt_remote();
        } else {
            /* 蓝牙鼠标页已删除，入口留着占位 */
            ESP_LOGW(TAG, "蓝牙鼠标页已移除，入口保留");
            beep_request(1);
        }
        return;
    }
    if (key_back()) {
        beep_request(2);
        enter_home();
        return;
    }
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    update_bar(combo_held_ms(now_ms));
}

/* ================================================================
 *  蓝牙遥控页：本机�?BLE 主机（中心）
 *
 *    SCANNING（扫描列表） --L_UP 连接--> CONNECTING --> READY（遥控界面）
 *
 *  列表�?R 上下选设备，L_DOWN 返回启动器，组合键也能退�? *  连上、服务发现、订阅完成后切成�?2.4G 页一样的遥控界面�? *  协议还没定，先每 200ms 发一行递增�?"T=<n>" 验证链路�? * ================================================================ */
#define BTX_ROWS        5
#define BTX_ROW_Y0      42
#define BTX_ROW_H       34

static int      s_btx_sel = 0;
static bool     s_btx_remote_ui = false;
static int      s_btx_last_cnt = -1;
static uint32_t s_btx_send_ms = 0;

static void draw_bt_scan_row(int r)
{
    uint16_t y1 = (uint16_t)(BTX_ROW_Y0 + r * BTX_ROW_H);
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    bool sel = (r == s_btx_sel);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(SET_ROW_X, y1, x2, (uint16_t)(y1 + BTX_ROW_H - 1), bg);
    if (sel) {
        tft_draw_rect(SET_ROW_X, y1, x2, (uint16_t)(y1 + BTX_ROW_H - 1),
                      UI_COLOR_VALUE);
    }

    const ble_remote_dev_t *d = ble_remote_scan_get(r);
    if (d == NULL) {
        return;
    }

    /* 设备�?地址都按�?ASCII 画（12 号内建点阵），不进字�?*/
    char nm[26];
    snprintf(nm, sizeof(nm), "%.21s", d->name[0] ? d->name : "(no name)");
    tft_show_string((uint16_t)(SET_ROW_X + 4), (uint16_t)(y1 + 2), nm,
                    sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_SM, 0);

    char line[28];
    snprintf(line, sizeof(line), "%02X:%02X:%02X:%02X:%02X:%02X %ddBm",
             d->bda[0], d->bda[1], d->bda[2], d->bda[3], d->bda[4], d->bda[5],
             (int)d->rssi);
    tft_show_string((uint16_t)(SET_ROW_X + 4), (uint16_t)(y1 + 18), line,
                    UI_COLOR_TEXT, bg, UI_F_SM, 0);
}

static void draw_bt_scan_list(void)
{
    for (int r = 0; r < BTX_ROWS; r++) {
        draw_bt_scan_row(r);
    }
}

static void draw_bt_scan_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("蓝牙遥控");
    draw_bt_scan_list();

    if (ble_remote_scan_count() == 0) {
        /* 一条都没扫到时给个提示，免得看着像死�?*/
        tft_show_string((uint16_t)(SET_ROW_X + 4), (uint16_t)(BTX_ROW_Y0 + 8),
                        "Scanning...", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_SM, 0);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_bt_remote(void)
{
    s_state = UI_STATE_BT_REMOTE;
    s_bt_remote_active = true;
    clear_key_state();
    bt_remote_cfg_load(&s_bt_cfg);

    char name[8];
    bt_remote_cfg_name(&s_bt_cfg, name, sizeof(name));
    ble_link_init();
    ble_link_local_name(name);
    ble_rc_set_tx_power(s_bt_cfg.tx_power);

    /* 进中心模式前先停掉常驻广播：同一副射频，避免广播+扫描抢资源；
     * 离开这里会按蓝牙开关重新拉起广播。 */
    ble_rc_stop();

    s_btx_sel = 0;
    s_btx_remote_ui = false;
    s_btx_last_cnt = -1;
    draw_bt_scan_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 蓝牙遥控 名称=%s 自动连接=%d 上次=%s",
             name, (int)s_bt_cfg.auto_conn,
             s_bt_cfg.last_valid ? s_bt_cfg.last_name : "-");

    ble_remote_start(&s_bt_cfg);
}

static void leave_bt_remote(void)
{
    beep_request(2);
    ble_remote_stop();
    s_bt_remote_active = false;
    s_btx_remote_ui = false;
    /* 回到常驻广播：蓝牙开关开着就继续让外面能搜到 */
    bt_remote_cfg_t cfg;
    bt_remote_cfg_load(&cfg);
    if (cfg.bt_on) {
        char nm[12];
        bt_remote_cfg_name(&cfg, nm, sizeof(nm));
        ble_rc_set_tx_power(cfg.tx_power);
        ble_rc_start(nm);
    }
    ESP_LOGI(TAG, "离开 蓝牙遥控（扫描）-> 方式选择");
    enter_bt_mode();
}

static void bt_remote_step(uint32_t now_ms, bool combo_fired)
{
    ble_remote_poll();          /* 连接超时 / 断线退�?/ 自动重连 */

    if (combo_fired) {
        leave_bt_remote();
        return;
    }

    if (ble_remote_state() == BLE_REMOTE_READY) {
        if (!s_btx_remote_ui) {
            /* 服务发现 + 订阅完成：切成和 NRF 页完全一样的遥控界面 */
            s_btx_remote_ui = true;
            s_btx_send_ms = now_ms;
            reset_default();
            beep_request(2);
            ESP_LOGI(TAG, "蓝牙遥控已就绪，进入遥控界面");
        }

        if (now_ms - s_btx_send_ms >= BTX_SEND_MS) {
            s_btx_send_ms = now_ms;
            remote_view_t fv;
            remote_read(&fv);
            uint8_t f[BLE_REMOTE_FRAME_LEN];
            bt_payload_build(&fv, f);
            ble_remote_send(f, sizeof(f));
        }

        remote_view_t v;
        remote_read(&v);
        remote_draw(&v, now_ms);
        return;
    }

    /* 没就�?/ 断线：回到扫描列�?*/
    if (s_btx_remote_ui) {
        s_btx_remote_ui = false;
        s_btx_last_cnt = -1;
        draw_bt_scan_screen();
        beep_request(1);
        ESP_LOGW(TAG, "蓝牙遥控断开，回到扫描列表");
    }

    int n = ble_remote_scan_count();
    if (n != s_btx_last_cnt) {
        s_btx_last_cnt = n;
        draw_bt_scan_list();
    }

    int old = s_btx_sel;
    if (n > 0) {
        if (key_nav_up()) s_btx_sel = (s_btx_sel - 1 + n) % n;
        if (key_nav_down()) s_btx_sel = (s_btx_sel + 1) % n;
        if (s_btx_sel >= n) s_btx_sel = n - 1;
    } else {
        (void)key_nav_up();
        (void)key_nav_down();
    }
    if (s_btx_sel != old) {
        draw_bt_scan_row(old);
        draw_bt_scan_row(s_btx_sel);
        beep_request(1);
    }

    if (key_ok()) {
        const ble_remote_dev_t *d = (n > 0) ? ble_remote_scan_get(s_btx_sel) : NULL;
        if (d != NULL) {
            ESP_LOGI(TAG, "正在连接 %s", d->name[0] ? d->name : "?");
            ble_remote_connect_dev(d);
            beep_request(1);
        }
    } else if (key_back()) {
        leave_bt_remote();
        return;
    }
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    update_bar(combo_held_ms(now_ms));
}

/** 蓝牙遥控的链路状�?�?底部调试�?*/
static uint16_t dbg_for_remote(void)
{
    switch (ble_remote_state()) {
    case BLE_REMOTE_SCANNING:   return DBG_BLE_SCAN;
    case BLE_REMOTE_CONNECTING: return DBG_BLE_CONN;
    case BLE_REMOTE_READY:      return DBG_BLE_READY;
    case BLE_REMOTE_BACKOFF:    return DBG_BLE_WAIT;
    case BLE_REMOTE_ERROR:      return DBG_BLE_ERR;
    default:                    return DBG_BLE_WAIT;
    }
}


/* ================================================================
 *  WIFI �? *
 *  第一�?  「WIFI  开/关」——L�?L�?L�?切换，开关立刻写 EEPROM
 *  其余�?  SD �?/sdcard/config/wifi.cfg 里的热点，L�?连这�? *           右边显示 已连 / 连接�?/ 失败（针对记住的那个热点�? *
 *  **WiFi 本身和这个页面无�?*：开关和连接状态都�?wifi_link 里常驻，
 *  离开页面不会断（和蓝牙那几页不一样），下次开机也会按 EEPROM 自动起来�? *  退出：单击 L�? * ================================================================ */

#define WIFI_ROW_H      40
#define WIFI_VIEW_ROWS   6
#define WIFI_VIEW_Y0    40      /* 第一行顶边：表头 0..32，留 8px 空隙 */
#define WIFI_ITEM_SWITCH 0

static int   s_wifi_sel = 0;
static int   s_wifi_top = 0;
static int8_t s_wifi_ui_state = -1;

static int wifi_item_count(void)
{
    return 1 + wifi_link_ap_count();
}

/** 按像素宽度截断一�?UTF-8（不会把一个汉字切一半），末尾不加省略号 */
static void fit_text(char *dst, size_t dstsz, const char *src, uint16_t max_px, uint8_t font)
{
    size_t n = 0;
    size_t i = 0;
    dst[0] = '\0';
    while (src[i] != '\0' && n + 4 < dstsz) {
        unsigned char c = (unsigned char)src[i];
        size_t len = (c < 0x80) ? 1 : ((c >> 5) == 0x6) ? 2 : ((c >> 4) == 0xE) ? 3 : 4;
        /* 只有"剩下不足 len 字节"才是半截 UTF-8。
         * 原来的 src[i+len]=='\0' 会把正常收尾的最后一个汉字当成半截丢掉，
         * 结果所有以汉字结尾的值都少最后一字（"关"整个消失、"已同步"变"已同"）。 */
        size_t have = 0;
        while (have < len && src[i + have] != '\0') have++;
        if (have < len) break;
        memcpy(dst + n, src + i, len);
        dst[n + len] = '\0';
        if (font_text_width(dst, font) > max_px) {
            dst[n] = '\0';
            break;
        }
        n += len;
        i += len;
    }
    dst[n] = '\0';
}

/** 这个热点右边该显示什么状态字（只对「记住的那个」显示） */
static const char *wifi_row_status(int ap, uint16_t *color)
{
    const char *ssid = wifi_link_ap_ssid(ap);
    *color = UI_COLOR_VALUE;

    if (strcmp(ssid, wifi_link_last_ssid()) != 0) {
        return "";
    }
    switch (wifi_link_state()) {
    case WIFI_ST_CONNECTED:
        *color = UI_COLOR_PRESS;
        return "已连";
    case WIFI_ST_CONNECTING:
        return "连接中";
    case WIFI_ST_FAIL:
        *color = UI_COLOR_BAR_100;
        return "失败";
    default:
        return "";
    }
}

static void draw_wifi_row_at(int idx, uint16_t y1)
{
    uint16_t x1 = SET_ROW_X;
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y2 = (uint16_t)(y1 + WIFI_ROW_H - 1);
    bool sel = (idx == s_wifi_sel);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }

    if (idx == WIFI_ITEM_SWITCH) {
        bool on = wifi_link_enabled();
        font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), "WIFI",
                       sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);
        const char *v = on ? "开" : "关";
        uint16_t vw = font_text_width(v, UI_F_H1);
        font_draw_utf8((uint16_t)(x2 - 4 - vw), (uint16_t)(y1 + 8), v,
                       on ? UI_COLOR_PRESS : UI_COLOR_TEXT, bg, UI_F_H1);
        return;
    }

    int ap = idx - 1;
    uint16_t color = UI_COLOR_VALUE;
    const char *st = wifi_row_status(ap, &color);
    uint16_t st_w = font_text_width(st, UI_F_H2);

    /* 名字 16 号：右边要给状态字留出位置，剩下的宽度才给名字 */
    char name[40];
    uint16_t name_max = (uint16_t)(SET_ROW_W - 12 - st_w - 4);
    fit_text(name, sizeof(name), wifi_link_ap_ssid(ap), name_max, UI_F_H2);

    uint16_t fg = !wifi_link_enabled() ? UI_COLOR_IDLE
                : (sel ? UI_COLOR_VALUE : UI_COLOR_TEXT);
    font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), name, fg, bg, UI_F_H2);

    if (st_w > 0) {
        font_draw_utf8((uint16_t)(x2 - 4 - st_w), (uint16_t)(y1 + 12), st, color, bg, UI_F_H2);
    }
}

/** 重画视口里的 6 行；列表�?6 行短时把剩下的行擦成背景色，不留残影 */
static void draw_wifi_rows(void)
{
    int n = wifi_item_count();
    for (int r = 0; r < WIFI_VIEW_ROWS; r++) {
        uint16_t y1 = (uint16_t)(WIFI_VIEW_Y0 + r * WIFI_ROW_H);
        int idx = s_wifi_top + r;
        if (idx >= n) {
            tft_fill_rect(SET_ROW_X, y1, (uint16_t)(SET_ROW_X + SET_ROW_W - 1),
                          (uint16_t)(y1 + WIFI_ROW_H - 1), UI_COLOR_BG);
            continue;
        }
        draw_wifi_row_at(idx, y1);
    }
    draw_list_scrollbar(n, s_wifi_top, WIFI_VIEW_ROWS,
                        WIFI_VIEW_Y0, (uint16_t)(WIFI_VIEW_Y0 + WIFI_VIEW_ROWS * WIFI_ROW_H - 1));
}

static void draw_wifi_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("WIFI");

    s_wifi_ui_state = (int8_t)wifi_link_state();
    draw_wifi_rows();

    if (wifi_link_ap_count() == 0) {
        /* 表是空的：告诉用户去哪儿加，比留一片黑屏有用�?         * 第二/三行区分「文件全没找到」和「文件在但一行有效内容都没有」，
         * 这两句只�?ASCII，一定画得出来�?*/
    draw_text_center((WIFI_VIEW_Y0 + WIFI_ROW_H + 14), "SD卡无热点", UI_COLOR_TEXT, UI_COLOR_BG);
        draw_text_center((WIFI_VIEW_Y0 + WIFI_ROW_H + 40), "config/wifi.cfg",
                         UI_COLOR_IDLE, UI_COLOR_BG);
        draw_text_center((WIFI_VIEW_Y0 + WIFI_ROW_H + 64),
                         wifi_link_ap_status() == 0 ? "no wifi.cfg on SD" : "wifi.cfg empty",
                         UI_COLOR_IDLE, UI_COLOR_BG);
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_wifi(void)
{
    /* 每次进页面重读一�?SD 表：在电脑上改完 wifi.cfg 不用重启 */
    wifi_link_ap_reload();

    s_wifi_sel = 0;
    s_wifi_top = 0;
    s_state = UI_STATE_WIFI;
    clear_key_state();
    draw_wifi_screen();
    beep_request(2);
    ESP_LOGI(TAG, "进入 WIFI：开关=%d 热点=%d 状态=%d",
             (int)wifi_link_enabled(), wifi_link_ap_count(),
             (int)wifi_link_state());
}

static void leave_wifi(void)
{
    beep_request(2);
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    ESP_LOGI(TAG, "离开 WIFI -> 设置");
}

/* ========== MQTT 界面：broker 动态列表 ========== */
#define MQTT_ROW_H       40
#define MQTT_VIEW_ROWS    6
#define MQTT_VIEW_Y0      0     /* 运行期由 draw_mqtt_rows() 动态算 */

static int   s_mqtt_sel = 0;
static int   s_mqtt_top = 0;
static int8_t s_mqtt_last_state = -1;

static int mqtt_item_count(void)
{
    return mqtt_cfg_broker_count();
}

static const char *mqtt_state_str(mqtt_state_t s, uint16_t *color)
{
    switch (s) {
    case MQTT_STATE_CONNECTED:
        *color = UI_COLOR_PRESS; return "已连";
    case MQTT_STATE_CONNECTING:
        *color = UI_COLOR_VALUE; return "连接中";
    case MQTT_STATE_FAILED:
        *color = UI_COLOR_BAR_100; return "失败";
    default:
        *color = UI_COLOR_IDLE; return "";
    }
}

/* ---- 页面布局（170x320）----
 *   0..32    表头「MQTT」          (draw_header)
 *   34..106  当前连接信息卡         (3 行：状态 / broker 名 / host:port)
 *   110..286 可选 broker 列表       (6 行 × 30)
 *   290..299 底部进度条
 *   307..318 调试行
 * 分离卡片 + 列表，不再把名称/地址/端口/状态塞进同一行。 */
#define MQTT_CARD_X0      8
#define MQTT_CARD_X1      161
#define MQTT_CARD_Y0      36
#define MQTT_CARD_Y1      112
#define MQTT_LIST_Y0      112
#define MQTT_LIST_ROW_H   30
#define MQTT_LIST_ROWS    5
#define MQTT_LIST_BOT     (MQTT_LIST_Y0 + MQTT_LIST_ROW_H * MQTT_LIST_ROWS - 1)

static uint16_t mqtt_scrollbar_x(void)
{
    return (uint16_t)(tft_width() - 7);   /* 163..165，行内容最右 162 */
}

/** 画一条细边框：tft_draw_rect 本身要传左上/右下 */
static void mqtt_fill_card(void)
{
    tft_fill_rect(MQTT_CARD_X0, MQTT_CARD_Y0, MQTT_CARD_X1, MQTT_CARD_Y1,
                  UI_COLOR_PANEL);
    tft_draw_rect(MQTT_CARD_X0, MQTT_CARD_Y0, MQTT_CARD_X1, MQTT_CARD_Y1,
                  UI_COLOR_FRAME);
}

static void draw_mqtt_card(void)
{
    char line[160];
    /* 当前连接 = 已建立/正在连接的那个；没连时用当前选中的 broker 做预览 */
    int cur = mqtt_cfg_current_index();
    bool linked = (mqtt_cfg_state() == MQTT_STATE_CONNECTED ||
                   mqtt_cfg_state() == MQTT_STATE_CONNECTING);
    if (!linked) cur = s_mqtt_sel;
    const mqtt_broker_t *b = (cur >= 0) ? mqtt_cfg_broker(cur) : NULL;

    mqtt_fill_card();

    /* 小标签「当前连接」（12 号 ASCII 混排不安全，用 16 号但缩短） */
    font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 6),
                   "连接状态", UI_COLOR_DIM, UI_COLOR_PANEL, UI_F_H2);

    uint16_t st_color = UI_COLOR_IDLE;
    const char *st;
    if (wifi_link_state() != WIFI_ST_CONNECTED) {
        st = "WiFi 未连接";
        st_color = UI_COLOR_BAR_100;
    } else if (b == NULL) {
        st = "未连接";
        st_color = UI_COLOR_IDLE;
    } else {
        st = linked ? mqtt_state_str(mqtt_cfg_state(), &st_color) : "未连接";
        if (st[0] == '\0') { st = "未连接"; st_color = UI_COLOR_IDLE; }
    }
    uint16_t st_w = font_text_width(st, UI_F_H2);
    font_draw_utf8((uint16_t)(MQTT_CARD_X1 - 6 - st_w), (uint16_t)(MQTT_CARD_Y0 + 6),
                   st, st_color, UI_COLOR_PANEL, UI_F_H2);

    /* broker 名（24 号，太长按宽度截断） */
    if (b != NULL) {
        char nm[40];
        /* broker 名用 24 号（y0+26..51），下面 host 行从 y0+56 开始 */
        fit_text(nm, sizeof(nm), b->name, (uint16_t)(MQTT_CARD_X1 - MQTT_CARD_X0 - 16),
                 UI_F_H1);
        font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 26),
                       nm, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H1);

        /* host:port（16 号，卡片内宽 138，装了不截断） */
        snprintf(line, sizeof(line), "%s:%u", b->host, (unsigned)b->port);
        fit_text(nm, sizeof(nm), line, (uint16_t)(MQTT_CARD_X1 - MQTT_CARD_X0 - 16),
                 UI_F_H2);
        font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 56),
                       nm, UI_COLOR_IDLE, UI_COLOR_PANEL, UI_F_H2);

        /* topic 行 */
        snprintf(line, sizeof(line), "pub %s", b->topic_pub[0] ? b->topic_pub : "-");
        fit_text(nm, sizeof(nm), line, (uint16_t)(MQTT_CARD_X1 - MQTT_CARD_X0 - 16),
                 UI_F_H2);
        font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 74),
                       nm, UI_COLOR_DIM, UI_COLOR_PANEL, UI_F_H2);
    } else {
        font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 34),
                       "无可用 broker", UI_COLOR_TEXT, UI_COLOR_PANEL, UI_F_H2);
        font_draw_utf8((uint16_t)(MQTT_CARD_X0 + 6), (uint16_t)(MQTT_CARD_Y0 + 58),
                       "SD卡 config", UI_COLOR_DIM, UI_COLOR_PANEL, UI_F_H2);
    }
}

static void draw_mqtt_row_at(int idx, uint16_t y1)
{
    const mqtt_broker_t *b = mqtt_cfg_broker(idx);
    if (b == NULL) return;

    uint16_t x1 = MQTT_CARD_X0;
    uint16_t x2 = MQTT_CARD_X1;
    uint16_t y2 = (uint16_t)(y1 + MQTT_LIST_ROW_H - 1);
    bool sel = (idx == s_mqtt_sel);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }

    int cur_idx = mqtt_cfg_current_index();
    uint16_t st_color = UI_COLOR_VALUE;
    const char *st = "";
    if (idx == cur_idx) {
        st = mqtt_state_str(mqtt_cfg_state(), &st_color);
    }
    uint16_t st_w = st[0] ? font_text_width(st, UI_F_H2) : 0;

    /* 名称：16 号，右边给状态留位置 */
    char name[32];
    uint16_t name_max = (uint16_t)(x2 - x1 - 12 - (st_w ? st_w + 6 : 0));
    if (name_max > 138) name_max = 138;
    fit_text(name, sizeof(name), b->name, name_max, UI_F_H2);
    font_draw_utf8((uint16_t)(x1 + 7), (uint16_t)(y1 + 7), name,
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    /* 状态：靠右 */
    if (st_w > 0) {
        font_draw_utf8((uint16_t)(x2 - 6 - st_w), (uint16_t)(y1 + 7),
                       st, st_color, bg, UI_F_H2);
    }

    /* 第二行：host:port。列表行高 28，文字只有 16 号能放进 2 行；
     * 上行 y1+5 到 y1+20，下行 y1+16 会和上行重叠，所以第二行取消，
     * 把 host:port 留到卡片和选中行里显示。 */
}

static void draw_mqtt_rows(void)
{
    int n = mqtt_item_count();
    char title[32];
    snprintf(title, sizeof(title), "MQTT %d/%d", s_mqtt_sel + 1, n);
    if (n <= 0) {
        tft_fill_rect(0, 0, (uint16_t)(tft_width() - 1), SET_HEADER_H - 1,
                      UI_COLOR_PANEL);
        snprintf(title, sizeof(title), "MQTT");
    }
    /* 表头动态显示「MQTT 2/3」 */
    if (n > 0) {
        uint16_t tw = font_text_width(title, UI_F_H1);
        if (tw > (uint16_t)(tft_width() - 10)) snprintf(title, sizeof(title), "MQTT");
    }
    draw_header(title);

    draw_mqtt_card();

    /* 列表区：先清底，再画行 */
    tft_fill_rect(0, (uint16_t)(MQTT_LIST_Y0 - 4), (uint16_t)(tft_width() - 1),
                  (uint16_t)(MQTT_LIST_Y0 - 1), UI_COLOR_BG);

    for (int r = 0; r < MQTT_LIST_ROWS; r++) {
        uint16_t y1 = (uint16_t)(MQTT_LIST_Y0 + r * MQTT_LIST_ROW_H);
        int idx = s_mqtt_top + r;
        if (idx >= n) {
            tft_fill_rect(MQTT_CARD_X0, y1, MQTT_CARD_X1,
                          (uint16_t)(y1 + MQTT_LIST_ROW_H - 1), UI_COLOR_BG);
            continue;
        }
        draw_mqtt_row_at(idx, y1);
    }
    draw_list_scrollbar(n, s_mqtt_top, MQTT_LIST_ROWS, MQTT_LIST_Y0, MQTT_LIST_BOT);
}

static void draw_mqtt_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("MQTT");

    s_mqtt_last_state = -1;

    if (mqtt_item_count() == 0) {
        draw_mqtt_card();
        draw_text_center((MQTT_LIST_Y0 + 60), "SD卡无 MQTT 配置",
                         UI_COLOR_TEXT, UI_COLOR_BG);
        draw_text_center((MQTT_LIST_Y0 + 86), "config/mqtt.cfg",
                         UI_COLOR_IDLE, UI_COLOR_BG);
    } else {
        draw_mqtt_rows();
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
    update_battery(read_battery_mv());
}

static void mqtt_step(uint32_t now_ms, bool combo_fired)
{
    (void)combo_fired;

    int n = mqtt_item_count();
    if (s_mqtt_sel >= n) s_mqtt_sel = n > 0 ? n - 1 : 0;
    if (s_mqtt_sel < 0) s_mqtt_sel = 0;

    bool redraw = false;

    int old = s_mqtt_sel;
    if (key_nav_up() && n > 0) {
        s_mqtt_sel = (s_mqtt_sel - 1 + n) % n;
    }
    if (key_nav_down() && n > 0) {
        s_mqtt_sel = (s_mqtt_sel + 1) % n;
    }
    key_flush_unused();
    if (s_mqtt_sel != old) {
        int new_top = s_mqtt_top;
        if (s_mqtt_sel < s_mqtt_top) new_top = s_mqtt_sel;
        if (s_mqtt_sel >= s_mqtt_top + MQTT_LIST_ROWS)
            new_top = s_mqtt_sel - MQTT_LIST_ROWS + 1;
        if (new_top < 0) new_top = 0;
        s_mqtt_top = new_top;
        redraw = true;
    }

    if (key_ok() && n > 0) {
        if (wifi_link_state() != WIFI_ST_CONNECTED) {
            ESP_LOGW(TAG, "WiFi未连接，MQTT无法发起连接");
            beep_request(1);
        } else {
            const mqtt_broker_t *b = mqtt_cfg_broker(s_mqtt_sel);
            ESP_LOGI(TAG, "连接 MQTT broker[%d] %s", s_mqtt_sel, b ? b->name : "?");
            esp_err_t r = mqtt_cfg_connect(s_mqtt_sel);
            beep_request(r == ESP_OK ? 2 : 1);
            redraw = true;
        }
    }

    if (key_dec()) {
        ESP_LOGI(TAG, "断开 MQTT");
        mqtt_cfg_disconnect();
        beep_request(2);
        redraw = true;
    }

    if (key_inc()) {
        ESP_LOGI(TAG, "重新加载 SD mqtt.cfg");
        mqtt_cfg_reload();
        if (mqtt_cfg_current_index() >= mqtt_item_count() && mqtt_item_count() > 0)
            mqtt_cfg_select(0);
        s_mqtt_sel = mqtt_cfg_current_index() >= 0 ? mqtt_cfg_current_index() : 0;
        s_mqtt_top = (s_mqtt_sel < 0) ? 0 : ((s_mqtt_sel >= MQTT_LIST_ROWS)
                                             ? s_mqtt_sel - MQTT_LIST_ROWS + 1 : 0);
        beep_request(2);
        redraw = true;
    }

    /* 长按 L 右（1 秒）→ 发送一条 PushMe 测试推送（配置在 SD config/mqtt/pushme.cfg） */
    {
        static bool pm_armed = false;
        bool lr_held = (s_key[KEY_IDX_L_RIGHT].state == 2);
        if (lr_held) {
            uint32_t held_ms = now_ms - s_key[KEY_IDX_L_RIGHT].press_ms;
            if (!pm_armed && held_ms >= 1000) {
                pm_armed = true;
                if (wifi_link_state() != WIFI_ST_CONNECTED) {
                    ESP_LOGW(TAG, "WiFi未连接，PushMe 无法发送");
                    beep_request(1);
                } else {
                    ESP_LOGI(TAG, "发送 PushMe 测试推送");
                    esp_err_t pr = web_cfg_pushme_send(NULL, NULL);
                    beep_request(pr == ESP_OK ? 2 : 1);
                }
            }
        } else {
            pm_armed = false;
        }
    }

    if (key_back()) {
        leave_mqtt();
        return;
    }

    mqtt_state_t cur_st = mqtt_cfg_state();
    if ((int8_t)cur_st != s_mqtt_last_state) {
        s_mqtt_last_state = (int8_t)cur_st;
        redraw = true;
    }

    if (redraw) draw_mqtt_rows();

    update_battery(read_battery_mv());
}

static void leave_mqtt(void)
{
    beep_request(2);
    s_mqtt_sel = 0;
    s_mqtt_top = 0;
    enter_home();
    ESP_LOGI(TAG, "离开 MQTT -> 主界面");
}

static void enter_mqtt(void)
{
    beep_request(2);
    s_state = UI_STATE_MQTT;
    mqtt_cfg_reload();
    s_mqtt_sel = mqtt_cfg_current_index() >= 0 ? mqtt_cfg_current_index() : 0;
    s_mqtt_top = s_mqtt_sel;
    s_mqtt_last_state = -1;
    clear_key_state();
    draw_mqtt_screen();
    ESP_LOGI(TAG, "进入 MQTT：brokers=%d selected=%d state=%d",
             mqtt_item_count(), s_mqtt_sel, (int)mqtt_cfg_state());
}

static void wifi_step(uint32_t now_ms, bool combo_fired)
{
    (void)combo_fired;          /* 本页退出手势统一用单�?L�?*/

    int n = wifi_item_count();
    if (s_wifi_sel >= n) s_wifi_sel = n - 1;
    if (s_wifi_sel < 0) s_wifi_sel = 0;

    bool redraw = false;

    /* ---- 1. 上下移动（R 十字四个方向都收�?--- */
    int old = s_wifi_sel;
    if (key_nav_up()) {
        s_wifi_sel = (s_wifi_sel - 1 + n) % n;
    }
    if (key_nav_down()) {
        s_wifi_sel = (s_wifi_sel + 1) % n;
    }
    key_flush_unused();
    if (s_wifi_sel != old) {
        int new_top = s_wifi_top;
        if (s_wifi_sel < s_wifi_top) new_top = s_wifi_sel;
        if (s_wifi_sel >= s_wifi_top + WIFI_VIEW_ROWS) new_top = s_wifi_sel - WIFI_VIEW_ROWS + 1;
        if (new_top < 0) new_top = 0;
        s_wifi_top = new_top;
        redraw = true;
    }

    /* ---- 2. 动作 ---- */
    if (s_wifi_sel == WIFI_ITEM_SWITCH) {
        bool any = key_any_adjust();
        if (key_ok()) any = true;
        if (any) {
            wifi_link_set_enabled(!wifi_link_enabled());
            beep_request(2);
            redraw = true;
        }
    } else {
        (void)key_dec();
        (void)key_inc();
        if (key_ok()) {
            esp_err_t r = wifi_link_connect_index(s_wifi_sel - 1);
            ESP_LOGI(TAG, "连接 \"%s\" -> %s",
                     wifi_link_ap_ssid(s_wifi_sel - 1), esp_err_to_name(r));
            beep_request(r == ESP_OK ? 2 : 1);
            redraw = true;
        }
    }

    if (key_back()) {
        leave_wifi();
        return;
    }

    /* ---- 3. 状态自己会变（连上�?/ 连失败了），变了就整块重�?---- */
    if ((int8_t)wifi_link_state() != s_wifi_ui_state) {
        s_wifi_ui_state = (int8_t)wifi_link_state();
        redraw = true;
    }
    if (redraw) {
        draw_wifi_rows();
        update_dbg_line(0);
    }

    update_battery(read_battery_mv());
    update_bar(0);
}

/* ================================================================
 *  上位机（页面保留，蓝牙功能已移除�? *  图标、布局、退出方式都不变，但不再起任�?BLE 广播 / 连接�? *  只看本机的实时参数。退出：长按 L_LEFT + R_RIGHT 3s
 * ================================================================ */

#define HOST_STATUS_Y   130     /* 状态面�?*/
#define HOST_PARAM_Y0   170     /* 参数区起�?y */
#define HOST_ROW_H      20      /* 参数行高 */

static void host_draw_status(void)
{
    const uint16_t row1_h = (uint16_t)(UI_F_H2 + 4);

    const char *msg = "NOT ENABLED";
    uint16_t w = font_text_width(msg, UI_F_H2);
    uint16_t x = (uint16_t)((tft_width() - w) / 2);
    tft_fill_rect(0, HOST_STATUS_Y, (uint16_t)(tft_width() - 1),
                  (uint16_t)(HOST_STATUS_Y + row1_h + 4), UI_COLOR_PANEL);
    tft_show_string(x, (uint16_t)(HOST_STATUS_Y + 2), msg,
                    UI_COLOR_IDLE, UI_COLOR_PANEL, UI_F_H2, 0);
    draw_text_center(HOST_STATUS_Y + row1_h + 4 + 2,
                     "上位机功能已移除", UI_COLOR_IDLE, UI_COLOR_PANEL);
}

/** 参数区实时刷新：电量 / 摇杆 X Y / 左右拨杆 / 按键 bitmask
 *  每帧都填，和 DEFAULT 界面�?draw_static 做的是同一件事，只是布局更紧凑�?*/
static void host_ui_sync(void)
{
    static uint32_t s_last_ms;
    uint32_t now = pdMS_TO_TICKS(esp_timer_get_time() / 1000);
    if ((now - s_last_ms) < pdMS_TO_TICKS(200)) return;
    s_last_ms = now;

    uint16_t bat_mv = read_battery_mv();
    int js1x = adc_avg(s_joy_ch[0][0]);
    int js1y = adc_avg(s_joy_ch[0][1]);
    int js2x = adc_avg(s_joy_ch[1][0]);
    int js2y = adc_avg(s_joy_ch[1][1]);
    int slider = adc_avg(s_slider_ch[1]);

    uint8_t keys = 0;
    for (int i = 0; i < 8; i++) {
        if (s_key[i].state != 0) keys |= (1u << i);
    }

    char buf[32];
    uint16_t y = HOST_PARAM_Y0;

    tft_show_string(12, y, "BAT:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%umV", bat_mv);
    tft_show_string(52, y, buf, battery_color(bat_mv), UI_COLOR_BG, UI_F_H2, 0);

    tft_show_string(92, y, "JS1X:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%4d", js1x);
    tft_show_string(128, y, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);
    y += HOST_ROW_H;

    tft_show_string(12, y, "JS1Y:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%4d", js1y);
    tft_show_string(52, y, buf, battery_color(bat_mv), UI_COLOR_BG, UI_F_H2, 0);

    tft_show_string(92, y, "JS2X:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%4d", js2x);
    tft_show_string(128, y, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);
    y += HOST_ROW_H;

    tft_show_string(12, y, "JS2Y:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%4d", js2y);
    tft_show_string(52, y, buf, battery_color(bat_mv), UI_COLOR_BG, UI_F_H2, 0);

    tft_show_string(92, y, "SLD:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "%4d", slider);
    tft_show_string(128, y, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2, 0);
    y += HOST_ROW_H;

    tft_show_string(12, y, "KEYS:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2, 0);
    snprintf(buf, sizeof(buf), "0x%02X", keys);
    tft_show_string(52, y, buf, battery_color(bat_mv), UI_COLOR_BG, UI_F_H2, 0);
}

static void draw_host_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_top_status(true);
    draw_header("上位机");   /* 表头会盖住顶栏第二行，本页不画WiFi 图标 */
    host_draw_status();

    /* 参数区：先画一次占位值，step 里每 200ms 刷新 */
    host_ui_sync();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_bt_host(void)
{
    /* 本页不跑蓝牙了，但要把鼠标页/遥控页可能还在跑�?BLE 关掉�?     * 免得离开本页后还挂着一条没人用的广播或连接 */
    if (s_bt_remote_active) {
        ble_remote_stop();
        s_bt_remote_active = false;
    }
    s_state = UI_STATE_BT_HOST;
    draw_host_screen();
    clear_key_state();
    s_bar_pct = 0xFF;
    ESP_LOGI(TAG, "进入 蓝牙主机（BLE 已关）");
}

static void leave_bt_host(void)
{
    s_state = UI_STATE_HOME;
    enter_home();
}

static void bt_host_step(uint32_t now_ms, bool combo_fired)
{
    if (combo_fired) {
        ESP_LOGI(TAG, "蓝牙主机：组合键（左左+右右）-> 退出");
        leave_bt_host();
        return;
    }

    host_ui_sync();
    update_battery(read_battery_mv());
    update_bar(combo_held_ms(now_ms));
}

/* ================================================================
 *  SD 卡文件浏览器
 *
 *  两个模式：
 *
 *   列表 —— 每一项一张卡片：左边一个小图标（目录/文件），右边文件名，
 *           名字按像素宽度自动折行（最多 3 行），所以长名字不用再猜；
 *           选中项左侧一条亮绿强调条 + 上下两条细线，右侧一条滚动条；
 *           页脚左边是这一项的类型和大小，右边是「第几项/共几项」。
 *
 *   查看 —— 一条日志一页：正文按宽度折行，按日志级别上色，
 *           页脚左边是操作提示，右下角是「第几页/共几页」。
 *           R 上下（或左右）翻页，按住不放 500ms 后每 150ms 连着翻。
 *
 *  按键：
 *    R 上/下（或左/右）   列表里移动选中项，查看里翻页
 *    L 上                 列表里进入目录 / 打开文件
 *    L 下                 返回上一级；在根目录再按就退出浏览器
 * ================================================================ */

#include <dirent.h>
#include <sys/stat.h>

/* ---- 版面（170x320）----
 *   y  0.. 31  表头（24 号标题 + 右上角当前路径）
 *   y 38..266  正文（卡片 / 日志）
 *   y269..285  页脚（左提示，右页码）
 *   y290..305  进度条底槽，y307..318 调试行（全工程统一）
 */
#define SD_X0            6
#define SD_X2            161                  /* 卡片右边：6..161，162..169 给滚动条 */
#define SD_BODY_Y0       38
#define SD_BODY_Y1       266
#define SD_FOOT_Y        269
#define SD_NAME_X        32                   /* 名字左边界（图标 18px + 8px 间距） */
#define SD_NAME_MAXW     124                  /* 16 号：ASCII 15 字/行、汉字 7 字/行 */
#define SD_LINE_H        18                   /* 16 号字行距 */
#define SD_NAME_LINES    3                    /* 名字最多折 3 行 */
#define SD_ROW_PAD       14                   /* 上下各 7px：1 行=32，2 行=50，3 行=68 */
#define SD_SBAR_X        164
#define SD_SBAR_W        3

typedef struct {
    char     name[64];       /* 文件名（不含路径） */
    bool     is_dir;
    uint32_t size;
} sd_entry_t;

typedef enum {
    SD_MODE_LIST = 0,
    SD_MODE_VIEW,
} sd_mode_t;

static sd_mode_t     s_sd_mode = SD_MODE_LIST;
static char          s_sd_cwd[128] = "/sdcard";
static sd_entry_t   *s_sd_entries = NULL;
static int           s_sd_count = 0;
static int           s_sd_sel = 0;
static int           s_sd_top = 0;            /* 视口第一项的下标 */
static char          s_sd_view_path[128] = "";/* 空 = 非文本文件的信息页 */
static char          s_sd_view_name[64] = ""; /* 信息页要显示的名字 */
static uint32_t      s_sd_view_size = 0;
static int           s_sd_view_top = 0;       /* 当前是第几条日志（0 起） */
static int           s_sd_view_total = 0;     /* 共几条 */
static bool          s_sd_need_scan = true;
static int           s_sd_back_stack[8];
static int           s_sd_back_sp = 0;

static void sd_scan_dir(void);
static void sd_free_entries(void);
static void sd_join_path(char *dst, size_t n, const char *dir, const char *name);

static bool is_log_ext(const char *name)
{
    size_t n = strlen(name);
    if (n < 5) return false;
    const char *dot = strrchr(name, '.');
    if (!dot) return false;
    if (!strcasecmp(dot, ".log")) return true;
    if (!strcasecmp(dot, ".txt")) return true;
    if (!strcasecmp(dot, ".csv")) return true;
    /* 配置类文件同样是纯文本：cfg / json / ini 都能直接翻页看 */
    if (!strcasecmp(dot, ".cfg"))  return true;
    if (!strcasecmp(dot, ".json")) return true;
    if (!strcasecmp(dot, ".ini"))  return true;
    return false;
}

static void sd_free_entries(void)
{
    if (s_sd_entries) {
        free(s_sd_entries);
        s_sd_entries = NULL;
    }
    s_sd_count = 0;
}

static int sd_cmp(const void *a, const void *b)
{
    const sd_entry_t *pa = (const sd_entry_t *)a;
    const sd_entry_t *pb = (const sd_entry_t *)b;
    if (pa->is_dir != pb->is_dir) return pa->is_dir ? -1 : 1;
    return strcasecmp(pa->name, pb->name);
}

static void sd_scan_dir(void)
{
    sd_free_entries();

    DIR *d = opendir(s_sd_cwd);
    if (!d) {
        ESP_LOGW(TAG, "SD卡：打不开 %s", s_sd_cwd);
        return;
    }

    size_t cap = 16;
    s_sd_entries = (sd_entry_t *)malloc(cap * sizeof(sd_entry_t));
    if (!s_sd_entries) {
        closedir(d);
        return;
    }

    struct dirent *ent;
    while ((ent = readdir(d)) != NULL) {
        if (!strcmp(ent->d_name, ".") || !strcmp(ent->d_name, "..")) continue;
        if (s_sd_count >= (int)cap) {
            cap *= 2;
            sd_entry_t *p = (sd_entry_t *)realloc(s_sd_entries, cap * sizeof(sd_entry_t));
            if (!p) break;
            s_sd_entries = p;
        }
        sd_entry_t *e = &s_sd_entries[s_sd_count];
        strncpy(e->name, ent->d_name, sizeof(e->name) - 1);
        e->name[sizeof(e->name) - 1] = '\0';

        char full[256];
        sd_join_path(full, sizeof(full), s_sd_cwd, ent->d_name);
        struct stat st;
        if (stat(full, &st) == 0) {
            e->is_dir = S_ISDIR(st.st_mode);
            e->size = (uint32_t)st.st_size;
        } else {
            e->is_dir = false;
            e->size = 0;
        }
        s_sd_count++;
    }
    closedir(d);

    qsort(s_sd_entries, s_sd_count, sizeof(sd_entry_t), sd_cmp);

    if (s_sd_sel >= s_sd_count) s_sd_sel = 0;
    if (s_sd_top >= s_sd_count) s_sd_top = 0;
    s_sd_need_scan = false;
}

static void sd_join_path(char *dst, size_t n, const char *dir, const char *name)
{
    if (!strcmp(dir, "/sdcard")) {
        snprintf(dst, n, "/sdcard/%s", name);
    } else {
        snprintf(dst, n, "%s/%s", dir, name);
    }
}

static void sd_parent_path(char *dst, size_t n, const char *p)
{
    if (!strcmp(p, "/sdcard") || !strcmp(p, "/sdcard/")) {
        snprintf(dst, n, "/sdcard");
        return;
    }
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s", p);
    size_t l = strlen(tmp);
    while (l > 1 && tmp[l - 1] == '/') { tmp[--l] = '\0'; }
    char *sl = strrchr(tmp, '/');
    if (sl && sl != tmp) {
        *sl = '\0';
    } else {
        snprintf(tmp, sizeof(tmp), "/sdcard");
    }
    snprintf(dst, n, "%s", tmp);
}

static void sd_fmt_size(char *buf, size_t n, uint32_t sz)
{
    if (sz < 1024) snprintf(buf, n, "%luB", (unsigned long)sz);
    else if (sz < 1024 * 1024) snprintf(buf, n, "%.1fK", sz / 1024.0);
    else snprintf(buf, n, "%.1fM", sz / (1024.0 * 1024.0));
}

/* ================================================================
 *  文本排版：折行、截断、图标
 * ================================================================ */

/** 读一个 UTF-8 码点，返回占用字节数（坏字节当单字节处理，不会越界） */
static int sd_u8_next(const char *p, uint32_t *cp)
{
    unsigned char c = (unsigned char)p[0];
    if (c < 0x80) { *cp = c; return 1; }

    int n = 1;
    if ((c & 0xE0) == 0xC0)      n = 2;
    else if ((c & 0xF0) == 0xE0) n = 3;
    else if ((c & 0xF8) == 0xF0) n = 4;

    uint32_t v = c & (0xFFu >> (n + 1));
    for (int i = 1; i < n; i++) {
        unsigned char cc = (unsigned char)p[i];
        if ((cc & 0xC0) != 0x80) { *cp = '?'; return i; }
        v = (v << 6) | (cc & 0x3Fu);
    }
    *cp = v;
    return n;
}

/** 16 号字里一个码点的像素宽：ASCII 8，其余按汉字 16 */
static int sd_cp_w(uint32_t cp)
{
    return (cp < 0x80) ? 8 : 16;
}

/**
 * @brief 按像素宽度折行（UTF-8 安全，优先在空格处断开）
 *
 * @param draw  false = 只数行数，不画
 * @return 实际行数，不会超过 maxrows；最后一行装不下的部分用 ".." 收尾
 */
static int sd_wrap(const char *s, int maxw, int maxrows,
                   uint16_t x, uint16_t y0, int step,
                   uint16_t fg, uint16_t bg, bool draw)
{
    int rows = 0;
    const char *p = s;

    while (rows < maxrows) {
        while (*p == ' ') p++;
        if (*p == '\0') break;

        const char *q = p;
        const char *brk = NULL;
        int w = 0;
        while (*q) {
            uint32_t cp;
            int n = sd_u8_next(q, &cp);
            int cw = sd_cp_w(cp);
            if (w + cw > maxw) break;
            if (cp == ' ') brk = q;
            w += cw;
            q += n;
        }

        const char *end;
        if (*q == '\0')            end = q;                       /* 剩下的都放得下 */
        else if (brk && brk > p)   end = brk;                     /* 退到最近的空格 */
        else                       end = q;                       /* 一个词都放不下：硬断 */

        bool more = (*end != '\0');

        char buf[160];
        int len = (int)(end - p);
        if (len > (int)sizeof(buf) - 3) len = (int)sizeof(buf) - 3;
        memcpy(buf, p, (size_t)len);
        buf[len] = '\0';

        if (more && rows == maxrows - 1) {
            /* 还有内容但已经是最后一行：截到能放下 ".." 为止 */
            while (len > 0 && font_text_width(buf, UI_F_H2) > (uint16_t)(maxw - 16)) {
                len--;
                while (len > 0 && ((unsigned char)buf[len] & 0xC0) == 0x80) len--;
                buf[len] = '\0';
            }
            strcat(buf, "..");
        }

        if (draw) {
            font_draw_utf8(x, (uint16_t)(y0 + rows * step), buf, fg, bg, UI_F_H2);
        }
        rows++;
        if (!more) break;
        p = (*end == ' ') ? end + 1 : end;
    }
    return rows;
}

/** 截断到 maxw 宽，超出部分补 ".."（原地修改） */
static void sd_ellipsis(char *s, int maxw, uint8_t sizey)
{
    size_t len = strlen(s);
    if (font_text_width(s, sizey) <= (uint16_t)maxw) return;

    while (len > 0) {
        len--;
        while (len > 0 && ((unsigned char)s[len] & 0xC0) == 0x80) len--;
        s[len] = '\0';
        if (font_text_width(s, sizey) + (uint16_t)(sizey / 2) * 2 <= (uint16_t)maxw) break;
    }
    strcat(s, "..");
}

/** 18x16 的小图标：目录 = 上面一个标签 + 下面一个框；文件 = 一个框 + 折角 + 三条横线 */
static void sd_draw_icon(uint16_t x, uint16_t y, bool is_dir, uint16_t fg)
{
    if (is_dir) {
        tft_draw_rect(x, (uint16_t)(y + 3), (uint16_t)(x + 8), (uint16_t)(y + 5), fg);
        tft_draw_rect(x, (uint16_t)(y + 5), (uint16_t)(x + 15), (uint16_t)(y + 15), fg);
    } else {
        tft_draw_rect((uint16_t)(x + 1), y, (uint16_t)(x + 13), (uint16_t)(y + 15), fg);
        tft_draw_line((uint16_t)(x + 9), y, (uint16_t)(x + 13), (uint16_t)(y + 4), fg);
        for (int i = 0; i < 3; i++) {
            uint16_t ly = (uint16_t)(y + 6 + i * 3);
            tft_draw_line((uint16_t)(x + 4), ly, (uint16_t)(x + 11), ly, fg);
        }
    }
}

/* ================================================================
 *  页脚：左提示 + 右页码
 * ================================================================ */
static void sd_draw_footer(const char *left, const char *right, bool right_hi)
{
    (void)left; (void)right; (void)right_hi;
}

/* ================================================================
 *  列表
 * ================================================================ */

/** 这一项占多高：名字折几行就是几行 × 行距 + 上下留白 */
static int sd_row_h(const sd_entry_t *e)
{
    int n = sd_wrap(e->name, SD_NAME_MAXW, SD_NAME_LINES, 0, 0, 0, 0, 0, false);
    if (n < 1) n = 1;
    return n * SD_LINE_H + SD_ROW_PAD;
}

/** 表头：左边标题，右边当前路径（12 号，放不下就从左边截） */
static void sd_draw_list_header(void)
{
    draw_header("SD卡");

    const char *p = s_sd_cwd;
    if (!strncmp(p, "/sdcard", 7)) p += 7;
    if (*p == '\0') p = "/";

    char path[32];
    snprintf(path, sizeof(path), "%.31s", p);

    /* ASCII 12 号每字符 6px：表头右边从 x=100 起还有 66px 可用 */
    int maxw = 66;
    while (strlen(path) > 1 && font_text_width(path, UI_F_SM) > (uint16_t)maxw) {
        /* 从头上删掉一整个字符（跳过 UTF-8 续字节，中文目录名也不会被劈开） */
        size_t skip = 1;
        size_t total = strlen(path);
        while (skip < total && ((unsigned char)path[skip] & 0xC0) == 0x80) skip++;
        memmove(path, path + skip, total - skip + 1);
    }

    uint16_t w = font_text_width(path, UI_F_SM);
    tft_show_string((uint16_t)(tft_width() - 3 - w), 11, path,
                    UI_COLOR_TEXT, UI_COLOR_PANEL, UI_F_SM, 0);
}

static void sd_draw_row(int idx, uint16_t y, uint16_t h)
{
    sd_entry_t *e = &s_sd_entries[idx];
    bool sel = (idx == s_sd_sel);
    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
    uint16_t y2 = (uint16_t)(y + h - 1);

    tft_fill_rect(SD_X0, y, SD_X2, y2, bg);

    if (sel) {
        /* 白色整圈选中框，比灰色细线明显 */
        tft_fill_rect(SD_X0, y, (uint16_t)(SD_X0 + 2), y2, UI_COLOR_PRESS);
    } else {
        tft_draw_line(SD_X0, y2, SD_X2, y2, UI_COLOR_PANEL);
    }

    sd_draw_icon((uint16_t)(SD_X0 + 7), (uint16_t)(y + (h - 16) / 2), e->is_dir,
                 e->is_dir ? UI_COLOR_LEVER_DOWN : fg);

    int n = sd_wrap(e->name, SD_NAME_MAXW, SD_NAME_LINES, 0, 0, 0, 0, 0, false);
    int text_h = (n > 0 ? n : 1) * SD_LINE_H;
    uint16_t ty = (uint16_t)(y + (h - text_h) / 2);

    sd_wrap(e->name, SD_NAME_MAXW, SD_NAME_LINES, SD_NAME_X, ty, SD_LINE_H, fg, bg, true);
}

/** 右侧滚动条：整条 = 全部内容，滑块 = 当前视口 */
static void sd_draw_scrollbar(void)
{
    int view_h = SD_BODY_Y1 - SD_BODY_Y0 + 1;
    int total = 0;

    for (int i = 0; i < s_sd_count; i++) total += sd_row_h(&s_sd_entries[i]);

    tft_fill_rect(SD_SBAR_X, SD_BODY_Y0, (uint16_t)(SD_SBAR_X + SD_SBAR_W - 1),
                  SD_BODY_Y1, UI_COLOR_BG);
    if (s_sd_count == 0 || total <= view_h) return;

    tft_fill_rect(SD_SBAR_X, SD_BODY_Y0, (uint16_t)(SD_SBAR_X + SD_SBAR_W - 1),
                  SD_BODY_Y1, UI_COLOR_PANEL);

    int above = 0;
    for (int i = 0; i < s_sd_top && i < s_sd_count; i++) above += sd_row_h(&s_sd_entries[i]);

    int th = view_h * view_h / total;
    if (th < 14) th = 14;
    int ty = SD_BODY_Y0 + above * view_h / total;
    if (ty + th > SD_BODY_Y1 + 1) ty = SD_BODY_Y1 + 1 - th;
    if (ty < SD_BODY_Y0) ty = SD_BODY_Y0;

    tft_fill_rect(SD_SBAR_X, (uint16_t)ty, (uint16_t)(SD_SBAR_X + SD_SBAR_W - 1),
                  (uint16_t)(ty + th - 1), UI_COLOR_FRAME);
}

/** 选中项的类型和大小，写进页脚左边（16 号能画中文） */
static void sd_sel_meta(char *buf, size_t n)
{
    if (s_sd_count == 0 || s_sd_sel >= s_sd_count) {
        snprintf(buf, n, "空");
        return;
    }
    sd_entry_t *e = &s_sd_entries[s_sd_sel];
    if (e->is_dir) {
        snprintf(buf, n, "目录");
        return;
    }
    char sz[16];
    sd_fmt_size(sz, sizeof(sz), e->size);

    char ext[8] = "文件";
    const char *dot = strrchr(e->name, '.');
    if (dot && dot[1] && strlen(dot + 1) <= 4) {
        size_t k = 0;
        for (const char *q = dot + 1; *q && k < sizeof(ext) - 1; q++) {
            char ch = *q;
            if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
            ext[k++] = ch;
        }
        ext[k] = '\0';
    }
    snprintf(buf, n, "%s %s", ext, sz);
}

static void draw_sd_list(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    sd_draw_list_header();

    if (s_sd_need_scan) sd_scan_dir();

    uint16_t y = SD_BODY_Y0;
    for (int i = s_sd_top; i < s_sd_count; i++) {
        int h = sd_row_h(&s_sd_entries[i]);
        if (y + (uint16_t)h - 1 > SD_BODY_Y1) break;
        sd_draw_row(i, y, (uint16_t)h);
        y = (uint16_t)(y + h);
    }

    if (s_sd_count == 0) {
        draw_text_center(140, "(空)", UI_COLOR_TEXT, UI_COLOR_BG);
    }

    sd_draw_scrollbar();

    char meta[24], page[16];
    sd_sel_meta(meta, sizeof(meta));
    snprintf(page, sizeof(page), "%d/%d", s_sd_count ? s_sd_sel + 1 : 0, s_sd_count);
    sd_draw_footer(meta, page, true);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/** 让选中项落在视口里：先往上贴，往下走到装不下时只把视口挪最少的一格 */
static void sd_ensure_visible(void)
{
    if (s_sd_count == 0) { s_sd_top = 0; return; }
    if (s_sd_sel < s_sd_top) { s_sd_top = s_sd_sel; return; }

    while (s_sd_top < s_sd_sel) {
        uint16_t y = SD_BODY_Y0;
        for (int i = s_sd_top; i <= s_sd_sel; i++) {
            y = (uint16_t)(y + sd_row_h(&s_sd_entries[i]));
            if (y > SD_BODY_Y1 + 1) break;
        }
        if (y <= SD_BODY_Y1 + 1) break;
        s_sd_top++;
    }
}

/* ================================================================
 *  文件内容查看
 *
 *  整份文件读进 PSRAM（128KB 以内），拆成行偏移表；
 *  翻页只重画当前这一条，不再重读文件。文件超过 128KB 时只显示前 128KB。
 * ================================================================ */

#define SD_VIEW_MAX_READ  (128 * 1024)

static char *s_sd_view_buf = NULL;
static size_t s_sd_view_buf_len = 0;
static int  *s_sd_view_offsets = NULL;
static int   s_sd_view_offsets_cap = 0;

static void sd_view_free_buf(void)
{
    if (s_sd_view_buf) { free(s_sd_view_buf); s_sd_view_buf = NULL; }
    s_sd_view_buf_len = 0;
    if (s_sd_view_offsets) { free(s_sd_view_offsets); s_sd_view_offsets = NULL; }
    s_sd_view_offsets_cap = 0;
    s_sd_view_total = 0;
}

static int sd_view_add_line(int off)
{
    if (!s_sd_view_offsets) {
        s_sd_view_offsets_cap = 256;
        s_sd_view_offsets = (int *)heap_caps_malloc(
            s_sd_view_offsets_cap * sizeof(int), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_sd_view_offsets) {
            s_sd_view_offsets = (int *)malloc(s_sd_view_offsets_cap * sizeof(int));
        }
        if (!s_sd_view_offsets) return -1;
    } else if (s_sd_view_total >= s_sd_view_offsets_cap) {
        s_sd_view_offsets_cap *= 2;
        int *p = (int *)heap_caps_realloc(s_sd_view_offsets,
                                          s_sd_view_offsets_cap * sizeof(int),
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!p) return -1;
        s_sd_view_offsets = p;
    }
    s_sd_view_offsets[s_sd_view_total++] = off;
    return 0;
}

/** 取第 idx 行到 dst（去掉行尾 \r\n），返回字节数 */
static int sd_view_get_line(char *dst, size_t dn, int idx)
{
    if (!s_sd_view_buf || idx < 0 || idx >= s_sd_view_total) { dst[0] = '\0'; return 0; }
    int off = s_sd_view_offsets[idx];
    const char *start = s_sd_view_buf + off;
    const char *end = memchr(start, '\n', s_sd_view_buf_len - (size_t)off);
    size_t n = end ? (size_t)(end - start) : (s_sd_view_buf_len - (size_t)off);
    if (n > dn - 1) n = dn - 1;
    memcpy(dst, start, n);
    dst[n] = '\0';
    while (n > 0 && (dst[n - 1] == '\r' || dst[n - 1] == '\n')) { dst[--n] = '\0'; }
    return (int)n;
}

/**
 * @brief 单个码点 → 字库里肯定有的单字节替代
 *
 * 为什么需要它：字库只有 ASCII + GB2312，日志里常见的
 *   - UTF-8 BOM（U+FEFF，ESP-IDF 的 log 文件开头就有）
 *   - 制表符框线 ┌─┐│└┘（U+2500..257F）
 *   - ★ ● 省略号、弯引号
 * 在字库里查不到，font.c 一律画成 '?'，一行日志前面顶着一串问号。
 * 这里在**读进来之后、建行偏移表之前**就地换成 ASCII，
 * 换成单字节一定不比原字符长，所以可以原地压缩，不用第二块缓冲区。
 *
 * @return '>' 0 = 换成这个 ASCII 字符
 * @return  0  = 整段丢掉（BOM、零宽字符、其它控制符）
 * @return -1  = 原样保留（汉字、ASCII 等）
 */
static int sd_cp_sub(uint32_t cp)
{
    if (cp == 0xFEFF)                       return 0;   /* BOM */
    if (cp == 0x00A0)                       return ' '; /* 不换行空格 */
    if (cp >= 0x200B && cp <= 0x200F)       return 0;   /* 零宽 / 方向标记 */
    if (cp == 0xFFFD)                       return '?'; /* 已是替换符 */
    if (cp >= 0x2500 && cp <= 0x257F) {                 /* 框线字符 */
        if (cp == 0x2500 || cp == 0x2501)   return '-';
        if (cp == 0x2502 || cp == 0x2503)   return '|';
        return '+';
    }
    if (cp == 0x2022 || cp == 0x25CF ||                 /* • ● ★ ☆ */
        cp == 0x2605 || cp == 0x2606)       return '*';
    if (cp == 0x2026)                       return '.'; /* … */
    if (cp == 0x2013 || cp == 0x2014)       return '-'; /* – — */
    if (cp == 0x2018 || cp == 0x2019)       return '\'';
    if (cp == 0x201C || cp == 0x201D)       return '"';
    /* 其它控制字符丢掉；但 \t \r \n 必须留着 —— 换行符是拆行偏移表的依据，
     * 在这里删掉整份文件就变成一行了。 */
    if (cp < 0x20 && cp != '\t' && cp != '\n' && cp != '\r') return 0;
    return -1;
}

/** 就地清洗整个已读入的文件缓冲（换成 ASCII / 丢控制符），并回写长度 */
static void sd_text_sanitize(void)
{
    if (!s_sd_view_buf || s_sd_view_buf_len == 0) {
        return;
    }

    char  *s = s_sd_view_buf;
    size_t n = s_sd_view_buf_len;
    size_t r = 0;       /* 读下标 */
    size_t w = 0;       /* 写下标，恒 <= r */

    while (r < n) {
        uint32_t cp = 0;
        int len = sd_u8_next(s + r, &cp);
        int sub = sd_cp_sub(cp);

        if (sub > 0) {
            s[w++] = (char)sub;
        } else if (sub < 0) {
            if (w != r) {
                memmove(s + w, s + r, (size_t)len);
            }
            w += (size_t)len;
        }
        /* sub == 0：丢掉这个字符 */
        r += (size_t)len;
    }

    s_sd_view_buf_len = w;
    s_sd_view_buf[w]  = '\0';
}

static bool sd_view_load(void)
{
    sd_view_free_buf();

    FILE *fp = fopen(s_sd_view_path, "rb");
    if (!fp) return false;

    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz < 0) { fclose(fp); return false; }

    size_t alloc = (sz > 0 && (size_t)sz <= SD_VIEW_MAX_READ) ? (size_t)sz : SD_VIEW_MAX_READ;
    s_sd_view_buf = (char *)heap_caps_malloc(alloc + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_sd_view_buf) s_sd_view_buf = (char *)malloc(alloc + 1);
    if (!s_sd_view_buf) { fclose(fp); return false; }

    s_sd_view_buf_len = fread(s_sd_view_buf, 1, alloc, fp);
    s_sd_view_buf[s_sd_view_buf_len] = '\0';
    fclose(fp);

    /* 先清洗再建行偏移表：清洗会改字节数（BOM 删掉、框线换成 1 字节 ASCII），
     * 顺序反了偏移表就全错位了 */
    sd_text_sanitize();

    /* 空文件（比如开机后没写过日志的 .log）也当成"一页空内容"，
     * 不要报"打开失败"——文件本身是好的，只是没内容 */
    sd_view_add_line(0);
    for (size_t i = 0; i < s_sd_view_buf_len; i++) {
        if (s_sd_view_buf[i] == '\n' && (int)(i + 1) < (int)s_sd_view_buf_len) {
            sd_view_add_line((int)(i + 1));
        }
    }
    return s_sd_view_total > 0;
}

/** 表头：文件名。24 号放不下就降到 16 号，再放不下用 ".." 截断 */
static void sd_draw_view_header(void)
{
    char title[64];
    snprintf(title, sizeof(title), "%s", s_sd_view_name[0] ? s_sd_view_name : "日志");

    uint16_t maxw = (uint16_t)(tft_width() - 10);

    if (font_text_width(title, UI_F_H1) <= maxw) {
        draw_header(title);
        return;
    }

    /* 16 号版表头：底色带和分隔线和 draw_header 保持一致 */
    tft_fill_rect(0, 0, (uint16_t)(tft_width() - 1), (uint16_t)(SET_HEADER_H - 1), UI_COLOR_PANEL);
    tft_draw_line(0, SET_HEADER_H, (uint16_t)(tft_width() - 1), SET_HEADER_H, UI_COLOR_FRAME);
    s_wb_show = false;
    s_wb_st = -1;

    sd_ellipsis(title, maxw, UI_F_H2);
    font_draw_utf8(6, 8, title, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H2);
}

/**
 * @brief 日志行 → 显示颜色
 *
 * 优先认 logfile 写进去的分类标签（FW46 起每行都有
 * `时间戳 [正常]/[警告]/[错误] 级别 正文`）：
 *   错误 → 红   警告 → 黄   正常 → 绿
 *
 * 老日志（FW45 及以前）没有标签，退回按时间戳后面那个级别字母判：
 * `2026-10-31 18:51:02 W (1234) WIFI: ...` 里第 20 个字符就是级别。
 */
static uint16_t sd_line_color(const char *line)
{
    if (strstr(line, "[错误]") != NULL) return UI_COLOR_BATTERY_LOW;
    if (strstr(line, "[警告]") != NULL) return UI_COLOR_BAR_50;
    if (strstr(line, "[正常]") != NULL) return UI_COLOR_PRESS;

    char lv = (strlen(line) > 20) ? line[20] : '\0';   /* 20 字节时间戳之后的第一位 */

    if (lv == 'E') return UI_COLOR_BATTERY_LOW;
    if (lv == 'W') return UI_COLOR_BAR_50;
    if (lv == 'I') return UI_COLOR_PRESS;

    if (strstr(line, "ERR") || strstr(line, "Error"))     return UI_COLOR_BATTERY_LOW;
    if (strstr(line, "WARN") || strstr(line, "Warning"))  return UI_COLOR_BAR_50;
    if (strstr(line, "INFO"))                             return UI_COLOR_PRESS;
    return UI_COLOR_TEXT;
}

static void sd_view_render(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    sd_draw_view_header();

    char line[512];
    sd_view_get_line(line, sizeof(line), s_sd_view_top);

    ESP_LOGI(TAG, "SD_VIEW[%d/%d]: %s", s_sd_view_top + 1, s_sd_view_total, line);

    uint16_t fg = sd_line_color(line);

    /* 正文：一条一页，按宽度折行，最多 12 行（38..266 共 229px） */
    int maxrows = (SD_BODY_Y1 - SD_BODY_Y0 + 1) / SD_LINE_H;
    sd_wrap(line, SD_X2 - SD_X0 - 4, maxrows, SD_X0, SD_BODY_Y0, SD_LINE_H, fg, UI_COLOR_BG, true);

    char page[24];
    snprintf(page, sizeof(page), "%d/%d", s_sd_view_top + 1, s_sd_view_total);
    sd_draw_footer(NULL, page, true);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/** 非文本文件 / 打不开时的信息页：名字折行显示，下面给大小 */
static void sd_draw_info_page(const char *title, const char *name, const char *note, uint32_t size)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header(title);

    uint16_t y = SD_BODY_Y0;
    if (name && name[0]) {
        int n = sd_wrap(name, SD_X2 - SD_X0 - 4, 4, SD_X0, y, SD_LINE_H,
                        UI_COLOR_VALUE, UI_COLOR_BG, true);
        y = (uint16_t)(y + (n > 0 ? n : 1) * SD_LINE_H + 6);
    }

    if (note && note[0]) {
        font_draw_utf8(SD_X0, y, note, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        y = (uint16_t)(y + SD_LINE_H + 2);
    }

    if (size > 0) {
        char sz[24];
        sd_fmt_size(sz, sizeof(sz), size);
        font_draw_utf8(SD_X0, y, sz, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    }

    sd_draw_footer(NULL, NULL, false);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
    s_sd_mode = SD_MODE_VIEW;       /* 让 L 下走 sd_close_view() 回列表 */
    s_sd_view_path[0] = '\0';
}

/* ================================================================
 *  进入 / 离开
 * ================================================================ */

static void enter_sd_browser(void)
{
    s_sd_mode = SD_MODE_LIST;
    s_sd_sel = 0;
    s_sd_top = 0;
    s_sd_back_sp = 0;
    snprintf(s_sd_cwd, sizeof(s_sd_cwd), "/sdcard");
    s_sd_need_scan = true;
    s_sd_view_path[0] = '\0';
    s_sd_view_name[0] = '\0';
    s_sd_view_top = 0;
    s_sd_view_total = 0;
    s_state = UI_STATE_SD_BROWSER;
    clear_key_state();
    beep_request(2);
    draw_sd_list();
    ESP_LOGI(TAG, "进入 SD卡浏览");
}

static void sd_close_view(void);

static void leave_sd_browser(void)
{
    if (s_sd_mode == SD_MODE_VIEW) sd_close_view();
    sd_free_entries();
    clear_key_state();
    beep_request(2);
    ESP_LOGI(TAG, "离开 SD卡浏览 -> 主界面");
    enter_home();
}

static void sd_close_view(void)
{
    s_sd_view_path[0] = '\0';
    s_sd_view_name[0] = '\0';
    s_sd_view_size = 0;
    s_sd_view_top = 0;
    sd_view_free_buf();
    s_sd_mode = SD_MODE_LIST;
    if (s_sd_need_scan) sd_scan_dir();
    draw_sd_list();
}

static void sd_enter_dir(int idx)
{
    if (s_sd_back_sp < 8) s_sd_back_stack[s_sd_back_sp++] = idx;
    sd_entry_t *e = &s_sd_entries[idx];
    char newpath[256];
    sd_join_path(newpath, sizeof(newpath), s_sd_cwd, e->name);
    ESP_LOGI(TAG, "SD卡：进入 %s", newpath);
    strncpy(s_sd_cwd, newpath, sizeof(s_sd_cwd) - 1);
    s_sd_cwd[sizeof(s_sd_cwd) - 1] = '\0';
    s_sd_sel = 0;
    s_sd_top = 0;
    s_sd_need_scan = true;
}

static void sd_go_parent(void)
{
    if (!strcmp(s_sd_cwd, "/sdcard")) {
        leave_sd_browser();
        return;
    }
    char parent[256];
    sd_parent_path(parent, sizeof(parent), s_sd_cwd);
    ESP_LOGI(TAG, "SD卡：返回上一级 %s", parent);
    strncpy(s_sd_cwd, parent, sizeof(s_sd_cwd) - 1);
    s_sd_cwd[sizeof(s_sd_cwd) - 1] = '\0';
    s_sd_sel = 0;
    s_sd_top = 0;
    s_sd_need_scan = true;
    if (s_sd_back_sp > 0) {
        s_sd_sel = s_sd_back_stack[--s_sd_back_sp];
    }
    ESP_LOGI(TAG, "SD卡：返回后选中 idx=%d (stack_sp=%d)", s_sd_sel, s_sd_back_sp);
}

/* ================================================================
 *  翻页键（带自动连发）
 *
 *  按下立刻走一步，按住超过 SD_REP_DELAY_MS 之后每 SD_REP_EVERY_MS 再走一步，
 *  这样几百页的日志不用一下一下点。
 *  R 上下左右四个键都吃，并且在这里把短按事件消费掉，
 *  免得松手后那一下又被别处当成一次新按键。
 * ================================================================ */
#define SD_REP_DELAY_MS   500
#define SD_REP_EVERY_MS   150

static int  s_sd_rep_dir = 0;
static uint32_t s_sd_rep_ms = 0;

/** @return -1 = 上一页/上移，+1 = 下一页/下移，0 = 没动 */
static int sd_page_key(uint32_t now_ms)
{
    /* 列表/翻页统一用 R 四向（按住连发），左右也当上/下 */
    bool up = (s_key[KEY_IDX_R_UP].state == 2) || (s_key[KEY_IDX_R_LEFT].state == 2);
    bool dn = (s_key[KEY_IDX_R_DOWN].state == 2) || (s_key[KEY_IDX_R_RIGHT].state == 2);

    (void)key_single(KEY_IDX_R_UP);
    (void)key_single(KEY_IDX_R_LEFT);
    (void)key_single(KEY_IDX_R_DOWN);
    (void)key_single(KEY_IDX_R_RIGHT);

    if (!up && !dn) {
        s_sd_rep_dir = 0;
        return 0;
    }

    int dir = up ? -1 : 1;          /* 同时按下时按"上"算 */
    if (dir != s_sd_rep_dir) {
        s_sd_rep_dir = dir;
        s_sd_rep_ms = now_ms + SD_REP_DELAY_MS;
        return dir;
    }
    if (now_ms >= s_sd_rep_ms) {
        s_sd_rep_ms = now_ms + SD_REP_EVERY_MS;
        return dir;
    }
    return 0;
}

static void sd_browser_step(uint32_t now_ms)
{
    /* 诊断：L 上 / L 下 的电平每次变化都记一行。页面里"按了没反应"时，
     * 看日志就能分清是键没读到、还是读到了但状态机没响应。 */
    {
        static bool up_lvl = false, dn_lvl = false;
        bool nu = (s_key[KEY_IDX_L_UP].state == 2);
        bool nd = (s_key[KEY_IDX_L_DOWN].state == 2);
        if (nu != up_lvl) {
            up_lvl = nu;
            ESP_LOGI(TAG, "SD卡：L上 电平=%d 模式=%d 路径=%s", nu, s_sd_mode, s_sd_cwd);
        }
        if (nd != dn_lvl) {
            dn_lvl = nd;
            ESP_LOGI(TAG, "SD卡：L下 电平=%d 模式=%d 路径=%s", nd, s_sd_mode, s_sd_cwd);
        }
    }

    if (s_sd_mode == SD_MODE_VIEW) {
        /* ====== 查看模式：一条一页 ====== */
        int dir = sd_page_key(now_ms);
        if (dir && s_sd_view_path[0] && s_sd_view_total > 0) {
            int np = s_sd_view_top + dir;
            if (np < 0) np = 0;
            if (np > s_sd_view_total - 1) np = s_sd_view_total - 1;
            if (np != s_sd_view_top) {
                s_sd_view_top = np;
                beep_request(1);
                sd_view_render();
            }
        }
        /* R上 = 跳到最后一页（日志一直在长，看最新的方便）；R下 = 回列表 */
        if (key_ok() && s_sd_view_path[0] && s_sd_view_total > 0) {
            int last = s_sd_view_total - 1;
            if (last != s_sd_view_top) {
                s_sd_view_top = last;
                beep_request(1);
                sd_view_render();
            }
        }
        (void)key_dec();
        (void)key_inc();
        key_flush_unused();
        if (key_back()) {
            ESP_LOGI(TAG, "SD卡：R下（正在看文件）-> 回到列表");
            sd_close_view();
            beep_request(1);
            return;
        }
        update_bar(0);
        return;
    }

    /* ====== 列表模式 ====== */
    if (s_sd_need_scan) sd_scan_dir();

    int dir = sd_page_key(now_ms);
    if (dir && s_sd_count > 0) {
        s_sd_sel = (s_sd_sel + dir + s_sd_count) % s_sd_count;
        sd_ensure_visible();
        draw_sd_list();
        beep_request(1);
    }

    if (key_back()) {
        ESP_LOGI(TAG, "SD卡：R下（列表里）-> 上一级（当前=%s）", s_sd_cwd);
        sd_go_parent();
        beep_request(1);
        if (s_state != UI_STATE_SD_BROWSER) return;   /* 已经在根目录，退回主界面了 */
        /* 目录变了就必须重画：draw_sd_list() 内部自己会先扫盘。
         * 以前这里加了 !s_sd_need_scan 的条件，刚退到上一级时 need_scan 是 true，
         * 结果什么都没画——屏幕还停在上一个目录，看着像"按了没反应"，
         * 要再按别的键触发一次重画才看见。 */
        draw_sd_list();
        return;
    }

    if (key_ok()) {
        if (s_sd_count == 0) return;
        sd_entry_t *e = &s_sd_entries[s_sd_sel];
        if (e->is_dir) {
            ESP_LOGI(TAG, "SD卡：R上 -> 进入文件夹 %s", e->name);
            sd_enter_dir(s_sd_sel);
            draw_sd_list();
        } else if (is_log_ext(e->name)) {
            char full[256];
            sd_join_path(full, sizeof(full), s_sd_cwd, e->name);
            strncpy(s_sd_view_path, full, sizeof(s_sd_view_path) - 1);
            s_sd_view_path[sizeof(s_sd_view_path) - 1] = '\0';
            strncpy(s_sd_view_name, e->name, sizeof(s_sd_view_name) - 1);
            s_sd_view_name[sizeof(s_sd_view_name) - 1] = '\0';
            s_sd_view_size = e->size;
            s_sd_view_top = 0;
            ESP_LOGI(TAG, "SD卡：R上 -> 打开文件 %s（%u 字节）", e->name, (unsigned)e->size);

            if (sd_view_load()) {
                s_sd_mode = SD_MODE_VIEW;
                ESP_LOGI(TAG, "SD卡：这个文件共 %d 条", s_sd_view_total);
                sd_view_render();
            } else {
                sd_draw_info_page("打开失败", e->name, "文件读不出来", e->size);
            }
        } else {
            sd_draw_info_page("文件信息", e->name, "不是文本文件，看不了", e->size);
        }
        beep_request(2);
        return;
    }

    (void)key_dec();
    (void)key_inc();
    key_flush_unused();
    update_bar(0);
}

/* ================================================================
 *  开机音乐
 *
 *  曲谱库（就像字库 / 图库一样，全在卡上，换歌不用重烧固件）：
 *
 *      /sdcard/assets/audio/           ← 曲谱文件放这里
 *          supermariobros.txt           一个文件一首曲子
 *          zeldatheme.txt
 *          list.txt                     曲目清单：文件名 <Tab> 中文名
 *
 *  曲谱文件的格式见 buzzer.h 里 buzzer_melody_play_file() 的注释，
 *  每行「音名 时长(毫秒)」。想自己转 MIDI / RTTTL，用 python_tools/歌曲转蜂鸣器.py。
 *
 *  没有 list.txt 就直接列出目录里的 .txt，显示名就是文件名。
 *  界面上只列 list.txt 里写到的曲子，没写进去的不显示。
 *
 *  选中的曲目存在 AT24C02 的 0x27（开关状态的 buf[7]）：
 *      0        = 开机不放音乐
 *      n (1..)  = 放列表里第 n 首
 * ================================================================ */

#define BOOT_MU_DIR       "/sdcard/assets/audio"
#define BOOT_MU_LIST      BOOT_MU_DIR "/list.txt"
#define BOOT_MU_MAX       48       /* 一次最多认多少首（卡上再多也只列前 48 首） */
#define BOOT_MU_NAME_LEN  40       /* 中文名最长 13 个字（UTF-8 一个字 3 字节） */
#define BOOT_MU_FILE_LEN  32

/* ---- 版面：38..69 开关行，74..241 曲目列表（4 行 × 42），246/268 底部提示 ---- */
#define MU_SW_Y0     38
#define MU_SW_H      32
#define MU_LIST_Y0   74
#define MU_ITEM_H    42
#define BOOT_MU_VIS  4

/* 开机只放开头这么久；设置页里试听仍然放整首 */
#define BOOT_MU_BOOT_MS  3000

/* 默认关：EEPROM 读不出来（空白/被别的模块覆盖）时宁可安静，也不要在
 * 用户明明关掉之后每次开机又响一遍。想开机响一次就得先进设置页打开。 */
static bool    s_boot_mu_on      = false;
static uint8_t s_boot_mu_idx     = 0;      /* 开机放第几首（0 起） */
static int     s_boot_mu_count   = 0;
static bool    s_boot_mu_scanned = false;
static int     s_boot_mu_cur     = 0;      /* 光标：0 = 开关行，1..count = 第几首 */
static int     s_boot_mu_top     = 0;      /* 列表顶上是第几首（滚动用） */

static char     s_mu_file[BOOT_MU_MAX][BOOT_MU_FILE_LEN];
static char     s_mu_name[BOOT_MU_MAX][BOOT_MU_NAME_LEN];
static uint32_t s_mu_ms[BOOT_MU_MAX];      /* 放过才知道多长，0 = 还没放过 */

/** 去掉行尾的 \r\n 和前导空白 */
static char *mu_trim(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' || s[n - 1] == ' ')) {
        s[--n] = '\0';
    }
    return s;
}

/** 扫一遍曲谱目录；只做一次，切页不重扫（改完歌重启即可） */
static void boot_mu_scan(void)
{
    if (s_boot_mu_scanned) return;
    s_boot_mu_scanned = true;
    s_boot_mu_count = 0;

    /* 1) 有 list.txt 就按它写的顺序和中文名来 */
    FILE *lf = fopen(BOOT_MU_LIST, "r");
    if (lf != NULL) {
        char line[96];
        while (s_boot_mu_count < BOOT_MU_MAX && fgets(line, sizeof(line), lf) != NULL) {
            char *p = mu_trim(line);
            if (*p == '\0' || *p == '#') continue;

            /* 第一个词是文件名，剩下的整段是显示名 */
            char *name = p;
            while (*name != '\0' && *name != ' ' && *name != '\t') name++;
            if (*name == '\0') continue;          /* 只有文件名没有名字，跳过 */
            *name++ = '\0';
            name = mu_trim(name);

            snprintf(s_mu_file[s_boot_mu_count], BOOT_MU_FILE_LEN, "%s", p);
            if (*name != '\0') {
                snprintf(s_mu_name[s_boot_mu_count], BOOT_MU_NAME_LEN, "%s", name);
            } else {
                snprintf(s_mu_name[s_boot_mu_count], BOOT_MU_NAME_LEN, "%s", p);
            }
            s_boot_mu_count++;
        }
        fclose(lf);
        if (s_boot_mu_count > 0) {
            ESP_LOGI(TAG, "开机音乐库：list.txt 里有 %d 首", s_boot_mu_count);
            return;
        }
    }

    /* 2) 没 list.txt：直接列目录里的 .txt */
    DIR *d = opendir(BOOT_MU_DIR);
    if (d == NULL) {
        ESP_LOGW(TAG, "开机音乐：打不开 %s（卡没插 / 没建这个目录）", BOOT_MU_DIR);
        return;
    }

    struct dirent *ent;
    while (s_boot_mu_count < BOOT_MU_MAX && (ent = readdir(d)) != NULL) {
        const char *nm = ent->d_name;
        size_t len = strlen(nm);
        if (len < 5 || len >= BOOT_MU_FILE_LEN) continue;
        if (strcasecmp(nm + len - 4, ".txt") != 0) continue;
        if (strcasecmp(nm, "list.txt") == 0) continue;

        /* 上面已经保证 len < BOOT_MU_FILE_LEN，不过得让编译器也看得出来 */
        snprintf(s_mu_file[s_boot_mu_count], BOOT_MU_FILE_LEN, "%.*s",
                 (int)(len < BOOT_MU_FILE_LEN - 1 ? len : BOOT_MU_FILE_LEN - 1), nm);
        /* 显示名去掉扩展名 */
        snprintf(s_mu_name[s_boot_mu_count], BOOT_MU_NAME_LEN, "%.*s",
                 (int)(len - 4), nm);
        s_boot_mu_count++;
    }
    closedir(d);
    ESP_LOGI(TAG, "开机音乐库：目录里有 %d 首", s_boot_mu_count);
}

/** 光标落在第 i 首（0 起）时，把列表滚到能看见它 */
static void mu_scroll_to(int i)
{
    if (i < s_boot_mu_top) s_boot_mu_top = i;
    if (i >= s_boot_mu_top + BOOT_MU_VIS) s_boot_mu_top = i - BOOT_MU_VIS + 1;
    if (s_boot_mu_top < 0) s_boot_mu_top = 0;
    if (s_boot_mu_top > s_boot_mu_count - BOOT_MU_VIS) {
        s_boot_mu_top = s_boot_mu_count - BOOT_MU_VIS;
    }
    if (s_boot_mu_top < 0) s_boot_mu_top = 0;
}

/** 放第 i 首（0 起），顺便把时长记下来 */
static void mu_play_idx(int i)
{
    if (i < 0 || i >= s_boot_mu_count) return;

    char path[160];
    snprintf(path, sizeof(path), BOOT_MU_DIR "/%s", s_mu_file[i]);

    uint32_t ms = 0;
    if (buzzer_melody_play_file_ex(path, &ms) != ESP_OK) {
        ESP_LOGW(TAG, "开机音乐：%s 放不出来", path);
        s_mu_ms[i] = 0;
        return;
    }
    s_mu_ms[i] = ms;
    ESP_LOGI(TAG, "试听：%s（%u 毫秒）", s_mu_name[i], (unsigned)ms);
}

/** 毫秒 -> "1:23"；0 表示还没放过，显示 "--:--" */
static void mu_fmt_ms(uint32_t ms, char *buf, size_t n)
{
    if (ms == 0) {
        snprintf(buf, n, "--:--");
        return;
    }
    snprintf(buf, n, "%u:%02u", (unsigned)(ms / 60000u),
             (unsigned)((ms / 1000u) % 60u));
}

static void draw_boot_music(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("开机音乐");

    uint16_t x0 = 8;
    uint16_t x1 = (uint16_t)(tft_width() - 9);

    /* ---- 开关行 ---- */
    {
        uint16_t y1 = MU_SW_Y0;
        uint16_t y2 = (uint16_t)(y1 + MU_SW_H - 1);
        bool sel = (s_boot_mu_cur == 0);
        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

        tft_fill_rect(x0, y1, x1, y2, bg);
        if (sel) {
            draw_sel_marker(x0, y1, y2);
        }

        font_draw_utf8((uint16_t)(x0 + 8), (uint16_t)(y1 + 4),
                       "开机播放", fg, bg, UI_F_H1);

        const char *st = s_boot_mu_on ? "开" : "关";
        uint16_t sw = font_text_width(st, UI_F_H1);
        font_draw_utf8((uint16_t)(x1 - 8 - sw), (uint16_t)(y1 + 4), st,
                       s_boot_mu_on ? UI_COLOR_PRESS : UI_COLOR_TEXT, bg, UI_F_H1);
    }

    /* ---- 曲目列表 ---- */
    if (s_boot_mu_count == 0) {
        font_draw_utf8((uint16_t)(x0 + 8), MU_LIST_Y0 + 20,
                       "卡上没有曲谱", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8((uint16_t)(x0 + 8), MU_LIST_Y0 + 44,
                       "放 assets/audio/", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        font_draw_utf8((uint16_t)(x0 + 8), MU_LIST_Y0 + 68,
                       "见 README.txt", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    }

    for (int slot = 0; slot < BOOT_MU_VIS; slot++) {
        int t = s_boot_mu_top + slot;
        if (t >= s_boot_mu_count) break;

        uint16_t y1 = (uint16_t)(MU_LIST_Y0 + slot * MU_ITEM_H);
        uint16_t y2 = (uint16_t)(y1 + MU_ITEM_H - 2);
        bool sel = (s_boot_mu_cur == t + 1);
        uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

        tft_fill_rect(x0, y1, x1, y2, bg);
        if (sel) {
            draw_sel_marker(x0, y1, y2);
        }

        font_draw_utf8((uint16_t)(x0 + 8), (uint16_t)(y1 + 4),
                       s_mu_name[t], fg, bg, UI_F_H2);

        /* 第二行：左边标出哪个是开机用的，右边是时长 */
        if (t == (int)s_boot_mu_idx) {
            font_draw_utf8((uint16_t)(x0 + 8), (uint16_t)(y1 + 22),
                           "开机用这首", UI_COLOR_PRESS, bg, UI_F_H2);
        } else if (sel) {
            font_draw_utf8((uint16_t)(x0 + 8), (uint16_t)(y1 + 22),
                           "正在试听", UI_COLOR_TEXT, bg, UI_F_H2);
        }

        char msbuf[12];
        mu_fmt_ms(s_mu_ms[t], msbuf, sizeof(msbuf));
        uint16_t mw = font_text_width(msbuf, UI_F_H2);
        font_draw_utf8((uint16_t)(x1 - 8 - mw), (uint16_t)(y1 + 22),
                       msbuf, UI_COLOR_TEXT, bg, UI_F_H2);
    }
    draw_list_scrollbar(s_boot_mu_count, s_boot_mu_top, BOOT_MU_VIS,
                        MU_LIST_Y0,
                        (uint16_t)(MU_LIST_Y0 + BOOT_MU_VIS * MU_ITEM_H - 2));

    /* ---- 底部 ---- */
    char cnt[16];
    if (s_boot_mu_cur >= 1) {
        snprintf(cnt, sizeof(cnt), "%d/%d", s_boot_mu_cur, s_boot_mu_count);
    } else {
        snprintf(cnt, sizeof(cnt), "共%d首", s_boot_mu_count);
    }
    uint16_t cw = font_text_width(cnt, UI_F_H2);
    font_draw_utf8((uint16_t)(x1 - cw), 246, cnt, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_boot_music(void)
{
    boot_mu_scan();

    if (s_boot_mu_idx >= s_boot_mu_count) s_boot_mu_idx = 0;
    s_boot_mu_cur = (s_boot_mu_count > 0) ? (int)s_boot_mu_idx + 1 : 0;
    s_boot_mu_top = 0;
    mu_scroll_to(s_boot_mu_cur - 1);

    s_state = UI_STATE_BOOT_MUSIC;
    clear_key_state();
    draw_boot_music();
    beep_request(2);
    ESP_LOGI(TAG, "进入 开机音乐：开关=%d 共 %d 首", (int)s_boot_mu_on, s_boot_mu_count);
}

static void leave_boot_music(void)
{
    buzzer_melody_stop();       /* 试听没放完也别带到设置页去 */
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 开机音乐 -> 设置");
}

static void boot_music_step(uint32_t now_ms)
{
    (void)now_ms;

    if (s_boot_mu_count == 0) {
        (void)key_nav_up();
        (void)key_nav_down();
        (void)key_dec();
        (void)key_inc();
        (void)key_ok();
        key_flush_unused();
        if (key_back()) leave_boot_music();
        return;
    }

    /* 上下翻：停在哪个就放哪个（试听放整首，不掐 3 秒） */
    if (key_nav_up() && s_boot_mu_cur > 0) {
        s_boot_mu_cur--;
        mu_scroll_to(s_boot_mu_cur - 1);
        beep_request(1);
        buzzer_melody_set_limit(0);
        if (s_boot_mu_cur >= 1) mu_play_idx(s_boot_mu_cur - 1);
        draw_boot_music();          /* 时长已经拿到了，一次画完 */
    }
    if (key_nav_down() && s_boot_mu_cur < s_boot_mu_count) {
        s_boot_mu_cur++;
        mu_scroll_to(s_boot_mu_cur - 1);
        beep_request(1);
        buzzer_melody_set_limit(0);
        if (s_boot_mu_cur >= 1) mu_play_idx(s_boot_mu_cur - 1);
        draw_boot_music();
    }

    if (s_boot_mu_cur == 0) {
        if (key_any_adjust()) {
            s_boot_mu_on = !s_boot_mu_on;
            if (!s_boot_mu_on) buzzer_melody_stop();
            prefs_save_switches();
            draw_boot_music();
            beep_request(1);
            ESP_LOGI(TAG, "开机音乐开关 -> %s", s_boot_mu_on ? "开" : "关");
        }
    } else {
        (void)key_dec();                    /* 曲目行：左右不用，吃掉别串到开关上 */
        (void)key_inc();
    }
    key_flush_unused();

    /* R上：把光标这首定为开机曲目 */
    if (key_ok()) {
        if (s_boot_mu_cur >= 1) {
            s_boot_mu_idx = (uint8_t)(s_boot_mu_cur - 1);
            if (!s_boot_mu_on) {
                s_boot_mu_on = true;        /* 选了曲子还关着就不合理，顺手打开 */
            }
            prefs_save_switches();
            draw_boot_music();
            beep_request(2);
            ESP_LOGI(TAG, "开机音乐选定：%s", s_mu_name[s_boot_mu_idx]);
        }
    }

    if (key_back()) {
        leave_boot_music();
    }
}

/* ================================================================
 *  摇杆 / 旋钮校准
 *
 *  入口：设置 > 摇杆旋钮校准
 *    列表页：左摇杆 / 右摇杆 / 左旋钮 / 右旋钮 / 全部恢复默认
 *    旋钮页：154x56 大进度条 + 记录最小/最大 + 反向 + 手调上下限
 *    摇杆页：92x92 大方框 + X/Y 记录最小/最大/中位 + 死区 + 反向 X/Y + 交换 XY
 *
 *  页面上显示的是 0~500 的刻度（摇杆中位 250），遥控页仍然是 0~100，
 *  两边走 calib_* 同一套映射，读数永远对得上。
 *  页面上看到的是**校准之后**的值——只有这样，反向和交换 XY 才能当场看出来。
 * ================================================================ */

static void enter_calib_knob(calib_item_t it);
static void enter_calib_stick(calib_item_t it);

#define CAL_ROW_X       8
#define CAL_ROW_W       154
#define CAL_ROW_Y0      42
#define CAL_ROW_H       34
#define CAL_LIST_CNT    5
#define CAL_LIST_RESET  4           /* 「全部恢复默认」是最后一行 */

static const char *s_cal_list_name[CAL_LIST_CNT] = {
    "左摇杆", "右摇杆", "左旋钮", "右旋钮", "全部恢复默认",
};

/* 显示顺序（摇杆在前）和 calib_item_t 的枚举顺序不一样，中间用这张表对上 */
static const calib_item_t s_cal_list_pick[CAL_LIST_CNT] = {
    CAL_STICK_L, CAL_STICK_R, CAL_KNOB_L, CAL_KNOB_R, CAL_KNOB_L,
};

static int       s_cal_sel = 0;
static bool      s_cal_confirm = false;
static int       s_cal_confirm_sel = 1;      /* 0=确认 1=取消，默认取消防误触 */

/* 子页共用 */
static calib_item_t s_cal_cur = CAL_KNOB_L;
static int          s_cal_row = 0;
static int          s_cal_top = 0;

/* R 左右长按连发（改上下限/死区时用），模型和 sd_page_key 一样 */
#define CAL_REP_DELAY_MS  500
#define CAL_REP_EVERY_MS  100
static int      s_cal_rep_dir = 0;
static uint32_t s_cal_rep_ms  = 0;

/** @return -1 左 / +1 右 / 0 没动；短按事件在这里消费掉 */
static int cal_rep_horiz(uint32_t now_ms)
{
    bool left  = (s_key[KEY_IDX_L_LEFT].state  == 2);
    bool right = (s_key[KEY_IDX_L_RIGHT].state == 2);

    (void)key_dec();
    (void)key_inc();

    if (!left && !right) {
        s_cal_rep_dir = 0;
        return 0;
    }

    int dir = right ? 1 : -1;
    if (dir != s_cal_rep_dir) {
        s_cal_rep_dir = dir;
        s_cal_rep_ms  = now_ms + CAL_REP_DELAY_MS;
        return dir;
    }
    if (now_ms >= s_cal_rep_ms) {
        s_cal_rep_ms = now_ms + CAL_REP_EVERY_MS;
        return dir;
    }
    return 0;
}

static const char *cal_item_title(calib_item_t it)
{
    switch (it) {
    case CAL_KNOB_L:  return "左旋钮";
    case CAL_KNOB_R:  return "右旋钮";
    case CAL_STICK_L: return "左摇杆";
    default:          return "右摇杆";
    }
}

/** 有没有没落盘的改动；离开子页时统一存一次 */
static void calib_flush(void)
{
    if (calib_dirty()) calib_save();
}

/** 子页表头：「校准 左旋钮」（两个字 + 空格 + 三个字 = 132px，放得下） */
static void draw_cal_header(void)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "校准 %s", cal_item_title(s_cal_cur));
    draw_header(buf);
}

/* ---------------------------------------------------------------
 *  1. 列表页
 * --------------------------------------------------------------- */

static void draw_cal_list_row(int idx)
{
    uint16_t x1 = CAL_ROW_X;
    uint16_t x2 = (uint16_t)(CAL_ROW_X + CAL_ROW_W - 1);
    uint16_t y1 = (uint16_t)(CAL_ROW_Y0 + idx * CAL_ROW_H);
    uint16_t y2 = (uint16_t)(y1 + CAL_ROW_H - 1);
    bool sel = (idx == s_cal_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;
    uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }
    /* 用 16 号（cjk16 是 GB2312 全字集），不用 24 号 cjk24——
     * 24 号那张表只有界面标题用到的字，卡上一没更新就会显示成「??」 */
    uint16_t ty = (uint16_t)(y1 + (CAL_ROW_H - UI_F_H2) / 2);
    font_draw_utf8((uint16_t)(x1 + 8), ty, s_cal_list_name[idx], fg, bg, UI_F_H2);
}

static void draw_cal_list(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("摇杆旋钮校准");

    for (int i = 0; i < CAL_LIST_CNT; i++) {
        draw_cal_list_row(i);
    }
    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_calib(void)
{
    s_cal_sel = 0;
    s_cal_confirm = false;
    s_state = UI_STATE_CALIB;
    clear_key_state();
    draw_cal_list();
    beep_request(2);
    ESP_LOGI(TAG, "进入 摇杆旋钮校准");
}

static void leave_calib(void)
{
    calib_flush();
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
}

static void calib_list_step(uint32_t now_ms)
{
    (void)now_ms;

    /* ---- 全部恢复默认：确认框 ---- */
    if (s_cal_confirm) {
        bool moved = false;

        (void)key_dec();
        (void)key_inc();
        key_flush_unused();

        if (key_nav_up()) {
            if (s_cal_confirm_sel != 0) { s_cal_confirm_sel = 0; moved = true; }
        }
        if (key_nav_down()) {
            if (s_cal_confirm_sel != 1) { s_cal_confirm_sel = 1; moved = true; }
        }
        if (moved) {
            draw_confirm_dlg("全部恢复默认", s_cal_confirm_sel);
            beep_request(1);
        }

        if (key_ok()) {
            bool do_reset = (s_cal_confirm_sel == 0);
            s_cal_confirm = false;
            if (do_reset) {
                calib_reset_all();
                calib_save();
                ESP_LOGI(TAG, "校准：全部恢复默认");
            }
            draw_cal_list();
            beep_request(2);
        } else if (key_back()) {
            s_cal_confirm = false;
            draw_cal_list();
            beep_request(1);
        }

        update_bar(0);
        return;
    }

    /* ---- 上下选 ---- */
    if (key_nav_up()) {
        s_cal_sel = (s_cal_sel - 1 + CAL_LIST_CNT) % CAL_LIST_CNT;
        beep_request(1);
        draw_cal_list();
    }
    if (key_nav_down()) {
        s_cal_sel = (s_cal_sel + 1) % CAL_LIST_CNT;
        beep_request(1);
        draw_cal_list();
    }
    key_flush_unused();

    /* ---- R上：进入 / 恢复默认 ---- */
    if (key_ok()) {
        if (s_cal_sel == CAL_LIST_RESET) {
            s_cal_confirm = true;
            s_cal_confirm_sel = 1;          /* 默认停在「取消」 */
            draw_confirm_dlg("全部恢复默认", s_cal_confirm_sel);
            beep_request(1);
        } else {
            calib_item_t it = s_cal_list_pick[s_cal_sel];
            if (calib_is_stick(it)) enter_calib_stick(it);
            else                    enter_calib_knob(it);
        }
        update_bar(0);
        return;
    }
    (void)key_dec();
    (void)key_inc();

    if (key_back()) {
        leave_calib();
        return;
    }

    update_bar(0);
}

/* ---------------------------------------------------------------
 *  2. 旋钮校准页
 *
 *    ┌──────────────────────────────┐  154x56 进度条
 *    └──────────────────────────────┘
 *    值 250              原始 2048
 *      记录最小值            200
 *      记录最大值           3900
 *      反向                  关
 * --------------------------------------------------------------- */

#define KNOB_BAR_X1    8
#define KNOB_BAR_Y1    38
#define KNOB_BAR_X2    161
#define KNOB_BAR_Y2    93
#define KNOB_VAL_Y     98
#define KNOB_ROW_Y0    120
#define KNOB_ROW_H     44          /* 只剩 3 行，行加高一点好按 */

/* 上下限不给手调：旋钮的刻度就是记录到的量程平铺成 0~500，
 * 记录到的 rmin/rmax 本身就是上下限，多两行反而容易调歪。 */
typedef enum {
    KNOB_ITEM_REC_MIN = 0,
    KNOB_ITEM_REC_MAX,
    KNOB_ITEM_INV,
    KNOB_ITEM_COUNT,
} knob_item_t;

static const char *s_knob_item_name[KNOB_ITEM_COUNT] = {
    "记录最小值", "记录最大值", "反向",
};

static uint16_t s_knob_bar_v   = 0xFFFF;   /* 进度条上次画的长度 */
static uint16_t s_knob_txt_v   = 0xFFFF;
static int      s_knob_txt_raw = -2;

/**
 * 进度条只重画填充块：先把内底铺回 PANEL，再按新的比例填一条。
 * 154x56 的内底一次 8K 像素，30ms 一帧完全撑得住。
 */
static void draw_knob_bar(uint16_t v)
{
    if (v == s_knob_bar_v) return;
    s_knob_bar_v = v;

    const uint16_t ix1 = (uint16_t)(KNOB_BAR_X1 + 1);
    const uint16_t iy1 = (uint16_t)(KNOB_BAR_Y1 + 1);
    const uint16_t ix2 = (uint16_t)(KNOB_BAR_X2 - 1);
    const uint16_t iy2 = (uint16_t)(KNOB_BAR_Y2 - 1);
    const uint16_t iw  = (uint16_t)(ix2 - ix1 + 1);

    tft_fill_rect(ix1, iy1, ix2, iy2, UI_COLOR_PANEL);

    uint16_t fw = (uint16_t)((uint32_t)v * iw / CAL_SCALE);
    if (fw > 0) {
        uint16_t c = level_color((uint16_t)((uint32_t)v * 100 / CAL_SCALE));
        tft_fill_rect(ix1, iy1, (uint16_t)(ix1 + fw - 1), iy2, c);
    }
}

static void draw_knob_bar_frame(void)
{
    tft_fill_rect(KNOB_BAR_X1, KNOB_BAR_Y1, KNOB_BAR_X2, KNOB_BAR_Y2, UI_COLOR_FRAME);
    tft_fill_rect((uint16_t)(KNOB_BAR_X1 + 1), (uint16_t)(KNOB_BAR_Y1 + 1),
                  (uint16_t)(KNOB_BAR_X2 - 1), (uint16_t)(KNOB_BAR_Y2 - 1), UI_COLOR_PANEL);
}

/** 进度条下面那行：校准后的值 + 原始 ADC 值 */
static void update_knob_text(uint16_t v, int raw)
{
    char buf[24];

    if (v != s_knob_txt_v) {
        s_knob_txt_v = v;
        snprintf(buf, sizeof(buf), "值 %u", (unsigned)v);
        tft_fill_rect(8, KNOB_VAL_Y, 80, (uint16_t)(KNOB_VAL_Y + UI_F_H2 - 1), UI_COLOR_BG);
        font_draw_utf8(8, KNOB_VAL_Y, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
    }

    if (raw != s_knob_txt_raw) {
        s_knob_txt_raw = raw;
        if (raw >= 0) snprintf(buf, sizeof(buf), "原始 %d", raw);
        else          snprintf(buf, sizeof(buf), "原始 --");
        tft_fill_rect(86, KNOB_VAL_Y, 166, (uint16_t)(KNOB_VAL_Y + UI_F_H2 - 1), UI_COLOR_BG);
        font_draw_utf8(86, KNOB_VAL_Y, buf, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    }
}

static void draw_knob_row(int idx)
{
    uint16_t x1 = SET_ROW_X;
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y1 = (uint16_t)(KNOB_ROW_Y0 + idx * KNOB_ROW_H);
    uint16_t y2 = (uint16_t)(y1 + KNOB_ROW_H - 1);
    bool sel = (idx == s_cal_row);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }
    font_draw_utf8((uint16_t)(x1 + 6), (uint16_t)(y1 + 8), s_knob_item_name[idx],
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    const calib_axis_t *a = calib_axis(s_cal_cur, 0);
    char vb[20];
    switch ((knob_item_t)idx) {
    case KNOB_ITEM_REC_MIN:
        snprintf(vb, sizeof(vb), "%u", (unsigned)a->rmin);
        break;
    case KNOB_ITEM_REC_MAX:
        snprintf(vb, sizeof(vb), "%u", (unsigned)a->rmax);
        break;
    case KNOB_ITEM_INV:
        snprintf(vb, sizeof(vb), "%s", calib_inv(s_cal_cur, 0) ? "开" : "关");
        break;
    default:
        vb[0] = '\0';
    }

    uint16_t vw = font_text_width(vb, UI_F_H2);
    font_draw_utf8((uint16_t)(x2 - 6 - vw), (uint16_t)(y1 + 8), vb,
                   sel ? UI_COLOR_PRESS : UI_COLOR_VALUE, bg, UI_F_H2);
}

static void draw_knob_rows(void)
{
    for (int i = 0; i < KNOB_ITEM_COUNT; i++) {
        draw_knob_row(i);
    }
}

static void draw_cal_knob(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_cal_header();

    draw_knob_bar_frame();
    s_knob_bar_v   = 0xFFFF;
    s_knob_txt_v   = 0xFFFF;
    s_knob_txt_raw = -2;

    draw_knob_rows();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_calib_knob(calib_item_t it)
{
    s_cal_cur = it;
    s_cal_row = 0;
    s_state = UI_STATE_CALIB_KNOB;
    clear_key_state();
    draw_cal_knob();
    beep_request(2);
    ESP_LOGI(TAG, "进入 校准 %s", cal_item_title(it));
}

static void leave_calib_knob(void)
{
    calib_flush();
    s_state = UI_STATE_CALIB;
    clear_key_state();
    draw_cal_list();
    beep_request(2);
}

static void calib_knob_step(uint32_t now_ms)
{
    (void)now_ms;               /* 旋钮页没有连发调节了 */
    int ch  = (s_cal_cur == CAL_KNOB_L) ? ADC1_CH_KNOB_L : ADC1_CH_KNOB_R;
    int raw = adc_avg(ch);
    uint16_t v = calib_value(s_cal_cur, 0, raw);

    draw_knob_bar(v);
    update_knob_text(v, raw);

    /* ---- 上下：换行 ---- */
    if (key_nav_up()) {
        s_cal_row = (s_cal_row - 1 + KNOB_ITEM_COUNT) % KNOB_ITEM_COUNT;
        beep_request(1);
        draw_knob_rows();
    }
    if (key_nav_down()) {
        s_cal_row = (s_cal_row + 1) % KNOB_ITEM_COUNT;
        beep_request(1);
        draw_knob_rows();
    }

    /* ---- 左右：只有「反向」这一行用得上，其余吃掉别串行 ---- */
    if (s_cal_row == KNOB_ITEM_INV) {
        if (key_any_adjust()) {
            calib_toggle_inv(s_cal_cur, 0);
            s_cal_rep_dir = 0;
            draw_knob_rows();
            beep_request(1);
        }
    } else {
        (void)key_dec();
        (void)key_inc();
        s_cal_rep_dir = 0;
    }
    key_flush_unused();

    /* ---- R上：记录 / 切换 ---- */
    if (key_ok()) {
        switch ((knob_item_t)s_cal_row) {
        case KNOB_ITEM_REC_MIN:
            if (raw >= 0) { calib_record_min(s_cal_cur, 0, raw); calib_save(); draw_knob_rows(); beep_request(2); }
            break;
        case KNOB_ITEM_REC_MAX:
            if (raw >= 0) { calib_record_max(s_cal_cur, 0, raw); calib_save(); draw_knob_rows(); beep_request(2); }
            break;
        case KNOB_ITEM_INV:
            calib_toggle_inv(s_cal_cur, 0);
            draw_knob_rows();
            beep_request(1);
            break;
        default:
            beep_request(1);
            break;
        }
    }
    if (key_back()) {
        leave_calib_knob();
        return;
    }

    update_bar(0);
}

/* ---------------------------------------------------------------
 *  3. 摇杆校准页
 *
 *    ┌──────────┐   X 250
 *    │     +    │   原 2048
 *    │          │   Y 250
 *    └──────────┘   原 2011
 *      记录X最小 …（5 行一屏，共 10 行，滚动）
 * --------------------------------------------------------------- */

#define STK_BOX_X1     8
#define STK_BOX_Y1     38
#define STK_BOX_SIZE   92
#define STK_TRAVEL     34          /* 92/2 - 12，圆点离边框留 12px */
#define STK_KNOB_R     8
#define STK_LBL_OFF    33          /* X±/Y± 标注离中心的距离 */
#define STK_TXT_X      108
#define STK_ROW_Y0     136
#define STK_ROW_H      30
#define STK_VIS        5

typedef enum {
    STK_ITEM_XMIN = 0,
    STK_ITEM_XMAX,
    STK_ITEM_XMID,
    STK_ITEM_YMIN,
    STK_ITEM_YMAX,
    STK_ITEM_YMID,
    STK_ITEM_DZ,
    STK_ITEM_INV_X,
    STK_ITEM_INV_Y,
    STK_ITEM_SWAP,
    STK_ITEM_COUNT,
} stick_item_t;

static const char *s_stk_item_name[STK_ITEM_COUNT] = {
    "记录X最小", "记录X最大", "记录X中位",
    "记录Y最小", "记录Y最大", "记录Y中位",
    "死区", "反向X", "反向Y", "交换XY",
};

static int16_t  s_stk_dot[2] = { -1, -1 };
static uint16_t s_stk_dz_drawn = 0xFFFF;
static uint16_t s_stk_txt_v[2]   = { 0xFFFF, 0xFFFF };
static int      s_stk_txt_raw[2] = { -2, -2 };

/** 十字一端的坐标轴小标注：先铺一块 PANEL 底把线盖掉，再写字 */
static void stick_axis_label(uint16_t x, uint16_t y, const char *s)
{
    uint16_t w  = (uint16_t)(strlen(s) * (UI_F_SM / 2));   /* tft_show_string 字宽 = sizey/2 */
    uint16_t bw = (uint16_t)(w + 4);
    uint16_t bh = (uint16_t)(UI_F_SM + 2);
    uint16_t x1 = (uint16_t)(x - bw / 2);
    uint16_t y1 = (uint16_t)(y - bh / 2);

    tft_fill_rect(x1, y1, (uint16_t)(x1 + bw - 1), (uint16_t)(y1 + bh - 1), UI_COLOR_PANEL);
    tft_show_string((uint16_t)(x1 + 2), y1, s, UI_COLOR_TEXT, UI_COLOR_PANEL, UI_F_SM, 0);
}

/** 方框内：内底 + 十字 + 四端方向标注 + 死区小框 + 圆点，整块重画（和主页摇杆一个套路） */
static void draw_stick_box(uint16_t vx, uint16_t vy)
{
    uint16_t cx = (uint16_t)(STK_BOX_X1 + STK_BOX_SIZE / 2);
    uint16_t cy = (uint16_t)(STK_BOX_Y1 + STK_BOX_SIZE / 2);
    /* 直角坐标系：右 = 大、上 = 大（屏幕纵轴往下增大，所以 Y 取负） */
    int16_t px = (int16_t)((int)cx + ((int)vx - CAL_SCALE_MID) * STK_TRAVEL / CAL_SCALE_MID);
    int16_t py = (int16_t)((int)cy - ((int)vy - CAL_SCALE_MID) * STK_TRAVEL / CAL_SCALE_MID);

    /* 死区大小变了也要重画，不然调整死区时中间那个小方框不动 */
    uint16_t dz_now = calib_axis(s_cal_cur, 0)->dz;

    if (px == s_stk_dot[0] && py == s_stk_dot[1] && dz_now == s_stk_dz_drawn) return;
    s_stk_dot[0] = px;
    s_stk_dot[1] = py;
    s_stk_dz_drawn = dz_now;

    tft_fill_rect((uint16_t)(STK_BOX_X1 + 1), (uint16_t)(STK_BOX_Y1 + 1),
                  (uint16_t)(STK_BOX_X1 + STK_BOX_SIZE - 2),
                  (uint16_t)(STK_BOX_Y1 + STK_BOX_SIZE - 2), UI_COLOR_PANEL);
    tft_draw_line((uint16_t)(STK_BOX_X1 + 6), cy,
                  (uint16_t)(STK_BOX_X1 + STK_BOX_SIZE - 7), cy, UI_COLOR_JOY_CROSS);
    tft_draw_line(cx, (uint16_t)(STK_BOX_Y1 + 6),
                  cx, (uint16_t)(STK_BOX_Y1 + STK_BOX_SIZE - 7), UI_COLOR_JOY_CROSS);

    /* 十字四端的方向标注：右 X+、左 X-、上 Y+、下 Y-（画在圆点之前，
     * 圆点走到最边上会盖住它，这是正常的——看得出来点在哪就行） */
    stick_axis_label((uint16_t)(cx + STK_LBL_OFF), cy, "X+");
    stick_axis_label((uint16_t)(cx - STK_LBL_OFF), cy, "X-");
    stick_axis_label(cx, (uint16_t)(cy - STK_LBL_OFF), "Y+");
    stick_axis_label(cx, (uint16_t)(cy + STK_LBL_OFF), "Y-");

    /* 死区方框：按 dz 占最大死区的比例给个直观的大小（2~20px 半径） */
    uint16_t dh = (uint16_t)(2 + (uint32_t)dz_now * 18 / 300);
    tft_draw_rect((uint16_t)(cx - dh), (uint16_t)(cy - dh),
                  (uint16_t)(cx + dh), (uint16_t)(cy + dh), UI_COLOR_FRAME);

    tft_fill_circle((uint16_t)px, (uint16_t)py, STK_KNOB_R, UI_COLOR_KNOB);
}

/** 方框右边四行：X 值 / X 原始 / Y 值 / Y 原始 */
static void update_stick_text(int axis, uint16_t v, int raw)
{
    char buf[24];
    uint16_t y0 = (uint16_t)(STK_BOX_Y1 + 2 + axis * 40);

    if (v != s_stk_txt_v[axis]) {
        s_stk_txt_v[axis] = v;
        snprintf(buf, sizeof(buf), "%c %u", axis ? 'Y' : 'X', (unsigned)v);
        tft_fill_rect(STK_TXT_X, y0, 168, (uint16_t)(y0 + UI_F_H2 - 1), UI_COLOR_BG);
        font_draw_utf8(STK_TXT_X, y0, buf, UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H2);
    }
    if (raw != s_stk_txt_raw[axis]) {
        s_stk_txt_raw[axis] = raw;
        if (raw >= 0) snprintf(buf, sizeof(buf), "原 %d", raw);
        else          snprintf(buf, sizeof(buf), "原 --");
        tft_fill_rect(STK_TXT_X, (uint16_t)(y0 + 18), 168,
                      (uint16_t)(y0 + 18 + UI_F_H2 - 1), UI_COLOR_BG);
        font_draw_utf8(STK_TXT_X, (uint16_t)(y0 + 18), buf,
                       UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
    }
}

static void draw_stick_row(int idx, uint16_t y1)
{
    uint16_t x1 = SET_ROW_X;
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y2 = (uint16_t)(y1 + STK_ROW_H - 1);
    bool sel = (idx == s_cal_row);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }
    font_draw_utf8((uint16_t)(x1 + 6), (uint16_t)(y1 + 7), s_stk_item_name[idx],
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    const calib_axis_t *ax = calib_axis(s_cal_cur, 0);
    const calib_axis_t *ay = calib_axis(s_cal_cur, 1);
    char vb[20];
    switch ((stick_item_t)idx) {
    case STK_ITEM_XMIN:  snprintf(vb, sizeof(vb), "%u", (unsigned)ax->rmin);   break;
    case STK_ITEM_XMAX:  snprintf(vb, sizeof(vb), "%u", (unsigned)ax->rmax);   break;
    case STK_ITEM_XMID:  snprintf(vb, sizeof(vb), "%u", (unsigned)ax->center); break;
    case STK_ITEM_YMIN:  snprintf(vb, sizeof(vb), "%u", (unsigned)ay->rmin);   break;
    case STK_ITEM_YMAX:  snprintf(vb, sizeof(vb), "%u", (unsigned)ay->rmax);   break;
    case STK_ITEM_YMID:  snprintf(vb, sizeof(vb), "%u", (unsigned)ay->center); break;
    case STK_ITEM_DZ:    snprintf(vb, sizeof(vb), "%u", (unsigned)ax->dz);     break;
    case STK_ITEM_INV_X: snprintf(vb, sizeof(vb), "%s", calib_inv(s_cal_cur, 0) ? "开" : "关"); break;
    case STK_ITEM_INV_Y: snprintf(vb, sizeof(vb), "%s", calib_inv(s_cal_cur, 1) ? "开" : "关"); break;
    case STK_ITEM_SWAP:  snprintf(vb, sizeof(vb), "%s", calib_swap(s_cal_cur) ? "开" : "关");    break;
    default:             vb[0] = '\0';
    }

    uint16_t vw = font_text_width(vb, UI_F_H2);
    font_draw_utf8((uint16_t)(x2 - 6 - vw), (uint16_t)(y1 + 7), vb,
                   sel ? UI_COLOR_PRESS : UI_COLOR_VALUE, bg, UI_F_H2);
}

static void draw_stick_rows(void)
{
    for (int slot = 0; slot < STK_VIS; slot++) {
        int idx = s_cal_top + slot;
        if (idx >= STK_ITEM_COUNT) break;
        draw_stick_row(idx, (uint16_t)(STK_ROW_Y0 + slot * STK_ROW_H));
    }
}

/** 光标滚到能看见（和 mu_scroll_to 一个套路） */
static void stick_scroll_to(int i)
{
    if (i < s_cal_top) s_cal_top = i;
    if (i >= s_cal_top + STK_VIS) s_cal_top = i - STK_VIS + 1;
    if (s_cal_top > STK_ITEM_COUNT - STK_VIS) s_cal_top = STK_ITEM_COUNT - STK_VIS;
    if (s_cal_top < 0) s_cal_top = 0;
}

static void draw_cal_stick(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_cal_header();

    tft_fill_rect(STK_BOX_X1, STK_BOX_Y1,
                  (uint16_t)(STK_BOX_X1 + STK_BOX_SIZE - 1),
                  (uint16_t)(STK_BOX_Y1 + STK_BOX_SIZE - 1), UI_COLOR_FRAME);
    s_stk_dot[0] = -1;
    s_stk_dot[1] = -1;
    s_stk_dz_drawn = 0xFFFF;
    s_stk_txt_v[0] = s_stk_txt_v[1] = 0xFFFF;
    s_stk_txt_raw[0] = s_stk_txt_raw[1] = -2;

    draw_stick_rows();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void enter_calib_stick(calib_item_t it)
{
    s_cal_cur = it;
    s_cal_row = 0;
    s_cal_top = 0;
    s_state = UI_STATE_CALIB_STICK;
    clear_key_state();
    draw_cal_stick();
    beep_request(2);
    ESP_LOGI(TAG, "进入 校准 %s", cal_item_title(it));
}

static void leave_calib_stick(void)
{
    calib_flush();
    s_state = UI_STATE_CALIB;
    clear_key_state();
    draw_cal_list();
    beep_request(2);
}

/**
 * 采一次 X/Y。
 * 交换 XY 之后，屏幕上 X 方向动的其实是另一路物理通道——校准页必须和
 * 遥控页读同一路，否则记完回遥控页方向是反的。
 */
static void stick_sample(int raw[2], uint16_t v[2])
{
    for (int axis = 0; axis < 2; axis++) {
        int phy = calib_phy_axis(s_cal_cur, axis);
        raw[axis] = adc_avg(s_joy_ch[(int)s_cal_cur - CAL_STICK_L][phy]);
        v[axis]   = calib_value(s_cal_cur, axis, raw[axis]);
    }
}

static void calib_stick_step(uint32_t now_ms)
{
    int raw[2];
    uint16_t v[2];
    stick_sample(raw, v);

    draw_stick_box(v[0], v[1]);
    update_stick_text(0, v[0], raw[0]);
    update_stick_text(1, v[1], raw[1]);

    /* ---- 上下：换行 ---- */
    if (key_nav_up()) {
        s_cal_row = (s_cal_row - 1 + STK_ITEM_COUNT) % STK_ITEM_COUNT;
        stick_scroll_to(s_cal_row);
        beep_request(1);
        draw_stick_rows();
    }
    if (key_nav_down()) {
        s_cal_row = (s_cal_row + 1) % STK_ITEM_COUNT;
        stick_scroll_to(s_cal_row);
        beep_request(1);
        draw_stick_rows();
    }

    /* ---- 左右：死区连发微调；三个开关短按切换 ---- */
    if (s_cal_row == STK_ITEM_DZ) {
        int dir = cal_rep_horiz(now_ms);
        if (dir != 0) {
            calib_set_dz(s_cal_cur, dir * 10);
            draw_stick_rows();
            beep_request(1);
        }
    } else if (s_cal_row == STK_ITEM_INV_X || s_cal_row == STK_ITEM_INV_Y ||
               s_cal_row == STK_ITEM_SWAP) {
        if (key_any_adjust()) {
            if (s_cal_row == STK_ITEM_SWAP)          calib_toggle_swap(s_cal_cur);
            else if (s_cal_row == STK_ITEM_INV_X)    calib_toggle_inv(s_cal_cur, 0);
            else                                     calib_toggle_inv(s_cal_cur, 1);
            s_cal_rep_dir = 0;
            draw_stick_rows();
            /* 反向/交换当场改的是映射，重新采一次，圆点要落到新位置 */
            stick_sample(raw, v);
            draw_stick_box(v[0], v[1]);
            update_stick_text(0, v[0], raw[0]);
            update_stick_text(1, v[1], raw[1]);
            beep_request(1);
        }
    } else {
        (void)key_dec();
        (void)key_inc();
        s_cal_rep_dir = 0;
    }
    key_flush_unused();

    /* ---- R上：记录 ---- */
    if (key_ok()) {
        bool done = false;
        switch ((stick_item_t)s_cal_row) {
        case STK_ITEM_XMIN: if (raw[0] >= 0) { calib_record_min(s_cal_cur, 0, raw[0]); done = true; } break;
        case STK_ITEM_XMAX: if (raw[0] >= 0) { calib_record_max(s_cal_cur, 0, raw[0]); done = true; } break;
        case STK_ITEM_XMID: if (raw[0] >= 0) { calib_record_center(s_cal_cur, 0, raw[0]); done = true; } break;
        case STK_ITEM_YMIN: if (raw[1] >= 0) { calib_record_min(s_cal_cur, 1, raw[1]); done = true; } break;
        case STK_ITEM_YMAX: if (raw[1] >= 0) { calib_record_max(s_cal_cur, 1, raw[1]); done = true; } break;
        case STK_ITEM_YMID: if (raw[1] >= 0) { calib_record_center(s_cal_cur, 1, raw[1]); done = true; } break;
        case STK_ITEM_INV_X: calib_toggle_inv(s_cal_cur, 0); done = true; break;
        case STK_ITEM_INV_Y: calib_toggle_inv(s_cal_cur, 1); done = true; break;
        case STK_ITEM_SWAP:  calib_toggle_swap(s_cal_cur);    done = true; break;
        default: break;              /* 死区只能用左右键调 */
        }
        if (done) {
            calib_save();            /* 记录完立刻落盘，免得中途断电白记 */
            draw_stick_rows();
            s_stk_dot[0] = -1;       /* 量程/中位变了，方框整块重画 */
            s_stk_dot[1] = -1;
            beep_request(2);
        } else {
            beep_request(1);
        }
    }
    if (key_back()) {
        leave_calib_stick();
        return;
    }

    update_bar(0);
}

/* ================================================================
 *  固件升级页（开机时 /sdcard/firmware 里有 .bin 才进得来）
 *
 *    ┌──────────────────────────┐
 *    │ 固件升级                 │  32px 页头（16 号字，见下）
 *    ├──────────────────────────┤
 *      发现新固件
 *      ESP_yaokongqi.bin
 *      版本 1
 *      编译 Nov  1 2026
 *      时间 20:31:05
 *      大小 1740 KB
 *
 *      L上 升级   L下 跳过
 *      升级时不要断电
 *    └─ 底部进度条 ─────────────┘
 *
 *  这一页所有文字都用 16 号（cjk16 是 GB2312 全字集）。页头也不用 24 号，
 *  免得卡上的 cjk24.fnt 没更新时标题显示成「??」。
 * ================================================================ */

typedef enum {
    FW_STAGE_PROMPT = 0,        /* 提示：L上 升级 / L下 跳过 */
    FW_STAGE_RUN,               /* 正在写（同步卡在这一帧里） */
    FW_STAGE_FAIL,              /* 失败：L下 回主页 */
} fw_stage_t;

static fwupdate_info_t s_fw_info;
static fw_stage_t      s_fw_stage = FW_STAGE_PROMPT;
static int             s_fw_pct   = -1;

static void draw_fw_header(void)
{
    uint16_t w = tft_width();
    tft_fill_rect(0, 0, (uint16_t)(w - 1), (uint16_t)(SET_HEADER_H - 1), UI_COLOR_PANEL);
    tft_draw_line(0, SET_HEADER_H, (uint16_t)(w - 1), SET_HEADER_H, UI_COLOR_FRAME);
    font_draw_utf8(8, (uint16_t)((SET_HEADER_H - UI_F_H2) / 2 + 1), "固件升级",
                   UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H2);
    s_wb_show = false;
    s_wb_st = -1;
}

/** 16 号一行，超宽就截断（文件名是用户自己起的，长度不可控） */
static void fw_text(uint16_t y, const char *s, uint16_t fg)
{
    char buf[64];
    size_t n = strlen(s);
    if (n >= sizeof(buf)) n = sizeof(buf) - 1;
    memcpy(buf, s, n);
    buf[n] = '\0';
    while (n > 0 && font_text_width(buf, UI_F_H2) > 154) {
        buf[--n] = '\0';        /* 从尾部一个字节一个字节砍，UTF-8 被砍半也不要紧 */
    }
    font_draw_utf8(8, y, buf, fg, UI_COLOR_BG, UI_F_H2);
}

/** 底部那条进度条：几何照抄 BAR_*，颜色用滑块那套青绿→红 */
static void fw_progress_draw(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    uint16_t x1 = (uint16_t)(BAR_X1 + 2);
    uint16_t x2 = (uint16_t)(BAR_X1 + BAR_W - 3);
    uint16_t y1 = (uint16_t)(BAR_Y1 + 2);
    uint16_t y2 = (uint16_t)(BAR_Y1 + BAR_H - 3);

    tft_fill_rect(x1, y1, x2, y2, UI_COLOR_PANEL);
    uint16_t filled = (uint16_t)((uint32_t)(x2 - x1 + 1) * (uint16_t)pct / 100);
    if (filled > 0) {
        tft_fill_rect(x1, y1, (uint16_t)(x1 + filled - 1), y2,
                      level_color((uint16_t)pct));
    }

    char buf[8];
    snprintf(buf, sizeof(buf), "%d%%", pct);
    uint16_t w = font_text_width(buf, UI_F_H1);
    tft_fill_rect(8, 116, 168, (uint16_t)(116 + UI_F_H1 - 1), UI_COLOR_BG);
    font_draw_utf8((uint16_t)((tft_width() - w) / 2), 116, buf,
                   UI_COLOR_VALUE, UI_COLOR_BG, UI_F_H1);
}

static void draw_fw_prompt(void)
{
    char buf[64];

    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_fw_header();

    fw_text(44, "发现新固件", UI_COLOR_PRESS);
    fw_text(72, s_fw_info.name, UI_COLOR_VALUE);
    snprintf(buf, sizeof(buf), "版本 %s", s_fw_info.version);
    fw_text(100, buf, UI_COLOR_TEXT);
    snprintf(buf, sizeof(buf), "编译 %s", s_fw_info.date);
    fw_text(124, buf, UI_COLOR_TEXT);
    snprintf(buf, sizeof(buf), "时间 %s", s_fw_info.time);
    fw_text(148, buf, UI_COLOR_TEXT);
    snprintf(buf, sizeof(buf), "大小 %u KB", (unsigned)(s_fw_info.size / 1024));
    fw_text(172, buf, UI_COLOR_TEXT);

    
    fw_text(244, "升级时不要断电", UI_COLOR_TEXT);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

static void draw_fw_running(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_fw_header();

    fw_text(44, "正在写入固件", UI_COLOR_VALUE);
    fw_text(72, s_fw_info.name, UI_COLOR_TEXT);
    fw_text(210, "升级过程中不要断电", UI_COLOR_TEXT);

    draw_bar_frame();
    s_bar_pct = 0xFF;
    fw_progress_draw(0);
    update_dbg_line(0);
    tft_fb_flush();
}

static void draw_fw_result(bool ok, esp_err_t err)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_fw_header();

    if (ok) {
        fw_text(70, "升级完成", UI_COLOR_PRESS);
        fw_text(104, "正在重启", UI_COLOR_VALUE);
        fw_text(200, "新固件已生效", UI_COLOR_TEXT);
    } else {
        char buf[48];
        fw_text(70, "升级失败", UI_COLOR_BAR_100);
        snprintf(buf, sizeof(buf), "错误 0x%x", (unsigned)err);
        fw_text(104, buf, UI_COLOR_TEXT);
        fw_text(134, "文件没动，可以重试", UI_COLOR_TEXT);
        
    }

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(ok ? BAR_HOLD_MS : 0);
    update_dbg_line(0);
}

/** ui_task 卡在升级循环里出不来，每写一块自己推一帧 */
static void fw_progress_cb(int pct, void *arg)
{
    (void)arg;
    if (pct == s_fw_pct) return;
    s_fw_pct = pct;
    fw_progress_draw(pct);
    tft_fb_flush();
}

static void fw_leave_to_home(void)
{
    s_state = UI_STATE_HOME;
    clear_key_state();
    draw_home();
    beep_request(2);
}

static void fwupdate_step(uint32_t now_ms)
{
    (void)now_ms;

    /* 本页只用 R上（开始）/ R下（取消），其余统一吃掉 */
    (void)key_nav_up();
    (void)key_nav_down();
    (void)key_dec();
    (void)key_inc();
    key_flush_unused();

    if (s_fw_stage == FW_STAGE_PROMPT) {
        if (key_back()) {
            ESP_LOGI(TAG, "固件升级：这次不升，回主页");
            fw_leave_to_home();
            return;
        }
        if (key_ok()) {
            ESP_LOGI(TAG, "固件升级：开始写 %s", s_fw_info.name);
            s_fw_stage = FW_STAGE_RUN;
            s_fw_pct   = -1;
            beep_request(1);
            draw_fw_running();

            esp_err_t err = fwupdate_apply(&s_fw_info, fw_progress_cb, NULL);
            if (err == ESP_OK) {
                fwupdate_mark_done(&s_fw_info);
                draw_fw_result(true, ESP_OK);
                tft_fb_flush();
                vTaskDelay(pdMS_TO_TICKS(900));
                esp_restart();
            }

            ESP_LOGE(TAG, "固件升级失败：%s", esp_err_to_name(err));
            s_fw_stage = FW_STAGE_FAIL;
            draw_fw_result(false, err);
            tft_fb_flush();
            beep_request(2);
            return;
        }
        update_bar(0);
        return;
    }

    if (s_fw_stage == FW_STAGE_FAIL) {
        (void)key_nav_up();
        (void)key_nav_down();
        (void)key_dec();
        (void)key_inc();
        key_flush_unused();
        if (key_back()) {
            fw_leave_to_home();
            return;
        }
        update_bar(0);
        return;
    }

    /* FW_STAGE_RUN：同步跑在 L上 那一帧里，正常情况下到不了这里 */
}

/* ================================================================
 *  2.4G 设置子页：通道/PA/重传次数/重传间隔/Pipe 掩码
 *  底部小字列不可修改参考项（地址宽度/数据速率/自动ACK�? *  参数变更实时应用到硬件，退出时�?EEPROM 持久�? * ================================================================ */

#define RF24_CFG_MAGIC          0x4E32u       /* "N2"�? 字节 */
/* AT24C02 的一页是 8 字节，写操作**不会跨页**：地址计数器到页尾会自动绕回页首�? * 所以�? 字节 magic + 6 字节配置」必须整块落在同一页里，且用一次写下发�? * 0x18 是页首，0x18..0x1F 正好 8 字节。BOOT_COUNT �?0x00..0x07，不冲突�?*/
#define RF24_EEPROM_ADDR        0x0018

/* ---- 页面布局 ----
 * 5 �?× 40px = 200，从 y=40 排到 239；下�?244 一条分隔线 + 两行锁定参数
 * �?49..264 / 269..284），底部进度条从 290 开始，中间不挤�?*/
#define RF_ROW_Y0               40
#define RF_ROW_H                40

typedef struct __attribute__((packed)) {
    uint8_t  channel;
    uint8_t  pa_level;
    uint8_t  retry_count;
    uint16_t retry_delay_us;
    uint8_t  rx_pipe_mask;
} rf24_persist_t;

static const rf24_persist_t RF24_CFG_DEFAULT = {
    .channel       = 76,
    .pa_level      = NRF24_PA_0,
    .retry_count   = 10,
    .retry_delay_us= 1000,
    .rx_pipe_mask  = 0x01,
};

static rf24_persist_t s_rf24_cfg;

typedef enum {
    RF24_CFG_CH = 0,
    RF24_CFG_PA,
    RF24_CFG_RETRY_CNT,
    RF24_CFG_RETRY_DELAY,
    RF24_CFG_PIPE,
    RF24_CFG_COUNT,
} rf24_cfg_item_t;

/* ---- 页内列表�? 个参�?+ 「一键重置�? 「锁定参数」信息行，共 7 �?----
 * 视口 = y 40..279�? �?× 40），�?7 项在视口外�? * 不做逐像素动画：这块屏刷新率撑不住每帧重�?90KB（一�?40~50ms），
 * 选中项越出视口时直接�?s_rf24_top 挪一格、整页列表重画一次，
 * 也就是「按一下下翻一屏」�?*/
#define RF_VIEW_ROWS      6
#define RF_VIEW_Y0        RF_ROW_Y0                                  /* 40 */
#define RF_ITEM_RESET     RF24_CFG_COUNT                             /* 5：一键重�?*/
#define RF_ITEM_INFO      (RF24_CFG_COUNT + 1)                       /* 6：锁定参�?*/
#define RF_ITEM_COUNT     (RF24_CFG_COUNT + 2)

static int  s_rf24_sel = 0;           /* 0..RF_ITEM_COUNT-1 */
static int  s_rf24_top = 0;           /* 视口第一行对应的列表下标 */
static bool s_rf24_confirm = false;   /* 「一键重置」确认框是否打开 */
static int  s_rf24_confirm_sel = 1;   /* 0=确认 1=取消；默认停在「取消」防误触 */

static const char *s_rf24_cfg_name[RF24_CFG_COUNT] = {
    "射频通道",
    "发射功率",
    "重传次数",
    "重传间隔",
    "接收管道",
};

static const char *s_pa_name[] = {
    "-18dBm", "-12dBm", "-6dBm", "0dBm",
};

static const uint16_t s_retry_delay_steps[] = {
    250, 500, 750, 1000, 1500, 2000, 3000, 4000,
};
#define RETRY_DELAY_STEP_CNT  (sizeof(s_retry_delay_steps)/sizeof(s_retry_delay_steps[0]))

/* EEPROM 里的配置可能来自旧固件、写一半断电、或者别处留下的脏数据�? * 只要有一个字段越界，后面就会被拿去当数组下标（s_pa_name[pa_level]�? * 或者直接写寄存器，所以读出来必须先过一遍范围检查，宁可回退默认值�?*/
static bool rf24_cfg_valid(const rf24_persist_t *c)
{
    if (c->channel > NRF24_CH_MAX) return false;
    if (c->pa_level > 3) return false;                    /* s_pa_name[] 只有 4 �?*/
    if (c->retry_count > 15) return false;                /* SETUP_RETR 只有 4 bit */
    if (c->retry_delay_us < 250 || c->retry_delay_us > 5000) return false;
    if (c->rx_pipe_mask == 0 || c->rx_pipe_mask > NRF24_PIPE_ALL) return false;
    return true;
}

/* 读出 8 字节整块：magic(2) + 配置(6)，一�?I2C 读，不存在跨页问�?*/
static esp_err_t rf24_cfg_load(void)
{
    uint8_t buf[8] = {0};
    uint16_t magic = 0;
    esp_err_t r = at24c02_read(RF24_EEPROM_ADDR, buf, sizeof(buf));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "nRF24 配置：I2C 读失败=0x%x", (unsigned)r);
        s_rf24_cfg = RF24_CFG_DEFAULT;
        return r;
    }
    memcpy(&magic, buf, 2);
    if (magic != RF24_CFG_MAGIC) {
        ESP_LOGW(TAG, "nRF24 配置：没有有效的魔数(0x%04X)，用默认值", (unsigned)magic);
        s_rf24_cfg = RF24_CFG_DEFAULT;
        return ESP_ERR_NOT_FOUND;
    }
    rf24_persist_t tmp;
    memcpy(&tmp, buf + 2, sizeof(tmp));
    if (!rf24_cfg_valid(&tmp)) {
        ESP_LOGW(TAG, "nRF24 配置：数据损坏，用默认值");
        s_rf24_cfg = RF24_CFG_DEFAULT;
        return ESP_ERR_INVALID_STATE;
    }
    s_rf24_cfg = tmp;
    return ESP_OK;
}

/* 写一个完整的 8 字节页：magic(2) + 配置(6) */
static esp_err_t rf24_cfg_save(void)
{
    uint8_t buf[8];
    uint16_t magic = RF24_CFG_MAGIC;
    memcpy(buf, &magic, 2);
    memcpy(buf + 2, &s_rf24_cfg, sizeof(s_rf24_cfg));
    return at24c02_write(RF24_EEPROM_ADDR, buf, sizeof(buf));
}

static void rf24_cfg_apply(void)
{
    uint8_t pa = (s_rf24_cfg.pa_level <= 3) ? s_rf24_cfg.pa_level : 0;
    ESP_LOGI(TAG, "nRF24 配置：开始写入");
    nrf24_set_channel(s_rf24_cfg.channel);
    ESP_LOGI(TAG, "nRF24 配置：通道已写");
    nrf24_set_pa_level((nrf24_pa_t)pa);
    ESP_LOGI(TAG, "nRF24 配置：功率已写");
    nrf24_set_retries(s_rf24_cfg.retry_delay_us, s_rf24_cfg.retry_count);
    ESP_LOGI(TAG, "nRF24 配置：重发已写");
    nrf24_enable_rx_pipe(s_rf24_cfg.rx_pipe_mask);
    ESP_LOGI(TAG, "nRF24 已生效：通道=%d 功率=%s 重发=%d*%uus 地址=0x%02X",
             s_rf24_cfg.channel,
             s_pa_name[pa],
             s_rf24_cfg.retry_count, s_rf24_cfg.retry_delay_us,
             s_rf24_cfg.rx_pipe_mask);

    /* 协议层跟着通道走：地址里的第 4 字节就是通道号，pipe0 的 ACK 回包宽度
     * 也在这里定下来（详见 hardware/nrf_rc/协议说明.md） */
    nrf_rc_begin(s_rf24_cfg.channel, s_rf24_cfg.rx_pipe_mask);
}

/* FW32�?.4G 没有常驻开关了。进遥控�?/ 2.4G 设置页时拉起来，
 * 离开时打�?POWERDOWN（比 STANDBY 更省电，也避免离开后还占着射频）�?*/
static void rf24_power_enter(void)
{
    rf24_cfg_apply();
    nrf24_set_mode(NRF24_MODE_STANDBY);
    ESP_LOGI(TAG, "nRF24 -> 待机（进入页面）");
}

static void rf24_power_leave(void)
{
    s_nrf_show = false;
    nrf_rc_end();                   /* 断电 + 清链路统计 */
    ESP_LOGI(TAG, "nRF24 -> 断电（离开页面）");
}

static void rf24_get_value_str(char *buf, size_t bufsz, int idx)
{
    switch ((rf24_cfg_item_t)idx) {
    case RF24_CFG_CH:
        snprintf(buf, bufsz, "%d", s_rf24_cfg.channel);
        break;
    case RF24_CFG_PA:
        snprintf(buf, bufsz, "%s", s_pa_name[s_rf24_cfg.pa_level]);
        break;
    case RF24_CFG_RETRY_CNT:
        snprintf(buf, bufsz, "%d", s_rf24_cfg.retry_count);
        break;
    case RF24_CFG_RETRY_DELAY:
        /* �?"us" 不用 "微秒"�?4 号下一个汉�?24px�?4000微秒" �?96px�?         * 右边只剩 70 多像素，必然压到左边的名称上�?*/
        snprintf(buf, bufsz, "%uus", s_rf24_cfg.retry_delay_us);
        break;
    case RF24_CFG_PIPE:
        snprintf(buf, bufsz, "0x%02X", s_rf24_cfg.rx_pipe_mask);
        break;
    default:
        buf[0] = '\0';
    }
}

static void rf24_change_value(int idx, int delta)
{
    switch ((rf24_cfg_item_t)idx) {
    case RF24_CFG_CH: {
        int v = s_rf24_cfg.channel + delta;
        if (v < 0) v = NRF24_CH_MAX;
        if (v > NRF24_CH_MAX) v = 0;
        s_rf24_cfg.channel = (uint8_t)v;
        nrf24_set_channel((uint8_t)v);
        break;
    }
    case RF24_CFG_PA: {
        int v = s_rf24_cfg.pa_level + delta;
        if (v < 0) v = 3;
        if (v > 3) v = 0;
        s_rf24_cfg.pa_level = (uint8_t)v;
        nrf24_set_pa_level((nrf24_pa_t)v);
        break;
    }
    case RF24_CFG_RETRY_CNT: {
        int v = s_rf24_cfg.retry_count + delta;
        if (v < 0) v = 15;
        if (v > 15) v = 0;
        s_rf24_cfg.retry_count = (uint8_t)v;
        nrf24_set_retries(s_rf24_cfg.retry_delay_us, (uint8_t)v);
        break;
    }
    case RF24_CFG_RETRY_DELAY: {
        int step = -1;
        for (int i = 0; i < RETRY_DELAY_STEP_CNT; i++) {
            if (s_rf24_cfg.retry_delay_us == s_retry_delay_steps[i]) {
                step = i; break;
            }
        }
        if (step < 0) {
            step = delta > 0 ? 0 : (int)RETRY_DELAY_STEP_CNT - 1;
        } else {
            step += delta;
            if (step < 0) step = (int)RETRY_DELAY_STEP_CNT - 1;
            if (step >= (int)RETRY_DELAY_STEP_CNT) step = 0;
        }
        s_rf24_cfg.retry_delay_us = s_retry_delay_steps[step];
        nrf24_set_retries(s_retry_delay_steps[step], s_rf24_cfg.retry_count);
        break;
    }
    case RF24_CFG_PIPE: {
        int v = (int)s_rf24_cfg.rx_pipe_mask;
        v += delta;
        if (v < 1) v = NRF24_PIPE_ALL;
        if (v > NRF24_PIPE_ALL) v = 1;
        s_rf24_cfg.rx_pipe_mask = (uint8_t)v;
        nrf24_enable_rx_pipe((uint8_t)v);
        break;
    }
    default:
        break;
    }
}

/* 画一行。y1 由调用方算好，永远落在视口内�?6 个行位上�? * 所以这里不用管裁剪�? * 名称 16 号、数�?24 号——两者都�?24 号会直接撞车�? * "发射功率" 96px �?x=14 画到 110�?-18dBm" �?72px 只能�?83 起画�?*/
static void draw_rf24_row_at(int idx, uint16_t y1)
{
    uint16_t x1 = SET_ROW_X;
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y2 = (uint16_t)(y1 + RF_ROW_H - 1);
    bool sel = (idx == s_rf24_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }

    if (idx == RF_ITEM_INFO) {
        /* 锁定参数行：不可修改，只在一个框里显示两项链路基础参数�?         * 16 号两行落�?40px 行高里：y1+2..y1+17 �?y1+22..y1+37�?*/
        uint16_t fg = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
        font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 2), "地址5B  速率2M",
                       fg, bg, UI_F_H2);
        font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 22), "自动应答:开", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        return;
    }

    if (idx == RF_ITEM_RESET) {
        /* 动作行：没有数值，右边放个 ">" 表示「按下去会有事发生�?*/
        font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), "一键重置", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);
        return;
    }

    /* 名称 16 号：y1+12..y1+27，数�?24 号：y1+8..y1+31，两者中心都�?y1+20�?     * 名称左边�?x1+4、数值右边界 x2-4�? 个汉字占 64px（到 76），
     * 最宽的数�?"1000us" 72px �?85 起，中间还剩 9px 空隙�?*/
    font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), s_rf24_cfg_name[idx],
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    char vbuf[16];
    rf24_get_value_str(vbuf, sizeof(vbuf), idx);
    uint16_t vw = font_text_width(vbuf, UI_F_H1);
    uint16_t vcolor = sel ? UI_COLOR_PRESS : UI_COLOR_VALUE;
    font_draw_utf8((uint16_t)(x2 - 4 - vw), (uint16_t)(y1 + 8), vbuf,
                   vcolor, bg, UI_F_H1);
}

/* 重画视口里的 6 行�? 个行位是固定的、每次全部重画，
 * 所以换页时不会有残影�?*/
static void draw_rf24_list(void)
{
    for (int r = 0; r < RF_VIEW_ROWS; r++) {
        int idx = s_rf24_top + r;
        if (idx >= RF_ITEM_COUNT) break;
        draw_rf24_row_at(idx, (uint16_t)(RF_VIEW_Y0 + r * RF_ROW_H));
    }
    draw_list_scrollbar(RF_ITEM_COUNT, s_rf24_top, RF_VIEW_ROWS,
                        RF_VIEW_Y0, (uint16_t)(RF_VIEW_Y0 + RF_VIEW_ROWS * RF_ROW_H - 1));
}

static void draw_rf24_cfg_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("2.4G设置");
    draw_rf24_list();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/* ================================================================
 *  「一键重置」确认框
 *
 *  重置会一次改掉全�?5 个参数并立刻�?EEPROM，必须挡住误触：
 *  L-UP 打开确认框，默认停在「取消」；R 键左右切，L-UP 执行，L-DOWN 关掉�? * ================================================================ */
#define RF_DLG_X1        14
#define RF_DLG_Y1        112
#define RF_DLG_X2        155
#define RF_DLG_Y2        206
#define RF_DLG_BTN_W     56
#define RF_DLG_BTN_H     26
#define RF_DLG_BTN_Y     (RF_DLG_Y1 + 56)      /* 168..193 */

/** 确认框本体�?.4G 的「一键重置」和蓝牙的「清除配对」共用，只是标题不同 */
static void draw_confirm_dlg(const char *title, int sel_idx)
{
    /* 2px 外边 + PANEL 内底：盖在列表上才看得出来是「浮层�?*/
    tft_fill_rect(RF_DLG_X1, RF_DLG_Y1, RF_DLG_X2, RF_DLG_Y2, UI_COLOR_FRAME);
    tft_fill_rect((uint16_t)(RF_DLG_X1 + 2), (uint16_t)(RF_DLG_Y1 + 2),
                  (uint16_t)(RF_DLG_X2 - 2), (uint16_t)(RF_DLG_Y2 - 2), UI_COLOR_PANEL);

    /* 标题�?16 号：24 号下 "重置所有参数" �?156px，框内只�?138px */
    char line[48];
    const char *p = title;
    int line_no = 0;
    while (p != NULL && *p != '\0' && line_no < 2) {
        const char *nl = strchr(p, '\n');
        size_t n = (nl != NULL) ? (size_t)(nl - p) : strlen(p);
        if (n >= sizeof(line)) n = sizeof(line) - 1;
        memcpy(line, p, n);
        line[n] = '\0';
        uint16_t lw = font_text_width(line, UI_F_H2);
        font_draw_utf8((uint16_t)((tft_width() - lw) / 2),
                       (uint16_t)(RF_DLG_Y1 + 16 + line_no * 20),
                       line, UI_COLOR_VALUE, UI_COLOR_PANEL, UI_F_H2);
        line_no++;
        p = (nl != NULL) ? (nl + 1) : NULL;
    }

    /* 顺序必须和所有调用方的判断一致：sel==0 才是「确认」（三个页面都是
     * `sel == 0` 才真正执行），sel==1 是「取消」也是默认高亮位�?     * 这里原来写反了（0=取消 / 1=确认），导致点「确认」反而什么都不做�?*/
    const char *label[2] = { "确认", "取消" };
    uint16_t bx[2] = { 29, 93 };               /* 两个 56px 按钮，中间留 8px */
    for (int i = 0; i < 2; i++) {
        bool on = (i == sel_idx);
        uint16_t x1 = bx[i];
        uint16_t x2 = (uint16_t)(x1 + RF_DLG_BTN_W - 1);
        uint16_t y1 = RF_DLG_BTN_Y;
        uint16_t y2 = (uint16_t)(y1 + RF_DLG_BTN_H - 1);
        uint16_t fg = on ? UI_COLOR_PRESS : UI_COLOR_TEXT;
        uint16_t bg = on ? UI_COLOR_PANEL : UI_COLOR_BG;

        tft_fill_rect(x1, y1, x2, y2, bg);
        tft_draw_rect(x1, y1, x2, y2, on ? UI_COLOR_PRESS : UI_COLOR_FRAME);
        if (on) {
            tft_draw_rect((uint16_t)(x1 + 1), (uint16_t)(y1 + 1),
                          (uint16_t)(x2 - 1), (uint16_t)(y2 - 1), UI_COLOR_PRESS);
        }
        uint16_t lw = font_text_width(label[i], UI_F_H2);
        font_draw_utf8((uint16_t)(x1 + (RF_DLG_BTN_W - lw) / 2), (uint16_t)(y1 + 5),
                       label[i], fg, bg, UI_F_H2);
    }
}

/* 全部恢复出厂值：改完立即 apply 到芯�?+ �?EEPROM，和手动逐项改等�?*/
static void rf24_factory_reset(void)
{
    s_rf24_cfg = RF24_CFG_DEFAULT;
    rf24_cfg_apply();
    rf24_cfg_save();
    s_rf24_sel = 0;
    s_rf24_top = 0;
    ESP_LOGI(TAG, "nRF24 恢复出厂 -> 通道=%d 功率=%d 重发=%d/%d 地址=0x%02X",
             s_rf24_cfg.channel, s_rf24_cfg.pa_level,
             s_rf24_cfg.retry_count, s_rf24_cfg.retry_delay_us,
             s_rf24_cfg.rx_pipe_mask);
}

static void enter_rf24_cfg(void)
{
    ESP_LOGI(TAG, "进入 nRF24 设置：开始");
    s_rf24_sel = 0;
    s_rf24_top = 0;
    s_rf24_confirm = false;
    rf24_cfg_load();
    ESP_LOGI(TAG, "进入 nRF24 设置：配置读取成功");
    rf24_power_enter();              /* 进页自动开：应用参数并�?STANDBY */
    ESP_LOGI(TAG, "进入 nRF24 设置：配置写入成功");
    s_state = UI_STATE_RF24_CFG;
    clear_key_state();
    ESP_LOGI(TAG, "进入 nRF24 设置：开始绘制");
    draw_rf24_cfg_screen();
    ESP_LOGI(TAG, "进入 nRF24 设置：绘制完成");
    beep_request(2);
    ESP_LOGI(TAG, "进入 nRF24 设置，通道=%d 功率=%d 重发=%d/%d 地址=0x%02X",
             s_rf24_cfg.channel, s_rf24_cfg.pa_level,
             s_rf24_cfg.retry_count, s_rf24_cfg.retry_delay_us,
             s_rf24_cfg.rx_pipe_mask);
}

static void leave_rf24_cfg(void)
{
    rf24_cfg_save();
    rf24_power_leave();              /* 离开自动�?*/
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 nRF24 设置 -> 设置");
}

static void rf24_cfg_step(uint32_t now_ms)
{
    /* ---- 1. 确认框打开时，按键只归它用 ---- */
    if (s_rf24_confirm) {
        bool moved = false;
        /* 浮层期间不用左右键；不消费的话按键会一直锁在标志位上，
         * 关掉确认框后下一帧就被当成「改值」，平白改掉一个参数�?*/
        (void)key_dec();
        (void)key_inc();
        key_flush_unused();

        if (key_nav_up()) {
            if (s_rf24_confirm_sel != 0) { s_rf24_confirm_sel = 0; moved = true; }
        }
        if (key_nav_down()) {
            if (s_rf24_confirm_sel != 1) { s_rf24_confirm_sel = 1; moved = true; }
        }
        if (moved) {
            draw_confirm_dlg("重置所有参数", s_rf24_confirm_sel);
            beep_request(1);
        }

        if (key_ok()) {
            bool do_reset = (s_rf24_confirm_sel == 0);
            s_rf24_confirm = false;
            if (do_reset) rf24_factory_reset();
            draw_rf24_list();                 /* 关掉浮层，把底下的列表补回来 */
            beep_request(2);
        } else if (key_back()) {
            s_rf24_confirm = false;
            draw_rf24_list();
            beep_request(1);
            ESP_LOGI(TAG, "nRF24 恢复出厂：已取消");
        }
        update_bar(0);
        return;
    }

    /* ---- 2. 上下移动选中项（R 键）；越出视口时整屏翻一�?---- */
    int old_sel = s_rf24_sel;

    if (key_nav_up()) {
        s_rf24_sel = (s_rf24_sel - 1 + RF_ITEM_COUNT) % RF_ITEM_COUNT;
    }
    if (key_nav_down()) {
        s_rf24_sel = (s_rf24_sel + 1) % RF_ITEM_COUNT;
    }
    key_flush_unused();
    if (s_rf24_sel != old_sel) {
        /* 选中项留在视口内：往下越界就整体上移一格，往上同理�?         * 这块屏刷新率撑不住逐像素动画，直接翻整屏（一�?6 行重画）�?*/
        int new_top = s_rf24_top;
        if (s_rf24_sel < s_rf24_top) new_top = s_rf24_sel;
        if (s_rf24_sel >= s_rf24_top + RF_VIEW_ROWS) new_top = s_rf24_sel - RF_VIEW_ROWS + 1;
        s_rf24_top = new_top;
        draw_rf24_list();
        update_bar(0);
        update_dbg_line(0);
    }

    /* ---- 3. 左右改值；停在「一键重置」行�?L-UP 打开确认�?---- */
    if (s_rf24_sel < RF24_CFG_COUNT) {
        (void)key_ok();   /* 参数行不用确认键，吃掉免得串到重置行 */
        if (key_dec()) {
            rf24_change_value(s_rf24_sel, -1);
            draw_rf24_list();
            beep_request(1);
        }
        if (key_inc()) {
            rf24_change_value(s_rf24_sel, +1);
            draw_rf24_list();
            beep_request(1);
        }
    } else if (s_rf24_sel == RF_ITEM_RESET) {
        (void)key_dec();  /* 重置行没有数值可调 */
        (void)key_inc();
        if (key_ok()) {
            s_rf24_confirm = true;
            s_rf24_confirm_sel = 1;           /* 默认「取消」：多按一下才重置得掉 */
            draw_confirm_dlg("重置所有参数", s_rf24_confirm_sel);
            beep_request(1);
            ESP_LOGI(TAG, "nRF24 恢复出厂：打开确认框");
            update_bar(0);
            return;
        }
    } else {
        /* 锁定参数行：纯显示，三个键都不做事，只吃掉防止串到别的行 */
        (void)key_ok();
        (void)key_dec();
        (void)key_inc();
    }

    if (key_back()) {
        leave_rf24_cfg();
        return;
    }

    update_bar(0);
}

/* ================================================================
 *  蓝牙遥控设置子页
 *
 *  FW32：本机只�?BLE 主机（中心），去连外�?BLE 串口模块
 *  （HM-10/HC-08，服�?FFE0/FFE1；也�?NUS）。所以原来的「蓝牙开关�? *  「模式」两行删掉了，只留对连接有意义的参数�? *
 *    名称       本机蓝牙名称 RC-1 .. RC-9
 *    发射功率   -12 .. +9 dBm�? �? *    连接间隔   7.5 / 15 / 30 / 50 ms
 *    自动连接   进遥控页先直连上次设备（�?= 每次都在扫描列表里选）
 *    清除配对   �?NVS 里的 bond + SD 里的「上次设备」，带确认框
 *
 *  配置全部�?SD �?/sdcard/config/bt_remote.cfg（文本，可手改）�? *  不再�?AT24C02。页面底部两行小字显示上次连接的设备名称 / 地址�? * ================================================================ */

/* BLE 允许的发射功率档位（esp_ble_tx_power_set 也是�?8 档） */
static const int8_t s_bt_tx_dbm[] = { -12, -9, -6, -3, 0, 3, 6, 9 };
#define BT_TX_CNT         (sizeof(s_bt_tx_dbm)/sizeof(s_bt_tx_dbm[0]))

static const char *s_bt_interval_str[] = { "7.5ms", "15ms", "30ms", "50ms" };
#define BT_INTERVAL_CNT   (sizeof(s_bt_interval_str)/sizeof(s_bt_interval_str[0]))

typedef enum {
    BT_ITEM_SWITCH = 0,     /* 蓝牙总开关（存 EEPROM，掉电不丢） */
    BT_ITEM_NAME,           /* 本机名称 */
    BT_ITEM_POWER,          /* 发射功率 */
    BT_ITEM_INTERVAL,       /* 连接间隔 */
    BT_ITEM_AUTOCONN,       /* 自动连接上次设备 */

    BT_ITEM_CLEAR,          /* 清除配对（动作行 + 确认框） */
    BT_ITEM_COUNT,
} bt_item_t;

/* 动作行自己画，名字留 NULL 占位，保持下标对齐 */
static const char *s_bt_row_name[BT_ITEM_COUNT] = {
    "蓝牙开关", "名称", "发射功率", "连接间隔", "自动连接", NULL,
};

#define BT_VIEW_ROWS      5               /* 底部留出「上次设备」两行 */
#define BT_VIEW_Y0        RF_VIEW_Y0        /* 40 */
#define BT_LAST_NAME_Y    249               /* 「上�? 名称」行 */
#define BT_LAST_ADDR_Y    267               /* 地址�?*/

static int  s_bt_sel = 0;
static int  s_bt_top = 0;
static bool s_bt_confirm = false;
static int  s_bt_confirm_sel = 1;       /* 0=确认 1=取消，默认停在取�?*/

/** 当前功率值在 s_bt_tx_dbm[] 里的下标；表外（被手改坏）按 0dBm �?*/
static int bt_power_index(void)
{
    for (int i = 0; i < (int)BT_TX_CNT; i++) {
        if (s_bt_tx_dbm[i] == s_bt_cfg.tx_power) return i;
    }
    return 4;
}

/** 功率只在栈已经初始化后才下发；没进过蓝牙页时改设置也不会 init �?*/
static void bt_apply_power(void)
{
    if (ble_link_ready()) {
        ble_rc_set_tx_power(s_bt_cfg.tx_power);
    }
}

static void bt_apply_name(void)
{
    if (ble_link_ready()) {
        char nm[16];
        bt_remote_cfg_name(&s_bt_cfg, nm, sizeof(nm));
        ble_link_local_name(nm);
    }
}

/** 改一项就落盘：配置很小，不需要「退出时才保存�?*/
static void bt_cfg_commit(void)
{
    bt_remote_cfg_save(&s_bt_cfg);
    bt_apply_power();
    bt_apply_name();
    /* 蓝牙开着就常驻广播：名称/功率改了要重新拉起广播才会生效 */
    if (s_bt_cfg.bt_on && ble_link_ready()) {
        char nm[12];
        bt_remote_cfg_name(&s_bt_cfg, nm, sizeof(nm));
        ble_rc_start(nm);
    }
}

static void bt_get_value_str(char *buf, size_t bufsz, int idx)
{
    switch ((bt_item_t)idx) {
    case BT_ITEM_SWITCH:
        snprintf(buf, bufsz, "%s", s_bt_cfg.bt_on ? "开" : "关");
        break;
    case BT_ITEM_NAME:
        bt_remote_cfg_name(&s_bt_cfg, buf, bufsz);
        break;
    case BT_ITEM_POWER:
        snprintf(buf, bufsz, "%ddBm", (int)s_bt_cfg.tx_power);
        break;
    case BT_ITEM_INTERVAL:
        snprintf(buf, bufsz, "%ums", (unsigned)bt_remote_cfg_interval_ms(&s_bt_cfg));
        break;
    case BT_ITEM_AUTOCONN:
        snprintf(buf, bufsz, "%s", s_bt_cfg.auto_conn ? "开" : "关");
        break;
    default:
        buf[0] = '\0';
    }
}

/** 环形步进：delta=±1，越界就绕到另一端（枚举类参数都这样，一直按能转回来�?*/
static int wrap_step(int v, int delta, int n)
{
    v += delta;
    if (v < 0) v = n - 1;
    if (v >= n) v = 0;
    return v;
}

static void bt_change_value(int idx, int delta)
{
    switch ((bt_item_t)idx) {
    case BT_ITEM_SWITCH: {
        uint8_t was_on = s_bt_cfg.bt_on;
        uint8_t new_on = was_on ? 0 : 1;
        bt_remote_cfg_enable(&s_bt_cfg, new_on);
        ESP_LOGI(TAG, "蓝牙开关 -> %s", new_on ? "开" : "关");
        if (was_on && !new_on) {
            ble_rc_stop();
            ESP_LOGI(TAG, "蓝牙已关闭，停止广播");
        } else if (!was_on && new_on) {
            char bta_name[12];
            bt_remote_cfg_name(&s_bt_cfg, bta_name, sizeof(bta_name));
            ble_link_init();
            ble_rc_set_tx_power(s_bt_cfg.tx_power);
            ble_rc_start(bta_name);
            ESP_LOGI(TAG, "蓝牙已开启，开始广播 %s", bta_name);
        }
        break;
    }
    case BT_ITEM_NAME:
        s_bt_cfg.name_suffix = (uint8_t)wrap_step((int)s_bt_cfg.name_suffix, delta, 256);
        break;
    case BT_ITEM_POWER: {
        int i = wrap_step(bt_power_index(), delta, (int)BT_TX_CNT);
        s_bt_cfg.tx_power = s_bt_tx_dbm[i];
        break;
    }
    case BT_ITEM_INTERVAL:
        s_bt_cfg.interval_idx = (uint8_t)wrap_step(s_bt_cfg.interval_idx, delta, (int)BT_INTERVAL_CNT);
        break;
    case BT_ITEM_AUTOCONN:
        s_bt_cfg.auto_conn = s_bt_cfg.auto_conn ? 0 : 1;
        break;
    default:
        return;
    }
    bt_cfg_commit();
}

static void draw_bt_row_at(int idx, uint16_t y1)
{
    uint16_t x1 = SET_ROW_X;
    uint16_t x2 = (uint16_t)(SET_ROW_X + SET_ROW_W - 1);
    uint16_t y2 = (uint16_t)(y1 + RF_ROW_H - 1);
    bool sel = (idx == s_bt_sel);

    uint16_t bg = sel ? UI_COLOR_PANEL : UI_COLOR_BG;

    tft_fill_rect(x1, y1, x2, y2, bg);
    if (sel) {
        draw_sel_marker(x1, y1, y2);
    }

    if (idx == BT_ITEM_CLEAR) {
        font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), "清除配对",
                       sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);
        return;
    }

    font_draw_utf8((uint16_t)(x1 + 4), (uint16_t)(y1 + 12), s_bt_row_name[idx],
                   sel ? UI_COLOR_VALUE : UI_COLOR_TEXT, bg, UI_F_H2);

    char vbuf[16];
    bt_get_value_str(vbuf, sizeof(vbuf), idx);
    uint16_t vw = font_text_width(vbuf, UI_F_H1);
    uint16_t vcolor = sel ? UI_COLOR_PRESS : UI_COLOR_VALUE;
    if ((idx == BT_ITEM_SWITCH && !s_bt_cfg.bt_on) ||
        (idx == BT_ITEM_AUTOCONN && !s_bt_cfg.auto_conn)) {
        vcolor = sel ? UI_COLOR_VALUE : UI_COLOR_TEXT;
    }
    font_draw_utf8((uint16_t)(x2 - 4 - vw), (uint16_t)(y1 + 8), vbuf,
                   vcolor, bg, UI_F_H1);
}

static void draw_bt_list(void)
{
    for (int r = 0; r < BT_VIEW_ROWS; r++) {
        int idx = s_bt_top + r;
        if (idx >= BT_ITEM_COUNT) break;
        draw_bt_row_at(idx, (uint16_t)(BT_VIEW_Y0 + r * RF_ROW_H));
    }
    draw_list_scrollbar(BT_ITEM_COUNT, s_bt_top, BT_VIEW_ROWS,
                        BT_VIEW_Y0, (uint16_t)(BT_VIEW_Y0 + BT_VIEW_ROWS * RF_ROW_H - 1));
}

/** 底部两行小字：上次连接的设备名称 + 地址（纯 ASCII�?2 号内建点阵） */
static void draw_bt_last_dev(void)
{
    tft_fill_rect(0, (uint16_t)(BT_LAST_NAME_Y - 2),
                  (uint16_t)(tft_width() - 1), (uint16_t)(BT_LAST_ADDR_Y + 14),
                  UI_COLOR_BG);

    /* 「上�?」是中文，只�?16 号字库；名称/地址�?ASCII，用 12 号更省地�?*/
    font_draw_utf8(6, BT_LAST_NAME_Y, "上次:", UI_COLOR_TEXT, UI_COLOR_BG, UI_F_H2);

    if (!s_bt_cfg.last_valid) {
        tft_show_string(44, (uint16_t)(BT_LAST_NAME_Y + 2), "---",
                        UI_COLOR_TEXT, UI_COLOR_BG, UI_F_SM, 0);
        return;
    }

    /* 名称最多显�?10 个字符：12 �?6px/字，44 + 60 = 104，右边还�?60px */
    char nm[12];
    snprintf(nm, sizeof(nm), "%.10s", s_bt_cfg.last_name);
    tft_show_string(44, (uint16_t)(BT_LAST_NAME_Y + 2), nm,
                    UI_COLOR_VALUE, UI_COLOR_BG, UI_F_SM, 0);

    char addr[20];
    snprintf(addr, sizeof(addr), "%02X:%02X:%02X:%02X:%02X:%02X",
             s_bt_cfg.last_addr[0], s_bt_cfg.last_addr[1], s_bt_cfg.last_addr[2],
             s_bt_cfg.last_addr[3], s_bt_cfg.last_addr[4], s_bt_cfg.last_addr[5]);
    tft_show_string(6, BT_LAST_ADDR_Y, addr, UI_COLOR_TEXT, UI_COLOR_BG, UI_F_SM, 0);
}

static void draw_bt_screen(void)
{
    tft_fill_screen(UI_COLOR_BG);
    invalidate_screen_cache();
    draw_header("蓝牙遥控设置");
    draw_bt_list();
    draw_bt_last_dev();

    draw_bar_frame();
    s_bar_pct = 0xFF;
    update_bar(0);
    update_dbg_line(0);
}

/**
 * 清除配对：删 NVS 里的 bond（只删本机的，电�?手机上那条要在那边删），
 * 同时清掉 SD 配置里的「上次设备」，否则下次进遥控页还会去连一�? * 已经不再信任本机的设备�? */
static void bt_clear_bonds(void)
{
    int n = 0;
    esp_err_t r = ble_link_forget_peers(&n);
    bt_remote_cfg_clear_last(&s_bt_cfg);
    draw_bt_last_dev();
    ESP_LOGW(TAG, "清除配对：结果=0x%x 删除=%d（手机/电脑那边也要删一下）",
             (unsigned)r, n);
}

static void enter_bt_cfg(void)
{
    s_bt_sel = 0;
    s_bt_top = 0;
    s_bt_confirm = false;
    bt_remote_cfg_load(&s_bt_cfg);
    /* 清配对要�?bonding 接口，栈必须先起来；�?init，不广播也不扫描 */
    ble_link_init();
    s_state = UI_STATE_BT_CFG;
    clear_key_state();
    draw_bt_screen();
    bt_apply_power();
    beep_request(2);
    ESP_LOGI(TAG, "进入 蓝牙设置 名称=ESP_0X%02X 发射=%ddBm 间隔=%ums 自动连接=%d",
             (unsigned)s_bt_cfg.name_suffix, (int)s_bt_cfg.tx_power,
             (unsigned)bt_remote_cfg_interval_ms(&s_bt_cfg), (int)s_bt_cfg.auto_conn);
}

static void leave_bt_cfg(void)
{
    /* 改一项就已经落盘了，这里不用再写 */
    s_state = UI_STATE_SETTINGS;
    clear_key_state();
    draw_settings();
    beep_request(2);
    ESP_LOGI(TAG, "离开 蓝牙设置 -> 设置");
}

static void bt_cfg_step(uint32_t now_ms)
{
    /* ---- 1. 确认框打开时，按键只归它用 ---- */
    if (s_bt_confirm) {
        bool moved = false;
        (void)key_dec();
        (void)key_inc();
        key_flush_unused();

        if (key_nav_up()) {
            if (s_bt_confirm_sel != 0) { s_bt_confirm_sel = 0; moved = true; }
        }
        if (key_nav_down()) {
            if (s_bt_confirm_sel != 1) { s_bt_confirm_sel = 1; moved = true; }
        }
        if (moved) {
            draw_confirm_dlg("清除配对信息", s_bt_confirm_sel);
            beep_request(1);
        }

        if (key_ok()) {
            bool do_clear = (s_bt_confirm_sel == 0);
            s_bt_confirm = false;
            if (do_clear) bt_clear_bonds();
            draw_bt_list();
            beep_request(2);
        } else if (key_back()) {
            s_bt_confirm = false;
            draw_bt_list();
            beep_request(1);
            ESP_LOGI(TAG, "蓝牙清除配对：已取消");
        }
        update_bar(0);
        return;
    }

    /* ---- 2. 上下移动选中项（R 键）；越出视口时整屏翻一�?---- */
    int old_sel = s_bt_sel;

    if (key_nav_up()) {
        s_bt_sel = (s_bt_sel - 1 + BT_ITEM_COUNT) % BT_ITEM_COUNT;
    }
    if (key_nav_down()) {
        s_bt_sel = (s_bt_sel + 1) % BT_ITEM_COUNT;
    }
    key_flush_unused();
    if (s_bt_sel != old_sel) {
        int new_top = s_bt_top;
        if (s_bt_sel < s_bt_top) new_top = s_bt_sel;
        if (s_bt_sel >= s_bt_top + BT_VIEW_ROWS) new_top = s_bt_sel - BT_VIEW_ROWS + 1;
        s_bt_top = new_top;
        draw_bt_list();
        update_bar(0);
        update_dbg_line(0);
    }

    /* ---- 3. 左右改值；清除配对�?L-UP 打开确认�?---- */
    if (s_bt_sel < BT_ITEM_CLEAR) {
        (void)key_ok();
        if (key_dec()) {
            bt_change_value(s_bt_sel, -1);
            draw_bt_list();
            beep_request(1);
        }
        if (key_inc()) {
            bt_change_value(s_bt_sel, +1);
            draw_bt_list();
            beep_request(1);
        }
    } else if (s_bt_sel == BT_ITEM_CLEAR) {
        (void)key_dec();
        (void)key_inc();
        if (key_ok()) {
            s_bt_confirm = true;
            s_bt_confirm_sel = 1;               /* 默认「取消」，防误�?*/
            draw_confirm_dlg("清除配对信息", s_bt_confirm_sel);
            beep_request(1);
            ESP_LOGI(TAG, "蓝牙清除配对：打开确认框");
            update_bar(0);
            return;
        }
    } else {
        /* 锁定参数行：只显示，三个键吃掉防止串到别的行 */
        (void)key_ok();
        (void)key_dec();
        (void)key_inc();
    }

    if (key_back()) {
        leave_bt_cfg();
        return;
    }

    update_bar(0);
}

/* ================================================================
 *  开关状态的持久化
 *  AT24C02 一页 8 字节，全片地址分配（谁改这里都要对一遍）：
 *    0x00..0x07  开机计数（at24c02 驱动）
 *    0x08..0x0F  WiFi 开关（wifi_link.c，magic "WF"）
 *    0x18..0x1F  2.4G 参数（2B magic + 6B）
 *    0x20..0x27  开关状态（2B magic + 4B + 2B 保留，本文件）
 *    0x28..0x29  蓝牙 name_suffix（magic 'B' at 0x28, value at 0x29, ble_remote）
 *    0x2A..0x2F  保留（原蓝牙参数，FW32 后废弃）
 *    0x30..0x67  摇杆/旋钮校准（calib 组件，56 字节 7 页）
 *    0x68..0x6F  电源管理配置（power_mgmt，magic "PW"）
 *    0x70..0x77  续航校准档案（power_mgmt，magic "BE"）
 *    0x78..0x7F  放电会话档案（power_mgmt，magic "BS"）
 *  每页只能有一个主人：0x20 这一页以前同时被本文件和 wifi_link.c 写，
 *  谁后写谁把对方 magic 冲掉，表现就是「开机音乐关了下次开机又响」。
 *  现在 WiFi 搬到 0x08，本页只放蜂鸣器/音调/开机音乐。
 * ================================================================ */
#define SW_STATE_MAGIC   0x5753u    /* 小端写入 = "SW" */
#define SW_STATE_ADDR    0x0020

/**
 * 8 字节页里 buf[3..7] 的异或校验，放在 buf[2]。
 * 只认魔数不够：写到一半断电时魔数可能是对的、后面几格却是新的，
 * 结果就是蜂鸣器/音调/开机音乐读成乱值。
 */
static uint8_t sw_state_crc(const uint8_t *buf)
{
    uint8_t c = 0xA5;
    for (int i = 3; i < 8; i++) c = (uint8_t)(c ^ buf[i]);
    return c;
}

/* 把 Hz 压成 0..127 的代码放进 1 字节 EEPROM：hz = 100 + code*62 */
static uint8_t buz_freq_code(uint16_t hz)
{
    if (hz < BUZZER_HZ_MIN) hz = BUZZER_HZ_MIN;
    if (hz > BUZZER_HZ_MAX) hz = BUZZER_HZ_MAX;
    int c = ((int)hz - BUZZER_HZ_MIN) / 62;
    if (c > 127) c = 127;
    return (uint8_t)c;
}
static uint16_t buz_freq_from_code(uint8_t c)
{
    int v = BUZZER_HZ_MIN + (int)c * 62;
    if (v > BUZZER_HZ_MAX) v = BUZZER_HZ_MAX;
    return (uint16_t)v;
}

/* 蜂鸣器扩展设置存 EEPROM 0x88 起，拆成两页（AT24C02 一页 8 字节，一次写不能跨页）：
 *   页 0x88: [0..1] 魔数 'BZ'  [2] 版本 1  [3] CRC(4..7 异或)
 *            [4..5] DQ 频率 Hz  [6..7] AQ 频率 Hz
 *   页 0x90: [0..1] 主音调频率 Hz  [2] 音量 0~100  [3] 音调模式 0/1  [4..7] 保留
 *   页 0x90 的 CRC 用同一函数（4..7 异或）总是 0 → 改为 [0..3] 异或后放 [4]? 不需要：
 *   直接让页 0x90 只用 [0..3]，[4..7] 保留 0，不单独校验（页 0x88 的 CRC 通过才读）。
 *   （0x20 开关块 8 字节已满；0x88 之后到 0xFF 是空闲区） */
#define BUZ_EE_ADDR    0x88
#define BUZ_EE_ADDR2   0x90
#define BUZ_EE_MAGIC   0x5A42u        /* 'B''Z' 小端 */
#define BUZ_EE_PAGE    8

static uint8_t buz_ee_crc(const uint8_t *b)
{
    uint8_t c = 0xA5;
    for (int i = 4; i < BUZ_EE_PAGE; i++) c = (uint8_t)(c ^ b[i]);
    return c;
}

static void buz_ee_save(void)
{
    uint8_t p1[BUZ_EE_PAGE] = {0};
    p1[0] = (uint8_t)(BUZ_EE_MAGIC & 0xFF);
    p1[1] = (uint8_t)(BUZ_EE_MAGIC >> 8);
    p1[2] = 1;
    p1[4] = (uint8_t)(s_buzzer_dq_hz & 0xFF);
    p1[5] = (uint8_t)(s_buzzer_dq_hz >> 8);
    p1[6] = (uint8_t)(s_buzzer_aq_hz & 0xFF);
    p1[7] = (uint8_t)(s_buzzer_aq_hz >> 8);
    p1[3] = buz_ee_crc(p1);
    esp_err_t r = at24c02_write(BUZ_EE_ADDR, p1, sizeof(p1));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "蜂鸣器设置写 EEPROM 0x%02X 失败: 0x%x",
                 BUZ_EE_ADDR, (unsigned)r);
        return;
    }

    uint8_t p2[BUZ_EE_PAGE] = {0};
    p2[0] = (uint8_t)(s_buzzer_hz_val & 0xFF);
    p2[1] = (uint8_t)(s_buzzer_hz_val >> 8);
    p2[2] = s_buzzer_vol;
    p2[3] = s_buzzer_tone_mode;
    r = at24c02_write(BUZ_EE_ADDR2, p2, sizeof(p2));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "蜂鸣器设置写 EEPROM 0x%02X 失败: 0x%x",
                 BUZ_EE_ADDR2, (unsigned)r);
    }
}

static void buz_ee_load(void)
{
    uint8_t p1[BUZ_EE_PAGE] = {0};
    if (at24c02_read(BUZ_EE_ADDR, p1, sizeof(p1)) != ESP_OK) return;
    uint16_t magic = (uint16_t)(p1[0] | ((uint16_t)p1[1] << 8));
    if (magic != BUZ_EE_MAGIC || p1[2] != 1 || p1[3] != buz_ee_crc(p1)) {
        ESP_LOGW(TAG, "蜂鸣器设置 EEPROM 魔数/校验不对，用默认值");
        return;
    }
    uint16_t v;
    v = (uint16_t)(p1[4] | ((uint16_t)p1[5] << 8));
    if (v >= BUZZER_HZ_MIN && v <= BUZZER_HZ_MAX) s_buzzer_dq_hz = v;
    v = (uint16_t)(p1[6] | ((uint16_t)p1[7] << 8));
    if (v >= BUZZER_HZ_MIN && v <= BUZZER_HZ_MAX) s_buzzer_aq_hz = v;

    uint8_t p2[BUZ_EE_PAGE] = {0};
    if (at24c02_read(BUZ_EE_ADDR2, p2, sizeof(p2)) == ESP_OK) {
        v = (uint16_t)(p2[0] | ((uint16_t)p2[1] << 8));
        if (v >= BUZZER_HZ_MIN && v <= BUZZER_HZ_MAX) s_buzzer_hz_val = v;
        if (p2[2] <= 100) s_buzzer_vol = p2[2];
        if (p2[3] <= 1) s_buzzer_tone_mode = p2[3];
    }
    buzzer_set_volume(s_buzzer_vol);
    ESP_LOGI(TAG, "EEPROM 蜂鸣器扩展：DQ=%uHz AQ=%uHz 音调=%uHz 音量=%u%% 模式=%s",
             (unsigned)s_buzzer_dq_hz, (unsigned)s_buzzer_aq_hz,
             (unsigned)s_buzzer_hz_val, (unsigned)s_buzzer_vol,
             s_buzzer_tone_mode ? "模拟量" : "数字量");
}
static void prefs_save_switches(void)
{
    uint8_t buf[8] = { 0 };
    uint16_t magic = SW_STATE_MAGIC;
    memcpy(buf, &magic, 2);
    /* 0x23：写「用户亮度」而不是当前亮度——休眠时当前亮度是 10%，
     * 这里若取 backlight_get_percent() 会把 10% 永久存进 EEPROM */
    {
        uint8_t bl = s_user_bl;
        if (bl < 4) bl = 4;
        if (bl > 100) bl = 100;
        buf[3] = bl;
    }
    buf[4] = s_bt_cfg.bt_on ? 1 : 0;   /* 蓝牙总开关（FW68 起占用，不能再清零） */
    buf[5] = s_beep_on ? 1 : 0;
    buf[6] = buz_freq_code(s_buzzer_hz_val);
    buf[7] = (s_boot_mu_on ? (uint8_t)(s_boot_mu_idx + 1) : 0) |
             (s_buzzer_tone_mode ? 0x80u : 0u);   /* bit7 = 音调模式：0 数字量 1 模拟量 */
    buf[2] = sw_state_crc(buf);

    esp_err_t r = at24c02_write(SW_STATE_ADDR, buf, sizeof(buf));
    buz_ee_save();
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "保存开关状态失败：0x%x", (unsigned)r);
    } else {
        ESP_LOGI(TAG, "保存偏好：蜂鸣器=%d 音调=%u 开机音乐=%d(曲目%u) -> EEPROM 0x%02X",
                 (int)s_beep_on, (unsigned)s_buzzer_hz_val,
                 (int)s_boot_mu_on, (unsigned)s_boot_mu_idx, SW_STATE_ADDR);
    }
}

/** 开机读回蜂鸣器/音调/开机音乐；蓝牙配置在进页面时从 SD 卡读 */
static void ui_prefs_load(void)
{
    uint8_t buf[8] = { 0 };
    uint16_t magic = 0;

    ESP_LOGI(TAG, "ui_prefs_load: 开始读 EEPROM 0x%02X...", SW_STATE_ADDR);
    esp_err_t r = at24c02_read(SW_STATE_ADDR, buf, sizeof(buf));
    ESP_LOGI(TAG, "ui_prefs_load: read r=0x%x buf=%02X %02X %02X %02X %02X %02X %02X %02X",
             (unsigned)r, buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);

    if (r == ESP_OK) {
        memcpy(&magic, buf, 2);
        if (magic == SW_STATE_MAGIC && buf[2] == sw_state_crc(buf)) {
            s_beep_on = (buf[5] != 0);
            s_buzzer_hz_val = buz_freq_from_code(buf[6]);
            /* 开机音乐：0 = 关；否则是「曲目序号 + 1」；bit7 是音调模式 */
            s_buzzer_tone_mode = (buf[7] & 0x80u) ? 1 : 0;
            {
                uint8_t mu = (uint8_t)(buf[7] & 0x7Fu);
                s_boot_mu_on  = (mu != 0);
                s_boot_mu_idx = (mu > 0) ? (uint8_t)(mu - 1) : 0;
            }
            /* 开机就把音调写进 LEDC：不然所有按键提示音一直是 init 的 2000Hz，
             * 直到用户进过一次蜂鸣器页才变 */
            buzzer_set_freq(s_buzzer_hz_val);
            /* 0x23 背光：旧固件这里是保留字节 0，忽略，保持默认 80% */
            if (buf[3] >= 4 && buf[3] <= 100) {
                backlight_set_percent(buf[3]);
                s_user_bl = buf[3];
                ESP_LOGI(TAG, "背光从 EEPROM 恢复：%u%%", (unsigned)buf[3]);
            }
        } else {
            /* 第一版固件存的是魔数 + 没有校验，读不出来就当没存过；
             * 默认值里开机音乐是关的，宁可安静也不要每次开机莫名响一声 */
            ESP_LOGW(TAG, "偏好设置：魔数 0x%04X / 校验 %u 不对，用默认值",
                     (unsigned)magic, (unsigned)buf[2]);
        }
    }

    buz_ee_load();
    ESP_LOGI(TAG, "已加载偏好设置：蜂鸣器=%d 音调=%uHz DQ=%uHz AQ=%uHz 模式=%s 开机音乐=%d(曲目%u) 背光=%u%%",
              (int)s_beep_on, (unsigned)s_buzzer_hz_val,
              (unsigned)s_buzzer_dq_hz, (unsigned)s_buzzer_aq_hz,
              s_buzzer_tone_mode ? "模拟量" : "数字量",
              (int)s_boot_mu_on, (unsigned)s_boot_mu_idx,
              (unsigned)backlight_get_percent());
}

/* 开机什么都不用开：外设进页面才上电。2.4G 参数先读进来，
 * 进遥控页时 rf24_power_enter() 直接 apply */
void ui_apply_power_state(void)
{
    rf24_cfg_load();
    nrf24_set_mode(NRF24_MODE_POWERDOWN);
    ESP_LOGI(TAG, "开机：所有外设关闭（nRF24 已断电）");
}

static void webcfg_step(uint32_t now_ms)
{
    uint32_t held = 0;
    if (s_key[KEY_IDX_L_DOWN].state == 2) {
        held = now_ms - s_key[KEY_IDX_L_DOWN].press_ms;
    }
    if (held > MENU_ENTER_MS) held = MENU_ENTER_MS;
    update_bar(held);

    if (!web_cfg_mode_requested()) {
        /* 普通模式下的说明页（和 U 盘页一致）：
         * L 上 → 写标志并重启进入网页配置模式；短按/长按 L 下 → 返回设置 */
        if (key_single(KEY_IDX_L_DOWN) || held >= MENU_ENTER_MS) {
            clear_key_state();
            s_state = UI_STATE_SETTINGS;
            beep_request(2);
            draw_settings();
            ESP_LOGI(TAG, "离开 网页配置页 -> 设置");
            return;
        }
        if (key_single(KEY_IDX_L_UP)) {
            ESP_LOGI(TAG, "网页配置页：L上 -> 进入网页配置模式（写标志并重启）");
            enter_webcfg_mode();
        }
        /* R 上下/左右：在两个选项（热点AP / 同网STA）间切换，写 NVS */
        bool navu = key_nav_up();
        bool navd = key_nav_down();
        if (navu || navd) {
            web_cfg_net_t nm = web_cfg_get_net_mode();
            web_cfg_set_net_mode(nm == WEB_CFG_NET_AP ? WEB_CFG_NET_STA : WEB_CFG_NET_AP);
            draw_webcfg_screen();
            beep_request(1);
            ESP_LOGI(TAG, "网页配置联网方式 -> %s",
                     web_cfg_get_net_mode() == WEB_CFG_NET_STA ? "同网STA" : "热点AP");
        }
        key_flush_unused();
        update_bar(0);
        return;
    }

    /* STA 模式下 IP 是异步拿到的：状态变化时重画一次页面（显示 IP） */
    {
        static bool s_last_conn = false;
        static uint32_t s_last_poll = 0;
        if (now_ms - s_last_poll >= 500) {
            s_last_poll = now_ms;
            bool conn = web_cfg_sta_connected();
            if (conn != s_last_conn) {
                s_last_conn = conn;
                draw_webcfg_screen();
            }
        }
    }

    /* 已进入网页配置模式：只认「长按 L 下 3 秒」退出，短按和其它键忽略 */
    if (s_key[KEY_IDX_L_DOWN].state != 2) {
        (void)key_back();
        return;
    }
    if (held >= MENU_ENTER_MS) {
        static bool exit_armed = false;
        if (!exit_armed) {
            exit_armed = true;
            ESP_LOGI(TAG, "网页配置模式：长按 L 下 3秒退出");
            web_cfg_set_mode(false);
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
        }
    }
}
static void usb_step(uint32_t now_ms)
{
    bool pc_mode = usb_msc_is_usb_visible();

    uint32_t held = 0;
    if (s_key[KEY_IDX_L_DOWN].state == 2) {
        held = now_ms - s_key[KEY_IDX_L_DOWN].press_ms;
    }
    if (held > MENU_ENTER_MS) held = MENU_ENTER_MS;
    update_bar(held);

    if (pc_mode) {
        /* 卡在电脑手里，退出要确保写完：按�?L_DOWN �?3 秒才走�?         * long_flag �?500ms 就置位（早被别的页面消费），等不�?3 秒，
         * 这里自己�?press_ms 计时�?*/
        static bool exit_armed = false;
        if (s_key[KEY_IDX_L_DOWN].state != 2) {
            exit_armed = false;
            return;
        }
        if (held >= MENU_ENTER_MS && !exit_armed) {
            exit_armed = true;
            ESP_LOGI(TAG, "U盘模式：按住 R下 3秒退出");
            leave_usb_screen();          /* 清标�?+ 重启回普通模�?*/
        }
        return;
    }

    /* 普通模式：这一页只是说明和入口�?     * L_DOWN 短按、以�?按住不放�?3 �?都返回设置页——用户常常以为这一�?     * 已经�?U 盘模式、一进来就长�?L_DOWN 想退出，按住什么都不发生会以为死机�?*/
    bool short_ld = key_single(KEY_IDX_L_DOWN);
    if (short_ld || held >= MENU_ENTER_MS) {
        clear_key_state();
        s_state = UI_STATE_SETTINGS;
        beep_request(2);
        draw_settings();
        ESP_LOGI(TAG, "离开 U盘页 -> 设置（%s）", short_ld ? "短按 R下" : "按住 R下 3秒");
        return;
    }
    if (key_single(KEY_IDX_L_UP)) {
        ESP_LOGI(TAG, "U盘页：R上 -> 进入 U盘模式（写标志并重启）");
        enter_pc_mode();
    }
}

/* ================================================================
 *  按键任务（独�?10ms 周期�? *
 *  职责：读 PCA9555 �?跑状态机 �?更新事件标志
 *  UI 主任务只消费事件，不直接�?PCA 和按键边沿�? *  view（s_state）决定当前页面，key_task 根据它决定是否吞事件�? * ================================================================ */
static void key_task(void *arg)
{
    (void)arg;
    uint16_t pca_fail_cnt = 0;
    uint16_t pca_last = 0xFFFF;
    uint32_t prev_single_cnt[8] = { 0 };
    uint8_t  prev_key_state[8] = { 0 };

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (now_ms == 0) now_ms = 1;

        uint16_t pca;
        if (pca9555_read_inputs(&pca) != ESP_OK) {
            if (++pca_fail_cnt < 20) {
                pca = pca_last;
            } else {
                pca = 0xFFFF;
            }
        } else {
            pca_fail_cnt = 0;
            pca_last = pca;
        }

        bool raw_key[8];
        for (int i = 0; i < 8; i++) {
            raw_key[i] = (((pca >> s_key_slot[i].bit) & 1) == 0);
        }

        /* 上位机控制模式：只有收到 ENTER 帧后 s_active 才为 true，
         * 此时本地 8 个按键由 PC 按键完全接管（本地失效）。
         * 收到 EXIT 帧或重启后 s_active=false，恢复本地硬件。 */
        bool uc_keys[8];
        if (uart_ctrl_get_keys(uc_keys)) {
            for (int i = 0; i < 8; i++) raw_key[i] = uc_keys[i];
        }

        key_scan(raw_key, now_ms);

        /* 8 个实键的「消抖后按下沿」：用户有操作就续命；
         * 只有休眠中才置唤醒标志，平时按下不能留下 pending。 */
        for (int i = 0; i < 8; i++) {
            if (s_key[i].state == 2 && prev_key_state[i] != 2) {
                ui_note_activity();
                if (s_dimmed) s_wake_pending = true;
            }
            prev_key_state[i] = s_key[i].state;
        }

        /* �?按一�?记一声：�?single_cnt 有没有变，而不是看 single_flag 的沿—�?         * 默认界面上没人消�?single_flag，用沿来判会让第二下之后都不响�?*/
        bool press_edge = false;
        for (int i = 0; i < 8; i++) {
            if (s_key[i].single_cnt != prev_single_cnt[i]) {
                press_edge = true;
                prev_single_cnt[i] = s_key[i].single_cnt;
            }
        }

        /* 顶部四圆 + 四个拨杆：边沿同样记一声。
         * 上位机控制中这些本地输入失效，不响也不发给对端。 */
        bool uc_active = uart_ctrl_is_active();
        bool aux_edge = false;
        bool aux_low_edge = false;      /* 顶部圆/拨杆状态变化（低音提示用） */
        for (int i = 0; i < 4; i++) {
            bool top = (((pca >> s_top_bit[i]) & 1) == 0);
            bool hi  = (((pca >> s_lever_bit[i]) & 1) != 0);
            bool lev = LEVER_HIGH_IS_UP ? hi : !hi;

            if (!s_edge_seeded) {
                s_top_val[i]   = top;
                s_lever_val[i] = lev;
                s_top_same[i]  = 0;
                s_lever_same[i]= 0;
                continue;
            }

            if (top != s_top_val[i]) {
                if (++s_top_same[i] >= 3) {
                    s_top_same[i] = 0;
                    s_top_val[i]  = top;
                    if (top) aux_edge = true;       /* 只在按下时响（按键音） */
                    aux_low_edge = true;            /* 按下+松开都提示 */
                }
            } else {
                s_top_same[i] = 0;
            }

            if (lev != s_lever_val[i]) {
                if (++s_lever_same[i] >= 3) {
                    s_lever_same[i] = 0;
                    s_lever_val[i]  = lev;
                    aux_edge = true;                /* 拨上、拨下都响 */
                    aux_low_edge = true;
                }
            } else {
                s_lever_same[i] = 0;
            }
        }
        s_edge_seeded = true;

        if (aux_edge && !uc_active) {
            press_edge = true;
            ui_note_activity();     /* 顶部圆/拨杆也算用户操作 */
        }

        /* 顶部四圆 + 四拨杆：状态一变响一声「低音」提示（旋钮/摇杆在下面单独处理） */
        if (aux_low_edge && !uc_active) {
            in_beep_request(s_buzzer_dq_hz, IN_BEEP_LOW_MS);
        }

                /* ---- 旋钮 / 摇杆的段落音（全局常驻：任何界面都响）----
         * 抗抖动三道关：
         *   1) 每次采样做 4 次平均（adc_avg 已做），再过一阶低通（时间常数 60ms）
         *   2) 档位边界做迟滞：进入新档要越过边界 2px（200 计数），
         *      不会在边界上反复抖导致自己响
         *   3) 静止时上面两道已经保证不响；按住旋钮/摇杆不动不会有任何声音
         * 上位机控制模式下本地输入失效 → 不响。
         * 段落 → 档位（IN_KNOB_STEP，10% 一档），转得越快响得越密。 */
        if (!uc_active) {
            for (int i = 0; i < 2; i++) {
                int raw = adc_avg(s_slider_ch[i]);
                int pct = 50;
                if (raw >= 0) {
                    pct = (calib_value((calib_item_t)(CAL_KNOB_L + i), 0, raw) * 100) / SM_SCALE;
                }
                int z = zone_of(pct);
                if (z != s_knob_zone[i]) {
                    /* 迟滞：只有越过边界 2% 才换档，防止 ADC 噪声在边界来回跳 */
                    int zone_pct_lo = z * IN_KNOB_STEP;
                    int zone_pct_hi = (z + 1) * IN_KNOB_STEP;
                    if (z > s_knob_zone[i] && pct >= zone_pct_lo + 2) {
                        s_knob_zone[i] = z;
                        in_beep_request(s_buzzer_tone_mode ? in_beep_analog_hz(pct)
                                                           : s_buzzer_aq_hz,
                                        IN_BEEP_HIGH_MS);
                    } else if (z < s_knob_zone[i] && pct < zone_pct_hi - 2) {
                        s_knob_zone[i] = z;
                        in_beep_request(s_buzzer_tone_mode ? in_beep_analog_hz(pct)
                                                           : s_buzzer_aq_hz,
                                        IN_BEEP_HIGH_MS);
                    }
                }
            }
            for (int i = 0; i < 2; i++) {
                calib_item_t it = (calib_item_t)(CAL_STICK_L + i);
                for (int axis = 0; axis < 2; axis++) {
                    int phy = calib_phy_axis(it, axis);
                    int raw = adc_avg(s_joy_ch[i][phy]);
                    int pct = 50;
                    if (raw >= 0) {
                        pct = (calib_value(it, axis, raw) * 100) / SM_SCALE;
                    }
                    int z = zone_of(pct);
                    if (z != s_joy_zone[i][axis]) {
                        int zone_pct_lo = z * IN_STICK_STEP;
                        int zone_pct_hi = (z + 1) * IN_STICK_STEP;
                        if (z > s_joy_zone[i][axis] && pct >= zone_pct_lo + 2) {
                            s_joy_zone[i][axis] = z;
                            in_beep_request(s_buzzer_tone_mode ? in_beep_analog_hz(pct)
                                                               : s_buzzer_aq_hz,
                                            IN_BEEP_HIGH_MS);
                        } else if (z < s_joy_zone[i][axis] && pct < zone_pct_hi - 2) {
                            s_joy_zone[i][axis] = z;
                            in_beep_request(s_buzzer_tone_mode ? in_beep_analog_hz(pct)
                                                               : s_buzzer_aq_hz,
                                            IN_BEEP_HIGH_MS);
                        }
                    }
                }
            }
        }
        if (press_edge) {
            beep_request(1);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ================================================================
 *  上位机 GOTO / SET 命令（由 ui_frame 消费，不在 UART 任务里碰 UI）
 *
 *  GOTO 页面 ID：
 *   0 HOME        1 NRF 遥控     2 设置         3 2.4G 设置
 *   4 蓝牙设置    5 WIFI        6 校准         7 蜂鸣器
 *   8 开机音乐    9 关于        10 模块列表    11 模块详情(item=模块号)
 *  12 SD 浏览器  13 姿态        14 USB 页      15 蓝牙方式选择
 *  16 自主广播  17 扫描列表    18 蓝牙鼠标    19 上位机
 *  20 MQTT       21 电源管理
 * ================================================================ */
static void ui_ctrl_goto(uint8_t page, uint16_t item)
{
    ESP_LOGI(TAG, "上位机跳转页面：page=%u item=%u", page, item);

    if (s_state == UI_STATE_BT_REMOTE) {
        ble_remote_stop();
        s_bt_remote_active = false;
        /* 离开中心模式：蓝牙开关开着就恢复常驻广播，别让外面搜不到 */
        bt_remote_cfg_t cfg;
        bt_remote_cfg_load(&cfg);
        if (cfg.bt_on) {
            char nm[12];
            bt_remote_cfg_name(&cfg, nm, sizeof(nm));
            ble_rc_set_tx_power(cfg.tx_power);
            ble_rc_start(nm);
        }
    }

    icon_release();
    if (s_state == UI_STATE_DEFAULT) rf24_power_leave();
    s_sett_confirm = false;
    clear_key_state();

    switch (page) {
    case 0:
        enter_home();
        break;
    case 1:
        s_state = UI_STATE_DEFAULT;
        rf24_power_enter();
        reset_default();
        break;
    case 2:
        s_menu_sel = 0;
        enter_settings();
        break;
    case 3:
        s_menu_sel = MENU_ITEM_WIRELESS;
        enter_rf24_cfg();
        break;
    case 4:
        s_menu_sel = MENU_ITEM_WIRELESS;
        enter_bt_cfg();
        break;
    case 5:
        s_menu_sel = MENU_ITEM_WIRELESS;
        enter_wifi();
        break;
    case 6:
        s_menu_sel = MENU_ITEM_CALIB;
        enter_calib();
        break;
    case 7:
        s_menu_sel = MENU_ITEM_BUZZER;
        enter_buzzer_cfg();
        break;
    case 8:
        s_menu_sel = MENU_ITEM_BOOT_MUSIC;
        enter_boot_music();
        break;
    case 9:
        s_menu_sel = MENU_ITEM_ABOUT;
        enter_about();
        break;
    case 10:
        s_menu_sel = MENU_ITEM_MODULES;
        enter_modules_info();
        break;
    case 11:
        s_menu_sel = MENU_ITEM_MODULES;
        enter_modules_info();
        if (item < MOD_COUNT) {
            s_mod_sel = (int)item;
            int max_top = (MOD_COUNT > MOD_VIEW_ROWS) ? MOD_COUNT - MOD_VIEW_ROWS : 0;
            s_mod_top = (item >= MOD_VIEW_ROWS) ? (int)item - MOD_VIEW_ROWS + 1 : 0;
            if (s_mod_top > max_top) s_mod_top = max_top;
            s_mod_detail_idx = (int)item;
            s_mod_dcur = 0;
            s_mod_dtop = 0;
            s_state = UI_STATE_MODULES_DETAIL;
            s_mod_last_refresh = 0;
            draw_modules_detail();
        }
        break;
    case 12:
        enter_sd_browser();
        break;
    case 13:
        enter_att();
        break;
    case 14:
        s_menu_sel = MENU_ITEM_USB;
        enter_usb_screen();
        break;
    case 15:
        enter_bt_mode();
        break;
    case 17:
        enter_bt_remote();
        break;
    case 19:
        enter_bt_host();
        break;
    case 20:
        enter_mqtt();
        break;
    case 21:
        s_menu_sel = MENU_ITEM_POWER;
        enter_power_cfg();
        break;
    case 22:
        s_menu_sel = MENU_ITEM_MAIL;
        enter_mail_cfg();
        break;
    case 23:
        s_menu_sel = MENU_ITEM_WEBCFG;
        enter_webcfg_screen();
        break;
    default:
        ESP_LOGW(TAG, "未知页面 ID=%u，忽略", page);
        break;
    }
}

/* 参数 ID：
 *  0 蜂鸣器开关 0/1    1 音调 0~4       2 背光 0~100
 *  3 开机音乐开关 0/1  4 开机曲目 0~N   5 WiFi 开关 0/1
 *  6 2.4G 通道 0~124   7 PA 0~3        8 重传次数 0~15
 *  9 重传间隔档 0~7   10 接收管道 1~0x3F  11 RGB 预设 0~5
 */
static int ui_ctrl_clamp(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void ui_ctrl_set(uint8_t id, uint16_t value)
{
    ESP_LOGI(TAG, "上位机修改参数：id=%u value=%u", id, value);

    switch (id) {
    case 0:
        s_beep_on = (value != 0);
        if (!s_beep_on) beep_cancel();
        prefs_save_switches();
        break;
    case 1:
        /* 音调：直接写频率 Hz（100~8000），不再用 0..4 档位 */
        if (value < BUZZER_HZ_MIN) value = BUZZER_HZ_MIN;
        if (value > BUZZER_HZ_MAX) value = BUZZER_HZ_MAX;
        s_buzzer_hz_val = value;
        buzzer_set_freq(s_buzzer_hz_val);
        prefs_save_switches();
        break;
    case 22:    /* 音调模式：0=数字量 1=模拟量（新增） */
        s_buzzer_tone_mode = value ? 1 : 0;
        prefs_save_switches();
        break;
    case 23:    /* 蜂鸣器音量 0~100%（新增） */
        s_buzzer_vol = (uint8_t)ui_ctrl_clamp((int)value, 0, 100);
        buzzer_set_volume(s_buzzer_vol);
        prefs_save_switches();
        break;
    case 2:
        s_user_bl = (uint8_t)ui_ctrl_clamp((int)value, 4, 100);
        backlight_set_percent(s_user_bl);
        prefs_save_switches();
        break;
    case 3:
        s_boot_mu_on = (value != 0);
        if (!s_boot_mu_on) buzzer_melody_stop();
        prefs_save_switches();
        break;
    case 4:
        if (value > 99) value = 99;
        s_boot_mu_idx = (uint8_t)value;
        if (s_boot_mu_count > 0 && s_boot_mu_idx >= s_boot_mu_count) {
            s_boot_mu_idx = (uint8_t)(s_boot_mu_count - 1);
        }
        s_boot_mu_on = true;
        prefs_save_switches();
        break;
    case 5:
        wifi_link_set_enabled(value != 0);
        break;
    case 6:
        s_rf24_cfg.channel = (uint8_t)ui_ctrl_clamp((int)value, 0, 124);
        rf24_cfg_apply();
        rf24_cfg_save();
        break;
    case 7:
        s_rf24_cfg.pa_level = (uint8_t)ui_ctrl_clamp((int)value, 0, 3);
        rf24_cfg_apply();
        rf24_cfg_save();
        break;
    case 8:
        s_rf24_cfg.retry_count = (uint8_t)ui_ctrl_clamp((int)value, 0, 15);
        rf24_cfg_apply();
        rf24_cfg_save();
        break;
    case 9:
        if (value >= RETRY_DELAY_STEP_CNT) value = RETRY_DELAY_STEP_CNT - 1;
        s_rf24_cfg.retry_delay_us = s_retry_delay_steps[value];
        rf24_cfg_apply();
        rf24_cfg_save();
        break;
    case 10:
        s_rf24_cfg.rx_pipe_mask = (uint8_t)ui_ctrl_clamp((int)value, 1, 0x3F);
        rf24_cfg_apply();
        rf24_cfg_save();
        break;
    case 11: {
        uint8_t r = 0, g = 0, b = 0;
        switch (value) {
        case 1: r = 40; break;
        case 2: g = 40; break;
        case 3: b = 40; break;
        case 4: r = 40; g = 40; break;
        case 5: r = 40; g = 40; b = 40; break;
        default: break;             /* 0 = 熄灭 */
        }
        ws2812_set_all(r, g, b);
        ws2812_refresh();
        break;
    }
    case 12:    /* 电压上限 mV */
        power_mgmt_set_full_mv((uint16_t)ui_ctrl_clamp((int)value, 3800, 4300));
        power_mgmt_save_cfg();
        break;
    case 13:    /* 电压下限 mV */
        power_mgmt_set_empty_mv((uint16_t)ui_ctrl_clamp((int)value, 3000, 3800));
        power_mgmt_save_cfg();
        break;
    case 14:    /* 低压报警开关 */
        power_mgmt_set_low_alarm(value != 0);
        power_mgmt_save_cfg();
        break;
    case 15:    /* 低压报警阈值 mV */
        power_mgmt_set_low_mv((uint16_t)ui_ctrl_clamp((int)value, 3000, 3800));
        power_mgmt_save_cfg();
        break;
    case 16:    /* 休眠挡位 0..4 */
        power_mgmt_set_sleep_idx((uint8_t)ui_ctrl_clamp((int)value, 0, POWER_SLEEP_GEARS - 1));
        power_mgmt_save_cfg();
        break;
    case 17:    /* SD3078 纽扣电池充电开关 */
        /* 关键：这里必须跟随 power_mgmt 的**实际状态**，不能跟着 value 走。
         *
         * power_mgmt_set_rtc_charge() 里有一道安全闸门：板载 CR1220 是不可充
         * 纽扣电池，任何「开启」都会被拒绝并落成「关」。
         * 以前这里紧接着按原始 value 调 sd3078_enable_charge()，
         * 结果就是：EEPROM 写的是关、日志打了「拒绝开启」，
         * 而 SD3078 的 18H 实际被配成 0x82 —— 充电真的开了。
         * 给不可充电池充电会发热、漏液、鼓包，这是必须堵掉的路径。 */
        power_mgmt_set_rtc_charge(value != 0);
        if (power_mgmt_rtc_charge_enabled()) {
            sd3078_enable_charge();
        } else {
            sd3078_disable_charge();
        }
        break;
    default:
        ESP_LOGW(TAG, "未知参数 ID=%u，忽略", id);
        return;
    }

    /* 当前页面如果是相关设置页，立即重画一遍，别等用户重新进页 */
    if (s_state == UI_STATE_RF24_CFG)        draw_rf24_cfg_screen();
    else if (s_state == UI_STATE_BUZZER_CFG) draw_buzzer_cfg();
    else if (s_state == UI_STATE_BOOT_MUSIC) draw_boot_music();
    else if (s_state == UI_STATE_WIFI)       draw_wifi_screen();
    else if (s_state == UI_STATE_POWER_CFG)  draw_power_cfg();
}

/* ================================================================
 *  刷新：一帧 = 读输入 + 按当前页面分发 + 画
 * ================================================================ */
static void ui_frame(void)
{
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (now_ms == 0) now_ms = 1;

    /* 先处理上位机 GOTO/SET；GOTO 直接切页并结束本帧。
     * 休眠中也必须处理：收到任何命令先唤醒，否则 PC 端看起来像死机。 */
    uint8_t uc_cmd = UC_CMD_NONE, uc_arg = 0;
    uint16_t uc_val = 0;
    if (uart_ctrl_take_command(&uc_cmd, &uc_arg, &uc_val)) {
        if (s_dimmed) ui_exit_dim();
        ui_note_activity();
        if (uc_cmd == UC_CMD_GOTO) {
            ui_ctrl_goto(uc_arg, uc_val);
            return;
        }
        if (uc_cmd == UC_CMD_SET) {
            ui_ctrl_set(uc_arg, uc_val);
        }
    }

    /* ---- 休眠：只调背光，不停止 2.4G 发帧 ---- */
    if (s_dimmed) {
        if (s_wake_pending) {
            s_wake_pending = false;
            ui_exit_dim();
            return;
        }
        if (s_state == UI_STATE_DEFAULT) {
            /* 遥控页休眠时保持每 50ms 一帧，否则对端会失去控制 */
            remote_view_t rv;
            remote_read(&rv);
            if (now_ms - s_rf24_send_ms >= NRF_SEND_MS) {
                s_rf24_send_ms = now_ms;
                nrf_rc_input_t in;
                rc_input_build(&rv, &in);
                nrf_rc_send(&in);
            }
        }
        return;
    }

    /* ---- 无操作超时 -> 休眠 ---- */
    {
        uint32_t sleep_ms = power_mgmt_sleep_ms();
        if (sleep_ms != 0 && !sleep_blocked() &&
            (uint32_t)(now_ms - s_last_activity_ms) >= sleep_ms) {
            ui_enter_dim();
            return;
        }
    }

    bool combo_fired = false;
    if (s_state != UI_STATE_USB && s_state != UI_STATE_WEBCFG &&
        s_state != UI_STATE_HOME) {
        combo_fired = combo_long_consume(now_ms);
    }


    if (s_state == UI_STATE_HOME) {
        /* 先刷动态元素再处理按键：home_step() 可能切到别的页面�?         * 顺序反了就会把电池图标画到新页面的表头上�?*/
        update_battery(read_battery_mv());
        /* 调试行没变就什么都不画；变了才会整条擦除，此时补画左右角标 */
        char dbg_before[24];
        strncpy(dbg_before, s_dbg_prev, sizeof(dbg_before) - 1);
        dbg_before[sizeof(dbg_before) - 1] = '\0';
        update_dbg_line(0);
        if (strcmp(dbg_before, s_dbg_prev) != 0) {
            draw_home_corners();
        }
        home_step();
        return;
    }
    if (s_state == UI_STATE_SETTINGS) {
        settings_step(now_ms, combo_fired);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_WIRELESS) {
        wireless_step(now_ms, combo_fired);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_ABOUT) {
        about_step(now_ms, combo_fired);
        if (s_state == UI_STATE_ABOUT) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_MODULES_LIST) {
        modules_list_step(now_ms, combo_fired);
        if (s_state == UI_STATE_MODULES_LIST) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_MODULES_DETAIL) {
        modules_detail_step(now_ms, combo_fired);
        if (s_state == UI_STATE_MODULES_DETAIL) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_EE_MAP) {
        ee_map_step(now_ms);
        if (s_state == UI_STATE_EE_MAP) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_PCA_TABLE) {
        pca_table_step(now_ms);
        if (s_state == UI_STATE_PCA_TABLE) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_PLACEHOLDER) {
        placeholder_step(now_ms, combo_fired);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_BT_MODE) {
        bt_mode_step(now_ms, combo_fired);
        /* 选完会直接切到下一个页面，别再往新页面底部写字 */
        if (s_state == UI_STATE_BT_MODE) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_BT_REMOTE) {
        bt_remote_step(now_ms, combo_fired);
        if (s_state == UI_STATE_BT_REMOTE) {
            if (s_btx_remote_ui) {
                uint8_t f[BLE_REMOTE_FRAME_LEN];
                uint32_t age = 0;
                bool ok = ble_remote_last_rx(f, &age) && age < 1000;
                dbg_show_frame(f, ok);
            } else {
                update_dbg_line(dbg_for_remote());
            }
        }
        return;
    }
    if (s_state == UI_STATE_BT_HOST) {
        bt_host_step(now_ms, combo_fired);
        update_dbg_line(DBG_OK);
        return;
    }
    if (s_state == UI_STATE_WIFI) {
        wifi_step(now_ms, combo_fired);
        return;
    }
    if (s_state == UI_STATE_MQTT) {
        mqtt_step(now_ms, combo_fired);
        return;
    }
    if (s_state == UI_STATE_SD_BROWSER) {
        sd_browser_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_IMU_ATT) {
        att_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_RF24_CFG) {
        rf24_cfg_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_BT_CFG) {
        bt_cfg_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_BUZZER_CFG) {
        buzzer_cfg_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_MAIL_CFG) {
        mail_cfg_step(now_ms);
        if (s_state == UI_STATE_MAIL_CFG) {
            update_dbg_line(0);
        }
        return;
    }
    if (s_state == UI_STATE_PASS_ENTER) {
        pass_enter_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_PASS_MENU) {
        pass_menu_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_PASS_EDIT) {
        pass_edit_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_POWER_CFG) {
        power_cfg_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_BOOT_MUSIC) {
        boot_music_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_CALIB) {
        calib_list_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_CALIB_KNOB) {
        calib_knob_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_FW_UPDATE) {
        fwupdate_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_CALIB_STICK) {
        calib_stick_step(now_ms);
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_USB) {
        usb_step(now_ms);
        update_battery(read_battery_mv());
        update_dbg_line(0);
        return;
    }
    if (s_state == UI_STATE_WEBCFG) {
        webcfg_step(now_ms);
        update_battery(read_battery_mv());
        update_dbg_line(0);
        return;
    }

    /* 2.4G 遥控页：长按 L_LEFT + R_RIGHT 3 秒退回启动器 */
    if (combo_fired) {
        beep_request(2);
        ESP_LOGI(TAG, "退出 2.4G遥控（组合键松开）");
        enter_home();
        update_dbg_line(0);
        return;
    }

    remote_view_t rv;
    remote_read(&rv);
    remote_draw(&rv, now_ms);

    /* 2.4G 发帧：每 50ms 一帧，对端收到后用 ACK 载荷回一句（协议见 nrf_rc.h） */
    if (now_ms - s_rf24_send_ms >= NRF_SEND_MS) {
        s_rf24_send_ms = now_ms;

        nrf_rc_input_t in;
        rc_input_build(&rv, &in);
        nrf_rc_send(&in);

        uint32_t sent = 0, ok = 0;
        nrf_rc_stats(&sent, &ok, NULL, NULL);
        nrf_rc_reply_t rp;
        char buf[28];
        if (nrf_rc_last_reply(&rp)) {
            snprintf(buf, sizeof(buf), "TX %lu/%lu RX %02X",
                     (unsigned long)ok, (unsigned long)sent, rp.status);
        } else {
            snprintf(buf, sizeof(buf), "TX %lu/%lu NO ACK",
                     (unsigned long)ok, (unsigned long)sent);
        }
        update_dbg_text(buf, ok ? UI_COLOR_TEXT : UI_COLOR_IDLE);
    }
}

/* ================================================================
 *  刷新任务
 * ================================================================ */
static void ui_task(void *arg)
{
    (void)arg;

    while (1) {
        rtc_batt_tick();        /* 30 分钟一次 VBAT 采样，内部自己计时 */

        /* 电源管理：充电检测 / 续航统计 / 低压报警，统一 1Hz，
         * 不放在各页面里，保证休眠时也照常累计 */
        {
            static uint32_t s_pwr_ms = 0;
            uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if (now_ms == 0) now_ms = 1;
            if (s_pwr_ms == 0 || (uint32_t)(now_ms - s_pwr_ms) >= 1000) {
                s_pwr_ms = now_ms;
                battery_charge_poll();
                uint16_t bmv = read_battery_mv();
                power_mgmt_tick(bmv, s_charging);
                if (power_mgmt_low_alarm_due(bmv, s_charging, now_ms)) {
                    beep_request(3);
                    ESP_LOGW(TAG, "低压报警：%umV < %umV", bmv,
                             power_mgmt_cfg()->low_mv);
                }
            }
        }

        ui_frame();
        /* WiFi 小图标：开�?连接状态一变就重画（状态没变时这个调用什么都不做）�?         * 放在这里而不是每个页面里，省得每加一页就要记得调一次�?*/
        wifi_badge_sync();
        nrf_badge_sync();
        /* 第一次拿到网络时间后，把本次开机的日志文件改名�?月日_时分 */
        logfile_poll();
        /* 本帧所有绘制都进了帧缓存，这里一次性把脏矩形推到屏上�?         * 切页�?清屏 + 重画"已经都在缓存里做完，屏上只看到最终画面�?*/
        tft_fb_flush();
        /* 一帧处理完再统一发声：这一帧里若发生了切页�?         * 切页那边会把请求提到 2 声，正好盖掉"按键那一�?�?*/
        /* Panel occasionally loses inversion state: re-send INVON
         * every 5 s. It is idempotent. Run in ui_task (same SPI owner). */
        {
            static int64_t s_inv_us = 0;
            int64_t now_us = esp_timer_get_time();
            if (now_us - s_inv_us > 5000000) {
                s_inv_us = now_us;
                tft_inv_on();
            }
        }
        beep_flush();
        bool fast = (s_state == UI_STATE_DEFAULT   ||   /* 2.4G remote page */
                     s_state == UI_STATE_BT_REMOTE);    /* BLE remote (central) */
        vTaskDelay(pdMS_TO_TICKS(fast ? 10 : 30));
    }
}

/* 开机音乐：放「设置 > 开机音乐」里选中的那首。开关关着、或者卡上一首都没有，
 * 就不响。曲子全在卡上，固件里不带内置曲目。 */
static void boot_melody(void)
{
    /* 蜂鸣器总开关优先：关了就不该有任何声音，包括开机音乐。
     * 以前只判断开机音乐自己的开关，用户关了蜂鸣器、开机还是会响，
     * 看起来就像“蜂鸣器开关每次开机又变回默认开”。 */
    if (!s_beep_on) {
        ESP_LOGI(TAG, "蜂鸣器总开关关，开机音乐不响");
        return;
    }
    if (!s_boot_mu_on) {
        ESP_LOGI(TAG, "开机音乐是关的，不响");
        return;
    }

    boot_mu_scan();
    if (s_boot_mu_count == 0) {
        ESP_LOGW(TAG, "开机音乐：卡上没有曲谱，不响");
        return;
    }
    if (s_boot_mu_idx >= s_boot_mu_count) s_boot_mu_idx = 0;

    ESP_LOGI(TAG, "开机音乐：%s（只放开头 %d 毫秒）",
             s_mu_name[s_boot_mu_idx], BOOT_MU_BOOT_MS);
    buzzer_melody_set_limit(BOOT_MU_BOOT_MS);
    mu_play_idx(s_boot_mu_idx);
}

esp_err_t ui_init(void)
{
    ESP_LOGI(TAG, "正在绘制主界面（170x320 竖屏）");
    ui_prefs_load();            /* 先把上次的开�?蓝牙设置读回来，界面一开机就是对�?*/

    /* 电源管理：用户亮度基线 + 活动计时（避免开机立即判定超时） */
    s_user_bl = backlight_get_percent();
    s_last_activity_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (s_last_activity_ms == 0) s_last_activity_ms = 1;
    s_dimmed = false;
    s_wake_pending = false;

    bool fw_prompt = false;

    if (usb_msc_is_usb_visible()) {
        /* U 盘模式开机：SD 卡在电脑手里，没有字体/图标可读。
         * 直接停在这一页，长按 L_DOWN 退出并重启回普通模式。 */
        s_state = UI_STATE_USB;
        s_home_sel = 0;
        draw_usb_screen(true);
        ESP_LOGI(TAG, "开机进入 U盘模式（没有 /sdcard）");
    } else if (web_cfg_mode_requested()) {
        /* 网页配置模式开机：AP + HTTP 已由 main.c 起来，这里画专用页面 */
        s_state = UI_STATE_WEBCFG;
        s_home_sel = 0;
        draw_webcfg_screen();
        ESP_LOGI(TAG, "开机进入 网页配置模式（AP=%s）", web_cfg_ap_ssid());
    } else if (fwupdate_scan(&s_fw_info)) {
        /* 卡上有待升级的固件：停在提示页，等用户按 L上 确认。
         * 开机音乐这时候不响——用户正在等升级提示。 */
        s_state    = UI_STATE_FW_UPDATE;
        s_fw_stage = FW_STAGE_PROMPT;
        s_fw_pct   = -1;
        fw_prompt  = true;
        draw_fw_prompt();
        ESP_LOGI(TAG, "开机：发现待升级固件 %s", s_fw_info.name);
    } else {
        s_state = UI_STATE_HOME;
        s_home_sel = 0;
        draw_home();
    }
    tft_fb_flush();             /* 首屏立刻显示，不等 ui_task 第一帧 */

    /* 画面出来之后再响，免得音效和刷屏抢时间 */
    if (!usb_msc_is_usb_visible() && !web_cfg_mode_requested() && !fw_prompt)
        boot_melody();

    /* 蓝牙总开关开着 → 开机自动启动 BLE 广播，外部立刻能搜到 */
    if (!usb_msc_is_usb_visible() && !web_cfg_mode_requested() && !fw_prompt) {
        bt_remote_cfg_t cfg;
        bt_remote_cfg_load(&cfg);
        if (cfg.bt_on) {
            char bta_name[12];
            bt_remote_cfg_name(&cfg, bta_name, sizeof(bta_name));
            ble_link_init();
            ble_rc_set_tx_power(cfg.tx_power);
            ble_rc_start(bta_name);
            ESP_LOGI(TAG, "蓝牙开关=开，开机常驻广播 %s", bta_name);
        } else {
            ESP_LOGI(TAG, "蓝牙开关=关，开机不广播");
        }
    }

    if (xTaskCreate(key_task, "key_task", 2048, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "按键任务创建失败");
        return ESP_ERR_NO_MEM;
    }

    /* 6KB：固件升级那一页直接在 ui_task 里同步跑 esp_ota_write，
     * SPI flash 写路径吃栈，原来 4KB 太紧 */
    if (xTaskCreate(ui_task, "ui_task", 6144, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "界面任务创建失败");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "界面初始化完成，当前页面=%d", (int)s_state);
    return ESP_OK;
}