# ESP32-S3 遥控器

## 致谢 / 开源来源

本遥控器的硬件架构与固件思路，改编自 B 站 UP 主 **黑人黑科技** 的开源作品。感谢 UP 主把设计思路、硬件方案和源码完整公开，这个项目才有了起点。

- 原视频与开源地址：<https://www.bilibili.com/video/BV1BP411p7FC>

如果本项目对你有帮助，建议先去给原作者点个关注、投个币。

---

## 快速开始

**第一次使用，请先双击运行 `首次配置向导.exe`**（免安装 Python）。也可以直接运行 `python 首次配置向导.py`（需 Python 3）。

- exe 下载（GitHub Release 附件）：<https://github.com/BEIYUANYA/ESP32-RemoteController/releases/download/v1.1.0/ESP32-Setup-Wizard.exe>

它会依次用中文询问 WiFi 热点、邮件 SMTP、MQTT、PushMe 推送等信息，自动写入 `will_SD/config` 下对应的配置文件，避免漏填导致对应功能不可用。配置完成后，把 `will_SD` 里的内容拷贝到 SD 卡根目录即可。

---

基于 ESP32-S3-N16R8（16MB Flash + 8MB Octal PSRAM）的手持遥控器固件。
170×320 SPI TFT 竖屏 + 手绘图形界面；支持 2.4G (nRF24) 遥控、BLE 遥控、
MQTT、SD 卡浏览、姿态角、邮件通知、串口/蓝牙上位机控制协议。

---

## 1. 硬件基本盘

| 项 | 值 |
|---|---|
| MCU | ESP32-S3-N16R8（16MB Flash，8MB Octal PSRAM） |
| SDK | ESP-IDF v5.5.5 |
| 屏幕 | ST7789 170×320 SPI（40MHz DMA，帧缓存放 PSRAM） |
| 日志/烧录串口 | UART0（GPIO43/44）→ CH340K → COMx，115200 8N1 |
| 原生 USB | GPIO19/20，只做 MSC 虚拟 U 盘（U 盘模式） |
| 按键 | PCA9555 (I2C 0x20) 扫描：8 实体键 + 4 顶部圆 + 4 拨杆 |
| 摇杆 | 2 个（4 路 ADC：GPIO1/2/6/7） |
| 旋钮 | 2 个（ADC：GPIO5/8） |
| 电池 | ADC1_CH3（GPIO4），2×100kΩ 分压 |
| I2C | SDA=GPIO9, SCL=GPIO10 |
| SPI2 | MOSI=11, SCK=12, MISO=13（TFT + nRF24） |
| nRF24 | CSN=14, CE=15, IRQ=16 |
| TFT | CS=18, DC=21, RST=47, 背光 PWM=39 |
| 蜂鸣器 | GPIO40 LEDC PWM 无源蜂鸣器（100~8000Hz） |
| RTC | SD3078 (I2C 0x32)，CR1220 纽扣电池 |
| EEPROM | AT24C02 (I2C 0x50) |
| IMU | BMI160 (I2C 0x68/0x69) |
| 灯 | WS2812B RGB（GPIO48） |
| SD 卡 | SDMMC 1-bit：CMD=38, CLK=42, DAT0=41（FAT32） |

完整引脚分配见 `ESP32-S3引脚分配总表.csv`。

---

## 2. 目录结构

```
ESP_yaokongqi/
├── main/main.c              启动流程
├── hardware/                各外设组件
│   ├── adc/  i2c/  spi/     总线
│   ├── tft/  font/          屏幕驱动 + SD 字库
│   ├── ui/                  ui.c 主状态机（手绘界面，约 1.2 万行）
│   ├── pca9555/  at24c02/   IO 扩展 + EEPROM
│   ├── sd3078/  rtc_batt/   RTC + 电池档案
│   ├── bmi160/  ahrs/       姿态解算
│   ├── nrf24/  nrf_rc/      2.4G 遥控
│   ├── ble_link/ ble_rc/ ble_remote/ bt_remote_cfg/   蓝牙
│   ├── wifi/  mqtt_cfg/  mail_cfg/   网络功能
│   ├── power_mgmt/  backlight/  ws2812/  buzzer/
│   ├── usb_msc/  usb_detect/  sdcard/  logfile/  fwupdate/
│   ├── calib/  uart_ctrl/   校准 / 串口控制协议
├── will_SD/                 SD 卡内容（部署到卡上）
│   ├── config/              各功能配置（每个功能一个文件夹）
│   ├── assets/fonts/  字库（cjk16.fnt、cjk24.fnt 全量 GB2312）
│   ├── assets/icons/  图标 .img
│   ├── assets/audio/  开机音乐曲谱
│   └── firmware/      待升级固件（.bin）
├── python_tools/            调试/生成工具
│   ├── 串口遥控器控制.py     串口 + 蓝牙控制工具
│   ├── 压力测试/            全功能压测（run.py / note.py）
│   ├── 生成字库.py / 生成曲谱库.py / 歌曲转蜂鸣器.py / 生成图标.py
├── UART控制协议.md          串口控制协议完整说明
├── 首次配置向导.exe / .py  首次运行配置向导（WiFi/邮件/MQTT/PushMe）
└── sdkconfig  CMakeLists.txt  partitions.csv
```

---

## 3. SD 卡结构（/sdcard）

固件路径都集中在 `/sdcard/` 下，**文件名必须纯 ASCII**（FATFS 代码页 437）。

```
/sdcard/
├── config/
│   ├── wifi/wifi.cfg         WiFi 热点表（SSID<TAB>密码，一行一个，最多 16）
│   ├── wifi/wifi_last        上次连上的 SSID（固件写）
│   ├── bt/bt_remote.cfg      蓝牙遥控参数（名称/功率/连接间隔/自动连接）
│   ├── mqtt/mqtt.cfg         MQTT broker 列表（每个 broker 一行，Tab 分隔）
│   ├── mqtt/pushme.cfg       PushMe 推送配置（key=value，见 §4.10）
│   ├── web/index.html        配置网页（网页配置模式的页面，可在线改）
│   ├── mail/mail.cfg         邮件设置（key=value）
│   ├── mail/sent/            每次成功发信生成一个记录文件
│   │     <时间>_<收件人>.txt  time= / to= / subject= / 正文
│   └── buzzer/buzzer.txt      开机音乐曲谱（可选）
├── assets/
│   ├── fonts/cjk16.fnt       16 号全字集字库（GB2312 全量，必须）
│   ├── fonts/cjk24.fnt       24 号全字集字库（GB2312 全量）
│   ├── icons/*.img           启动器图标（rf24/bt/mqtt/sd/att/set…）
│   └── audio/                开机音乐曲谱库 + list.txt
├── firmware/                 放 .bin 固件，开机自动提示升级
├── logs/                     运行日志（固件写）
└── screenshots/              截屏 BMP（固件写）
```

### 3.1 wifi.cfg（热点表）


`SSID<TAB>密码`，一行一个热点。

### 3.2 bt_remote.cfg

```
ver=1
name=3                 # 名称后缀 → ESP_0x03
power=9                # 发射功率 -12..9 dBm（下限 9）
interval=1             # 连接间隔档 0..3
auto=1                 # 进页面自动重连上次设备
```
（名称/蓝牙开关在 EEPROM 里也有一份，见 UI 偏好设置）

### 3.3 mqtt.cfg（broker 列表，Tab 分隔，最多 8 条）

| 序 | 字段 | 说明 |
|---|---|---|
| 0 | name | 显示名 |
| 1 | protocol | tcp / ssl / ws / wss |
| 2 | host | 域名或 IP |
| 3 | port | 默认 tcp=1883 ssl=8883 ws=8083 wss=8084 |
| 4 | client_id | 留空自动生成 esp32_remote_[MAC后6位] |
| 5 | username | |
| 6 | password | |
| 7 | topic_pub | 发布主题 |
| 8 | topic_sub | 订阅主题 |
| 9 | qos_pub | 0/1/2 |
| 10 | qos_sub | 0/1/2 |
| 11 | keepalive | 秒 |
| 12 | clean_session | 1/0 |

### 3.4 mail.cfg（邮件设置，key=value）

```ini
enabled=1
smtp_host=smtp.qq.com
smtp_port=465
smtp_user=发件邮箱@qq.com
smtp_pass=QQ邮箱授权码（不是QQ密码）
from=发件邮箱@qq.com
to=收件邮箱@qq.com          # 多个用逗号分隔
subject=[ESP32遥控器]
send_on_boot=0
```

- 任何界面都不会显示授权码，只显示“已设置/未设置”。
- 每次成功发信会在 `config/mail/sent/` 下生成
  `<YYYYmmdd_HHMMSS>_<收件人>.txt`，记录时间/收件人/主题/正文。
- SMTP 走纯 socket（465 SSL，证书用 IDF 证书包；25/587 明文）。

### 3.5 字库格式

`cjk16.fnt` / `cjk24.fnt` 是自定义 `.fnt`（FNT1，16×16 / 24×24 1bpp）。
由 `python_tools/生成字库.py` 从 TTF 生成：

```powershell
# 全量 GB2312（推荐，防缺字）
python_tools\生成字库.py --ttf C:\Windows\Fonts\simhei.ttf --size 24 --subset gb2312_full --out will_SD\assets\fonts\cjk24.fnt
```

### 3.6 pushme.cfg（PushMe 推送，key=value）

```ini
push_key=YOUR_PUSHME_KEY   # PushMe App 里获取的推送密钥（可随时换）
server=https://push.i-i.me      # 推送服务器（官方默认）
title=ESP32遥控器              # 推送标题
content=                        # 留空 = 自动发「温度 + 姿态」
type=text                       # text / data / markdown
```

- 网页 MQTT → PushMe 页或 SD 卡直接改均可；网页改完会立即写回这个文件。
- 固件用 HTTP POST 到 `server`（表单参数 `push_key/title/content/type`），
  TLS 用 IDF 证书包。

### 3.7 web/index.html（配置网页）

- 网页配置模式的 `GET /` 优先读这个文件（SD 卡），读不到才回退到固件内置旧页。
- 改网页不用重烧固件：U 盘模式替换文件即可。
- 文件约 36KB（UI Moments 风格：左侧分组导航、ink 开关、滑块、步进器、
  长按确认、主题切换）；详见 §4.9。

---

## 4. 界面与导航

### 4.1 页面结构

```
HOME（启动器）
 ├─ 2.4G 遥控      ── 实时输入总览 + nRF24 发帧
 ├─ 蓝牙遥控      ── 方式选择 → 扫描列表 / 遥控界面
 ├─ MQTT          ── broker 列表
 ├─ SD 卡浏览      ── 文件列表 / 文本查看
 ├─ 姿态角        ── BMI160 + AHRS 实时姿态
 └─ 设置
      ├─ U盘连接            → U 盘模式（重启）
      ├─ 网页配置          → AP热点 / 同网STA 两种联网方式 + HTTP 配置网页（重启）
      ├─ 无线设置          → 2.4G / 蓝牙 / WIFI
      ├─ 校准               → 摇杆 / 旋钮校准
      ├─ 蜂鸣器            → 开关 / 音调 / DQ数字量 / AQ模拟量
      ├─ 开机音乐          → 曲目列表
      ├─ 清除开机次数      → 确认框
      ├─ 模块信息          → 各硬件状态详情
      ├─ 电源管理          → 电压阈值 / 亮度 / 休眠
      ├─ 邮件设置          → 开关 / 授权码 / 发送测试 / 返回
      └─ 关于              → 二维码
```

页面状态（`ui_state_t`，对应 GOTO 的 page id）：

| ID | 页面 | ID | 页面 |
|---|---|---|---|
| 0 | HOME | 11 | 模块详情（item=模块号） |
| 1 | 2.4G 遥控 | 12 | SD 卡浏览 |
| 2 | 设置 | 13 | 姿态 |
| 3 | 2.4G 设置 | 14 | U 盘页 |
| 4 | 蓝牙设置 | 15 | 蓝牙方式选择 |
| 5 | WIFI | 16/18 | 已删除（忽略） |
| 6 | 校准 | 17 | 扫描列表 |
| 7 | 蜂鸣器 | 19 | 上位机（保留页） |
| 8 | 开机音乐 | 20 | MQTT |
| 9 | 关于 | 21 | 电源管理 |
| 10 | 模块信息 | 22 | 邮件设置 |
| 23 | 网页配置（AP/STA 两种联网方式） | | |

### 4.2 按键语义

| 键 | 作用 |
|---|---|
| R 上/下（左右同义） | 选择：上一条 / 下一条 |
| L 上 | 确认：进入、执行、记录 |
| L 下 | 返回：退出、取消、上一级 |
| L 左 / L 右 | 参数减 / 加、开关切换 |
| L 左 + R 右 长按 3s | HOME / 遥控页：进/退设置 |
| 长按 L 下 3s | U 盘模式退出 |

### 4.3 蜂鸣器设置页

```
音量               100%        ← 0~100%，步进 5；0% 红 <30% 灰蓝 <70% 绿 ≥70% 黄
音调            1402Hz        ← 频率数字，蓝<1k 绿<3k 黄<5.5k 红≥5.5k
DQ数字量         700Hz        ← 顶部圆按钮/拨杆的提示音频率
AQ模拟量        4500Hz        ← 旋钮/摇杆提示音的基准频率
```
- **音量**：L 左右短按 ±5%、长按连发（同其它行逻辑）；0% 即静音（`beep_cancel()`），
  往上调自动恢复。无源蜂鸣器：频率 = 音调，PWM 占空比 = 音量（50% 占空比基波最大最响，
  100% 音量映射为 duty 128）。
- **音调**（主频率）：100~8000Hz；L 左右短按 ±50Hz，长按连发（500ms 后每 60ms 一步）。
- **输入提示音全局常驻**（任何页面 / 任何状态）：
  - 顶部 4 圆 + 4 拨杆：状态一变 → DQ 频率提示音
  - 旋钮 / 摇杆：每跨 10% 档位 → 高音段落音（带迟滞防抖，静止不响）
  - 只受“音量”控制（音量 0 全静音；原蜂鸣器总开关 `SET 0` 保留但界面已换成音量）
- **全部设置存 AT24C02**：
  - 0x20 块：开关/背光/蓝牙/蜂鸣器/音调代码/开机音乐|模式
  - 0x88 页：魔数 'BZ' + 版本 + CRC + DQ(2) + AQ(2)
  - 0x90 页：主音调(2) + 音量(1) + 音调模式(1) + 保留
  - （AT24C02 一页 8 字节，写不能跨页，所以拆两页写；带魔数/CRC 校验）

### 4.4 邮件设置页（精简版）

```
开关                开
授权码          已设置
发送测试    按确认发送   → 按 L上 发一封测试邮件
返回
其余设置:SD卡  mail/mail.cfg
```

### 4.5 双音调模式

- **数字量（DQ）**：按钮/拨杆固定 DQ 频率；旋钮/摇杆固定 AQ 频率。
- **模拟量（AQ）**：旋钮/摇杆按输入档位在 AQ 起点 ~ 8000Hz 之间连续变调。
- 模式选择存 EEPROM（SW 块 bit7），DQ/AQ/音量/主音调存 EEPROM 0x88/0x90 页（不再用 NVS）。

### 4.6 U 盘模式

设置 → U 盘连接 → L 上 → 写 NVS 标志重启；重启后 SD 卡以 MSC 枚举成电脑盘符
（VID 303A PID 4002）。长按 L 下 3 秒清标志重启回普通模式。

### 4.7 休眠

无操作超时（电源管理可设 1/3/5/10 分/永久）→ 背光降到 10%，任意键/摇杆/旋钮唤醒。

### 4.8 充电与 RTC

- SD3078 纽扣电池为 CR1220（不可充）：`power_mgmt.c` 的 `RTC_CHG_ALLOW=0` 强制关闭，
  任何开启请求都被拒绝并落盘为关。
- 开机用 RTC 时间；WiFi 连上后 SNTP 对时并写回 SD3078。

### 4.9 网页配置模式（AP 热点 / 同网 STA）

和 U 盘模式对称，不建立新存储，网页只是另一个 UI 入口：

- 入口：设置 → **网页配置** → 选择联网方式 → **L 上** → 写 NVS `webcfg/mode=1`
  （同时清 `usbdisk/pcmode`，两模式互斥）→ `esp_restart()`。
- 说明书页（普通模式下）两个选项，**R 上下/左右** 选择：
  - **热点AP**（默认）：ESP 起 `ESP-RC-<MAC后4位>`，密码 `12345678`（NVS `webcfg/ap_pass`
    可覆盖），地址 `http://192.168.4.1`（NVS `webcfg/ap_ip` 可改）。
  - **同网STA**：连 `wifi.cfg` 里的热点（优先 `wifi_last`，否则表里第一个），和电脑连
    同一个路由器，地址 `http://<遥控器IP>`（DHCP 拿到后显示在屏幕）。
- 屏幕专用页（`UI_STATE_WEBCFG`）：显示联网模式、SSID、IP/地址、提示；
  **长按 L 下 3 秒**清 `webcfg/mode` 重启回普通模式（短按无反应防误触）。
- 该模式起台会跳过 WiFi STA 自动连 / BLE 广播 / 开机音乐，只起 HTTP 配置服务；
  MQTT broker 列表和 mail.cfg、pushme.cfg 仍会加载（给网页读写）。
- 开机流程（`main.c`）：`ui_init()` → `uart_ctrl_int()` → `web_cfg_start()` →
  `ui_webcfg_refresh()`（STA 拿到 IP 后重画页面）。

#### 4.9.1 配置网页（SD: config/web/index.html）

单页 + 原生 JS，**左侧可收缩分组导航**（☰ 收起），右侧卡片区域，浅/深色主题切换：

| 分组 | 分区 | 可看/可改 |
|---|---|---|
| 概览 | 状态 | 固件版本 / 开机次数 / 运行时长 / WiFi / MQTT / 联网方式+IP / AP 客户端 / 空闲堆 / RTC / 温度 / 姿态（5s 自动刷新） |
| 网络 | WiFi 热点 | WiFi 总开关；热点表增删改（SSID+密码可见可编辑）、扫描附近热点（去重）；**AP 热点名/密码/网页地址 IP** |
| 网络 | MQTT | 13 字段 broker 列表增删改（名称/协议/地址/端口/client_id/用户名/密码/发布订阅主题/QoS×2/keepalive/clean_session） |
| 网络 | PushMe 推送 | push_key / 服务器 / 标题 / 内容 / 类型 + 保存 + 发送测试 |
| 网络 | 邮件 | enabled / host / port / user / 授权码（不回显，留空不改）/ from / to / subject |
| 设备 | 蜂鸣器 | 音量滑块 0~100、音调/DQ/AQ Hz、音调模式 |
| 设备 | 电源与背光 | 背光滑块、满/空/低压阈值、低压报警、休眠档 |
| 设备 | 2.4G 与蓝牙 | 通道/PA/重传次数/**重传间隔**/接收管道（步进器）；蓝牙开关/后缀/功率/间隔/自动连接 |
| 设备 | 开机音乐 | 开机播放开关 + 曲目序号步进器 |
| 系统 | 系统操作 | **网页登录密码**（改 4 位 hex 密码）、开机次数清零、重启、重新读取、退出登录、长按确认重启 |

- 密码数据模型：**4 位 uint8 十六进制**（8 个 hex 字符，如 `00010000`），默认 `00000000`，
  存 NVS `webcfg/pass`；进入网页需先输入密码（登录框只有「请输入密码」+ 输入框 + 登录）。
- 授权码（`smtp_pass`）**永不出现在 GET 响应与页面上**，只返回 `has_pass`。
- 修改 WiFi 热点表后立即 `wifi_link_ap_reload()`；其它 cfg 类修改写到 SD 后重启生效。

#### 4.9.2 HTTP API（均需登录，`GET /` 除外）

| 路由 | 方法 | 说明 |
|---|---|---|
| `/` | GET | 配置页 HTML（优先 SD，fallback 内置旧页） |
| `/api/login` | POST | `{"pass":"00010000"}` 校验 4 位 hex 密码，成功下发 `Set-Cookie: wcauth=<token>` |
| `/api/logout` | POST | 退出登录（清会话） |
| `/api/config` | GET | 全部配置 JSON（buzzer/backlight/bt_on/beep_on/boot_music_*/rf24/power/wifi/mqtt/mail/bt + `wifi_on`/`ap_ssid`/`ap_pass`/`ap_ip`/`boot_count`） |
| `/api/config` | POST | 按字段修改（可多块一起传），写 EEPROM/SD + setter |
| `/api/status` | GET | 只读状态（含 `net_mode`/`ip`/`sta_connected`/`temp_c`/`pitch`/`roll`/`yaw`/`attValid`） |
| `/api/wifi/scan` | POST | 扫描 AP 列表 `[{"ssid","rssi"}]`（同名去重取最强） |
| `/api/pushme/config` | GET/POST | 读/改 pushme.cfg（push_key/server/title/content/type） |
| `/api/pushme/test` | POST | 发送一条 PushMe 测试推送（内容留空=温度+姿态） |
| `/api/pass` | GET/POST | 读当前登录密码（4 字节 hex）/ 修改登录密码 |
| `/api/reboot` | POST | 重启 |

未登录访问 `/api/*` 返回 `401 {"ok":false,"need_login":true}`，网页检测到后弹出登录遮罩。
会话 token 在内存（重启失效）。

### 4.10 PushMe 推送（手机通知）

- 配置：SD `/sdcard/config/mqtt/pushme.cfg`（`push_key` = PushMe App 里获取的密钥，
  可随时换；`server` 默认 `https://push.i-i.me`；`title`；`content` 留空自动；
  `type` = text/data/markdown）。
- 发送：固件 HTTP POST 到 `server`（表单 `push_key&title&content&type`）。
- 触发方式：
  - 网页 MQTT → PushMe 页「发送测试」；
  - 遥控器 MQTT 页 **长按 L 右 1 秒** 发送测试推送；
  - `POST /api/pushme/test`。
- 内容为空时自动生成「温度 + 姿态」：
  `温度 22.2℃ / 俯仰 x / 横滚 x / 偏航 x`（从 `attitude_get()` 取 BMI160 数据）。
- 用法示例（curl 等价）：`curl -d "push_key=KEY&title=T&content=C&type=text" https://push.i-i.me`

---

## 5. 协议

### 5.1 UART0 控制协议（14 字节帧）

```
55 AA | MODE | arg | v1lo v1hi | v2lo v2hi | v3lo v3hi | v4lo v4hi | SUM | 0D
```
- 校验和 = 前 12 字节和的低 8 位；帧头/校验/帧尾错 → 静默丢弃。
- MODE：0=EXIT 1=ENTER 2=RUN 3=RESET 4=GOTO 5=SET 6=DUMP 7=QUERY 8=AUX
- RUN：arg=按键位图，v1..v4=左摇杆X/Y、右摇杆X/Y（0~100，中位 50）
- GOTO：arg=页面 ID，v1=item
- SET：arg=参数 ID，v1=值
- AUX：arg 低 4 位=顶部圆位图、高 4 位=拨杆位图，v1..v4 两旋钮 0~100（低字节）
- QUERY：arg=查询 ID（0 boot_count / 1 uptime_s / 2 reset_reason / 3 free_heap /
  4 min_free_heap / 5 rtc_time / 6 control_active / 7 sd_mounted）

完整说明（含 BLE 差异、示例、调试技巧）见 [UART控制协议.md](UART控制协议.md)。

### 5.2 BLE 遥控

- 设备名 `ESP_0xNN`（后缀来自 bt_remote.cfg）。
- GATTS 服务 0xFFE0 / 写 0xFFE1 / 日志通知 0xFFE2。
- 广播间隔 20~30ms，+9dBm 默认；`ble_rc_set_tx_power()` 改功率会停播→重播。
- 广播断线由 `ble_rc_ensure_adv()` 兜底重拉。
- 蓝牙总线：`hardware/ble_link/` 持有协议栈，`ble_rc` 做广播遥控，
  `ble_remote` 做 BLE 主机（扫描连对端）。

### 5.3 2.4G 遥控帧

12 字节：摇杆 4 + 旋钮 2 + 拨杆位 + 顶部按钮位 + CRC8；20 帧/秒发送，
对端 ACK 载荷回状态（见 `hardware/nrf_rc/`）。

### 5.4 MQTT

- broker 来自 `/sdcard/config/mqtt/mqtt.cfg`，选中的索引存 NVS。
- 连接后自动订阅 `topic_sub`，界面有状态卡片（连接状态 / broker 名 / host:port）。
- 协议：`esp_mqtt`（IDF），支持 tcp/ssl。

### 5.5 邮件（SMTP）

- `/sdcard/config/mail/mail.cfg` 配置；`mail_cfg_send()` 纯 socket 实现。
- 465 用 TLS + `esp_crt_bundle_attach`，25/587 明文。
- 每次成功发送写一份 `config/mail/sent/<时间>_<收件人>.txt`。

### 5.6 串口/蓝牙控制工具

`python_tools/串口遥控器控制.py` 子命令一览（端口省略自动找 CH340K；`--transport ble` 走蓝牙 GATT）：

```powershell
# 进入/退出控制模式
... enter / exit
# 直接进入界面（page 写数字或名字，见 §4.1 表）
... goto settings --json
... goto mqtt --json
... goto mail --json               # 邮件设置页（page 22）
... goto module_detail --item 10 --json
# 改参数 / 读参数 / 启用功能
... set tone 2000 --json           # 蜂鸣器频率 Hz 100~8000（别名 freq/hz/buzzer_hz）
... set tone_mode 1 --json         # 音调模式 0=数字量 1=模拟量（别名 dqaq_mode/buzzer_mode）
... set buzzer 1 --json            # 蜂鸣器总开关（旧，界面已改为音量）
... set volume 60 --json           # 音量 0~100（别名 buzzer_vol/vol）
... set backlight 80 --json
... set wifi 1 --json              # WiFi 开关
... query boot_count --json        # 读参数（QUERY id 0~7）
... query free_heap --json
... query sd_mounted --json
# 按键 / 摇杆 / 顶部圆 / 拨杆 / 旋钮
... press --keys r_down --hold 0.1
... run --joy-l 20 80 --joy-r 80 20 --duration 1
... aux --top t0 --levers l1 --knob-l 30 --knob-r 70 --duration 1
# 邮件
... mail-send --json               # 一键进邮件页 → 发送测试邮件，等结果
... mail-info --json               # 读邮件配置状态（enabled/host，不返回授权码）
# 其他
... reset --json                   # 重启；--home 回 HOME
... screenshot --json              # 截屏（约 9 秒）
... logs --seconds 3 --json        # 读串口日志
... detect / list / raw / seq / view / serve
```

压力测试：`python_tools\压力测试\run.py`（`--quick` 约 5 分钟，全套约 9 分钟，`--soak N` 连续压）。

---
## 6. 工程全貌（组件参考）

### 6.1 启动流程 main.c

```
app_main()
 1 logfile_install()          日志重定向（启动即生效）
 2 nvs_init_or_erase()        NVS 初始化（NVS_NO_FREE_PAGES 时擦除重建）
 3 gpio_init() adc_init() i2c_init() spi_init(SPI2_HOST)
 4 at24c02_init() → boot_count = at24c02_boot_count()  开机次数 +1
 5 power_mgmt_init()          读电压阈值；rtc_chg_load() 强制 RTC 充电=关
 6 calib_init()               摇杆/旋钮校准（EEPROM 0x30 起）
 7 buzzer_init()              蜂鸣器 LEDC
 8 sd3078_init() + 读时间设系统时钟 + 测电池电压
   （不充电：power_mgmt_rtc_charge_enabled() 恒 false）
 9 rtc_batt_init()            电池长期档案
10 usb_msc_start()            U 盘模式？→ 不装字库/WiFi/MQTT；普通模式挂 /sdcard
11 普通模式：font_init() logfile_begin() wifi_link_boot() mqtt_cfg_init() mail_cfg_load()
12 imu_attitude_start()       BMI160 + AHRS 100Hz 任务
13 pca9555_init()             按键扫描
14 tft_init() + tft_fb_init() + backlight_init()
15 ws2812_init()
16 ui_init()                  UI 状态机（内部创建 key_task + ui_task）
17 uart_ctrl_init()           UART0 控制协议 + 日志重定向
18 usb_detect_init()          VBUS 光耦检测
19 nrf24_init() + ui_apply_power_state()   开机外设全部断电待机
20 esp_ota_mark_app_valid_cancel_rollback()
21 主循环：BLE ensure_adv / 控制模式切换 RGB / 正常模式绿色呼吸灯 /
   SNTP 校时回写 SD3078 / alive 心跳（5 秒）
```

### 6.2 任务与定时器

| 任务/定时器 | 周期 | 职责 |
|---|---|---|
| `ui_task` (6144, prio 4) | 30ms（遥控页 10ms） | UI 状态机 + 绘制 + OT 推屏 |
| `key_task` (2048, prio 3) | 10ms | 读 PCA9555，8 键状态机，顶部圆/拨杆边沿，**全局音量提示音**（旋钮/摇杆段落） |
| `imu_attitude` (4096, prio 5) | 100Hz | BMI160 读数 + AHRS 解算 |
| `buzzer_melody` (3072, prio 3) | 按音符 | 曲谱播放（开机音乐） |
| `pca9555_keys` | 10ms | 备用按键扫描任务（wifi/校准用） |
| `geo_ip` (6144, prio 3) | 一次性 | WiFi 定位/城市名（默认 GEO_ENABLE=0 不跑） |
| `mail_send` (8192, prio 3) | 临时 | 界面“发送测试”时创建，跑阻塞 SMTP 后自删 |
| `s_beep_timer` (esp_timer) | 60ms 响/90ms 隔 | 按键提示音序列 |
| `ui_task` 每 5s | | 重发 ST7789 INVON 纠偏 |

### 6.3 组件清单（hardware/）

| 组件 | 主要接口 | 说明 |
|---|---|---|
| adc | `adc_init` `adc_read_raw` `adc_read_voltage_mv` `adc_read_battery_voltage` | 12-bit ADC1 7 路 + 电池分压 |
| i2c / gpio / spi | `i2c_init` / `gpio_init` / `spi_init` | 总线初始化（SPI2：MOSI11/SCK12/MISO13） |
| tft | `tft_init` `tft_fb_init` `tft_fb_flush` `tft_draw_*` `tft_show_string` `tft_draw_line…` | ST7789 驱动 + 170×320 帧缓存（PSRAM）+ 脏矩形推屏 |
| font | `font_init` `font_text_width` `font_draw_utf8` `font_suspend` `font_status` | SD 字库（cjk16/cjk24），LRU 块缓存+CRC |
| ui | `ui_init` `ui_apply_power_state` | 主状态机（约 1.2 万行，手绘界面） |
| pca9555 | `pca9555_read_inputs` `pca9555_write_port` | I/O 扩展：8 键 + 4 顶圆 + 4 拨杆 |
| at24c02 | `at24c02_read/write` `at24c02_boot_count` | EEPROM（见 §7） |
| sd3078 | `sd3078_read_time` `sd3078_set_time` `sd3078_enable_charge` `sd3078_disable_charge` `sd3078_read_vbat_mv` | RTC 芯片 |
| rtc_batt | `rtc_batt_init` `rtc_batt_tick` | 纽扣电池长期档案（EEPROM 0x10） |
| bmi160 / ahrs / attitude_pub | `bmi160_init` `ahrs_update` `attitude_publish/get` | IMU + Mahony 姿态 |
| nrf24 | `nrf24_init` `nrf24_set_*` `nrf24_power_on/off` | 2.4G 收发器（掉电模式默认关） |
| nrf_rc | `nrf_rc_begin` `nrf_rc_send` `nrf_rc_last_reply` `nrf_rc_stats` | 12 字节遥控帧 + ACK 载荷 |
| ble_link | `ble_link_init` `ble_link_ready` `ble_link_tx_power` `ble_link_set_role` | BLE 协议栈所有者 |
| ble_rc | `ble_rc_start` `ble_rc_set_tx_power` `ble_rc_stop` `ble_rc_ensure_adv` | 广播遥控（GATTS FFE0/FFE1/FFE2） |
| ble_remote | `ble_remote_start` `ble_remote_scan_count` `ble_remote_connect_dev` | BLE 主机（扫描连外设） |
| bt_remote_cfg | `bt_remote_cfg_load/save` `bt_remote_cfg_name` | 蓝牙参数（SD cfg + EEPROM 后缀） |
| wifi | `wifi_link_boot` `wifi_link_state` `wifi_link_connect_index` `wifi_link_clock_now` | WiFi STA + SNTP + 热点表 |
| mqtt_cfg | `mqtt_cfg_load` `mqtt_cfg_connect` `mqtt_cfg_state` `mqtt_cfg_publish` | MQTT（esp_mqtt） |
| mail_cfg | `mail_cfg_load` `mail_cfg_send` `mail_cfg_set_field` `mail_cfg_ready` | 邮件（纯 socket SMTP） |
| power_mgmt | `power_mgmt_init` `power_mgmt_set_*` `power_mgmt_rtc_charge_enabled` | 电源/电池/休眠/RTC 充电闸门 |
| backlight | `backlight_set_percent` `backlight_get_percent` | 背光 PWM（GPIO39） |
| ws2812 | `ws2812_set_all` `ws2812_refresh` | RGB 灯（GPIO48） |
| buzzer | `buzzer_on/off` `buzzer_set_freq` `buzzer_set_duty` `buzzer_set_volume/get_volume` `buzzer_melody_*` | 无源蜂鸣器 LEDC PWM（频率=音调，占空比=音量） |
| usb_msc | `usb_msc_start` `usb_msc_is_usb_visible` `usb_msc_set_pc_mode` `usb_msc_capacity_mb` | 虚拟 U 盘（TinyUSB MSC only） |
| usb_detect | `usb_detect_is_plugged` `usb_detect_raw` | VBUS 光耦检测 |
| sdcard | `sdcard_init_raw` `sdcard_mount_fatfs` | SDMMC 1-bit + FATFS |
| logfile | `logfile_begin` `logfile_poll` `logfile_clear_all` | 日志写 SD |
| fwupdate | `fwupdate_scan` `fwupdate_apply` `fwupdate_mark_done` | 固件升级（SD firmware/*.bin） |
| calib | `calib_init` `calib_value` `calib_save` | 摇杆/旋钮校准表（EEPROM 0x30） |
| uart_ctrl | `uart_ctrl_init` `uart_ctrl_take_command` `uart_ctrl_get_keys` `uart_ctrl_get_aux` | UART0 控制协议 + 日志重定向 |
| w25q64 | `w25q64_init/read/page_program/...` | 预留 SPI Flash 驱动（板上未贴） |
| web_cfg | `web_cfg_start` `web_cfg_set_mode` `web_cfg_get/set_net_mode` `web_cfg_pass_get/set` `web_cfg_get/set_ap_ip` `web_cfg_pushme_load/send` | 网页配置模式：AP/STA 热点 + HTTP server + 登录 + PushMe 推送（`web_cfg_page.c` 为内置兜底页，实际页面在 SD `config/web/index.html`） |

### 6.4 数据流（遥控页）

```
ADC 采样(BMI160/ADC) ─→ remote_read() ─→ remote_view_t
PCA9555 ─→ key_scan() ─→ s_key[] 单键事件
                │
                ├─→ nrf_rc_send()  (2.4G, 20Hz)
                ├─→ ble_remote_send() (BLE, 20Hz)
                └─→ 界面绘制 remote_draw() → tft 帧缓存 → tft_fb_flush()
```
上位机控制模式时：UART0 帧(ENTER/RUN/AUX) → `uart_ctrl` 解析 → 覆盖本地输入。

### 6.5 电源与休眠

- 正常模式：背光 4~100%，无操作超时（1/3/5/10 分/永久）→ 背光 10% 休眠；按键/摇杆/旋钮活动唤醒。
- 休眠中 2.4G 遥控页仍每 50ms 发一帧（对端不断控）。
- 控制模式 / U 盘 / 升级 / 校准页不休眠。
- RGB 灯：正常绿色呼吸（2s）；控制模式黄色常亮 + 消息闪黑；背光变化按比例缩放亮度。

---

## 7. 存储布局

### 7.1 EEPROM (AT24C02, I2C 0x50)

| 地址 | 内容 |
|---|---|
| 0x00 | 开机魔数（4B） |
| 0x04 | 开机次数（4B） |
| 0x08 | WiFi 魔数（2B）+ 0x0A 开关（1B） |
| 0x10 | 电池魔数 / 最新电压 / 初始电压 / 起始日（2B×4） |
| 0x18 | 2.4G 魔数 + 通道/功率/重传/间隔/管道（rf24 配置） |
| 0x20 | 开关块：魔数(2)+CRC(1)+背光(1)+蓝牙开关(1)+蜂鸣器(1)+频率代码(1)+开机音乐|模式(1) |
| 0x25 | 蜂鸣器（1B，历史独立字段，与 0x20 块并存） |
| 0x28 | 蓝牙后缀名（2B，magic 'B' + 后缀） |
| 0x30 | 校准块：魔数/版本/CRC + 4 组旋钮/摇杆 min/max/中位/死区（2B×4×4）+ 反向/交换（0x64~0x66） |
| 0x68 | 电源配置块（8B） |
| 0x70 | 续航校准（8B） |
| 0x78 | 放电会话（8B） |
| 0x80 | 充电魔数 + 校验 + RTC 充电（0x83） |
| 0x2A | host_en 开关（2B，magic 'H'） |

地址映射表在「设置 → 模块信息 → AT24C02」里可随时查看。

### 7.2 NVS 命名空间

| 命名空间 / key | 内容 |
|---|---|
| `mqtt_cfg` / `last_idx` | 上次选中的 MQTT broker 索引 |
| `usbdisk` / `pcmode` | U 盘模式标志 |
| `webcfg` / `mode` | 网页配置模式标志（1=下次开机进网页配置） |
| `webcfg` / `net_mode` | 网页配置联网方式：0=AP 热点，1=同网 STA |
| `webcfg` / `ap_pass` | AP 热点密码（默认 12345678） |
| `webcfg` / `ap_ip` | AP 网段 IP（默认 192.168.4.1） |
| `webcfg` / `pass` | **网页登录密码**：4 字节 blob（4 位 uint8 十六进制，默认 00000000） |
| `buzzer` / `dq_hz`,`aq_hz` | （已废弃）DQ/AQ 频率改存 EEPROM 0x88/0x90 |
| `wifi_*` 等 | WiFi 状态（框架内部） |

### 7.3 SD 卡

见 §3（config 按功能分文件夹，assets 字库/图标/音频，firmware 升级包）。

---

## 8. 设置页各参数（SET 参数 ID 全表）

| ID | 参数 | 范围 / 说明 |
|---|---|---|
| 0 | 蜂鸣器总开关 | 0/1；关时立即掐声、开机音乐不响 |
| 1 | 音调频率 | Hz 100~8000（直接数值，非档位） |
| 2 | 背光 | 4~100% |
| 3 | 开机音乐开关 | 0/1 |
| 4 | 开机曲目序号 | 0~N（自动打开开关） |
| 5 | WiFi 开关 | 0/1（存 EEPROM） |
| 6 | 2.4G 通道 | 0~124 |
| 7 | 2.4G PA 档 | 0~3（0/-6/-12/-18dBm） |
| 8 | 2.4G 重传次数 | 0~15 |
| 9 | 2.4G 重传间隔档 | 0~7（250~4000us） |
| 10 | 2.4G 接收管道掩码 | 1~0x3F |
| 11 | WS2812 预设 | 0 灭 1 红 2 绿 3 蓝 4 黄 5 白 |
| 12 | 电压上限 | 3800~4300 mV |
| 13 | 电压下限 | 3000~3800 mV |
| 14 | 低压报警 | 0/1 |
| 15 | 低压报警阈值 | 3000~3800 mV |
| 16 | 休眠挡 | 0~4（1/3/5/10 分/永久） |
| 17 | RTC 充电 | 强制关（CR1220 不可充，`RTC_CHG_ALLOW=0`） |
| 22 | 音调模式 | 0 数字量 / 1 模拟量 |
| 23 | 蜂鸣器音量 | 0~100%（映射占空比 0~128；0 静音） |

> 网页/串口还能改的值（不在 SET 表里）：`wifi_on`（EEPROM 0x08）、`ap_pass`
> （NVS webcfg/ap_pass）、`ap_ip`（NVS webcfg/ap_ip）、`boot_music_on/idx`
> （EEPROM 0x20）、`bt_on`（EEPROM 0x20 buf[4]）、`rf24.delay`、`reset_boot_count`。
> 网页登录密码 4 字节存 NVS `webcfg/pass`，通过 `GET/POST /api/pass` 或
> 设置→密码设置（屏幕）修改。

QUERY 查询 ID：0 boot_count / 1 uptime_s / 2 reset_reason / 3 free_heap /
4 min_free_heap / 5 rtc_time / 6 control_active / 7 sd_mounted。

---

## 9. 编译与烧录

```powershell
$env:IDF_PATH="$env:IDF_PATH"
. $env:IDF_PATH\export.ps1
idf.py build
idf.py -p COMx flash
```

- 目标：esp32s3；分区表 `partitions.csv`（app 3MB，其余 OTA 数据/psram）。
- 固件大小约 1.8MB，app 分区 3MB（约 43% 空闲）。

---

## 10. 诊断接口

### 10.1 串口（CH340K, COMx）

- 开机日志：`idf.py -p COMx monitor` 或串口助手 115200。
- 心跳：`alive #N | heap=... largest=... | sd=1 usb=0 | vbus_raw=0`（每 5 秒）。
- 查询：`串口遥控器控制.py query <name> --json`。

### 10.2 压力测试

```powershell
python_tools\压力测试\run.py              # 全套
python_tools\压力测试\run.py --quick      # 快速回归
python_tools\压力测试\run.py --soak 600   # 连续压测
```
日志在 `python_tools\压力测试\runs\<时间戳>\report.log`。

### 10.3 截屏

`串口遥控器控制.py screenshot`（约 9 秒/张，108KB 像素流）。

### 10.4 量产/固件升级

把 `.bin` 放进 SD 卡 `firmware/`，开机提示 L 上 升级 / L 下 跳过。

---

## 11. 关键约定与已知事项

- **ui.c 编辑铁律**：绝不要在 Python 里对同一句柄“写后读”（会把 1.2MB 的 ui.c 清空）；
  用 `edit` 工具或原子替换。
- **内部 RAM 紧张**：SPI max_transfer_sz=4096，帧缓存/字库/图标都在 PSRAM；
  TFT 传输带 `SPI_TRANS_DMA_USE_PSRAM`。
- **帧缓存截屏会返回缓存帧**：页面没重建时连续截图 SHA256 相同；排查前先 HOME→目标页。
- **Ch340 每次开串口会触发 DTR/RTS**（自动下载电路），工具已设 dtr=False, rts=False。
- **蓝牙开关以 EEPROM 为准**；压测可能把它关掉（正常现象）。
- **电池充电误开**：已通过 `RTC_CHG_ALLOW=0` 硬闸门禁止（CR1220 不可充）。
- **ws2812 灯**：正常模式纯绿色呼吸（2 秒一轮）；控制模式黄色常亮 + 消息闪烁。
- **掉电行为**：配置存 EEPROM（AT24C02 0x20 块、0x88/0x90 蜂鸣器扩展页、校准 0x30 等）与 NVS；SD 卡可手改。
- **网页配置模式的互斥**：`webcfg/mode` 与 `usbdisk/pcmode` 不能同时为 1；从任一模式退出都写 0 + 重启。
- **网页登录密码**：4 位 uint8 十六进制（默认 00 00 00 00），存 NVS `webcfg/pass`；
  进「设置→密码设置」输入正确才能进修改页；网页端 `GET /` 只显示登录框。
- **AP IP 修改**：`webcfg/ap_ip` 只在 AP 模式下生效（STA 模式用 DHCP 拿到的 IP）。
- **PushMe**：`config/mqtt/pushme.cfg` 的 push_key 可随时换；content 留空=自动发温度+姿态；
  发送走 HTTP（TLS），需要 WiFi 已连接。
- **网页页面**：优先读 SD `config/web/index.html`，删了会回退固件内置旧页（无 UI Moments）。

---

## 12. 工具链速查

| 工具 | 用途 |
|---|---|
| `python_tools/串口遥控器控制.py` | 串口/BLE 控制：goto/press/run/aux/set/query/screenshot |
| `python_tools/压力测试/run.py` | 全页面/全功能压测 |
| `python_tools/压力测试/note.py` | 往压测报告追加说明 |
| `python_tools/生成字库.py` | TTF → `.fnt` |
| `python_tools/生成曲谱库.py` / 歌曲转蜂鸣器.py | MIDI/RTTTL → 蜂鸣器曲谱 |
| `G:/assets/icons/生成图标.py`（原 will_SD） | 图标 .png → .img |

---

## 13. 使用许可（License）

本项目仅供**个人学习、研究与 DIY 交流**使用。未经作者书面许可，**不得用于任何商业用途**——包括但不限于整机售卖、套件销售、付费教程、商业定制以及嵌入商业产品。

在遵守以下条件的前提下，你可以自由下载、修改和分享：

- **署名**：转载、二次开发或发布衍生作品时，请注明原作者与本仓库地址，并保留 README 顶部的原 UP 主致谢与原视频链接。
- **非商业**：不得将本项目（含修改版）用于任何盈利性目的；确需商用请先联系作者获得授权。
- **相同方式共享**：衍生作品需沿用与本许可一致的条款（署名 + 非商业）。
- **不提供担保**：本项目按"现状"提供，作者不对使用过程中产生的硬件损坏、数据丢失、电池或射频相关的安全问题及其它任何损失承担责任。锂电池、2.4G 射频、焊接与供电改造请自行评估风险并遵守当地法规。

如需商业授权、批量定制或技术合作，请通过仓库 Issue 联系作者。

完整条款见 [LICENSE](LICENSE)。
