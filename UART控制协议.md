# UART0 上位机控制协议

本文说明如何通过板上 CH340K 的串口控制这台 ESP32-S3 遥控器。协议是固定长度
的二进制帧，电脑发命令，遥控器按需回日志/查询结果/截屏数据。

## 1. 物理层和分工

遥控器的 UART0 使用 GPIO43（TX）和 GPIO44（RX），波特率固定 115200、8 数据位、
无校验、1 停止位（8N1）。板载 CH340K 把这两根线接到 USB，所以电脑只需要一根
USB 线就能同时看日志和发命令。

固件里 `CONFIG_ESP_CONSOLE_NONE=y`，没有安装 IDF 自带的控制台驱动，UART0 完全由
`hardware/uart_ctrl` 接管：

- 发送方向：所有 `ESP_LOG` 输出都会被 `esp_log_set_vprintf()` 转到这个口，
  先经过 2KB 环形缓冲，写日志不会阻塞业务任务。
- 接收方向：一个独立的 RX 任务逐字节找 `0x55 0xAA` 帧头，校验通过后把命令
  交给 UI 任务执行。
- 原生 USB（GPIO19/20）不参与日志和协议，只在 U 盘模式枚举成 MSC。

调试时把串口助手或 `idf.py -p COM<CH340> monitor` 打开即可。板子复位后 CH340
不会掉线，日志和命令可以一直挂着。

## 2. 帧格式

所有命令帧都是固定的 14 字节：

- 第 0 字节固定 `0x55`，第 1 字节固定 `0xAA`，作为帧头。
- 第 2 字节是 MODE，决定这一帧要做什么。
- 第 3 字节是 arg。不同 MODE 含义不同：RUN 时是 8 个按键的位图，GOTO 时是页面
  ID，SET 时是参数 ID，RESET 时是复位类型，QUERY 时是查询 ID。
- 第 4~5 字节是 value1，小端 uint16。RUN 模式下它是左摇杆 X；GOTO/SET 的数值
  也放在这里；其它模式填 0 或 50 都行。
- 第 6~7 字节是 value2，RUN 模式下是左摇杆 Y。
- 第 8~9 字节是 value3，RUN 模式下是右摇杆 X。
- 第 10~11 字节是 value4，RUN 模式下是右摇杆 Y。
- 第 12 字节是校验和，等于前 12 个字节逐字节相加后的低 8 位。
- 第 13 字节固定 `0x0D`（回车），作为帧尾。

帧头、校验和或帧尾任意一项不对，固件会静默丢弃整帧，不会回错误包。所以上位机
要自己保证帧格式正确。摇杆数值是 0~100 的整数百分比，中位是 50（`0x32`）。

## 3. MODE 逐个说明

### MODE=0x00：EXIT（退出控制）

不需要先 ENTER。收到后立即退出上位机控制模式：清空电脑注入的按键、摇杆、
顶部圆、拨杆、旋钮状态，恢复本地 8 键、4 摇杆、顶部圆、拨杆、旋钮。
RGB 灯从黄色变回彩虹色循环（亮度跟随屏幕背光）。
遥控器不会重启，页面也不会切换。

### MODE=0x01：ENTER（进入控制）

不需要额外条件。收到后进入控制模式，但**不会复位 ESP**。从这一帧开始：

- 本地 8 个实体键被电脑的 KEY_BYTE 完全覆盖。
- 本地 4 个摇杆被电脑的四个摇杆值完全覆盖。
- 顶部 4 个圆、4 个拨杆、2 个旋钮由 MODE=0x08（AUX）提供；
  本次会话还没收到过 AUX 帧时它们回中立值，界面也不响应本地硬件。
- RGB 灯变成黄色常亮。**只有从普通模式切入时闪一下**；已经是控制模式时重复发 ENTER 不会闪，方便工具把 ENTER 当会话心跳。

工具在打开串口前会先把 DTR/RTS 置为 False，避免 CH340 的自动下载电路触发复位。
所以正常 `enter` 之后板子会一直保持在控制模式，后续命令不会把它重启。

### MODE=0x02：RUN（持续控制）

必须在已经收到 ENTER 之后才生效；没 ENTER 之前收到 RUN 会直接丢弃。
它只更新按键和四个摇杆，不改变页面、不重启。建议电脑每 50ms 发一帧。

KEY_BYTE 的 bit0~bit3 依次是左十字的上、下、左、右，bit4~bit7 依次是右十字的
上、下、左、右。某位为 1 表示该键按下，为 0 表示松开。摇杆值用 0~100，
中位 50。

**RUN 是 20Hz 连续帧，不触发 RGB 闪烁**（否则黄灯会一直抖）；
GOTO / SET 这类一次性消息才会让黄灯灭一下。

### MODE=0x08：AUX（顶部圆 / 拨杆 / 旋钮）

必须在已经收到 ENTER 之后才生效。和 RUN 一样是持续帧，建议和 RUN 一帧一发
（各 50ms），或者把两组状态拼在一起每 50ms 发两帧。

| 字节 | 内容 |
|------|------|
| 3 | bit0~bit3 = 顶部 4 个圆按下（1=按下）；bit4~bit7 = 4 个拨杆向上（1=向上，0=向下） |
| 4~5 | 左旋钮 0~100（小端 uint16） |
| 6~7 | 右旋钮 0~100 |
| 8~11 | 保留，填 0 |
| 12 | 校验和 |
| 13 | 0x0D |

拨杆是二段开关，没有中位；旋钮中位 50。收到 AUX 之前，固件对这 10 个输入
一律用中立值（顶部不按、拨杆向下、旋钮 50）。EXIT 或重启后清空。

控制模式没有自动超时。电脑异常断开后，要么主动发 EXIT，要么重启遥控器，
否则它会一直停留在控制模式。

### MODE=0x03：RESET（复位）

需要已经 ENTER。arg（第 3 字节）为 0 时调用 `esp_restart()` 重启整机；
为 1 时只回 HOME 页面，不重启。重启会丢失控制模式；回 HOME 会保持控制模式。

### MODE=0x04：GOTO（跳转页面）

需要已经 ENTER。第 3 字节是页面 ID，第 4~5 字节是 item。绝大多数页面忽略 item；
只有“模块详情”用 item 指定模块序号。完整页面列表见第 4 节。

### MODE=0x05：SET（修改参数）

需要已经 ENTER。第 3 字节是参数 ID，第 4~5 字节是要设置的值（小端 uint16）。
固件会先做范围检查，越界通常会被夹到合法范围；未知 ID 会打一条警告日志后忽略。
参数列表和取值范围见第 5 节。

### MODE=0x06：DUMP（截屏）

不需要 ENTER，也不会改变页面。固件先复制一份当前帧缓存（170×320×2 = 108800
字节），然后按下面的顺序发送：

1. 一行 ASCII 头：`SCREENSHOT 170 320 108800 path=/sdcard/screenshots/xxx.bmp\r\n`
2. 108800 字节原始像素，RGB565、小端、行优先、左上角为 (0,0)。
3. `\r\nSCREENSHOT_DONE\r\n`

115200 波特率下大约需要 9.4 秒。同一张图会同时写成 24 位 BMP 存到 SD 卡，
路径就是头里的 `path=`。帧缓存不可用时会回 `SCREENSHOT_FAIL no_fb`。
截屏期间固件暂停所有日志，避免心跳文本插进像素流导致 PC 端图片整体错位；
写头之前会先等发送缓冲排空。

### MODE=0x07：QUERY（查询）

不需要 ENTER，不改变页面，不改变控制状态，也不会重启。第 3 字节是查询 ID，
固件回一行文本 `QUERY 名称=值\r\n`。查询 ID 见第 6 节。

未知 MODE 会打一条 `未知 MODE=0xNN，忽略` 的日志并丢弃。

## 4. GOTO 页面 ID

页面 ID 是固定的，按功能分组如下。

**启动器**

- 0：HOME 启动器。一屏一个大图标，7 页循环。

**遥控类页面**

- 1：NRF 2.4G 遥控界面。显示摇杆、拨杆、按键、电量，进入时给 nRF24 上电。
- 15：蓝牙遥控方式选择页（自主选择 / 蓝牙鼠标入口）。
- 16：已删除（自主广播页移除；蓝牙开关打开时开机常驻 GATTS 广播，GOTO 16 会被忽略）。
- 17：蓝牙扫描列表（本机作为 GATTC 主机扫描外部 BLE 串口模块）。
- 18：已删除（蓝牙鼠标页已移除，仅保留方式选择页里的入口；GOTO 18 会被忽略）。
- 19：上位机诊断页。保留的参数显示，BLE 上位机功能已移除。

**设置类页面**

- 2：设置菜单列表。
- 3：2.4G 设置页（通道、PA 功率、重传次数、重传间隔、接收管道、一键重置）。
- 4：蓝牙遥控设置页（名称、发射功率、连接间隔、自动连接、清除配对）。
- 5：WIFI 页（开关、SD 卡热点表、连接状态）。
- 6：摇杆旋钮校准页。
- 7：蜂鸣器设置页（开关、数字频率音调、DQ 数字量、AQ 模拟量）。
- 8：开机音乐页（曲目选择）。
- 14：USB DISK 页。
- 21：电源管理页（电压上下限、低压报警、亮度、休眠、续航、本次开机时间）。
- 22：邮件设置页（开关、授权码状态、发送测试、返回；其余项在 SD 卡 mail.cfg）。
- 23：网页配置说明页（联网方式 热点AP / 同网STA，R 上下/左右切换，L 上进入网页配置模式；
  L 下 返回设置）。网页配置模式下 GOTO 23 也跳到该页（不会重启）。

**信息/工具类页面**

- 9：关于页（网盘二维码）。
- 10：模块信息列表。
- 11：模块详情。item 指定模块序号：
  - 0 BMI160
  - 1 AT24C02（特殊：直接打开地址分配表，不是普通 key/value 行）
  - 2 SD3078
  - 3 PCA9555
  - 4 nRF24L01+
  - 5 WiFi
  - 6 BLE 蓝牙
  - 7 SD 卡
  - 8 TFT 背光
  - 9 WS2812 RGB
  - 10 系统信息
- 12：SD 卡文件浏览器。
- 13：姿态角页（BMI160 + Mahony）。
- 20：MQTT 页（broker 列表与连接状态）。

## 5. SET 参数 ID

所有值都是小端 uint16。下面按 ID 说明。

- 0：蜂鸣器总开关。0 关、1 开。关的时候会立即掐掉正在响的声音，关着时开机音乐也不响。
- 1：蜂鸣器音调频率。直接写 Hz（100~8000），不再是 0~4 档位。
- 2：屏幕背光。4~100（百分比）。驱动层下限是 4%，0 也会按 4% 处理。
- 3：开机音乐开关。0 关、1 开。
- 4：开机曲目序号。0~N，设置后会自动打开开机音乐开关。
- 5：WiFi 开关。0 关、1 开。开关状态存 EEPROM。
- 6：2.4G 射频通道。0~124。
- 7：2.4G 发射功率档。0~3，分别对应 0dBm、-6dBm、-12dBm、-18dBm。
- 8：2.4G 重传次数。0~15。
- 9：2.4G 重传间隔档。0~7，分别对应 250、500、750、1000、1500、2000、3000、4000 微秒。
- 10：2.4G 接收管道掩码。1~0x3F，每一位对应 Pipe0~Pipe5。
- 11：WS2812 RGB 预设。0 灭、1 红、2 绿、3 蓝、4 黄、5 白。
- 22：音调模式。0 = 数字量（DQ/AQ 固定频率），1 = 模拟量（按输入档位连续变调）。
- 23：蜂鸣器音量。0~100（百分比，映射到 PWM 占空比 0~128）；0 = 静音，长按连发界面同理。
- 12：电压上限。mV，3800~4300。高于它时电量按 100% 显示，同时也是电量条的满格参考。
- 13：电压下限。mV，3000~3800。电量条的 0% 参考。
- 14：低压报警开关。0 关、1 开。开启后未充电且低于阈值时每 60 秒三声提示音。
- 15：低压报警阈值。mV，3000~3800。
- 16：休眠挡位。0~4，分别对应 1 分钟、3 分钟、5 分钟、10 分钟、永久不休眠。
- 17：SD3078 纽扣电池充电开关。默认 0；本版 `RTC_CHG_ALLOW=0` 硬闸门强制关闭，0/1 都会被拒并打警告。
  开启时立即写 SD3078 的 18H 打开内部充电；关闭时写 18H=0x00。
  CR1220 是不可充纽扣电池，只有换成可充电池或明确需要时才打开。

> 说明：密码设置、网页配置相关的设置在屏幕「设置 → 密码设置 / 网页配置」或网页端
> `POST /api/config` 里改，不走 UART SET：
> - 网页登录密码：4 位 uint8 十六进制（NVS `webcfg/pass`），屏幕 GUI：设置→密码设置→修改密码，
>   网页：系统页「网页登录密码」/`POST /api/pass`；默认 `00000000`。
> - 网页配置模式：设置→网页配置→L 上 进入（写 NVS `webcfg/mode=1` 重启），长按 L 下 3 秒退出。
> - AP 热点密码/IP：`webcfg/ap_pass` / `webcfg/ap_ip`（网页 WiFi 页或 `/api/config`）。

## 6. QUERY 查询 ID

发送 MODE=0x07、第 3 字节为下面的 ID，遥控器回一行 `QUERY 名称=值`。
不需要 ENTER，不改变页面、控制状态，也不会重启。

- 0 `boot_count`：AT24C02 里累计的开机次数，每次复位 +1。
- 1 `uptime_s`：本次开机运行的秒数。
- 2 `reset_reason`：上次复位原因，可能是 `poweron`、`sw`、`panic`、`task_wdt`、
  `wdt`、`brownout`、`usb` 等。
- 3 `free_heap`：当前空闲堆字节数。
- 4 `min_free_heap`：历史最小空闲堆字节数。
- 5 `rtc_time`：`YYYY-MM-DD HH:MM:SS`，RTC 无效时回 `invalid`。
- 6 `control_active`：0 或 1，当前是否处于上位机控制模式。
- 7 `sd_mounted`：0 或 1，`/sdcard` 是否挂载。

判断“板子是不是又重启了”时，连续查两次 `boot_count`：值不变说明期间没有复位；
再结合 `reset_reason` 区分上电、软件重启、崩溃、看门狗。正常的查询、跳页、
截屏都不应该让开机次数增加。

## 7. 上行日志和命令回执

遥控器 → 电脑有三类数据：普通日志、QUERY 应答、截屏像素流。

普通日志是 UTF-8 文本行，以 `\r\n` 结尾，格式为 `级别 (毫秒) TAG: 内容`。
级别是 `I`、`W`、`E`，部分日志带 ANSI 颜色。日志随时可能出现，PC 端必须按行
解析，不能按固定偏移读取。只有截屏传输期间固件会暂停日志。

每 5 秒会有一条心跳：

```
I (12345) MAIN: alive #12 | heap=8371455 largest=8126464 sd=1 usb=0
```

启动完成的标志是：

```
I (...) UART_CTRL: uart_ctrl init OK (RX on GPIO44)
```

以 `ESP-ROM:` 开头的行表示板子刚复位。工具可以用这一行判断“板子已就绪”。

命令回执不是独立的数据包，只是普通日志行。常见对应关系：

- 发 ENTER 后：`UART_CTRL: 上位机请求进入控制模式`，接着
  `MAIN: 控制模式：RGB 黄色常亮 + 消息闪烁`。
- 发 EXIT 后：`UART_CTRL: 上位机请求退出控制模式`，接着
  `MAIN: 正常模式：RGB 彩虹循环（亮度跟随屏幕）`。
- 发 RUN 后：没有回执，只更新输入状态。
- 发 RESET 回 HOME：`UART_CTRL: 上位机请求复位到 HOME`。
- 发 RESET 重启：`UART_CTRL: 上位机请求重启 ESP`，随后是启动日志。
- 发 GOTO：`UART_CTRL: 上位机跳转：页面=N item=M`，接着
  `UI: 上位机跳转页面：page=N item=M`。
- 发 SET：`UART_CTRL: 上位机修改参数：id=N value=V`，接着
  `UI: 上位机修改参数：id=N value=V`。
- 发 DUMP：`UART_CTRL: 上位机请求截屏`，然后进入像素流。
- 未知 MODE：`UART_CTRL: 未知 MODE=0xNN，忽略`。

QUERY 应答是一行 `QUERY 名称=值`，例如：

```
QUERY boot_count=32
QUERY reset_reason=poweron
QUERY rtc_time=2026-12-05 01:23:45
QUERY sd_mounted=1
```

名称和值之间用第一个 `=` 分隔，值里可以带空格（比如时间）。
未知查询 ID 回 `QUERY error=unknown_id_9`。应答可能和普通日志穿插，
PC 端逐行找以 `QUERY ` 开头的行即可。

## 8. 控制模式和休眠的关系

遥控器无操作超时后会进入休眠：背光降到 10%，但页面逻辑停止，按 R/L 两侧任意
一个实体键唤醒。休眠期间：

- 上位机发来的任何命令都会先唤醒屏幕，再正常执行。所以 PC 端不会看到“死机”。
- 正在上位机控制（ENTER 后未 EXIT）时不会自动休眠。
- 2.4G 遥控页在休眠时仍每 50ms 发一帧，对端不会失联。

## 9. 典型交互示例（HEX）

下面每一帧都是 14 字节，校验和已经算好。

进入控制：

```
55 AA 01 00 32 00 32 00 32 00 32 00 C8 0D
```

按住 R_RIGHT（bit7），四个摇杆都回中 50：

```
55 AA 02 80 32 00 32 00 32 00 32 00 49 0D
```

松开（同一帧把 KEY_BYTE 清零）：

```
55 AA 02 00 32 00 32 00 32 00 32 00 C9 0D
```

查询开机次数：

```
55 AA 07 00 00 00 00 00 00 00 00 00 06 0D
```

跳到模块详情（page=11，item=0，BMI160）：

```
55 AA 04 0B 00 00 00 00 00 00 00 00 0E 0D
```

把背光设为 80：

```
55 AA 05 02 50 00 00 00 00 00 00 00 56 0D
```

退出控制：

```
55 AA 00 00 32 00 32 00 32 00 32 00 C7 0D
```

校验和算法：前 12 字节相加取低 8 位；最后一字节固定 `0x0D`。
GOTO、SET、QUERY、DUMP 的 value 字段填 0 也可以，只要校验和正确。

## 10. PC 工具和 HTTP API

项目自带 `python_tools/串口遥控器控制.py`，虚拟环境在 `.venv/`。常用命令：

```bash
# 省略 --port 时自动找 CH340K
python python_tools/串口遥控器控制.py detect --json
python python_tools/串口遥控器控制.py enter
python python_tools/串口遥控器控制.py exit

# 跳页 / 改参数 / 复位
python python_tools/串口遥控器控制.py goto settings --json
python python_tools/串口遥控器控制.py goto module_detail --item 1 --json
python python_tools/串口遥控器控制.py set tone 4 --json
python python_tools/串口遥控器控制.py set backlight 50 --json
python python_tools/串口遥控器控制.py set rf24_ch 80 --json
python python_tools/串口遥控器控制.py reset --home --json
python python_tools/串口遥控器控制.py reset --json

# 按一下 / 持续控制
python python_tools/串口遥控器控制.py press --keys R_right --hold 0.15 --json
python python_tools/串口遥控器控制.py run --keys L_up --joy-l 20 80 --duration 5 --json

# 查询 / 日志 / 截屏
python python_tools/串口遥控器控制.py query boot_count --json
python python_tools/串口遥控器控制.py query reset_reason --json
python python_tools/串口遥控器控制.py logs --seconds 3 --json
python python_tools/串口遥控器控制.py screenshot
python python_tools/串口遥控器控制.py view
```

工具打开串口时会把 DTR/RTS 置 False，不会触发自动下载；`press`/`seq` 默认
ENTER → RUN → EXIT，也支持 `--stay` 保持控制模式。

工具还带一个 HTTP Server 模式，方便 AI 或其它程序用 curl 调用：

```bash
python python_tools/串口遥控器控制.py serve COMx --host 127.0.0.1 --http-port 8765
```

常用接口：

- `GET /api/status` 查询当前状态。
- `POST /api/enter`、`POST /api/exit` 进入/退出控制。
- `POST /api/run` 持续控制，JSON 可带 `keys`、`lx`、`ly`、`rx`、`ry`、`duration`、`interval`。
- `POST /api/press` 按一下，可带 `keys`、`hold`、`gap`、`stay`。
- `POST /api/seq` 执行序列。
- `POST /api/goto` 跳页，字段 `page`、`item`。
- `POST /api/set` 改参数，字段 `param`、`value`。
- `POST /api/reset` 复位，`home=true` 只回 HOME。
- `POST /api/raw` 发送原始十六进制帧。

## 11. 固件实现和注意事项

- `uart_ctrl.c` 的 RX 任务只负责找帧、校验、解析；GOTO/SET 通过 `portMUX`
  保护的单槽命令交给 UI 任务，在 `ui_frame()` 开头消费，不在串口任务里直接碰
  TFT 或页面状态。
- RESET 重启直接 `esp_restart()`；RESET 回 HOME 会转成一条 GOTO 0 命令。
- 进入控制不会复位 ESP。工具打开串口时先 `dtr=False/rts=False` 再 open，
  避免 CH340 自动下载电路复位。
- 截屏前先在任务里 `memcpy` 一份 108.8KB 快照，再慢慢发 UART，避免 9 秒传输
  过程中 UI 每秒重绘造成缺字或重影；UI 重绘前后用 `uart_ctrl_set_ui_busy()`
  标记，截屏会等这一帧画完再拷快照。
- 截屏期间日志被丢弃；写 `SCREENSHOT` 头之前先 `uart_wait_tx_done()`。
- 截屏任务栈 8KB（原 3KB 会在 fopen/fwrite BMP 时溢出重启）；截屏过程不碰 TFT/SPI。
- 模块详情页里有些行按 `L_UP` 是动作而不是改值：
  - SD3078 的「更换电池?」：弹三选项对话框（取消 / 不同电池 / 相同电池）。
  - SD3078 的「充电」：弹二次确认框（取消 / 确认），确认后开关 RTC 充电并持久化。
  - AT24C02 进入的是地址分配表，R上/R下 滚动，L下 返回列表。

## 12. BLE 蓝牙传输层（FW67+）

本协议不只走 UART0。固件在 BLE GATT 服务 0xFFE0 上暴露了两个特征，**帧格式和命令集与 UART 完全相同**，只是物理层换成了 BLE：

| UUID | 类型 | 方向 | 用途 |
|:----:|:----:|:----:|------|
| 0xFFE1 | Write Without Response | PC → 遥控器 | 发送 14 字节命令帧 |
| 0xFFE2 | Notify（只读） | 遥控器 → PC | 推送日志和 QUERY 应答 |

遥控器开机后若同时满足以下两个条件，会自动启动 BLE 广播：

- bt_on = 1（蓝牙总开关，蓝牙设置页第一项，EEPROM 0x20 buf[4]）
- host_en 已废弃（FW72 删除「上位机连接」开关；蓝牙开关打开即常驻广播）

两个开关都存 EEPROM，掉电不丢。广播名固定前缀 `ESP_0x`，后缀是蓝牙设置里的「名称」字节（0x01~0xFF），完整名形如 `ESP_0xFF`。

**跳过自动广播的情况**（任一）：

1. USB MSC U 盘模式（usb_msc_is_usb_visible()）
2. SD 卡有待升级固件（fw_prompt() == true）

此外，GATTS 广播不再跟页面绑定：蓝牙开关打开后开机即常驻广播，任何页面切换都不会停止；只有关闭蓝牙开关、或进入「自主选择」（GATTC 中心模式）时会暂停，离开后自动恢复。

### PC 端 BLE 连接示例（bleak 3.x）

`python
import asyncio, bleak

async def connect_and_send():
    devs = await bleak.BleakScanner.discover(timeout=8, return_adv=True)
    target = None
    for d, a in devs.values():
        nm = a.local_name or d.name or ''
        if nm.startswith('ESP_'):
            target = d
            break

    async with bleak.BleakClient(target.address) as client:
        log_queue = asyncio.Queue()
        def on_log(sender, data):
            log_queue.put(bytes(data))
        await client.start_notify('0000FFE2-0000-1000-8000-00805F9B34FB', on_log)

        frame = build_frame('QUERY', arg='uptime_s')  # 14 bytes
        await client.write_gatt_char('0000FFE1-0000-1000-8000-00805F9B34FB', frame, response=False)

        await asyncio.sleep(2)
        while not log_queue.empty():
            print(log_queue.get().decode('utf-8', 'replace'))
`

### BLE vs UART 行为差异

1. **每次 CLI 调用复用一条连接**：PC 脚本的 BleTransport 在第一次 send 时扫描/连接一次，之后的 ENTER/RUN/EXIT 都复用同一条 BLE 连接；`run`/`seq`/`press` 因此能按 50ms 间隔连续写 FFE1（实测约 19~20 帧/秒），不会每帧重连。命令结束后统一断开，断开时固件会自动恢复广播。
2. **无锁状态机**：固件侧 uart_ctrl 的帧状态机是 portMUX 保护的独立状态机，不会因为 BLE 断开重连而残留脏数据。
3. **截屏不支持 BLE**：108KB 像素流经 BLE 发送太慢，脚本 BLE 模式下 screenshot 命令自动拒绝。
4. **MTU 自动协商**：固件初始 MTU=23，协商后按 MTU-3 分片（单 chunk 上限 244 字节；实际 MTU 由对端决定，串口日志会打 `MTU 协商为 N`）。
5. **日志双通道**：BLE 通知和 UART TX 同时工作，uc_log_vprintf() 发 UART 的同时回调 log_sink。
6. **ENTER 状态跨连接保持**：单独执行 enter 后断开，固件仍停在控制模式；下次连接直接发 RUN 有效，发 EXIT 才恢复本地按键。
7. **断开安全（FW70）**：PC 断开时固件先清连接状态再打日志，日志 sink 有防重入；不会再出现 BTU_TASK 栈溢出 panic。

### FW70 纯 BLE 实测

Windows 11 + 遥控器广播 `ESP_0xFF`，全程 `--transport ble`：

- `detect` / `query boot_count|sd_mounted|control_active|reset_reason|uptime_s` 正常；
- `enter` → `control_active=1`，`exit` → `0`；
- `run --duration 1 --interval 0.05` → 19 帧（约 19Hz）；
- `press --hold 0.15` → 设备端 enter→exit 约 240ms；
- `set backlight 60/80` 立即生效并写 EEPROM；
- `goto settings|home|buzzer` 正常，page=7 日志为
  `进入 蜂鸣器设置：开关=1 音调=3(4500Hz)`；
- `logs --seconds 2` 能从 FFE2 收到实时日志；
- 连续 10+ 次连接/断开无重启。

### 调试技巧

- BLE 没广播：先查蓝牙设置页「蓝牙开关」是否为开；开启后开机即常驻广播
- 再查 SD 卡根目录是否有 .bin 固件（触发 fw_prompt）
- 再查 USB 是否枚举为 MSC（磁盘模式不广播）
- 广播被停只有两种情况：关闭蓝牙开关、或进入「自主选择」中心模式；离开中心模式会自动恢复。主循环每 50ms 还有一次 `ble_rc_ensure_adv()` 兜底
