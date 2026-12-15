#!/usr/bin/env python3
"""
串口遥控器控制.py —— 通过 UART0 协议控制 ESP32-S3 遥控器

协议帧（14 字节，小端）：
  0: 0x55  帧头1
  1: 0xAA  帧头2
  2: MODE  0=退出  1=进入 
   2=控制中  3=复位  4=跳转页面  5=修改参数
           6=截屏  7=查询参数（回 "QUERY 名称=值"）
  3: KEY_BYTE  bit0=L_up bit1=L_down bit2=L_left bit3=L_right
               bit4=R_up bit5=R_down bit6=R_left bit7=R_right
  4-5: LX  uint16 LE 0~100
  6-7: LY
  8-9: RX
 10-11: RY
 12: CHECKSUM 前 12 字节累加和低 8 位
 13: 0x0D 帧尾

控制语义（固件侧）：
  - 只有 MODE=1 ENTER 才进入控制模式；没进入时 MODE=2 直接丢弃
  - 控制中：本地 8 键、4 摇杆、顶部圆、拨杆、旋钮全部失效；
    8 键和 4 摇杆由 PC 帧提供，顶部/拨杆/旋钮固定中立
  - MODE=0 EXIT 或遥控器断电重启恢复本地控制；没有自动超时

调试会话（推荐）：
  - 一条命令自动发 ENTER 进入调试模式，但**默认不再自动 EXIT**；
    连续调试时遥控器一直保持黄灯常亮，不会每条命令闪一下。
  - 全部做完后执行 `exit` 退出调试模式（或给命令加 --exit）。
  - 固件侧 RUN 连续帧也不闪灯了，只有 ENTER 切入和 GOTO/SET 等消息闪一下。

AI 友好用法（端口省略时自动找 CH340）：
  python 串口遥控器控制.py detect
  python 串口遥控器控制.py press  --keys R_right --hold 0.15 --json
  python 串口遥控器控制.py run    --keys L_up --joy-l 20 80 --duration 2 --json
  python 串口遥控器控制.py aux    --top t0 t2 --levers l1 --knob-l 20 --knob-r 80 --duration 2 --json
  python 串口遥控器控制.py seq --file steps.json --json
  python 串口遥控器控制.py enter
  python 串口遥控器控制.py exit
  python 串口遥控器控制.py goto settings --json
  python 串口遥控器控制.py goto mqtt --json
  python 串口遥控器控制.py goto module_detail --item 10 --json
  python 串口遥控器控制.py set tone 4 --json
  python 串口遥控器控制.py reset --home --json
  python 串口遥控器控制.py reset --json
  python 串口遥控器控制.py screenshot --json
  python 串口遥控器控制.py query boot_count --json
  python 串口遥控器控制.py query reset_reason --json
  python 串口遥控器控制.py view
  python 串口遥控器控制.py logs --seconds 3 --json
  python 串口遥控器控制.py serve --http-port 8765

step JSON 格式（seq）：
  [
    {"keys": ["R_right"], "hold": 0.2, "gap": 0.1},
    {"keys": ["L_up"],    "hold": 0.2, "joy": [50,50,50,50]}
  ]
"""

import argparse
import asyncio
import json
import struct
import sys
import time
import threading
from pathlib import Path

# Windows 控制台默认 GBK，AI/JSON 输出统一用 UTF-8
try:
    sys.stdout.reconfigure(encoding='utf-8')
    sys.stderr.reconfigure(encoding='utf-8')
except Exception:
    pass

HEAD1 = 0x55
HEAD2 = 0xAA
TAIL = 0x0D
MODE_EXIT = 0x00
MODE_ENTER = 0x01
MODE_RUN = 0x02
MODE_RESET = 0x03          # byte3: 0=重启, 1=回 HOME
MODE_GOTO = 0x04           # byte3=页面 ID, byte4-5=item
MODE_SET = 0x05            # byte3=参数 ID, byte4-5=值
MODE_DUMP = 0x06           # 截屏：固件把帧缓存从 UART 发回 + 存 SD BMP
MODE_QUERY = 0x07          # 查询参数：byte3=查询 ID，固件回 "QUERY 名称=值"
MODE_AUX = 0x08            # 顶部圆/拨杆/旋钮：byte3 位图，4-7 两旋钮 0~100

PAGE_IDS = {
    'home': 0, 'nrf': 1, 'settings': 2, 'rf24': 3, 'bt_cfg': 4,
    'wifi': 5, 'calib': 6, 'buzzer': 7, 'boot_music': 8, 'about': 9,
    'modules': 10, 'module_detail': 11, 'sd': 12, 'att': 13, 'usb': 14,
    'bt_mode': 15, 'bt_adv': 16, 'bt_remote': 17, 'bt_mouse': 18,
    'bt_host': 19, 'mqtt': 20, 'power': 21, 'mail': 22, 'mail_cfg': 22,
    'email': 22, 'email_cfg': 22,
}

PARAM_IDS = {
    'buzzer': 0, 'tone': 1, 'freq': 1, 'hz': 1, 'buzzer_hz': 1, 'backlight': 2, 'boot_music': 3,
    'boot_track': 4, 'wifi': 5, 'rf24_ch': 6, 'rf24_pa': 7,
    'rf24_retry': 8, 'rf24_delay': 9, 'rf24_pipe': 10, 'rgb': 11,
    'v_full': 12, 'v_empty': 13, 'low_alarm': 14, 'low_mv': 15,
    'sleep': 16, 'rtc_charge': 17, 'tone_mode': 22, 'dqaq_mode': 22,
    'buzzer_mode': 22, 'volume': 23, 'vol': 23, 'buzzer_vol': 23,
}

QUERY_IDS = {
    'boot_count': 0, 'uptime_s': 1, 'reset_reason': 2,
    'free_heap': 3, 'min_free_heap': 4, 'rtc_time': 5,
    'control_active': 6, 'sd_mounted': 7,
}

KEY_MAP = {
    'l_up': 0, 'l_down': 1, 'l_left': 2, 'l_right': 3,
    'r_up': 4, 'r_down': 5, 'r_left': 6, 'r_right': 7,
}
TOP_MAP = {'t0': 0, 't1': 1, 't2': 2, 't3': 3,
           'top0': 0, 'top1': 1, 'top2': 2, 'top3': 3}
LEVER_MAP = {'l0': 0, 'l1': 1, 'l2': 2, 'l3': 3,
             'lever0': 0, 'lever1': 1, 'lever2': 2, 'lever3': 3}
KEY_ALIASES = {
    'lu': 'l_up', 'ld': 'l_down', 'll': 'l_left', 'lr': 'l_right',
    'ru': 'r_up', 'rd': 'r_down', 'rl': 'r_left', 'rr': 'r_right',
    'lup': 'l_up', 'ldown': 'l_down', 'lleft': 'l_left', 'lright': 'l_right',
    'rup': 'r_up', 'rdown': 'r_down', 'rleft': 'r_left', 'rright': 'r_right',
}
JSON_OUT = False


# ---------- BLE transport (bleak) ----------
BLE_SVC_UUID = 0xFFE0
BLE_CHAR_CMD_UUID = 0xFFE1      # 写控制帧
BLE_CHAR_LOG_UUID = 0xFFE2      # notify 日志
BLE_NOTIFY_MAX = 244


async def _ble_find_device_async(name_filter, address, timeout):
    """按 MAC 或名字找设备。

    没给过滤条件时优先选名字以 ESP 开头的设备，其次选第一个有名字的设备
    （旧实现要求 name_filter 非空，`--transport ble` 不带 --ble-name 会永远找不到）。
    """
    import bleak
    if address:
        dev = await bleak.BleakScanner.find_device_by_address(address, timeout=timeout)
        if not dev:
            raise RuntimeError(f'未找到蓝牙设备 addr={address}')
        return dev

    devs = await bleak.BleakScanner.discover(timeout=timeout, return_adv=True)
    items = list(devs.values()) if isinstance(devs, dict) else list(devs)
    named = []
    for dev, adv in items:
        nm = getattr(adv, 'local_name', None) or dev.name or ''
        if nm:
            named.append((dev, nm))
    if name_filter:
        for dev, nm in named:
            if name_filter in nm:
                print(f'[BLE] 找到 {nm} ({dev.address})', file=sys.stderr)
                return dev
        raise RuntimeError(f'未找到名字包含 "{name_filter}" 的蓝牙设备')
    for dev, nm in named:
        if nm.startswith('ESP'):
            print(f'[BLE] 找到 {nm} ({dev.address})', file=sys.stderr)
            return dev
    if named:
        dev, nm = named[0]
        print(f'[BLE] 选第一个带名字的设备 {nm} ({dev.address})', file=sys.stderr)
        return dev
    if items:
        dev, _ = items[0]
        print(f'[BLE] 选第一个设备 {dev.address}', file=sys.stderr)
        return dev
    raise RuntimeError('未找到任何蓝牙设备')

class Transport:
    def send(self, data): raise NotImplementedError
    def close(self): raise NotImplementedError
    @property
    def description(self): return ''

class SerialTransport(Transport):
    def __init__(self, ser, port):
        self.ser = ser
        self.port = port
    def send(self, data):
        self.ser.write(data)
        self.ser.flush()
    def close(self):
        self.ser.close()
    @property
    def description(self):
        return f'serial:{self.port}'

class BleTransport(Transport):
    """BLE 传输：一次 CLI 调用只扫描/连接一次，后续 send 复用同一连接。

    事件循环跑在后台线程，notify 回调持续收 FFE2 日志。这样 run/seq/press
    可以按 50ms 连续写 FFE1，不会每帧重新扫描连接（旧实现一帧一会话，
    实际帧率只有 1Hz 左右，按键 hold 也会被连接耗时拉长）。
    """
    def __init__(self, name_filter=None, address=None, timeout=10):
        self.name_filter = name_filter
        self.address = address
        self.timeout = timeout
        self._loop = None
        self._thread = None
        self._client = None
        self._cmd_ch = None
        self._log_ch = None
        self._buf = bytearray()
        self._lock = threading.Lock()
        self._notify_event = threading.Event()
        self._wait_pattern = None
        self._connected = False
        self._entered = False
        self._enter_frame = None
        self._device_name = ''
        self._start_loop()

    # ---- 后台事件循环 ----
    def _start_loop(self):
        self._loop = asyncio.new_event_loop()
        ready = threading.Event()

        def _run():
            asyncio.set_event_loop(self._loop)
            self._loop.call_soon(ready.set)
            self._loop.run_forever()
            self._loop.close()

        self._thread = threading.Thread(target=_run, name='ble-session', daemon=True)
        self._thread.start()
        if not ready.wait(3.0):
            raise RuntimeError('BLE 事件循环启动失败')

    def _call(self, coro, timeout=10.0):
        fut = asyncio.run_coroutine_threadsafe(coro, self._loop)
        try:
            return fut.result(timeout=timeout)
        except Exception:
            fut.cancel()
            raise

    # ---- 连接 / 重连 ----
    async def _connect_async(self):
        import bleak
        device = await _ble_find_device_async(
            self.name_filter, self.address, self.timeout)
        client = bleak.BleakClient(device.address, auto_disconnect=False)
        await client.connect()
        svc_uuid = f'0000{BLE_SVC_UUID:04x}-0000-1000-8000-00805f9b34fb'
        svc = client.services.get_service(svc_uuid)
        if not svc:
            raise RuntimeError(f'设备没有 0x{BLE_SVC_UUID:04X} 服务')
        cmd_uuid = f'0000{BLE_CHAR_CMD_UUID:04x}-0000-1000-8000-00805f9b34fb'
        log_uuid = f'0000{BLE_CHAR_LOG_UUID:04x}-0000-1000-8000-00805f9b34fb'
        cmd_ch = next((ch for ch in svc.characteristics if str(ch.uuid) == cmd_uuid), None)
        log_ch = next((ch for ch in svc.characteristics if str(ch.uuid) == log_uuid), None)
        if not cmd_ch:
            raise RuntimeError('没找到 FFE1 控制特性')

        def _notify(_sender, data):
            with self._lock:
                self._buf.extend(data)
                hit = (self._wait_pattern is not None
                       and self._wait_pattern in self._buf)
            if hit:
                self._notify_event.set()

        if log_ch:
            await client.start_notify(log_ch, _notify)
        self._client = client
        self._cmd_ch = cmd_ch
        self._log_ch = log_ch
        self._device_name = getattr(device, 'name', None) or device.address
        self._connected = True
        print(f'[BLE] 已连接 {self._device_name} ({device.address})', file=sys.stderr)

    def connect(self):
        """建立连接（幂等）。失败时按 3 次退避重试。"""
        if self._connected and self._client and self._client.is_connected:
            return
        last = None
        for attempt in range(3):
            if attempt > 0:
                wait = 3 * attempt
                print(f'[BLE] 重连等待 {wait}s (第{attempt+1}次尝试)...', file=sys.stderr)
                time.sleep(wait)
            try:
                self._call(self._connect_async(), timeout=self.timeout + 15.0)
                return
            except Exception as e:
                last = e
                self._connected = False
                print(f'[BLE] 连接失败: {e}', file=sys.stderr)
        raise RuntimeError(f'BLE 连接失败: {last}')

    async def _write_async(self, data):
        await self._client.write_gatt_char(self._cmd_ch, bytes(data), response=False)

    def _write_once(self, data):
        self._call(self._write_async(data), timeout=5.0)

    def _send_after_reconnect(self, data):
        self.connect()
        if self._entered and self._enter_frame and data[2] != MODE_ENTER:
            self._write_once(self._enter_frame)
        self._write_once(data)

    # ---- Transport API ----
    def send(self, data):
        data = bytes(data)
        try:
            if not (self._connected and self._client and self._client.is_connected):
                self.connect()
                if self._entered and self._enter_frame and data[2] != MODE_ENTER:
                    self._write_once(self._enter_frame)
            self._write_once(data)
        except Exception as e:
            # 链路中途断开（休眠/重启/信号差）：重连、补 ENTER、再发这一帧
            print(f'[BLE] 写入失败，尝试重连: {e}', file=sys.stderr)
            self._connected = False
            self._send_after_reconnect(data)

        if data[2] == MODE_ENTER:
            self._entered = True
            self._enter_frame = data
        elif data[2] == MODE_EXIT:
            self._entered = False

    def send_and_wait(self, data, wait_pattern=None, wait_seconds=1.5):
        with self._lock:
            self._buf.clear()
        self._notify_event.clear()
        self._wait_pattern = wait_pattern
        try:
            self.send(data)
            if wait_pattern:
                self._notify_event.wait(max(0.1, float(wait_seconds)))
            else:
                time.sleep(float(wait_seconds))
        finally:
            self._wait_pattern = None
        text = self.read_logs(0.0)
        return [ln for ln in text.splitlines() if ln.strip()]

    def read_logs(self, seconds=0.0):
        """等 seconds 秒（让 notify 继续收），然后取走并清空缓冲区。"""
        if seconds and seconds > 0:
            time.sleep(float(seconds))
        with self._lock:
            data = bytes(self._buf)
            self._buf.clear()
        return data.decode('utf-8', 'replace')

    def close(self):
        if self._loop is None:
            return
        try:
            if self._client is not None and self._client.is_connected:
                self._call(self._client.disconnect(), timeout=5.0)
        except Exception:
            pass
        self._connected = False
        try:
            self._loop.call_soon_threadsafe(self._loop.stop)
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    @property
    def description(self):
        return 'ble'

def open_ble(args):
    name = getattr(args, 'ble_name', None) or getattr(args, 'name', None)
    address = getattr(args, 'ble_address', None)
    timeout = float(getattr(args, 'ble_timeout', 10))
    return BleTransport(name_filter=name, address=address, timeout=timeout)

def _drain_ble_logs(queue_obj, seconds=0.5):
    buf = bytearray()
    end = time.time() + seconds
    while time.time() < end:
        try:
            data = queue_obj.get(timeout=0.05)
            buf += data
        except Exception:
            pass
    return buf.decode('utf-8', 'replace')

# ---------- original ----------

def emit(obj, human=None):
    """统一输出：--json 时输出一行 JSON，否则输出人读文本。"""
    if JSON_OUT:
        print(json.dumps(obj, ensure_ascii=False))
    elif human is not None:
        print(human)
    else:
        print(json.dumps(obj, ensure_ascii=False, indent=2))


def fail(msg, code=2):
    if JSON_OUT:
        print(json.dumps({'ok': False, 'error': msg}, ensure_ascii=False))
    else:
        print(f'error: {msg}', file=sys.stderr)
    sys.exit(code)


def want_exit(args):
    """调试命令默认不退出控制模式；只有显式 --exit 才收尾发 EXIT。"""
    return bool(getattr(args, 'exit', False))


def clamp(v, lo=0, hi=100):
    return max(lo, min(hi, int(v)))


def checksum(data):
    return sum(data) & 0xFF


def build_frame(mode, key_byte=0, lx=50, ly=50, rx=50, ry=50):
    b = [HEAD1, HEAD2, mode & 0xFF, key_byte & 0xFF]
    b += list(struct.pack('<H', clamp(lx)))
    b += list(struct.pack('<H', clamp(ly)))
    b += list(struct.pack('<H', clamp(rx)))
    b += list(struct.pack('<H', clamp(ry)))
    b.append(checksum(b[:12]))
    b.append(TAIL)
    return bytes(b)


def build_aux_frame(top_byte=0, lever_byte=0, knob_l=50, knob_r=50):
    """MODE=0x08：byte3 bit0~3=顶部圆按下、bit4~7=拨杆向上；4-5/6-7=旋钮。"""
    b = [HEAD1, HEAD2, MODE_AUX, (top_byte & 0x0F) | ((lever_byte & 0x0F) << 4)]
    b += list(struct.pack('<H', clamp(knob_l)))
    b += list(struct.pack('<H', clamp(knob_r)))
    b += list(struct.pack('<H', 0))     # 保留
    b += list(struct.pack('<H', 0))     # 保留
    b.append(checksum(b[:12]))
    b.append(TAIL)
    return bytes(b)


def _bitmask(values, table, what):
    mask, bad = 0, []
    for v in values or []:
        for part in str(v).replace(';', ',').split(','):
            part = part.strip().lower()
            if not part:
                continue
            if part in table:
                mask |= 1 << table[part]
            elif part.isdigit() and 0 <= int(part) < 4:
                mask |= 1 << int(part)
            else:
                bad.append(part)
    if bad:
        raise ValueError(f'unknown {what}: {", ".join(bad)}; valid: {", ".join(table)}')
    return mask


def aux_from_args(args):
    top = _bitmask(getattr(args, 'top', None), TOP_MAP, 'top button')
    lever = _bitmask(getattr(args, 'levers', None), LEVER_MAP, 'lever')
    kl = clamp(getattr(args, 'knob_l', 50))
    kr = clamp(getattr(args, 'knob_r', 50))
    return top, lever, kl, kr


def normalize_key(k):
    s = str(k).strip().lower().replace('-', '_').replace(' ', '_')
    return KEY_ALIASES.get(s, s)


def parse_keys(values):
    keys = []
    for v in values or []:
        for part in str(v).replace(';', ',').split(','):
            part = part.strip()
            if part:
                keys.append(normalize_key(part))
    return keys


def keys_to_byte(values):
    kb = 0
    bad = []
    for k in parse_keys(values):
        if k in KEY_MAP:
            kb |= (1 << KEY_MAP[k])
        elif k.isdigit() and 0 <= int(k) <= 7:
            kb |= (1 << int(k))
        else:
            bad.append(k)
    if bad:
        raise ValueError(f'unknown key(s): {", ".join(bad)}; valid: {", ".join(KEY_MAP)}')
    return kb


def joy_from_args(args):
    lx, ly = args.joy_l if getattr(args, 'joy_l', None) else (50, 50)
    rx, ry = args.joy_r if getattr(args, 'joy_r', None) else (50, 50)
    return clamp(lx), clamp(ly), clamp(rx), clamp(ry)


def list_ports():
    try:
        import serial.tools.list_ports as lp
    except ImportError:
        fail('pyserial not installed: pip install pyserial')
    return [{
        'device': p.device,
        'description': p.description or '',
        'vid': p.vid,
        'pid': p.pid,
    } for p in lp.comports()]


def auto_port():
    ports = list_ports()
    for p in ports:
        d = (p['description'] or '').upper()
        if 'CH340' in d or 'USB-SERIAL' in d or 'USB SERIAL' in d:
            return p['device']
    if len(ports) == 1:
        return ports[0]['device']
    return None


def resolve_port(args):
    port = getattr(args, 'port', None) or getattr(args, 'port_pos', None)
    if not port or str(port).lower() == 'auto':
        port = auto_port()
    if not port:
        ports = list_ports()
        fail('no serial port found (need CH340K or pass --port COMx); ports=%s' %
             json.dumps(ports, ensure_ascii=False))
    return port


def make_serial(port, baud, timeout=0.3):
    """打开串口但不触发 CH340/USB 自动复位。

    Windows 下 pyserial 打开 USB 串口时会先拉高 DTR/RTS，
    ESP32 自动下载电路检测到 DTR+RTS 同时有效会触发 EN/GPIO0 拉低 → 复位。
    解决：先构造 Serial() 对象不 open()，设置 dtr/rts/dsrdtr 全 False，
    再 open()。open() 之后再确认一次，防止驱动在枚举时偷偷拉高。
    """
    import serial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = timeout
    ser.write_timeout = 1.0
    try:
        ser.dtr = False
        ser.rts = False
        ser.dsrdtr = False
    except Exception:
        pass
    ser.open()
    try:
        ser.dtr = False
        ser.rts = False
        ser.dsrdtr = False
    except Exception:
        pass
    return ser


def open_transport(args, timeout=0.3):
    transport_kind = getattr(args, 'transport', None) or 'serial'
    ble_name = getattr(args, 'ble_name', None)
    ble_addr = getattr(args, 'ble_address', None)
    if (transport_kind.lower().startswith('ble')
            or ble_name or ble_addr):
        ble_t = open_ble(args)
        return ble_t, ble_t.description
    port = resolve_port(args)
    try:
        ser = make_serial(port, args.baud, timeout)
    except Exception as e:
        fail(f'cannot open {port}: {e}', 2)
    wait = getattr(args, 'wait', 0.0) or 0.0
    if wait > 0:
        time.sleep(wait)
    if getattr(args, 'wait_ready', True):
        wait_until_ready(ser)
    return SerialTransport(ser, port), port


def send(transport, mode, key_byte=0, lx=50, ly=50, rx=50, ry=50):
    f = build_frame(mode, key_byte, lx, ly, rx, ry)
    transport.send(f)
    return f


def send_cmd(transport, mode, arg, value=0):
    """GOTO/SET/RESET：arg 放 byte3，value 放 byte4-5。

    注意不能走 build_frame：它把第 5 个参数当摇杆百分比 clamp 到 0..100，
    会把 SET 的 mV / 重传间隔（如 4300、1000）截成 100。
    """
    b = [HEAD1, HEAD2, mode & 0xFF, arg & 0xFF]
    b += list(struct.pack('<H', value & 0xFFFF))
    b += list(struct.pack('<H', 50))
    b += list(struct.pack('<H', 50))
    b += list(struct.pack('<H', 50))
    b.append(checksum(b[:12]))
    b.append(TAIL)
    f = bytes(b)
    transport.send(f)
    return f


def wait_until_ready(transport, max_wait=4.0):
    """打开串口后等固件打印 UART_CTRL/alive 证明起来了。"""
    if isinstance(transport, Transport):
        return
    if isinstance(transport, SerialTransport):
        ser = transport.ser
    elif hasattr(transport, 'read'):
        ser = transport
    else:
        return
    try:
        ser.timeout = 0.1
    except Exception:
        return
    end = time.time() + max_wait
    while time.time() < end:
        chunk = ser.read(256)
        if chunk and b'UART_CTRL/alive' in chunk:
            return
        if not chunk:
            time.sleep(0.05)
    print('[warn] 没等到固件 alive，继续', file=sys.stderr)



def read_after(transport, seconds=0.45):
    """发完帧后读一小段日志，方便确认固件是否真的进入/退出控制模式。"""
    if isinstance(transport, BleTransport):
        return transport.read_logs(seconds)
    ser = transport.ser if isinstance(transport, SerialTransport) else transport
    if not hasattr(ser, 'read'):
        return ''
    try:
        ser.timeout = 0.05
    except Exception:
        pass
    buf = bytearray()
    end = time.time() + seconds
    while time.time() < end:
        buf += ser.read(4096)
    return buf.decode('utf-8', 'replace')


def parse_steps(args):
    raw = getattr(args, 'steps', None)
    path = getattr(args, 'file', None)
    if path:
        with open(path, 'r', encoding='utf-8') as f:
            raw = f.read()
    if not raw:
        fail('seq needs --steps JSON or --file path')
    try:
        steps = json.loads(raw)
    except Exception as e:
        fail(f'bad steps JSON: {e}')
    if not isinstance(steps, list) or not steps:
        fail('steps must be a non-empty JSON array')
    return steps


def parse_step(step):
    keys = keys_to_byte(step.get('keys', []))
    joy = step.get('joy', [50, 50, 50, 50])
    if not isinstance(joy, (list, tuple)) or len(joy) != 4:
        raise ValueError('step.joy must be [lx, ly, rx, ry]')
    lx, ly, rx, ry = [clamp(v) for v in joy]
    hold = float(step.get('hold', 0.2))
    gap = float(step.get('gap', 0.05))
    return keys, lx, ly, rx, ry, hold, gap


# ---------------------------------------------------------------- CLI

def cmd_list(args):
    ports = list_ports()
    if JSON_OUT:
        emit({'ok': True, 'ports': ports, 'auto': auto_port()})
    else:
        for p in ports:
            print(f"{p['device']:<12} {p['description']}  VID={p['vid']} PID={p['pid']}")
        print(f"auto -> {auto_port()}")


def cmd_detect(args):
    transport_kind = getattr(args, 'transport', 'serial')
    result = {'transport': transport_kind, 'ports': list_ports()}
    if transport_kind and transport_kind.lower().startswith('ble'):
        try:
            import asyncio, bleak
            name_filter = getattr(args, 'ble_name', None) or 'ESP_'
            result['ble_name_filter'] = name_filter
            devs = asyncio.run(bleak.BleakScanner.discover(timeout=float(getattr(args, 'ble_timeout', 10)), return_adv=True))
            items = list(devs.values()) if isinstance(devs, dict) else list(devs)
            found = []
            for dev, adv in items:
                nm = adv.local_name or dev.name or ''
                if not nm: continue
                if name_filter and name_filter not in nm: continue
                found.append({'name': nm, 'address': dev.address, 'rssi': getattr(adv, 'rssi', None)})
            result['ble_devices'] = found
            result['ok'] = len(found) > 0
            emit(result, f'BLE scan: {len(found)} device(s) matching "{name_filter}"')
        except Exception as e:
            result['ok'] = False
            result['error'] = str(e)
            emit(result, f'BLE scan failed: {e}')
    else:
        port = auto_port()
        result['ok'] = bool(port)
        result['serial_port'] = port
        emit(result, f'Serial auto -> {port}')


def _relevant_logs(text):
    keep = []
    for line in text.splitlines():
        if any(k in line for k in ('控制模式', '正常模式', '上位机', 'UART_CTRL',
                                   'MAIN:', 'UI:', 'RTC_BATT', 'E (')):
            keep.append(line)
    return '\n'.join(keep)


def cmd_enter(args):
    transport, tname = open_transport(args)
    try:
        f = send(transport, MODE_ENTER)
        logs = _relevant_logs(read_after(transport))
        emit({'ok': True, 'action': 'enter', 'transport': tname, 'frame': f.hex(' '),
              'logs': logs},
             f'ENTER sent ({len(f)} B): {f.hex(" ")}\n{logs}')
    finally:
        transport.close()


def cmd_exit(args):
    transport, tname = open_transport(args)
    try:
        f = send(transport, MODE_EXIT)
        logs = _relevant_logs(read_after(transport))
        emit({'ok': True, 'action': 'exit', 'transport': tname, 'frame': f.hex(' '),
              'logs': logs},
             f'EXIT sent ({len(f)} B): {f.hex(" ")}\n{logs}')
    finally:
        transport.close()


def _do_press(transport, args, keys, lx, ly, rx, ry):
    hold = float(getattr(args, 'hold', 0.2))
    gap = float(getattr(args, 'gap', 0.05))
    if not getattr(args, 'no_enter', False):
        send(transport, MODE_ENTER)
    send(transport, MODE_RUN, keys, lx, ly, rx, ry)
    time.sleep(hold)
    send(transport, MODE_RUN, 0, lx, ly, rx, ry)   # 松开
    if gap > 0:
        time.sleep(gap)
    if want_exit(args):
        send(transport, MODE_EXIT)


def cmd_press(args):
    keys = keys_to_byte(args.keys)
    lx, ly, rx, ry = joy_from_args(args)
    transport, tname = open_transport(args)
    try:
        _do_press(transport, args, keys, lx, ly, rx, ry)
        logs = _relevant_logs(read_after(transport, 0.3))
        emit({'ok': True, 'action': 'press', 'transport': tname, 'keys': keys,
              'lx': lx, 'ly': ly, 'rx': rx, 'ry': ry,
              'hold': args.hold, 'stay': not want_exit(args), 'logs': logs},
             f'PRESS keys=0x{keys:02X} L=({lx},{ly}) R=({rx},{ry}) hold={args.hold}s'
             f'\n{logs}')
    finally:
        transport.close()


def cmd_reset(args):
    transport, tname = open_transport(args)
    try:
        if not args.no_enter:
            send(transport, MODE_ENTER)
            time.sleep(0.1)
        f = send_cmd(transport, MODE_RESET, 1 if args.home else 0)
        logs = _relevant_logs(read_after(transport, 0.6 if args.home else 4.0))
        emit({'ok': True, 'action': 'reset', 'home': bool(args.home),
              'transport': tname, 'frame': f.hex(' '), 'logs': logs},
             ('RESET -> HOME' if args.home else 'RESET -> reboot')
             + f'\n{logs}')
    finally:
        transport.close()


def lookup_id(value, table, kind):
    s = str(value).strip().lower()
    if s in table:
        return table[s]
    try:
        v = int(s, 0)
    except ValueError:
        raise ValueError(f'unknown {kind}: {value}; known: {", ".join(sorted(table))}')
    if v < 0 or v > 255:
        raise ValueError(f'{kind} id out of range: {v}')
    return v


def _resolve_id(value, table, kind):
    try:
        return lookup_id(value, table, kind)
    except ValueError as e:
        fail(str(e))


def cmd_goto(args):
    page = _resolve_id(args.page, PAGE_IDS, 'page')
    item = int(args.item, 0) if isinstance(args.item, str) else args.item
    transport, tname = open_transport(args)
    try:
        if not args.no_enter:
            send(transport, MODE_ENTER)
            time.sleep(0.1)
        f = send_cmd(transport, MODE_GOTO, page, item)
        logs = _relevant_logs(read_after(transport, 0.6))
        if args.exit:
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'goto', 'page': page, 'item': item,
              'transport': tname, 'frame': f.hex(' '), 'logs': logs},
             f'GOTO page={page} item={item}\n{logs}')
    finally:
        transport.close()


def cmd_set(args):
    pid = _resolve_id(args.param, PARAM_IDS, 'param')
    value = int(str(args.value), 0)
    if value < 0 or value > 0xFFFF:
        fail('value must be 0..65535')
    transport, tname = open_transport(args)
    try:
        if not args.no_enter:
            send(transport, MODE_ENTER)
            time.sleep(0.1)
        f = send_cmd(transport, MODE_SET, pid, value)
        logs = _relevant_logs(read_after(transport, 0.6))
        if args.exit:
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'set', 'param': pid, 'value': value,
              'transport': tname, 'frame': f.hex(' '), 'logs': logs},
             f'SET param={pid} value={value}\n{logs}')
    finally:
        transport.close()


def cmd_mail_send(args):
    """一键发测试邮件：进邮件设置页 → 光标移到「发送测试」→ L_UP 触发"""
    transport, tname = open_transport(args)
    try:
        send(transport, MODE_ENTER)
        time.sleep(0.15)
        send_cmd(transport, MODE_GOTO, PAGE_IDS['mail'], 0)
        time.sleep(0.5)
        for _ in range(2):
            send(transport, MODE_RUN, 0x20, 50, 50, 50, 50)
            time.sleep(0.12)
            send(transport, MODE_RUN, 0, 50, 50, 50, 50)
            time.sleep(0.25)
        send(transport, MODE_RUN, 0x01, 50, 50, 50, 50)
        time.sleep(0.12)
        send(transport, MODE_RUN, 0, 50, 50, 50, 50)
        logs = _relevant_logs(read_after(transport, 20.0))
        if getattr(args, 'exit', False):
            send(transport, MODE_EXIT)
        ok = ('mail sent' in logs) or ('测试邮件发送成功' in logs)
        emit({'ok': ok, 'action': 'mail_send', 'transport': tname, 'logs': logs},
             f'MAIL_SEND ok={ok}\n{logs}')
        if not ok:
            sys.exit(1)
    finally:
        transport.close()


def cmd_mail_info(args):
    """读邮件配置状态（不显示授权码）"""
    import re
    transport, tname = open_transport(args)
    try:
        send(transport, MODE_ENTER)
        time.sleep(0.1)
        send_cmd(transport, MODE_GOTO, PAGE_IDS['mail'], 0)
        time.sleep(0.5)
        logs = _relevant_logs(read_after(transport, 0.8))
        txt = logs if isinstance(logs, str) else '\n'.join(logs)
        m = re.search(r'进入 邮件设置：enabled=(\d) host=(\S+)', txt)
        info = {'transport': tname, 'reachable': bool(m)}
        if m:
            info['enabled'] = m.group(1) == '1'
            info['host'] = m.group(2)
        emit({'ok': True, 'action': 'mail_info', **info, 'logs': logs},
             f'MAIL_INFO {info}')
    finally:
        transport.close()

def cmd_run(args):
    keys = keys_to_byte(args.keys)
    lx, ly, rx, ry = joy_from_args(args)
    dur = float(args.duration)
    interval = max(0.01, float(args.interval))
    transport, tname = open_transport(args)
    sent = 0
    try:
        # BLE 首次写之前要扫描+连接；先把连接做掉，别把连接耗时算进 duration
        if isinstance(transport, BleTransport):
            transport.connect()
        if not args.no_enter:
            send(transport, MODE_ENTER)
        t0 = time.time()
        while True:
            if dur > 0 and time.time() - t0 >= dur:
                break
            send(transport, MODE_RUN, keys, lx, ly, rx, ry)
            if getattr(args, 'top', None) or getattr(args, 'levers', None) \
                    or getattr(args, 'knob_l', None) is not None \
                    or getattr(args, 'knob_r', None) is not None:
                transport.send(build_aux_frame(*aux_from_args(args)))
            sent += 1
            time.sleep(interval)
        if want_exit(args):
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'run', 'transport': tname, 'keys': keys,
              'lx': lx, 'ly': ly, 'rx': rx, 'ry': ry,
              'duration': dur, 'interval': interval, 'frames': sent,
              'exit': want_exit(args)},
             f'RUN keys=0x{keys:02X} L=({lx},{ly}) R=({rx},{ry}) '
             f'dur={dur}s frames={sent}')
    except KeyboardInterrupt:
        if want_exit(args):
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'run', 'interrupted': True, 'frames': sent},
             f'RUN interrupted after {sent} frames' +
             (', EXIT sent' if want_exit(args) else ', 控制模式保持'))
    finally:
        transport.close()


def cmd_aux(args):
    """持续发送顶部圆/拨杆/旋钮（MODE=0x08），可同时带 8 键和摇杆。"""
    top, lever, kl, kr = aux_from_args(args)
    keys = keys_to_byte(args.keys)
    lx, ly, rx, ry = joy_from_args(args)
    dur = float(args.duration)
    interval = max(0.02, float(args.interval))
    transport, tname = open_transport(args)
    sent = 0
    try:
        if isinstance(transport, BleTransport):
            transport.connect()
        if not args.no_enter:
            send(transport, MODE_ENTER)
        t0 = time.time()
        while True:
            if dur > 0 and time.time() - t0 >= dur:
                break
            send(transport, MODE_RUN, keys, lx, ly, rx, ry)
            transport.send(build_aux_frame(top, lever, kl, kr))
            sent += 1
            time.sleep(interval)
        if want_exit(args):
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'aux', 'transport': tname,
              'top': top, 'levers': lever, 'knob_l': kl, 'knob_r': kr,
              'keys': keys, 'duration': dur, 'frames': sent},
             f'AUX top=0x{top:X} lever=0x{lever:X} knob=({kl},{kr}) '
             f'keys=0x{keys:02X} dur={dur}s frames={sent}')
    except KeyboardInterrupt:
        if want_exit(args):
            send(transport, MODE_EXIT)
        emit({'ok': True, 'action': 'aux', 'interrupted': True, 'frames': sent},
             f'AUX interrupted after {sent} frames' +
             (', EXIT sent' if want_exit(args) else ', 控制模式保持'))
    finally:
        transport.close()


def cmd_seq(args):
    steps = parse_steps(args)
    transport, tname = open_transport(args)
    done = 0
    try:
        if not args.no_enter:
            send(transport, MODE_ENTER)
        for i, step in enumerate(steps):
            keys, lx, ly, rx, ry, hold, gap = parse_step(step)
            send(transport, MODE_RUN, keys, lx, ly, rx, ry)
            time.sleep(max(0.0, hold))
            send(transport, MODE_RUN, 0, lx, ly, rx, ry)
            if gap > 0:
                time.sleep(gap)
            done += 1
        if want_exit(args):
            send(transport, MODE_EXIT)
        logs = _relevant_logs(read_after(transport, 0.3))
        emit({'ok': True, 'action': 'seq', 'transport': tname, 'steps': done,
              'exit': want_exit(args), 'logs': logs},
             f'SEQ done: {done} steps' +
             (', EXIT sent' if want_exit(args) else ', 控制模式保持')
             + f'\n{logs}')
    except Exception as e:
        if want_exit(args):
            try: send(transport, MODE_EXIT)
            except Exception: pass
        fail(f'seq failed after {done} steps: {e}', 3)
    finally:
        transport.close()


def cmd_raw(args):
    try:
        data = bytes(int(b, 16) for b in args.hex_bytes)
    except Exception as e:
        fail(f'bad hex: {e}')
    transport, tname = open_transport(args)
    try:
        transport.send(data)
        ()
        emit({'ok': True, 'action': 'raw', 'transport': tname, 'bytes': len(data),
              'hex': data.hex(' ')},
             f'Raw {len(data)} B sent: {data.hex(" ")}')
    finally:
        transport.close()


def cmd_logs(args):
    transport, tname = open_transport(args)
    buf = bytearray()
    seconds = float(args.seconds)
    try:
        if isinstance(transport, BleTransport):
            transport.connect()
            buf.extend(transport.read_logs(seconds).encode('utf-8', 'replace'))
        else:
            ser = transport.ser
            end = time.time() + seconds
            while time.time() < end:
                buf += ser.read(4096)
    finally:
        transport.close()
    text = buf.decode('utf-8', 'replace')
    lines = text.splitlines()
    if JSON_OUT:
        emit({'ok': True, 'transport': tname, 'seconds': args.seconds, 'lines': lines})
    else:
        print(text)


def cmd_query(args):
    qid = _resolve_id(args.name, QUERY_IDS, 'query')
    transport, tname = open_transport(args)
    timeout = float(getattr(args, 'timeout', 1.5) or 1.5)
    try:
        b = [HEAD1, HEAD2, MODE_QUERY, qid & 0xFF] + [0]*8
        b.append(checksum(b[:12]))
        b.append(TAIL)
        f = bytes(b)
        if isinstance(transport, BleTransport):
            lines = transport.send_and_wait(f, wait_pattern=b'QUERY ',
                                           wait_seconds=timeout)
            line = next((ln for ln in lines if ln.startswith('QUERY ')), None)
            text = '\n'.join(lines)
        else:
            transport.send(f)
            buf = bytearray()
            ser = transport.ser
            try: ser.reset_input_buffer()
            except Exception: pass
            end = time.time() + timeout
            while time.time() < end:
                buf += ser.read(4096)
                if b'QUERY ' in buf and b'\n' in buf: break
            text = buf.decode('utf-8', 'replace')
            line = next((ln.strip() for ln in text.splitlines()
                         if ln.strip().startswith('QUERY ')), None)
        if not line:
            fail(f'no QUERY reply, got: {text[-300:]!r}')
        body = line[len('QUERY '):]
        if '=' in body:
            name, value = body.split('=', 1)
        else:
            name, value = '?', body
        emit({'ok': True, 'action': 'query', 'id': qid,
              'name': name, 'value': value, 'transport': tname,
              'frame': f.hex(' ')},
             f'{name} = {value}')
    finally:
        transport.close()


def cmd_screenshot(args):
    from PIL import Image

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    transport_kind = getattr(args, 'transport', 'serial')
    if transport_kind and transport_kind.lower().startswith('ble'):
        fail('BLE 不支持截屏（像素流 108KB 太慢），请用串口 UART')

    port = resolve_port(args)
    try:
        ser = make_serial(port, args.baud, timeout=1.0)
    except Exception as e:
        fail(f'cannot open {port}: {e}')

    # 清空残留 + 发 DUMP 帧
    ser.reset_input_buffer()
    f = build_frame(MODE_DUMP)
    ser.write(f)
    ser.flush()

    # 统一收集所有数据（固件输出：header 字符串 + \0 + 像素流 + SCREENSHOT_DONE）
    # 115200bps 下 108800 字节约 9.4s，留 15s 窗口
    ser.timeout = 0.5
    buf = b''
    t0 = time.time()
    window = getattr(args, 'timeout', 15.0) or 15.0
    while time.time() - t0 < window:
        d = ser.read(4096)
        if d:
            buf += d
        if b'SCREENSHOT_DONE' in buf and len(buf) > 100000:
            break
    ser.close()

    if not buf:
        fail('no data received')

    # 找 header 起始
    hdr_start = buf.find(b'SCREENSHOT ')
    if hdr_start < 0:
        idx = buf.find(b'SCREENSHOT_FAIL')
        if idx >= 0:
            line_end = buf.find(b'\n', idx)
            if line_end < 0:
                line_end = idx + 200
            fail(buf[idx:line_end].rstrip(b'\r\n').decode('ascii', errors='replace'))
        fail(f'no SCREENSHOT header, buf[:200]={buf[:200]!r}')

    # header 结束：到非 ASCII 可打印字符（即 path 后的 \0）
    i = hdr_start
    while i < len(buf) and buf[i] >= 0x20 and buf[i] not in (0x0d, 0x0a):
        i += 1
    hdr_end = i
    header_line = buf[hdr_start:hdr_end]

    # 解析 W H TOTAL
    parts = header_line.decode('ascii', errors='replace').split()
    try:
        w = int(parts[1])
        h = int(parts[2])
        total = int(parts[3])
    except Exception:
        fail(f'bad header: {header_line!r}')

    # 像素：hdr_end 停在 header 末尾的 \r 或 \n（固件 snprintf 写 "\r\n" 结尾）
    # 跳过 \r\n（或 \0，如果固件版本没写 \r\n 而是 \0 终止）
    pixel_start = hdr_end
    if pixel_start < len(buf) and buf[pixel_start] in (0x0d, 0x0a):
        while pixel_start < len(buf) and buf[pixel_start] in (0x0d, 0x0a):
            pixel_start += 1
    elif pixel_start < len(buf) and buf[pixel_start] == 0x00:
        pixel_start += 1
    pixel_end = pixel_start + total
    raw_pixels = buf[pixel_start:pixel_end]

    if len(raw_pixels) != total:
        fail(f'pixel count mismatch: got {len(raw_pixels)} expected {total}')

    # RGB565 LE → RGB888
    # 帧缓存 s_fb 是 ESP32 native 小端 uint16_t，截屏直接 uart_write_bytes 出去
    pixels = bytearray(w * h * 3)
    for i in range(0, total, 2):
        p = raw_pixels[i] | (raw_pixels[i + 1] << 8)
        r = (p >> 11) & 0x1F
        g = (p >> 5) & 0x3F
        b = p & 0x1F
        j = i // 2 * 3
        pixels[j]     = (r << 3) | (r >> 2)
        pixels[j + 1] = (g << 2) | (g >> 4)
        pixels[j + 2] = (b << 3) | (b >> 2)

    ts = time.strftime('%Y%m%d_%H%M%S')
    png_path = out_dir / f'scr_{w}x{h}_{ts}.png'
    Image.frombytes('RGB', (w, h), bytes(pixels)).save(str(png_path))

    if JSON_OUT:
        emit({'ok': True, 'path': str(png_path), 'size': (w, h), 'bytes': total})
    else:
        print(f'截屏已保存: {png_path}  ({w}x{h}, {total}B raw)')


def cmd_view(args):
    import os
    import glob as globmod
    script_dir = Path(__file__).resolve().parent
    out_dir = Path(args.out_dir).resolve() if hasattr(args, 'out_dir') and args.out_dir else (script_dir / 'TFT截屏')
    out_dir.mkdir(parents=True, exist_ok=True)
    pattern = str(out_dir / '*.png')
    files = sorted(globmod.glob(pattern), key=os.path.getmtime)
    if not files:
        fail(f'no PNG in {out_dir}')
    latest = files[-1]
    try:
        from PIL import Image
        img = Image.open(latest)
        img.show()
        if JSON_OUT:
            emit({'ok': True, 'path': latest, 'size': img.size})
        else:
            print(f'已打开: {latest}')
    except Exception as e:
        fail(f'cannot open {latest}: {e}')



# ---------------------------------------------------------------- HTTP serve

class HttpRunner:
    def __init__(self, transport, port, baud):
        self.transport = transport
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self.run_thread = None
        self.stop_evt = threading.Event()
        self.last = None

    def send(self, mode, keys=0, lx=50, ly=50, rx=50, ry=50):
        with self.lock:
            f = send(self.transport, mode, keys, lx, ly, rx, ry)
        self.last = {'mode': mode, 'keys': keys, 'lx': lx, 'ly': ly,
                     'rx': rx, 'ry': ry}
        return f.hex(' ')

    def status(self):
        return {
            'port': self.port, 'baud': self.baud,
            'running': bool(self.run_thread and self.run_thread.is_alive()),
            'last': self.last,
        }

    def stop(self):
        if self.run_thread and self.run_thread.is_alive():
            self.stop_evt.set()

    def run_continuous(self, keys, lx, ly, rx, ry, interval):
        try:
            self.send(MODE_ENTER)
            self.stop_evt.clear()
            while not self.stop_evt.is_set():
                self.send(MODE_RUN, keys, lx, ly, rx, ry)
                self.stop_evt.wait(max(0.01, interval))
            self.send(MODE_EXIT)
        except Exception as e:
            print(f'run thread error: {e}', file=sys.stderr)

    def run_timed(self, keys, lx, ly, rx, ry, interval, duration):
        try:
            t0 = time.time()
            self.send(MODE_ENTER)
            while time.time() - t0 < duration and not self.stop_evt.is_set():
                self.send(MODE_RUN, keys, lx, ly, rx, ry)
                self.stop_evt.wait(max(0.01, interval))
            self.send(MODE_EXIT)
        except Exception as e:
            print(f'run thread error: {e}', file=sys.stderr)

    def press(self, keys, lx, ly, rx, ry, hold, gap, stay, no_enter):
        with self.lock:
            if not no_enter:
                send(self.transport, MODE_ENTER)
            send(self.transport, MODE_RUN, keys, lx, ly, rx, ry)
            time.sleep(max(0.0, hold))
            send(self.transport, MODE_RUN, 0, lx, ly, rx, ry)
            if gap > 0:
                time.sleep(gap)
            if not stay:
                send(self.transport, MODE_EXIT)

    def seq(self, steps, stay, no_enter):
        with self.lock:
            if not no_enter:
                send(self.transport, MODE_ENTER)
            for step in steps:
                keys, lx, ly, rx, ry, hold, gap = parse_step(step)
                send(self.transport, MODE_RUN, keys, lx, ly, rx, ry)
                time.sleep(max(0.0, hold))
                send(self.transport, MODE_RUN, 0, lx, ly, rx, ry)
                if gap > 0:
                    time.sleep(gap)
            if not stay:
                send(self.transport, MODE_EXIT)

    def goto(self, page, item, no_enter, exit_after):
        with self.lock:
            if not no_enter:
                send(self.transport, MODE_ENTER)
                time.sleep(0.1)
            f = send_cmd(self.transport, MODE_GOTO, page, item)
            if exit_after:
                send(self.transport, MODE_EXIT)
        self.last = {'mode': MODE_GOTO, 'page': page, 'item': item}
        return f.hex(' ')

    def set_param(self, pid, value, no_enter, exit_after):
        with self.lock:
            if not no_enter:
                send(self.transport, MODE_ENTER)
                time.sleep(0.1)
            f = send_cmd(self.transport, MODE_SET, pid, value)
            if exit_after:
                send(self.transport, MODE_EXIT)
        self.last = {'mode': MODE_SET, 'param': pid, 'value': value}
        return f.hex(' ')

    def reset(self, home, no_enter):
        with self.lock:
            if not no_enter:
                send(self.transport, MODE_ENTER)
                time.sleep(0.1)
            f = send_cmd(self.transport, MODE_RESET, 1 if home else 0)
        self.last = {'mode': MODE_RESET, 'home': bool(home)}
        return f.hex(' ')


def cmd_serve(args):
    from http.server import HTTPServer, BaseHTTPRequestHandler

    transport_kind = getattr(args, 'transport', 'serial')
    if transport_kind and transport_kind.lower().startswith('ble'):
        fail('HTTP serve 目前只支持串口，请改用 --transport serial')

    transport, tname = open_transport(args, timeout=0.2)
    runner = HttpRunner(transport, tname, args.baud)
    print(f'HTTP serve on http://{args.host}:{args.http_port}  ({tname} @ {args.baud})')

    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self):
            n = int(self.headers.get('Content-Length', 0) or 0)
            if n <= 0:
                return {}
            try:
                return json.loads(self.rfile.read(n))
            except Exception:
                return {}

        def do_GET(self):
            if self.path == '/api/status':
                self._send(200, {'ok': True, **runner.status()})
            else:
                self._send(404, {'ok': False, 'error': 'not found'})

        def do_POST(self):
            try:
                if self.path == '/api/enter':
                    f = runner.send(MODE_ENTER)
                    self._send(200, {'ok': True, 'action': 'enter', 'frame': f})
                elif self.path == '/api/exit':
                    runner.stop()
                    f = runner.send(MODE_EXIT)
                    self._send(200, {'ok': True, 'action': 'exit', 'frame': f})
                elif self.path in ('/api/press', '/api/single'):
                    b = self._read_json()
                    keys = keys_to_byte(b.get('keys', []))
                    lx, ly, rx, ry = (clamp(b.get(k, 50)) for k in ('lx', 'ly', 'rx', 'ry'))
                    runner.press(keys, lx, ly, rx, ry,
                                 float(b.get('hold', 0.2)), float(b.get('gap', 0.05)),
                                 bool(b.get('stay', False)), bool(b.get('no_enter', False)))
                    self._send(200, {'ok': True, 'action': 'press', 'keys': keys,
                                     'lx': lx, 'ly': ly, 'rx': rx, 'ry': ry})
                elif self.path == '/api/seq':
                    b = self._read_json()
                    steps = b.get('steps', [])
                    if not isinstance(steps, list) or not steps:
                        self._send(400, {'ok': False, 'error': 'steps must be non-empty array'})
                        return
                    runner.seq(steps, bool(b.get('stay', False)), bool(b.get('no_enter', False)))
                    self._send(200, {'ok': True, 'action': 'seq', 'steps': len(steps)})
                elif self.path == '/api/goto':
                    b = self._read_json()
                    page = lookup_id(b.get('page', ''), PAGE_IDS, 'page')
                    item = int(b.get('item', 0))
                    f = runner.goto(page, item, bool(b.get('no_enter', False)),
                                    bool(b.get('exit', False)))
                    self._send(200, {'ok': True, 'action': 'goto', 'page': page,
                                     'item': item, 'frame': f})
                elif self.path == '/api/set':
                    b = self._read_json()
                    pid = lookup_id(b.get('param', ''), PARAM_IDS, 'param')
                    value = int(b.get('value', 0))
                    f = runner.set_param(pid, value, bool(b.get('no_enter', False)),
                                         bool(b.get('exit', False)))
                    self._send(200, {'ok': True, 'action': 'set', 'param': pid,
                                     'value': value, 'frame': f})
                elif self.path == '/api/reset':
                    b = self._read_json()
                    f = runner.reset(bool(b.get('home', False)),
                                     bool(b.get('no_enter', False)))
                    self._send(200, {'ok': True, 'action': 'reset',
                                     'home': bool(b.get('home', False)), 'frame': f})
                elif self.path == '/api/run':
                    b = self._read_json()
                    runner.stop()
                    keys = keys_to_byte(b.get('keys', []))
                    lx, ly, rx, ry = (clamp(b.get(k, 50)) for k in ('lx', 'ly', 'rx', 'ry'))
                    interval = float(b.get('interval', 0.05))
                    duration = b.get('duration')
                    runner.stop_evt = threading.Event()
                    if duration:
                        t = threading.Thread(target=runner.run_timed,
                                             args=(keys, lx, ly, rx, ry, interval, float(duration)),
                                             daemon=True)
                    else:
                        t = threading.Thread(target=runner.run_continuous,
                                             args=(keys, lx, ly, rx, ry, interval),
                                             daemon=True)
                    runner.run_thread = t
                    t.start()
                    self._send(200, {'ok': True, 'action': 'run', 'keys': keys,
                                     'lx': lx, 'ly': ly, 'rx': rx, 'ry': ry,
                                     'duration': duration, 'continuous': not bool(duration)})
                elif self.path == '/api/raw':
                    b = self._read_json()
                    data = bytes.fromhex(str(b.get('hex', '')).replace(' ', ''))
                    with runner.lock:
                        runner.transport.send(data)
                    self._send(200, {'ok': True, 'action': 'raw', 'bytes': len(data),
                                     'hex': data.hex(' ')})
                else:
                    self._send(404, {'ok': False, 'error': 'not found'})
            except ValueError as e:
                self._send(400, {'ok': False, 'error': str(e)})
            except Exception as e:
                self._send(500, {'ok': False, 'error': str(e)})

        def log_message(self, fmt, *args):
            print(f'[HTTP] {args[0] if args else ""}', flush=True)

    try:
        HTTPServer((args.host, args.http_port), Handler).serve_forever()
    except KeyboardInterrupt:
        print('\nShutting down...')
    finally:
        runner.stop()
        try:
            runner.send(MODE_EXIT)
        except Exception:
            pass
        transport.close()
        print('Port closed.')


# ---------------------------------------------------------------- main

def add_common(p):
    p.add_argument('-p', '--port', default=None, help='串口，省略或 auto = 自动找 CH340')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--transport', default='serial', choices=['serial', 'ble'],
                   help='通信方式：serial=UART 串口，ble=蓝牙 GATT')
    p.add_argument('--ble-name', default=None, help='BLE 设备名过滤（模糊匹配，如 ESP_0x）')
    p.add_argument('--ble-address', default=None, help='BLE 设备 MAC 地址（精确连接）')
    p.add_argument('--ble-timeout', type=float, default=10.0, help='BLE 扫描/连接超时秒数')
    p.add_argument('--json', action='store_true', help='输出单行 JSON')
    p.add_argument('--wait', type=float, default=0.0, help='打开串口后额外等待秒数')
    p.add_argument('--no-wait-ready', dest='wait_ready', action='store_false',
                   help='不等待固件启动（默认会等 UART_CTRL/alive）')
    p.add_argument('port_pos', nargs='?', default=None, help='串口（兼容旧写法，可省略）')


def main():
    global JSON_OUT
    parser = argparse.ArgumentParser(
        description='通过 UART0 协议控制 ESP32-S3 遥控器',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='keys: L_up L_down L_left L_right R_up R_down R_left R_right\n'
               '端口省略时自动找 CH340K；AI 建议加 --json')
    sub = parser.add_subparsers(dest='cmd', required=True)

    common = argparse.ArgumentParser(add_help=False)
    add_common(common)

    p = sub.add_parser('list', parents=[common], help='列出串口')
    p.set_defaults(func=cmd_list, need_ser=False)
    p = sub.add_parser('detect', parents=[common], help='自动识别串口')
    p.set_defaults(func=cmd_detect, need_ser=False)

    p = sub.add_parser('enter', parents=[common], help='进入控制模式')
    p.set_defaults(func=cmd_enter)
    p = sub.add_parser('exit', parents=[common], help='退出控制模式')
    p.set_defaults(func=cmd_exit)

    p = sub.add_parser('press', aliases=['single', 'tap'], parents=[common],
                       help='按一下（ENTER + 按住 + 松开 + EXIT）')
    p.add_argument('--keys', nargs='*', default=[], help='如 L_up,R_right')
    p.add_argument('--joy-l', nargs=2, type=int, metavar=('LX', 'LY'))
    p.add_argument('--joy-r', nargs=2, type=int, metavar=('RX', 'RY'))
    p.add_argument('--hold', type=float, default=0.2)
    p.add_argument('--gap', type=float, default=0.05)
    p.add_argument('--stay', action='store_true',
                   help='兼容旧参数：现在默认就不退出控制模式')
    p.add_argument('--exit', action='store_true',
                   help='命令结束后发送 EXIT（默认保持控制模式，最后统一 exit）')
    p.add_argument('--no-enter', action='store_true', help='不发送 ENTER（已经进入控制）')
    p.set_defaults(func=cmd_press)

    p = sub.add_parser('run', parents=[common], help='持续控制一段时间')
    p.add_argument('--keys', nargs='*', default=[])
    p.add_argument('--joy-l', nargs=2, type=int, metavar=('LX', 'LY'))
    p.add_argument('--joy-r', nargs=2, type=int, metavar=('RX', 'RY'))
    p.add_argument('--duration', type=float, default=1.0, help='<=0 表示直到 Ctrl+C')
    p.add_argument('--interval', type=float, default=0.05)
    p.add_argument('--top', nargs='*', default=None, help='顶部圆：t0..t3')
    p.add_argument('--levers', nargs='*', default=None, help='拨杆向上：l0..l3')
    p.add_argument('--knob-l', type=int, default=None)
    p.add_argument('--knob-r', type=int, default=None)
    p.add_argument('--no-enter', action='store_true')
    p.add_argument('--no-exit', action='store_true',
                   help='兼容旧参数：现在默认就不退出控制模式')
    p.add_argument('--exit', action='store_true',
                   help='结束后发送 EXIT（默认保持控制模式）')
    p.set_defaults(func=cmd_run)

    p = sub.add_parser('aux', parents=[common],
                       help='持续发送顶部圆/拨杆/旋钮（可同时带按键和摇杆）')
    p.add_argument('--top', nargs='*', default=None, help='顶部圆按下：t0..t3')
    p.add_argument('--levers', nargs='*', default=None, help='拨杆向上：l0..l3')
    p.add_argument('--knob-l', type=int, default=50)
    p.add_argument('--knob-r', type=int, default=50)
    p.add_argument('--keys', nargs='*', default=[])
    p.add_argument('--joy-l', nargs=2, type=int, metavar=('LX', 'LY'))
    p.add_argument('--joy-r', nargs=2, type=int, metavar=('RX', 'RY'))
    p.add_argument('--duration', type=float, default=1.0, help='<=0 表示直到 Ctrl+C')
    p.add_argument('--interval', type=float, default=0.05)
    p.add_argument('--no-enter', action='store_true')
    p.add_argument('--no-exit', action='store_true',
                   help='兼容旧参数：现在默认就不退出控制模式')
    p.add_argument('--exit', action='store_true',
                   help='结束后发送 EXIT（默认保持控制模式）')
    p.set_defaults(func=cmd_aux)

    p = sub.add_parser('seq', parents=[common], help='按 JSON 步骤序列执行')
    p.add_argument('--steps', help='JSON 字符串')
    p.add_argument('--file', help='JSON 文件路径')
    p.add_argument('--stay', action='store_true',
                   help='兼容旧参数：现在默认就不退出控制模式')
    p.add_argument('--exit', action='store_true',
                   help='结束后发送 EXIT（默认保持控制模式）')
    p.add_argument('--no-enter', action='store_true')
    p.set_defaults(func=cmd_seq)

    p = sub.add_parser('reset', parents=[common], help='一键复位：重启或回 HOME')
    p.add_argument('--home', action='store_true', help='只回 HOME，不重启 ESP')
    p.add_argument('--no-enter', action='store_true', help='已经进入控制模式，不再发 ENTER')
    p.set_defaults(func=cmd_reset)

    p = sub.add_parser('goto', parents=[common], help='一键跳到指定页面')
    p.add_argument('page', help='页面名或 ID，如 settings/modules/home')
    p.add_argument('--item', type=lambda s: int(s, 0), default=0,
                   help='module_detail 的模块号')
    p.add_argument('--no-enter', action='store_true')
    p.add_argument('--exit', action='store_true', help='执行后发送 EXIT')
    p.set_defaults(func=cmd_goto)

    p = sub.add_parser('set', parents=[common], help='一键修改参数')
    p.add_argument('param', help='参数名或 ID，如 tone/backlight/rf24_ch')
    p.add_argument('value', help='数值，可用 0x 前缀')
    p.add_argument('--no-enter', action='store_true')
    p.add_argument('--exit', action='store_true', help='执行后发送 EXIT')
    p.set_defaults(func=cmd_set)

    p = sub.add_parser('raw', parents=[common], help='发送原始十六进制字节')
    p.add_argument('hex_bytes', nargs='+')
    p.set_defaults(func=cmd_raw)

    p = sub.add_parser('query', aliases=['q'], parents=[common],
                       help='查询固件参数（开机次数/重启原因/运行时长等）')
    p.add_argument('name', help='参数名或 ID：' + '/'.join(QUERY_IDS))
    p.add_argument('--timeout', type=float, default=1.2, help='等待回复秒数')
    p.set_defaults(func=cmd_query)

    p = sub.add_parser('logs', parents=[common], help='只读串口日志 N 秒')
    p.add_argument('--seconds', type=float, default=3.0)
    p.set_defaults(func=cmd_logs)

    p = sub.add_parser('screenshot', parents=[common], aliases=['scr'],
                       help='TFT 截屏（同时存 SD 卡 /sdcard/screenshots/ 和本地 PNG）')
    script_dir = Path(__file__).resolve().parent
    p.add_argument('--out-dir', default=str(script_dir / 'TFT截屏'),
                   help='本地输出目录（默认 python_tools/TFT截屏）')
    p.add_argument('--verbose', '-v', action='store_true')
    p.set_defaults(func=cmd_screenshot)
    p = sub.add_parser('view', parents=[common], help='打开最新截屏 PNG')
    script_dir = Path(__file__).resolve().parent
    p.add_argument('--out-dir', default=str(script_dir / 'TFT截屏'))
    p.set_defaults(func=cmd_view, need_ser=False)



    p = sub.add_parser('mail-send', parents=[common], help='进入邮件设置页并触发发送测试邮件')
    p.set_defaults(func=cmd_mail_send)

    p = sub.add_parser('mail-info', parents=[common], aliases=['mail'], help='读邮件配置状态（不显示授权码）')
    p.set_defaults(func=cmd_mail_info)

    p = sub.add_parser('serve', parents=[common], help='启动本地 HTTP server')
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--http-port', type=int, default=8765)
    p.set_defaults(func=cmd_serve, need_ser=False)

    args = parser.parse_args()
    JSON_OUT = bool(args.json)

    try:
        args.func(args)
    except ValueError as e:
        fail(str(e), 3)
    except KeyboardInterrupt:
        sys.exit(130)


if __name__ == '__main__':
    main()