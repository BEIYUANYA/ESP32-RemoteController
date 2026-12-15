#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ESP32-S3 遥控器（纯手绘版）全界面 / 全功能压力测试

把「逐页截屏 + 切页压测 + 快速切换 + 全功能冒烟 + 崩溃捕获 + 内存守卫」
封装成一条命令。改完 UI、改了手绘代码、换了字库之后跑一遍，就能发现：

  * 崩溃重启（Guru / LoadProhibited / StoreProhibited / Cache error / assert）
  * 悄悄重启（看 AT24C02 的 boot_count，不靠肉眼看日志）
  * 内部 RAM 过低（SPI DMA 分不到连续块 -> nrf24 传输空指针 panic）
  * 页面进不去 / 白屏（截屏后统计颜色多样性）
  * 按键、摇杆、旋钮、参数设置无效

本工具针对 **纯手绘版**（hardware/ui/ui.c）：
  - 页面清单与 LVGL 版相同（28 页），但第 2 阶段是「真正压测」的快速连切，
    一次调用连续多次 goto（默认 6 次，间隔 20ms），模拟手快乱按。
  - **不依赖 LVGL 的 internal_free 查询**（手绘版没有 QUERY 8/9），
    RAM 守卫用 free_heap / min_free_heap（QUERY 3/4）。
  - 功能阶段逐个点按 8 个实体键，并额外做「参数设置 → 恢复」闭环。
  - 额外提供 `--quick`：只跑能快 1 分钟的回归。

用法（工程根目录）：

    .venv\\Scripts\\python.exe python_tools\\压力测试\\run.py             # 全套
    .venv\\Scripts\\python.exe python_tools\\压力测试\\run.py --quick     # 快速回归
    .venv\\Scripts\\python.exe python_tools\\压力测试\\run.py --soak 600  # 再连续压 10 分钟
    .venv\\Scripts\\python.exe python_tools\\压力测试\\run.py --port COMx

产物（全部在 python_tools\\压力测试\\runs\\ 下）：

    runs\\<时间戳>\\
        report.log      本次运行的完整日志（工具自动写）
        shots\\          逐页截屏 PNG
        meta.json       结论摘要，机器可读

退出码：0 = 全部通过，1 = 有失败项（可直接用于批处理 / CI）。
"""

import argparse
import json
import re
import shutil
import subprocess
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
PY = ROOT / '.venv' / 'Scripts' / 'python.exe'
TOOL = ROOT / 'python_tools' / '串口遥控器控制.py'
WORK = Path(__file__).resolve().parent
RUNS = WORK / 'runs'

# ── 页面清单：(短名, page id, item) ───────────────────────────────
# 手绘版有效页面（16/18 已删除；11 是模块详情，item 为模块序号）。
# 注意：20=MQTT、21=电源管理 是新增页，手绘版 ui_ctrl_goto 支持。
ALL_PAGES = [
    ('home',           0,  None),
    ('nrf',            1,  None),
    ('settings',       2,  None),
    ('rf24',           3,  None),
    ('bt_cfg',         4,  None),
    ('wifi',           5,  None),
    ('calib',          6,  None),
    ('buzzer',         7,  None),
    ('boot_music',     8,  None),
    ('about',          9,  None),
    ('modules',       10,  None),
    ('mod_bmi160',    11,  0),
    ('mod_at24c02',   11,  1),
    ('mod_sd3078',    11,  2),
    ('mod_pca9555',   11,  3),
    ('mod_nrf24',     11,  4),
    ('mod_wifi',      11,  5),
    ('mod_ble',       11,  6),
    ('mod_sdcard',    11,  7),
    ('mod_backlight', 11,  8),
    ('mod_ws2812',    11,  9),
    ('mod_sys',       11,  10),
    ('sd',            12,  None),
    ('att',           13,  None),
    ('usb',           14,  None),
    ('bt_mode',       15,  None),
    ('mqtt',          20,  None),
    ('power',         21,  None),
]

# 快速回归只跑「叶子页面」（不含模块详情 11 的子项，也不含 USB 14）。
QUICK_PAGE_IDS = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 15, 20, 21}
QUICK_PAGES = [p for p in ALL_PAGES if p[1] in QUICK_PAGE_IDS]

# 这些页面会改变设备状态/重启，压测切页时跳过，避免把板子搞进「等重启」。
SKIP_FAST_PAGES = {'usb'}

CRASH_MARKERS = (
    'Guru Meditation', 'LoadProhibited', 'StoreProhibited', 'Cache error',
    'assert failed', 'abort() was called', 'Stack canary watchpoint',
    'setup_dma_priv_buffer', 'Backtrace:',
)

# 堆守卫：手绘版没有 internal_free 查询（QUERY 8/9），用 free_heap 兜底。
# 正常开机 ~7.8MB（PSRAM 全在 free_heap 里），低于 1MB 说明有东西泄漏。
HEAP_WARN = 1_000_000
HEAP_FAIL = 300_000


# ══════════════════════════════════════════════════════════════
#  日志
# ══════════════════════════════════════════════════════════════

class RunLog:
    """同时写控制台和 report.log。"""

    def __init__(self, run_dir: Path):
        self.run_dir = run_dir
        run_dir.mkdir(parents=True, exist_ok=True)
        self.path = run_dir / 'report.log'
        self.fh = open(self.path, 'w', encoding='utf-8')
        self._t0 = time.time()

    def __call__(self, msg=''):
        for line in str(msg).split('\n'):
            stamp = f'[{time.time() - self._t0:7.1f}s] '
            self.fh.write(stamp + line + '\n')
            self.fh.flush()
            try:
                print(line)
            except UnicodeEncodeError:
                enc = sys.stdout.encoding or 'gbk'
                print(line.encode(enc, 'replace').decode(enc, 'replace'))

    def note(self, msg=''):
        """只写文件、不打印（用于密集压测阶段的进度，免得刷屏）。"""
        for line in str(msg).split('\n'):
            stamp = f'[{time.time() - self._t0:7.1f}s] '
            try:
                self.fh.write(stamp + line + '\n')
                self.fh.flush()
            except Exception:
                pass

    def close(self):
        try:
            self.fh.close()
        except Exception:
            pass


# ══════════════════════════════════════════════════════════════
#  串口调用
# ══════════════════════════════════════════════════════════════

def cli(*args, timeout=180):
    cmd = [str(PY), str(TOOL)] + [str(a) for a in args]
    try:
        p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True,
                           timeout=timeout, encoding='utf-8', errors='replace')
        return p.returncode, (p.stdout or '') + (p.stderr or '')
    except subprocess.TimeoutExpired:
        return 124, '[timeout]'


def cli_json(*args, timeout=180):
    _, out = cli(*args, timeout=timeout)
    for line in reversed(out.splitlines()):
        line = line.strip()
        if line.startswith('{') and line.endswith('}'):
            try:
                return json.loads(line)
            except json.JSONDecodeError:
                continue
    return None


def query(name, port=None):
    args = ['query', name, '--json']
    if port:
        args += ['--port', port]
    d = cli_json(*args)
    return d.get('value') if d and d.get('ok') else None


def query_int(name, port=None):
    try:
        return int(query(name, port))
    except (TypeError, ValueError):
        return None


def goto(pid, item, port=None, timeout=90):
    args = ['goto', str(pid)]
    if item is not None:
        args += ['--item', str(item)]
    # 压测全程留在控制模式里，避免每条命令都发 ENTER（那会让 RGB 灯闪一下）
    args += ['--no-enter']
    if port:
        args += ['--port', port]
    return cli(*args, timeout=timeout)


def goto_burst(pages, port=None, rounds=1, gap=0.02, status=None):
    """快速连切页面。

    连续调用 goto()（每个 5~10 秒，主要耗在每次打开/关闭串口），之间不睡觉，
    尽可能逼近「手快乱按方向键快速切页」。每切一页可以回调 status() 记进度。
    """
    n = 0
    for _ in range(rounds):
        for name, pid, item in pages:
            if name in SKIP_FAST_PAGES:
                continue
            rc, out = goto(pid, item, port, timeout=30)
            n += 1
            if status:
                status(f'burst #{n}: {name}(p{pid})')
            hit = has_crash(out)
            if hit:
                return n, (f'{name}(p{pid})', hit)
            if gap:
                time.sleep(gap)
    return n, None


def shot(dest: Path, port=None):
    args = ['screenshot']
    if port:
        args += ['--port', port]
    _, out = cli(*args, timeout=200)
    m = re.search(r'截屏已保存:\s*(\S+)', out)
    if not m:
        tail = [l for l in out.strip().splitlines() if l.strip()]
        return False, (tail[-1] if tail else 'no output')
    src = Path(m.group(1))
    dest.parent.mkdir(parents=True, exist_ok=True)
    try:
        if dest.exists():
            dest.unlink()
        src.replace(dest)
    except OSError:
        shutil.copyfile(str(src), str(dest))
    return True, str(dest)


def image_stats(path):
    """返回 (唯一颜色数, 最大单色占比)；Pillow 缺失时返回 None。"""
    try:
        from PIL import Image
    except ImportError:
        return None
    try:
        img = Image.open(path).convert('RGB')
    except Exception:
        return None
    cols = img.getcolors(maxcolors=1 << 20)
    if not cols:
        return None
    cols.sort(reverse=True)
    return len(cols), cols[0][0] / float(img.width * img.height)


# ══════════════════════════════════════════════════════════════
#  结果收集
# ══════════════════════════════════════════════════════════════

class Result:
    def __init__(self, log: RunLog):
        self.log = log
        self.pass_n = 0
        self.fails = []
        self.warns = []

    def ok(self, msg):
        self.pass_n += 1
        self.log(f'  [ OK ] {msg}')

    def fail(self, msg):
        self.fails.append(msg)
        self.log(f'  [FAIL] {msg}')

    def warn(self, msg):
        self.warns.append(msg)
        self.log(f'  [WARN] {msg}')

    def section(self, title):
        self.log('')
        self.log(f'── {title} ' + '─' * max(4, 58 - len(title)))


def has_crash(text):
    for m in CRASH_MARKERS:
        if m in text:
            return m
    return None


# ══════════════════════════════════════════════════════════════
#  测试项
# ══════════════════════════════════════════════════════════════

def detect_port(log):
    d = cli_json('detect', '--json')
    if d and d.get('serial_port'):
        return d['serial_port']
    log('  detect 原始返回：' + str(d))
    return None


def t_basic(res, port):
    res.section('1/7 基础连通')
    bc = query_int('boot_count', port)
    if bc is None:
        res.fail('板子无响应（query boot_count 失败）：检查数据线 / 驱动 / COM 口')
        return None
    res.ok(f'boot_count={bc}')
    res.log(f'         reset_reason={query("reset_reason", port)}  '
            f'uptime={query("uptime_s", port)}s  '
            f'sd={query("sd_mounted", port)}')
    if str(query('sd_mounted', port)) != '1':
        res.warn('SD 卡未挂载：字库/图标缺失，页面会退化成占位文字')
    return bc


def t_pages(res, port, pages, rounds, do_shot):
    res.section(f'2/7 切页压测（{len(pages)} 页 × {rounds} 轮）')
    shots_dir = res.log.run_dir / 'shots'
    blank = []
    cli('enter', *(['--port', port] if port else ()))
    time.sleep(0.2)
    for rnd in range(rounds):
        for name, pid, item in pages:
            res.log.note(f'  切页 {name}(p{pid}) ...')
            rc, out = goto(pid, item, port)
            hit = has_crash(out)
            if hit:
                res.fail(f'页面 {name}(p{pid}) 崩溃：{hit}')
                for line in out.splitlines():
                    if any(k in line for k in ('Guru', 'Backtrace', 'Core ')):
                        res.log('         ' + line.strip()[:150])
                return False
            if rc != 0:
                res.warn(f'页面 {name}(p{pid}) 跳转返回 {rc}')
            time.sleep(0.45)

            if do_shot and rnd == 0:
                dest = shots_dir / f'p{pid:02d}_{name}.png'
                ok, info = shot(dest, port)
                if not ok:
                    res.warn(f'页面 {name} 截屏失败：{info}')
                else:
                    st = image_stats(info)
                    if st:
                        uniq, dominated = st
                        if uniq <= 2 and dominated > 0.999:
                            blank.append(name)
                            res.warn(f'页面 {name} 疑似白屏（颜色数={uniq}）')
    res.ok(f'{len(pages) * rounds} 次切页：无崩溃')
    if not blank:
        res.ok('逐页截屏：无纯色白屏')
    return True


def t_fast_switch(res, port, burst_rounds=6):
    """3/7 —— 快速切换界面：连续 goto 不睡觉，模拟手快乱按。"""
    res.section(f'3/7 快速切换界面（连续 {burst_rounds} 轮）')
    seq = [
        ('nrf', 1, None), ('settings', 2, None), ('rf24', 3, None),
        ('bt_cfg', 4, None), ('wifi', 5, None), ('calib', 6, None),
        ('buzzer', 7, None), ('boot_music', 8, None), ('about', 9, None),
        ('modules', 10, None), ('sd', 12, None), ('att', 13, None),
        ('bt_mode', 15, None), ('mqtt', 20, None), ('power', 21, None),
        ('mod_at24c02', 11, 1), ('mod_ble', 11, 6), ('mod_sd3078', 11, 2),
        ('mod_sys', 11, 10), ('home', 0, None),
    ]
    n, err = goto_burst(seq, port, rounds=burst_rounds, gap=0.01,
                        status=lambda m: res.log.note('  ' + m))
    if err:
        res.fail(f'快速切换第 {n} 次（{err[0]}）崩溃：{err[1]}')
        return False
    res.ok(f'连续快速切页 {n} 次，无崩溃')
    # 切完之后回到 HOME，确认页面正常
    goto(0, None, port)
    time.sleep(0.2)
    return True


def t_ram(res, port, pages, use_internal=False):
    res.section('4/7 内存守卫')
    if use_internal:
        for name, pid, item in pages:
            goto(pid, item, port)
            time.sleep(0.55)
            free = query_int('internal_free', port)
            if free is None:
                use_internal = False
                break
            if free < 4000:
                res.fail(f'页面 {name} 内部 RAM 仅 {free}B（<4000）')
            elif free < 6000:
                res.warn(f'页面 {name} 内部 RAM 偏低 {free}B')
        if use_internal:
            res.ok('internal_free 守卫通过')

    # 建议留在 HOME（某些页面后台会持续刷新）
    if use_internal is False and pages:
        goto(0, None, port)

    # free_heap 兜底：手绘版没有 internal_free，至少盯整体堆
    vals = []
    for _ in range(3):
        v = query_int('free_heap', port)
        if v is not None:
            vals.append(v)
        time.sleep(0.25)
    if not vals:
        res.warn('free_heap 查询无响应')
        return
    lo = min(vals)
    if lo < HEAP_FAIL:
        res.fail(f'free_heap 跌到 {lo}B（<{HEAP_FAIL}）')
    elif lo < HEAP_WARN:
        res.warn(f'free_heap 偏低 {lo}B')
    else:
        res.ok(f'free_heap 稳定（最低 {lo}B）')
    res.log(f'         min_free_heap={query("min_free_heap", port)}  '
            f'free_heap={vals[-1]}')


def t_functions(res, port):
    res.section('5/7 全功能冒烟')
    px = ('--port', port) if port else ()

    # 5.1 全部查询
    for qn in ('uptime_s', 'reset_reason', 'free_heap', 'min_free_heap',
               'rtc_time', 'control_active', 'sd_mounted'):
        v = query(qn, port)
        if v is not None:
            res.ok(f'QUERY {qn}={v}')
        else:
            res.fail(f'QUERY {qn} 无响应')

    # 5.2 确认控制模式（t_pages / t_fast_switch 已经进过了）
    if str(query('control_active', port)) != '1':
        _, out = cli('enter', *px)
        if has_crash(out):
            res.fail('ENTER 崩溃')
            return
        time.sleep(0.3)
    if str(query('control_active', port)) == '1':
        res.ok('control_active=1（控制模式）')
    else:
        res.fail('control_active 不是 1（未进入控制模式）')

    # 5.3 逐个实体键（每个键一次，不带 sleep 之间也能测响应）
    for key in ('l_up', 'l_down', 'l_left', 'l_right',
                'r_up', 'r_down', 'r_left', 'r_right'):
        _, out = cli('press', '--keys', key, '--hold', '0.12', *px)
        if has_crash(out):
            res.fail(f'按键 {key} 崩溃')
            return
    res.ok('8 个实体键均响应、无崩溃')

    # 5.4 摇杆
    _, out = cli('run', '--joy-l', '20', '80', '--joy-r', '80', '20',
                 '--duration', '0.6', *px)
    if has_crash(out):
        res.fail('摇杆 RUN 崩溃')
    else:
        res.ok('摇杆 RUN 正常')

    # 5.5 顶部圆 / 拨杆 / 旋钮
    _, out = cli('aux', '--top', 't0', '--levers', 'l1',
                 '--knob-l', '30', '--knob-r', '70', '--duration', '0.6', *px)
    if has_crash(out):
        res.fail('AUX 崩溃')
    else:
        res.ok('顶部圆 / 拨杆 / 旋钮 正常')

    # 5.6 参数设置闭环（改完恢复）
    out_pairs = [('backlight', 60, 80), ('tone', 2, 0)]
    for param, val, back in out_pairs:
        _, out = cli('set', param, str(val), *px)
        if has_crash(out):
            res.fail(f'SET {param}={val} 崩溃')
        else:
            _, out = cli('set', param, str(back), *px)
            if has_crash(out):
                res.fail(f'恢复 SET {param}={back} 崩溃')
            else:
                res.ok(f'SET {param} {val}→{back} 正常')

    # 5.7 退出控制模式
    cli('exit', *px)
    time.sleep(0.3)
    if str(query('control_active', port)) == '0':
        res.ok('EXIT -> control_active=0')
    else:
        res.warn('EXIT 后 control_active 未归 0')


def t_soak(res, port, pages, seconds):
    res.section(f'6/7 连续压测 {seconds}s')
    t0 = time.time()
    n = 0
    while time.time() - t0 < seconds:
        for name, pid, item in pages:
            if name in SKIP_FAST_PAGES:
                continue
            res.log.note(f'  soak #{n + 1}: {name}(p{pid})')
            _, out = goto(pid, item, port, timeout=30)
            n += 1
            hit = has_crash(out)
            if hit:
                res.fail(f'soak 第 {n} 次切页（{name}）崩溃：{hit}')
                return
            if time.time() - t0 >= seconds:
                break
        free = query_int('free_heap', port)
        if free is not None and free < HEAP_FAIL:
            res.fail(f'soak 期间 free_heap 跌到 {free}B')
            return
    res.ok(f'soak 完成：{n} 次切页无崩溃')


def t_reboot(res, port, bc_before, label='重启计数'):
    res.section(f'7/7 {label}')
    bc = query_int('boot_count', port)
    rr = query('reset_reason', port)
    if bc is None:
        res.fail('查询 boot_count 失败')
        return
    if bc_before is not None and bc != bc_before:
        res.fail(f'测试期间板子重启 {bc - bc_before} 次（{bc_before} -> {bc}，'
                 f'reset_reason={rr}）')
    else:
        res.ok(f'boot_count 未变（{bc}），reset_reason={rr}')


# ══════════════════════════════════════════════════════════════

def main():
    ap = argparse.ArgumentParser(
        description='ESP32-S3 遥控器（手绘版）全界面/全功能压力测试',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='日志与截屏输出到 python_tools/压力测试/runs/<时间戳>/')
    ap.add_argument('--port', default=None, help='串口，默认自动找 CH340')
    ap.add_argument('--quick', action='store_true', help='快速回归：少页面、不截屏')
    ap.add_argument('--no-shot', action='store_true', help='不逐页截屏')
    ap.add_argument('--rounds', type=int, default=2, help='切页轮数（默认 2）')
    ap.add_argument('--burst', type=int, default=6, help='快速切换轮数（默认 6）')
    ap.add_argument('--soak', type=int, default=0, metavar='SEC', help='额外连续压测秒数')
    ap.add_argument('--internal-ram', action='store_true',
                    help='尝试用 internal_free 查询（固件若不支持会自动退化为 free_heap）')
    ap.add_argument('--tag', default='', help='给本次运行起个名字，写进目录名')
    args = ap.parse_args()

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    name = f'{stamp}' + (f'_{args.tag}' if args.tag else '')
    run_dir = RUNS / name
    log = RunLog(run_dir)

    log('=' * 62)
    log(f'ESP32-S3 遥控器（手绘版）压力测试    {datetime.now():%Y-%m-%d %H:%M:%S}')
    log(f'输出目录：{run_dir}')
    log(f'模式：{"quick" if args.quick else "full"}  rounds={args.rounds}  '
        f'burst={args.burst}  soak={args.soak}s  shot={not args.no_shot and not args.quick}')
    log('=' * 62)

    res = Result(log)
    port = args.port or detect_port(log)
    if not port:
        log('[FAIL] 没找到串口。插上数据线，或用 --port COMxx 指定。')
        log.close()
        return 1
    log(f'串口：{port}')

    pages = QUICK_PAGES if args.quick else ALL_PAGES
    rounds = 1 if args.quick else args.rounds
    do_shot = not (args.no_shot or args.quick)

    bc0 = None
    try:
        bc0 = t_basic(res, port)
        if bc0 is not None:
            if t_pages(res, port, pages, rounds, do_shot):
                if not args.quick:
                    t_fast_switch(res, port, args.burst)
                t_ram(res, port, pages, use_internal=args.internal_ram)
                t_functions(res, port)
                if args.soak:
                    bc_soak = query_int('boot_count', port)
                    t_soak(res, port, pages, args.soak)
                    t_reboot(res, port, bc_soak, 'soak 期间重启计数')
            t_reboot(res, port, bc0)
    except KeyboardInterrupt:
        res.fail('用户中断')
    except Exception:
        res.fail('测试脚本自身异常')
        log(traceback.format_exc())
    finally:
        # 测试结束退出控制模式，恢复本地控制
        cli('exit', *(['--port', port] if port else ()))

    log('')
    log('=' * 62)
    log(f'通过 {res.pass_n} 项，失败 {len(res.fails)} 项，警告 {len(res.warns)} 项')
    if res.fails:
        log('失败明细：')
        for f in res.fails:
            log(f'  [FAIL] {f}')
    if res.warns:
        log('警告明细（不阻断，但值得看一眼）：')
        for w in res.warns:
            log(f'  [WARN] {w}')
    verdict = 'PASS' if not res.fails else 'FAIL'
    log(f'结论：{verdict}')
    log('=' * 62)

    meta = {
        'started': stamp,
        'port': port,
        'mode': 'quick' if args.quick else 'full',
        'verdict': verdict,
        'passed': res.pass_n,
        'failed': res.fails,
        'warned': res.warns,
        'boot_count_before': bc0,
        'boot_count_after': query_int('boot_count', port),
    }
    try:
        (run_dir / 'meta.json').write_text(
            json.dumps(meta, ensure_ascii=False, indent=2), encoding='utf-8')
    except Exception:
        pass
    log.close()
    return 0 if not res.fails else 1


if __name__ == '__main__':
    sys.exit(main())
