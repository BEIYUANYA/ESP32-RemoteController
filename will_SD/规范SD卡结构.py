#!/usr/bin/env python3
"""
规范SD卡结构.py —— 检查/整理遥控器 SD 卡的文件结构

固件按固定路径读字库、图标、曲谱和配置，这个脚本负责：
  1. 检查目录和必需文件是否齐全；
  2. 校验 .fnt 字库头、大小、CRC，.img 图标头和大小；
  3. 检查 audio/list.txt 引用的曲谱是否存在、格式是否正常；
  4. 检查 wifi.cfg / bt_remote.cfg / buzzer.txt 的基本格式（不打印密码）；
  5. --fix：创建缺失目录、规范图标文件名；
  6. --backup-legacy：把固件已不读的旧文件/重复图标移到备份目录（不删除）。

运行范围就是本程序所在的根目录（把它放在 SD 卡根目录运行即可），
不需要指定盘符，也不会去扫描别的盘。

用法：
    python 规范SD卡结构.py                  # 只检查当前目录
    python 规范SD卡结构.py --fix            # 创建缺失目录 / 规范图标名
    python 规范SD卡结构.py --fix --backup-legacy
    python 规范SD卡结构.py --fix --move-previews
    python 规范SD卡结构.py --json

退出码：0 = 没有错误（允许警告）；1 = 有错误；2 = 参数/安全限制。
"""

import argparse
import ctypes
import json
import os
import re
import shutil
import struct
import sys
import time
import zlib
from pathlib import Path

# Windows 控制台默认 GBK，中文报告统一按 UTF-8 输出
try:
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

ROOT = Path(__file__).resolve().parent

DIRS = [
    "assets", "assets/fonts", "assets/icons", "assets/audio",
    "config", "logs", "screenshots", "firmware",
]

# 固件 s_home_file[] 实际使用的名字（FAT 不区分大小写，但规范统一小写）
CANON_ICONS = ["rf24", "bt", "mqtt", "pc", "sd", "att", "set"]
OPTIONAL_ICONS = ["wifi", "mouse"]          # wifi=顶栏，mouse=旧图标
LEGACY_ICON_MAP = {
    "MQTT.img": "mqtt.img",
    "sd卡.img": "sd.img",
    "陀螺仪.img": "att.img",
}
ROOT_LEGACY = ["config.json", "wifi.txt", "macro"]
FONT_REQUIRED = {"cjk16.fnt": (16, 16), "cjk24.fnt": (24, 24)}
FONT_OPTIONAL = ["cjk24_extra.fnt", "cjk24_merged.fnt"]

ICON_W, ICON_H = 170, 320
ICON_BYTES = 12 + ICON_W * ICON_H * 2

ISSUES = []
FIXES = []


def add(level, area, path, msg, fixable=False):
    ISSUES.append({
        "level": level,           # OK / WARN / ERR
        "area": area,
        "path": str(path),
        "message": msg,
        "fixable": bool(fixable),
    })


def ok(area, path, msg):
    add("OK", area, path, msg)


def warn(area, path, msg, fixable=False):
    add("WARN", area, path, msg, fixable)


def err(area, path, msg, fixable=False):
    add("ERR", area, path, msg, fixable)


# ---------------- 文件系统 / 目标探测 ----------------

def _win_volume_info(root):
    """返回 (fs_name, drive_type)。drive_type: 2=可移动。非 Windows 返回 ('', 0)。"""
    if os.name != "nt":
        return "", 0
    try:
        kernel32 = ctypes.windll.kernel32
        fs = ctypes.create_unicode_buffer(261)
        label = ctypes.create_unicode_buffer(261)
        serial = ctypes.c_uint32()
        maxlen = ctypes.c_uint32()
        flags = ctypes.c_uint32()
        okv = kernel32.GetVolumeInformationW(
            ctypes.c_wchar_p(root), label, 261,
            ctypes.byref(serial), ctypes.byref(maxlen),
            ctypes.byref(flags), fs, 261)
        dtype = kernel32.GetDriveTypeW(ctypes.c_wchar_p(root))
        return (fs.value if okv else ""), int(dtype)
    except Exception:
        return "", 0


def target_info(target):
    info = {"path": str(target), "is_drive_root": False,
            "fs": "", "drive_type": 0, "total": 0, "free": 0}
    try:
        resolved = target.resolve()
        info["path"] = str(resolved)
        info["is_drive_root"] = (os.name == "nt" and resolved.parent == resolved)
        if info["is_drive_root"]:
            root = str(resolved)
            if not root.endswith("\\"):
                root += "\\"
            info["fs"], info["drive_type"] = _win_volume_info(root)
        du = shutil.disk_usage(str(resolved))
        info["total"], info["free"] = du.total, du.free
    except Exception as e:
        info["error"] = str(e)
    return info


# ---------------- 名字处理 ----------------

def list_entries(d):
    try:
        return {p.name: p for p in d.iterdir()}
    except Exception:
        return {}


def find_ci(d, name):
    """FAT 不区分大小写：按目录真实条目找同名文件。"""
    for n, p in list_entries(d).items():
        if n.lower() == name.lower():
            return p
    return None


def norm_icon_name(name):
    low = name.lower()
    return low[:-4] if low.endswith(".img") else low


# ---------------- 校验 ----------------

def check_font(path, expect_wh, required):
    area = "字库"
    if not path:
        (err if required else warn)(area, "-", f"缺少 {expect_wh[0]} 号字库", True)
        return
    try:
        data = path.read_bytes()
    except Exception as e:
        err(area, path, f"读不了：{e}")
        return

    if len(data) < 32 or data[:4] != b"FNT1":
        err(area, path, "文件头不是 FNT1")
        return

    version, = struct.unpack_from("<H", data, 4)
    bpp = data[6]
    gw, gh = data[7], data[8]
    count, = struct.unpack_from("<H", data, 10)
    index_off, = struct.unpack_from("<I", data, 12)
    data_off, = struct.unpack_from("<I", data, 16)
    crc_stored, = struct.unpack_from("<I", data, 28)

    if version != 1 or bpp != 1 or index_off != 32:
        err(area, path, f"头字段不支持：ver={version} bpp={bpp} index_off={index_off}")
        return
    if (gw, gh) != expect_wh:
        err(area, path, f"字模尺寸 {gw}x{gh}，期望 {expect_wh[0]}x{expect_wh[1]}")
        return
    stride = (gw + 7) // 8
    per = stride * gh
    expected = data_off + count * per
    if expected != len(data):
        err(area, path, f"文件大小 {len(data)} != 头里的 {expected}")
        return
    if index_off + count * 8 > data_off:
        err(area, path, "索引区和字模区重叠")
        return

    # 固件 CRC：整个文件，头里 CRC 字段清零
    masked = bytearray(data)
    masked[28:32] = b"\x00\x00\x00\x00"
    crc_calc = zlib.crc32(bytes(masked)) & 0xFFFFFFFF
    if crc_calc != crc_stored:
        err(area, path,
            f"CRC 不符：文件 0x{crc_calc:08X}，头里 0x{crc_stored:08X}")
        return

    ok(area, path, f"{gw}x{gh} {count} 字，CRC 0x{crc_stored:08X}")


def check_icon(path):
    area = "图标"
    try:
        with path.open("rb") as f:
            head = f.read(12)
            if len(head) < 12 or head[:4] != b"IMG1":
                err(area, path, "文件头不是 IMG1")
                return
            w, h = struct.unpack_from("<HH", head, 4)
            fmt = head[8]
            size = path.stat().st_size
    except Exception as e:
        err(area, path, f"读不了：{e}")
        return
    if fmt != 2:
        warn(area, path, f"fmt={fmt}，固件按 RGB565 处理，建议 2")
    expected = 12 + w * h * 2
    if size != expected:
        err(area, path, f"大小 {size} != 12 + {w}x{h}x2 = {expected}")
        return
    if (w, h) != (ICON_W, ICON_H):
        warn(area, path, f"{w}x{h}，首页整屏图建议 {ICON_W}x{ICON_H}")
        return
    ok(area, path, f"{w}x{h} RGB565")


def check_audio(dir_):
    area = "曲谱"
    if not dir_.is_dir():
        warn(area, dir_, "缺少 assets/audio 目录", True)
        return
    listf = find_ci(dir_, "list.txt")
    if not listf:
        warn(area, dir_ / "list.txt", "缺少 list.txt，设置里没有曲目", True)
        return

    try:
        lines = listf.read_text(encoding="utf-8", errors="replace").splitlines()
    except Exception as e:
        err(area, listf, f"读不了：{e}")
        return

    listed = []
    missing = []
    bad = []
    for ln, line in enumerate(lines, 1):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        parts = line.split("\t")
        if len(parts) < 2 or not parts[0].strip():
            bad.append(f"第 {ln} 行缺文件名/Tab/中文名")
            continue
        name = parts[0].strip()
        if not name.lower().endswith(".txt"):
            bad.append(f"第 {ln} 行不是 .txt")
            continue
        listed.append(name)
        p = find_ci(dir_, name)
        if not p:
            missing.append(name)
            continue
        # 抽查第一行非注释格式
        try:
            for l2 in p.read_text(encoding="utf-8", errors="replace").splitlines():
                l2 = l2.strip()
                if not l2 or l2.startswith("#"):
                    continue
                if not re.match(r"^(R|[A-Ga-g](?:#|b)?[0-8]?)\s+\d+\s*$", l2):
                    warn(area, p, f"首个音符格式可疑：{l2[:32]}")
                break
        except Exception as e:
            warn(area, p, f"读不了：{e}")

    if bad:
        for b in bad:
            err(area, listf, b)
    if missing:
        for m in missing:
            err(area, dir_ / m, "list.txt 引用了但文件不存在", True)
    extra = []
    listed_low = {n.lower() for n in listed}
    for n, p in list_entries(dir_).items():
        if p.suffix.lower() == ".txt" and n.lower() != "list.txt" and n.lower() not in listed_low:
            extra.append(n)
    if extra:
        warn(area, dir_, f"{len(extra)} 个曲谱未写进 list.txt（不会显示）：" + ", ".join(extra[:6]))
    if not bad and not missing:
        ok(area, listf, f"{len(listed)} 首，引用全部存在")


def check_config(dir_):
    area = "配置"
    if not dir_.is_dir():
        warn(area, dir_, "缺少 config 目录", True)
        return

    wifi = find_ci(dir_, "wifi.cfg")
    if wifi:
        try:
            lines = wifi.read_text(encoding="utf-8", errors="replace").splitlines()
            n = 0
            open_n = 0
            bad = 0
            for line in lines:
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                # 固件认 SSID<Tab>密码、SSID|密码，也允许只写 SSID（开放热点）
                parts = re.split(r"[\t|]", line, maxsplit=1)
                if not parts[0].strip():
                    bad += 1
                    continue
                n += 1
                if len(parts) < 2 or not parts[1].strip():
                    open_n += 1
            if bad:
                warn(area, wifi, f"{bad} 行 SSID 为空")
            else:
                extra = f"，其中 {open_n} 条无密码" if open_n else ""
                ok(area, wifi, f"{n} 条热点（内容不显示）{extra}")
        except Exception as e:
            warn(area, wifi, f"读不了：{e}")
    else:
        warn(area, dir_ / "wifi.cfg", "没有热点表（可在设置里扫描后生成）")

    bt = find_ci(dir_, "bt_remote.cfg")
    if bt:
        try:
            n = 0
            bad = 0
            for line in bt.read_text(encoding="utf-8", errors="replace").splitlines():
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                if "=" in s and not s.startswith("="):
                    n += 1
                else:
                    bad += 1
            if bad:
                warn(area, bt, f"{bad} 行不是 key=value")
            else:
                ok(area, bt, f"{n} 个键值")
        except Exception as e:
            warn(area, bt, f"读不了：{e}")
    else:
        warn(area, dir_ / "bt_remote.cfg", "没有蓝牙配置（固件会用默认值）")

    bz = find_ci(dir_, "buzzer.txt")
    if bz:
        try:
            notes = 0
            for line in bz.read_text(encoding="utf-8", errors="replace").splitlines():
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                if re.match(r"^(R|[A-Ga-g](?:#|b)?[0-8]?)\s+\d+\s*$", s):
                    notes += 1
            ok(area, bz, f"{notes} 个音符")
        except Exception as e:
            warn(area, bz, f"读不了：{e}")


def check_firmware(dir_):
    area = "固件"
    if not dir_.is_dir():
        warn(area, dir_, "缺少 firmware 目录", True)
        return
    bins = [p for p in dir_.iterdir()
            if p.is_file() and p.suffix.lower() == ".bin"]
    if len(bins) > 1:
        warn(area, dir_, f"{len(bins)} 个 .bin，固件只认第一个："
             + ", ".join(p.name for p in bins))
    elif len(bins) == 1:
        warn(area, bins[0], "有待升级固件，开机会弹升级提示（属正常）")
    else:
        ok(area, dir_, "没有待升级固件")


# ---------------- 修复 ----------------

def mkdir_fix(path, fixes):
    if path.is_dir():
        return
    path.mkdir(parents=True, exist_ok=True)
    fixes.append(f"创建目录 {path}")
    FIXES.append(f"创建目录 {path}")


def rename_ci(src, dst, fixes):
    """在 FAT 上做大小写改名要借道临时名。"""
    if src.name == dst.name:
        return True
    tmp = src.with_name(src.name + ".renametmp")
    try:
        src.rename(tmp)
        tmp.rename(dst)
        fixes.append(f"规范文件名 {src.name} -> {dst.name}")
        FIXES.append(f"规范文件名 {src.name} -> {dst.name}")
        return True
    except Exception as e:
        fixes.append(f"改名失败 {src.name} -> {dst.name}: {e}")
        FIXES.append(f"改名失败 {src.name} -> {dst.name}: {e}")
        try:
            if tmp.exists() and not src.exists():
                tmp.rename(src)
        except Exception:
            pass
        return False


def backup_path(target, kind):
    root = target / "_backup_legacy" / time.strftime("%Y%m%d_%H%M%S")
    p = root / kind
    p.mkdir(parents=True, exist_ok=True)
    return p


def apply_fixes(target, opts, found):
    fixes = []
    # 1) 目录
    for d in DIRS:
        mkdir_fix(target / d, fixes)

    # 2) 图标命名规范：先处理大小写，再处理中文旧名
    icons_dst = target / "assets" / "icons"
    entries = list_entries(icons_dst)
    for name in list(entries):
        if not name.lower().endswith(".img"):
            continue
        base = norm_icon_name(name)
        if base in CANON_ICONS or base in OPTIONAL_ICONS:
            want = base + ".img"
            if name != want:
                rename_ci(icons_dst / name, icons_dst / want, fixes)
        elif name in LEGACY_ICON_MAP:
            want = LEGACY_ICON_MAP[name]
            if find_ci(icons_dst, want):
                if opts.backup_legacy:
                    bdir = backup_path(target, "icons")
                    shutil.move(str(icons_dst / name), str(bdir / name))
                    fixes.append(f"备份旧图标 {name} -> {bdir}")
                    FIXES.append(f"备份旧图标 {name} -> {bdir}")
                else:
                    fixes.append(f"旧图标 {name} 与 {want} 并存（加 --backup-legacy 可移走）")
            else:
                rename_ci(icons_dst / name, icons_dst / want, fixes)

    # 3) 预览 PNG 移出 firmware 目录（可选）
    if opts.move_previews and icons_dst.is_dir():
        pdir = target / "_extras" / "icons_png"
        for n, p in list_entries(icons_dst).items():
            if p.is_file() and p.suffix.lower() == ".png":
                pdir.mkdir(parents=True, exist_ok=True)
                shutil.move(str(p), str(pdir / n))
                fixes.append(f"移出预览图 {n} -> {pdir}")
                FIXES.append(f"移出预览图 {n} -> {pdir}")

    # 6) 根目录旧文件
    if opts.backup_legacy:
        for name in ROOT_LEGACY:
            p = target / name
            if p.exists():
                bdir = backup_path(target, "root")
                shutil.move(str(p), str(bdir / name))
                fixes.append(f"备份旧文件 {name} -> {bdir}")
                FIXES.append(f"备份旧文件 {name} -> {bdir}")

    return fixes


# ---------------- 主检查 ----------------

def run_checks(target):
    ISSUES.clear()
    info = target_info(target)

    # 目标像不像 SD 卡（模板目录 will_SD 也允许）
    looks_sd = (target / "assets").is_dir() or (target / "README.txt").is_file()
    if not looks_sd:
        err("目标", target, "这里没有 assets/ 或 README.txt，看起来不像 SD 卡")

    for d in DIRS:
        p = target / d
        if p.is_dir():
            ok("目录", p, "存在")
        else:
            (err if d in ("assets", "config") else warn)(
                "目录", p, "缺失", True)

    # README
    readme = target / "README.txt"
    if readme.is_file():
        ok("说明", readme, "存在")
    else:
        warn("说明", readme, "缺少 README.txt", True)

    # 字库
    fonts = target / "assets" / "fonts"
    for name, wh in FONT_REQUIRED.items():
        check_font(find_ci(fonts, name), wh, name == "cjk16.fnt")
    # 额外字库只提示不报错

    # 图标
    icons = target / "assets" / "icons"
    if icons.is_dir():
        entries = list_entries(icons)
        for base in CANON_ICONS:
            p = find_ci(icons, base + ".img")
            if p:
                if p.name != base + ".img":
                    warn("图标", p, f"文件名建议改成 {base}.img", True)
                check_icon(p)
            else:
                warn("图标", icons / (base + ".img"), "缺少首页图标", True)
        for base in OPTIONAL_ICONS:
            p = find_ci(icons, base + ".img")
            if p:
                if p.name != base + ".img":
                    warn("图标", p, f"文件名建议改成 {base}.img", True)
                check_icon(p)

        # 旧名字
        for name in entries:
            if name in LEGACY_ICON_MAP:
                target_name = LEGACY_ICON_MAP[name]
                # 只是大小写不同（MQTT.img -> mqtt.img）不算“旧文件并存”，
                # 上面的规范名检查已经提示过了。
                if name.lower() == target_name.lower():
                    continue
                if find_ci(icons, target_name):
                    warn("图标", icons / name,
                         f"旧图标与 {target_name} 重复（--backup-legacy 可移走）", True)
                else:
                    warn("图标", icons / name,
                         f"旧名字，应改为 {target_name}", True)

        # 未知 / 预览图
        unknown = []
        previews = []
        known = {b + ".img" for b in CANON_ICONS + OPTIONAL_ICONS}
        for n, p in entries.items():
            low = n.lower()
            if low.endswith(".img") and n not in known and n not in LEGACY_ICON_MAP:
                if low[:-4] + ".img" not in {k.lower() for k in known}:
                    unknown.append(n)
            elif low.endswith(".png"):
                previews.append(n)
        if unknown:
            warn("图标", icons, "固件不读的 .img：" + ", ".join(sorted(unknown)))
        if previews:
            warn("图标", icons,
                 f"{len(previews)} 个 .png 预览图（固件不读，--move-previews 可移走）")

    # 曲谱 / 配置 / 固件
    check_audio(target / "assets" / "audio")
    check_config(target / "config")
    check_firmware(target / "firmware")

    # 根目录旧文件
    for name in ROOT_LEGACY:
        p = target / name
        if p.exists():
            warn("旧文件", p, "固件已不读（--backup-legacy 可移走）", True)

    stats = {
        "errors": sum(1 for i in ISSUES if i["level"] == "ERR"),
        "warnings": sum(1 for i in ISSUES if i["level"] == "WARN"),
        "ok": sum(1 for i in ISSUES if i["level"] == "OK"),
    }
    return info, stats


def print_report(target, info, stats, opts):
    print(f"目标: {info['path']}")
    if info.get("fs"):
        kind = "可移动" if info.get("drive_type") == 2 else "固定盘"
        print(f"文件系统: {info['fs']}（{kind}），"
              f"总 {info['total']/2**30:.2f} GiB，剩余 {info['free']/2**30:.2f} GiB")

    last_area = None
    for i in ISSUES:
        if i["area"] != last_area:
            print(f"[{i['area']}]")
            last_area = i["area"]
        name = Path(i["path"]).name if i["path"] not in ("-", "") else "-"
        fix = "  (+fix)" if i["fixable"] and not opts.fix else ""
        print(f"  {i['level']:<4} {name:<24} {i['message']}{fix}")

    if opts.fix:
        print("\n[已修复]")
        if FIXES:
            for f in FIXES:
                print("  - " + f)
        else:
            print("  （没有需要修的项）")

    print(f"\n结果: {stats['errors']} 错误, {stats['warnings']} 警告, {stats['ok']} 正常")
    if stats["errors"]:
        print("提示: --fix 可创建缺失目录/规范图标名；旧文件用 --backup-legacy 移走，"
              "不会删除；缺字库/图标需要手动从标准包补。")
    if opts.fix and stats["errors"]:
        print("仍有错误：缺的文件本脚本不会凭空生成，需从标准 will_SD 包补拷。")


def main():
    ap = argparse.ArgumentParser(
        description="检查/整理本程序所在目录的 SD 卡结构（字库、图标、曲谱、配置）")
    ap.add_argument("--fix", action="store_true",
                    help="创建缺失目录、规范图标名")
    ap.add_argument("--backup-legacy", action="store_true",
                    help="把旧文件/重复图标移到 _backup_legacy/（不删除）")
    ap.add_argument("--move-previews", action="store_true",
                    help="把 assets/icons/*.png 移到 _extras/icons_png/")
    ap.add_argument("--json", action="store_true", help="输出单行 JSON")
    ap.add_argument("--strict", action="store_true", help="警告也当错误（退出码 1）")
    opts = ap.parse_args()

    target = ROOT

    # 防呆：不要对系统盘 C:\ 做修改
    resolved = target.resolve()
    if os.name == "nt" and resolved.parent == resolved:
        if str(resolved).upper().startswith("C:"):
            msg = "拒绝对系统盘 C:\\ 操作"
            print(json.dumps({"ok": False, "error": msg}, ensure_ascii=False)
                  if opts.json else msg)
            return 2

    info, stats = run_checks(resolved)

    if opts.fix:
        apply_fixes(resolved, opts, stats)
        info, stats = run_checks(resolved)

    if opts.json:
        print(json.dumps({
            "ok": stats["errors"] == 0 and not (opts.strict and stats["warnings"]),
            "target": info,
            "stats": stats,
            "issues": ISSUES,
            "fixes": FIXES if opts.fix else [],
        }, ensure_ascii=False))
    else:
        print_report(resolved, info, stats, opts)

    if stats["errors"]:
        return 1
    if opts.strict and stats["warnings"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
