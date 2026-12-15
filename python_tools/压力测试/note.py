#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""往压力测试的 report.log 追加一段记录（给 AI 或人用）。

压力测试本身的自动结论写在 report.log 里，但「这次改了什么、为什么改、
判断是不是修好了」这类信息工具是写不出来的，让它带着时间戳落进同一份日志，
以后翻记录就能对上号。

用法：

    # 追加到最近一次运行
    python note.py --tag fix --text "max_transfer_sz 8192->4096，崩溃消失"

    # 指定某一次的运行目录
    python note.py --run 20261213_213000 --tag note --text "..."

    # 多行、或内容含引号时用文件
    python note.py --tag fix --file .\\my_note.txt

    # 看最近几次运行（不写日志）
    python note.py --list
    python note.py --tail 40          # 打印最近一次的 report.log 尾部

分段格式（方便 grep）：

    ## [2026-12-13 21:35:02] [fix] by ai
    max_transfer_sz 8192->4096，崩溃消失
"""

import argparse
import sys
from datetime import datetime
from pathlib import Path

WORK = Path(__file__).resolve().parent
RUNS = WORK / 'runs'


def list_runs():
    if not RUNS.exists():
        print('还没有任何运行记录（先跑一次 run.py）')
        return []
    dirs = sorted([d for d in RUNS.iterdir() if d.is_dir()], reverse=True)
    if not dirs:
        print('还没有任何运行记录')
        return []
    print(f'共 {len(dirs)} 次运行（新 -> 旧）：')
    for d in dirs[:20]:
        log = d / 'report.log'
        verdict = '?'
        if log.exists():
            txt = log.read_text(encoding='utf-8', errors='replace')
            for line in reversed(txt.splitlines()):
                if line.startswith('结论：'):
                    verdict = line.split('：', 1)[1].strip()
                    break
        shots = len(list((d / 'shots').glob('*.png'))) if (d / 'shots').exists() else 0
        size = log.stat().st_size if log.exists() else 0
        print(f'  {d.name:<28} {verdict:<6} log={size:>6}B shots={shots}')
    return dirs


def resolve_run(spec):
    """spec: latest / 具体目录名 / 目录名片段"""
    all_dirs = list_runs()
    if not all_dirs:
        return None
    if not spec or spec == 'latest':
        return all_dirs[0]
    exact = RUNS / spec
    if exact.is_dir():
        return exact
    for d in all_dirs:
        if spec in d.name:
            return d
    print(f'找不到运行目录：{spec}')
    return None


def main():
    ap = argparse.ArgumentParser(description='给压力测试日志追加记录')
    ap.add_argument('--run', default='latest', help='运行目录名（默认最新一次）')
    ap.add_argument('--tag', default='note',
                    help='分类标签，建议 fix / bug / note / retest')
    ap.add_argument('--by', default='ai', help='署名，默认 ai')
    ap.add_argument('--text', default=None, help='一句话记录')
    ap.add_argument('--file', default=None, help='从文件读取内容（多行用）')
    ap.add_argument('--list', action='store_true', help='列出历史运行')
    ap.add_argument('--tail', type=int, default=0, metavar='N',
                    help='打印最近一次的 report.log 最后 N 行')
    args = ap.parse_args()

    if args.list:
        list_runs()
        return 0

    if args.tail:
        if not RUNS.exists():
            print('还没有运行记录')
            return 1
        dirs = sorted([d for d in RUNS.iterdir() if d.is_dir()])
        if not dirs:
            print('还没有运行记录')
            return 1
        log = dirs[-1] / 'report.log'
        if not log.exists():
            print(f'{log} 不存在')
            return 1
        lines = log.read_text(encoding='utf-8', errors='replace').splitlines()
        for line in lines[-args.tail:]:
            try:
                print(line)
            except UnicodeEncodeError:
                enc = sys.stdout.encoding or 'gbk'
                print(line.encode(enc, 'replace').decode(enc, 'replace'))
        return 0

    body = args.text
    if args.file:
        try:
            body = Path(args.file).read_text(encoding='utf-8')
        except Exception as e:
            print(f'读文件失败：{e}')
            return 1
    if not body:
        print('给点内容：--text "..." 或 --file xxx.txt')
        return 2

    if not RUNS.exists():
        print('还没有任何运行记录，先跑一次 run.py')
        return 1
    all_dirs = sorted([d for d in RUNS.iterdir() if d.is_dir()], reverse=True)
    if not all_dirs:
        print('还没有任何运行记录，先跑一次 run.py')
        return 1
    if args.run in (None, 'latest'):
        run_dir = all_dirs[0]
    else:
        exact = RUNS / args.run
        if exact.is_dir():
            run_dir = exact
        else:
            run_dir = next((d for d in all_dirs if args.run in d.name), None)
            if run_dir is None:
                print(f'找不到运行目录：{args.run}（用 --list 看看有哪些）')
                return 1

    log = run_dir / 'report.log'
    stamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    block = f'\n## [{stamp}] [{args.tag}] by {args.by}\n{body.rstrip()}\n'
    with open(log, 'a', encoding='utf-8') as f:
        f.write(block)
    print(f'已追加到 {log}')
    print(block.rstrip())
    return 0


if __name__ == '__main__':
    sys.exit(main())
