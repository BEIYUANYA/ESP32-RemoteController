#!/usr/bin/env python3
"""
把 MIDI / RTTTL 转成本工程蜂鸣器能放的曲谱文本。

用法：
    python tools/歌曲转蜂鸣器.py 歌.mid
    python tools/歌曲转蜂鸣器.py 歌.mid -o will_SD/config/buzzer.txt
    python tools/歌曲转蜂鸣器.py 铃声.rtttl --track 1
    python tools/歌曲转蜂鸣器.py 歌.mid --transpose -12

输出格式就是 /sdcard/config/buzzer.txt 的格式：每行「音名 时长(毫秒)」，
R 表示休止符。固件读到后会自己夹到 100~8000Hz、20~2000ms。

只用标准库，不需要装 mido / 任何包。
"""

import argparse
import struct
import sys

NOTE_NAMES = ['C', 'C#', 'D', 'D#', 'E', 'F', 'F#', 'G', 'G#', 'A', 'A#', 'B']
LETTER_TO_SEMI = {'C': 0, 'D': 2, 'E': 4, 'F': 5, 'G': 7, 'A': 9, 'B': 11}

# 蜂鸣器能响的范围（和 buzzer.c 里的夹紧值一致）
HZ_MIN, HZ_MAX = 100, 8000
MS_MIN, MS_MAX = 20, 2000


# ---------------------------------------------------------------- MIDI

def _read_varlen(data, i):
    """MIDI 的可变长度整数（每字节 7 位，最高位为 1 表示后面还有）。"""
    value = 0
    while True:
        b = data[i]
        i += 1
        value = (value << 7) | (b & 0x7F)
        if not (b & 0x80):
            return value, i


def parse_midi(path):
    """返回 (每轨的音符列表, 速度表, 每四分音符的 tick 数)。"""
    with open(path, 'rb') as f:
        data = f.read()

    if data[:4] != b'MThd':
        raise ValueError('不是标准 MIDI 文件（缺 MThd）')

    fmt, ntrks, division = struct.unpack('>HHH', data[8:14])
    if division & 0x8000:
        raise ValueError('不支持 SMPTE 时间格式的 MIDI')

    tracks = []
    tempos = []                     # (tick, 微秒/四分音符)
    pos = 14

    while pos + 8 <= len(data):
        chunk_id = data[pos:pos + 4]
        chunk_len = struct.unpack('>I', data[pos + 4:pos + 8])[0]
        body = data[pos + 8:pos + 8 + chunk_len]
        pos += 8 + chunk_len

        if chunk_id != b'MTrk':
            continue

        notes = []
        pending = {}                # (通道, 音高) -> 起始 tick
        tick = 0
        i = 0
        running = 0

        while i < len(body):
            delta, i = _read_varlen(body, i)
            tick += delta
            if i >= len(body):
                break

            status = body[i]
            if status & 0x80:
                i += 1
                running = status
            else:
                status = running          # 省略的状态字节（running status）
                if status == 0:
                    break

            kind = status & 0xF0

            if status == 0xFF:                       # 元事件
                meta = body[i]
                i += 1
                length, i = _read_varlen(body, i)
                payload = body[i:i + length]
                i += length
                if meta == 0x51 and length == 3:
                    tempos.append((tick, (payload[0] << 16) | (payload[1] << 8) | payload[2]))
                elif meta == 0x2F:
                    break

            elif kind in (0x80, 0x90):               # 音符开/关
                note = body[i]
                vel = body[i + 1]
                i += 2
                key = (status & 0x0F, note)
                if kind == 0x90 and vel > 0:
                    pending[key] = tick
                else:
                    start = pending.pop(key, None)
                    if start is not None and tick > start:
                        notes.append((start, tick, note))

            elif kind in (0xC0, 0xD0):               # program / channel pressure：1 字节
                i += 1
            else:                                    # 其余：2 字节
                i += 2

        tracks.append(notes)

    return tracks, tempos, division


def build_tick_to_ms(tempos, division):
    """把「tick」换算成「毫秒」的函数：速度变过也能算对。"""
    tempos = sorted(tempos) or [(0, 500000)]      # 没写速度就按 120 BPM

    def to_ms(tick):
        total_ms = 0.0
        last_tick = 0
        last_us = 500000
        for t, us in tempos:
            if t >= tick:
                break
            total_ms += (t - last_tick) / division * (last_us / 1000.0)
            last_tick, last_us = t, us
        total_ms += (tick - last_tick) / division * (last_us / 1000.0)
        return total_ms

    return to_ms


# ---------------------------------------------------------------- RTTTL

def parse_rtttl(path):
    """返回 [(音名, 毫秒)]，这是诺基亚铃声那种一行式格式。"""
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        text = f.read().strip()

    # name:defaults:notes
    parts = text.split(':')
    if len(parts) < 3:
        raise ValueError('RTTTL 至少要三段（名字:参数:音符）')
    notes_part = ':'.join(parts[2:])

    dur, octv, bpm = 4, 5, 63
    for item in parts[1].split(','):
        if '=' not in item:
            continue
        k, v = item.split('=', 1)
        k = k.strip().lower()
        try:
            v = int(v)
        except ValueError:
            continue
        if k == 'd':
            dur = v
        elif k == 'o':
            octv = v
        elif k == 'b':
            bpm = v

    whole_ms = 240000.0 / max(bpm, 1)             # 全音符时长
    out = []

    for token in notes_part.split(','):
        token = token.strip().lower()
        if not token:
            continue

        i = 0
        num = ''
        while i < len(token) and token[i].isdigit():
            num += token[i]
            i += 1
        note_dur = int(num) if num else dur

        dotted = False
        if i < len(token) and token[i] == '.':
            dotted = True
            i += 1

        if i < len(token) and token[i] == 'p':
            name = 'R'
            i += 1
        else:
            if i >= len(token):
                continue
            letter = token[i].upper()
            if letter not in LETTER_TO_SEMI:
                continue
            name = NOTE_NAMES[LETTER_TO_SEMI[letter]]
            i += 1
            if i < len(token) and token[i] == '#':
                name = NOTE_NAMES[(LETTER_TO_SEMI[letter] + 1) % 12]
                i += 1

        if i < len(token) and token[i].isdigit():
            octv = int(token[i])
            i += 1

        ms = whole_ms * 4.0 / note_dur
        if dotted:
            ms *= 1.5

        out.append((name if name == 'R' else '%s%d' % (name, octv), ms))

    return out


# ---------------------------------------------------------------- Arduino 曲谱

def parse_arduino(path):
    """解析 robsoncouto/arduino-songs 那种 .ino 文件。

    里面是「NOTE_C4,4」这样的音名常量 + 时值（4 = 四分音符），
    负数表示附点音符，REST 是休止符，整首的速度由 int tempo 决定。
    """
    import re

    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        text = f.read()

    # 先去掉注释，不然 // 里的文字会混进音名
    text = re.sub(r'/\*.*?\*/', ' ', text, flags=re.S)
    text = re.sub(r'//[^\n]*', ' ', text)

    m = re.search(r'\btempo\s*=\s*(\d+)', text)
    if not m:
        raise ValueError('找不到 tempo')
    tempo = int(m.group(1))
    whole_ms = 240000.0 / max(tempo, 1)           # 全音符时长

    m = re.search(r'\bmelody\s*\[\s*\]\s*(?:PROGMEM\s*)?=\s*\{', text)
    if not m:
        raise ValueError('找不到 melody[] 数组')

    # 从 { 开始数括号，把数组体抠出来
    i = m.end()
    depth, start = 1, i
    while i < len(text) and depth:
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
        i += 1
    body = text[start:i - 1].replace('{', ' ').replace('}', ' ')

    tokens = [t.strip() for t in body.split(',') if t.strip()]

    out = []
    for k in range(0, len(tokens) - 1, 2):
        sym = tokens[k]
        try:
            dur = int(tokens[k + 1])
        except ValueError:
            continue

        if sym.upper() == 'REST' or sym == '0':
            name = 'R'
        elif sym.upper().startswith('NOTE_'):
            name = sym[5:].upper()
            name = name[:-1].replace('S', '#') + name[-1]   # NOTE_CS4 -> C#4
        else:
            continue

        ms = whole_ms / max(abs(dur), 1)
        if dur < 0:
            ms *= 1.5                                # 附点音符

        # 原曲每个音只响 90%，留 10% 空隙；这里照做，空隙够长才写休止符
        if name != 'R':
            out.append((name, min(max(ms * 0.9, MS_MIN), MS_MAX)))
            if ms * 0.1 >= MS_MIN:
                out.append(('R', min(max(ms * 0.1, MS_MIN), MS_MAX)))
        else:
            out.append(('R', min(max(ms, MS_MIN), MS_MAX)))

    return out


# ---------------------------------------------------------------- 整理成单音

def midi_note_to_name(note):
    return '%s%d' % (NOTE_NAMES[note % 12], note // 12 - 1)


def to_monophonic(items, gap_ms=30):
    """把 (起始ms, 结束ms, 音高或音名) 压成蜂鸣器能放的单音序列。

    蜂鸣器同一时刻只能发一个音，所以：
      - 后面的音压到前面的音上时就截断前一个
      - 两个音之间空得比较久才插休止符（空得少就直接连上）
    """
    items = sorted(items, key=lambda x: (x[0], x[2]))
    out = []
    prev_end = 0.0

    for start, end, pitch in items:
        if isinstance(pitch, int):
            name = midi_note_to_name(pitch)
            if pitch < 21 or pitch > 108:         # 明显超出蜂鸣器范围，丢掉
                continue
        else:
            name = pitch

        if start < prev_end:                       # 和上一个音重叠 → 截断
            start = prev_end
        if end - start < 1:
            continue

        gap = start - prev_end
        if gap >= gap_ms:
            out.append(('R', min(max(gap, MS_MIN), MS_MAX)))

        dur = min(max(end - start, MS_MIN), MS_MAX)
        out.append((name, dur))
        prev_end = end

    return out


def write_beep(path, notes, header_extra=''):
    lines = [
        '# 由 tools/歌曲转蜂鸣器.py 生成 —— 曲谱文件，放到卡的 /sdcard/assets/audio/',
        '# 格式：音名 时长(毫秒)，R 是休止符',
        header_extra,
    ]
    for name, ms in notes:
        lines.append('%-4s %d' % (name, int(round(ms))))

    with open(path, 'w', encoding='utf-8', newline='\r\n') as f:
        f.write('\n'.join(x for x in lines if x) + '\n')


def main():
    ap = argparse.ArgumentParser(description='MIDI / RTTTL -> 蜂鸣器曲谱')
    ap.add_argument('input', help='.mid 或 .rtttl / .txt 文件')
    ap.add_argument('-o', '--output', help='输出文件（默认打印到屏幕）')
    ap.add_argument('--track', type=int, default=None,
                    help='只用第 N 轨（MIDI 多轨时挑主旋律，从 0 开始）')
    ap.add_argument('--all-tracks', action='store_true',
                    help='把所有轨混在一起（默认自动挑音符最多的那轨）')
    ap.add_argument('--transpose', type=int, default=0,
                    help='整体升降半音数，比如 -12 降一个八度')
    ap.add_argument('--gap', type=int, default=30,
                    help='两个音间隔超过多少毫秒才插休止符（默认 30）')
    args = ap.parse_args()

    low = args.input.lower()

    if low.endswith(('.rtttl', '.rtx')):
        notes = parse_rtttl(args.input)
        extra = '# 来源：%s（RTTTL）' % args.input
    elif low.endswith('.ino'):
        notes = parse_arduino(args.input)
        extra = '# 来源：%s（Arduino 曲谱）' % args.input
    else:
        tracks, tempos, division = parse_midi(args.input)
        to_ms = build_tick_to_ms(tempos, division)

        if args.track is not None:
            if args.track >= len(tracks):
                sys.exit('没有第 %d 轨，这个文件共 %d 轨' % (args.track, len(tracks)))
            chosen = [tracks[args.track]]
        elif args.all_tracks:
            chosen = tracks
        else:
            # 默认挑音符最多的那一轨：多轨 MIDI 里主旋律通常就是它
            chosen = [max(tracks, key=len)] if tracks else []

        items = []
        for trk in chosen:
            for start, end, pitch in trk:
                items.append((to_ms(start), to_ms(end), pitch + args.transpose))

        notes = to_monophonic(items, args.gap)
        extra = '# 来源：%s（MIDI，%d 轨里用了 %d 轨）' % (
            args.input, len(tracks), len(chosen))

    if not notes:
        sys.exit('一个音符都没解析出来，换个文件或者加 --all-tracks 试试')

    if args.output:
        write_beep(args.output, notes, extra)
        print('已写入 %s：共 %d 个音符' % (args.output, len(notes)))
    else:
        print(extra)
        for name, ms in notes:
            print('%-4s %d' % (name, int(round(ms))))


if __name__ == '__main__':
    main()
