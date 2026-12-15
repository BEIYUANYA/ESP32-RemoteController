#!/usr/bin/env python3
"""
生成 GB2312 → Unicode 映射表（C 头文件），给 WiFi IP 定位用。

背景：国内几个 IP 定位接口（搜狐 cityjson、ipip.net）都按 GBK 发中文，
而屏幕字库是 Unicode 索引的，直接拿去画就是花屏/问号。整表 94x94=8836 项，
每项 2 字节 = 17.7KB，放 .rodata 占 Flash 不占 RAM；运行时按
    index = (b1 - 0xA1) * 94 + (b2 - 0xA1)
查一次就能把 GB2312 双字节转成一个 Unicode 码点，再编码成 UTF-8 交给 font。

用法：
    python tools/生成GBK映射.py --out hardware/wifi/gbk_table.h
"""
import argparse

ROWS = 94
COLS = 94


def build():
    table = [0] * (ROWS * COLS)
    for b1 in range(0xA1, 0xA1 + ROWS):
        for b2 in range(0xA1, 0xA1 + COLS):
            try:
                ch = bytes([b1, b2]).decode('gb2312')
            except UnicodeDecodeError:
                continue
            table[(b1 - 0xA1) * COLS + (b2 - 0xA1)] = ord(ch)
    return table


def emit(table, path):
    lines = [
        '/* 自动生成，别手改：python tools/生成GBK映射.py --out hardware/wifi/gbk_table.h',
        ' * GB2312 双字节 -> Unicode 码点，index = (b1 - 0xA1) * 94 + (b2 - 0xA1)。',
        ' * 0 表示这个位置没有字（GB2312 空位）。',
        ' */',
        '#ifndef GBK_TABLE_H',
        '#define GBK_TABLE_H',
        '',
        '#include <stdint.h>',
        '',
        '#define GBK_TABLE_ROWS  94',
        '#define GBK_TABLE_COLS  94',
        '',
        'static const uint16_t s_gbk_uni[GBK_TABLE_ROWS * GBK_TABLE_COLS] = {',
    ]
    for i in range(0, len(table), 12):
        chunk = ', '.join('0x%04X' % v for v in table[i:i + 12])
        lines.append('    ' + chunk + ',')
    lines += ['};', '', '#endif /* GBK_TABLE_H */', '']
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    t = build()
    emit(t, a.out)
    filled = sum(1 for v in t if v)
    print(f'{a.out}: {len(t)} entries, {filled} mapped, {len(t)*2} bytes in flash')


if __name__ == '__main__':
    main()
