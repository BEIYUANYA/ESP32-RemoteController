#!/usr/bin/env python3
"""
把 robsoncouto/arduino-songs 那样的一堆 .ino 曲谱批量转成固件能放的曲谱库。

用法：
    python tools/生成曲谱库.py will_SD/assets/audio/arduino-songs-master \
                                    will_SD/assets/audio

会在输出目录生成每首歌一个 .txt，外加 list.txt（中文名清单）。
已经存在的同名文件会被覆盖；list.txt 里没写到的 .txt 不动。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import song2beep                                   # noqa: E402

# 目录名 -> 中文显示名。顺序就是设置页里翻的顺序。
SONGS = [
    ('supermariobros',      '超级马里奥'),
    ('zeldatheme',          '塞尔达传说'),
    ('zeldaslullaby',       '塞尔达摇篮曲'),
    ('songofstorms',        '塞尔达暴风雨'),
    ('tetris',              '俄罗斯方块'),
    ('pacman',              '吃豆人'),
    ('greenhill',           '索尼克绿丘'),
    ('vampirekiller',       '吸血鬼杀手'),
    ('bloodytears',         '恶魔城血泪'),
    ('doom',                '毁灭战士'),
    ('gameofthrones',       '权力的游戏'),
    ('harrypotter',         '哈利波特'),
    ('starwars',            '星球大战'),
    ('imperialmarch',       '帝国进行曲'),
    ('cantinaband',         '星战小酒馆'),
    ('startrekintro',       '星际迷航'),
    ('pinkpanther',         '粉红豹'),
    ('thegodfather',        '教父'),
    ('nevergonnagiveyouup', '瑞克摇'),
    ('takeonme',            'Take On Me'),
    ('keyboardcat',         '键盘猫'),
    ('miichannel',          'Mii频道'),
    ('jigglypuffsong',      '胖丁之歌'),
    ('professorlayton',     '雷顿教授'),
    ('thelick',             'The Lick'),
    ('nokia',               '诺基亚铃声'),
    ('happybirthday',       '生日快乐'),
    ('merrychristmas',      '圣诞快乐'),
    ('silentnight',         '平安夜'),
    ('brahmslullaby',       '勃拉姆斯摇篮曲'),
    ('greensleeves',        '绿袖子'),
    ('odetojoy',            '欢乐颂'),
    ('cannonind',           '卡农'),
    ('furelise',            '致爱丽丝'),
    ('minuetg',             '小步舞曲'),
    ('thebadinerie',        '巴赫谐谑曲'),
    ('asabranca',           '白翼鸟'),
    ('babyelephantwalk',    '小象漫步'),
    ('princeigor',          '波罗维茨舞曲'),
    ('pulodagaita',         '加伊塔舞曲'),
    ('thelionsleepstonight', '狮子今夜安睡'),
]


def find_ino(srcdir, name):
    """目录名和 .ino 名不一定一样（thebadinerie -> badinerie.ino）"""
    d = os.path.join(srcdir, name)
    cand = os.path.join(d, name + '.ino')
    if os.path.exists(cand):
        return cand
    if os.path.isdir(d):
        for f in sorted(os.listdir(d)):
            if f.lower().endswith('.ino'):
                return os.path.join(d, f)
    return None


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)

    srcdir, outdir = sys.argv[1], sys.argv[2]
    os.makedirs(outdir, exist_ok=True)

    rows = []
    for name, zh in SONGS:
        ino = find_ino(srcdir, name)
        if ino is None:
            print('跳过 %-24s 找不到 .ino' % name)
            continue
        try:
            notes = song2beep.parse_arduino(ino)
        except Exception as e:                      # noqa: BLE001
            print('跳过 %-24s %s' % (name, e))
            continue
        if not notes:
            print('跳过 %-24s 没有音符' % name)
            continue

        fname = name + '.txt'
        path = os.path.join(outdir, fname)
        song2beep.write_beep(path, notes, '# %s（%s）' % (zh, name))
        rows.append((fname, zh))
        print('%-24s -> %-20s %4d 条' % (name, zh, len(notes)))

    # list.txt：文件名 <Tab> 中文名
    with open(os.path.join(outdir, 'list.txt'), 'w',
              encoding='utf-8', newline='\n') as f:
        f.write('# 开机音乐库清单 —— 由 tools/生成曲谱库.py 生成\n')
        f.write('# 每行：文件名 <Tab> 中文显示名。改完重启就能在设置里选到。\n')
        f.write('# 文件名只能用英文数字下划线（卡是 FAT 英文代码页）。\n\n')
        for fname, zh in rows:
            f.write('%s\t%s\n' % (fname, zh))

    print('\n共 %d 首，list.txt 已更新' % len(rows))


if __name__ == '__main__':
    main()
