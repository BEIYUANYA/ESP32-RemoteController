"""
生成字库.py — Generate .fnt font files for ESP32-S3 remote controller.

Output format (.fnt):
    32-byte header (FNT1 magic, little-endian all fields)
    + 8 bytes per glyph index entry (codepoint u32, offset u32, sorted ascending)
    + stride*glyph_h bytes per glyph, 1bpp MSB-left, row-by-row

Rendering rules:
    - CJK glyphs sit on the em box, NOT on the Latin ascender line. The baseline is
      placed at 88% of the glyph height and the glyph is centred horizontally
      (anchor="ls"). The old code used anchor="la" at (0,0), which pressed the
      baseline against the top edge and lopped off the upper half of every Han
      glyph - that is what "characters look squeezed / strokes missing" was.
    - render at glyph_h size, no resize
    - threshold >= 128 -> 1 (foreground)
    - missing glyph -> all-zero bitmap (don't skip, index must stay aligned)

Usage examples:
    python tools/生成字库.py --ttf C:\\Windows\\Fonts\\simhei.ttf --size 16 ^
        --subset gb2312_full --out will_SD/assets/fonts/cjk16.fnt

    python tools/生成字库.py --ttf C:\\Windows\\Fonts\\simhei.ttf --size 24 ^
        --chars-from hardware/ui/ui.c --out will_SD/assets/fonts/cjk24.fnt

    python tools/生成字库.py --ttf C:\\Windows\\Fonts\\simhei.ttf --size 16 ^
        --chars "无线设置对码摇杆校准Arm" --out test.fnt
"""

import argparse
import os
import re
import struct
import sys
import zlib
from pathlib import Path

try:
    from PIL import Image, ImageFont, ImageDraw
except ImportError:
    print("ERROR: Pillow not installed. Run: pip install Pillow")
    sys.exit(1)

# =====================================================================
# Font subsets
# =====================================================================

def _gb2312_level1():
    """GB2312 一级常用字：3755 字，row 16-55 (high byte 0xB0-0xD7)"""
    chars = []
    for hi in range(0xB0, 0xD8):
        for lo in range(0xA1, 0xFF):
            try:
                chars.append(bytes([hi, lo]).decode('gb2312'))
            except UnicodeDecodeError:
                continue
    return ''.join(chars)

def _gb2312_full():
    """GB2312 全量：ASCII printable + row 1-87 (标点、拼音、制表符、汉字 6763)"""
    chars = [chr(c) for c in range(0x21, 0x7F)]
    for hi in range(0xA1, 0xF8):
        for lo in range(0xA1, 0xFF):
            try:
                chars.append(bytes([hi, lo]).decode('gb2312'))
            except UnicodeDecodeError:
                continue
    return ''.join(chars)

SUBSETS = {
    'gb2312_level1': _gb2312_level1,
    'gb2312_full': _gb2312_full,
}

# =====================================================================
# Source scan: build a subset from the Han characters actually on screen
# =====================================================================

_STRING_LIT_RE = re.compile(r'"((?:[^"\\]|\\.)*)"', re.S)

# Below this many set pixels a glyph is considered broken (clipped) rather than
# just sparse. Thin punctuation like '.' or "'" is the only legitimate case.
MIN_INK = 8


def _strip_c_comments(src):
    """Drop /* ... */ and // ... comments, leaving string literals intact."""
    out = []
    i = 0
    n = len(src)
    quote = None
    while i < n:
        c = src[i]
        if quote:
            out.append(c)
            if c == '\\' and i + 1 < n:
                out.append(src[i + 1])
                i += 2
                continue
            if c == quote:
                quote = None
            i += 1
            continue
        if c == '"' or c == "'":
            quote = c
            out.append(c)
            i += 1
            continue
        if c == '/' and i + 1 < n:
            if src[i + 1] == '*':
                end = src.find('*/', i + 2)
                i = n if end < 0 else end + 2
                continue
            if src[i + 1] == '/':
                end = src.find('\n', i + 2)
                i = n if end < 0 else end
                continue
        out.append(c)
        i += 1
    return ''.join(out)


def _chars_from_sources(paths):
    """Collect the CJK codepoints that appear in string literals of the given files.

    Comments are stripped first - ui.c has 416 distinct Han characters anyway
    (most of them in comments), while the strings on screen use only ~35. Taking
    the comments too would blow the RAM budget for no benefit.
    """
    chars = set()
    for p in paths:
        src = Path(p).read_text(encoding='utf-8')
        for lit in _STRING_LIT_RE.findall(_strip_c_comments(src)):
            for ch in lit:
                if ord(ch) >= 0x2E80:
                    chars.add(ch)
    return ''.join(sorted(chars))

# =====================================================================
# Core renderer
# =====================================================================

def _render_glyph(font, codepoint, glyph_w, glyph_h):
    """Render a single codepoint into a glyph_w x glyph_h 1bpp bitmap.

    Returns: bytes of length stride*glyph_h, or None if glyph has no shape.
    """
    stride = (glyph_w + 7) // 8
    canvas = Image.new('L', (glyph_w, glyph_h), 0)
    draw = ImageDraw.Draw(canvas)
    ch = chr(codepoint)
    # CJK glyphs are designed on the em box: baseline at 88% of the em height.
    # anchor="ls" = left of the glyph box, baseline. Centring x keeps a full-width
    # Han glyph centred in the square cell and keeps half-width ASCII on the same
    # baseline as the Han glyphs, so mixed lines do not jitter.
    baseline = int(round(glyph_h * 0.88))
    x = (glyph_w - font.getlength(ch)) / 2.0
    draw.text((x, baseline), ch, font=font, fill=255, anchor='ls')
    # threshold -> 1bpp
    pixels = canvas.tobytes()  # L mode: 1 byte per pixel
    bits = bytearray(stride * glyph_h)
    has_any = False
    for row in range(glyph_h):
        for col in range(glyph_w):
            gray = pixels[row * glyph_w + col]
            if gray >= 128:
                bits[row * stride + (col >> 3)] |= (0x80 >> (col & 7))
                has_any = True
    if not has_any:
        return None
    return bytes(bits)


def _ink_count(bits, glyph_w, glyph_h):
    """Number of set pixels in a 1bpp bitmap (used by the clipping self-check)."""
    stride = (glyph_w + 7) // 8
    n = 0
    for i in range(stride * glyph_h):
        n += bin(bits[i]).count('1')
    return n

# =====================================================================
# File builder
# =====================================================================

def _build_fnt(font_path, size_y, codepoints, out_path):
    """Build .fnt file from a font and a list of codepoints."""
    font_obj = ImageFont.truetype(font_path, size_y)
    glyph_w = size_y  # 1:1 square is standard for CJK fonts; user may override later
    glyph_h = size_y
    stride = (glyph_w + 7) // 8
    per_glyph = stride * glyph_h

    # Deduplicate codepoints, sort ascending by codepoint
    cps = sorted(set(codepoints))

    # 1. Render all bitmaps
    print(f"Rendering {len(cps)} glyphs ({glyph_w}x{glyph_h}), stride={stride} bytes...")
    bitmaps = []  # list of bytes or None
    for cp in cps:
        bmp = _render_glyph(font_obj, cp, glyph_w, glyph_h)
        bitmaps.append(bmp)

    # 2. Filter out glyphs that have zero shape; keep original codepoint order
    #    Index positions must be contiguous, so we drop missing ones entirely.
    kept_cps = []
    kept_bmps = []
    for i, bmp in enumerate(bitmaps):
        if bmp is not None:
            kept_cps.append(cps[i])
            kept_bmps.append(bmp)
    if len(kept_cps) == 0:
        print("ERROR: No glyphs rendered. Codepoints may be missing from font.")
        return False

    # 3. Build header (32 bytes, all little-endian)
    magic = b'FNT1'
    version = 1
    bpp = 1
    flags = 0
    glyph_count = len(kept_cps)
    index_off = 32
    data_off = index_off + 8 * glyph_count
    first_cp = kept_cps[0]
    last_cp = kept_cps[-1]

    header = struct.pack('<4s H B B B B H I I I I I',
                        magic, version, bpp, glyph_w, glyph_h, flags,
                        glyph_count, index_off, data_off, first_cp, last_cp, 0)
    # Last 4 bytes are CRC32, zero now; we'll fill it later

    # 4. Build index (8 bytes per entry, codepoint u32 + offset u32)
    index_bytes = bytearray()
    data_bytes = bytearray()
    for i, (cp, bmp) in enumerate(zip(kept_cps, kept_bmps)):
        offset_in_data = len(data_bytes)
        index_bytes += struct.pack('<I I', cp, offset_in_data)
        data_bytes += bmp

    # 5. Assemble full file
    file_bytes = header + bytes(index_bytes) + bytes(data_bytes)

    # 6. Compute CRC32 over entire file with bytes 28..31 treated as 0
    crc_input = file_bytes[:28] + b'\x00\x00\x00\x00' + file_bytes[32:]
    crc = zlib.crc32(crc_input) & 0xFFFFFFFF

    # 7. Patch CRC into header
    file_bytes = file_bytes[:28] + struct.pack('<I', crc) + file_bytes[32:]

    # 8. Write
    out_dir = Path(out_path).parent
    if str(out_dir) and not out_dir.exists():
        out_dir.mkdir(parents=True)
    with open(out_path, 'wb') as f:
        f.write(file_bytes)

    # 9. Print summary
    file_size = len(file_bytes)
    print()
    print(f"Output: {out_path}")
    print(f"  magic        : FNT1")
    print(f"  version      : {version}")
    print(f"  bpp          : {bpp}")
    print(f"  glyph size   : {glyph_w}x{glyph_h}")
    print(f"  glyph count  : {glyph_count}")
    print(f"  per glyph    : {per_glyph} bytes")
    print(f"  index off    : {index_off}")
    print(f"  data off     : {data_off}")
    print(f"  first cp     : U+{first_cp:04X}  ({chr(first_cp)})")
    print(f"  last cp      : U+{last_cp:04X}  ({chr(last_cp)})")
    print(f"  crc32        : 0x{crc:08X}")
    print(f"  file size    : {file_size} B  ({file_size/1024:.1f} KB)")
    return True

# =====================================================================
# CLI
# =====================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Generate .fnt font file for ESP32-S3 remote controller"
    )
    parser.add_argument('--ttf', required=True, help='Font file (.ttf or .otf)')
    parser.add_argument('--size', type=int, required=True, help='Glyph height in pixels (e.g. 16, 24)')
    parser.add_argument('--subset', choices=list(SUBSETS.keys()),
                        help='Named subset (gb2312_level1 or gb2312_full)')
    parser.add_argument('--chars', help='Custom string of characters to include')
    parser.add_argument('--chars-from', nargs='+', metavar='SRC',
                        help='Take the Han characters used in the C string literals of these files')
    parser.add_argument('--out', required=True, help='Output .fnt path')
    args = parser.parse_args()

    if not os.path.isfile(args.ttf):
        print(f"ERROR: Font file not found: {args.ttf}")
        sys.exit(1)

    given = [bool(args.subset), bool(args.chars), bool(args.chars_from)]
    if sum(given) != 1:
        print("ERROR: Specify exactly one of --subset, --chars, --chars-from")
        sys.exit(1)

    if args.subset:
        chars = SUBSETS[args.subset]()
        source = 'subset=' + args.subset
    elif args.chars_from:
        chars = _chars_from_sources(args.chars_from)
        source = 'chars-from ' + ', '.join(args.chars_from)
        if not chars:
            print("ERROR: No CJK characters found in the given source files")
            sys.exit(1)
    else:
        chars = args.chars
        source = 'custom chars'

    codepoints = [ord(c) for c in chars]
    codepoints = [cp for cp in codepoints if cp >= 0x20]  # drop control chars
    print(f"Input: {len(codepoints)} unique codepoints from {source}")

    ok = _build_fnt(args.ttf, args.size, codepoints, args.out)
    if not ok:
        sys.exit(1)

    # Sanity checks (per spec § 五)
    with open(args.out, 'rb') as f:
        raw = f.read()
    magic = raw[:4]
    assert magic == b'FNT1', "Magic mismatch"
    hdr = struct.unpack('<4s H B B B B H I I I I I', raw[:32])
    idx_off = hdr[7]
    data_off = hdr[8]
    count = hdr[6]
    expected_size = data_off + count * ((args.size + 7) // 8) * args.size
    assert len(raw) == expected_size, f"Size mismatch: {len(raw)} != {expected_size}"

    # CRC32 verify
    crc_input = raw[:28] + b'\x00\x00\x00\x00' + raw[32:]
    crc_stored = struct.unpack('<I', raw[28:32])[0]
    crc_calc = zlib.crc32(crc_input) & 0xFFFFFFFF
    assert crc_stored == crc_calc, f"CRC mismatch: stored=0x{crc_stored:08X} calc=0x{crc_calc:08X}"

    # Index ascending
    for i in range(1, count):
        prev_cp = struct.unpack('<I', raw[idx_off + 8*(i-1):idx_off + 8*(i-1)+4])[0]
        cur_cp  = struct.unpack('<I', raw[idx_off + 8*i:idx_off + 8*i+4])[0]
        assert cur_cp > prev_cp, f"Index not ascending at i={i}: U+{prev_cp:04X} -> U+{cur_cp:04X}"

    # Ink self-check. A clipped glyph (the anchor="la" bug) has almost no pixels,
    # so a cluster of near-empty bitmaps means the rasterizer is cropping again.
    glyph_w = hdr[3]
    glyph_h = hdr[4]
    stride = (glyph_w + 7) // 8
    per_glyph = stride * glyph_h
    inks = []
    for i in range(count):
        off = data_off + i * per_glyph
        inks.append(_ink_count(raw[off:off + per_glyph], glyph_w, glyph_h))

    inks_sorted = sorted(inks)
    thin = [(struct.unpack('<I', raw[idx_off + 8*i: idx_off + 8*i + 4])[0], inks[i])
            for i in range(count) if inks[i] < MIN_INK]
    print(f"\nInk: min={inks_sorted[0]} median={inks_sorted[len(inks_sorted)//2]} "
          f"mean={sum(inks)/len(inks):.1f} max={inks_sorted[-1]}")
    print(f"     glyphs with ink < {MIN_INK}: {len(thin)}")

    if len(thin) * 100 > count * 5:
        print(f"[FAIL] {len(thin)} / {count} glyphs are nearly empty - the rasterizer is "
              f"clipping again. Inspect _render_glyph()'s baseline/text anchor.")
        for cp, ink in thin[:16]:
            print(f"       U+{cp:04X} ink={ink}")
        sys.exit(2)

    print("\n[PASS] All sanity checks OK.")

if __name__ == '__main__':
    main()