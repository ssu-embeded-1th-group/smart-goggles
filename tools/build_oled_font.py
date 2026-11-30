#!/usr/bin/env python3
"""
build_oled_font.py - BDF 비트맵 글꼴을 OLED용 압축 글꼴 파일(.sgf.gz)로 변환 (PC에서 한 번 실행)

  python3 tools/build_oled_font.py Galmuri11.bdf fonts/galmuri11.sgf.gz
  python3 tools/build_oled_font.py Galmuri9.bdf  fonts/galmuri9.sgf.gz

담는 글자: ASCII(0x20~0x7E), 한글 완성형 11,172자, 호환 자모, 자주 쓰는 기호 몇 개
형식 (SGF1, 모든 정수는 little-endian)
  "SGF1" | u8 ascent | u8 descent | u32 글자 수
  글자 표 (코드포인트 순): u32 코드포인트 | u32 비트맵 오프셋
  글자 자료: i8 xoff | i8 yoff | u8 w | u8 h | u8 advance | 비트맵 (w×h 비트를 행 순서로 이어 붙임, MSB 먼저)
  yoff는 BDF와 같음: 기준선에서 글자 상자 아랫변까지 (위쪽이 +)
"""

import gzip
import struct
import sys

SYMBOLS = [0x00B0, 0x00B7, 0x00D7, 0x2013, 0x2026, 0x2190, 0x2191, 0x2192, 0x2193, 0x25B2, 0x25B6, 0x25BC, 0x25C0]


def wanted(cp: int) -> bool:
    return 0x20 <= cp <= 0x7E or 0xAC00 <= cp <= 0xD7A3 or 0x3131 <= cp <= 0x318E or cp in SYMBOLS


def parse_bdf(path: str):
    ascent = descent = 0
    glyphs = {}
    with open(path, encoding="latin-1") as f:
        lines = iter(f.read().splitlines())
    for line in lines:
        if line.startswith("FONT_ASCENT "):
            ascent = int(line.split()[1])
        elif line.startswith("FONT_DESCENT "):
            descent = int(line.split()[1])
        elif line.startswith("STARTCHAR"):
            cp = advance = None
            w = h = xoff = yoff = 0
            rows = []
            for line in lines:
                if line.startswith("ENCODING "):
                    cp = int(line.split()[1])
                elif line.startswith("DWIDTH "):
                    advance = int(line.split()[1])
                elif line.startswith("BBX "):
                    w, h, xoff, yoff = (int(v) for v in line.split()[1:5])
                elif line == "BITMAP":
                    for _ in range(h):
                        rows.append(int(next(lines), 16))
                elif line == "ENDCHAR":
                    break
            if cp is not None and wanted(cp):
                row_bits = ((w + 7) // 8) * 8
                glyphs[cp] = (xoff, yoff, w, h, advance, [r >> (row_bits - w) for r in rows])
    return ascent, descent, glyphs


def pack(ascent, descent, glyphs) -> bytes:
    codes = sorted(glyphs)
    table = bytearray()
    data = bytearray()
    for cp in codes:
        xoff, yoff, w, h, advance, rows = glyphs[cp]
        table += struct.pack("<II", cp, len(data))
        data += struct.pack("<bbBBB", xoff, yoff, w, h, advance)
        bits = 0
        nbits = 0
        out = bytearray()
        for r in rows:
            bits = (bits << w) | r
            nbits += w
            while nbits >= 8:
                nbits -= 8
                out.append((bits >> nbits) & 0xFF)
        if nbits:
            out.append((bits << (8 - nbits)) & 0xFF)
        data += out
    return b"SGF1" + struct.pack("<BBI", ascent, descent, len(codes)) + bytes(table) + bytes(data)


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    ascent, descent, glyphs = parse_bdf(sys.argv[1])
    raw = pack(ascent, descent, glyphs)
    with open(sys.argv[2], "wb") as f:
        f.write(gzip.compress(raw, compresslevel=9, mtime=0))     # mtime=0: 같은 입력이면 같은 파일
    hangul = sum(1 for cp in glyphs if 0xAC00 <= cp <= 0xD7A3)
    print(f"{sys.argv[2]}: 글자 {len(glyphs)}개 (한글 {hangul}), 원본 {len(raw)} B")
    return 0


if __name__ == "__main__":
    sys.exit(main())
