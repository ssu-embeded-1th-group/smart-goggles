#!/usr/bin/env python3
"""
build_mcu_font.py - 펌웨어가 OLED에 직접 그리는 한글 글자만 골라 C 헤더로 만듦 (PC에서 실행)

  python3 tools/build_mcu_font.py            sketch/oled_font_ko.h 다시 만들기
  python3 tools/build_mcu_font.py --check    헤더가 sketch.ino의 글자와 맞는지만 확인 (테스트·CI용)

  · sketch/sketch.ino의 문자열 리터럴(주석 제외)에 들어 있는 모든 글자 + ASCII 전체를 담음
  · 글꼴 3종 (fonts/*.sgf.gz, 갈무리 SIL OFL 1.1): KO_BOLD = 갈무리11 Bold, KO_REGULAR = 갈무리11, KO_SMALL = 갈무리9
  · sketch.ino의 한글 문구를 바꾸거나 새로 넣으면 이 스크립트를 다시 실행해야 함 (test_mcu_font가 확인)
"""

import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

from oled_canvas import Font  # noqa: E402

SKETCH = os.path.join(ROOT, "sketch", "sketch.ino")
HEADER = os.path.join(ROOT, "sketch", "oled_font_ko.h")
FONTS = [("KO_BOLD", "galmuri11-bold"), ("KO_REGULAR", "galmuri11"), ("KO_SMALL", "galmuri9")]


def string_literals(source: str):
    """C 소스의 문자열 리터럴 내용 (// 주석과 /* */ 주석은 건너뜀)"""
    out = []
    i, n = 0, len(source)
    while i < n:
        c = source[i]
        if source.startswith("//", i):
            i = source.find("\n", i)
            i = n if i < 0 else i
        elif source.startswith("/*", i):
            i = source.find("*/", i + 2)
            i = n if i < 0 else i + 2
        elif c == "'":
            j = i + 1
            while j < n and source[j] != "'":
                j += 2 if source[j] == "\\" else 1
            i = j + 1
        elif c == '"':
            j = i + 1
            buf = []
            while j < n and source[j] != '"':
                if source[j] == "\\":
                    buf.append(source[j:j + 2])
                    j += 2
                else:
                    buf.append(source[j])
                    j += 1
            out.append("".join(buf))
            i = j + 1
        else:
            i += 1
    return out


def wanted_chars(source: str):
    chars = {chr(c) for c in range(0x20, 0x7F)}
    for literal in string_literals(source):
        chars.update(ch for ch in literal if ord(ch) > 0x7E)
    return sorted(chars, key=ord)


def build(source: str) -> str:
    chars = wanted_chars(source)
    lines = [
        "#pragma once",
        "// oled_font_ko.h — 자동 생성 파일 (tools/build_mcu_font.py). 직접 고치지 말 것",
        "// 글꼴: 갈무리(Galmuri) © Lee Minseo, SIL Open Font License 1.1 (fonts/OFL-Galmuri.txt)",
        f"// 글자 {len(chars)}개: ASCII + sketch.ino 문자열에 쓰인 한글·기호",
        "",
        "#include <stdint.h>",
        "",
        "struct KoGlyph {",
        "  uint32_t cp;          // 유니코드",
        "  uint16_t offset;      // KoFont::bitmap 안의 시작 위치",
        "  int8_t xoff, yoff;    // BDF와 같음 (yoff: 기준선에서 글자 상자 아랫변까지, 위쪽 +)",
        "  uint8_t w, h, advance;",
        "};",
        "",
        "struct KoFont {",
        "  const KoGlyph *glyphs;",
        "  uint16_t count;",
        "  const uint8_t *bitmap;  // 글자마다 w×h 비트를 행 순서로 이어 붙임 (MSB 먼저)",
        "  uint8_t top;            // 기준선 위 높이 (한글 기준)",
        "  uint8_t line_height;",
        "};",
        "",
    ]
    for cname, fname in FONTS:
        font = Font(os.path.join(ROOT, "fonts", f"{fname}.sgf.gz"))
        glyph_rows = []
        bitmap = bytearray()
        for ch in chars:
            xoff, yoff, w, h, advance, rows = font.glyph(ord(ch))
            if not font.has(ord(ch)):
                raise SystemExit(f"{fname}에 '{ch}'(U+{ord(ch):04X}) 글자가 없음")
            label = "backslash" if ch == "\\" else ch       # 주석 끝의 \는 다음 줄을 이어 붙이므로 이름으로 씀
            glyph_rows.append(f"  {{0x{ord(ch):04X}, {len(bitmap)}, {xoff}, {yoff}, {w}, {h}, {advance}}},  // {label}")
            bits = 0
            nbits = 0
            for r in rows:
                bits = (bits << w) | r
                nbits += w
                while nbits >= 8:
                    nbits -= 8
                    bitmap.append((bits >> nbits) & 0xFF)
            if nbits:
                bitmap.append((bits << (8 - nbits)) & 0xFF)
        lines.append(f"static const KoGlyph {cname}_GLYPHS[] = {{")
        lines += glyph_rows
        lines.append("};")
        lines.append(f"static const uint8_t {cname}_BITMAP[] = {{")
        for i in range(0, len(bitmap), 20):
            lines.append("  " + ", ".join(f"0x{b:02X}" for b in bitmap[i:i + 20]) + ",")
        lines.append("};")
        lines.append(f"static const KoFont {cname} = {{ {cname}_GLYPHS, {len(chars)}, {cname}_BITMAP, "
                     f"{font.top}, {font.line_height} }};")
        lines.append("")
    lines += [
        "// UTF-8 한 글자를 읽어 코드포인트를 돌려주고 s를 다음 글자로 옮김 (잘못된 바이트는 '?')",
        "inline uint32_t ko_next_char(const char *&s) {",
        "  uint8_t c = (uint8_t)*s++;",
        "  if (c < 0x80) return c;",
        "  int extra = (c >= 0xF0) ? 3 : (c >= 0xE0) ? 2 : (c >= 0xC0) ? 1 : -1;",
        "  if (extra < 0) return '?';",
        "  uint32_t cp = c & (0x3F >> extra);",
        "  for (int i = 0; i < extra; i++) {",
        "    uint8_t d = (uint8_t)*s;",
        "    if ((d & 0xC0) != 0x80) return '?';",
        "    cp = (cp << 6) | (d & 0x3F);",
        "    s++;",
        "  }",
        "  return cp;",
        "}",
        "",
        "// 글자 찾기 (이진 탐색). 없으면 '?'",
        "inline const KoGlyph *ko_glyph(const KoFont &f, uint32_t cp) {",
        "  int lo = 0, hi = (int)f.count - 1;",
        "  while (lo <= hi) {",
        "    int mid = (lo + hi) / 2;",
        "    if (f.glyphs[mid].cp == cp) return &f.glyphs[mid];",
        "    if (f.glyphs[mid].cp < cp) lo = mid + 1; else hi = mid - 1;",
        "  }",
        "  return cp == '?' ? nullptr : ko_glyph(f, '?');",
        "}",
        "",
        "inline int ko_text_width(const KoFont &f, const char *s) {",
        "  int width = 0;",
        "  while (*s) {",
        "    const KoGlyph *g = ko_glyph(f, ko_next_char(s));",
        "    if (g) width += g->advance;",
        "  }",
        "  return width;",
        "}",
        "",
        "// 글자 g의 (col, row) 픽셀이 켜져 있는지",
        "inline bool ko_glyph_pixel(const KoFont &f, const KoGlyph *g, uint8_t col, uint8_t row) {",
        "  uint16_t bit = (uint16_t)row * g->w + col;",
        "  return (f.bitmap[g->offset + (bit >> 3)] >> (7 - (bit & 7))) & 1;",
        "}",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    with open(SKETCH, encoding="utf-8") as f:
        header = build(f.read())
    if "--check" in sys.argv:
        try:
            with open(HEADER, encoding="utf-8") as f:
                current = f.read()
        except OSError:
            current = ""
        if current != header:
            print("sketch/oled_font_ko.h가 오래됨: python3 tools/build_mcu_font.py 를 실행하세요")
            return 1
        print("sketch/oled_font_ko.h 최신")
        return 0
    with open(HEADER, "w", encoding="utf-8") as f:
        f.write(header)
    print(f"{HEADER}: 글자 {len(wanted_chars(open(SKETCH, encoding='utf-8').read()))}개")
    return 0


if __name__ == "__main__":
    sys.exit(main())
