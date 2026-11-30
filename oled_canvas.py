"""
oled_canvas.py - OLED(128×64) 화면을 Linux에서 그려 MCU로 보냄 (한글 지원)

  · 글꼴: 갈무리(Galmuri, SIL OFL 1.1) 비트맵 글꼴을 tools/build_oled_font.py로 변환한 fonts/*.sgf.gz
  · Canvas: 글자(한글·영문)·QR·선·사각형을 1비트 화면에 그림
  · CanvasSender: 지난번에 보낸 화면과 달라진 바이트만 나눠 보내고(Bridge 요청 한 개는 256바이트까지),
                  CRC16으로 MCU에 들어간 화면이 맞는지 확인. MCU가 다시 시작해 어긋나면 전체를 다시 보냄

화면 바이트 순서는 SSD1309 페이지 형식과 같음: buf[(y // 8) * 128 + x]의 비트 (y % 8)
"""

import base64
import gzip
import os
import struct
from typing import Any, Dict, List, Optional, Sequence, Tuple

import qrcodegen

WIDTH, HEIGHT = 128, 64
CANVAS_BYTES = WIDTH * HEIGHT // 8
CHUNK_BYTES = 150                     # base64 200자: 요청 하나가 256바이트를 넘지 않게
MERGE_GAP = 12                        # 바뀐 구간 사이가 이보다 가까우면 한 번에 보냄
FONT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fonts")
FALLBACK_CHAR = "?"


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (펌웨어 canvas_crc16과 같은 계산)"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Font:
    """SGF1 글꼴 (tools/build_oled_font.py 형식). 글자는 처음 쓸 때 풀어서 보관"""

    def __init__(self, path: str):
        with open(path, "rb") as f:
            raw = gzip.decompress(f.read())
        if raw[:4] != b"SGF1":
            raise ValueError(f"글꼴 형식이 아님: {path}")
        self.ascent, self.descent, count = struct.unpack_from("<BBI", raw, 4)
        table = 10
        self._data = raw[table + count * 8:]
        self._index: Dict[int, int] = {}
        for i in range(count):
            cp, offset = struct.unpack_from("<II", raw, table + i * 8)
            self._index[cp] = offset
        self._cache: Dict[int, Tuple[int, int, int, int, int, List[int]]] = {}
        # 한글·영문 대문자 기준 높이 (줄 배치용): 기준선 위로 top, 아래로 bottom
        probe = [self.glyph(ord(c)) for c in "가힣ㄱAgy|" if self.has(ord(c))]
        self.top = max(g[1] + g[3] for g in probe)
        self.bottom = min(g[1] for g in probe)
        self.line_height = self.top - self.bottom

    def has(self, cp: int) -> bool:
        return cp in self._index

    def glyph(self, cp: int) -> Tuple[int, int, int, int, int, List[int]]:
        """(xoff, yoff, w, h, advance, 행별 비트) 없는 글자는 '?'"""
        if cp not in self._index:
            cp = ord(FALLBACK_CHAR)
        if cp not in self._cache:
            offset = self._index[cp]
            xoff, yoff, w, h, advance = struct.unpack_from("<bbBBB", self._data, offset)
            bits = int.from_bytes(self._data[offset + 5: offset + 5 + (w * h + 7) // 8], "big")
            total = ((w * h + 7) // 8) * 8
            rows = [(bits >> (total - (r + 1) * w)) & ((1 << w) - 1) for r in range(h)] if w else [0] * h
            self._cache[cp] = (xoff, yoff, w, h, advance, rows)
        return self._cache[cp]

    def width(self, text: str) -> int:
        return sum(self.glyph(ord(c))[4] for c in text)

    def fit(self, text: str, max_width: int) -> str:
        """max_width에 들어가게 자르고 끝에 '…'"""
        if self.width(text) <= max_width:
            return text
        ellipsis = "…" if self.has(0x2026) else "~"
        while text and self.width(text + ellipsis) > max_width:
            text = text[:-1]
        return text + ellipsis


_fonts: Dict[str, Font] = {}


def font(name: str) -> Font:
    """fonts/<name>.sgf.gz (한 번만 읽음)"""
    if name not in _fonts:
        _fonts[name] = Font(os.path.join(FONT_DIR, f"{name}.sgf.gz"))
    return _fonts[name]


class Canvas:
    def __init__(self):
        self.buf = bytearray(CANVAS_BYTES)

    def pixel(self, x: int, y: int, on: bool = True) -> None:
        if 0 <= x < WIDTH and 0 <= y < HEIGHT:
            i = (y >> 3) * WIDTH + x
            if on:
                self.buf[i] |= 1 << (y & 7)
            else:
                self.buf[i] &= ~(1 << (y & 7)) & 0xFF

    def fill_rect(self, x: int, y: int, w: int, h: int, on: bool = True) -> None:
        for yy in range(y, y + h):
            for xx in range(x, x + w):
                self.pixel(xx, yy, on)

    def hline(self, x0: int, x1: int, y: int) -> None:
        self.fill_rect(x0, y, x1 - x0 + 1, 1)

    def text(self, x: int, top: int, text: str, fnt: Font, on: bool = True) -> int:
        """top = 줄의 맨 윗 픽셀. 그린 폭을 돌려줌"""
        baseline = top + fnt.top - 1
        pen = x
        for ch in text:
            xoff, yoff, w, h, advance, rows = fnt.glyph(ord(ch))
            for r, bits in enumerate(rows):
                y = baseline - (yoff + h - 1 - r)
                for c in range(w):
                    if bits & (1 << (w - 1 - c)):
                        self.pixel(pen + xoff + c, y, on)
            pen += advance
        return pen - x

    def text_center(self, top: int, text: str, fnt: Font, left: int = 0, width: int = WIDTH) -> None:
        text = fnt.fit(text, width)
        self.text(left + (width - fnt.width(text)) // 2, top, text, fnt)

    def qr(self, payload: str, x: int, y: int, max_version: int = 3) -> int:
        """밝은 바탕(1칸 여백)에 어두운 칸으로 QR을 그림. 그린 한 변의 픽셀 수를 돌려줌"""
        segs = qrcodegen.QrSegment.make_segments(payload)
        code = qrcodegen.QrCode.encode_segments(segs, qrcodegen.QrCode.Ecc.LOW, 1, max_version, -1, True)
        size = code.get_size()
        scale = 2 if (size + 2) * 2 <= HEIGHT else 1
        total = (size + 2) * scale
        self.fill_rect(x, y, total, total)
        for my in range(size):
            for mx in range(size):
                if code.get_module(mx, my):
                    self.fill_rect(x + (mx + 1) * scale, y + (my + 1) * scale, scale, scale, on=False)
        return total

    def bytes(self) -> bytes:
        return bytes(self.buf)


def changed_ranges(old: Optional[bytes], new: bytes) -> List[Tuple[int, int]]:
    """다시 보내야 할 (시작, 끝) 구간 목록. old가 없으면 전체"""
    if old is None:
        return [(0, len(new))]
    ranges: List[Tuple[int, int]] = []
    i = 0
    while i < len(new):
        if old[i] == new[i]:
            i += 1
            continue
        start = i
        end = i + 1
        while end < len(new) and (old[end] != new[end] or
                                  any(old[j] != new[j] for j in range(end, min(end + MERGE_GAP, len(new))))):
            end += 1
        ranges.append((start, end))
        i = end
    return ranges


class CanvasSender:
    """화면을 MCU로 보냄. 달라진 부분만 보내고, CRC가 안 맞으면 전체를 한 번 더 보냄"""

    def __init__(self, bridge: Any):
        self.bridge = bridge
        self.mirror: Optional[bytes] = None       # MCU의 받는 버퍼에 들어 있다고 믿는 내용
        self.sent_bytes = 0                       # 통계 (테스트·로그용)

    def _write(self, data: bytes, ranges: Sequence[Tuple[int, int]]) -> bool:
        for start, end in ranges:
            for offset in range(start, end, CHUNK_BYTES):
                chunk = data[offset:min(end, offset + CHUNK_BYTES)]
                if self.bridge.call("oled_canvas_write", offset, base64.b64encode(chunk).decode("ascii")) is not True:
                    return False
                self.sent_bytes += len(chunk)
        return True

    def show(self, data: bytes, ttl_ms: int, force: bool) -> bool:
        for attempt in range(2):
            ranges = changed_ranges(self.mirror, data)
            if not self._write(data, ranges):
                self.mirror = None
                continue
            self.mirror = data
            if self.bridge.call("oled_canvas_show", ttl_ms, 1 if force else 0, crc16(data)) is True:
                return True
            self.mirror = None                    # MCU 버퍼가 예상과 다름 (MCU 재시작 등) → 전체 다시
        return False

    def clear(self) -> None:
        self.bridge.call("oled_canvas_clear")
