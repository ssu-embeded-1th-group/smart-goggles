"""
test_oled_canvas.py - 한글 OLED 화면(oled_canvas.py, oled_screens.py) 테스트

  · 갈무리 글꼴 파일 읽기·글자 폭·말줄임
  · 화면 그리기 (글자, QR이 qrcodegen 모듈과 픽셀 단위로 같은지)
  · 펌웨어 흉내(FakeMcu)로 조각 전송·CRC 확인·MCU 재시작 복구·Bridge 요청 크기(256바이트) 확인

실행: python3 -m unittest test_oled_canvas
"""

import base64
import random
import unittest

import qrcodegen

from oled_canvas import (CANVAS_BYTES, CHUNK_BYTES, Canvas, CanvasSender, changed_ranges, crc16, font)
from oled_screens import qr_fits, render


def msgpack_size(value) -> int:
    """MessagePack으로 인코딩했을 때의 크기 (정수·문자열·배열만)"""
    if isinstance(value, int):
        return 1 if 0 <= value < 128 else (3 if 0 <= value < 65536 else 5)
    if isinstance(value, str):
        n = len(value.encode("utf-8"))
        return n + (1 if n < 32 else 2 if n < 256 else 3)
    if isinstance(value, list):
        return 1 + sum(msgpack_size(v) for v in value)
    raise TypeError(value)


class FakeMcu:
    """펌웨어의 oled_canvas_write / show / clear를 그대로 흉내냄 (요청 크기 256바이트 제한 포함)"""

    REQUEST_LIMIT = 256

    def __init__(self):
        self.pending = bytearray(CANVAS_BYTES)
        self.active = None
        self.force = None
        self.calls = []
        self.max_request = 0

    def reset(self):
        self.pending = bytearray(CANVAS_BYTES)
        self.active = None

    def call(self, name, *args):
        size = msgpack_size([0, 1, name, list(args)])
        self.max_request = max(self.max_request, size)
        if size > self.REQUEST_LIMIT:
            raise RuntimeError("message size exceeds the limit")
        self.calls.append((name, args))
        if name == "oled_canvas_write":
            offset, b64 = args
            data = base64.b64decode(b64, validate=True)
            if not data or len(data) > 192 or offset < 0 or offset + len(data) > CANVAS_BYTES:
                return False
            self.pending[offset:offset + len(data)] = data
            return True
        if name == "oled_canvas_show":
            ttl, flags, crc = args
            if crc16(bytes(self.pending)) != crc:
                return False
            self.active = bytes(self.pending)
            self.force = bool(flags & 1)
            return True
        if name == "oled_canvas_clear":
            self.active = None
            return True
        return ""


def pixel(buf, x, y):
    return bool(buf[(y >> 3) * 128 + x] & (1 << (y & 7)))


class TestFont(unittest.TestCase):

    def test_fonts_cover_hangul_and_ascii(self):
        for name in ("galmuri11", "galmuri11-bold", "galmuri9"):
            f = font(name)
            self.assertTrue(all(f.has(cp) for cp in (0xAC00, 0xD7A3, ord("A"), ord("~"), 0x3131, 0x2192, 0x00B7)), name)
        self.assertEqual(font("galmuri11").width("가나다"), 36)       # 한글 12px
        self.assertEqual(font("galmuri9").width("가나다"), 30)        # 한글 10px
        self.assertEqual(font("galmuri11").line_height, 13)

    def test_fit_adds_ellipsis_and_missing_glyph_falls_back(self):
        f = font("galmuri11")
        fitted = f.fit("숭실대학교 정보과학관 앞 광장", 80)
        self.assertTrue(fitted.endswith("…"))
        self.assertLessEqual(f.width(fitted), 80)
        self.assertEqual(f.fit("짧음", 80), "짧음")
        self.assertEqual(f.glyph(0x1F600), f.glyph(ord("?")))       # 글꼴에 없는 이모지 → '?'


class TestCanvas(unittest.TestCase):

    def test_text_draws_inside_line_box(self):
        c = Canvas()
        width = c.text(0, 10, "한글 ABC", font("galmuri11"))
        self.assertEqual(width, font("galmuri11").width("한글 ABC"))
        rows = {y for y in range(64) for x in range(128) if pixel(c.buf, x, y)}
        self.assertGreaterEqual(min(rows), 10)
        self.assertLess(max(rows), 10 + font("galmuri11").line_height)

    def test_qr_pixels_match_library_modules(self):
        payload = "http://172.30.1.8/p/ABCDEFGH"
        c = Canvas()
        total = c.qr(payload, 0, 1)
        code = qrcodegen.QrCode.encode_segments(qrcodegen.QrSegment.make_segments(payload),
                                                qrcodegen.QrCode.Ecc.LOW, 1, 3, -1, True)
        size = code.get_size()
        self.assertEqual(total, (size + 2) * 2)
        for my in range(size):
            for mx in range(size):
                lit = pixel(c.buf, (mx + 1) * 2, 1 + (my + 1) * 2)
                self.assertEqual(lit, not code.get_module(mx, my))   # 밝은 바탕에 어두운 칸
        self.assertTrue(pixel(c.buf, 0, 1))                          # 여백은 밝음

    def test_all_screen_kinds_render(self):
        frames = [
            ("text", "코스 설정됨", "숭실대 정문 앞 광장", "안내를 시작합니다", "1/4"),
            ("menu", "메뉴", "2/6", "데모 코스", "탭 다음 · 1초 선택"),
            ("qr", "WIFI:T:WPA;S:SG-SETUP-AB12;P:abcdefghjk;;", "Wi-Fi 설정", "1/2", "Wi-Fi 접속"),
            ("text", "", "", "", ""),
        ]
        for frame in frames:
            data = render(frame)
            self.assertEqual(len(data), CANVAS_BYTES)
        self.assertNotEqual(render(frames[0]), render(frames[1]))
        bottom = render(frames[1])[7 * 128:]                         # 맨 아래 페이지(56~63줄)는 진행 막대 자리
        self.assertEqual(bytes(bottom), bytes(128))
        with self.assertRaises(ValueError):
            render(("unknown",))

    def test_qr_fits(self):
        self.assertTrue(qr_fits("http://192.168.100.200/p/ABCDEFGH"))
        self.assertFalse(qr_fits("x" * 80))


class TestCanvasSender(unittest.TestCase):

    def test_changed_ranges_reconstruct_new_buffer(self):
        rng = random.Random(7)
        for _ in range(50):
            old = bytes(rng.randrange(256) for _ in range(CANVAS_BYTES))
            new = bytearray(old)
            for _ in range(rng.randrange(0, 20)):
                i = rng.randrange(CANVAS_BYTES)
                new[i] = rng.randrange(256)
            rebuilt = bytearray(old)
            for start, end in changed_ranges(old, bytes(new)):
                rebuilt[start:end] = new[start:end]
            self.assertEqual(bytes(rebuilt), bytes(new))
        self.assertEqual(changed_ranges(None, bytes(10)), [(0, 10)])
        self.assertEqual(changed_ranges(bytes(10), bytes(10)), [])

    def test_full_then_diff_then_recover_after_mcu_reset(self):
        mcu = FakeMcu()
        sender = CanvasSender(mcu)
        first = render(("menu", "메뉴", "1/6", "관리 화면 QR", "탭 다음 · 1초 선택"))
        self.assertTrue(sender.show(first, 3000, True))
        self.assertEqual(mcu.active, first)
        self.assertTrue(mcu.force)
        full = sender.sent_bytes
        self.assertEqual(full, CANVAS_BYTES)

        second = render(("menu", "메뉴", "2/6", "데모 코스", "탭 다음 · 1초 선택"))
        self.assertTrue(sender.show(second, 3000, True))
        self.assertEqual(mcu.active, second)
        self.assertLess(sender.sent_bytes - full, CANVAS_BYTES // 2)  # 바뀐 부분만

        before = sender.sent_bytes
        self.assertTrue(sender.show(second, 3000, True))              # 같은 화면: 다시 보낼 바이트 없음
        self.assertEqual(sender.sent_bytes, before)

        mcu.reset()                                                   # MCU가 다시 시작함
        third = render(("menu", "메뉴", "3/6", "진동 시험", "탭 다음 · 1초 선택"))
        self.assertTrue(sender.show(third, 3000, False))              # CRC가 안 맞아 전체를 다시 보냄
        self.assertEqual(mcu.active, third)
        self.assertFalse(mcu.force)

    def test_requests_fit_mcu_buffer(self):
        """실기에서 발견: MCU의 Bridge 요청 버퍼는 256바이트"""
        mcu = FakeMcu()
        CanvasSender(mcu).show(bytes(range(256)) * 4, 3000, True)    # 모든 바이트가 다른 최악의 화면
        self.assertLessEqual(mcu.max_request, FakeMcu.REQUEST_LIMIT)
        writes = [c for c in mcu.calls if c[0] == "oled_canvas_write"]
        self.assertTrue(all(len(base64.b64decode(c[1][1])) <= CHUNK_BYTES for c in writes))

    def test_write_failure_retries_with_full_buffer(self):
        mcu = FakeMcu()
        sender = CanvasSender(mcu)
        failures = [1]
        original = mcu.call

        def flaky(name, *args):
            if name == "oled_canvas_write" and failures[0]:
                failures[0] -= 1
                return False
            return original(name, *args)
        mcu.call = flaky
        data = render(("text", "온라인", "SG-DEMO", "10.70.1.5", ""))
        self.assertTrue(sender.show(data, 3000, True))
        self.assertEqual(mcu.active, data)


if __name__ == "__main__":
    unittest.main()
