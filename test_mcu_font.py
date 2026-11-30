"""
test_mcu_font.py - 펌웨어가 직접 그리는 한글(sketch/oled_font_ko.h) 테스트

  · 헤더가 sketch.ino의 한글 문구와 맞는지 (문구를 바꾸고 tools/build_mcu_font.py를 안 돌리면 실패)
  · C++ 헤더의 UTF-8 해석·글자 찾기·폭이 Python 글꼴(oled_canvas.Font)과 같은지

실행: python3 -m unittest test_mcu_font
"""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest

from oled_canvas import font

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import build_mcu_font  # noqa: E402

SAMPLES = ["위성 찾는 중", "오른쪽", "GPS TX → 보드 D0", "위성 12 H0.9", "진북 123° (보정 전)", "ASCII ~!@#", "뷁"]


class TestMcuFont(unittest.TestCase):

    def test_header_is_up_to_date(self):
        result = subprocess.run([sys.executable, os.path.join(ROOT, "tools", "build_mcu_font.py"), "--check"],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_literals_are_collected_without_comments(self):
        source = '// "주석은 빼기"\nput("안녕 \\"따옴표\\"");  /* "여기도" */ char c = \'"\';\nput("다음");'
        self.assertEqual(build_mcu_font.string_literals(source), ['안녕 \\"따옴표\\"', "다음"])
        chars = build_mcu_font.wanted_chars(source)
        self.assertIn("녕", chars)
        self.assertNotIn("주", chars)
        self.assertNotIn("여", chars)

    def test_cpp_header_matches_python_font(self):
        compiler = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if compiler is None:
            self.skipTest("C++ 컴파일러 없음")
        with tempfile.TemporaryDirectory() as build_dir:
            binary = os.path.join(build_dir, "font_test")
            build = subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(ROOT, "sketch"),
                                    os.path.join(ROOT, "tests", "oled_font_ko_test.cpp"), "-o", binary],
                                   capture_output=True, text=True)
            self.assertEqual(build.returncode, 0, build.stderr)
            out = subprocess.run([binary] + SAMPLES, capture_output=True, text=True, timeout=30).stdout.splitlines()
        fonts = [font("galmuri11-bold"), font("galmuri11"), font("galmuri9")]
        for text, line in zip(SAMPLES, out):
            expected = [f.width(text.replace("뷁", "?")) for f in fonts]    # 헤더에 없는 글자는 '?'
            self.assertEqual([int(v) for v in line.split()], expected, text)
        xoff, yoff, w, h, adv, rows = fonts[1].glyph(ord("가"))
        expected_bitmap = "/".join("".join("#" if r & (1 << (w - 1 - c)) else "." for c in range(w)) for r in rows) + "/"
        self.assertEqual(out[len(SAMPLES)], expected_bitmap)


if __name__ == "__main__":
    unittest.main()
