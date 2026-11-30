"""
test_touch_menu.py - 터치 메뉴(touch_menu.py)와 화면 우선순위, 데모 코스 테스트

실행: python3 -m unittest test_touch_menu
"""

import json
import os
import shutil
import tempfile
import unittest

from bridge_interface import MockBridge
from touch_menu import (HINT, MENU_IDLE_S, VIEW_IDLE_S, MenuActions, TouchMenu, ascii_label,
                        format_info_pages, parse_touch)
from web_admin import CourseStore, MAX_COURSES
from wifi_display import FLAG_FORCE, WifiDisplay


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class FakeActions(MenuActions):
    def __init__(self):
        self.calls = []
        self.mode = "online"
        self.course_names = ["CAMPUS GATE", "LIBRARY"]
        self.course_ok = True

    def admin_qr(self):
        self.calls.append("admin_qr")

    def courses(self):
        return list(self.course_names)

    def set_course(self, index):
        self.calls.append(("course", index))
        return self.course_ok

    def vibrate(self, side):
        self.calls.append(("vibrate", side))
        return True

    def info_pages(self):
        return [("WIFI", "SG-DEMO", "10.0.0.5"), ("GPS FIX", "SAT 9/14 CN0 42", "HDOP 0.9")]

    def wifi_mode(self):
        return self.mode

    def wifi_request(self, command):
        self.calls.append(("wifi", command))


class MenuTestBase(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.clock = Clock()
        self.counts = [0, 0, 0, 0, 0, 0]           # pressed, held, taps, doubles, longs, holds
        self.bridge = MockBridge()
        self.bridge.set_handler("read_touch", lambda: ",".join(map(str, self.counts)))
        self.bridge.set_handler("oled_overlay", lambda *a: True)
        self.bridge.set_handler("oled_overlay_clear", lambda: True)
        self.display = WifiDisplay(self.bridge, os.path.join(self.dir, "none.json"), clock=self.clock)
        self.actions = FakeActions()
        self.menu = TouchMenu(self.bridge, self.display, self.actions, clock=self.clock)
        self.menu.poll()                           # 첫 poll은 기준값만 잡음

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def touch(self, kind, times=1, keep_pressed=False):
        index = {"tap": 2, "double": 3, "long": 4, "hold": 5}[kind]
        for _ in range(times):
            self.counts[index] += 1
            self.counts[0] = 1 if keep_pressed else 0
            self.clock.t += 0.5
            self.menu.poll()

    def screen(self):
        return self.menu.render()

    def go_to(self, label):
        for _ in range(10):
            if self.screen()[0] == label:
                return
            self.touch("tap")
        self.fail(f"메뉴에 {label}이 없음")


class TestMenuNavigation(MenuTestBase):

    def test_tap_shows_status_and_double_opens_menu(self):
        self.touch("tap")
        self.assertFalse(self.menu.is_open)
        self.assertGreater(self.display.status_until, self.clock())
        self.touch("double")
        self.assertTrue(self.menu.is_open)
        self.assertEqual(self.screen(), ("ADMIN QR", "1/6 MENU", HINT))

    def test_tap_cycles_and_wraps(self):
        self.touch("double")
        labels = []
        for _ in range(7):
            labels.append(self.screen()[0])
            self.touch("tap")
        self.assertEqual(labels, ["ADMIN QR", "COURSES", "VIBRATION", "SYSTEM INFO", "WIFI SETUP", "CLOSE", "ADMIN QR"])

    def test_hold_runs_item_and_closes(self):
        self.touch("double")
        self.touch("hold")
        self.assertEqual(self.actions.calls, ["admin_qr"])
        self.assertFalse(self.menu.is_open)

    def test_double_goes_back_then_closes(self):
        self.touch("double")
        self.go_to("VIBRATION")
        self.touch("hold")
        self.assertEqual(self.screen()[1], "1/4 VIBRATION")
        self.touch("double")
        self.assertEqual(self.screen()[0], "VIBRATION")
        self.touch("double")
        self.assertFalse(self.menu.is_open)

    def test_vibration_items_stay_in_menu(self):
        self.touch("double")
        self.go_to("VIBRATION")
        self.touch("hold")
        self.touch("hold")                          # LEFT
        self.touch("tap")
        self.touch("hold")                          # RIGHT
        self.assertEqual(self.actions.calls, [("vibrate", "LEFT"), ("vibrate", "RIGHT")])
        self.assertTrue(self.menu.is_open)
        self.go_to("BACK")
        self.touch("hold")
        self.assertEqual(self.screen()[0], "VIBRATION")

    def test_course_selection(self):
        self.touch("double")
        self.go_to("COURSES")
        self.touch("hold")
        self.assertEqual(self.screen()[0], "CAMPUS GATE")
        self.touch("tap")
        self.touch("hold")
        self.assertEqual(self.actions.calls, [("course", 1)])
        self.assertFalse(self.menu.is_open)
        self.assertEqual(self.display.notice, ("COURSE SET", "LIBRARY", "GUIDING NOW"))

    def test_no_courses_explains_how_to_add(self):
        self.actions.course_names = []
        self.touch("double")
        self.go_to("COURSES")
        self.touch("hold")
        self.touch("hold")
        self.assertEqual(self.display.notice[0], "NO COURSES")

    def test_system_info_pages(self):
        self.touch("double")
        self.go_to("SYSTEM INFO")
        self.touch("hold")
        self.assertEqual(self.screen(), ("WIFI", "SG-DEMO", "10.0.0.5"))
        self.touch("tap")
        self.assertEqual(self.screen()[0], "GPS FIX")
        self.touch("hold")                          # 정보 화면에서 누르기 = 뒤로
        self.assertEqual(self.screen()[0], "SYSTEM INFO")

    def test_wifi_item_follows_wifi_mode(self):
        self.touch("double")
        self.go_to("WIFI SETUP")
        self.touch("hold")
        self.assertEqual(self.actions.calls, [("wifi", "setup")])
        self.actions.mode = "setup"
        self.touch("double")
        self.go_to("WIFI CANCEL")
        self.touch("hold")
        self.assertEqual(self.actions.calls[-1], ("wifi", "cancel"))

    def test_idle_timeout_closes(self):
        self.touch("double")
        self.clock.t += MENU_IDLE_S + 1
        self.menu.poll()
        self.assertFalse(self.menu.is_open)
        self.touch("double")
        self.go_to("SYSTEM INFO")
        self.touch("hold")
        self.clock.t += MENU_IDLE_S + 1             # 정보 화면은 더 오래 유지
        self.menu.poll()
        self.assertTrue(self.menu.is_open)
        self.clock.t += VIEW_IDLE_S
        self.menu.poll()
        self.assertFalse(self.menu.is_open)


class TestAccidentalInput(MenuTestBase):

    def test_long_press_outside_menu_toggles_wifi(self):
        self.touch("hold", keep_pressed=True)       # 1초: 메뉴가 닫혀 있으면 무시
        self.assertEqual(self.actions.calls, [])
        self.touch("long")
        self.assertEqual(self.actions.calls, [("wifi", "setup")])

    def test_holding_past_5s_after_menu_action_does_not_toggle_wifi(self):
        self.touch("double")
        self.go_to("CLOSE")
        self.touch("hold", keep_pressed=True)       # 메뉴 닫기 실행, 손은 아직 누르는 중
        self.touch("long", keep_pressed=True)       # 그대로 5초까지 누름
        self.assertEqual(self.actions.calls, [])
        self.counts[0] = 0                          # 손을 뗌
        self.menu.poll()
        self.touch("hold", keep_pressed=True)
        self.touch("long")                          # 새로 누른 5초는 동작
        self.assertEqual(self.actions.calls, [("wifi", "setup")])

    def test_counts_at_startup_and_after_mcu_reset_are_ignored(self):
        bridge = MockBridge()
        bridge.set_handler("read_touch", lambda: "0,0,5,3,1,2")
        menu = TouchMenu(bridge, self.display, self.actions, clock=self.clock)
        self.assertEqual(menu.poll(), [])
        bridge.set_handler("read_touch", lambda: "0,0,0,0,0,0")
        self.assertEqual(menu.poll(), [])
        bridge.set_handler("read_touch", lambda: "0,0,0,1,0,0")
        self.assertEqual(menu.poll(), ["double"])

    def test_parse_touch(self):
        self.assertEqual(parse_touch("1,1200,3,1,0,1"), (True, 1200, 3, 1, 0, 1))
        self.assertEqual(parse_touch("0,0,3,1,0"), (False, 0, 3, 1, 0, 0))      # 예전 펌웨어
        for raw in ("", None, "1,2", "a,b,c,d,e,f"):
            self.assertIsNone(parse_touch(raw))


class TestDisplayPriority(MenuTestBase):

    def sent(self):
        return [c[1] for c in self.bridge.call_history if c[0] == "oled_overlay"]

    def test_menu_is_forced_over_guidance_and_hides_admin_qr(self):
        self.display.show_qr("http://172.30.1.8/p/ABCDEFGH", ("ADMIN", "SCAN TO", "OPEN"), 30)
        self.touch("double")
        self.display.update()
        frame = self.sent()[-1]
        self.assertEqual(frame[2], "ADMIN QR")
        self.assertEqual(frame[6], FLAG_FORCE)       # 길안내 중에도 보임
        self.assertIsNone(self.display.extra_qr)     # 메뉴를 열면 떠 있던 QR은 닫힘

    def test_notice_beats_menu(self):
        self.touch("double")
        self.display.notify(("COURSE SET", "X", ""), 4)
        self.display.update()
        self.assertEqual(self.sent()[-1][2], "COURSE SET")

    def test_closed_menu_clears_overlay(self):
        self.touch("double")
        self.display.update()
        self.touch("double")                         # 닫기
        self.display.update()
        self.assertEqual(self.bridge.call_history[-1][0], "oled_overlay_clear")


class TestCoursesAndLabels(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.store = CourseStore(os.path.join(self.dir, "run", "courses.json"))

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_add_delete_and_validation(self):
        self.assertTrue(self.store.add("  정문  앞 ", 37.4963, 126.9572)[0])
        self.assertEqual(self.store.load()[0]["name"], "정문 앞")
        self.assertFalse(self.store.add("", 37.0, 127.0)[0])
        self.assertFalse(self.store.add("X", 95.0, 127.0)[0])
        self.assertFalse(self.store.add("X", float("nan"), 127.0)[0])
        for i in range(MAX_COURSES - 1):
            self.assertTrue(self.store.add(f"C{i}", 37.0, 127.0)[0])
        self.assertFalse(self.store.add("ONE MORE", 37.0, 127.0)[0])
        self.assertTrue(self.store.delete(0))
        self.assertFalse(self.store.delete(99))
        self.assertEqual(len(self.store.load()), MAX_COURSES - 1)

    def test_corrupt_file_is_treated_as_empty(self):
        os.makedirs(os.path.dirname(self.store.path))
        with open(self.store.path, "w") as f:
            f.write("{broken")
        self.assertEqual(self.store.load(), [])

    def test_ascii_label_for_oled(self):
        self.assertEqual(ascii_label("campus gate", "COURSE 1"), "CAMPUS GATE")
        self.assertEqual(ascii_label("정문", "COURSE 1"), "COURSE 1")
        self.assertEqual(ascii_label("", "COURSE 2"), "COURSE 2")

    def test_info_pages_fit_oled(self):
        pages = format_info_pages(
            {"mode": "online", "ssid": "A-VERY-LONG-HOTSPOT-NAME-123", "ip": "192.168.100.200"},
            {"link": "WEAK_FIX", "sats_used": 3, "sats_view": 12, "best_cn0": 35, "hdop": 6.25},
            {"state": "NO_HEADING", "distance": 1234.5, "heading": None, "bearing": 87.0},
            {"magnetic": 10.0, "true": None, "calibrated": False})
        self.assertEqual(len(pages), 4)
        self.assertTrue(all(len(line) <= 21 for page in pages for line in page))
        self.assertEqual(pages[2][1], "DIST 1.23 KM")
        self.assertEqual(pages[3][1], "NOT CALIBRATED")


if __name__ == "__main__":
    unittest.main()
