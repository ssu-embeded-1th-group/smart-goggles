"""
test_web_admin.py - 관리 화면(web_admin.py) 테스트: 페어링·세션 보안, 목적지 설정·저장, HTTP 동작

실행: python3 -m unittest test_web_admin
"""

import http.client
import json
import os
import shutil
import tempfile
import unittest

from bridge_interface import MockBridge
from web_admin import PAIRING_TTL_S, SESSION_TTL_S, WebAdmin, parse_compass, parse_nav


class FakeController:
    target_lat = 0.0
    target_lon = 0.0


class Clock:
    def __init__(self):
        self.t = 1_800_000_000.0

    def __call__(self):
        return self.t


class AdminTestBase(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.bridge = MockBridge()
        self.targets_sent = []
        self.target_ack = True

        def set_target(lat, lon):
            self.targets_sent.append((lat, lon))
            return self.target_ack
        self.bridge.set_handler("set_target", set_target)
        self.bridge.set_handler("read_nav", lambda: "1000,GUIDE,1,12.0,40.0,52.0,240.5,37.495000,126.955000,9,0,1")
        self.bridge.set_handler("read_gps_status", lambda: "FIX,REAL,9600,1000,50,0,0,1,9,14,42,0.90,300,120000,0")
        self.bridge.set_handler("read_compass", lambda: "49.0,40.0,1")
        self.clock = Clock()
        self.controller = FakeController()
        self.admin = WebAdmin(self.bridge, self.controller, os.path.join(self.dir, "run"), 0,
                              (37.4963, 126.9572), os.path.join(self.dir, "run", "wifi_state.json"),
                              os.path.join(self.dir, "run", "wifi_request"), clock=self.clock)

    def tearDown(self):
        if self.admin.server:
            self.admin.server.shutdown()
            self.admin.server.server_close()
        shutil.rmtree(self.dir, ignore_errors=True)


class TestPairingAndSessions(AdminTestBase):

    def test_pairing_code_is_single_use(self):
        code = self.admin.new_pairing_code()
        self.assertEqual(len(code), 8)
        session = self.admin.redeem(code)
        self.assertTrue(self.admin.session_valid(session))
        self.assertIsNone(self.admin.redeem(code))         # 두 번째는 거부

    def test_pairing_code_expires(self):
        code = self.admin.new_pairing_code()
        self.clock.t += PAIRING_TTL_S + 1
        self.assertIsNone(self.admin.redeem(code))

    def test_code_is_case_insensitive_but_unknown_is_rejected(self):
        code = self.admin.new_pairing_code()
        self.assertIsNotNone(self.admin.redeem(code.lower()))
        self.assertIsNone(self.admin.redeem("ZZZZZZZZ"))
        self.assertIsNone(self.admin.redeem(""))

    def test_session_expires_and_garbage_is_invalid(self):
        session = self.admin.redeem(self.admin.new_pairing_code())
        self.assertFalse(self.admin.session_valid(None))
        self.assertFalse(self.admin.session_valid("x" * 64))
        self.clock.t += SESSION_TTL_S + 1
        self.assertFalse(self.admin.session_valid(session))

    def test_pairing_url(self):
        url = self.admin.pairing_url("172.30.1.8")
        self.assertRegex(url, r"^http://172\.30\.1\.8:0/p/[A-Z2-9]{8}$")
        self.assertLessEqual(len(self.admin.pairing_url("192.168.100.200")), 53)   # OLED QR(버전 3) 용량 안
        self.admin.port = 80
        self.assertRegex(self.admin.pairing_url("172.30.1.8"), r"^http://172\.30\.1\.8/p/[A-Z2-9]{8}$")   # 80은 포트 생략


class TestTarget(AdminTestBase):

    def test_set_target_sends_saves_and_updates_csv_target(self):
        ok, _ = self.admin.set_target(37.5, 127.0)
        self.assertTrue(ok)
        self.assertEqual(self.targets_sent, [(37.5, 127.0)])
        self.assertEqual((self.controller.target_lat, self.controller.target_lon), (37.5, 127.0))
        again = WebAdmin(self.bridge, FakeController(), os.path.join(self.dir, "run"), 0, (0.0, 0.0),
                         "", "", clock=self.clock)
        self.assertEqual(again.target, (37.5, 127.0))      # 재시작해도 유지
        self.assertTrue(again.targets.pending)

    def test_invalid_or_unacknowledged_target_is_not_saved(self):
        self.assertFalse(self.admin.set_target(91.0, 127.0)[0])
        self.assertFalse(self.admin.set_target(float("nan"), 127.0)[0])
        self.target_ack = False
        ok, error = self.admin.set_target(37.5, 127.0)
        self.assertFalse(ok)
        self.assertIn("MCU", error)
        self.assertFalse(os.path.exists(os.path.join(self.dir, "run", "target.json")))
        self.assertEqual(self.admin.target, (37.4963, 126.9572))

    def test_saved_target_is_reapplied_with_retry(self):
        self.admin.set_target(37.5, 127.0)
        restarted = WebAdmin(self.bridge, FakeController(), os.path.join(self.dir, "run"), 0, (0.0, 0.0),
                             "", "", clock=self.clock)
        self.targets_sent.clear()
        self.target_ack = False                            # MCU가 아직 준비 안 됨
        restarted.apply_saved_target()
        restarted.apply_saved_target()                     # 5초 안에는 다시 안 보냄
        self.assertEqual(len(self.targets_sent), 1)
        self.target_ack = True
        self.clock.t += 6
        restarted.apply_saved_target()
        self.assertFalse(restarted.targets.pending)
        self.clock.t += 60
        restarted.apply_saved_target()
        self.assertEqual(len(self.targets_sent), 2)        # 성공한 뒤에는 더 보내지 않음


class TestParsing(unittest.TestCase):

    def test_parse_nav_and_compass(self):
        nav = parse_nav("1000,NO_FIX,0,,58.9,,,,,0,0,1")
        self.assertEqual(nav["state"], "NO_FIX")
        self.assertIsNone(nav["lat"])
        self.assertEqual(nav["heading"], 58.9)
        self.assertTrue(nav["cal"])
        self.assertIsNone(parse_nav("bad"))
        self.assertEqual(parse_compass("68.1,59.1,1"), {"magnetic": 68.1, "true": 59.1, "calibrated": True})
        self.assertEqual(parse_compass("230.2,,0")["true"], None)


class TestHttp(AdminTestBase):

    def setUp(self):
        super().setUp()
        self.admin.start()
        self.port = self.admin.server.server_address[1]

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        conn.request(method, path, body=body, headers=headers or {})
        res = conn.getresponse()
        data = res.read()
        conn.close()
        return res, data

    def login(self):
        res, _ = self.request("GET", "/p/" + self.admin.new_pairing_code())
        self.assertEqual(res.status, 303)
        cookie = res.getheader("Set-Cookie")
        self.assertIn("HttpOnly", cookie)
        self.assertIn("SameSite=Strict", cookie)
        return cookie.split(";")[0]

    def test_page_is_public_but_api_needs_login(self):
        res, data = self.request("GET", "/")
        self.assertEqual(res.status, 200)
        self.assertIn("스마트 고글".encode(), data)
        res, _ = self.request("GET", "/api/state")
        self.assertEqual(res.status, 401)
        res, _ = self.request("POST", "/api/target", json.dumps({"lat": 1, "lon": 1}),
                              {"Content-Type": "application/json"})
        self.assertEqual(res.status, 401)
        self.assertEqual(self.targets_sent, [])

    def test_bad_pairing_link(self):
        res, _ = self.request("GET", "/p/WRONGCODE")
        self.assertEqual(res.status, 403)

    def test_state_and_target_flow(self):
        cookie = self.login()
        self.admin.poll_once()
        res, data = self.request("GET", "/api/state", headers={"Cookie": cookie})
        self.assertEqual(res.status, 200)
        state = json.loads(data)
        self.assertEqual(state["nav"]["state"], "GUIDE")
        self.assertEqual(state["gps"]["link"], "FIX")
        self.assertEqual(state["compass"]["true"], 40.0)
        res, data = self.request("POST", "/api/target", json.dumps({"lat": 37.5, "lon": 127.0}),
                                 {"Cookie": cookie, "Content-Type": "application/json"})
        self.assertEqual(res.status, 200, data)
        self.assertEqual(self.targets_sent, [(37.5, 127.0)])
        res, data = self.request("GET", "/api/track", headers={"Cookie": cookie})
        self.assertEqual(json.loads(data)[0]["lat"], 37.495)

    def test_form_posts_are_rejected(self):
        """다른 사이트가 폼으로 보내는 요청(CSRF)은 Content-Type 때문에 거부"""
        cookie = self.login()
        res, _ = self.request("POST", "/api/target", "lat=1&lon=1",
                              {"Cookie": cookie, "Content-Type": "application/x-www-form-urlencoded"})
        self.assertEqual(res.status, 415)
        self.assertEqual(self.targets_sent, [])

    def test_invalid_target_request(self):
        cookie = self.login()
        for body in ("{}", '{"lat": "x", "lon": 1}', '{"lat": 100, "lon": 1}', "not json"):
            res, _ = self.request("POST", "/api/target", body, {"Cookie": cookie, "Content-Type": "application/json"})
            self.assertEqual(res.status, 400, body)
        self.assertEqual(self.targets_sent, [])

    def test_course_api(self):
        cookie = self.login()
        headers = {"Cookie": cookie, "Content-Type": "application/json"}
        res, data = self.request("POST", "/api/courses", json.dumps({"name": "Library", "lat": 37.5, "lon": 127.0}), headers)
        self.assertEqual(res.status, 200, data)
        res, data = self.request("GET", "/api/courses", headers={"Cookie": cookie})
        self.assertEqual(json.loads(data), [{"name": "Library", "lat": 37.5, "lon": 127.0}])
        res, _ = self.request("POST", "/api/courses/go", json.dumps({"index": 0}), headers)
        self.assertEqual(res.status, 200)
        self.assertEqual(self.targets_sent, [(37.5, 127.0)])
        res, _ = self.request("POST", "/api/courses/go", json.dumps({"index": 5}), headers)
        self.assertEqual(res.status, 400)
        res, _ = self.request("POST", "/api/courses", json.dumps({"name": "", "lat": 37.5, "lon": 127.0}), headers)
        self.assertEqual(res.status, 400)
        res, data = self.request("POST", "/api/courses/delete", json.dumps({"index": 0}), headers)
        self.assertEqual(json.loads(data)["courses"], [])
        res, _ = self.request("GET", "/api/courses")
        self.assertEqual(res.status, 401)

    def test_wifi_setup_request_file(self):
        cookie = self.login()
        res, _ = self.request("POST", "/api/wifi/setup", "{}", {"Cookie": cookie, "Content-Type": "application/json"})
        self.assertEqual(res.status, 200)
        with open(os.path.join(self.dir, "run", "wifi_request"), encoding="utf-8") as f:
            self.assertEqual(f.read(), "setup")


if __name__ == "__main__":
    unittest.main()
