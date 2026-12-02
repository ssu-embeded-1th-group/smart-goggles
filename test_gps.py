"""
test_gps.py - GPS 수신 처리 테스트

  1. sketch/gps_nmea.h C++ 단위 테스트 (tests/gps_nmea_test.cpp) 컴파일·실행
  2. read_gps_status 응답 파싱 (navigation.parse_gps_status)
  3. GPS 링크 감시 로그 (SmartGogglesController.monitor_gps_link)

실행: python3 -m unittest test_gps
"""

import logging
import os
import shutil
import subprocess
import tempfile
import unittest

os.environ.setdefault("GOGGLES_ROUTE_PROVIDER", "none")   # tmap_app_key 파일이 있어도 테스트 중 실제 TMAP 호출 안 함
import navigation
from bridge_interface import MockBridge
from main import SmartGogglesController

ROOT = os.path.dirname(os.path.abspath(__file__))

STATUS_FIX = "FIX,REAL,9600,52310,1820,0,0,1,6,11,44,1.83,412,052609,0"
STATUS_NO_SIGNAL = "NO_SIGNAL,REAL,9600,0,0,0,0,0,0,0,0,,,,0"
STATUS_NO_FIX = "NO_FIX,REAL,9600,1180,40,0,0,0,0,3,20,99.99,,,0"
STATUS_GARBLED = "GARBLED,REAL,38400,2200,0,14,31,0,0,0,0,,,,0"
STATUS_WEAK = "WEAK_FIX,REAL,9600,8000,300,0,0,1,3,5,30,6.20,200,052610,0"
STATUS_MOCK = "NO_SIGNAL,MOCK,9600,0,0,0,0,0,0,0,0,,,,0"


class TestGpsNmeaCpp(unittest.TestCase):
    """C++ 파서를 PC 컴파일러로 빌드해 실행 (컴파일러가 없으면 건너뜀)"""

    def test_gps_nmea_header(self):
        compiler = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if compiler is None:
            self.skipTest("C++ 컴파일러 없음")
        with tempfile.TemporaryDirectory() as build_dir:
            binary = os.path.join(build_dir, "gps_nmea_test")
            build = subprocess.run(
                [compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 "-I", os.path.join(ROOT, "sketch"),
                 os.path.join(ROOT, "tests", "gps_nmea_test.cpp"), "-o", binary],
                capture_output=True, text=True,
            )
            self.assertEqual(build.returncode, 0, build.stderr)
            run = subprocess.run([binary], capture_output=True, text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            self.assertIn("OK:", run.stdout)


class TestParseGpsStatus(unittest.TestCase):

    def test_fix(self):
        s = navigation.parse_gps_status(STATUS_FIX)
        self.assertIsNotNone(s)
        self.assertEqual(s["link"], "FIX")
        self.assertEqual(s["mode"], "REAL")
        self.assertEqual(s["baud"], 9600)
        self.assertEqual(s["sats_used"], 6)
        self.assertEqual(s["sats_view"], 11)
        self.assertEqual(s["best_cn0"], 44)
        self.assertAlmostEqual(s["hdop"], 1.83)
        self.assertEqual(s["fix_age_ms"], 412)
        self.assertEqual(s["utc"], "052609")

    def test_empty_fields_become_none(self):
        s = navigation.parse_gps_status(STATUS_NO_SIGNAL)
        self.assertIsNotNone(s)
        self.assertIsNone(s["hdop"])
        self.assertIsNone(s["fix_age_ms"])
        self.assertIsNone(s["utc"])

    def test_invalid_inputs(self):
        for raw in (None, "", 123, "FIX,REAL", "BOGUS,REAL,9600,0,0,0,0,0,0,0,0,,,,0",
                    "FIX,REAL,x,0,0,0,0,0,0,0,0,,,,0", STATUS_FIX + ",extra"):
            self.assertIsNone(navigation.parse_gps_status(raw), raw)

    def test_every_link_state_has_hint(self):
        for link in navigation.GPS_LINK_STATES:
            self.assertIn(link, navigation.GPS_LINK_HINTS)


class TestMonitorGpsLink(unittest.TestCase):

    def setUp(self):
        self.test_dir = tempfile.mkdtemp()
        self.bridge = MockBridge()
        self.status = STATUS_NO_SIGNAL
        self.bridge.set_handler("read_gps_status", lambda: self.status)
        self.controller = SmartGogglesController(
            gps_source="bridge",
            bridge_instance=self.bridge,
            csv_file=os.path.join(self.test_dir, "t.csv"),
        )

    def tearDown(self):
        shutil.rmtree(self.test_dir, ignore_errors=True)

    def test_transitions_are_logged_with_hints(self):
        with self.assertLogs("SmartGoggles", level="INFO") as logs:
            self.controller.monitor_gps_link(now=0.0)
            self.status = STATUS_NO_FIX
            self.controller.monitor_gps_link(now=1.0)
            self.status = STATUS_FIX
            self.controller.monitor_gps_link(now=2.0)
        text = "\n".join(logs.output)
        self.assertIn("WARNING:SmartGoggles:GPS 링크 - → NO_SIGNAL", text)
        self.assertIn("D0(RX)", text)
        self.assertIn("NO_SIGNAL → NO_FIX", text)
        self.assertIn("NO_FIX → FIX", text)
        self.assertEqual(self.controller.gps_status["link"], "FIX")

    def test_steady_good_state_is_not_repeated(self):
        self.status = STATUS_FIX
        self.controller.monitor_gps_link(now=0.0)
        logger = logging.getLogger("SmartGoggles")
        with self.assertLogs(logger, level="INFO") as logs:
            self.controller.monitor_gps_link(now=100.0)
            logger.info("sentinel")
        self.assertEqual(len(logs.output), 1)

    def test_problem_state_reminder(self):
        self.controller.monitor_gps_link(now=0.0)
        logger = logging.getLogger("SmartGoggles")
        with self.assertLogs(logger, level="INFO") as logs:
            self.controller.monitor_gps_link(now=30.0)      # 아직 주기 전: 조용히
            self.controller.monitor_gps_link(now=61.0)      # 60초 뒤 다시 알림
            logger.info("sentinel")
        self.assertEqual(len(logs.output), 2)
        self.assertIn("NO_SIGNAL → NO_SIGNAL", logs.output[0])

    def test_garbled_and_weak_fix_warn(self):
        with self.assertLogs("SmartGoggles", level="WARNING") as logs:
            self.status = STATUS_GARBLED
            self.controller.monitor_gps_link(now=0.0)
            self.status = STATUS_WEAK
            self.controller.monitor_gps_link(now=1.0)
        self.assertTrue(any("GARBLED" in line and "38400 baud" in line for line in logs.output))
        self.assertTrue(any("→ WEAK_FIX" in line for line in logs.output))

    def test_mock_mode_warns_once(self):
        self.status = STATUS_MOCK
        with self.assertLogs("SmartGoggles", level="WARNING") as logs:
            self.controller.monitor_gps_link(now=0.0)
            self.controller.monitor_gps_link(now=1.0)
        self.assertEqual(sum("가상(MOCK)" in line for line in logs.output), 1)

    def test_old_sketch_disables_monitor(self):
        self.bridge.remove_handler("read_gps_status")      # MockBridge는 ""를 돌려줌
        self.assertIsNone(self.controller.monitor_gps_link(now=0.0))
        calls_before = len(self.bridge.call_history)
        self.assertIsNone(self.controller.monitor_gps_link(now=1.0))
        self.assertEqual(len(self.bridge.call_history), calls_before)   # 더 이상 호출하지 않음

    def test_bridge_exception_is_contained(self):
        def boom():
            raise RuntimeError("router down")
        self.bridge.set_handler("read_gps_status", boom)
        self.assertIsNone(self.controller.monitor_gps_link(now=0.0))
        record = self.controller.step()                    # 루프 전체는 계속 동작
        self.assertIn(record["status"], ("ok", "error", "waiting_heading", "waiting_gps"))

    def test_non_bridge_source_skips(self):
        controller = SmartGogglesController(gps_source="mock", bridge_instance=self.bridge,
                                            csv_file=os.path.join(self.test_dir, "m.csv"))
        self.assertIsNone(controller.monitor_gps_link(now=0.0))
        self.assertNotIn("read_gps_status", [c[0] for c in self.bridge.call_history])


if __name__ == "__main__":
    unittest.main()
