"""
test_wifi.py - Wi-Fi 자동 연결·설정 모드 테스트

  1. wifi/goggles_wifi.py : nmcli 출력 해석, 입력 검증, 상태 기계(부팅·끊김·설정·연결), 설정 페이지 접근 규칙
  2. wifi_display.py      : OLED QR 인코딩, 모드별 화면, 오래된 상태 무시
  3. sketch/touch_input.h : C++ 터치 판정 테스트(tests/touch_input_test.cpp) 빌드·실행

실행: python3 -m unittest test_wifi
"""

import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "wifi"))

import goggles_wifi as gw          # noqa: E402
import qrcodegen                   # noqa: E402
from bridge_interface import MockBridge          # noqa: E402
from wifi_display import WifiDisplay, decode_bits, encode_qr, CYCLE_S, ONLINE_SHOW_S, STALE_S   # noqa: E402


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t

    def advance(self, seconds):
        self.t += seconds


class FakeNM:
    """NetworkManager 대역: 연결 상태와 호출 기록만 흉내냄"""

    def __init__(self):
        self.connection = ""          # 지금 활성 연결 이름 ("" = 끊김)
        self.ssid_of = {"home": "HomeWiFi"}
        self.profiles = [("home", "HomeWiFi")]
        self.reachable = set()        # up()이 성공하는 프로필
        self.clients = 0              # 설정용 AP에 붙은 휴대폰 수
        self.activating = ""          # NetworkManager가 연결 중인 프로필
        self.calls = []

    def device_status(self):
        if self.activating:
            return {"state": "70 (connecting (getting IP configuration))", "connection": self.activating, "ip": ""}
        state = "100 (connected)" if self.connection else "30 (disconnected)"
        ip = gw.AP_IP if self.connection == gw.AP_PROFILE else ("192.168.0.20" if self.connection else "")
        return {"state": state, "connection": self.connection, "ip": ip}

    def connection_ssid(self, name):
        return self.ssid_of.get(name, "")

    def wifi_profiles(self):
        return list(self.profiles)

    def scan(self):
        self.calls.append(("scan",))
        return [{"ssid": "SG-DEMO", "signal": 80, "secure": True}]

    def ensure_ap_profile(self, ssid, password):
        self.calls.append(("ensure_ap", ssid))
        return True

    def up(self, name, wait_s=20):
        self.calls.append(("up", name))
        if name == gw.AP_PROFILE or name in self.reachable:
            self.connection = name
            return True, "ok"
        return False, "no network"

    def ap_clients(self):
        return self.clients

    def down(self, name):
        self.calls.append(("down", name))
        if self.connection == name:
            self.connection = ""

    def save_wifi(self, ssid, password):
        self.calls.append(("save", ssid, password))
        name = f"sg-{ssid}"
        self.profiles.append((name, ssid))
        self.ssid_of[name] = ssid
        return True, name


class TestHelpers(unittest.TestCase):

    def test_split_terse_handles_escaped_colons(self):
        self.assertEqual(gw.split_terse(r"My\:Net:72:WPA2"), ["My:Net", "72", "WPA2"])
        self.assertEqual(gw.split_terse(r"a\\b:1"), ["a\\b", "1"])
        self.assertEqual(gw.split_terse(":0:"), ["", "0", ""])

    def test_psk_and_ssid_validation(self):
        self.assertTrue(gw.valid_psk(""))                  # 비밀번호 없는 Wi-Fi
        self.assertTrue(gw.valid_psk("12345678"))
        self.assertFalse(gw.valid_psk("1234567"))
        self.assertFalse(gw.valid_psk("x" * 64))
        self.assertTrue(gw.valid_psk("a" * 64))            # 64자리 16진수
        self.assertFalse(gw.valid_psk("한글비밀번호입니다"))
        self.assertTrue(gw.valid_ssid("SG-DEMO"))
        self.assertTrue(gw.valid_ssid("홍길동의 핫스팟"))
        self.assertFalse(gw.valid_ssid(""))
        self.assertFalse(gw.valid_ssid("x" * 33))

    def test_wifi_qr_payload_escapes_special_characters(self):
        self.assertEqual(gw.wifi_qr_payload("SG-SETUP-AB12", "abcdefgh"), "WIFI:T:WPA;S:SG-SETUP-AB12;P:abcdefgh;;")
        self.assertEqual(gw.wifi_qr_payload('a;b,c:d"e\\f', "p;w"), r'WIFI:T:WPA;S:a\;b\,c\:d\"e\\f;P:p\;w;;')

    def test_portal_only_for_setup_clients(self):
        self.assertTrue(gw.portal_allowed("setup", "10.42.0.23"))
        self.assertTrue(gw.portal_allowed("connecting", "10.42.0.23"))
        self.assertFalse(gw.portal_allowed("online", "10.42.0.23"))      # 평소에는 닫힘
        self.assertFalse(gw.portal_allowed("setup", "192.168.0.5"))      # 다른 네트워크에서는 닫힘
        self.assertFalse(gw.portal_allowed("setup", "10.42.1.5"))


class TestNetworkManagerParsing(unittest.TestCase):

    def runner(self, outputs):
        calls = []

        def run(args, timeout):
            calls.append(args)
            for prefix, result in outputs:
                if args[:len(prefix)] == prefix:
                    return result
            return 0, ""
        return run, calls

    def test_device_status(self):
        run, _ = self.runner([(["nmcli", "-t"], (0, "GENERAL.STATE:100 (connected)\nGENERAL.CONNECTION:SG-DEMO\n"
                                                     "IP4.ADDRESS[1]:10.70.1.5/24\nIP4.ADDRESS[2]:10.0.0.1/8\n"))])
        self.assertEqual(gw.NetworkManager(run).device_status(),
                         {"state": "100 (connected)", "connection": "SG-DEMO", "ip": "10.70.1.5"})

    def test_scan_dedupes_and_sorts(self):
        out = "Home:40:WPA2\nSG-DEMO:85:WPA2\nHome:60:WPA2\n:30:WPA2\nCafe:50:--\n"
        run, calls = self.runner([(["nmcli", "-t", "-f", "SSID,SIGNAL,SECURITY"], (0, out))])
        nets = gw.NetworkManager(run).scan()
        self.assertEqual([n["ssid"] for n in nets], ["SG-DEMO", "Home", "Cafe"])
        self.assertEqual(nets[1]["signal"], 60)
        self.assertFalse(nets[2]["secure"])
        self.assertIn("--rescan", calls[0])

    def test_ap_clients_from_neighbor_table(self):
        out = ("10.42.0.23 lladdr 3a:11:22:33:44:55 REACHABLE\n10.42.0.40 lladdr 3a:11:22:33:44:66 STALE\n"
               "10.42.0.41  FAILED\n10.42.0.42  INCOMPLETE\n172.30.1.1 lladdr 00:11:22:33:44:55 REACHABLE\n")
        run, _ = self.runner([(["ip", "-o", "neigh"], (0, out))])
        self.assertEqual(gw.NetworkManager(run).ap_clients(), 2)

    def test_save_wifi_adds_new_profile_with_priority(self):
        run, calls = self.runner([(["nmcli", "-t", "-f", "NAME,TYPE"], (0, "home:802-11-wireless\nlo:loopback\n")),
                                  (["nmcli", "-g", "802-11-wireless.ssid"], (0, "HomeWiFi\n"))])
        ok, name = gw.NetworkManager(run).save_wifi("SG-DEMO", "secret123")
        self.assertTrue(ok)
        self.assertEqual(name, "sg-SG-DEMO")
        add = next(c for c in calls if c[:3] == ["nmcli", "connection", "add"])
        self.assertIn("SG-DEMO", add)
        self.assertIn("secret123", add)
        self.assertEqual(add[add.index("connection.autoconnect-priority") + 1], str(gw.SAVED_PRIORITY))

    def test_save_wifi_updates_existing_profile(self):
        run, calls = self.runner([(["nmcli", "-t", "-f", "NAME,TYPE"], (0, "Phone Hotspot:802-11-wireless\n")),
                                  (["nmcli", "-g", "802-11-wireless.ssid"], (0, "SG-DEMO\n"))])
        ok, name = gw.NetworkManager(run).save_wifi("SG-DEMO", "newpass99")
        self.assertEqual((ok, name), (True, "Phone Hotspot"))
        self.assertTrue(any(c[:4] == ["nmcli", "connection", "modify", "Phone Hotspot"] and "newpass99" in c for c in calls))
        self.assertFalse(any(c[:3] == ["nmcli", "connection", "add"] for c in calls))


class TestWifiService(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.clock = FakeClock()
        self.nm = FakeNM()
        self.service = gw.WifiService(
            self.nm, clock=self.clock,
            state_path=os.path.join(self.dir, "run", "wifi_state.json"),
            request_path=os.path.join(self.dir, "run", "wifi_request"),
            ap_config_path=os.path.join(self.dir, "cfg", "wifi_ap.json"))

    def tick_for(self, seconds, step=2):
        for _ in range(int(seconds / step)):
            self.clock.advance(step)
            self.service.tick()

    def test_boot_connects_to_saved_wifi(self):
        self.nm.connection = "home"
        self.service.tick()
        self.assertEqual(self.service.mode, "online")
        self.assertEqual((self.service.ssid, self.service.ip), ("HomeWiFi", "192.168.0.20"))

    def test_boot_without_wifi_opens_setup_after_grace(self):
        self.tick_for(gw.BOOT_GRACE_S - 4)
        self.assertEqual(self.service.mode, "starting")
        self.tick_for(6)
        self.assertEqual(self.service.mode, "setup")
        names = [c[0] for c in self.nm.calls]
        self.assertLess(names.index("scan"), names.index("up"))     # AP를 켜기 전에 검색
        self.assertEqual(self.nm.connection, gw.AP_PROFILE)

    def test_slow_reconnect_in_progress_is_not_interrupted(self):
        self.nm.activating = "home"                         # 집 Wi-Fi에 연결하는 중 (IP 받는 중)
        self.tick_for(gw.BOOT_GRACE_S + 10)
        self.assertEqual(self.service.mode, "starting")
        self.nm.activating, self.nm.connection = "", "home"
        self.tick_for(2)
        self.assertEqual(self.service.mode, "online")
        self.assertNotIn(("up", gw.AP_PROFILE), self.nm.calls)

    def test_stuck_activation_still_falls_back_to_setup(self):
        self.nm.activating = "home"
        self.tick_for(gw.BOOT_GRACE_S + gw.ACTIVATING_EXTRA_S + 4)
        self.assertEqual(self.service.mode, "setup")

    def test_short_dropout_does_not_open_setup(self):
        self.nm.connection = "home"
        self.service.tick()
        self.nm.connection = ""
        self.tick_for(30)
        self.assertEqual(self.service.mode, "offline")
        self.nm.connection = "home"
        self.tick_for(2)
        self.assertEqual(self.service.mode, "online")
        self.assertNotIn(("up", gw.AP_PROFILE), self.nm.calls)

    def test_long_dropout_opens_setup(self):
        self.nm.connection = "home"
        self.service.tick()
        self.nm.connection = ""
        self.tick_for(gw.LOST_GRACE_S + 4)
        self.assertEqual(self.service.mode, "setup")

    def test_setup_then_connect_to_hotspot_turned_on_later(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        ok, name = self.service.request_connect("SG-DEMO", "secret123")
        self.assertTrue(ok)
        self.assertEqual(self.service.mode, "connecting")
        self.tick_for(20)                                  # 핫스팟이 아직 꺼져 있음 → 재시도
        self.assertEqual(self.service.mode, "connecting")
        self.assertIn(("down", gw.AP_PROFILE), self.nm.calls)
        self.assertGreaterEqual(self.nm.calls.count(("up", name)), 2)
        self.nm.reachable.add(name)                        # 핫스팟을 켬
        self.tick_for(gw.CONNECT_RETRY_S + 2)
        self.assertEqual(self.service.mode, "online")
        self.assertEqual(self.service.ssid, "SG-DEMO")

    def test_connect_gives_up_and_reopens_setup_with_reason(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        self.service.request_connect("SG-DEMO", "wrongpass")
        self.tick_for(gw.CONNECT_WINDOW_S + 4)
        self.assertEqual(self.service.mode, "setup")
        self.assertIn("SG-DEMO", self.service.message)
        self.assertEqual(self.nm.connection, gw.AP_PROFILE)

    def test_invalid_input_is_rejected_without_saving(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        self.assertFalse(self.service.request_connect("SG-DEMO", "short")[0])
        self.assertFalse(self.service.request_connect("", "secret123")[0])
        self.assertFalse(any(c[0] == "save" for c in self.nm.calls))
        self.assertTrue(self.service.request_connect("OpenCafe", "")[0])     # 비밀번호 없는 Wi-Fi 허용

    def test_idle_setup_retries_saved_wifi_but_activity_keeps_it_open(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        for _ in range(int(gw.AP_IDLE_S / 60) + 1):        # 1분마다 누가 설정 페이지를 봄
            self.tick_for(60)
            self.service.touch()
        self.assertEqual(self.service.mode, "setup")
        self.tick_for(gw.AP_IDLE_S + 4)                    # 아무도 안 봄
        self.assertEqual(self.service.mode, "offline")
        self.assertIn(("down", gw.AP_PROFILE), self.nm.calls)

    def test_phone_joined_to_setup_ap_keeps_it_open(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        self.nm.clients = 1                                # 휴대폰이 설정용 Wi-Fi에 접속만 해 둠
        self.tick_for(gw.AP_IDLE_S + 60)
        self.assertEqual(self.service.mode, "setup")
        self.nm.clients = 0
        self.tick_for(gw.AP_IDLE_S + 4)
        self.assertEqual(self.service.mode, "offline")

    def test_restart_while_ap_active_scans_with_ap_off(self):
        self.nm.connection = gw.AP_PROFILE                 # 서비스가 재시작됐는데 AP가 켜져 있음
        self.tick_for(gw.BOOT_GRACE_S + 2)
        self.assertEqual(self.service.mode, "setup")
        names = [c[0] for c in self.nm.calls]
        self.assertLess(names.index("down"), names.index("scan"))

    def test_manual_setup_request(self):
        self.nm.connection = "home"
        self.service.tick()
        os.makedirs(os.path.dirname(self.service.request_path), exist_ok=True)
        open(self.service.request_path, "w").close()
        self.service.tick()
        self.assertEqual(self.service.mode, "setup")
        self.assertFalse(os.path.exists(self.service.request_path))

    def test_cancel_returns_to_saved_wifi(self):
        self.tick_for(gw.BOOT_GRACE_S + 2)
        self.assertEqual(self.service.mode, "setup")
        os.makedirs(os.path.dirname(self.service.request_path), exist_ok=True)
        with open(self.service.request_path, "w", encoding="utf-8") as f:
            f.write("cancel")
        self.service.tick()
        self.assertEqual(self.service.mode, "offline")
        self.assertIn(("down", gw.AP_PROFILE), self.nm.calls)
        self.nm.connection = "home"
        self.tick_for(2)
        self.assertEqual(self.service.mode, "online")

    def test_ap_password_is_persisted_private_and_hidden_when_online(self):
        path = os.path.join(self.dir, "cfg", "wifi_ap.json")
        self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o600)
        again = gw.WifiService(FakeNM(), clock=self.clock, state_path=self.service.state_path,
                               request_path=self.service.request_path, ap_config_path=path)
        self.assertEqual((again.ap_ssid, again.ap_password), (self.service.ap_ssid, self.service.ap_password))
        self.assertTrue(gw.valid_psk(self.service.ap_password) and len(self.service.ap_password) >= 8)

        self.nm.connection = "home"
        self.service.tick()
        self.service.write_state()
        with open(self.service.state_path, encoding="utf-8") as f:
            online = json.load(f)
        self.assertEqual(online["ap"]["password"], "")
        self.assertEqual(online["ap"]["qr_wifi"], "")

        self.service.enter_setup()
        snap = self.service.snapshot()
        self.assertIn(self.service.ap_password, snap["ap"]["qr_wifi"])
        self.assertEqual(snap["ap"]["url"], f"http://{gw.AP_IP}:{gw.PORTAL_PORT}/")


def msgpack_pack(value) -> bytes:
    """MessagePack 인코딩 (정수·문자열·배열만, 요청 크기 확인용)"""
    if isinstance(value, int):
        if 0 <= value < 128:
            return bytes([value])
        return b"\xcd" + value.to_bytes(2, "big") if value < 65536 else b"\xce" + value.to_bytes(4, "big")
    if isinstance(value, str):
        data = value.encode("utf-8")
        if len(data) < 32:
            return bytes([0xA0 | len(data)]) + data
        return (b"\xd9" + bytes([len(data)]) if len(data) < 256 else b"\xda" + len(data).to_bytes(2, "big")) + data
    if isinstance(value, list):
        return bytes([0x90 | len(value)]) + b"".join(msgpack_pack(v) for v in value)
    raise TypeError(value)


class TestWifiDisplay(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "wifi_state.json")
        self.bridge = MockBridge()
        self.bridge.set_handler("oled_overlay", lambda *a: True)
        self.bridge.set_handler("oled_overlay_clear", lambda: True)
        self.clock = FakeClock()
        self.wall = [1_800_000_000.0]
        self.display = WifiDisplay(self.bridge, self.path, clock=self.clock, wall_clock=lambda: self.wall[0])

    def write(self, mode, **extra):
        state = {"mode": mode, "ssid": "", "ip": "", "target_ssid": "", "updated": self.wall[0],
                 "ap": {"ssid": "SG-SETUP-AB12", "url": "http://10.42.0.1:8080/",
                        "qr_wifi": "WIFI:T:WPA;S:SG-SETUP-AB12;P:abcdefghjk;;" if mode in ("setup", "connecting") else ""}}
        state.update(extra)
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(state, f)

    def overlays(self):
        return [c[1] for c in self.bridge.call_history if c[0] == "oled_overlay"]

    def test_qr_encoding_round_trip_matches_library(self):
        payload = "WIFI:T:WPA;S:SG-SETUP-AB12;P:abcdefghjk;;"
        size, b64_bits = encode_qr(payload)
        self.assertIn(size, (21, 25, 29))
        self.assertEqual(len(b64_bits), ((size * size + 7) // 8 + 2) // 3 * 4)
        reference = qrcodegen.QrCode.encode_segments(qrcodegen.QrSegment.make_segments(payload),
                                                     qrcodegen.QrCode.Ecc.LOW, 1, 3, -1, True)
        grid = decode_bits(size, b64_bits)
        self.assertTrue(all(grid[y][x] == reference.get_module(x, y) for y in range(size) for x in range(size)))
        with self.assertRaises(ValueError):
            encode_qr("x" * 80)                           # OLED에 칸당 2px로 그릴 수 없는 크기

    def test_bridge_request_fits_mcu_buffer(self):
        """실기에서 발견: MCU의 Bridge 요청 버퍼는 256바이트. 가장 긴 Wi-Fi QR 요청도 들어가야 함"""
        # 서비스가 만드는 형식(SSID "SG-SETUP-XXXX" 13자, 비밀번호 10자)보다 비밀번호를 6자 길게 잡아 여유 확인
        payload = gw.wifi_qr_payload("SG-SETUP-ABCD", "p" * 16)
        size, b64_bits = encode_qr(payload)
        request = msgpack_pack([0, 1, "oled_overlay", [size, b64_bits, "WIFI SETUP", "1/2 SCAN", "TO JOIN", 3000]])
        self.assertLessEqual(len(request), 256)

    def test_setup_alternates_wifi_and_page_qr(self):
        self.write("setup")
        self.clock.t = CYCLE_S * 10                        # 1/2 구간
        self.display.update()
        self.clock.t = CYCLE_S * 11 + 0.5                  # 2/2 구간
        self.display.update()
        first, second = self.overlays()
        self.assertEqual(first[2:5], ("WIFI SETUP", "1/2 SCAN", "TO JOIN"))
        self.assertEqual(second[2:5], ("WIFI SETUP", "2/2 SCAN", "OPEN PAGE"))
        self.assertNotEqual(first[1], second[1])
        self.assertEqual(first[5], 3000)

    def test_same_frame_is_not_resent_every_loop(self):
        self.write("setup")
        self.clock.t = CYCLE_S * 10
        for _ in range(3):
            self.display.update()
            self.clock.advance(0.3)
        self.assertEqual(len(self.overlays()), 1)
        self.clock.advance(1.0)
        self.display.update()
        self.assertEqual(len(self.overlays()), 2)          # ttl이 끝나기 전에 다시 보냄

    def test_online_message_only_after_transition(self):
        self.write("online", ssid="SG-DEMO", ip="10.70.1.5")
        self.display.update()                              # 처음부터 online이면 표시 안 함
        self.assertEqual(self.overlays(), [])
        self.write("connecting", target_ssid="SG-DEMO")
        self.display.update()
        self.assertEqual(self.overlays()[-1][2:5], ("WIFI", "SG-DEMO", "CONNECTING"))
        self.write("online", ssid="SG-DEMO", ip="10.70.1.5")
        self.clock.advance(1.5)
        self.display.update()
        self.assertEqual(self.overlays()[-1][2:5], ("ONLINE", "SG-DEMO", "10.70.1.5"))
        self.clock.advance(ONLINE_SHOW_S + 1)
        self.display.update()
        self.assertEqual(self.bridge.call_history[-1][0], "oled_overlay_clear")

    def test_stale_or_missing_state_clears_overlay(self):
        self.write("setup")
        self.display.update()
        self.wall[0] += STALE_S + 1                        # 서비스가 멈춤
        self.display.update()
        self.assertEqual(self.bridge.call_history[-1][0], "oled_overlay_clear")
        os.remove(self.path)
        calls = len(self.bridge.call_history)
        self.display.update()
        self.assertEqual(len(self.bridge.call_history), calls)   # 이미 지웠으면 다시 부르지 않음


if __name__ == "__main__":
    unittest.main()


class TestTouchInputCpp(unittest.TestCase):
    """C++ 터치 판정을 PC 컴파일러로 빌드해 실행 (컴파일러가 없으면 건너뜀)"""

    def test_touch_input_header(self):
        compiler = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        if compiler is None:
            self.skipTest("C++ 컴파일러 없음")
        with tempfile.TemporaryDirectory() as build_dir:
            binary = os.path.join(build_dir, "touch_input_test")
            build = subprocess.run(
                [compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(ROOT, "sketch"),
                 os.path.join(ROOT, "tests", "touch_input_test.cpp"), "-o", binary],
                capture_output=True, text=True)
            self.assertEqual(build.returncode, 0, build.stderr)
            run = subprocess.run([binary], capture_output=True, text=True, timeout=30)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
