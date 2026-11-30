#!/usr/bin/env python3
"""
goggles_wifi.py - 스마트 고글 Wi-Fi 자동 연결·설정 모드 서비스 (UNO Q 호스트에서 실행)

  · 평소: NetworkManager가 저장된 Wi-Fi(예: 시연용 핫스팟 SG-DEMO, 집 Wi-Fi)에 자동 연결
  · 아는 Wi-Fi가 없으면: 설정용 Wi-Fi(AP) "SG-SETUP-xxxx"를 열고 설정 페이지(http://10.42.0.1:8080)를 제공
      1) 휴대폰으로 고글 OLED의 QR(1/2)을 찍어 설정용 Wi-Fi에 접속
      2) QR(2/2)을 찍어 설정 페이지를 열고, 연결할 Wi-Fi(휴대폰 핫스팟 등)와 비밀번호 입력
      3) 고글이 저장한 뒤 그 Wi-Fi로 옮겨 감 (핫스팟을 켤 시간을 주려고 2분 동안 다시 시도)
  · 상태는 JSON 파일로 남김 → 앱(main.py)이 읽어 OLED에 QR·안내를 띄움

실행 (보드, arduino 사용자. root 불필요: NetworkManager polkit 권한 사용)
  python3 goggles_wifi.py run        서비스 실행 (systemd user 서비스가 실행)
  python3 goggles_wifi.py status     현재 상태 출력
  python3 goggles_wifi.py setup      지금 바로 설정 모드로 전환
  python3 goggles_wifi.py cancel     설정 모드를 끝내고 저장된 Wi-Fi로 돌아감

표준 라이브러리만 사용합니다.
"""

import argparse
import html
import json
import os
import re
import secrets
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Callable, Dict, List, Optional, Tuple
from urllib.parse import parse_qs

# ── 설정 ─────────────────────────────────────────────
IFACE = os.environ.get("GOGGLES_WIFI_IFACE", "wlan0")
APP_DIR = os.environ.get("GOGGLES_APP_DIR", os.path.expanduser("~/ArduinoApps/smart-goggles"))
STATE_PATH = os.environ.get("GOGGLES_WIFI_STATE", os.path.join(APP_DIR, "run", "wifi_state.json"))
REQUEST_PATH = os.path.join(os.path.dirname(STATE_PATH), "wifi_request")
CONFIG_DIR = os.path.expanduser("~/.config/smart-goggles")
AP_CONFIG_PATH = os.path.join(CONFIG_DIR, "wifi_ap.json")
AP_PROFILE = "sg-setup-ap"
AP_IP = "10.42.0.1"                 # NetworkManager shared 모드 기본 주소
PORTAL_PORT = int(os.environ.get("GOGGLES_WIFI_PORT", "8080"))
SAVED_PRIORITY = 20                 # 설정 페이지로 저장한 Wi-Fi는 다른 저장 Wi-Fi보다 우선

BOOT_GRACE_S = 45                   # 부팅 후 이 시간 안에 연결되지 않으면 설정 모드
LOST_GRACE_S = 60                   # 연결이 끊긴 채 이 시간이 지나면 설정 모드
AP_IDLE_S = 900                     # 설정 모드에서 이 시간 동안 아무도 접속하지 않으면 저장된 Wi-Fi를 다시 시도
                                    # (설정용 Wi-Fi에 휴대폰이 붙어 있거나 설정 페이지를 보면 "접속"으로 봄)
ACTIVATING_EXTRA_S = 30             # NetworkManager가 연결하는 중이면 설정 모드 진입을 이만큼 더 미룸
CONNECT_WINDOW_S = 120              # 설정 페이지에서 입력한 Wi-Fi를 이 시간 동안 다시 시도 (핫스팟 켜는 시간)
CONNECT_RETRY_S = 10
TICK_S = 2


# ── nmcli 도우미 ──────────────────────────────────────
Runner = Callable[[List[str], int], Tuple[int, str]]


def run_command(args: List[str], timeout: int = 30) -> Tuple[int, str]:
    try:
        done = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return done.returncode, (done.stdout or "") + (done.stderr or "")
    except subprocess.TimeoutExpired:
        return 124, "timeout"
    except FileNotFoundError:
        return 127, f"{args[0]} not found"


def split_terse(line: str) -> List[str]:
    """nmcli -t 출력 한 줄을 나눔 (값 안의 ':'는 '\\:'로 이스케이프되어 있음)"""
    fields, current, escaped = [], [], False
    for ch in line:
        if escaped:
            current.append(ch)
            escaped = False
        elif ch == "\\":
            escaped = True
        elif ch == ":":
            fields.append("".join(current))
            current = []
        else:
            current.append(ch)
    fields.append("".join(current))
    return fields


def valid_ssid(ssid: str) -> bool:
    return 1 <= len(ssid.encode("utf-8")) <= 32 and "\n" not in ssid and "\r" not in ssid


def valid_psk(psk: str) -> bool:
    """WPA2 비밀번호: 8~63자 ASCII 또는 64자리 16진수. 빈 값은 비밀번호 없는 Wi-Fi"""
    if psk == "":
        return True
    if len(psk) == 64:
        return bool(re.fullmatch(r"[0-9a-fA-F]{64}", psk))
    return 8 <= len(psk) <= 63 and all(32 <= ord(c) <= 126 for c in psk)


def portal_allowed(mode: str, client_ip: str) -> bool:
    """설정 페이지는 설정 모드일 때, 설정용 AP에 붙은 기기(10.42.0.x)에만 열림"""
    return mode in ("setup", "connecting") and client_ip.startswith(AP_IP.rsplit(".", 1)[0] + ".")


def wifi_qr_escape(text: str) -> str:
    """Wi-Fi QR(WIFI:...) 형식의 특수문자 이스케이프"""
    return re.sub(r'([\\;,:"])', r"\\\1", text)


def wifi_qr_payload(ssid: str, password: str) -> str:
    return f"WIFI:T:WPA;S:{wifi_qr_escape(ssid)};P:{wifi_qr_escape(password)};;"


class NetworkManager:
    """필요한 nmcli 호출만 모은 얇은 래퍼 (테스트에서 runner를 바꿔 끼움)"""

    def __init__(self, runner: Runner = run_command, iface: str = IFACE):
        self.run = runner
        self.iface = iface

    def device_status(self) -> Dict[str, str]:
        rc, out = self.run(["nmcli", "-t", "-f", "GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS",
                            "device", "show", self.iface], 10)
        status = {"state": "", "connection": "", "ip": ""}
        if rc != 0:
            return status
        for line in out.splitlines():
            key, _, value = line.partition(":")
            if key == "GENERAL.STATE":
                status["state"] = value
            elif key == "GENERAL.CONNECTION":
                status["connection"] = value
            elif key.startswith("IP4.ADDRESS") and not status["ip"]:
                status["ip"] = value.split("/")[0]
        return status

    def connection_ssid(self, name: str) -> str:
        rc, out = self.run(["nmcli", "-g", "802-11-wireless.ssid", "connection", "show", name], 10)
        return out.strip() if rc == 0 else ""

    def wifi_profiles(self) -> List[Tuple[str, str]]:
        """저장된 Wi-Fi 프로필 (이름, SSID). 설정용 AP 프로필은 제외"""
        rc, out = self.run(["nmcli", "-t", "-f", "NAME,TYPE", "connection", "show"], 10)
        profiles = []
        if rc != 0:
            return profiles
        for line in out.splitlines():
            fields = split_terse(line)
            if len(fields) >= 2 and fields[1] == "802-11-wireless" and fields[0] != AP_PROFILE:
                profiles.append((fields[0], self.connection_ssid(fields[0])))
        return profiles

    def scan(self) -> List[Dict[str, object]]:
        rc, out = self.run(["nmcli", "-t", "-f", "SSID,SIGNAL,SECURITY", "device", "wifi", "list",
                            "ifname", self.iface, "--rescan", "yes"], 30)
        best: Dict[str, Dict[str, object]] = {}
        if rc != 0:
            return []
        for line in out.splitlines():
            fields = split_terse(line)
            if len(fields) < 3 or not fields[0]:
                continue
            ssid, signal, security = fields[0], fields[1], fields[2]
            try:
                strength = int(signal)
            except ValueError:
                strength = 0
            if ssid not in best or strength > best[ssid]["signal"]:
                best[ssid] = {"ssid": ssid, "signal": strength, "secure": security not in ("", "--")}
        return sorted(best.values(), key=lambda n: -int(n["signal"]))

    def ensure_ap_profile(self, ssid: str, password: str) -> bool:
        settings = ["802-11-wireless.ssid", ssid, "802-11-wireless.mode", "ap", "802-11-wireless.band", "bg",
                    "ipv4.method", "shared", "ipv6.method", "ignore", "connection.autoconnect", "no",
                    "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.proto", "rsn", "wifi-sec.pairwise", "ccmp",
                    "wifi-sec.group", "ccmp", "wifi-sec.psk", password]
        rc, _ = self.run(["nmcli", "connection", "show", AP_PROFILE], 10)
        if rc == 0:
            rc, _ = self.run(["nmcli", "connection", "modify", AP_PROFILE] + settings, 15)
        else:
            rc, _ = self.run(["nmcli", "connection", "add", "type", "wifi", "ifname", self.iface,
                              "con-name", AP_PROFILE] + settings, 15)
        return rc == 0

    def ap_clients(self) -> int:
        """설정용 AP에 붙어 있는 기기 수 (ARP 이웃 표 기준. DHCP 임대 파일은 root만 읽을 수 있음)"""
        rc, out = self.run(["ip", "-o", "neigh", "show", "dev", self.iface], 5)
        if rc != 0:
            return 0
        prefix = AP_IP.rsplit(".", 1)[0] + "."
        return sum(1 for line in out.splitlines()
                   if line.startswith(prefix) and not line.rstrip().endswith(("FAILED", "INCOMPLETE")))

    def up(self, name: str, wait_s: int = 20) -> Tuple[bool, str]:
        rc, out = self.run(["nmcli", "--wait", str(wait_s), "connection", "up", name], wait_s + 10)
        return rc == 0, out.strip()

    def down(self, name: str) -> None:
        self.run(["nmcli", "connection", "down", name], 15)

    def save_wifi(self, ssid: str, password: str) -> Tuple[bool, str]:
        """같은 SSID 프로필이 있으면 비밀번호·우선순위만 바꾸고, 없으면 새로 만듦. 프로필 이름을 돌려줌"""
        name = next((n for n, s in self.wifi_profiles() if s == ssid), None)
        security = (["wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", password] if password
                    else ["wifi-sec.key-mgmt", ""])
        common = ["connection.autoconnect", "yes", "connection.autoconnect-priority", str(SAVED_PRIORITY)]
        if name:
            if not password:
                self.run(["nmcli", "connection", "modify", name, "remove", "wifi-sec"], 15)
                security = []
            rc, out = self.run(["nmcli", "connection", "modify", name] + security + common, 15)
        else:
            name = f"sg-{ssid}"
            rc, out = self.run(["nmcli", "connection", "add", "type", "wifi", "ifname", self.iface,
                                "con-name", name, "ssid", ssid] + (security if password else []) + common, 15)
        return (rc == 0, name if rc == 0 else out.strip())


# ── 상태 기계 ─────────────────────────────────────────
class WifiService:
    """
    mode
      starting   : 부팅 직후, 저장된 Wi-Fi 자동 연결을 기다림
      online     : Wi-Fi에 연결됨
      offline    : 연결이 끊김, LOST_GRACE_S 동안 자동 재연결을 기다림
      setup      : 설정용 AP를 열고 설정 페이지 제공
      connecting : 설정 페이지에서 받은 Wi-Fi로 연결 시도 중 (CONNECT_WINDOW_S)
    """

    def __init__(self, nm: NetworkManager, clock: Callable[[], float] = time.monotonic,
                 state_path: str = STATE_PATH, request_path: str = REQUEST_PATH,
                 ap_config_path: str = AP_CONFIG_PATH):
        self.nm = nm
        self.clock = clock
        self.state_path = state_path
        self.request_path = request_path
        self.lock = threading.RLock()
        self.mode = "starting"
        self.since = clock()
        self.ssid = ""
        self.ip = ""
        self.message = ""
        self.networks: List[Dict[str, object]] = []
        self.last_activity = clock()
        self.target: Optional[Tuple[str, str]] = None      # (프로필 이름, SSID)
        self.next_attempt = 0.0
        self.ap_ssid, self.ap_password = self._load_ap_config(ap_config_path)

    # AP 이름·비밀번호는 기기마다 한 번 만들어 저장 (QR로만 전달)
    @staticmethod
    def _load_ap_config(path: str) -> Tuple[str, str]:
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            if valid_ssid(data["ssid"]) and valid_psk(data["password"]) and data["password"]:
                return data["ssid"], data["password"]
        except (OSError, ValueError, KeyError, TypeError):
            pass
        alphabet = "abcdefghjkmnpqrstuvwxyz23456789"           # 헷갈리는 글자(i, l, o, 0, 1) 제외
        ssid = "SG-SETUP-" + secrets.token_hex(2).upper()
        password = "".join(secrets.choice(alphabet) for _ in range(10))
        os.makedirs(os.path.dirname(path), exist_ok=True)
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({"ssid": ssid, "password": password}, f)
        return ssid, password

    def _set_mode(self, mode: str, message: str = "") -> None:
        self.mode = mode
        self.since = self.clock()
        self.message = message

    def touch(self) -> None:
        """설정 페이지에 누가 접속함 → 설정 모드 유지"""
        with self.lock:
            self.last_activity = self.clock()

    # 상태 파일 (앱이 읽어 OLED에 표시)
    def snapshot(self) -> Dict[str, object]:
        with self.lock:
            in_setup = self.mode in ("setup", "connecting")
            return {
                "mode": self.mode,
                "ssid": self.ssid,
                "ip": self.ip,
                "message": self.message,
                "target_ssid": self.target[1] if self.target else "",
                "ap": {
                    "ssid": self.ap_ssid,
                    "password": self.ap_password if in_setup else "",
                    "url": f"http://{AP_IP}:{PORTAL_PORT}/",
                    "qr_wifi": wifi_qr_payload(self.ap_ssid, self.ap_password) if in_setup else "",
                },
                "updated": time.time(),
            }

    def write_state(self) -> None:
        data = self.snapshot()
        os.makedirs(os.path.dirname(self.state_path), exist_ok=True)
        tmp = self.state_path + ".tmp"
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False)
        os.replace(tmp, self.state_path)

    # 설정 모드 진입·이탈
    def enter_setup(self, message: str = "") -> None:
        with self.lock:
            if self.nm.device_status()["connection"] == AP_PROFILE:
                self.nm.down(AP_PROFILE)                   # AP가 켜져 있으면 주변 Wi-Fi가 검색되지 않음
            self.networks = self.nm.scan()                 # AP를 켜면 검색이 안 되므로 먼저 검색
            self.nm.ensure_ap_profile(self.ap_ssid, self.ap_password)
            ok, out = self.nm.up(AP_PROFILE)
            self.target = None
            self.last_activity = self.clock()
            self._set_mode("setup", message if ok else f"설정용 Wi-Fi를 열지 못함: {out}")
            log(f"설정 모드: AP {self.ap_ssid} ({'열림' if ok else '실패: ' + out})")

    def request_connect(self, ssid: str, password: str) -> Tuple[bool, str]:
        """설정 페이지에서 Wi-Fi를 받음 → 저장하고 연결 시도 시작"""
        if not valid_ssid(ssid):
            return False, "Wi-Fi 이름을 확인하세요."
        if not valid_psk(password):
            return False, "비밀번호는 8~63자여야 합니다 (비밀번호 없는 Wi-Fi는 비워 두세요)."
        with self.lock:
            ok, name_or_error = self.nm.save_wifi(ssid, password)
            if not ok:
                return False, f"저장 실패: {name_or_error}"
            self.target = (name_or_error, ssid)
            self.next_attempt = self.clock() + 3          # 응답 페이지를 보낼 시간을 주고 AP를 끔
            self._set_mode("connecting", f"{ssid}에 연결 중")
            log(f"저장함: {ssid} (프로필 {name_or_error}), 연결 시도 시작")
            return True, name_or_error

    def tick(self) -> None:
        with self.lock:
            now = self.clock()
            if os.path.exists(self.request_path):
                try:
                    with open(self.request_path, encoding="utf-8") as f:
                        request = f.read().strip() or "setup"
                    os.remove(self.request_path)
                except OSError:
                    request = "setup"
                if request == "cancel" and self.mode in ("setup", "connecting"):
                    log("설정 모드 취소: 저장된 Wi-Fi로 돌아감")
                    self.nm.down(AP_PROFILE)
                    self.target = None
                    self._set_mode("offline", "저장된 Wi-Fi를 다시 찾는 중")
                elif request == "setup" and self.mode not in ("setup", "connecting"):
                    self.enter_setup("수동으로 설정 모드를 시작함")
                return

            dev = self.nm.device_status()
            state_code = int(dev["state"].split()[0]) if dev["state"][:1].isdigit() else 0
            connected = state_code == 100 and dev["connection"] not in ("", AP_PROFILE)
            # 40~90: NetworkManager가 저장된 Wi-Fi에 연결하는 중 (인증·IP 받기 등)
            activating = 40 <= state_code < 100 and dev["connection"] not in ("", AP_PROFILE)
            if connected:
                self.ssid = self.nm.connection_ssid(dev["connection"]) or dev["connection"]
                self.ip = dev["ip"]
            elif self.mode != "connecting":
                self.ssid, self.ip = "", ""

            if self.mode == "starting":
                if connected:
                    self._set_mode("online")
                elif now - self.since >= BOOT_GRACE_S + (ACTIVATING_EXTRA_S if activating else 0):
                    self.enter_setup("저장된 Wi-Fi를 찾지 못함")
            elif self.mode == "online":
                if not connected:
                    self._set_mode("offline", "연결 끊김, 다시 연결을 기다리는 중")
            elif self.mode == "offline":
                if connected:
                    self._set_mode("online")
                elif now - self.since >= LOST_GRACE_S + (ACTIVATING_EXTRA_S if activating else 0):
                    self.enter_setup("연결이 끊긴 지 오래됨")
            elif self.mode == "setup":
                ap_active = dev["connection"] == AP_PROFILE
                if ap_active and self.nm.ap_clients() > 0:
                    self.last_activity = now               # 휴대폰이 설정용 Wi-Fi에 붙어 있음
                if not ap_active and now - self.since >= 10:
                    self.enter_setup(self.message)        # AP가 꺼졌으면 다시 켬
                elif now - self.last_activity >= AP_IDLE_S and self.nm.wifi_profiles():
                    log("설정 페이지 접속이 없어 저장된 Wi-Fi를 다시 시도")
                    self.nm.down(AP_PROFILE)
                    self._set_mode("offline", "저장된 Wi-Fi를 다시 찾는 중")
            elif self.mode == "connecting":
                if connected and self.target and self.ssid == self.target[1]:
                    log(f"연결됨: {self.ssid} {self.ip}")
                    self.target = None
                    self._set_mode("online")
                elif now - self.since >= CONNECT_WINDOW_S:
                    failed = self.target[1] if self.target else ""
                    self.enter_setup(f"{failed}에 연결하지 못함: 핫스팟이 켜져 있는지, 비밀번호가 맞는지 확인하세요")
                elif now >= self.next_attempt and self.target:
                    self.next_attempt = now + CONNECT_RETRY_S
                    if dev["connection"] == AP_PROFILE:
                        self.nm.down(AP_PROFILE)
                    ok, out = self.nm.up(self.target[0], wait_s=15)
                    if not ok:
                        self.message = f"{self.target[1]} 연결 재시도 중 (핫스팟을 켜 주세요)"
                        log(f"연결 실패, 재시도: {out[:120]}")


def log(message: str) -> None:
    print(time.strftime("%Y-%m-%d %H:%M:%S"), message, flush=True)


# ── 설정 페이지 ──────────────────────────────────────
PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>스마트 고글 Wi-Fi 설정</title>
<style>
body{{margin:0;font:16px/1.5 -apple-system,BlinkMacSystemFont,"Apple SD Gothic Neo","Noto Sans KR",sans-serif;background:#0f1115;color:#e6e8ee}}
main{{max-width:440px;margin:0 auto;padding:20px 16px 40px}} h1{{font-size:20px;margin:4px 0 4px}}
.sub{{color:#9aa3b2;font-size:14px;margin-bottom:16px}} .card{{background:#171a21;border:1px solid #2a2f3a;border-radius:12px;padding:14px;margin-bottom:14px}}
.msg{{border-color:#f59e0b;color:#fbbf24}} .net{{display:flex;justify-content:space-between;width:100%;padding:11px 12px;margin:6px 0;
border-radius:8px;border:1px solid #2a2f3a;background:#0f1115;color:#e6e8ee;font-size:15px;text-align:left}}
.net small{{color:#9aa3b2}} label{{display:block;font-size:14px;color:#9aa3b2;margin:10px 0 4px}}
input{{width:100%;box-sizing:border-box;padding:12px;border-radius:8px;border:1px solid #2a2f3a;background:#0f1115;color:#e6e8ee;font-size:16px}}
button.go{{width:100%;margin-top:16px;padding:13px;border:0;border-radius:10px;background:#22c55e;color:#06130a;font-weight:700;font-size:16px}}
.row{{display:flex;align-items:center;gap:6px;margin-top:8px;color:#9aa3b2;font-size:14px}} ol{{padding-left:20px;color:#cbd2dc}}
</style></head><body><main>
<h1>스마트 고글 Wi-Fi 설정</h1><div class="sub">고글이 연결할 Wi-Fi(휴대폰 핫스팟 등)를 알려 주세요.</div>
{message}
<div class="card"><b>주변 Wi-Fi</b>{networks}</div>
<form class="card" method="post" action="/connect">
<label for="ssid">Wi-Fi 이름</label><input id="ssid" name="ssid" required maxlength="32" autocomplete="off" autocapitalize="off">
<label for="pw">비밀번호</label><input id="pw" name="password" type="password" maxlength="64" autocomplete="off">
<div class="row"><input type="checkbox" id="show" style="width:auto" onclick="pw.type=this.checked?'text':'password'"><label for="show" style="margin:0">비밀번호 보기</label></div>
<button class="go" type="submit">저장하고 연결</button></form>
<div class="card"><b>휴대폰 핫스팟에 연결하려면</b><ol>
<li>위에 핫스팟 이름과 비밀번호를 넣고 저장</li><li>설정용 Wi-Fi 연결이 끊기면 <b>휴대폰 핫스팟을 켜기</b> (2분 안에)</li>
<li>고글 화면에 <b>ONLINE</b>이 뜨면 완료</li></ol></div>
</main><script>document.querySelectorAll('.net').forEach(b=>b.onclick=()=>{{ssid.value=b.dataset.ssid;pw.focus();}});</script>
</body></html>"""

DONE_PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>연결 중</title><style>body{{margin:0;font:17px/1.6 -apple-system,"Apple SD Gothic Neo",sans-serif;background:#0f1115;color:#e6e8ee}}
main{{max-width:440px;margin:0 auto;padding:28px 18px}} b{{color:#22c55e}}</style></head><body><main>
<h2>저장했습니다</h2><p><b>{ssid}</b>에 연결합니다.</p>
<p>곧 설정용 Wi-Fi 연결이 끊깁니다. <b>휴대폰 핫스팟을 사용한다면 지금 켜 주세요.</b> 고글이 2분 동안 다시 시도합니다.</p>
<p>고글 화면에 <b>ONLINE</b>이 뜨면 완료입니다. 실패하면 설정용 Wi-Fi가 다시 열립니다.</p></main></body></html>"""


def make_handler(service: WifiService):
    class Handler(BaseHTTPRequestHandler):
        server_version = "SmartGogglesWifi/1.0"

        def log_message(self, fmt, *args):
            pass

        def allowed(self) -> bool:
            """설정 모드일 때, 설정용 AP에 붙은 기기만 허용 (평소 네트워크에서는 열지 않음)"""
            return portal_allowed(service.mode, self.client_address[0])

        def send(self, code: int, body: str, content_type: str = "text/html; charset=utf-8") -> None:
            data = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def page(self) -> str:
            snap = service.snapshot()
            message = f'<div class="card msg">{html.escape(str(snap["message"]))}</div>' if snap["message"] else ""
            items = "".join(
                f'<button type="button" class="net" data-ssid="{html.escape(str(n["ssid"]))}">'
                f'<span>{html.escape(str(n["ssid"]))}{" 🔒" if n["secure"] else ""}</span><small>{n["signal"]}%</small></button>'
                for n in service.networks[:15]
            ) or '<div class="sub" style="margin:8px 0 0">찾은 Wi-Fi가 없습니다. 이름을 직접 입력하세요.</div>'
            return PAGE.format(message=message, networks=items)

        def do_GET(self):
            if not self.allowed():
                self.send(403, "설정 모드가 아닙니다.", "text/plain; charset=utf-8")
                return
            service.touch()
            if self.path.split("?")[0] == "/api/state":
                snap = service.snapshot()
                snap["ap"] = {"ssid": service.ap_ssid}
                self.send(200, json.dumps(snap, ensure_ascii=False), "application/json")
            else:
                # 휴대폰의 인터넷 확인용 요청(generate_204 등)도 설정 페이지로 응답
                self.send(200, self.page())

        def do_POST(self):
            if not self.allowed() or self.path != "/connect":
                self.send(403, "설정 모드가 아닙니다.", "text/plain; charset=utf-8")
                return
            service.touch()
            length = min(int(self.headers.get("Content-Length", "0") or 0), 4096)
            form = parse_qs(self.rfile.read(length).decode("utf-8", "replace"), keep_blank_values=True)
            ssid = form.get("ssid", [""])[0].strip()
            password = form.get("password", [""])[0]
            ok, detail = service.request_connect(ssid, password)
            if ok:
                self.send(200, DONE_PAGE.format(ssid=html.escape(ssid)))
            else:
                service.message = detail
                self.send(400, self.page())

    return Handler


# ── 실행 ─────────────────────────────────────────────
def serve(service: WifiService) -> None:
    server = ThreadingHTTPServer(("0.0.0.0", PORTAL_PORT), make_handler(service))
    server.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    log(f"설정 페이지 대기: 포트 {PORTAL_PORT} (설정 모드에서 {AP_IP}의 기기만 허용)")


def main() -> int:
    parser = argparse.ArgumentParser(description="스마트 고글 Wi-Fi 자동 연결·설정 모드")
    parser.add_argument("command", choices=["run", "status", "setup", "cancel"], nargs="?", default="run")
    args = parser.parse_args()

    if args.command == "status":
        try:
            with open(STATE_PATH, encoding="utf-8") as f:
                data = json.load(f)
            data.get("ap", {}).pop("password", None)
            data.get("ap", {}).pop("qr_wifi", None)
            print(json.dumps(data, ensure_ascii=False, indent=2))
        except OSError:
            print("상태 파일 없음: 서비스가 실행 중인지 확인하세요.")
            return 1
        return 0
    if args.command in ("setup", "cancel"):
        os.makedirs(os.path.dirname(REQUEST_PATH), exist_ok=True)
        with open(REQUEST_PATH, "w", encoding="utf-8") as f:
            f.write(args.command)
        print("설정 모드 요청함 (수 초 안에 설정용 Wi-Fi가 열림)" if args.command == "setup"
              else "설정 모드 취소 요청함 (저장된 Wi-Fi로 돌아감)")
        return 0

    service = WifiService(NetworkManager())
    serve(service)
    log(f"시작: 인터페이스 {IFACE}, 상태 파일 {STATE_PATH}")
    while True:
        try:
            service.tick()
            service.write_state()
        except Exception as exc:                          # 서비스는 멈추지 않음
            log(f"오류: {exc!r}")
        time.sleep(TICK_S)


if __name__ == "__main__":
    sys.exit(main())
