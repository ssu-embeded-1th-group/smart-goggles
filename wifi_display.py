"""
wifi_display.py - 고글 OLED 덧씌움 화면 관리 (앱 컨테이너에서 실행)

펌웨어의 oled_overlay로 QR·안내 3줄을 띄웁니다. 여러 화면이 동시에 원하면 아래 순서로 하나만 보여 줍니다.

  1. 안내(notice)   : 동작 결과 한마디 (예: "COURSE SET")              ← 사용자가 직접 한 동작
  2. 메뉴           : touch_menu.py가 그리는 메뉴·정보 화면             ← 사용자가 직접 연 화면
  3. 관리 화면 QR   : 메뉴에서 연 접속 QR                               ← 사용자가 직접 연 화면
  4. Wi-Fi 설정 QR  : 1/2 설정용 Wi-Fi 접속, 2/2 설정 페이지 (6초마다 번갈아)
  5. 연결 중 / 연결 직후 8초 "ONLINE"
  6. 상태 보기      : 탭 한 번 → 5초                                    ← 사용자가 직접 연 화면

"사용자가 직접 연 화면"은 길안내 중에도 표시합니다 (flags=1). 나머지는 길안내(GUIDE)·도착 화면을 가리지 않습니다.
"""

import base64
import json
import logging
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import qrcodegen

CYCLE_S = 6.0              # Wi-Fi 설정 QR 두 개를 번갈아 보여 주는 간격
ONLINE_SHOW_S = 8.0        # 연결 직후 ONLINE 안내를 보여 주는 시간
RESEND_S = 1.0             # 같은 화면을 다시 보내는 간격 (펌웨어 ttl보다 짧게)
TTL_MS = 3000              # 앱이 멈추면 이 시간 뒤 화면이 저절로 사라짐
STALE_S = 30.0             # 상태 파일이 이보다 오래되면 Wi-Fi 서비스가 멈춘 것으로 봄
STATUS_SHOW_S = 5.0        # 탭 한 번: 상태를 보여 주는 시간
NOTICE_S = 8.0             # 동작 직후 안내를 보여 주는 최대 시간
MAX_QR_VERSION = 3         # 29×29: OLED 64px에 칸당 2px로 그릴 수 있는 최대 크기
                           # (Bridge 요청 한 개는 256바이트까지라 QR은 base64로 보냄: 29×29 → 144자)
FLAG_FORCE = 1             # 펌웨어 oled_overlay flags: 길안내 중에도 표시

Lines = Tuple[str, str, str]
Frame = Tuple[int, str, str, str, str, bool]       # (QR 크기, base64, 줄1, 줄2, 줄3, 길안내 중에도 표시)

logger = logging.getLogger("SmartGoggles")


def encode_qr(payload: str) -> Tuple[int, str]:
    """
    QR을 (한 변 칸 수, base64)로 변환. 칸은 행 순서, 바이트 안에서는 MSB부터 (어두운 칸 = 1)
    너무 길어 버전 3에 안 들어가면 ValueError
    """
    segments = qrcodegen.QrSegment.make_segments(payload)
    qr = qrcodegen.QrCode.encode_segments(segments, qrcodegen.QrCode.Ecc.LOW,
                                          minversion=1, maxversion=MAX_QR_VERSION, boostecl=True)
    size = qr.get_size()
    data = bytearray((size * size + 7) // 8)
    for y in range(size):
        for x in range(size):
            if qr.get_module(x, y):
                i = y * size + x
                data[i >> 3] |= 0x80 >> (i & 7)
    return size, base64.b64encode(bytes(data)).decode("ascii")


def decode_bits(size: int, b64_bits: str) -> List[List[bool]]:
    """encode_qr의 역변환 (테스트·디버깅용)"""
    data = base64.b64decode(b64_bits)
    return [[bool(data[(y * size + x) >> 3] & (0x80 >> ((y * size + x) & 7))) for x in range(size)]
            for y in range(size)]


class WifiDisplay:
    def __init__(self, bridge: Any, state_path: str, clock: Callable[[], float] = time.monotonic,
                 wall_clock: Callable[[], float] = time.time):
        self.bridge = bridge
        self.state_path = state_path
        self.clock = clock
        self.wall_clock = wall_clock
        self.previous_mode: Optional[str] = None
        self.online_until = 0.0
        self.last_frame: Optional[Frame] = None
        self.last_sent = 0.0
        self.showing = False
        self._qr_cache: Dict[str, Tuple[int, str]] = {}
        self.status_until = 0.0
        self.notice: Optional[Lines] = None
        self.notice_until = 0.0
        self.notice_end_mode: Optional[str] = None      # 이 Wi-Fi 모드가 되면 안내를 바로 끝냄
        self.extra_qr: Optional[Tuple[str, Lines]] = None
        self.extra_qr_until = 0.0
        self.menu: Optional[Lines] = None               # touch_menu가 정함 (None = 메뉴 닫힘)

    # ── 다른 모듈이 부르는 함수 ──
    def show_status(self, seconds: float = STATUS_SHOW_S) -> None:
        self.status_until = self.clock() + seconds

    def notify(self, lines: Lines, seconds: float = NOTICE_S, until_mode: Optional[str] = None) -> None:
        """잠깐 안내 (예: "WIFI SETUP / STARTING"). until_mode가 되면 바로 끝남"""
        self.notice = lines
        self.notice_until = self.clock() + seconds
        self.notice_end_mode = until_mode

    def show_qr(self, payload: str, lines: Lines, seconds: float) -> bool:
        """임의의 QR을 잠깐 표시 (예: 관리 화면 접속). QR로 만들 수 없으면 False"""
        if self._qr(payload) is None:
            return False
        self.extra_qr = (payload, lines)
        self.extra_qr_until = self.clock() + seconds
        return True

    def hide_qr(self) -> None:
        self.extra_qr = None

    def set_menu(self, lines: Optional[Lines]) -> None:
        self.menu = lines

    def read_state(self) -> Optional[Dict[str, Any]]:
        try:
            with open(self.state_path, encoding="utf-8") as f:
                state = json.load(f)
        except (OSError, ValueError):
            return None
        if self.wall_clock() - float(state.get("updated", 0)) > STALE_S:
            return None
        return state

    # ── 화면 고르기 ──
    def _qr(self, payload: str) -> Optional[Tuple[int, str]]:
        if payload not in self._qr_cache:
            try:
                self._qr_cache[payload] = encode_qr(payload)
            except ValueError:
                return None
        return self._qr_cache[payload]

    def frame(self, state: Optional[Dict[str, Any]]) -> Optional[Frame]:
        """지금 보여 줄 화면 또는 None"""
        now = self.clock()
        mode = state.get("mode") if state else None
        if mode == "online" and self.previous_mode not in (None, "online"):
            self.online_until = now + ONLINE_SHOW_S
        if mode is not None:
            self.previous_mode = mode

        if self.notice and now < self.notice_until and not (self.notice_end_mode and mode == self.notice_end_mode):
            return (0, "") + self.notice + (True,)
        if self.menu:
            return (0, "") + self.menu + (True,)
        if self.extra_qr and now < self.extra_qr_until:
            qr = self._qr(self.extra_qr[0])
            if qr:
                return (qr[0], qr[1]) + self.extra_qr[1] + (True,)
        if not state:
            if now < self.status_until:
                return (0, "", "WIFI", "SERVICE", "NOT RUNNING", True)
            return None

        if mode == "setup":
            ap = state.get("ap", {})
            second = int(now // CYCLE_S) % 2 == 1
            payload = ap.get("url", "") if second else ap.get("qr_wifi", "")
            qr = self._qr(payload) if payload else None
            if qr is None:                                  # QR을 못 만들면 글자로 안내
                return (0, "", "WIFI SETUP", str(ap.get("ssid", "")), "SEE MANUAL", False)
            lines = ("WIFI SETUP", "2/2 SCAN", "OPEN PAGE") if second else ("WIFI SETUP", "1/2 SCAN", "TO JOIN")
            return (qr[0], qr[1]) + lines + (False,)
        if mode == "connecting":
            return (0, "", "WIFI", str(state.get("target_ssid", "")), "CONNECTING", False)
        if mode == "online" and now < self.status_until:
            return (0, "", "ONLINE", str(state.get("ssid", "")), str(state.get("ip", "")), True)
        if mode == "online" and now < self.online_until:
            return (0, "", "ONLINE", str(state.get("ssid", "")), str(state.get("ip", "")), False)
        if now < self.status_until:
            return (0, "", "NO WIFI", "MENU > WIFI", "OR HOLD 5 SEC", True)
        return None

    def update(self) -> None:
        frame = self.frame(self.read_state())
        now = self.clock()
        if frame is None:
            if self.showing:
                self.bridge.call("oled_overlay_clear")
                self.showing = False
                self.last_frame = None
            return
        if frame == self.last_frame and now - self.last_sent < RESEND_S:
            return
        size, b64_bits, line1, line2, line3, force = frame
        ok = self.bridge.call("oled_overlay", size, b64_bits, line1, line2, line3, TTL_MS,
                              FLAG_FORCE if force else 0)
        if ok is True:
            self.showing = True
            self.last_frame = frame
            self.last_sent = now
