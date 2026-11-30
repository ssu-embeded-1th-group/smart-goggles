"""
wifi_display.py - 고글 OLED 덧씌움 화면 관리 (앱 컨테이너에서 실행)

화면은 oled_screens.py가 한글로 그리고 oled_canvas.CanvasSender가 MCU로 보냅니다.
여러 화면이 동시에 원하면 아래 순서로 하나만 보여 줍니다.

  1. 안내(notice)   : 동작 결과 한마디 (예: "코스 설정됨")               ← 사용자가 직접 한 동작
  2. 메뉴           : touch_menu.py가 정하는 메뉴·정보 화면              ← 사용자가 직접 연 화면
  3. 추가 QR        : 메뉴에서 연 관리 화면 접속 QR                      ← 사용자가 직접 연 화면
  4. Wi-Fi 설정 QR  : 1/2 설정용 Wi-Fi 접속, 2/2 설정 페이지 (6초마다 번갈아)
  5. 연결 중 / 연결 직후 8초 "온라인"
  6. 상태 보기      : 탭 한 번 → 5초                                     ← 사용자가 직접 연 화면

"사용자가 직접 연 화면"은 길안내 중에도 표시합니다 (force). 나머지는 길안내·도착 화면을 가리지 않습니다.
"""

import json
import logging
import time
from typing import Any, Callable, Dict, Optional, Tuple

from oled_canvas import CanvasSender
from oled_screens import Frame, qr_fits, render

CYCLE_S = 6.0              # Wi-Fi 설정 QR 두 개를 번갈아 보여 주는 간격
ONLINE_SHOW_S = 8.0        # 연결 직후 "온라인" 안내를 보여 주는 시간
RESEND_S = 1.0             # 같은 화면을 다시 보내는 간격 (펌웨어 ttl보다 짧게)
TTL_MS = 3000              # 앱이 멈추면 이 시간 뒤 화면이 저절로 사라짐
STALE_S = 30.0             # 상태 파일이 이보다 오래되면 Wi-Fi 서비스가 멈춘 것으로 봄
STATUS_SHOW_S = 5.0        # 탭 한 번: 상태를 보여 주는 시간
NOTICE_S = 8.0             # 동작 직후 안내를 보여 주는 최대 시간

Lines = Tuple[str, str, str]
logger = logging.getLogger("SmartGoggles")


class WifiDisplay:
    def __init__(self, bridge: Any, state_path: str, clock: Callable[[], float] = time.monotonic,
                 wall_clock: Callable[[], float] = time.time):
        self.bridge = bridge
        self.sender = CanvasSender(bridge)
        self.state_path = state_path
        self.clock = clock
        self.wall_clock = wall_clock
        self.previous_mode: Optional[str] = None
        self.online_until = 0.0
        self.last_frame: Optional[Tuple[Frame, bool]] = None
        self.last_sent = 0.0
        self.showing = False
        self.status_until = 0.0
        self.notice: Optional[Lines] = None
        self.notice_until = 0.0
        self.notice_end_mode: Optional[str] = None      # 이 Wi-Fi 모드가 되면 안내를 바로 끝냄
        self.extra_qr: Optional[Tuple[str, Lines]] = None
        self.extra_qr_until = 0.0
        self.menu: Optional[Frame] = None               # touch_menu가 정함 (None = 메뉴 닫힘)

    # ── 다른 모듈이 부르는 함수 ──
    def show_status(self, seconds: float = STATUS_SHOW_S) -> None:
        self.status_until = self.clock() + seconds

    def notify(self, lines: Lines, seconds: float = NOTICE_S, until_mode: Optional[str] = None) -> None:
        """잠깐 안내 (예: "Wi-Fi 설정 / 바꾸는 중"). until_mode가 되면 바로 끝남"""
        self.notice = lines
        self.notice_until = self.clock() + seconds
        self.notice_end_mode = until_mode

    def show_qr(self, payload: str, lines: Lines, seconds: float) -> bool:
        """QR을 잠깐 표시 (예: 관리 화면 접속). OLED에 그릴 수 없는 길이면 False"""
        if not qr_fits(payload):
            return False
        self.extra_qr = (payload, lines)
        self.extra_qr_until = self.clock() + seconds
        return True

    def hide_qr(self) -> None:
        self.extra_qr = None

    def set_menu(self, frame: Optional[Frame]) -> None:
        self.menu = frame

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
    def frame(self, state: Optional[Dict[str, Any]]) -> Optional[Tuple[Frame, bool]]:
        """(지금 보여 줄 화면, 길안내 중에도 표시) 또는 None"""
        now = self.clock()
        mode = state.get("mode") if state else None
        if mode == "online" and self.previous_mode not in (None, "online"):
            self.online_until = now + ONLINE_SHOW_S
        if mode is not None:
            self.previous_mode = mode

        if self.notice and now < self.notice_until and not (self.notice_end_mode and mode == self.notice_end_mode):
            return ("text",) + self.notice + ("",), True
        if self.menu:
            return self.menu, True
        if self.extra_qr and now < self.extra_qr_until:
            return ("qr", self.extra_qr[0]) + self.extra_qr[1], True
        if not state:
            if now < self.status_until:
                return ("text", "Wi-Fi", "서비스가 꺼져 있음", "", ""), True
            return None

        if mode == "setup":
            ap = state.get("ap", {})
            second = int(now // CYCLE_S) % 2 == 1
            payload = ap.get("url", "") if second else ap.get("qr_wifi", "")
            if not payload or not qr_fits(payload):
                return ("text", "Wi-Fi 설정", str(ap.get("ssid", "")), "설명서를 참고하세요", ""), False
            if second:
                return ("qr", payload, "Wi-Fi 설정", "2/2", "설정 페이지"), False
            return ("qr", payload, "Wi-Fi 설정", "1/2", "Wi-Fi 접속"), False
        if mode == "connecting":
            return ("text", "Wi-Fi 연결 중", str(state.get("target_ssid", "")), "핫스팟을 켜 주세요", ""), False
        if mode == "online" and (now < self.status_until or now < self.online_until):
            return ("text", "온라인", str(state.get("ssid", "")), str(state.get("ip", "")), ""), now < self.status_until
        if now < self.status_until:
            return ("text", "Wi-Fi 없음", "메뉴 → Wi-Fi 설정", "또는 5초 누르기", ""), True
        return None

    def update(self) -> None:
        chosen = self.frame(self.read_state())
        now = self.clock()
        if chosen is None:
            if self.showing:
                self.sender.clear()
                self.showing = False
                self.last_frame = None
            return
        if chosen == self.last_frame and now - self.last_sent < RESEND_S:
            return
        frame, force = chosen
        if self.sender.show(render(frame), TTL_MS, force):
            self.showing = True
            self.last_frame = chosen
            self.last_sent = now
