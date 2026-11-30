"""
touch_menu.py - 터치센서 하나로 쓰는 OLED 메뉴 (앱 컨테이너에서 실행, 0.1초마다 poll)

펌웨어(read_touch)는 탭·두 번 탭·1초 누르기(HOLD)·5초 누르기(LONG) 횟수만 알려 주고, 뜻은 여기서 정합니다.

  메뉴가 닫혀 있을 때
    탭          상태 보기 (Wi-Fi·IP, 5초)
    두 번 톡톡  메뉴 열기
    5초 길게    Wi-Fi 설정 모드 켜기/끄기 (메뉴를 못 쓸 때를 위한 비상용)
  메뉴에서
    탭          다음 항목
    1초 누르기  실행 (하위 메뉴면 들어감)
    두 번 톡톡  뒤로 (맨 위면 닫기)
    10초 동안 입력이 없으면 닫힘 (정보 화면은 20초)

메뉴 (화면은 oled_screens.py가 한글로 그림)
  관리 화면 QR   휴대폰 관리 화면 접속 QR
  데모 코스      저장된 코스로 목적지 바꾸기 (관리 화면에서 저장)
  진동 시험      왼쪽·오른쪽·양쪽
  시스템 정보    Wi-Fi / GPS / 길안내 / 나침반 (탭으로 넘김)
  Wi-Fi 설정     설정 모드 켜기 (설정 중이면 "Wi-Fi 설정 취소")
  닫기
"""

import logging
import time
from dataclasses import dataclass, field
from typing import Any, Callable, List, Optional, Sequence, Tuple

Lines = Tuple[str, str, str]
Frame = Tuple[str, ...]
logger = logging.getLogger("SmartGoggles")

MENU_IDLE_S = 10.0
VIEW_IDLE_S = 20.0
HINT = "탭 다음 · 1초 선택"
LINK_KO = {"FIX": "위치 확정", "WEAK_FIX": "위치 약함", "NO_FIX": "위성 찾는 중", "GARBLED": "데이터 오류",
           "NO_SIGNAL": "신호 없음"}
STATE_KO = {"GUIDE": "안내 중", "ARRIVED": "도착", "NO_HEADING": "방향 모름", "NO_FIX": "위치 없음",
            "CAL": "보정 중", "IMU_ERR": "IMU 오류"}


@dataclass
class Item:
    label: str                                              # OLED에 크게 보이는 이름 (한글 10자 이하)
    action: Optional[Callable[[], None]] = None             # 실행하면 메뉴를 닫음
    children: Optional[Callable[[], List["Item"]]] = None   # 하위 메뉴 (들어갈 때마다 새로 만듦)
    pages: Optional[Callable[[], List[Lines]]] = None       # 정보 화면 (탭으로 넘김)
    stay: bool = False                                      # 실행한 뒤에도 메뉴에 남음 (진동 시험 등)


@dataclass
class Level:
    title: str
    items: List[Item]
    index: int = 0


@dataclass
class View:
    pages: List[Lines]
    index: int = 0


class MenuActions:
    """메뉴 항목이 실제로 하는 일. main.py가 고글 기능에 연결한 객체를 넘김 (테스트에서는 가짜)"""

    def admin_qr(self) -> None: ...
    def courses(self) -> List[str]: return []                    # OLED에 보일 코스 이름 목록
    def set_course(self, index: int) -> bool: return False
    def vibrate(self, side: str) -> bool: return False          # "LEFT" / "RIGHT" / "BOTH"
    def info_pages(self) -> List[Lines]: return []
    def wifi_mode(self) -> Optional[str]: return None
    def wifi_request(self, command: str) -> None: ...            # "setup" / "cancel"


def parse_touch(raw: Any) -> Optional[Tuple[bool, int, int, int, int, int]]:
    """read_touch "pressed,held_ms,taps,doubles,longs,holds" (holds가 없는 예전 펌웨어도 받음)"""
    parts = str(raw).split(",")
    if len(parts) not in (5, 6):
        return None
    try:
        values = [int(p) for p in parts]
    except ValueError:
        return None
    if len(values) == 5:
        values.append(0)
    pressed, held, taps, doubles, longs, holds = values
    return bool(pressed), held, taps, doubles, longs, holds


class TouchMenu:
    def __init__(self, bridge: Any, display: Any, actions: MenuActions, clock: Callable[[], float] = time.monotonic):
        self.bridge = bridge
        self.display = display
        self.actions = actions
        self.clock = clock
        self.last_counts: Optional[Tuple[int, int, int, int]] = None
        self.stack: List[Level] = []
        self.view: Optional[View] = None
        self.last_input = 0.0
        self.suppress_long = False          # 메뉴에서 1초 누르기로 실행한 뒤 계속 누르고 있어도 5초 동작을 막음

    @property
    def is_open(self) -> bool:
        return bool(self.stack) or self.view is not None

    # ── 메뉴 구성 ──
    def root_items(self) -> List[Item]:
        a = self.actions
        setup = a.wifi_mode() in ("setup", "connecting")
        return [
            Item("관리 화면 QR", action=a.admin_qr),
            Item("데모 코스", children=self.course_items),
            Item("진동 시험", children=lambda: [
                Item("왼쪽", action=lambda: self._vibrate("LEFT"), stay=True),
                Item("오른쪽", action=lambda: self._vibrate("RIGHT"), stay=True),
                Item("양쪽", action=lambda: self._vibrate("BOTH"), stay=True),
                Item("뒤로", action=self.back, stay=True),
            ]),
            Item("시스템 정보", pages=a.info_pages),
            Item("Wi-Fi 설정 취소" if setup else "Wi-Fi 설정", action=self._wifi_cancel if setup else self._wifi_setup),
            Item("닫기", action=lambda: None),
        ]

    def course_items(self) -> List[Item]:
        names = self.actions.courses()
        if not names:
            return [Item("코스 없음", action=lambda: self.display.notify(("코스 없음", "관리 화면에서", "코스를 저장하세요"), 4)),
                    Item("뒤로", action=self.back, stay=True)]
        items = [Item(name, action=(lambda i=i, n=name: self._set_course(i, n))) for i, name in enumerate(names)]
        return items + [Item("뒤로", action=self.back, stay=True)]

    # ── 동작 ──
    def _vibrate(self, side: str) -> None:
        if not self.actions.vibrate(side):
            self.display.notify(("진동 시험", "실패했습니다", ""), 3)

    def _set_course(self, index: int, name: str) -> None:
        ok = self.actions.set_course(index)
        self.display.notify(("코스 설정됨", name, "안내를 시작합니다") if ok else ("코스 설정 실패", name, "앱 로그를 확인하세요"), 4)

    def _wifi_setup(self) -> None:
        self.actions.wifi_request("setup")
        self.display.notify(("Wi-Fi 설정", "설정 모드로 바꾸는 중", "잠시 기다려 주세요"), until_mode="setup")

    def _wifi_cancel(self) -> None:
        self.actions.wifi_request("cancel")
        self.display.notify(("Wi-Fi 설정", "취소했습니다", "저장된 Wi-Fi로 돌아갑니다"), 4)

    def open(self) -> None:
        self.display.hide_qr()
        self.view = None
        self.stack = [Level("메뉴", self.root_items())]

    def close(self) -> None:
        self.stack = []
        self.view = None

    def back(self) -> None:
        if self.view is not None:
            self.view = None
        elif len(self.stack) > 1:
            self.stack.pop()
        else:
            self.close()

    def execute(self) -> None:
        level = self.stack[-1]
        item = level.items[level.index]
        if item.children is not None:
            self.stack.append(Level(item.label, item.children()))
        elif item.pages is not None:
            pages = item.pages() or [("정보 없음", "", "")]
            self.view = View(pages)
        elif item.action is not None:
            stay = item.stay
            if not stay:
                self.close()
            item.action()

    # ── 터치 입력 ──
    def handle(self, event: str) -> None:
        now = self.clock()
        if self.is_open:
            self.last_input = now
            if event == "tap":
                if self.view:
                    self.view.index = (self.view.index + 1) % len(self.view.pages)
                else:
                    level = self.stack[-1]
                    level.index = (level.index + 1) % len(level.items)
            elif event == "hold":
                self.suppress_long = True
                if self.view:
                    self.back()
                else:
                    self.execute()
            elif event == "double":
                self.back()
            # long: 메뉴에서는 무시 (실행은 1초 누르기)
            return
        if event == "tap":
            self.display.show_status()
        elif event == "double":
            self.open()
            self.last_input = now
        elif event == "long" and not self.suppress_long:
            if self.actions.wifi_mode() in ("setup", "connecting"):
                self._wifi_cancel()
            else:
                self._wifi_setup()

    def poll(self) -> List[str]:
        """read_touch를 읽어 새 입력을 처리하고 메뉴 화면을 갱신. 처리한 이벤트 목록을 돌려줌"""
        events: List[str] = []
        parsed = parse_touch(self.bridge.call("read_touch"))
        if parsed is not None:
            pressed, _, taps, doubles, longs, holds = parsed
            counts = (taps, doubles, longs, holds)
            previous, self.last_counts = self.last_counts, counts
            if not pressed:
                self.suppress_long = False
            if previous is not None and all(c >= p for c, p in zip(counts, previous)):
                new_taps, new_doubles, new_longs, new_holds = (c - p for c, p in zip(counts, previous))
                # 한 번의 누름에서 HOLD가 LONG보다 먼저 오므로 그 순서로 처리
                events = (["hold"] * min(new_holds, 1) + ["long"] * min(new_longs, 1)
                          + ["double"] * min(new_doubles, 1) + ["tap"] * min(new_taps, 1))
                for event in events:
                    self.handle(event)
                    logger.info("터치: %s → %s", event, self.describe())

        if self.is_open and self.clock() - self.last_input > (VIEW_IDLE_S if self.view else MENU_IDLE_S):
            self.close()
        self.display.set_menu(self.render())
        return events

    # ── 화면 ──
    def render(self) -> Optional[Frame]:
        """oled_screens 화면 튜플 (메뉴가 닫혀 있으면 None)"""
        if self.view is not None:
            page = self.view.pages[self.view.index]
            corner = f"{self.view.index + 1}/{len(self.view.pages)}" if len(self.view.pages) > 1 else ""
            return ("text",) + tuple(page) + (corner,)
        if not self.stack:
            return None
        level = self.stack[-1]
        item = level.items[level.index]
        return ("menu", level.title, f"{level.index + 1}/{len(level.items)}", item.label, HINT)

    def describe(self) -> str:
        if self.view is not None:
            return f"정보 {self.view.index + 1}/{len(self.view.pages)}"
        if self.stack:
            level = self.stack[-1]
            return f"{level.title} > {level.items[level.index].label}"
        return "닫힘"


def format_info_pages(wifi: Optional[dict], gps: Optional[dict], nav: Optional[dict],
                      compass: Optional[dict]) -> List[Lines]:
    """시스템 정보 화면 (제목 / 본문 / 아랫줄)"""
    pages: List[Lines] = []
    if wifi and wifi.get("mode") == "online":
        pages.append(("Wi-Fi 연결됨", str(wifi.get("ssid", "")), str(wifi.get("ip", ""))))
    elif wifi and wifi.get("mode") in ("setup", "connecting"):
        pages.append(("Wi-Fi 설정 중", str(wifi.get("target_ssid", "")) or "설정용 Wi-Fi 열림", ""))
    else:
        pages.append(("Wi-Fi 끊김", "메뉴 → Wi-Fi 설정", ""))
    if gps:
        hdop = f"{gps['hdop']:.1f}" if gps.get("hdop") is not None and gps["hdop"] < 50 else "--"
        pages.append((f"GPS {LINK_KO.get(gps['link'], gps['link'])}",
                      f"위성 {gps['sats_used']}/{gps['sats_view']} · 신호 {gps['best_cn0']}", f"HDOP {hdop}"))
    else:
        pages.append(("GPS", "상태를 알 수 없음", ""))
    if nav:
        dist = nav.get("distance")
        dist_text = "--" if dist is None else (f"{dist / 1000:.2f} km" if dist >= 1000 else f"{dist:.0f} m")
        heading = "--" if nav.get("heading") is None else f"{nav['heading']:.0f}°"
        bearing = "--" if nav.get("bearing") is None else f"{nav['bearing']:.0f}°"
        pages.append((f"길안내 {STATE_KO.get(nav.get('state', ''), nav.get('state', ''))}",
                      f"남은 거리 {dist_text}", f"방향 {heading} · 목표 {bearing}"))
    if compass:
        if compass.get("true") is not None:
            pages.append(("나침반", f"진북 {compass['true']:.0f}°", "보정됨"))
        else:
            pages.append(("나침반", "보정 안 됨", "compass_calibration.py"))
    return pages
