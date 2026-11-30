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

메뉴 (OLED 글꼴이 영문만 지원해 항목 이름은 영문 대문자)
  ADMIN QR     관리 화면 접속 QR
  COURSES      저장된 데모 코스로 목적지 바꾸기 (관리 화면에서 저장)
  VIBRATION    왼쪽·오른쪽·양쪽 진동 시험
  SYSTEM INFO  Wi-Fi / GPS / 길안내 / 나침반 정보 (탭으로 넘김)
  WIFI SETUP   Wi-Fi 설정 모드 켜기 (설정 중이면 WIFI CANCEL)
  CLOSE
"""

import logging
import time
from dataclasses import dataclass, field
from typing import Any, Callable, List, Optional, Sequence, Tuple

Lines = Tuple[str, str, str]
logger = logging.getLogger("SmartGoggles")

MENU_IDLE_S = 10.0
VIEW_IDLE_S = 20.0
HINT = "TAP:NEXT HOLD:OK"


@dataclass
class Item:
    label: str                                              # OLED에 크게 보이는 이름 (10자 이하가 보기 좋음)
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
            Item("ADMIN QR", action=a.admin_qr),
            Item("COURSES", children=self.course_items),
            Item("VIBRATION", children=lambda: [
                Item("LEFT", action=lambda: self._vibrate("LEFT"), stay=True),
                Item("RIGHT", action=lambda: self._vibrate("RIGHT"), stay=True),
                Item("BOTH", action=lambda: self._vibrate("BOTH"), stay=True),
                Item("BACK", action=self.back, stay=True),
            ]),
            Item("SYSTEM INFO", pages=a.info_pages),
            Item("WIFI CANCEL" if setup else "WIFI SETUP", action=self._wifi_cancel if setup else self._wifi_setup),
            Item("CLOSE", action=lambda: None),
        ]

    def course_items(self) -> List[Item]:
        names = self.actions.courses()
        if not names:
            return [Item("NO COURSES", action=lambda: self.display.notify(("NO COURSES", "SAVE ONE IN", "ADMIN PAGE"), 4)),
                    Item("BACK", action=self.back, stay=True)]
        items = [Item(name[:21], action=(lambda i=i, n=name: self._set_course(i, n))) for i, name in enumerate(names)]
        return items + [Item("BACK", action=self.back, stay=True)]

    # ── 동작 ──
    def _vibrate(self, side: str) -> None:
        if not self.actions.vibrate(side):
            self.display.notify(("VIBRATION", "FAILED", ""), 3)

    def _set_course(self, index: int, name: str) -> None:
        ok = self.actions.set_course(index)
        self.display.notify(("COURSE SET", name[:21], "GUIDING NOW") if ok else ("COURSE", "NOT SET", "CHECK APP LOG"), 4)

    def _wifi_setup(self) -> None:
        self.actions.wifi_request("setup")
        self.display.notify(("WIFI SETUP", "STARTING", "PLEASE WAIT"), until_mode="setup")

    def _wifi_cancel(self) -> None:
        self.actions.wifi_request("cancel")
        self.display.notify(("WIFI SETUP", "CANCELLED", ""), 4)

    def open(self) -> None:
        self.display.hide_qr()
        self.view = None
        self.stack = [Level("MENU", self.root_items())]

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
            pages = item.pages() or [("NO INFO", "", "")]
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
    def render(self) -> Optional[Lines]:
        if self.view is not None:
            page = self.view.pages[self.view.index]
            if len(self.view.pages) > 1 and not page[2]:
                return (page[0], page[1], f"{self.view.index + 1}/{len(self.view.pages)} TAP:NEXT")
            return page
        if not self.stack:
            return None
        level = self.stack[-1]
        item = level.items[level.index]
        return (item.label, f"{level.index + 1}/{len(level.items)} {level.title}"[:21], HINT)

    def describe(self) -> str:
        if self.view is not None:
            return f"정보 {self.view.index + 1}/{len(self.view.pages)}"
        if self.stack:
            level = self.stack[-1]
            return f"{level.title} > {level.items[level.index].label}"
        return "닫힘"


def ascii_label(name: str, fallback: str) -> str:
    """OLED 글꼴(영문)로 보일 이름: 영문·숫자만이면 그대로, 아니면 fallback"""
    cleaned = name.strip().upper()
    return cleaned[:21] if cleaned and all(32 <= ord(c) < 127 for c in cleaned) else fallback


def format_info_pages(wifi: Optional[dict], gps: Optional[dict], nav: Optional[dict],
                      compass: Optional[dict]) -> List[Lines]:
    """SYSTEM INFO 화면 (각 줄 21자 이하)"""
    pages: List[Lines] = []
    if wifi and wifi.get("mode") == "online":
        pages.append(("WIFI", str(wifi.get("ssid", ""))[:21], str(wifi.get("ip", ""))))
    else:
        pages.append(("WIFI", str((wifi or {}).get("mode", "NO SERVICE")).upper()[:21], ""))
    if gps:
        hdop = f"{gps['hdop']:.1f}" if gps.get("hdop") is not None and gps["hdop"] < 50 else "--"
        pages.append((f"GPS {gps['link']}"[:21], f"SAT {gps['sats_used']}/{gps['sats_view']} CN0 {gps['best_cn0']}",
                      f"HDOP {hdop}"))
    else:
        pages.append(("GPS", "NO STATUS", ""))
    if nav:
        dist = nav.get("distance")
        dist_text = "--" if dist is None else (f"{dist / 1000:.2f} KM" if dist >= 1000 else f"{dist:.0f} M")
        heading = "--" if nav.get("heading") is None else f"{nav['heading']:.0f}"
        bearing = "--" if nav.get("bearing") is None else f"{nav['bearing']:.0f}"
        pages.append((f"NAV {nav.get('state', '')}"[:21], f"DIST {dist_text}", f"HDG {heading} BRG {bearing}"))
    if compass:
        if compass.get("true") is not None:
            pages.append(("COMPASS", f"TRUE {compass['true']:.0f}", "CALIBRATED"))
        else:
            pages.append(("COMPASS", "NOT CALIBRATED", ""))
    return pages
