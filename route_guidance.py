"""
route_guidance.py - 지도 API 경로를 따라가는 길안내 (직선 거리 대신 경로 거리)

지금까지는 목적지까지의 직선 거리·방위로만 안내했습니다. 이 모듈은
  1. 지도 API(현재 네이버 클라우드 플랫폼 Maps Directions 5)로 출발지→목적지 경로(좌표 목록)를 받고
  2. 현재 GPS 위치를 경로 위에 투영해 "경로를 따라 남은 거리"와
  3. 경로 위에서 조금 앞(lookahead)의 점, 즉 지금 향해야 할 안내 목표점을 계산합니다.
안내 목표점을 MCU set_target으로 보내면, MCU의 화살표·진동은 그대로 두고도 경로를 따라 안내할 수 있습니다.

제약
  · Directions 5는 자동차 경로입니다. 보행로·캠퍼스 안 길은 경로에 없을 수 있습니다.
    도보 경로 API로 바꿀 때는 fetch_route에 공급자를 추가하면 되고, 나머지(RouteTracker, RouteGuide)는 그대로 씁니다.
  · API 키는 환경변수(config.NAVER_API_KEY_ID / NAVER_API_KEY)로만 받습니다.

표준 라이브러리만 사용합니다. 좌표는 모두 (위도, 경도) 순서이고, 네이버 API에 보낼 때만 "경도,위도"로 바꿉니다.
"""

import json
import math
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

LatLon = Tuple[float, float]

EARTH_RADIUS_M = 6371000.0
NAVER_DEFAULT_URL = "https://maps.apigw.ntruss.com/map-direction/v1/driving"


class RouteError(Exception):
    """경로를 받지 못함 (키 없음, 네트워크 오류, API 오류 코드, 응답 형식 오류)"""


# ──────────────────────────────────────────────────────────────────────────────
# 거리 계산
# ──────────────────────────────────────────────────────────────────────────────
def haversine_m(a: LatLon, b: LatLon) -> float:
    """두 좌표 사이의 직선(대권) 거리 [m]"""
    lat1, lon1 = map(math.radians, a)
    lat2, lon2 = map(math.radians, b)
    h = math.sin((lat2 - lat1) / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(h)))


def _xy(p: LatLon, lat0: float) -> Tuple[float, float]:
    """기준 위도 lat0 근처의 평면 좌표 [m] (수 km 이내 경로에는 오차가 무시할 만함)"""
    k = math.pi / 180.0 * EARTH_RADIUS_M
    return (p[1] * k * math.cos(math.radians(lat0)), p[0] * k)


# ──────────────────────────────────────────────────────────────────────────────
# 경로
# ──────────────────────────────────────────────────────────────────────────────
@dataclass
class Route:
    points: List[LatLon]                 # 경로 좌표 (위도, 경도), 출발 → 목적지 순
    api_distance_m: float                # API가 알려 준 전체 거리 [m]
    api_duration_s: float = 0.0          # API가 알려 준 예상 소요 시간 [초] (자동차 기준)
    provider: str = ""
    cumulative_m: List[float] = field(default_factory=list)   # 각 점까지 경로를 따라 잰 거리 [m]

    def __post_init__(self):
        if len(self.points) < 2:
            raise RouteError("경로 좌표가 2개 미만입니다.")
        total = 0.0
        self.cumulative_m = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            total += haversine_m(a, b)
            self.cumulative_m.append(total)

    @property
    def length_m(self) -> float:
        """경로 좌표를 이어 잰 전체 길이 [m]"""
        return self.cumulative_m[-1]

    def point_at(self, along_m: float) -> LatLon:
        """출발점에서 경로를 따라 along_m 떨어진 점"""
        along_m = max(0.0, min(self.length_m, along_m))
        for i in range(1, len(self.points)):
            if self.cumulative_m[i] >= along_m:
                seg = self.cumulative_m[i] - self.cumulative_m[i - 1]
                t = 0.0 if seg <= 0 else (along_m - self.cumulative_m[i - 1]) / seg
                a, b = self.points[i - 1], self.points[i]
                return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        return self.points[-1]


# ──────────────────────────────────────────────────────────────────────────────
# 네이버 클라우드 플랫폼 Maps Directions 5
#   GET {url}?start=경도,위도&goal=경도,위도&option=traoptimal
#   헤더 x-ncp-apigw-api-key-id, x-ncp-apigw-api-key
#   응답 {"code":0, "route":{"traoptimal":[{"summary":{"distance":m,"duration":ms}, "path":[[경도,위도],...]}]}}
# ──────────────────────────────────────────────────────────────────────────────
NAVER_CODE_MESSAGES = {
    1: "출발지와 도착지가 같습니다.",
    2: "출발지 또는 도착지가 도로 주변이 아닙니다.",
    3: "자동차 길찾기 결과를 제공할 수 없습니다.",
    4: "경유지가 도로 주변이 아닙니다.",
    5: "요청 경로가 너무 깁니다.",
}


def build_naver_request(start: LatLon, goal: LatLon, key_id: str, key: str,
                        option: str = "traoptimal", url: str = NAVER_DEFAULT_URL) -> urllib.request.Request:
    if not key_id or not key:
        raise RouteError("네이버 API 키가 없습니다. GOGGLES_NAVER_KEY_ID, GOGGLES_NAVER_KEY 환경변수를 설정하세요.")
    query = urllib.parse.urlencode({
        "start": f"{start[1]:.7f},{start[0]:.7f}",       # 네이버는 경도,위도 순서
        "goal": f"{goal[1]:.7f},{goal[0]:.7f}",
        "option": option,
    })
    return urllib.request.Request(f"{url}?{query}", headers={
        "x-ncp-apigw-api-key-id": key_id,
        "x-ncp-apigw-api-key": key,
    })


def parse_naver_response(payload: dict, option: str = "traoptimal") -> Route:
    code = payload.get("code")
    if code != 0:
        message = payload.get("message") or NAVER_CODE_MESSAGES.get(code, "알 수 없는 오류")
        raise RouteError(f"네이버 길찾기 실패 (code={code}): {message}")
    try:
        best = payload["route"][option][0]
        path = [(float(p[1]), float(p[0])) for p in best["path"]]    # [경도, 위도] → (위도, 경도)
        summary = best["summary"]
        distance = float(summary["distance"])
        duration = float(summary.get("duration", 0)) / 1000.0
    except (KeyError, IndexError, TypeError, ValueError) as exc:
        raise RouteError(f"네이버 길찾기 응답 형식이 예상과 다릅니다: {exc!r}") from exc
    return Route(points=path, api_distance_m=distance, api_duration_s=duration, provider="naver")


def fetch_naver_route(start: LatLon, goal: LatLon, key_id: str, key: str, option: str = "traoptimal",
                      url: str = NAVER_DEFAULT_URL, timeout: float = 5.0,
                      opener: Callable = urllib.request.urlopen) -> Route:
    request = build_naver_request(start, goal, key_id, key, option, url)
    try:
        with opener(request, timeout=timeout) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        detail = ""
        try:
            body = json.loads(exc.read().decode("utf-8"))
            detail = (body.get("error") or {}).get("message") or body.get("message") or ""
        except Exception:
            pass
        hint = " (API 키 또는 Directions 5 이용 신청을 확인하세요)" if exc.code in (401, 403) else ""
        raise RouteError(f"네이버 길찾기 HTTP {exc.code}{hint}: {detail}".rstrip(": ")) from exc
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        raise RouteError(f"네이버 길찾기 서버에 연결하지 못함: {exc}") from exc
    except ValueError as exc:
        raise RouteError("네이버 길찾기 응답이 JSON이 아닙니다.") from exc
    return parse_naver_response(payload, option)


def fetch_route(provider: str, start: LatLon, goal: LatLon, settings) -> Route:
    """설정(config 모듈 또는 같은 이름의 속성을 가진 객체)에 따라 경로를 받음"""
    provider = (provider or "").lower()
    if provider == "naver":
        return fetch_naver_route(start, goal, settings.NAVER_API_KEY_ID, settings.NAVER_API_KEY,
                                 settings.NAVER_ROUTE_OPTION, settings.NAVER_DIRECTIONS_URL,
                                 settings.ROUTE_TIMEOUT_S)
    raise RouteError(f"지원하지 않는 경로 공급자: {provider!r}")


# ──────────────────────────────────────────────────────────────────────────────
# 경로 위 진행 상황
# ──────────────────────────────────────────────────────────────────────────────
@dataclass
class Progress:
    along_m: float          # 출발점에서 경로를 따라 지금 위치(투영점)까지 [m]
    remaining_m: float      # 지금 위치에서 경로를 따라 목적지까지 [m]
    offset_m: float         # 지금 위치와 경로 사이의 거리 [m]
    waypoint: LatLon        # 지금 향해야 할 안내 목표점 (경로 위 lookahead 앞)
    off_route: bool         # 경로 이탈 여부


class RouteTracker:
    """현재 위치를 경로에 투영해 남은 경로 거리와 안내 목표점을 계산"""

    def __init__(self, route: Route, lookahead_m: float = 15.0, off_route_m: float = 30.0,
                 backtrack_m: float = 10.0):
        self.route = route
        self.lookahead_m = lookahead_m
        self.off_route_m = off_route_m
        self.backtrack_m = backtrack_m          # 진행 위치가 이보다 많이 뒤로 가지 않게 (경로가 되돌아오는 곳 대비)
        self.last_along_m = 0.0
        self.lat0 = route.points[0][0]

    def _project(self, pos: LatLon, min_along: float) -> Tuple[float, float]:
        """경로 위 가장 가까운 점 (경로 거리, 떨어진 거리). min_along보다 뒤의 구간은 건너뜀"""
        px, py = _xy(pos, self.lat0)
        best = (math.inf, 0.0)                 # (offset, along)
        pts, cum = self.route.points, self.route.cumulative_m
        for i in range(1, len(pts)):
            if cum[i] < min_along:
                continue
            ax, ay = _xy(pts[i - 1], self.lat0)
            bx, by = _xy(pts[i], self.lat0)
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            t = 0.0 if seg2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
            seg_len = cum[i] - cum[i - 1]
            if seg_len > 0 and cum[i - 1] + seg_len * t < min_along:      # 구간 안에서도 min_along보다 뒤는 제외
                t = (min_along - cum[i - 1]) / seg_len
            offset = math.hypot(px - (ax + dx * t), py - (ay + dy * t))
            along = cum[i - 1] + (cum[i] - cum[i - 1]) * t
            if offset < best[0]:
                best = (offset, along)
        return best

    def update(self, pos: LatLon) -> Progress:
        offset, along = self._project(pos, self.last_along_m - self.backtrack_m)
        if offset > self.off_route_m:                     # 앞쪽에서 못 찾으면 경로 전체에서 다시
            offset, along = self._project(pos, -math.inf)
        off_route = offset > self.off_route_m
        if not off_route:
            self.last_along_m = along
        remaining = max(0.0, self.route.length_m - along)
        waypoint = self.route.point_at(along + self.lookahead_m)
        return Progress(along_m=along, remaining_m=remaining, offset_m=offset,
                        waypoint=waypoint, off_route=off_route)


# ──────────────────────────────────────────────────────────────────────────────
# 길안내 상태 관리 (경로 요청·재요청, MCU로 보낼 안내 목표점 결정)
# ──────────────────────────────────────────────────────────────────────────────
class RouteGuide:
    """
    목적지와 현재 위치를 받아 경로를 유지하고, MCU에 보낼 안내 목표점을 정함.
      guide.set_goal(lat, lon)            목적지가 바뀌면 (기존 경로 버림)
      result = guide.update((lat, lon))   GPS 위치마다 호출 → result.send_target이 있으면 MCU set_target으로 보냄
    경로 요청은 기본적으로 별도 스레드에서 해서 센서 기록 루프를 막지 않음 (테스트에서는 background=False)
    """

    WAYPOINT_RESEND_M = 5.0      # 안내 목표점이 이만큼 이상 움직였을 때만 다시 보냄 (Bridge 호출량 제한)

    @dataclass
    class Result:
        state: str                       # "disabled" | "no_goal" | "fetching" | "error" | "guiding" | "off_route"
        progress: Optional[Progress] = None
        send_target: Optional[LatLon] = None
        message: str = ""

    def __init__(self, fetch: Callable[[LatLon, LatLon], Route], lookahead_m: float = 15.0,
                 off_route_m: float = 30.0, cooldown_s: float = 30.0, clock: Callable[[], float] = time.monotonic,
                 background: bool = True, enabled: bool = True):
        self.fetch = fetch
        self.lookahead_m = lookahead_m
        self.off_route_m = off_route_m
        self.cooldown_s = cooldown_s
        self.clock = clock
        self.background = background
        self.enabled = enabled
        self.lock = threading.Lock()
        self.goal: Optional[LatLon] = None
        self.tracker: Optional[RouteTracker] = None
        self.fetching = False
        self.last_fetch_at = -math.inf
        self.last_error = ""
        self.last_sent: Optional[LatLon] = None
        self._generation = 0             # 목적지가 바뀌면 늦게 도착한 이전 경로를 버리기 위한 번호

    def set_goal(self, lat: float, lon: float) -> None:
        with self.lock:
            self.goal = (lat, lon)
            self.tracker = None
            self.last_sent = None
            self.last_error = ""
            self.last_fetch_at = -math.inf
            self._generation += 1

    def _request(self, start: LatLon) -> None:
        with self.lock:
            if self.fetching or self.goal is None:
                return
            self.fetching = True
            self.last_fetch_at = self.clock()
            goal, generation = self.goal, self._generation

        def run():
            try:
                route = self.fetch(start, goal)
                tracker = RouteTracker(route, self.lookahead_m, self.off_route_m)
                error = ""
            except RouteError as exc:
                tracker, error = None, str(exc)
            except Exception as exc:                       # 예상 못 한 오류도 루프를 멈추지 않게
                tracker, error = None, f"경로 처리 오류: {exc!r}"
            with self.lock:
                self.fetching = False
                if generation != self._generation:          # 그 사이 목적지가 바뀜
                    return
                if tracker is not None:
                    self.tracker, self.last_sent, self.last_error = tracker, None, ""
                else:
                    self.last_error = error

        if self.background:
            threading.Thread(target=run, name="route-fetch", daemon=True).start()
        else:
            run()

    def update(self, pos: Optional[LatLon]) -> "RouteGuide.Result":
        if not self.enabled:
            return self.Result("disabled")
        if self.goal is None:
            return self.Result("no_goal")
        if pos is None:
            return self.Result("fetching" if self.fetching else "error", message="GPS 위치 없음")

        with self.lock:
            tracker, fetching = self.tracker, self.fetching
            cooled = self.clock() - self.last_fetch_at >= self.cooldown_s

        if tracker is None:
            if not fetching and cooled:
                self._request(pos)
                with self.lock:
                    tracker, fetching = self.tracker, self.fetching
            if tracker is None:
                with self.lock:
                    error = self.last_error
                return self.Result("fetching" if fetching else "error", message=error)

        progress = tracker.update(pos)
        if progress.off_route:
            if not fetching and cooled:
                self._request(pos)                 # 새 경로가 오기 전까지는 기존 경로 기준으로 계속 안내
            state = "off_route"
        else:
            state = "guiding"

        send = None
        with self.lock:
            if self.last_sent is None or haversine_m(self.last_sent, progress.waypoint) >= self.WAYPOINT_RESEND_M:
                send = progress.waypoint
                self.last_sent = send
        return self.Result(state, progress, send)


def make_guide(settings, clock: Callable[[], float] = time.monotonic, background: bool = True) -> RouteGuide:
    """config 설정으로 RouteGuide 생성 (ROUTE_PROVIDER가 "none"이면 꺼진 상태)"""
    provider = getattr(settings, "ROUTE_PROVIDER", "none")
    return RouteGuide(
        fetch=lambda start, goal: fetch_route(provider, start, goal, settings),
        lookahead_m=settings.ROUTE_LOOKAHEAD_M, off_route_m=settings.ROUTE_OFF_ROUTE_M,
        cooldown_s=settings.ROUTE_REROUTE_COOLDOWN_S, clock=clock, background=background,
        enabled=provider not in ("", "none"))
