"""
web_admin.py - 스마트 고글 관리 화면 (앱 컨테이너 안에서 main.py가 실행, 포트 80)

접속
  · 고글을 두 번 톡톡 → OLED에 관리 화면 QR (일회용 페어링 코드, 2분 유효)
  · 휴대폰으로 찍으면 http://<고글 IP>/p/<코드> → 세션 쿠키 발급 → 관리 화면
  · 설정 모드(설정용 Wi-Fi)에 붙어 있을 때도 http://10.42.0.1 로 열림

기능
  · 실시간 지도: 위치·방향·경로, GPS 링크·위성·HDOP, 나침반, Wi-Fi 상태
  · 목적지 설정: 지도를 탭하거나 좌표 입력 → MCU set_target, 파일에 저장해 재시작 뒤에도 유지
  · 데모 코스: 목적지를 이름 붙여 저장 → 고글 메뉴(COURSES)나 관리 화면에서 골라 바로 안내
  · Wi-Fi 설정 모드 시작

보안
  · 모든 API는 세션 쿠키 필요 (HttpOnly, SameSite=Strict, 12시간)
  · 상태를 바꾸는 요청은 POST + Content-Type: application/json만 받음 (다른 사이트의 폼 제출 차단)
  · 페어링 코드는 한 번만 쓸 수 있고 2분 뒤 만료

표준 라이브러리만 사용합니다. 지도 타일(OpenStreetMap)은 휴대폰 브라우저가 직접 받습니다.
"""

import collections
import hmac
import json
import logging
import math
import os
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, List, Optional, Tuple

import navigation

logger = logging.getLogger("SmartGoggles")

HERE = os.path.dirname(os.path.abspath(__file__))
PAIRING_TTL_S = 120
MAX_COURSES = 12
MAX_COURSE_NAME = 30
SESSION_TTL_S = 12 * 3600
MAX_SESSIONS = 20
POLL_S = 1.0
TRACK_MAX = 3600                  # 1초 간격이면 1시간
NAV_FIELDS = ("ms", "state", "turn", "error", "heading", "bearing", "distance", "lat", "lon", "sats", "mock", "cal")
CODE_ALPHABET = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"     # 헷갈리는 글자(I, O, 0, 1) 제외


def _number(text: str) -> Optional[float]:
    try:
        value = float(text)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def parse_nav(raw: Any) -> Optional[Dict[str, Any]]:
    parts = str(raw).split(",")
    if len(parts) != len(NAV_FIELDS):
        return None
    nav: Dict[str, Any] = {}
    for key, part in zip(NAV_FIELDS, parts):
        nav[key] = part if key == "state" else _number(part)
    nav["mock"] = nav["mock"] == 1
    nav["cal"] = nav["cal"] == 1
    return nav


def parse_compass(raw: Any) -> Optional[Dict[str, Any]]:
    parts = str(raw).split(",")
    if len(parts) != 3:
        return None
    return {"magnetic": _number(parts[0]), "true": _number(parts[1]), "calibrated": parts[2] == "1"}


class TargetStore:
    """목적지를 파일에 저장하고, 앱이 시작할 때 MCU에 다시 보냄"""

    def __init__(self, path: str, default: Tuple[float, float]):
        self.path = path
        self.default = default
        self.lock = threading.Lock()
        self.pending = os.path.exists(path)          # 저장된 목적지가 있으면 MCU에 보내야 함

    def load(self) -> Tuple[float, float]:
        try:
            with open(self.path, encoding="utf-8") as f:
                data = json.load(f)
            lat, lon = float(data["lat"]), float(data["lon"])
            if navigation.validate_gps_coordinates(lat, lon):
                return lat, lon
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return self.default

    def save(self, lat: float, lon: float) -> None:
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"lat": lat, "lon": lon, "updated": time.time()}, f)
        os.replace(tmp, self.path)


class CourseStore:
    """데모 코스 (이름 + 좌표) 목록을 파일에 저장"""

    def __init__(self, path: str):
        self.path = path
        self.lock = threading.Lock()

    def load(self) -> List[Dict[str, Any]]:
        try:
            with open(self.path, encoding="utf-8") as f:
                data = json.load(f)
            return [c for c in data if isinstance(c, dict) and navigation.validate_gps_coordinates(c.get("lat"), c.get("lon"))]
        except (OSError, ValueError, TypeError):
            return []

    def _save(self, courses: List[Dict[str, Any]]) -> None:
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(courses, f, ensure_ascii=False)
        os.replace(tmp, self.path)

    def add(self, name: str, lat: float, lon: float) -> Tuple[bool, str]:
        name = " ".join(str(name).split())[:MAX_COURSE_NAME]
        if not name:
            return False, "코스 이름을 입력하세요."
        if not navigation.validate_gps_coordinates(lat, lon) or not (math.isfinite(lat) and math.isfinite(lon)):
            return False, "좌표 범위가 올바르지 않습니다."
        with self.lock:
            courses = self.load()
            if len(courses) >= MAX_COURSES:
                return False, f"코스는 {MAX_COURSES}개까지 저장할 수 있습니다."
            courses.append({"name": name, "lat": lat, "lon": lon})
            self._save(courses)
        return True, ""

    def delete(self, index: int) -> bool:
        with self.lock:
            courses = self.load()
            if not 0 <= index < len(courses):
                return False
            courses.pop(index)
            self._save(courses)
        return True


class WebAdmin:
    def __init__(self, bridge: Any, controller: Any, run_dir: str, port: int,
                 default_target: Tuple[float, float], wifi_state_path: str, wifi_request_path: str,
                 clock: Callable[[], float] = time.time):
        self.bridge = bridge
        self.controller = controller
        self.port = port
        self.clock = clock
        self.wifi_state_path = wifi_state_path
        self.wifi_request_path = wifi_request_path
        self.targets = TargetStore(os.path.join(run_dir, "target.json"), default_target)
        self.courses = CourseStore(os.path.join(run_dir, "courses.json"))
        self.target = self.targets.load()
        self.lock = threading.Lock()
        self.pairing: Dict[str, float] = {}          # 코드 → 만료 시각
        self.sessions: Dict[str, float] = {}         # 세션 → 만료 시각
        self.latest: Dict[str, Any] = {}
        self.track: collections.deque = collections.deque(maxlen=TRACK_MAX)
        self.server: Optional[ThreadingHTTPServer] = None
        self._target_retry_at = 0.0

    # ── 페어링·세션 ──
    def new_pairing_code(self) -> str:
        code = "".join(secrets.choice(CODE_ALPHABET) for _ in range(8))
        now = self.clock()
        with self.lock:
            self.pairing = {c: exp for c, exp in self.pairing.items() if exp > now}
            self.pairing[code] = now + PAIRING_TTL_S
        return code

    def base_url(self, host_ip: str) -> str:
        return f"http://{host_ip}" if self.port == 80 else f"http://{host_ip}:{self.port}"

    def pairing_url(self, host_ip: str) -> str:
        return f"{self.base_url(host_ip)}/p/{self.new_pairing_code()}"

    def redeem(self, code: str) -> Optional[str]:
        """페어링 코드 → 새 세션 (한 번만 쓸 수 있음)"""
        now = self.clock()
        with self.lock:
            match = next((c for c in self.pairing if hmac.compare_digest(c, code.upper())), None)
            if match is None or self.pairing.pop(match) < now:
                return None
            self.sessions = {s: exp for s, exp in self.sessions.items() if exp > now}
            if len(self.sessions) >= MAX_SESSIONS:
                oldest = min(self.sessions, key=self.sessions.get)
                del self.sessions[oldest]
            session = secrets.token_hex(32)
            self.sessions[session] = now + SESSION_TTL_S
            return session

    def session_valid(self, session: Optional[str]) -> bool:
        if not session:
            return False
        now = self.clock()
        with self.lock:
            for s, exp in self.sessions.items():
                if hmac.compare_digest(s, session):
                    return exp > now
        return False

    # ── 목적지 ──
    def set_target(self, lat: float, lon: float) -> Tuple[bool, str]:
        if not navigation.validate_gps_coordinates(lat, lon) or not (math.isfinite(lat) and math.isfinite(lon)):
            return False, "좌표 범위가 올바르지 않습니다."
        if self.bridge.call("set_target", float(lat), float(lon)) is not True:
            return False, "고글(MCU)이 목적지를 받지 않았습니다."
        self.targets.save(lat, lon)
        self.target = (lat, lon)
        self.controller.target_lat, self.controller.target_lon = lat, lon     # CSV의 목표 방위각도 같은 목적지로
        self.targets.pending = False
        logger.info("목적지 변경: %.6f, %.6f", lat, lon)
        return True, ""

    def go_course(self, index: int) -> Tuple[bool, str]:
        courses = self.courses.load()
        if not 0 <= index < len(courses):
            return False, "없는 코스입니다."
        course = courses[index]
        ok, error = self.set_target(float(course["lat"]), float(course["lon"]))
        if ok:
            logger.info("데모 코스 선택: %s", course["name"])
        return ok, error

    def apply_saved_target(self) -> None:
        """시작할 때 저장된 목적지를 MCU에 보냄 (MCU가 아직 준비 안 됐으면 5초 뒤 다시)"""
        if not self.targets.pending or self.clock() < self._target_retry_at:
            return
        lat, lon = self.target
        try:
            ok, _ = self.set_target(lat, lon)
        except Exception as exc:
            ok = False
            logger.debug("저장된 목적지 적용 실패: %s", exc)
        if not ok:
            self._target_retry_at = self.clock() + 5

    # ── 상태 수집 (1초마다, 별도 스레드) ──
    def read_wifi(self) -> Dict[str, Any]:
        try:
            with open(self.wifi_state_path, encoding="utf-8") as f:
                state = json.load(f)
        except (OSError, ValueError):
            return {"mode": "unknown"}
        return {k: state.get(k, "") for k in ("mode", "ssid", "ip", "message", "target_ssid")}

    def poll_once(self) -> None:
        def call(name):
            try:
                return self.bridge.call(name)
            except Exception as exc:
                return f"ERR {exc}"
        nav = parse_nav(call("read_nav"))
        sample = {
            "t": self.clock(),
            "nav": nav,
            "gps": navigation.parse_gps_status(call("read_gps_status")),
            "compass": parse_compass(call("read_compass")),
            "wifi": self.read_wifi(),
            "target": {"lat": self.target[0], "lon": self.target[1]},
        }
        with self.lock:
            self.latest = sample
            if nav and nav["lat"] is not None and nav["lon"] is not None:
                self.track.append({"t": sample["t"], "lat": nav["lat"], "lon": nav["lon"],
                                   "link": sample["gps"]["link"] if sample["gps"] else None})

    def _poll_loop(self) -> None:
        while True:
            try:
                self.poll_once()
            except Exception as exc:
                logger.debug("관리 화면 상태 수집 실패: %s", exc)
            time.sleep(POLL_S)

    def request_wifi_setup(self) -> None:
        os.makedirs(os.path.dirname(self.wifi_request_path), exist_ok=True)
        with open(self.wifi_request_path, "w", encoding="utf-8") as f:
            f.write("setup")

    # ── 실행 ──
    def start(self) -> None:
        self.server = ThreadingHTTPServer(("0.0.0.0", self.port), make_handler(self))
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, name="web-admin", daemon=True).start()
        threading.Thread(target=self._poll_loop, name="web-admin-poll", daemon=True).start()
        logger.info("관리 화면 대기: 포트 %d (두 번 톡톡하면 OLED에 접속 QR)", self.port)


def make_handler(admin: WebAdmin):
    with open(os.path.join(HERE, "web_admin.html"), "rb") as f:
        page = f.read()

    class Handler(BaseHTTPRequestHandler):
        server_version = "SmartGogglesAdmin/1.0"

        def log_message(self, fmt, *args):
            pass

        def send(self, code: int, body: Any, content_type: str = "application/json",
                 headers: Optional[Dict[str, str]] = None) -> None:
            data = body if isinstance(body, bytes) else (
                json.dumps(body, ensure_ascii=False).encode("utf-8") if content_type == "application/json"
                else str(body).encode("utf-8"))
            self.send_response(code)
            self.send_header("Content-Type", content_type + ("; charset=utf-8" if "json" in content_type or "text" in content_type else ""))
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def session(self) -> Optional[str]:
            for part in self.headers.get("Cookie", "").split(";"):
                name, _, value = part.strip().partition("=")
                if name == "sg_session":
                    return value
            return None

        def authed(self) -> bool:
            return admin.session_valid(self.session())

        def do_GET(self):
            path = self.path.split("?")[0]
            if path.startswith("/p/"):                    # QR로 들어온 페어링 링크
                session = admin.redeem(path[3:])
                if session is None:
                    self.send(403, "이 접속 코드는 만료됐거나 이미 사용됐습니다. 고글을 두 번 톡톡해 새 QR을 찍어 주세요.",
                              "text/plain")
                    return
                cookie = f"sg_session={session}; Path=/; Max-Age={SESSION_TTL_S}; HttpOnly; SameSite=Strict"
                self.send(303, b"", "text/plain", {"Location": "/", "Set-Cookie": cookie})
                return
            if path in ("/", "/index.html"):
                self.send(200, page, "text/html")
                return
            if not self.authed():
                self.send(401, {"error": "로그인 필요: 고글을 두 번 톡톡해 QR을 찍어 주세요."})
                return
            if path == "/api/state":
                with admin.lock:
                    latest = dict(admin.latest)
                self.send(200, latest)
            elif path == "/api/courses":
                self.send(200, admin.courses.load())
            elif path == "/api/track":
                with admin.lock:
                    track = list(admin.track)
                self.send(200, track)
            else:
                self.send(404, {"error": "없는 주소"})

        def do_POST(self):
            if not self.authed():
                self.send(401, {"error": "로그인 필요"})
                return
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                self.send(415, {"error": "JSON만 받습니다"})
                return
            length = min(int(self.headers.get("Content-Length", "0") or 0), 4096)
            try:
                body = json.loads(self.rfile.read(length) or b"{}")
            except ValueError:
                self.send(400, {"error": "JSON 형식 오류"})
                return
            if self.path == "/api/target":
                try:
                    lat, lon = float(body["lat"]), float(body["lon"])
                except (KeyError, TypeError, ValueError):
                    self.send(400, {"error": "lat, lon이 필요합니다"})
                    return
                try:
                    ok, error = admin.set_target(lat, lon)
                except Exception as exc:
                    ok, error = False, f"고글과 통신 실패: {exc}"
                self.send(200 if ok else 400, {"ok": ok, "error": error, "target": {"lat": lat, "lon": lon}})
            elif self.path == "/api/courses":
                try:
                    ok, error = admin.courses.add(str(body.get("name", "")), float(body["lat"]), float(body["lon"]))
                except (KeyError, TypeError, ValueError):
                    ok, error = False, "name, lat, lon이 필요합니다"
                self.send(200 if ok else 400, {"ok": ok, "error": error, "courses": admin.courses.load()})
            elif self.path in ("/api/courses/delete", "/api/courses/go"):
                try:
                    index = int(body["index"])
                except (KeyError, TypeError, ValueError):
                    self.send(400, {"error": "index가 필요합니다"})
                    return
                if self.path.endswith("delete"):
                    ok, error = admin.courses.delete(index), "없는 코스입니다."
                else:
                    try:
                        ok, error = admin.go_course(index)
                    except Exception as exc:
                        ok, error = False, f"고글과 통신 실패: {exc}"
                self.send(200 if ok else 400, {"ok": ok, "error": "" if ok else error, "courses": admin.courses.load()})
            elif self.path == "/api/wifi/setup":
                admin.request_wifi_setup()
                self.send(200, {"ok": True})
            else:
                self.send(404, {"error": "없는 주소"})

    return Handler
