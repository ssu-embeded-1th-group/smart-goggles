#!/usr/bin/env python3
"""
server.py - Smart Goggles 실시간 위치·방향 디버깅 지도 (임시 도구, PC에서 실행)

  python3 diagnostics/live_map/server.py            # USB(adb)로 연결된 UNO Q에서 받아옴
  python3 diagnostics/live_map/server.py --demo     # 보드 없이 가짜 데이터로 화면 확인
  → 브라우저에서 http://127.0.0.1:8765

동작
  · adb로 앱 컨테이너 안에 live_stream.py를 띄워 0.5초마다 read_nav / read_gps_status /
    read_compass / read_pitch 값을 받음 (보드 앱·펌웨어는 바꾸지 않음)
  · 끊기면 3초 뒤 자동으로 다시 연결
  · 표준 라이브러리만 사용. 지도 타일은 브라우저가 OpenStreetMap에서 직접 받음

API
  GET /                 지도 화면
  GET /api/state        최신 값 + 연결 상태 (JSON)
  GET /api/track        기록된 경로 (JSON)
  GET /api/track.csv    기록된 경로 (CSV 다운로드)
  POST /api/clear       경로 지우기
"""

import argparse
import collections
import csv
import io
import json
import math
import os
import random
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)

import config        # noqa: E402  (목적지 좌표)
import navigation    # noqa: E402  (read_gps_status 파서 재사용)

NAV_FIELDS = ("ms", "state", "turn", "error", "heading", "bearing", "distance", "lat", "lon", "sats", "mock", "cal")
TRACK_MAX = 7200     # 0.5초 간격이면 1시간


def to_number(text):
    if text in ("", None):
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    return int(value) if value.is_integer() and "." not in str(text) else value


def parse_nav(raw):
    parts = str(raw).split(",")
    if len(parts) != len(NAV_FIELDS):
        return None
    nav = {key: (part if key == "state" else to_number(part)) for key, part in zip(NAV_FIELDS, parts)}
    nav["mock"] = bool(nav["mock"])
    nav["cal"] = bool(nav["cal"])
    return nav


def parse_compass(raw):
    parts = str(raw).split(",")
    if len(parts) != 3:
        return None
    return {"magnetic": to_number(parts[0]), "true": to_number(parts[1]), "calibrated": parts[2] == "1"}


class LiveState:
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.updated = 0.0
        self.connected = False
        self.message = "연결 준비 중"
        self.track = collections.deque(maxlen=TRACK_MAX)

    def push(self, raw):
        nav = parse_nav(raw.get("nav"))
        gps = navigation.parse_gps_status(raw.get("gps"))
        sample = {
            "t": raw.get("t", time.time()),
            "nav": nav,
            "gps": gps,
            "compass": parse_compass(raw.get("compass")),
            "pitch": to_number(str(raw.get("pitch"))),
            "raw": {k: raw.get(k) for k in ("nav", "gps", "compass")},
        }
        with self.lock:
            self.latest = sample
            self.updated = time.time()
            self.connected = True
            self.message = "수신 중"
            if nav and nav["lat"] is not None and nav["lon"] is not None:
                self.track.append({
                    "t": sample["t"], "lat": nav["lat"], "lon": nav["lon"],
                    "heading": nav["heading"], "state": nav["state"], "mock": nav["mock"],
                    "link": gps["link"] if gps else None,
                    "sats": gps["sats_used"] if gps else nav["sats"],
                    "hdop": gps["hdop"] if gps else None,
                    "cn0": gps["best_cn0"] if gps else None,
                })

    def set_status(self, connected, message):
        with self.lock:
            self.connected = connected
            self.message = message

    def snapshot(self):
        with self.lock:
            return {
                "connected": self.connected and time.time() - self.updated < 5,
                "message": self.message,
                "age_s": (time.time() - self.updated) if self.updated else None,
                "sample": self.latest,
                "target": {"lat": config.TARGET_LATITUDE, "lon": config.TARGET_LONGITUDE},
                "track_points": len(self.track),
            }

    def track_list(self):
        with self.lock:
            return list(self.track)

    def clear(self):
        with self.lock:
            self.track.clear()


STATE = LiveState()


# ── 데이터 소스 ──────────────────────────────────────
def adb_reader(container, interval):
    stream_src = os.path.join(HERE, "live_stream.py")
    while True:
        try:
            subprocess.run(["adb", "push", stream_src, "/tmp/live_stream.py"], check=True, capture_output=True, timeout=20)
            subprocess.run(["adb", "shell", f"docker cp /tmp/live_stream.py {container}:/tmp/live_stream.py"],
                           check=True, capture_output=True, timeout=20)
            STATE.set_status(False, "보드에 연결 중")
            proc = subprocess.Popen(
                ["adb", "shell", f"docker exec {container} python -u /tmp/live_stream.py {interval}"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
            )
            for line in proc.stdout:
                line = line.strip()
                if line.startswith("{"):
                    try:
                        STATE.push(json.loads(line))
                    except json.JSONDecodeError:
                        pass
            proc.wait()
            STATE.set_status(False, f"스트림 종료 (코드 {proc.returncode}), 3초 뒤 다시 연결")
        except FileNotFoundError:
            STATE.set_status(False, "adb를 찾을 수 없음 (brew install android-platform-tools)")
        except subprocess.CalledProcessError as exc:
            detail = (exc.stderr or b"").decode(errors="replace").strip()[:200]
            STATE.set_status(False, f"adb 실패: {detail or exc}. USB 연결과 앱 실행 상태를 확인하세요")
        except subprocess.TimeoutExpired:
            STATE.set_status(False, "adb 응답 없음")
        time.sleep(3)


def demo_reader(interval):
    """보드 없이 화면을 확인하기 위한 가짜 데이터 (가상 GPS 시작 좌표 주변을 걸어 다님)"""
    lat, lon = config.MOCK_GPS_LATITUDE, config.MOCK_GPS_LONGITUDE
    heading = 40.0
    start = time.time()
    rx = 0
    while True:
        t = time.time()
        phase = (t - start) % 120
        heading = (heading + random.uniform(-6, 6)) % 360
        link = "NO_FIX" if 60 <= phase < 70 else ("WEAK_FIX" if 70 <= phase < 75 else "FIX")
        if link != "NO_FIX":
            step = 1.4 * interval
            lat += step * math.cos(math.radians(heading)) / 111320
            lon += step * math.sin(math.radians(heading)) / (111320 * math.cos(math.radians(lat)))
        noisy_lat = lat + random.gauss(0, 2.0) / 111320
        noisy_lon = lon + random.gauss(0, 2.0) / 88900
        bearing = navigation.calculate_target_bearing(noisy_lat, noisy_lon, config.TARGET_LATITUDE, config.TARGET_LONGITUDE) or 0.0
        rx += int(450 * interval)
        sats, hdop = (12, 0.9) if link == "FIX" else ((3, 6.2) if link == "WEAK_FIX" else (0, 99.99))
        has_pos = link == "FIX"
        nav = ",".join(str(v) for v in [
            int((t - start) * 1000), "GUIDE" if has_pos else "NO_FIX", 1 if has_pos else 0,
            f"{(bearing - heading + 540) % 360 - 180:.1f}" if has_pos else "", f"{heading:.1f}",
            f"{bearing:.1f}" if has_pos else "", "250.0" if has_pos else "",
            f"{noisy_lat:.6f}" if has_pos else "", f"{noisy_lon:.6f}" if has_pos else "", sats, 0, 1])
        gps = f"{link},REAL,9600,{rx},{rx // 70},0,0,{1 if link != 'NO_FIX' else 0},{sats},18,41,{hdop},500,120000,0"
        STATE.push({"t": t, "nav": nav, "gps": gps, "compass": f"{heading:.1f},,0", "pitch": 3.0})
        time.sleep(interval)


# ── HTTP ─────────────────────────────────────────────
class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):  # 접속 로그는 생략
        pass

    def send_body(self, status, body, content_type, extra_headers=None):
        data = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for key, value in (extra_headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                self.send_body(200, f.read(), "text/html; charset=utf-8")
        elif path == "/api/state":
            self.send_body(200, json.dumps(STATE.snapshot()), "application/json")
        elif path == "/api/track":
            self.send_body(200, json.dumps(STATE.track_list()), "application/json")
        elif path == "/api/track.csv":
            out = io.StringIO()
            fields = ["t", "lat", "lon", "heading", "state", "link", "sats", "hdop", "cn0", "mock"]
            writer = csv.DictWriter(out, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            for row in STATE.track_list():
                writer.writerow(row)
            name = time.strftime("goggles_track_%Y%m%d_%H%M%S.csv")
            self.send_body(200, out.getvalue(), "text/csv; charset=utf-8",
                           {"Content-Disposition": f'attachment; filename="{name}"'})
        else:
            self.send_body(404, "not found", "text/plain")

    def do_POST(self):
        if self.path == "/api/clear":
            STATE.clear()
            self.send_body(200, "{}", "application/json")
        else:
            self.send_body(404, "not found", "text/plain")


def main():
    parser = argparse.ArgumentParser(description="Smart Goggles 실시간 디버깅 지도")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--host", default="127.0.0.1", help="같은 Wi-Fi의 휴대폰에서 보려면 0.0.0.0")
    parser.add_argument("--interval", type=float, default=0.5, help="갱신 주기 [초]")
    parser.add_argument("--container", default=os.environ.get("GOGGLES_CONTAINER", "smart-goggles-main-1"))
    parser.add_argument("--demo", action="store_true", help="보드 없이 가짜 데이터로 실행")
    args = parser.parse_args()

    target = (lambda: demo_reader(args.interval)) if args.demo else (lambda: adb_reader(args.container, args.interval))
    threading.Thread(target=target, daemon=True).start()

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Smart Goggles 디버깅 지도: http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.port}"
          f"  ({'데모 데이터' if args.demo else 'adb → ' + args.container})  Ctrl+C로 종료")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
