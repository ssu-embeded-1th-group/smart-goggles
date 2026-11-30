"""
live_stream.py - UNO Q 앱 컨테이너 안에서 실행. Bridge 값을 JSON 한 줄씩 stdout으로 내보냄.
server.py가 adb로 자동 실행하므로 직접 실행할 일은 없음.

출력 예: {"t": 1764484000.12, "nav": "...", "gps": "...", "compass": "...", "pitch": 3.1}
"""

import json
import sys
import time

from arduino.app_utils import Bridge

INTERVAL_S = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5


def call(name):
    try:
        return Bridge.call(name)
    except Exception as exc:  # 한 항목이 실패해도 나머지는 계속 보냄
        return f"ERR {exc}"


while True:
    started = time.time()
    sample = {
        "t": started,
        "nav": call("read_nav"),
        "gps": call("read_gps_status"),
        "compass": call("read_compass"),
        "pitch": call("read_pitch"),
    }
    sys.stdout.write(json.dumps(sample) + "\n")
    sys.stdout.flush()
    time.sleep(max(0.0, INTERVAL_S - (time.time() - started)))
