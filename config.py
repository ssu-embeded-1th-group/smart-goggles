"""
config.py - Smart Goggles 설정 파일

Arduino UNO Q Smart Goggles 시스템의 전역 설정값을 관리합니다.
하드웨어 연결 및 팀 규격 미확정 항목은 이곳에서 손쉽게 변경할 수 있습니다.
"""

import os

# ==============================================================================
# 1. 파일 및 주기 설정
# ==============================================================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# 팀 표준 CSV 파일 경로
CSV_FILE = os.environ.get("GOGGLES_CSV_FILE", os.path.join(BASE_DIR, "team.csv"))

# 센서 수집 및 메인 루프 주기 (초)
LOOP_INTERVAL = float(os.environ.get("GOGGLES_INTERVAL", 0.5))

# Wi-Fi 서비스(wifi/goggles_wifi.py)가 남기는 상태 파일. 보드에서는 앱 폴더의 run/ (컨테이너의 /app/run)
WIFI_STATE_FILE = os.environ.get(
    "GOGGLES_WIFI_STATE", os.path.join(os.path.dirname(BASE_DIR), "run", "wifi_state.json"))
WIFI_REQUEST_FILE = os.path.join(os.path.dirname(WIFI_STATE_FILE), "wifi_request")   # 터치로 설정 모드 요청
RUN_DIR = os.path.dirname(WIFI_STATE_FILE)            # 실행 중 상태 파일 (목적지 등). 저장소에 올리지 않음

# 관리 화면 (web_admin.py). 보드 app.yaml의 ports에도 같은 번호가 있어야 휴대폰에서 열림
# 80이면 주소에 포트를 붙이지 않아도 됨 (http://<고글 IP>). 앱 컨테이너는 root가 아니어도 80을 열 수 있음
ADMIN_PORT = int(os.environ.get("GOGGLES_ADMIN_PORT", 80))
ADMIN_QR_SHOW_S = 30                                   # 메뉴 ADMIN QR: OLED에 접속 QR을 보여 주는 시간
UI_INTERVAL = 0.1                                      # 터치·메뉴·OLED 덧씌움 화면 처리 주기 [초]

# 로그 디렉터리 및 파일
LOG_DIR = os.path.join(BASE_DIR, "logs")
LOG_FILE = os.path.join(LOG_DIR, "smart_goggles.log")

# ==============================================================================
# 2. 목표 위치 (Target GPS) 설정
# ==============================================================================
# 기본 목표 좌표 (미설정 시 기본값: 숭실대학교 정보과학관 예시)
# 사용 목적에 맞게 변경하거나 환경변수로 주입 가능
TARGET_LATITUDE = float(os.environ.get("GOGGLES_TARGET_LAT", 37.4963))
TARGET_LONGITUDE = float(os.environ.get("GOGGLES_TARGET_LON", 126.9572))

# ==============================================================================
# 2-1. 경로 안내 (지도 API) 설정
# ==============================================================================
# "none"이면 지금처럼 목적지까지 직선 거리·방위로 안내합니다.
# "tmap"이면 TMAP 보행자 경로안내 API(SK open API)로 도보 경로를 받아 경로 거리로 안내합니다.
# API 키(appKey)는 코드나 저장소에 넣지 말고 환경변수로만 주입하세요.
# appKey 찾는 순서: 환경변수 GOGGLES_TMAP_APP_KEY → 보드 run/tmap_app_key → 이 폴더의 tmap_app_key
#   tmap_app_key 파일은 키 한 줄만 적은 텍스트 파일이며 .gitignore에 있어 저장소에 올라가지 않음
#   (PC: 레포 폴더에 두면 route_probe·deploy.sh가 씀 / 보드: deploy.sh가 run/에 복사)
TMAP_KEY_FILE_NAME = "tmap_app_key"


def _read_tmap_key() -> str:
    key = os.environ.get("GOGGLES_TMAP_APP_KEY", "").strip()
    if key:
        return key
    for folder in (RUN_DIR, BASE_DIR):
        try:
            with open(os.path.join(folder, TMAP_KEY_FILE_NAME), encoding="utf-8") as f:
                key = f.read().strip()
        except OSError:
            continue
        if key:
            return key
    return ""


TMAP_APP_KEY = _read_tmap_key()
# 키가 있으면 TMAP 경로 안내를 기본으로 켬. 끄려면 GOGGLES_ROUTE_PROVIDER=none
ROUTE_PROVIDER = os.environ.get("GOGGLES_ROUTE_PROVIDER", "tmap" if TMAP_APP_KEY else "none").strip().lower()
TMAP_PEDESTRIAN_URL = os.environ.get(
    "GOGGLES_TMAP_URL", "https://apis.openapi.sk.com/tmap/routes/pedestrian?version=1")
# 0 추천, 4 추천+대로우선, 10 최단, 30 최단거리+계단제외
TMAP_SEARCH_OPTION = os.environ.get("GOGGLES_TMAP_SEARCH_OPTION", "0")
ROUTE_TIMEOUT_S = 5.0            # 경로 요청 제한 시간 [초]
ROUTE_LOOKAHEAD_M = 15.0         # 경로 위에서 이만큼 앞의 점을 MCU 안내 목표로 보냄 [m]
ROUTE_OFF_ROUTE_M = 30.0         # 경로에서 이보다 멀어지면 이탈로 보고 경로를 다시 요청 [m]
ROUTE_REROUTE_COOLDOWN_S = 30.0  # 경로 재요청 최소 간격 [초] (API 호출량 제한)

# ==============================================================================
# 3. GPS 수신 방식 설정 [미확정 사항 대응]
# ==============================================================================
# 지원 모드:
#   - "bridge": MCU 스케치에서 Bridge.call("read_gps")를 통해 전달받는 방식
#   - "serial": Linux의 USB/UART 시리얼 포트에서 직접 NMEA 문장을 수신하는 방식
#   - "mock":   하드웨어 미연결 시 테스트/시뮬레이션용 좌표를 사용하는 방식
#   - "none":   GPS 비활성화
GPS_SOURCE = os.environ.get("GOGGLES_GPS_SOURCE", "bridge")

# Linux Serial 모드 사용 시 설정
GPS_SERIAL_PORT = os.environ.get("GOGGLES_GPS_PORT", "/dev/ttyACM0")
GPS_SERIAL_BAUD = int(os.environ.get("GOGGLES_GPS_BAUD", 9600))

# Mock 모드 사용 시 반환할 시뮬레이션 위치 (lat, lon)
MOCK_GPS_LATITUDE = 37.4950
MOCK_GPS_LONGITUDE = 126.9550

# ==============================================================================
# 4. MCU 기준 방향 (Heading) 및 자이로 설정
# ==============================================================================
# 초기 방위각 (도, 0.0 ~ 359.9):
# MPU-6050은 지자기 센서(나침반)가 없어 절대 방위각을 스스로 알 수 없습니다.
# MPU-9250 나침반을 보정했거나(compass_calibration.py) GPS 위치가 잡힌 상태로 걸으면
# MCU가 스스로 방향을 잡으므로 이 값은 필요 없습니다.
# MCU에 기준이 없을 때에만 set_heading으로 이 값을 한 번 전달합니다.
# 실제 현재 바라보는 진북 기준 시계방향 각도(0 이상 360 미만)를 입력하세요.
# None이고 MCU에도 기준이 없으면 status=waiting_heading으로 설정 필요를 표시합니다.
INITIAL_HEADING = None
if os.environ.get("GOGGLES_INITIAL_HEADING"):
    try:
        INITIAL_HEADING = float(os.environ.get("GOGGLES_INITIAL_HEADING"))
    except ValueError as e:
        raise ValueError("GOGGLES_INITIAL_HEADING에는 실제 시작 방위각을 숫자로 입력하세요.") from e

# Z축 자이로 바이어스 (오프셋 보정값, deg/s)
# 호환용으로만 남김: MCU가 정지 구간에서 자이로 영점을 직접 측정하므로 전달하지 않습니다.
GYRO_Z_BIAS = float(os.environ.get("GOGGLES_GYRO_Z_BIAS", 0.0))

# 부팅 시작 시 정지 상태 캘리브레이션 수행 여부 (초기 정지 상태 유지 필요)
AUTO_CALIBRATE_GYRO = os.environ.get("GOGGLES_AUTO_CALIBRATE", "False").lower() in ("true", "1", "yes")
CALIBRATION_SAMPLES = 50

# ==============================================================================
# 5. CSV 컬럼 규격 [표준 team.csv 포맷]
# ==============================================================================
# 필수 6개 컬럼 + IMU 센서 및 실행 상태 포함 하위 호환 표준 포맷
CSV_HEADERS = [
    "timestamp",
    "interval_s",
    "status",
    "latitude",
    "longitude",
    "target_bearing",
    "heading",
    "angle_error",
    "ax",
    "ay",
    "az",
    "gx",
    "gy",
    "gz",
    "temp",
    "pitch",
    "error"
]
