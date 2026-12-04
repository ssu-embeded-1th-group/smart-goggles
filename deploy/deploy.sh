#!/usr/bin/env bash
# deploy.sh - PC(USB 연결)에서 UNO Q로 스마트 고글 앱 전체를 배포하고 다시 시작
#   사용법: deploy/deploy.sh            펌웨어 + Python + Wi-Fi 서비스 + app.yaml
#           deploy/deploy.sh --no-wifi  Wi-Fi 서비스는 건드리지 않음
#   보드의 run/(목적지·Wi-Fi 상태), compass_calibration.json, team.csv, logs/는 건드리지 않음
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APP="/home/arduino/ArduinoApps/smart-goggles"
SKETCH_FILES=(sketch/sketch.ino sketch/sketch.yaml sketch/compass_math.h sketch/gps_nmea.h sketch/touch_input.h sketch/oled_font_ko.h)
PY_FILES=(main.py config.py navigation.py bridge_interface.py compass_calibration.py route_guidance.py
          wifi_display.py touch_menu.py oled_canvas.py oled_screens.py web_admin.py web_admin.html qrcodegen.py)
WITH_WIFI=1
[ "${1:-}" = "--no-wifi" ] && WITH_WIFI=0

adb get-state >/dev/null 2>&1 || { echo "UNO Q가 adb로 연결되어 있지 않습니다." >&2; exit 2; }
cd "$ROOT"
[ -f sketch/imu_calibration.h ] && SKETCH_FILES+=(sketch/imu_calibration.h)

echo "▶ 파일 복사"
adb shell "mkdir -p $APP/sketch $APP/python $APP/run"
for f in "${SKETCH_FILES[@]}"; do [ -f "$f" ] && adb push "$f" "$APP/sketch/" >/dev/null; done
for f in "${PY_FILES[@]}"; do adb push "$f" "$APP/python/" >/dev/null; done
adb shell "mkdir -p $APP/python/fonts"
adb push fonts/. "$APP/python/fonts/" >/dev/null                 # 한글 OLED 글꼴 (갈무리, SIL OFL 1.1)
adb push deploy/app.yaml "$APP/app.yaml" >/dev/null
if [ -f tmap_app_key ]; then                                     # TMAP appKey (저장소에 없는 로컬 파일) → 보드 run/
  adb push tmap_app_key "$APP/run/tmap_app_key" >/dev/null
  echo "  TMAP appKey 복사함 (경로 안내 켜짐)"
fi

if [ "$WITH_WIFI" = 1 ]; then
  echo "▶ Wi-Fi 서비스 설치"
  adb shell "rm -rf /tmp/sg-wifi"
  adb push wifi /tmp/sg-wifi >/dev/null
  adb shell "bash /tmp/sg-wifi/install.sh" | tail -3
fi

echo "▶ 앱 다시 시작 (펌웨어 빌드·업로드 포함, 1~2분)"
adb shell "arduino-app-cli app stop user:smart-goggles >/dev/null 2>&1; arduino-app-cli app start user:smart-goggles 2>&1 | tail -1"
echo "▶ 완료. 고글을 두 번 톡톡하면 관리 화면 QR이 뜹니다."
