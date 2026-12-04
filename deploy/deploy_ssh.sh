#!/usr/bin/env bash
# deploy_ssh.sh - USB(adb) 대신 Wi-Fi(SSH)로 UNO Q에 스마트 고글 앱을 배포하고 다시 시작
#   사용법: bash deploy/deploy_ssh.sh <고글 IP>
#   · deploy.sh와 같은 파일(펌웨어 + Python + 글꼴 + app.yaml + tmap_app_key)을 보냄
#   · Wi-Fi 서비스는 건드리지 않음 (Wi-Fi로 접속 중이라 다시 시작하면 연결이 끊길 수 있음)
#   · 보드의 run/(목적지·Wi-Fi 상태), compass_calibration.json, team.csv, logs/는 건드리지 않음
#   · 비밀번호는 보드를 처음 설정할 때 정한 arduino 사용자 비밀번호 (한 번 물어봄)
set -euo pipefail

HOST="${1:-}"
[ -n "$HOST" ] || { echo "사용법: bash deploy/deploy_ssh.sh <고글 IP>" >&2; exit 2; }
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APP="/home/arduino/ArduinoApps/smart-goggles"
SKETCH_FILES=(sketch/sketch.ino sketch/sketch.yaml sketch/compass_math.h sketch/gps_nmea.h sketch/touch_input.h
              sketch/oled_font_ko.h sketch/imu_calibration.h)
PY_FILES=(main.py config.py navigation.py bridge_interface.py compass_calibration.py route_guidance.py
          wifi_display.py touch_menu.py oled_canvas.py oled_screens.py web_admin.py web_admin.html qrcodegen.py)

cd "$ROOT"
STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/sketch" "$STAGE/python/fonts" "$STAGE/run"

echo "▶ 보낼 파일 모으기"
for f in "${SKETCH_FILES[@]}"; do [ -f "$f" ] && cp "$f" "$STAGE/sketch/"; done
for f in "${PY_FILES[@]}"; do
  [ -f "$f" ] || { echo "파일 없음: $f" >&2; exit 1; }
  cp "$f" "$STAGE/python/"
done
cp -r fonts/. "$STAGE/python/fonts/"
cp deploy/app.yaml "$STAGE/app.yaml"
if [ -f tmap_app_key ]; then
  cp tmap_app_key "$STAGE/run/tmap_app_key"
  echo "  TMAP appKey 포함 (경로 안내 켜짐)"
else
  echo "  tmap_app_key 없음 → 직선 안내로 동작"
fi

echo "▶ arduino@$HOST 로 보내고 앱 다시 시작 (펌웨어 빌드·업로드 포함, 1~2분)"
tar -C "$STAGE" -czf - . | ssh -o StrictHostKeyChecking=accept-new "arduino@$HOST" "
  set -e
  mkdir -p $APP/sketch $APP/python/fonts $APP/run
  tar -C $APP -xzf -
  [ -f $APP/run/tmap_app_key ] && chmod 600 $APP/run/tmap_app_key
  arduino-app-cli app stop user:smart-goggles >/dev/null 2>&1 || true
  arduino-app-cli app start user:smart-goggles > /tmp/sg-start.log 2>&1 || { grep -E 'error|ERROR' /tmp/sg-start.log | head -20; exit 1; }
  tail -1 /tmp/sg-start.log
" || { echo "✖ 앱 시작 실패 (위 에러 확인)" >&2; exit 1; }
echo "▶ 완료. 고글을 두 번 톡톡하면 관리 화면 QR이 뜹니다."
