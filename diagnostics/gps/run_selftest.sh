#!/usr/bin/env bash
# run_selftest.sh - PC(USB 연결)에서 UNO Q의 GPS 자가진단 실행
#   사용법: diagnostics/gps/run_selftest.sh [--require-fix] [--fix-timeout 초]
#   필요: adb, UNO Q에서 Smart Goggles 앱 실행 중
set -euo pipefail

CONTAINER="${GOGGLES_CONTAINER:-smart-goggles-main-1}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! adb get-state >/dev/null 2>&1; then
  echo "UNO Q가 adb로 연결되어 있지 않습니다 (adb devices 확인)." >&2
  exit 2
fi
if ! adb shell "docker ps --format '{{.Names}}'" | grep -qx "$CONTAINER"; then
  echo "앱 컨테이너($CONTAINER)가 실행 중이 아닙니다. arduino-app-cli app start user:smart-goggles" >&2
  exit 2
fi

adb push "$SCRIPT_DIR/gps_selftest.py" /tmp/gps_selftest.py >/dev/null
adb shell "docker cp /tmp/gps_selftest.py $CONTAINER:/tmp/gps_selftest.py"
# 셸 인자를 그대로 넘김 (공백 없는 옵션만 사용)
adb shell "docker exec $CONTAINER python /tmp/gps_selftest.py $* 2>&1 | grep -v ' INFO - '; exit \${PIPESTATUS[0]}"
