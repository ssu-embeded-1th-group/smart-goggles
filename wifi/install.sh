#!/usr/bin/env bash
# install.sh - UNO Q 보드에서 arduino 사용자로 실행. Wi-Fi 서비스를 설치하고 부팅 때 자동 실행되게 등록
#   PC에서: adb push wifi /tmp/sg-wifi && adb shell 'bash /tmp/sg-wifi/install.sh'
set -euo pipefail

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="$HOME/.local/share/smart-goggles/wifi"
UNIT_DIR="$HOME/.config/systemd/user"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"

mkdir -p "$DEST" "$UNIT_DIR" "$HOME/ArduinoApps/smart-goggles/run"
install -m 0755 "$SRC/goggles_wifi.py" "$DEST/goggles_wifi.py"
install -m 0644 "$SRC/smart-goggles-wifi.service" "$UNIT_DIR/smart-goggles-wifi.service"

# 로그인하지 않아도 부팅 때 user 서비스가 돌도록 (이미 켜져 있으면 그대로)
if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != "yes" ]; then
  loginctl enable-linger "$USER" || echo "경고: linger를 켜지 못함 (부팅 때 자동 실행이 안 될 수 있음)"
fi

systemctl --user daemon-reload
systemctl --user enable smart-goggles-wifi.service >/dev/null
systemctl --user restart smart-goggles-wifi.service
sleep 2
systemctl --user --no-pager --lines=5 status smart-goggles-wifi.service || true
