#!/usr/bin/env bash
# 파이를 켜면 조종 프로그램이 자동으로 실행되게 합니다.
#   bash tools/install_autostart.sh           설치
#   bash tools/install_autostart.sh --remove  되돌리기
set -euo pipefail

if [ "$(id -u)" = 0 ]; then
  echo "sudo 없이 실행하세요: bash tools/install_autostart.sh" >&2
  exit 1
fi

UNIT=/etc/systemd/system/spotmicro.service
SUDOERS=/etc/sudoers.d/spotmicro-poweroff
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON="$HOME/robot/bin/python"
ME="$(id -un)"

if [ "${1:-}" = "--remove" ]; then
  sudo systemctl disable --now spotmicro 2>/dev/null || true
  sudo rm -f "$UNIT" "$SUDOERS"
  sudo systemctl daemon-reload
  echo "자동 실행을 껐습니다."
  exit 0
fi

[ -x "$PYTHON" ] || { echo "가상환경이 없습니다: $PYTHON" >&2; exit 1; }
"$PYTHON" -m py_compile "$REPO/tools/remote.py" "$REPO/robot/motion.py" "$REPO/robot/camera.py"

sudo tee "$UNIT" > /dev/null <<UNIT_FILE
[Unit]
Description=SpotMicro web remote control

[Service]
User=$ME
WorkingDirectory=$REPO
ExecStart=$PYTHON -u $REPO/tools/remote.py
Restart=on-failure
RestartSec=3
KillMode=mixed
TimeoutStopSec=25
Nice=-5

[Install]
WantedBy=multi-user.target
UNIT_FILE

# 화면의 "파이 끄기" 버튼이 비밀번호 없이 전원만 끌 수 있게 합니다.
RULE="$(mktemp)"
echo "$ME ALL=(root) NOPASSWD: $(command -v systemctl) poweroff" > "$RULE"
sudo visudo -cqf "$RULE"
sudo install -m 440 -o root -g root "$RULE" "$SUDOERS"
rm -f "$RULE"

sudo systemctl daemon-reload
sudo systemctl enable spotmicro
sudo systemctl restart spotmicro
sleep 5
if systemctl is-active --quiet spotmicro; then
  echo "됐습니다. 이제 파이를 켜면 자동으로 실행됩니다."
  echo "아이폰 사파리에서 여세요: http://$(hostname).local:8000"
else
  echo "실행하지 못했습니다. 아래 내용을 확인하세요." >&2
  journalctl -u spotmicro -n 15 --no-pager >&2
  exit 1
fi
