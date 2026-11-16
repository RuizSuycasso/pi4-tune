#!/usr/bin/env bash
# Cai tram tuning thanh dich vu systemd: tu chay khi Pi khoi dong (cap nguon tren UAV la chay).
# Dung:  ./install_service.sh [cong UART] [baud] [python]
#        mac dinh: /dev/serial0  921600  ~/px4tune/bin/python
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
DEV="${1:-/dev/serial0}"
BAUD="${2:-921600}"
PY="${3:-$HOME/px4tune/bin/python}"
[ -x "$PY" ] || { echo "Khong thay python: $PY"; exit 1; }

sudo tee /etc/systemd/system/uav-tune.service >/dev/null <<EOF
[Unit]
Description=Tram tuning PID PX4 (pymavlink + web)
After=network.target

[Service]
User=$USER
WorkingDirectory=$DIR
ExecStart=$PY $DIR/main.py --device $DEV --baud $BAUD
Restart=always
RestartSec=3
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now uav-tune.service
echo "Da cai. Xem nhat ky: journalctl -u uav-tune -f"
