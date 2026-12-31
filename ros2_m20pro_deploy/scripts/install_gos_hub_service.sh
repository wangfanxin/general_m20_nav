#!/usr/bin/env bash
# 在山猫 M20 Pro GOS (10.21.31.104) 上注册开机自启的一体化网页总控服务 (:8090)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/.." && pwd)"
if [[ "${WS_DIR##*/}" == m20-mapping-nav && -d "$WS_DIR/../m20-bievr" ]]; then
  WS_DIR="$(cd "$WS_DIR/.." && pwd)"
fi
SERVICE_FILE="/etc/systemd/system/m20-web-hub.service"
TMP_UNIT="$(mktemp)"
trap 'rm -f "$TMP_UNIT"' EXIT
cat > "${TMP_UNIT}" <<EOF
[Unit]
Description=Lynx M20 Pro Web Control Hub (:8090)
After=network-online.target docker.service
Wants=network-online.target

[Service]
Type=simple
User=${USER}
WorkingDirectory=${REPO_DIR}
Environment=M20_GOS_REPO=${REPO_DIR}
Environment=M20_GOS_WS=${WS_DIR}
EnvironmentFile=-/etc/m20-hub.env
ExecStart=/usr/bin/python3 ${REPO_DIR}/scripts/m20_web_supervisor.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

sudo install -m 644 "$TMP_UNIT" "$SERVICE_FILE"
sudo systemctl daemon-reload
sudo systemctl enable m20-web-hub.service
if ! systemctl is-active --quiet m20-web-hub.service; then
  pkill -f '[m]20_web_supervisor\.py' || true
fi
sudo systemctl restart m20-web-hub.service
systemctl is-active m20-web-hub.service
echo "[OK] m20-web-hub.service 已启用并开机自启 (http://10.21.31.104:8090)"
