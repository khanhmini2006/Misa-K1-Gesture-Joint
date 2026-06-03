#!/bin/bash
# Deploy gesture replay UI to robot
set -e

ROBOT="booster@misa-k1.local"
REMOTE_DIR="/home/booster/gesture-ui"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

echo "[1/3] Sync files to robot..."
cd "${SCRIPT_DIR}"
sshpass -p '123456' rsync -az --delete \
  --include='main.py' --include='gesture_runner.py' \
  --include='static/' --include='static/**' \
  --exclude='*' \
  "${SCRIPT_DIR}/" "${ROBOT}:${REMOTE_DIR}/"

echo "[2/3] Install Python deps on robot..."
sshpass -p '123456' ssh -o 'StrictHostKeyChecking no' "${ROBOT}" \
  "pip install --user --quiet 'fastapi>=0.110.0' 'uvicorn[standard]>=0.29.0' 'websockets>=12.0'"

echo "[3/3] Install and restart service..."
sshpass -p '123456' scp -o 'StrictHostKeyChecking no' \
  booster-gesture-ui.service "${ROBOT}:/tmp/booster-gesture-ui.service"
sshpass -p '123456' ssh -o 'StrictHostKeyChecking no' "${ROBOT}" "
  echo '123456' | sudo -S cp /tmp/booster-gesture-ui.service \
    /etc/systemd/system/booster-gesture-ui.service
  echo '123456' | sudo -S systemctl daemon-reload
  echo '123456' | sudo -S systemctl enable booster-gesture-ui
  echo '123456' | sudo -S systemctl restart booster-gesture-ui
  sleep 2
  systemctl is-active booster-gesture-ui
"

echo "✅ Deploy done! Open: http://misa-k1.local:8081"
