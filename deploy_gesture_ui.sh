#!/bin/bash
# Deploy gesture replay UI to robot
set -e

ROBOT="booster@misa-k1.local"
REMOTE_UI="/home/booster/tdkhanh/gesture-ui"
REMOTE_CPP="/home/booster/tdkhanh/gesture_replay"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

NPM="/home/tdkhanh/.nvm/versions/node/v20.20.2/lib/node_modules/npm/bin/npm-cli.js"

echo "[1/5] Build frontend..."
cd "${SCRIPT_DIR}/frontend"
node "$NPM" install --silent 2>/dev/null
node "$NPM" run build

echo "[2/5] Sync web server to robot..."
cd "${SCRIPT_DIR}"
sshpass -p '123456' rsync -az --delete \
  --include='main.py' --include='gesture_runner.py' \
  --include='static/' --include='static/**' \
  --exclude='*' \
  "${SCRIPT_DIR}/" "${ROBOT}:${REMOTE_UI}/"

echo "[3/5] Sync C++ source to robot..."
sshpass -p '123456' rsync -az \
  "${SCRIPT_DIR}/gesture_replay/" "${ROBOT}:${REMOTE_CPP}/"

echo "[4/5] Build C++ binary on robot..."
sshpass -p '123456' ssh -o 'StrictHostKeyChecking no' "${ROBOT}" "
  export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
  cd ${REMOTE_CPP}
  mkdir -p build && cd build
  cmake .. -DCMAKE_BUILD_TYPE=Release
  make -j\$(nproc)
"

echo "[5/5] Install Python deps + restart service..."
sshpass -p '123456' ssh -o 'StrictHostKeyChecking no' "${ROBOT}" \
  "pip install --user --quiet 'fastapi>=0.110.0' 'uvicorn[standard]>=0.29.0' 'websockets>=12.0'"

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
