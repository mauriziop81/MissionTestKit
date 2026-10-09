#!/bin/bash
# Starts the MtkDeployment deployment (flight software + simulated helicopter), the F Prime GDS
# and the MissionTestKit dashboard.
#
#   GDS web interface:  http://localhost:${FTK_GDS_PORT}        (default 5000)
#   Dashboard:          http://localhost:${FTK_DASHBOARD_PORT}  (default 8800)
#
# Paths and ports: config/env.sh. Stop everything with Ctrl+C.
set -e
VIZ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT_DIR="$(cd "${VIZ_DIR}/.." && pwd)"
source "${KIT_DIR}/config/env.sh"
DICTIONARY="$(ls "${FTK_PROJECT}"/build-artifacts/*/"${FTK_DEPLOYMENT}"/dict/"${FTK_DEPLOYMENT}"TopologyDictionary.json | head -1)"
APP="$(dirname "${DICTIONARY}")/../bin/${FTK_DEPLOYMENT}"

source "${FTK_VENV}/bin/activate"

# Flight recorder of the simulator (one file per session, replayed by the dashboard)
export FLIGHTTESTKIT_RECORD_DIR="${KIT_DIR}/recordings"
mkdir -p "${FLIGHTTESTKIT_RECORD_DIR}"

# Clean up leftovers from previous runs
pkill -f "heli_dashboard[.]py" 2>/dev/null || true
pkill -f "bin/fprime-gd[s]" 2>/dev/null || true
pkill -x "${FTK_DEPLOYMENT}" 2>/dev/null || true
sleep 1

cleanup() {
    kill "${GDS_PID}" 2>/dev/null || true
    pkill -x "${FTK_DEPLOYMENT}" 2>/dev/null || true
}
trap cleanup EXIT

# fprime-gds.yml of the deployment (framing) is read from the working directory
cd "${FTK_PROJECT}/${FTK_DEPLOYMENT}"
BROWSER=true fprime-gds -g html --gui-addr "${FTK_GDS_HOST}" --gui-port "${FTK_GDS_PORT}" --app "${APP}" \
    --dictionary "${DICTIONARY}" > "${FTK_LOG_DIR}/gds.log" 2>&1 &
GDS_PID=$!
echo "[INFO] GDS + ${FTK_DEPLOYMENT} starting (log: ${FTK_LOG_DIR}/gds.log)"
for i in $(seq 1 30); do
    curl -s -o /dev/null "http://${FTK_GDS_HOST}:${FTK_GDS_PORT}/" && break
    sleep 1
done

python3 "${VIZ_DIR}/heli_dashboard.py" --dictionary "${DICTIONARY}" --recordings "${FLIGHTTESTKIT_RECORD_DIR}" \
    --gds "http://${FTK_GDS_HOST}:${FTK_GDS_PORT}" --port "${FTK_DASHBOARD_PORT}"
