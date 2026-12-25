#!/usr/bin/env bash
# Rotor Rebels - One-command launcher for Gazebo Jetty + Dual ArduPilot SITL + Mission Script
# Usage:
#   ./run_demo.sh             # Full 3D GUI demo (for stronger laptop / screen recording)
#   ./run_demo.sh --headless  # Server-only headless mode (for low-end testing)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORLD_FILE="${SCRIPT_DIR}/worlds/rotor_rebels_mission.sdf"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
SIM_VEHICLE="${ARDUPILOT_DIR}/Tools/autotest/sim_vehicle.py"

HEADLESS=false
if [[ "${1:-}" == "--headless" ]]; then
  HEADLESS=true
elif [[ -n "${1:-}" ]]; then
  echo "Usage: $0 [--headless]" >&2
  exit 1
fi

PIDS=()
cleanup() {
  echo ""
  echo "[LAUNCHER] Shutting down simulation processes..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  pkill -P $$ 2>/dev/null || true
  wait 2>/dev/null || true
  echo "[LAUNCHER] Clean exit."
}
trap cleanup INT TERM EXIT

# 1. Pre-flight path checks
if [[ ! -f "${SIM_VEHICLE}" ]]; then
  echo "[ERROR] ArduPilot sim_vehicle.py not found at: ${SIM_VEHICLE}" >&2
  echo "        Set ARDUPILOT_DIR=/path/to/ardupilot and re-run." >&2
  exit 1
fi

if ! command -v gz >/dev/null 2>&1; then
  echo "[ERROR] 'gz' CLI not found on PATH. Ensure Gazebo Jetty is installed." >&2
  exit 1
fi

# 2. Generate local iris_parent (port 9002) and iris_child (port 9012) models
bash "${SCRIPT_DIR}/scripts/prepare_models.sh"

# 3. Export resource & plugin paths so Gazebo Jetty finds both local models and ardupilot_gazebo
export GZ_SIM_RESOURCE_PATH="${SCRIPT_DIR}/models:${SCRIPT_DIR}/worlds:${ARDUPILOT_GAZEBO_DIR}/models:${ARDUPILOT_GAZEBO_DIR}/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${ARDUPILOT_GAZEBO_DIR}/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"

# 4. Launch Gazebo Jetty
if [[ "${HEADLESS}" == true ]]; then
  echo "[LAUNCHER] Starting Gazebo Jetty (headless server-only)..."
  gz sim -v4 -r -s "${WORLD_FILE}" >"${SCRIPT_DIR}/gz.log" 2>&1 &
else
  echo "[LAUNCHER] Starting Gazebo Jetty (GUI mode)..."
  gz sim -v4 -r "${WORLD_FILE}" >"${SCRIPT_DIR}/gz.log" 2>&1 &
fi
PIDS+=($!)
sleep 5

# 5. Launch ArduPilot SITL for Parent (instance 0, sysid 1) and Child (instance 1, sysid 2)
#    --no-mavproxy prevents background stdin issues and lets pymavlink connect directly:
#      Parent (I0): TCP 5760, FDM 9002
#      Child  (I1): TCP 5770, FDM 9012
echo "[LAUNCHER] Starting SITL Parent (instance 0, sysid 1, TCP 5760, FDM 9002)..."
(
  cd "${ARDUPILOT_DIR}/ArduCopter"
  python3 "${SIM_VEHICLE}" -v ArduCopter -f gazebo-iris --model JSON \
    -I0 --sysid 1 \
    --custom-location=-35.363262,149.165238,584,0 \
    --no-rebuild \
    --no-mavproxy
) >"${SCRIPT_DIR}/sitl_parent.log" 2>&1 &
PIDS+=($!)

echo "[LAUNCHER] Starting SITL Child (instance 1, sysid 2, TCP 5770, FDM 9012)..."
(
  cd "${ARDUPILOT_DIR}/ArduCopter"
  python3 "${SIM_VEHICLE}" -v ArduCopter -f gazebo-iris --model JSON \
    -I1 --sysid 2 \
    --custom-location=-35.363262,149.165524,584,0 \
    --no-rebuild \
    --no-mavproxy
) >"${SCRIPT_DIR}/sitl_child.log" 2>&1 &
PIDS+=($!)

# 6. Wait for MAVLink TCP ports to accept connections
wait_for_port() {
  local port="$1"
  local label="$2"
  local tries=0
  while (( tries < 45 )); do
    if python3 - <<PYEOF 2>/dev/null
import socket
s = socket.socket()
s.settimeout(0.5)
s.connect(("127.0.0.1", ${port}))
s.close()
PYEOF
    then
      echo "[LAUNCHER] ${label} MAVLink port ${port} is UP."
      return 0
    fi
    sleep 1
    tries=$((tries + 1))
  done
  echo "[ERROR] Timed out waiting for ${label} on TCP port ${port}." >&2
  echo "        Check ${SCRIPT_DIR}/sitl_parent.log or ${SCRIPT_DIR}/sitl_child.log" >&2
  return 1
}

wait_for_port 5760 "Parent (sysid 1)"
wait_for_port 5770 "Child (sysid 2)"

# 7. Run autonomous mission controller
echo "[LAUNCHER] Launching scripts/run_mission.py..."
python3 "${SCRIPT_DIR}/scripts/run_mission.py" \
  --parent-url tcp:127.0.0.1:5760 \
  --child-url tcp:127.0.0.1:5770
