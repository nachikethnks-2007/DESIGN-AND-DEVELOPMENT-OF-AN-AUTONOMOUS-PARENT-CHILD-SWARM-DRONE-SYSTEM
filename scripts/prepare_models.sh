#!/usr/bin/env bash
# Creates lightweight local copies of iris_with_ardupilot inside rotor_rebels_sim/models/
# with distinct ArduPilot JSON UDP ports so ~/ardupilot_gazebo stays untouched.
#   iris_parent -> fdm_port_in 9002 (SITL instance 0, sysid 1)
#   iris_child  -> fdm_port_in 9012 (SITL instance 1, sysid 2)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
SRC_MODEL="${ARDUPILOT_GAZEBO_DIR}/models/iris_with_ardupilot"
MODELS_OUT="${PROJECT_DIR}/models"

if [[ ! -d "${SRC_MODEL}" ]]; then
  echo "[ERROR] Source model not found: ${SRC_MODEL}" >&2
  echo "        Set ARDUPILOT_GAZEBO_DIR=/path/to/ardupilot_gazebo and re-run." >&2
  exit 1
fi

create_variant() {
  local name="$1"
  local fdm_port_in="$2"
  local dest="${MODELS_OUT}/${name}"

  rm -rf "${dest}"
  mkdir -p "${dest}"
  cp -r "${SRC_MODEL}/." "${dest}/"

  # Update model.config name
  if [[ -f "${dest}/model.config" ]]; then
    sed -i "s|<name>.*</name>|<name>${name}</name>|" "${dest}/model.config"
  fi

  # Update model name and FDM port in model.sdf
  if [[ -f "${dest}/model.sdf" ]]; then
    sed -i "s|<model name=\"iris_with_ardupilot\">|<model name=\"${name}\">|" "${dest}/model.sdf"
    sed -i "s|<fdm_port_in>[0-9]\+</fdm_port_in>|<fdm_port_in>${fdm_port_in}</fdm_port_in>|g" "${dest}/model.sdf"
    # Verify port is present
    if ! grep -q "<fdm_port_in>${fdm_port_in}</fdm_port_in>" "${dest}/model.sdf"; then
      echo "[WARN] Could not verify <fdm_port_in>${fdm_port_in}</fdm_port_in> in ${dest}/model.sdf" >&2
      echo "       Check ArduPilotPlugin block in ${SRC_MODEL}/model.sdf manually." >&2
    fi
  else
    echo "[ERROR] Missing ${dest}/model.sdf" >&2
    exit 1
  fi

  echo "[MODELS] Prepared ${name} -> fdm_port_in=${fdm_port_in} (${dest})"
}

mkdir -p "${MODELS_OUT}"
create_variant "iris_parent" "9002"
create_variant "iris_child"  "9012"
sed -i 's/<lock_step>1<\/lock_step>/<lock_step>0<\/lock_step>/g' "$PWD/models/iris_parent/model.sdf" "$PWD/models/iris_child/model.sdf"
