#!/usr/bin/env bash
# Terminal 1: soccer world (concept_design assets) + PX4 SITL with SITL/configs/px4-sitl.params.
set -eo pipefail
STAGE_DIR="$(cd "$(dirname "$0")/.." && pwd)"
"$STAGE_DIR/../common/scripts/verify_generated.sh"
source "$STAGE_DIR/../common/scripts/env.sh"
# PX4 build, Gazebo plugin and venv live in the source tree (never inside generated/)
CD="$PROJECT/not_safety_critical/concept_design"
test -f "$CD/external/build/pd_ball/libpd_ball.so" || { echo 'Run generated/SITL/scripts/setup.sh first'; exit 1; }
export GZ_SIM_RESOURCE_PATH="$CD/src/simulation/models:$CD/external/PX4-Autopilot/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$CD/external/build/pd_ball${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export QT_QPA_PLATFORM=xcb
# PX4 talks to Gazebo with GZ_IP=127.0.0.1; pin the server and GUI to it too, otherwise with a
# second network interface (e.g. the USB-LAN link to the Jetson) gz advertises on the LAN IP
# and PX4 waits for the world forever.
export GZ_IP=127.0.0.1
# A terminal that sourced ROS 2 (e.g. from ~/.bashrc) puts ROS's vendored gz libraries in
# LD_LIBRARY_PATH; the system gz CLI that PX4 uses to wait for the world then crashes with a
# symbol error and PX4 waits forever. The simulator itself needs none of them.
unset LD_LIBRARY_PATH
[[ ${PD_SOFTWARE_GL:-1} == 1 ]] && export LIBGL_ALWAYS_SOFTWARE=1
unset WAYLAND_DISPLAY
if timeout 3 gz topic -l 2>/dev/null | grep -q '^/world/.*/clock$'; then
  echo 'Another Gazebo world is running. Stop it first.'; exit 1
fi
# Same params file that preflight.sh verifies -> one source of truth.
while IFS= read -r line; do export "$line"; echo "  $line"; done < <("$PY" -m pd_safety.preflight --config "$CONFIG" --print-env)
gz sim -r -s --render-engine ogre "$CD/src/simulation/worlds/soccer.sdf" > "$PD_LOGS_DIR/sim-server.log" 2>&1 &
SERVER=$!
GUI=
if [[ ${PD_HEADLESS:-0} != 1 ]]; then
  gz sim -g --render-engine ogre > "$PD_LOGS_DIR/sim-gui.log" 2>&1 &
  GUI=$!
fi
cleanup() {
  kill $GUI $SERVER 2>/dev/null || true
  for _ in {1..30}; do kill -0 $GUI $SERVER 2>/dev/null || break; sleep .1; done
  kill -KILL $GUI $SERVER 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
source "$CD/.venv/bin/activate"
export PX4_GZ_STANDALONE=1 PX4_GZ_MODEL_NAME=pd_drone PX4_GZ_WORLD=soccer PX4_GZ_SIM_RENDER_ENGINE=ogre
cd "$CD/external/PX4-Autopilot"
make -j2 px4_sitl gz_x500
