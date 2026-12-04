#!/usr/bin/env bash
# Steps 4-6 of not_safety_critical/concept_design/setup.sh (no sudo needed): PX4 SITL,
# DDS agent, ROS workspace + simulation plugin. Step 7 (YOLO training) is skipped: the safety
# experiments do not need it. Use after setup.sh stopped at step 4.
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/../../not_safety_critical/concept_design" && pwd)"
JOBS=${BUILD_JOBS:-4}
cd "$ROOT"
echo '[4/7] PX4 SITL'
source .venv/bin/activate
make -C external/PX4-Autopilot -j"$JOBS" px4_sitl
deactivate
echo '[5/7] DDS Agent'
cmake -S external/Micro-XRCE-DDS-Agent -B external/Micro-XRCE-DDS-Agent/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ROOT/external/dds-agent-install"
cmake --build external/Micro-XRCE-DDS-Agent/build --parallel "$JOBS"
cmake --install external/Micro-XRCE-DDS-Agent/build
echo '[6/7] ROS workspace and simulation'
(
  set +u
  source /opt/ros/jazzy/setup.bash
  cd "$ROOT/external/ros2_ws"
  colcon build --base-paths src --symlink-install --executor sequential \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
)
/usr/bin/python3 src/pd_drone/generate_scene.py
cmake -S src/simulation/plugins -B external/build/pd_ball -DCMAKE_BUILD_TYPE=Release
cmake --build external/build/pd_ball --parallel "$JOBS"
echo BUILD-OK
