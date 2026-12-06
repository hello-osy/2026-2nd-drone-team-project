#!/usr/bin/env bash
# Usage: run.sh <STAGE_DIR> <role> [args...]   (called by each stage's scripts/*.sh)
set -eo pipefail
STAGE_DIR="$(cd "$1" && pwd)"; ROLE=$2; shift 2
HERE="$(dirname "${BASH_SOURCE[0]}")"
# Runtime gate: nothing starts unless generated/ is exactly what build.sh produced.
"$HERE/verify_generated.sh"
source "$HERE/env.sh"
case "$ROLE" in
  supervisor) MOD=pd_safety.supervisor ;;
  preflight)  MOD=pd_safety.preflight ;;
  params)     MOD=pd_safety.apply_params ;;
  pilot)      MOD=pd_safety.sim_pilot ;;
  mission)    MOD=pd_safety.mission ;;
  faults)     MOD=pd_safety.fault_inject ;;
  tracker)    MOD=pd_tracker.app
              # ROS camera sources (SITL) need the ROS environment
              if grep -q '"ros:' "$CONFIG" && [[ -f /opt/ros/jazzy/setup.bash ]]; then
                set +u; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
              fi
              export YOLO_CONFIG_DIR="$PD_LOGS_DIR/.ultralytics"
              # ultralytics does a DNS "is online" check on import; without internet (the field,
              # or a Jetson whose DNS hangs) that blocks the detector for 20+ s before the model
              # even loads. The tracker never needs online features (downloads, update checks).
              export YOLO_OFFLINE=true ;;
  camserver)  # no stage config: it only republishes the Gazebo cameras (ROS topics) as MJPEG
              set +u; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
              exec "$PY" -m pd_tracker.camserver "$@" ;;
  relay)      exec "$PY" -m pd_safety.udp_relay "$@" ;;
  *) echo "unknown role $ROLE"; exit 2 ;;
esac
exec "$PY" -m "$MOD" --config "$CONFIG" "$@"
