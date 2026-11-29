#!/usr/bin/env bash
# One-time privileged setup for the long-running experiments. Asks for the sudo password ONCE,
# keeps the sudo ticket alive while it runs, then builds the SITL environment (ROS 2 Jazzy,
# Gazebo Harmonic, PX4 SITL) unattended. Log: logs/experiments/sitl-setup.log
set -o pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOG="$ROOT/logs/experiments/sitl-setup.log"
mkdir -p "$(dirname "$LOG")"
sudo -v || exit 1
( while true; do sudo -n true 2>/dev/null; sleep 50; done ) &
KEEP=$!
trap 'kill $KEEP 2>/dev/null' EXIT
echo "[setup_once] stress-ng + cyclictest capabilities"
sudo apt-get install -y stress-ng
sudo setcap cap_sys_nice,cap_ipc_lock+ep "$(readlink -f "$(command -v cyclictest)")"
echo "[setup_once] SITL environment (takes 1-2 h; you can leave now)"
bash "$ROOT/not_safety_critical/concept_design/setup.sh" 2>&1 | tee "$LOG"
status=${PIPESTATUS[0]}
echo "SETUP-EXIT $status" | tee -a "$LOG"
