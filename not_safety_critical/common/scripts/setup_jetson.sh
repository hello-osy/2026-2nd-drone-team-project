#!/usr/bin/env bash
# Jetson Orin Nano: project venv that reuses JetPack's system packages (CUDA torch, OpenCV).
set -eo pipefail
GEN="$(cd "$(dirname "$0")/../.." && pwd)"; REPO="$(dirname "$GEN")"   # repo root (venv lives outside generated/)
cd "$REPO"
[[ -x .venv/bin/python ]] || python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r generated/common/requirements.txt
if .venv/bin/python -c 'import torch,sys; sys.exit(0 if torch.cuda.is_available() else 1)' 2>/dev/null; then
  .venv/bin/python -m pip install -r generated/common/requirements-tracker.txt
else
  echo 'WARNING: CUDA PyTorch not found. Install the NVIDIA PyTorch wheel for your JetPack,'
  echo '         then rerun this script. (Safety layer is installed; tracker extras skipped.)'
fi
groups | grep -qw dialout || echo "WARNING: add yourself to dialout: sudo usermod -aG dialout $USER (re-login)"
cat /etc/nv_tegra_release 2>/dev/null | head -1 || true
ls -l /dev/ttyTHS* /dev/ttyUSB* 2>/dev/null || true
echo 'Done. Next: bash tests/run.sh'
