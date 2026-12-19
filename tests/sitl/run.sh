#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /workspace/install/local_setup.bash
export ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 GZ_IP=127.0.0.1 GZ_PARTITION=frontarc_sitl
export GZ_SIM_RESOURCE_PATH=/opt/px4/Tools/simulation/gz/models
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=1 LIBGL_ALWAYS_SOFTWARE=1
export CONDA_PREFIX=/opt/conda/envs/frontarc
export PATH="$CONDA_PREFIX/bin:$PATH"
export PYTHONUNBUFFERED=1
cd "$(mktemp -d /results/flight-XXXXXXXX)"
echo "SITL logs in $PWD"
# An ephemeral overlay keeps all hardware scripts and launches in /workspace intact.
overlay=$(mktemp -d)
cp -a /workspace/install/front_arc_fly/. "$overlay/"
export AMENT_PREFIX_PATH="$overlay:$AMENT_PREFIX_PATH"
export PYTHONPATH="/opt/sitl:$PYTHONPATH"
# Xvfb needs to signal its parent when ready. Keep xvfb-run out of PID 1.
rc=0
xvfb-run -a -s '-screen 0 1440x960x24' /usr/bin/python3 /opt/sitl/flight_test.py || rc=$?
if [[ -d /tmp/px4-flight/log ]]; then
  cp -r /tmp/px4-flight/log ulog
fi
if ((rc)); then exit "$rc"; fi
if [[ ${FRONTARC_RECORD:-0} == 1 ]]; then
  ffmpeg -nostdin -v error -xerror -threads 1 -i rviz.mp4 -map 0:v:0 -f null -
fi
# The independent reader has its own NumPy, separate from ROS and inference.
PYTHONPATH=/opt/sitl/reader /usr/bin/python3 /opt/sitl/verify_ulog.py
