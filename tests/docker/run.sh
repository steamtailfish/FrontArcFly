#!/usr/bin/env bash
set -eo pipefail
if [[ ! -f /.dockerenv || "$(ls /sys/class/net)" != lo || -e /dev/ttyACM0 || -e /dev/bus/usb ]]; then
  echo 'Run the tests with docker run --rm --network none, without devices.' >&2
  exit 1
fi
source /opt/conda/etc/profile.d/conda.sh
conda activate frontarc
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

python3 -m pip check
python3 -c 'from scripts.check_jetson import verify_ros; verify_ros()'
ros2 launch front_arc_fly bringup.launch.xml --show-args >/dev/null
ros2 launch front_arc_fly orin.launch.py --show-args >/dev/null
python3 scripts/verify_transform.py
ROS_DOMAIN_ID=92 LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=1 xvfb-run -a -s '-screen 0 1440x960x24' \
  python3 tests/docker/launch_probe.py
echo 'Simulation only. Arm and disarm requests go to the virtual MAVLink peer.'
ROS_DOMAIN_ID=94 python3 tests/docker/vertical_probe.py

export PYTHONPATH="/opt/cpu-test:$PYTHONPATH"
python3 -c 'import onnxruntime'
python3 -m unittest discover -s tests
PYTHONPATH="tests:$PYTHONPATH" python3 - <<'PY'
import sys
import bench_humble
bench_humble.main((sys.executable, 'tests/docker/cpu_node.py'))
PY
