#!/usr/bin/env bash
# Run once after the apt packages and the frontarc Conda environment are installed.
set -e -o pipefail
cd "$(dirname "$0")/.."

# Keep ament and colcon on Jammy's interpreter even if Anaconda auto-activated base.
(
  export PYTHONNOUSERSITE=1
  export PATH="/usr/bin:/bin:$PATH"
  source /opt/ros/humble/setup.bash
  /usr/bin/colcon build --base-paths src --packages-select front_arc_fly \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
)
bash scripts/setup_bashrc.sh --build-engine
