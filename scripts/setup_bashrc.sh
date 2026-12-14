#!/usr/bin/env bash
# Configure only the dedicated frontarc environment, never base or system Python.
set -e -o pipefail
workspace="$(cd "$(dirname "$0")/.." && pwd -P)"
cd "$workspace"
[[ -r install/local_setup.bash ]] || { echo 'Run colcon build first.' >&2; exit 1; }
conda_bin="${CONDA_EXE:-$HOME/anaconda3/bin/conda}"
if [[ ! -x "$conda_bin" ]]; then conda_bin="$(command -v conda)"; fi
conda_sh="$("$conda_bin" info --base)/etc/profile.d/conda.sh"

# Exercise exactly the same shell block we will install, including the CUDA loader paths.
block="$(mktemp)"
trap 'rm -f "$block"' EXIT
{
    echo '# >>> FrontArcFly >>>'
    printf 'export FRONTARC_WS=%q\nsource %q\n' "$workspace" "$conda_sh"
    cat <<'ENV'
conda activate frontarc
export PYTHONNOUSERSITE=1
export CUDA_HOME=/usr/local/cuda-12.6
case ":$PATH:" in
  *":$CUDA_HOME/bin:"*) ;;
  *) export PATH="$CUDA_HOME/bin:$PATH" ;;
esac
case ":${LD_LIBRARY_PATH:-}:" in
  *":$CUDA_HOME/lib64:"*) ;;
  *) export LD_LIBRARY_PATH="$CUDA_HOME/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
esac
source /opt/ros/humble/setup.bash
if [[ -r "$FRONTARC_WS/install/local_setup.bash" ]]; then
  source "$FRONTARC_WS/install/local_setup.bash"
fi
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
# <<< FrontArcFly <<<
ENV
} > "$block"
source "$block"

python3 - <<'PY'
from pathlib import Path
import sys
import sysconfig
sys.path.insert(0, 'src/front_arc_fly')
from frontarc.runtime import require_conda
require_conda()
site = Path(sysconfig.get_path('purelib'))
if not site.resolve().is_relative_to(Path(sys.prefix).resolve()):
    raise SystemExit('Unexpected Conda site-packages directory')
# Prefer Jammy cv2 (same ABI as the ROS binaries) over NVIDIA's second cv2 module.
# The versioned directory also contains JetPack's TensorRT bindings.
(site / 'frontarc_jetson.pth').write_text('/usr/lib/python3/dist-packages\n/usr/lib/python3.10/dist-packages\n')
PY

python3 scripts/check_jetson.py
if [[ "${1:-}" == --build-engine ]]; then
  bash scripts/build_engine.sh
fi

python3 - "$block" <<'PY'
from pathlib import Path
import sys
rc = Path.home() / '.bashrc'
start, end = '# >>> FrontArcFly >>>', '# <<< FrontArcFly <<<'
original = rc.read_text() if rc.exists() else ''
block = Path(sys.argv[1]).read_text().rstrip('\n')
if start in original or end in original:
    if original.count(start) != 1 or original.count(end) != 1 or original.index(start) > original.index(end):
        raise SystemExit('Conflicting FrontArcFly blocks in ~/.bashrc')
    updated = original[:original.index(start)] + block + original[original.index(end)+len(end):]
else:
    updated = original + '\n' + block + '\n'
if updated != original:
    rc.write_text(updated)
print('Configured FrontArcFly. Open a new Bash terminal.')
PY
