#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
engine="${HOME}/.cache/frontarc/frontarc.engine"
trtexec=/usr/src/tensorrt/bin/trtexec
if [[ ! -x "$trtexec" ]]; then trtexec="$(command -v trtexec || true)"; fi
[[ -x "$trtexec" ]] || { echo "Missing TensorRT trtexec" >&2; exit 1; }
prefix="$(ros2 pkg prefix front_arc_fly)"
models="$prefix/share/front_arc_fly/models"
mkdir -p "$(dirname "$engine")"
tmp="$(mktemp "$engine.XXXXXX")"
trap 'rm -f "$tmp"' EXIT
"$trtexec" --onnx="$models/frontarc.onnx" --saveEngine="$tmp" --noTF32 --skipInference
test -s "$tmp"
# A successful ONNX build does not guarantee the runtime can load and execute it.
# Keep the previous engine until the installed Python backend passes the reference test.
python3 - "$prefix" "$tmp" <<'PY'
from pathlib import Path
import sys
prefix, engine = map(Path, sys.argv[1:])
sys.path.insert(0, str(prefix / 'lib/front_arc_fly'))
from frontarc.runtime import require_conda
require_conda()
from frontarc.engine import Engine
Engine(engine, prefix / 'share/front_arc_fly/models/reference.npz').close()
print('TensorRT self-test PASS')
PY
mv -f "$tmp" "$engine"
echo "Built $engine"
