#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
engine="${HOME}/.cache/frontarc/frontarc.engine"
trtexec="$(command -v trtexec || echo /usr/src/tensorrt/bin/trtexec)"
[[ -x "$trtexec" ]] || { echo "Missing TensorRT trtexec" >&2; exit 1; }
mkdir -p "$(dirname "$engine")"
tmp="$(mktemp "$engine.XXXXXX")"
trap 'rm -f "$tmp"' EXIT
"$trtexec" --onnx=src/front_arc_fly/models/frontarc.onnx --saveEngine="$tmp" --noTF32
test -s "$tmp"
mv -f "$tmp" "$engine"
echo "Built $engine"
