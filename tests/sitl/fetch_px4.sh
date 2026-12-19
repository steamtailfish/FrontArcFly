#!/usr/bin/env bash
set -eo pipefail
git clone --depth 1 --branch v1.16.0 --filter=blob:none --sparse \
    https://github.com/PX4/PX4-Autopilot.git .
git sparse-checkout set ROMFS Tools boards cmake launch msg platforms posix-configs src srv
git submodule update --init --depth 1 src/drivers/gps/devices src/lib/events/libevents \
    src/lib/heatshrink/heatshrink src/modules/mavlink/mavlink
git -C src/modules/mavlink/mavlink submodule update --init --depth 1 pymavlink

# scene.py reads the airframe and world XML. No Gazebo Fuel assets or other
# vehicles are needed. Use the exact models revision referenced by this PX4 tree.
model_dir=Tools/simulation/gz
url=$(git config -f .gitmodules --get "submodule.$model_dir.url")
rev=$(git rev-parse "HEAD:$model_dir")
git init -q "$model_dir"
git -C "$model_dir" remote add origin "$url"
git -C "$model_dir" fetch --depth 1 --filter=blob:none origin "$rev"
git -C "$model_dir" sparse-checkout init --no-cone
git -C "$model_dir" sparse-checkout set /LICENSE /worlds/default.sdf \
    '/models/x500*/model.sdf' '/models/x500*/model.config' '/models/x500*/LICENSE'
git -C "$model_dir" checkout --detach "$rev"
