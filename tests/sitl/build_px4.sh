#!/usr/bin/env bash
set -eo pipefail
cd /opt/px4
test "$(git rev-parse HEAD)" = 6ea3539157ca358c70a515878b77077af7d4611d
test "$(git -C Tools/simulation/gz rev-parse HEAD)" = e05f4312d3f28aa621157610584a4870406cb6d3
# MAVROS uses MAVLink. No Micro XRCE-DDS, optical flow or video stream plugins.
sed -i -E '/^CONFIG_MODULES_(UXRCE_DDS_CLIENT|SIMULATION_GZ_PLUGINS)=/d' boards/px4/sitl/default.px4board
export PYTHONPATH=/opt/px4-py GZ_DISTRO=harmonic GIT_SUBMODULES_ARE_EVIL=1
make px4_sitl_default j=4
test -x build/px4_sitl_default/bin/px4-gz_bridge
# v1.16's generated startup script still tries to configure the omitted client.
# Only remove the corresponding XRCE setup in the disposable build output.
startup=build/px4_sitl_default/etc/init.d-posix/rcS
grep -q '^uxrce_dds_client start ' "$startup"
sed -i -e '/^param set UXRCE_DDS_KEY /d' \
       -e '/^# Try to start the UXRCE-DDS Client /,/^uxrce_dds_client start /d' "$startup"
