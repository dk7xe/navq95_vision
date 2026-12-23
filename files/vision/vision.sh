#!/usr/bin/env bash
# Starts vision_node with the ROS environment and ~/.config/navq95/vision.yaml.
# Arguments are passed on, for example: --ros-args -p conf_threshold:=0.6
set -eo pipefail

# shellcheck disable=SC1091
. "$HOME/.config/navq95/ros2.env.sh"
# Camera pipeline of the i.MX 95 (NXP camera application note).
export LIBCAMERA_PIPELINES_MATCH_LIST='nxp/neo,imx8-isi,uvcvideo'

exec "$HOME/ros2_ws/install/navq95_vision/lib/navq95_vision/vision_node" \
  --ros-args --params-file "$HOME/.config/navq95/vision.yaml" "$@"
