#!/usr/bin/env bash
# Starts vision_node, or with "image" as first argument image_node, with the ROS
# environment and ~/.config/navq95/vision.yaml. Further arguments are passed on,
# for example: --ros-args -p conf_threshold:=0.6
set -eo pipefail

node=vision_node
if [ "${1:-}" = image ]; then
  node=image_node
  shift
fi

# shellcheck disable=SC1091
. "$HOME/.config/navq95/ros2.env.sh"
# Camera pipeline of the i.MX 95 (NXP camera application note).
export LIBCAMERA_PIPELINES_MATCH_LIST='nxp/neo,imx8-isi,uvcvideo'

exec "$HOME/ros2_ws/install/navq95_vision/lib/navq95_vision/$node" \
  --ros-args --params-file "$HOME/.config/navq95/vision.yaml" "$@"
