#!/usr/bin/env bash
# Builds the navq95_vision package in ~/ros2_ws and installs ~/vision/vision.sh,
# vision-bootup.service (camera streams and detection) and
# vision-image-bootup.service (ROS image of the annotated stream).
# Units of other projects that use the camera or the NPU are disabled and
# enabled again on uninstall.
# SYSTEMD_DIR can point elsewhere for testing; systemctl is then not called.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
package=navq95_vision
packages=(ros-jazzy-vision-msgs libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libcairo2-dev)
conflicts=(mipi-cam1_stream.service neutron.service)
ws="$HOME/ros2_ws"
dest="$ws/src/$package"
dir="$HOME/vision"
config="$HOME/.config/navq95/vision.yaml"
disabled="$HOME/.config/navq95/vision.disabled-units"
model_dir="${MODEL_DIR:-$HOME/.local/share/navq95_vision/models}"
services=(vision-bootup.service vision-image-bootup.service)
default_dir=/etc/systemd/system
systemd_dir="${SYSTEMD_DIR:-$default_dir}"

live() { [ "$systemd_dir" = "$default_dir" ]; }
as_root() { if live; then sudo "$@"; else "$@"; fi; }
installed() { dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null | grep -qx installed; }

install_packages() {
  local missing=() p
  for p in "${packages[@]}"; do installed "$p" || missing+=("$p"); done
  [ ${#missing[@]} -gt 0 ] || return 0
  sudo apt-get update
  sudo apt-get install -y "${missing[@]}"
}

build() {
  # The ROS setup script uses unset variables.
  set +u
  # shellcheck disable=SC1091
  . /opt/ros/jazzy/setup.bash
  set -u
  (cd "$ws" && colcon build --packages-select "$package")
}

disable_conflicts() {
  local u
  for u in "${conflicts[@]}"; do
    systemctl is-enabled -q "$u" 2>/dev/null || systemctl is-active -q "$u" || continue
    grep -qxF "$u" "$disabled" 2>/dev/null || echo "$u" >> "$disabled"
    sudo systemctl disable --now "$u"
    echo "Disabled (camera/NPU is used by vision-bootup.service): $u"
  done
}

apply() {
  [ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy is missing (navq95_setup)." >&2; exit 1; }
  [ -f "$HOME/.config/navq95/ros2.env.sh" ] || { echo "ROS environment is missing (navq95_setup)." >&2; exit 1; }
  [ -e /usr/lib/libneutron_delegate.so ] || { echo "The Neutron delegate is missing in this board image." >&2; exit 1; }
  if live; then install_packages; fi

  mkdir -p "$ws/src" "$dir" "$systemd_dir" "$(dirname "$config")"
  rm -rf "$dest"
  cp -r "$here/src/$package" "$dest"
  build
  install -m 0755 "$here/files/vision/vision.sh" "$dir/vision.sh"
  if [ -e "$config" ]; then
    echo "Configuration kept: $config"
  else
    sed "s|@MODEL_DIR@|$model_dir|g" "$here/files/vision/vision.yaml" > "$config"
  fi

  local service new changed=0
  for service in "${services[@]}"; do
    new="$dir/$service"
    sed -e "s|@USER@|$(id -un)|" -e "s|@VISION_DIR@|$dir|" "$here/files/vision/$service" > "$new"
    if ! cmp -s "$new" "$systemd_dir/$service"; then
      as_root install -m 0644 "$new" "$systemd_dir/$service"
      changed=1
    fi
    rm "$new"
  done
  if live; then
    if [ "$changed" = 1 ]; then sudo systemctl daemon-reload; fi
    disable_conflicts
    sudo systemctl enable "${services[@]}"
    sudo systemctl restart "${services[@]}"
  fi
  echo "Vision nodes installed (${services[*]})."
}

revert() {
  local service removed=0
  for service in "${services[@]}"; do
    [ -e "$systemd_dir/$service" ] || continue
    if live; then sudo systemctl disable --now "$service"; fi
    as_root rm "$systemd_dir/$service"
    removed=1
  done
  if live && [ "$removed" = 1 ]; then sudo systemctl daemon-reload; fi
  if live && [ -f "$disabled" ]; then
    local u
    while read -r u; do
      sudo systemctl enable --now "$u" && echo "Enabled again: $u"
    done < "$disabled"
    rm "$disabled"
  fi
  rm -f "$dir/vision.sh"
  if [ -d "$dir" ]; then rmdir "$dir" 2>/dev/null || echo "Kept (not empty): $dir"; fi
  # Sources changed on the board are kept, and so is the configuration.
  if [ -d "$dest" ]; then
    if diff -rq "$here/src/$package" "$dest" >/dev/null; then
      rm -rf "$dest"
    else
      echo "Kept (changed): $dest"
    fi
  fi
  rm -rf "${ws:?}/build/$package" "${ws:?}/install/$package"
  echo "Vision node removed (kept: $config and installed packages)."
}

status() {
  [ -d "$dest" ] && echo "Sources: $dest" || echo "Sources: missing"
  [ -x "$ws/install/$package/lib/$package/vision_node" ] && echo "Build: present" || echo "Build: missing"
  [ -x "$dir/vision.sh" ] && echo "Script: $dir/vision.sh" || echo "Script: missing"
  [ -f "$config" ] && echo "Configuration: $config" || echo "Configuration: missing"
  local service
  for service in "${services[@]}"; do
    if [ ! -f "$systemd_dir/$service" ]; then
      echo "$service: missing"
    elif live; then
      echo "$service: $(systemctl is-enabled "$service" || true) / $(systemctl is-active "$service" || true)"
    else
      echo "Unit: $systemd_dir/$service"
    fi
  done
}

case "${1:-}" in
  install) apply ;;
  uninstall) revert ;;
  status) status ;;
  *) echo "Usage: $0 install|status|uninstall" >&2; exit 2 ;;
esac
