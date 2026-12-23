#!/usr/bin/env bash
# Installs the latest MediaMTX release and its configuration, and links the
# configuration file into ~/mediamtx.
# PREFIX and SYSTEMD_DIR can point elsewhere for testing; systemctl is then not called.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
releases=https://github.com/bluenviron/mediamtx/releases
prefix="${PREFIX:-/usr/local}"
default_dir=/etc/systemd/system
systemd_dir="${SYSTEMD_DIR:-$default_dir}"
bin="$prefix/bin/mediamtx"
config="$prefix/etc/mediamtx.yml"
unit="$systemd_dir/mediamtx.service"
link="$HOME/mediamtx/mediamtx.yml"
state="$HOME/.config/navq95/vision.mediamtx"
marker='# navq95_vision: MediaMTX configuration'

live() { [ "$systemd_dir" = "$default_dir" ]; }
as_root() { if live; then sudo "$@"; else "$@"; fi; }
version() { if [ -x "$bin" ]; then "$bin" --version 2>/dev/null | head -n1; fi; }
remember() { grep -qxF "$1" "$state" 2>/dev/null || echo "$1" >> "$state"; }
added() { grep -qxF "$1" "$state" 2>/dev/null; }
# Keeps the first version of a file we replace.
backup() { if [ -e "$1" ] && [ ! -e "$1.navq95.orig" ]; then as_root cp -p "$1" "$1.navq95.orig"; fi; }

# Returns 1 if nothing was changed.
install_binary() {
  local latest tmp asset
  if ! latest="$(curl -fsSL --max-time 30 -o /dev/null -w '%{url_effective}' "$releases/latest")"; then
    [ -x "$bin" ] || { echo "GitHub is not reachable and MediaMTX is not installed." >&2; exit 1; }
    echo "GitHub is not reachable, keeping MediaMTX $(version)."
    return 1
  fi
  latest="${latest##*/}"
  if [ "$(version)" = "$latest" ]; then
    echo "MediaMTX $latest already installed."
    return 1
  fi
  tmp="$(mktemp -d)"
  asset="mediamtx_${latest}_linux_arm64.tar.gz"
  curl -fsSL -o "$tmp/$asset" "$releases/download/$latest/$asset"
  curl -fsSL -o "$tmp/checksums.sha256" "$releases/download/$latest/checksums.sha256"
  (cd "$tmp" && grep -E "[ *](\./)?$asset\$" checksums.sha256 | sha256sum -c --quiet)
  tar -xzf "$tmp/$asset" -C "$tmp" mediamtx
  if [ -e "$bin" ]; then backup "$bin"; else remember binary; fi
  as_root install -D -m 0755 "$tmp/mediamtx" "$bin"
  rm -rf "$tmp"
  echo "MediaMTX $latest installed."
}

install_config() {
  if [ -e "$config" ] && grep -qF "$marker" "$config"; then
    echo "Configuration kept: $config"
    return 1
  fi
  if [ -e "$config" ]; then backup "$config"; else remember config; fi
  as_root install -D -m 0644 "$here/files/mediamtx/mediamtx.yml" "$config"
  echo "Configuration installed: $config"
}

apply() {
  local changed=0
  mkdir -p "$(dirname "$state")" "$(dirname "$link")"
  if install_binary; then changed=1; fi
  if install_config; then changed=1; fi

  if [ ! -e "$unit" ]; then
    sed -e "s|@BIN@|$bin|" -e "s|@CONFIG@|$config|" "$here/files/mediamtx/mediamtx.service" \
      | as_root tee "$unit" >/dev/null
    remember unit
    if live; then sudo systemctl daemon-reload; fi
    changed=1
  fi

  if [ -L "$link" ] || [ ! -e "$link" ]; then
    ln -sfn "$config" "$link"
    echo "Link: $link -> $config"
  else
    echo "Warning: $link is a regular file, no link created." >&2
  fi

  if live; then
    sudo systemctl enable mediamtx.service
    if [ "$changed" = 1 ]; then sudo systemctl restart mediamtx.service; fi
    sudo systemctl start mediamtx.service
  fi
}

revert() {
  if [ -L "$link" ] && [ "$(readlink "$link")" = "$config" ]; then rm "$link"; fi
  rmdir "$(dirname "$link")" 2>/dev/null || true
  if added unit && [ -e "$unit" ]; then
    if live; then sudo systemctl disable --now mediamtx.service; fi
    as_root rm "$unit"
    if live; then sudo systemctl daemon-reload; fi
  fi
  local file kind
  for kind in binary config; do
    if [ "$kind" = binary ]; then file="$bin"; else file="$config"; fi
    if [ -e "$file.navq95.orig" ]; then
      as_root mv "$file.navq95.orig" "$file"
      echo "Restored: $file"
    elif added "$kind" && [ -e "$file" ]; then
      as_root rm "$file"
      echo "Removed: $file"
    fi
  done
  rm -f "$state"
  if live && [ -e "$unit" ]; then sudo systemctl restart mediamtx.service; fi
}

status() {
  echo "MediaMTX: $([ -x "$bin" ] && version || echo missing)"
  [ -e "$config" ] && echo "Configuration: $config" || echo "Configuration: missing"
  [ -L "$link" ] && echo "Link: $link -> $(readlink "$link")" || echo "Link: missing"
  if [ ! -e "$unit" ]; then
    echo "mediamtx.service: missing"
  elif live; then
    echo "mediamtx.service: $(systemctl is-enabled mediamtx.service || true) / $(systemctl is-active mediamtx.service || true)"
  fi
}

case "${1:-}" in
  install) apply ;;
  uninstall) revert ;;
  status) status ;;
  *) echo "Usage: $0 install|status|uninstall" >&2; exit 2 ;;
esac
