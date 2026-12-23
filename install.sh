#!/usr/bin/env bash
# Installer for the NavQ95 vision processing. Run on the board as the normal user (not
# with sudo); the modules call sudo themselves where root is needed.
# Needs the basic setup from navq95_setup.
#
# Usage: ./install.sh [install|status|uninstall]
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
action="${1:-install}"

case "$action" in
  install|status|uninstall) ;;
  *) echo "Usage: $0 [install|status|uninstall]" >&2; exit 2 ;;
esac

if [ "$(id -u)" -eq 0 ]; then
  echo "Run this as the normal user, not as root." >&2
  exit 1
fi

modules=("$here"/modules/*.sh)
# Uninstall in reverse order, so later steps are removed before what they build on.
if [ "$action" = uninstall ]; then
  mapfile -t modules < <(printf '%s\n' "${modules[@]}" | sort -r)
fi

for module in "${modules[@]}"; do
  echo "== $(basename "$module" .sh): $action"
  bash "$module" "$action"
done
