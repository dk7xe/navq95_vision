#!/usr/bin/env bash
# Copies this repository to the board and runs the installer (run on a Linux host).
#   ./deploy.sh                 install on user@compcom08
#   ./deploy.sh -k              first add your SSH public key to the board
#   ./deploy.sh status          status | install | uninstall
#   ./deploy.sh -b host -u name
set -euo pipefail

board=compcom08
user=user
setup_key=0

usage() {
  echo "Usage: $0 [-b board] [-u user] [-k] [install|status|uninstall]" >&2
  exit 2
}

while getopts 'b:u:kh' opt; do
  case "$opt" in
    b) board="$OPTARG" ;;
    u) user="$OPTARG" ;;
    k) setup_key=1 ;;
    *) usage ;;
  esac
done
shift $((OPTIND - 1))
[ $# -le 1 ] || usage
action="${1:-install}"
case "$action" in
  install|status|uninstall) ;;
  *) usage ;;
esac

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
target="$user@$board"

if [ "$setup_key" -eq 1 ]; then
  pub="$HOME/.ssh/id_ed25519.pub"
  [ -f "$pub" ] || { echo "No key at $pub. Create one with: ssh-keygen -t ed25519" >&2; exit 1; }
  ssh-copy-id -i "$pub" "$target"
fi

ssh "$target" 'mkdir -p ~/navq95_vision'
(cd "$here" && scp -r install.sh modules files src "$target:navq95_vision/")

# -t: sudo needs a terminal to ask for the password.
ssh -t "$target" "bash ~/navq95_vision/install.sh $action"
