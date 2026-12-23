#!/usr/bin/env bash
# Downloads the YOLOv8n model compiled for the i.MX 95 Neutron NPU and extracts
# its class names. The model is AGPL-3.0 licensed and is not part of this
# repository (see THIRD_PARTY_LICENSES.md). Source: huggingface.co/EdgeFirst/yolov8-det
set -euo pipefail

revision=7fb4413528af0e22c489e7b85839df6e21fa221f
file=yolov8n-det-int8-smart.imx95.tflite
sha256=f7b70160f8e62ecac17b0bc155aa1df3e4e6503677956371e3567680510ac9fc
url="https://huggingface.co/EdgeFirst/yolov8-det/resolve/$revision/imx95/$file"
dir="${MODEL_DIR:-$HOME/.local/share/navq95_vision/models}"
model="$dir/$file"
labels="$dir/labels.txt"

verified() { [ -f "$model" ] && echo "$sha256  $model" | sha256sum -c --quiet >/dev/null 2>&1; }

case "${1:-}" in
  install)
    mkdir -p "$dir"
    if verified; then
      echo "Model already present: $model"
    else
      echo "Downloading $file (3 MB, license AGPL-3.0)"
      curl -fsSL -o "$model.part" "$url"
      echo "$sha256  $model.part" | sha256sum -c --quiet
      mv "$model.part" "$model"
    fi
    # The class names are stored inside the model file.
    python3 - "$model" "$labels" <<'PY'
import sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as z:
    open(sys.argv[2], 'wb').write(z.read('labels.txt'))
PY
    echo "Class names: $labels ($(wc -l < "$labels"))"
    ;;
  uninstall)
    rm -f "$model" "$model.part" "$labels"
    rmdir "$dir" "$(dirname "$dir")" 2>/dev/null || true
    echo "Model removed."
    ;;
  status)
    if verified; then echo "Model: $model"; else echo "Model: missing"; fi
    ;;
  *) echo "Usage: $0 install|status|uninstall" >&2; exit 2 ;;
esac
