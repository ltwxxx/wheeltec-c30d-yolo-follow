#!/usr/bin/env bash
# Run inside the Ubuntu-F distribution that hosts the existing SSH tunnel.
set -euo pipefail
repo=$(cd "$(dirname "$0")/.." && pwd)
dest="$HOME/.local/share/wheeltec-paper-track"
units="$HOME/.config/systemd/user"
mkdir -p "$dest/templates" "$units"
python3 -m venv "$dest/venv"
"$dest/venv/bin/python" -m pip install -r "$repo/requirements/paper-tracking.txt"
for module in paper_stream paper_dataset paper_tracking paper_motion edge_detector follow_settings runtime_paths; do
    install -m 644 "$repo/src/$module.py" "$dest/$module.py"
done
install -m 644 "$repo/web/templates/paper.html" "$dest/templates/paper.html"
install -m 644 "$repo/models/yolo26n-crumpled-paper/paper-gpu-512x384.onnx" "$dest/paper-gpu-512x384.onnx"
# For pip-supplied CUDA/cuDNN, point this at the site-packages/nvidia directory.
if [[ -n ${WHEELTEC_CUDA_LIB_DIR:-} ]]; then
    libs=$(find "$WHEELTEC_CUDA_LIB_DIR" -mindepth 2 -maxdepth 2 -type d -name lib | sort | paste -sd:)
    [[ -n "$libs" ]] || { echo "No CUDA libraries under $WHEELTEC_CUDA_LIB_DIR" >&2; exit 1; }
    printf 'LD_LIBRARY_PATH=%s:/usr/lib/wsl/lib\n' "$libs" > "$dest/cuda.env"
fi
cat > "$units/wheeltec-paper-tracker.service" <<'UNIT'
[Unit]
Description=Wheeltec paper ball visual tracking on the local GPU

[Service]
EnvironmentFile=-%h/.local/share/wheeltec-paper-track/cuda.env
WorkingDirectory=%h/.local/share/wheeltec-paper-track
ExecStart=%h/.local/share/wheeltec-paper-track/venv/bin/python -u %h/.local/share/wheeltec-paper-track/paper_stream.py --model %h/.local/share/wheeltec-paper-track/paper-gpu-512x384.onnx
Restart=on-failure
RestartSec=4

[Install]
WantedBy=default.target
UNIT
systemctl --user daemon-reload
systemctl --user enable wheeltec-paper-tracker.service
systemctl --user restart wheeltec-paper-tracker.service
