#!/bin/bash
# Ubuntu-F only. Reuse the CUDA runtime installed by install-gpu-passage.sh.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
dir="$HOME/.local/share/wheeltec-explore"
units="$HOME/.config/systemd/user"
passage="$HOME/.local/share/wheeltec-passage"
blobs="$HOME/.ollama/models/blobs"
bin="$passage/llama-b12926/llama-b12926"
cuda="$passage/ollama-0.20.7/lib/ollama/cuda_v12"
model=061f191bfc4acb2b1d0dde72e8dd930882aff3782072c2ab1fa6ca0663e53a16
projector=85aa79666ee786bcc4fe69ac343db5ad468b71ad6272c12bfd8dfb29a8bdf18a
mkdir -p "$dir" "$units" "$blobs"
fetch() {
    local file="$blobs/sha256-$1"
    if [[ ! -e "$file" ]]; then
        curl --proto '=https' -fsSL -C - --retry 5 --retry-all-errors --connect-timeout 12 \
            "https://registry.ollama.ai/v2/library/qwen3-vl/blobs/sha256:$1" -o "$file.next"
        echo "$1  $file.next" | sha256sum --check
        mv "$file.next" "$file"
    else
        echo "$1  $file" | sha256sum --check
    fi
}

install_controls() {
    for module in model_power exploration_service; do
        install -m 0644 "$root/src/$module.py" "$dir/$module.py"
    done
    (cd "$dir"; "$dir/venv/bin/python" -B -c 'import exploration_service, waitress')
    # Keep the control service alive. Starting the workstation or restarting
    # dependencies must not silently reclaim VRAM after a manual pause.
    for unit in wheeltec-vlm-engine wheeltec-explore-vlm wheeltec-gpu-passage; do
        local dropin="$units/$unit.service.d"
        mkdir -p "$dropin"
        printf '%s\n' '[Unit]' 'ConditionPathExists=!%h/.config/wheeltec-follow/vlm.paused' > "$dropin/40-model-power.conf"
    done
    systemctl --user daemon-reload
}

if [[ ${1:-} == --power-only ]]; then
    test -x "$dir/venv/bin/python"
    test -f "$units/wheeltec-explore.service"
    install_controls
    systemctl --user restart wheeltec-explore.service
    exit 0
fi

if [[ ${1:-} != --worker-only ]]; then
    test -x "$bin/llama-server"
    if [[ ! -e "$cuda/libcublas.so.12" ]]; then
        cuda=$(dirname "$(find "$passage/cuda" -name 'libcublas.so.12*' -print -quit)")
    fi
    fetch "$model"
    fetch "$projector"
    cat > "$units/wheeltec-explore-vlm.service" <<EOF
[Unit]
Description=Wheeltec exploration Qwen3-VL 8B Q8
StartLimitIntervalSec=120
StartLimitBurst=3
[Service]
Environment="LD_LIBRARY_PATH=$bin:$cuda:/usr/lib/wsl/lib"
ExecStart="$bin/llama-server" -m "$blobs/sha256-$model" --mmproj "$blobs/sha256-$projector" --alias qwen3-vl:8b-instruct-q8_0 --device CUDA0 -ngl 99 -c 4096 -np 1 -fa on --load-mode none --sleep-idle-seconds 600 --host 127.0.0.1 --port 11438
Restart=on-failure
RestartSec=10
[Install]
WantedBy=default.target
EOF
fi
export PATH="$HOME/.local/bin:$PATH"
if command -v uv >/dev/null; then
    if [[ ! -x "$dir/venv/bin/python" ]]; then uv venv --python /usr/bin/python3 "$dir/venv"; fi
    uv pip install --python "$dir/venv/bin/python" -r "$root/requirements/exploration.txt"
else
    python3 -m venv "$dir/venv"
    "$dir/venv/bin/python" -m pip install -r "$root/requirements/exploration.txt"
fi
for module in room_grid lab_exploration; do
    install -m 0644 "$root/src/$module.py" "$dir/$module.py"
done
cat > "$units/wheeltec-explore.service" <<EOF
[Unit]
Description=Wheeltec frontier preview and local model power
[Service]
Environment=OPENBLAS_NUM_THREADS=1
WorkingDirectory=$dir
ExecStart="$dir/venv/bin/python" -Bu "$dir/exploration_service.py"
Restart=on-failure
RestartSec=5
NoNewPrivileges=true
[Install]
WantedBy=default.target
EOF
install_controls
if [[ ${1:-} != --worker-only ]]; then
    systemctl --user enable wheeltec-explore-vlm.service
    if [[ ! -e "$HOME/.config/wheeltec-follow/vlm.paused" ]]; then
        systemctl --user restart wheeltec-explore-vlm.service
    fi
fi
systemctl --user enable wheeltec-explore.service
systemctl --user restart wheeltec-explore.service
