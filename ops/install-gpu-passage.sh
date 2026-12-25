#!/bin/bash
# Install the pinned vision engine / model in Ubuntu-F and start the operator's worker.
set -euo pipefail
ops=$(cd "$(dirname "$0")" && pwd)
runtime="$HOME/.local/share/wheeltec-passage"
units="$HOME/.config/systemd/user"
blobs="$HOME/.ollama/models/blobs"
test -s "$HOME/.config/wheeltec-follow/gpu.key"
mkdir -p "$runtime" "$units" "$blobs"
release=https://github.com/ggml-org/llama.cpp/releases/download/b12926
registry=https://registry.ollama.com/v2/library/qwen3-vl/blobs
model=3a859c4dca6883593e389a08987f04762f2a374d475cabc1538360473a72b1da
projector=70ac570fd36b65a64fbb99883c34d5196368c1cf8f63d8402802a34a0ed2b363

fetch() {
    local url=$1 file=$2 sha=$3
    if ! [[ -f "$file" ]]; then
        curl -fLsS --retry 5 --retry-all-errors --connect-timeout 8 -C - -o "$file.part" "$url"
        echo "$sha  $file.part" | sha256sum -c -
        mv "$file.part" "$file"
    else
        echo "$sha  $file" | sha256sum -c -
    fi
}
fetch "$registry/sha256:$model" "$blobs/sha256-$model" "$model"
fetch "$registry/sha256:$projector" "$blobs/sha256-$projector" "$projector"
bin="$runtime/llama-b12926/llama-b12926"
if ! [[ -x "$bin/llama-server" ]]; then
    fetch "$release/llama-b12926-bin-ubuntu-cuda-12.8-x64.tar.gz" "$runtime/engine.tar.gz" \
        20e1f269174b98e5f4ccacbfa9de029186ce69c1c146c73247efe8d0d1bf4206
    mkdir -p "$runtime/llama-b12926"
    tar -xf "$runtime/engine.tar.gz" -C "$runtime/llama-b12926"
fi
cuda="$runtime/ollama-0.20.7/lib/ollama/cuda_v12"
if ! [[ -e "$cuda/libcublas.so.12" ]]; then
    fetch "$release/cudart-llama-b12926-bin-ubuntu-cuda-12.8-x64.tar.gz" "$runtime/cuda.tar.gz" \
        17930ddfd5b37c24194b17e7a86069261ecac7ce907a8e2a9d02eb1874245d4c
    mkdir -p "$runtime/cuda"
    tar -xf "$runtime/cuda.tar.gz" -C "$runtime/cuda"
    cuda=$(dirname "$(find "$runtime/cuda" -name 'libcublas.so.12*' -print -quit)")
fi
install -m 0644 "$ops/gpu_passage.py" "$runtime/"
cat > "$units/wheeltec-vlm-engine.service" <<EOF
[Unit]
Description=Wheeltec Qwen3-VL on CUDA
[Service]
Environment="LD_LIBRARY_PATH=$bin:$cuda:/usr/lib/wsl/lib"
ExecStart="$bin/llama-server" -m "$blobs/sha256-$model" --mmproj "$blobs/sha256-$projector" --alias qwen3-vl:4b-instruct-q4_K_M --device CUDA0 -ngl 99 -c 2048 -np 1 --host 127.0.0.1 --port 11437
Restart=on-failure
RestartSec=3
[Install]
WantedBy=default.target
EOF
cat > "$units/wheeltec-gpu-passage.service" <<'EOF'
[Unit]
Description=Wheeltec GPU observation and action proposals
Wants=wheeltec-vlm-engine.service
After=wheeltec-vlm-engine.service
[Service]
ExecStart=/usr/bin/python3 -Bu %h/.local/share/wheeltec-passage/gpu_passage.py
Restart=on-failure
RestartSec=5
[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload
systemctl --user enable wheeltec-vlm-engine.service wheeltec-gpu-passage.service
if [[ -e "$HOME/.config/wheeltec-follow/vlm.paused" ]]; then
    echo "Wheeltec models are paused. Resume them from the control page."
    exit 0
fi
systemctl --user restart wheeltec-vlm-engine.service
for i in {1..120}; do
    if curl -fsS http://127.0.0.1:11437/health >/dev/null 2>&1; then break; fi
    sleep 1
done
curl -fsS http://127.0.0.1:11437/health
systemctl --user restart wheeltec-gpu-passage.service
