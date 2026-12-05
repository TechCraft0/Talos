#!/usr/bin/env bash
#
# Download the ONNX assets used by examples/vision_detector:
#   * YOLOv8n ONNX model (COCO, 640x640, output [1, 84, 8400])
#   * ONNX Runtime 1.27 shared library (glibc 2.27 compatible, Ubuntu 22.04)
#
# The files land in data/models/, data/onnxruntime/ and (with --gpu) data/ort-gpu/
# (all git-ignored).
#
#   ./scripts/fetch_vision_assets.sh          # CPU runtime + model
#   ./scripts/fetch_vision_assets.sh --gpu    # also CUDA 12 / cuDNN 9 + ORT GPU
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

MODEL_URL="https://huggingface.co/s1777/yolo-v8n-onnx/resolve/main/yolov8n.onnx"
ORT_VERSION="1.27.0"
GPU="${1:-}"

mkdir -p data/models data/onnxruntime/lib

if [[ -s data/models/yolov8n.onnx ]]; then
    echo "[vision] data/models/yolov8n.onnx already present"
else
    echo "[vision] downloading YOLOv8n ONNX model ..."
    curl -fL --retry 3 -o data/models/yolov8n.onnx "$MODEL_URL"
fi

if [[ -s data/onnxruntime/lib/libonnxruntime.so ]]; then
    echo "[vision] data/onnxruntime/lib/libonnxruntime.so already present"
else
    echo "[vision] downloading ONNX Runtime ${ORT_VERSION} wheel ..."
    tmp="$(mktemp -d)"
    trap 'rm -rf "$tmp"' EXIT
    python3 -m pip download --no-deps --dest "$tmp" "onnxruntime==${ORT_VERSION}"
    wheel="$(find "$tmp" -maxdepth 1 -name 'onnxruntime-*.whl' | head -1)"
    [[ -n "$wheel" ]] || { echo "no onnxruntime wheel downloaded" >&2; exit 1; }
    unzip -q -o "$wheel" -d "$tmp/unpacked" 'onnxruntime/capi/libonnxruntime.so*'
    lib="$(find "$tmp/unpacked/onnxruntime/capi" -name 'libonnxruntime.so*' -type f | head -1)"
    [[ -n "$lib" ]] || { echo "libonnxruntime.so not found in wheel" >&2; exit 1; }
    cp -L "$lib" data/onnxruntime/lib/libonnxruntime.so
fi

ls -lh data/models/yolov8n.onnx data/onnxruntime/lib/libonnxruntime.so

if [[ "$GPU" == "--gpu" ]]; then
    mkdir -p data/ort-gpu/lib
    if [[ -s data/ort-gpu/lib/libonnxruntime.so ]]; then
        echo "[vision] data/ort-gpu/lib already present"
    else
        echo "[vision] downloading CUDA 12 + cuDNN 9 + ONNX Runtime GPU ..."
        tmp="$(mktemp -d)"
        trap 'rm -rf "$tmp"' EXIT
        python3 -m pip download --no-deps --dest "$tmp" \
            "onnxruntime-gpu==${ORT_VERSION}" \
            "nvidia-cuda-runtime-cu12==12.8.90" \
            "nvidia-cublas-cu12==12.8.4.1" \
            "nvidia-cufft-cu12==11.3.3.83" \
            "nvidia-curand-cu12==10.3.9.90" \
            "nvidia-cudnn-cu12==9.8.0.87" \
            "nvidia-cuda-runtime==13.0.48" \
            "nvidia-cublas==13.0.0.19" \
            "nvidia-cufft==12.0.0.15" \
            "nvidia-cuda-nvrtc==13.0.88" \
            "nvidia-nvjitlink==13.0.39"
        mkdir -p "$tmp/unpacked"
        for wheel in "$tmp"/*.whl; do
            unzip -q -o "$wheel" -d "$tmp/unpacked/$(basename "$wheel")"
        done
        find "$tmp/unpacked" -type f -name '*.so*' ! -name 'onnxruntime_pybind*' -exec cp -L {} data/ort-gpu/lib/ \;
        # Ensure the major-version SONAMEs expected by ORT and cuDNN exist
        # (e.g. libcudnn.so.9 -> libcudnn.so.9.8.0).
        for lib in data/ort-gpu/lib/*.so.*; do
            name="$(basename "$lib")"
            stem="${name%%.so.*}"
            rest="${name#*.so.}"
            major="${rest%%.*}"
            soname="${stem}.so.${major}"
            [[ -e "data/ort-gpu/lib/$soname" ]] || ln -sf "$name" "data/ort-gpu/lib/$soname"
        done
        if [[ -e data/ort-gpu/lib/libonnxruntime.so.1.27.0 ]]; then
            ln -sf libonnxruntime.so.1.27.0 data/ort-gpu/lib/libonnxruntime.so
        fi
    fi
    ls -lh data/ort-gpu/lib/libonnxruntime.so data/ort-gpu/lib/libcudnn.so.9 2>/dev/null || true
fi

echo "[vision] assets ready"
