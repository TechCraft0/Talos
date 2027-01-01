#!/usr/bin/env bash
# Start the visible Town10HD server first. Use a Python environment with
# CARLA 1.0, TensorRT 10, NumPy, OpenCV, SciPy, FilterPy, matplotlib and psutil.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
models="${TALOS_MODELS:?Set TALOS_MODELS to the directory containing the local TensorRT engines}"
out="${1:-$root/target/lap-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
cargo build --locked --manifest-path "$root/Cargo.toml" -p talos-ffi
export TALOS_FFI_LIB="$root/target/debug/libtalos_ffi.so"
export PYTHONPATH="$root/crates/talos-ffi/python${PYTHONPATH:+:$PYTHONPATH}"
options="$(python3 -c 'import json,sys; print(json.dumps({"engine":sys.argv[1]}))' "$models/segformer/b2-sm89-fp16.engine")"
status=0
python3 "$here/talos_carla_mixed.py" --watch --model "$models/rfdetr-medium-sm89.engine" \
 --detector rfdetr-medium --tracker ocsort --motion lattice --det-confidence .24 --spawn-index 30 \
 --segmentation-engine "$models/road-yolop-sm89.engine" --road-candidate segformer_b2_trt \
 --road-candidate-options "$options" --metric-road --lidar-channels 64 --lidar-pps 320000 \
 --traffic-profile dynamic-lap --route-guidance --lap-mission "$here/talos-town10-strict-lap-mission.json" \
 --ticks 5600 --stall-after 28 --video "$out/run.mp4" --output "$out/run.json" || status=$?
python3 "$here/dynamic_lap_analysis.py" "$out/run.json" --output "$out/analysis.json"
if ((status)); then exit "$status"; fi
python3 -c 'import json,sys; sys.exit(not json.load(open(sys.argv[1]))["dynamic_acceptance"])' "$out/analysis.json"
