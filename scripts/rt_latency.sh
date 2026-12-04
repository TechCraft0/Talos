#!/usr/bin/env bash
#
# Run the sensor/algo latency test with SCHED_FIFO and (when available) kernel PM QoS.
#
# Run this inside the v0.3 Docker environment:
#   docker compose run --rm -T sim bash -lc './scripts/rt_latency.sh'
#
# Requires release binaries (`cargo build --release --workspace`).
# CPU selection can be overridden with SENSOR_CPU / ALGO_CPU (defaults: 16 / 20).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
BIN="${BIN:-$ROOT/target/release}"
SENSOR_CPU="${SENSOR_CPU:-16}"
ALGO_CPU="${ALGO_CPU:-20}"
RT_SECONDS="${RT_SECONDS:-15}"

SENSOR_PID=""
ALGO_PID=""
cleanup() {
    if [[ -n "$ALGO_PID" ]]; then kill -INT "$ALGO_PID" 2>/dev/null || true; fi
    if [[ -n "$SENSOR_PID" ]]; then kill -INT "$SENSOR_PID" 2>/dev/null || true; fi
    if [[ -n "$ALGO_PID" ]]; then wait "$ALGO_PID" 2>/dev/null || true; fi
    if [[ -n "$SENSOR_PID" ]]; then wait "$SENSOR_PID" 2>/dev/null || true; fi
}
trap cleanup EXIT

# Pin the deepest CPU idle state to C0 for the duration of this shell. Closing fd 9
# releases the PM-QoS request.
if [[ -e /dev/cpu_dma_latency ]]; then
    exec 9<>/dev/cpu_dma_latency
    printf '\0\0\0\0' >&9
    echo "PM QoS: C-state latency pinned to zero"
else
    echo "PM QoS: /dev/cpu_dma_latency not available; C-state tails may remain"
fi

# Start algo_sim first so its process, allocator and event loop are warm before the first
# sensor sample arrives; this avoids a multi-millisecond startup outlier in the global Max.
chrt -f 80 taskset -c "$ALGO_CPU" "$BIN/algo_sim" > /tmp/talos_rt_algo.log 2>&1 &
ALGO_PID=$!
sleep 1
chrt -f 80 taskset -c "$SENSOR_CPU" "$BIN/sensor_sim" > /tmp/talos_rt_sensor.log 2>&1 &
SENSOR_PID=$!

sleep 1
echo "sensor: $(chrt -p "$SENSOR_PID" | tr '\n' ' ')"
echo "algo:   $(chrt -p "$ALGO_PID" | tr '\n' ' ')"
sleep "$RT_SECONDS"

kill -INT "$ALGO_PID"
kill -INT "$SENSOR_PID"
wait "$ALGO_PID"
ALGO_PID=""
wait "$SENSOR_PID"
SENSOR_PID=""

echo
echo "--- end-to-end latency (global, 15 s) ---"
grep '\[global\]' /tmp/talos_rt_algo.log
echo
echo "--- IMU per-window P99 summary ---"
grep '\[imu\] frames' /tmp/talos_rt_algo.log |
    awk '{ for (i = 1; i <= NF; i++) if ($i == "P99") print $(i + 1) }' |
    sort -n |
    awk '{ a[NR] = $1 } END {
        if (NR == 0) { print "no windows"; exit 1 }
        print "windows=" NR, "min=" a[1], "median=" a[int((NR + 1) / 2)], "max=" a[NR]
    }'
echo
echo "--- sensor publication rates (tail) ---"
tail -5 /tmp/talos_rt_sensor.log
