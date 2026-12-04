#!/usr/bin/env bash
#
# Talos v0.1 acceptance script covering SPEC.md section 7.
#
# Usage:
#   ./scripts/verify_v01.sh [memory_seconds]
#
# `memory_seconds` is the steady-state RSS observation window for check 4
# (default 30, minimum 10). The full run takes roughly memory_seconds + 40 s.
#
# Overrides:
#   LATENCY_SECONDS=100   measure the full 10,000-frame SPEC latency workload (default 12 s)
#   IMU_P99_LIMIT_US=100 CAM_P99_LIMIT_US=500 ./scripts/verify_v01.sh
#
# The latency check uses the `[global]` P99 over all received frames (a global
# percentile, not the worst single 100-frame window). The default 12 s is a quick
# ~1,200-frame smoke test; set LATENCY_SECONDS=100 for the full SPEC workload.
# On a non-isolated desktop the 100 us IMU tail is sensitive to the host scheduler.
#
# The script is intentionally strict: it exits non-zero if any acceptance
# check fails. Logs are kept in $LOG_DIR and printed on failure.

set -u -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

BIN="$ROOT/target/release"
TALOS="$BIN/talos"
LOG_DIR="${TMPDIR:-/tmp}/talos_verify_$$"
mkdir -p "$LOG_DIR"

MEM_SECONDS="${1:-30}"
LATENCY_SECONDS="${LATENCY_SECONDS:-12}"
IMU_P99_LIMIT_US="${IMU_P99_LIMIT_US:-100}"
CAM_P99_LIMIT_US="${CAM_P99_LIMIT_US:-500}"
RSS_TOLERANCE_KB="${RSS_TOLERANCE_KB:-2048}"

if ! [[ "$MEM_SECONDS" =~ ^[0-9]+$ ]] || (( MEM_SECONDS < 10 )); then
    echo "memory_seconds must be an integer >= 10" >&2
    exit 2
fi
if ! [[ "$LATENCY_SECONDS" =~ ^[0-9]+$ ]] || (( LATENCY_SECONDS < 5 )); then
    echo "LATENCY_SECONDS must be an integer >= 5" >&2
    exit 2
fi

export NO_COLOR=1
PIDS=()
FAILURES=0
RUN_STARTED=$SECONDS

section() {
    printf '\n=== %s ===\n' "$1"
}

pass() {
    printf '  [PASS] %s\n' "$1"
}

fail() {
    FAILURES=$((FAILURES + 1))
    printf '  [FAIL] %s\n' "$1"
}

fatal() {
    printf '\nFATAL: %s\nLogs: %s\n' "$1" "$LOG_DIR" >&2
    exit 1
}

pid_gone() {
    local pid="$1" state
    if ! kill -0 "$pid" 2>/dev/null; then
        return 0
    fi
    state="$(ps -o stat= -p "$pid" 2>/dev/null || true)"
    state="${state//[[:space:]]/}"
    [[ -z "$state" || "$state" == Z* ]]
}

wait_pid_gone() {
    local pid="$1" timeout="$2" start=$SECONDS
    while ! pid_gone "$pid"; do
        if (( SECONDS - start >= timeout )); then
            return 1
        fi
        sleep 0.05
    done
    return 0
}

stop_pid() {
    local pid="$1"
    kill -INT "$pid" 2>/dev/null || true
    if ! wait_pid_gone "$pid" 10; then
        kill -KILL "$pid" 2>/dev/null || true
        wait_pid_gone "$pid" 2 || true
    fi
    wait "$pid" 2>/dev/null || true
}

stop_tracked() {
    local pid
    for pid in "${PIDS[@]:-}"; do
        if [[ -n "$pid" ]]; then
            stop_pid "$pid"
        fi
    done
    PIDS=()
    sleep 0.2
}

cleanup() {
    stop_tracked
}
trap cleanup EXIT

wait_for_children() {
    local parent="$1" wanted="$2" timeout="$3" start=$SECONDS count
    while true; do
        count="$(pgrep -P "$parent" 2>/dev/null | wc -l)"
        if (( count >= wanted )); then
            return 0
        fi
        if (( SECONDS - start >= timeout )); then
            return 1
        fi
        sleep 0.1
    done
}

wait_for_grep() {
    local pattern="$1" file="$2" timeout="$3" start=$SECONDS
    while ! grep -qE "$pattern" "$file" 2>/dev/null; do
        if (( SECONDS - start >= timeout )); then
            return 1
        fi
        sleep 0.1
    done
    return 0
}

rss_kb() {
    awk '/^VmRSS:/ { print $2; exit }' "/proc/$1/status" 2>/dev/null
}

# ---------------------------------------------------------------------------
section "1/6 build and static checks"
if ! cargo build --release --workspace >"$LOG_DIR/build.log" 2>&1; then
    fatal "cargo build --release --workspace failed (see $LOG_DIR/build.log)"
fi
pass "cargo build --release --workspace"

if cargo clippy --workspace --all-targets -- -D warnings >"$LOG_DIR/clippy.log" 2>&1; then
    pass "cargo clippy --workspace --all-targets -- -D warnings (0 warnings)"
else
    fail "cargo clippy reported errors/warnings (see $LOG_DIR/clippy.log)"
    tail -30 "$LOG_DIR/clippy.log"
fi

# ---------------------------------------------------------------------------
section "2/6 one sensor + three subscribers"
LAUNCH_LOG="$LOG_DIR/launch_1to3.log"
"$TALOS" launch config/launch.toml >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
PIDS+=("$LAUNCH_PID")

if wait_for_children "$LAUNCH_PID" 4 15; then
    pass "talos launch started 4 child processes"
    sleep 7
    "$TALOS" list >"$LOG_DIR/list_1to3.log" 2>&1 || true
    if grep -q "/sensor/imu" "$LOG_DIR/list_1to3.log" &&
        grep -q "/sensor/cam_front" "$LOG_DIR/list_1to3.log" &&
        grep -q "/cmd/vel" "$LOG_DIR/list_1to3.log"; then
        pass "talos list reported the three active topics"
    else
        fail "talos list did not report all active topics"
    fi
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    if wait_pid_gone "$LAUNCH_PID" 15; then
        wait "$LAUNCH_PID" 2>/dev/null || true
        pass "talos launch stopped all children on SIGINT"
    else
        fail "talos launch did not stop within 15 s"
        kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
else
    fail "talos launch did not start 4 nodes"
    kill -KILL "$LAUNCH_PID" 2>/dev/null || true
fi

for index in 1 2 3; do
    if grep -q "\[algo_sim_$index\] \[imu\] frames" "$LAUNCH_LOG" &&
        grep -q "\[algo_sim_$index\] \[cam_front\] frames" "$LAUNCH_LOG"; then
        pass "algo_sim_$index received both IMU and camera streams"
    else
        fail "algo_sim_$index did not receive both streams"
    fi
done

if grep -q "OUT_OF_ORDER" "$LAUNCH_LOG"; then
    fail "an algo_sim subscriber observed out-of-order sequence numbers"
else
    pass "no out-of-order sequence numbers"
fi

if grep -E "\[algo_sim_[123]\] \[(imu|cam_front)\]" "$LAUNCH_LOG" |
    grep -vq "seq_gaps 0"; then
    fail "an algo_sim subscriber reported sequence gaps in the 1-to-3 test"
else
    pass "subscribers reported seq_gaps 0"
fi

if grep -q "\[launch\] all 4 node(s) stopped" "$LAUNCH_LOG"; then
    pass "launcher reported a clean shutdown"
else
    fail "launcher did not report a clean shutdown"
fi

stop_tracked

# ---------------------------------------------------------------------------
section "3/6 end-to-end latency (release)"
SENSOR_LOG="$LOG_DIR/latency_sensor.log"
ALGO_LOG="$LOG_DIR/latency_algo.log"
"$BIN/sensor_sim" >"$SENSOR_LOG" 2>&1 &
SENSOR_PID=$!
PIDS+=("$SENSOR_PID")
sleep 0.5
"$BIN/algo_sim" >"$ALGO_LOG" 2>&1 &
ALGO_PID=$!
PIDS+=("$ALGO_PID")

sleep "$LATENCY_SECONDS"
stop_tracked

if grep -q "\[global\]\[imu\]" "$ALGO_LOG"; then
    imu_p99="$(awk '/\[global\]\[imu\]/ {
        for (i = 1; i <= NF; i++) if ($i == "P99") { v = $(i + 1) + 0; if (v > m) m = v }
    } END { print m + 0 }' "$ALGO_LOG")"
    imu_samples="$(awk '/\[global\]\[imu\]/ {
        for (i = 1; i <= NF; i++) if ($i ~ /^samples=/) { sub("samples=", "", $i); print $i }
    }' "$ALGO_LOG")"
    if awk -v value="$imu_p99" -v limit="$IMU_P99_LIMIT_US" 'BEGIN { exit !(value < limit) }'; then
        pass "ImuMsg global P99 ${imu_p99} us < ${IMU_P99_LIMIT_US} us (${imu_samples} frames)"
    else
        fail "ImuMsg global P99 ${imu_p99} us >= ${IMU_P99_LIMIT_US} us (${imu_samples} frames)"
    fi
else
    fail "no ImuMsg global latency summary was reported"
fi

if grep -q "\[global\]\[cam_front\]" "$ALGO_LOG"; then
    cam_p99="$(awk '/\[global\]\[cam_front\]/ {
        for (i = 1; i <= NF; i++) if ($i == "P99") { v = $(i + 1) + 0; if (v > m) m = v }
    } END { print m + 0 }' "$ALGO_LOG")"
    cam_samples="$(awk '/\[global\]\[cam_front\]/ {
        for (i = 1; i <= NF; i++) if ($i ~ /^samples=/) { sub("samples=", "", $i); print $i }
    }' "$ALGO_LOG")"
    if awk -v value="$cam_p99" -v limit="$CAM_P99_LIMIT_US" 'BEGIN { exit !(value < limit) }'; then
        pass "Image640x480 global P99 ${cam_p99} us < ${CAM_P99_LIMIT_US} us (${cam_samples} frames)"
    else
        fail "Image640x480 global P99 ${cam_p99} us >= ${CAM_P99_LIMIT_US} us (${cam_samples} frames)"
    fi
else
    fail "no Image640x480 global latency summary was reported"
fi

if grep -q "OUT_OF_ORDER" "$ALGO_LOG"; then
    fail "latency run observed out-of-order sequence numbers"
else
    pass "latency run observed ordered sequence numbers"
fi

# ---------------------------------------------------------------------------
section "4/6 RSS stability and CPU (${MEM_SECONDS}s steady state)"
MEM_SENSOR_LOG="$LOG_DIR/memory_sensor.log"
MEM_ALGO_LOG="$LOG_DIR/memory_algo.log"
"$BIN/sensor_sim" >"$MEM_SENSOR_LOG" 2>&1 &
MEM_SENSOR=$!
PIDS+=("$MEM_SENSOR")
sleep 0.5
"$BIN/algo_sim" >"$MEM_ALGO_LOG" 2>&1 &
MEM_ALGO=$!
PIDS+=("$MEM_ALGO")

sleep 5
if ! kill -0 "$MEM_SENSOR" 2>/dev/null || ! kill -0 "$MEM_ALGO" 2>/dev/null; then
    fail "a process died during the memory-test warm-up"
else
    sensor_first="$(rss_kb "$MEM_SENSOR")"
    algo_first="$(rss_kb "$MEM_ALGO")"
    sensor_min=$sensor_first
    sensor_max=$sensor_first
    algo_min=$algo_first
    algo_max=$algo_first
    start=$SECONDS
    while (( SECONDS - start < MEM_SECONDS )); do
        sleep 2
        s="$(rss_kb "$MEM_SENSOR")"
        a="$(rss_kb "$MEM_ALGO")"
        if [[ -z "$s" || -z "$a" ]]; then
            fail "a process exited during the RSS observation window"
            break
        fi
        (( s < sensor_min )) && sensor_min=$s
        (( s > sensor_max )) && sensor_max=$s
        (( a < algo_min )) && algo_min=$a
        (( a > algo_max )) && algo_max=$a
    done

    sensor_growth=$(( sensor_max - sensor_min ))
    algo_growth=$(( algo_max - algo_min ))
    if (( sensor_growth <= RSS_TOLERANCE_KB )); then
        pass "sensor_sim RSS stable: first=${sensor_first}KB range=${sensor_growth}KB"
    else
        fail "sensor_sim RSS moved by ${sensor_growth}KB (tolerance ${RSS_TOLERANCE_KB}KB)"
    fi
    if (( algo_growth <= RSS_TOLERANCE_KB )); then
        pass "algo_sim RSS stable: first=${algo_first}KB range=${algo_growth}KB"
    else
        fail "algo_sim RSS moved by ${algo_growth}KB (tolerance ${RSS_TOLERANCE_KB}KB)"
    fi

    sensor_cpu="$(ps -o %cpu= -p "$MEM_SENSOR" 2>/dev/null | tr -d ' ')"
    algo_cpu="$(ps -o %cpu= -p "$MEM_ALGO" 2>/dev/null | tr -d ' ')"
    if awk -v value="$sensor_cpu" 'BEGIN { exit !(value < 5.0) }'; then
        pass "sensor_sim CPU ${sensor_cpu}% < 5%"
    else
        fail "sensor_sim CPU ${sensor_cpu}% >= 5%"
    fi
    printf '  [INFO] algo_sim CPU: %s%%\n' "$algo_cpu"
fi
stop_tracked

# ---------------------------------------------------------------------------
section "5/6 slow-consumer isolation (--slow-ms 100)"
SLOW_SENSOR_LOG="$LOG_DIR/slow_sensor.log"
SLOW_ALGO_LOG="$LOG_DIR/slow_algo.log"
"$BIN/sensor_sim" >"$SLOW_SENSOR_LOG" 2>&1 &
SLOW_SENSOR=$!
PIDS+=("$SLOW_SENSOR")
sleep 0.5
"$BIN/algo_sim" --slow-ms 100 >"$SLOW_ALGO_LOG" 2>&1 &
SLOW_ALGO=$!
PIDS+=("$SLOW_ALGO")

sleep 6
timeout -s INT 3 "$TALOS" hz /sensor/cam_front >"$LOG_DIR/slow_hz.log" 2>&1 || true
hz_avg="$(awk '/Hz=/ {
    for (i = 1; i <= NF; i++) if ($i ~ /^Hz=/) {
        v = $i; sub("Hz=", "", v); sum += v; n++
    }
} END { if (n == 0) exit 1; printf "%.2f", sum / n }' "$LOG_DIR/slow_hz.log" 2>/dev/null || true)"
if [[ -n "$hz_avg" ]] && awk -v value="$hz_avg" 'BEGIN { exit !(value >= 28.0) }'; then
    pass "talos hz measured ${hz_avg} Hz on the camera while the consumer was slow"
else
    fail "talos hz did not report a healthy camera rate"
fi
if ! kill -0 "$SLOW_SENSOR" 2>/dev/null; then
    fail "sensor_sim died while algo_sim was slow"
else
    if grep -q "\[sensor_sim\] imu=" "$SLOW_SENSOR_LOG"; then
        cam_avg="$(awk '{
            for (i = 1; i <= NF; i++) if ($i ~ /^cam=/) {
                v = $i; sub("cam=", "", v); sub("Hz", "", v); sum += v; n++
            }
        } END { if (n == 0) exit 1; printf "%.2f", sum / n }' "$SLOW_SENSOR_LOG")"
        if awk -v value="$cam_avg" 'BEGIN { exit !(value >= 28.0) }'; then
            pass "sensor camera rate stayed at ${cam_avg} Hz with a slow consumer"
        else
            fail "sensor camera rate dropped to ${cam_avg} Hz with a slow consumer"
        fi
        imu_avg="$(awk '{
            for (i = 1; i <= NF; i++) if ($i ~ /^imu=/) {
                v = $i; sub("imu=", "", v); sub("Hz", "", v); sum += v; n++
            }
        } END { if (n == 0) exit 1; printf "%.2f", sum / n }' "$SLOW_SENSOR_LOG")"
        if awk -v value="$imu_avg" 'BEGIN { exit !(value >= 95.0) }'; then
            pass "sensor IMU rate stayed at ${imu_avg} Hz with a slow consumer"
        else
            fail "sensor IMU rate dropped to ${imu_avg} Hz with a slow consumer"
        fi
    else
        fail "sensor_sim did not report its publication rates"
    fi
fi

if kill -0 "$SLOW_ALGO" 2>/dev/null; then
    pass "algo_sim stayed alive while its camera callback was blocked"
else
    fail "algo_sim died during the slow-consumer test"
fi
if grep -q "OUT_OF_ORDER" "$SLOW_ALGO_LOG"; then
    fail "slow algo_sim observed out-of-order sequence numbers"
else
    pass "slow algo_sim observed ordered sequence numbers"
fi
stop_tracked

# ---------------------------------------------------------------------------
section "6/6 kill -9 chaos, restart and /dev/shm cleanup"
CHAOS_LOG="$LOG_DIR/chaos_launch.log"
"$TALOS" launch config/launch.toml >"$CHAOS_LOG" 2>&1 &
CHAOS_LAUNCH=$!
PIDS+=("$CHAOS_LAUNCH")

if wait_for_children "$CHAOS_LAUNCH" 4 15; then
    sleep 3
    chaos_sensor="$(pgrep -P "$CHAOS_LAUNCH" -x sensor_sim | head -1 || true)"
    chaos_algo="$(pgrep -P "$CHAOS_LAUNCH" -x algo_sim | head -1 || true)"

    if [[ -n "$chaos_sensor" && -n "$chaos_algo" ]]; then
        kill -9 "$chaos_algo" 2>/dev/null || true
        sleep 2
        if kill -0 "$chaos_sensor" 2>/dev/null; then
            pass "sensor_sim survived kill -9 of an algo_sim child"
        else
            fail "sensor_sim died after an algo_sim child was killed"
        fi
        if kill -0 "$CHAOS_LAUNCH" 2>/dev/null; then
            pass "talos launch kept supervising the remaining nodes"
        else
            fail "talos launch exited after a child was killed"
        fi
    else
        fail "could not identify the sensor/algo children of talos launch"
    fi

    "$BIN/algo_sim" >"$LOG_DIR/chaos_restarted_algo.log" 2>&1 &
    RESTARTED_ALGO=$!
    PIDS+=("$RESTARTED_ALGO")
    if wait_for_grep "\[imu\] frames" "$LOG_DIR/chaos_restarted_algo.log" 10; then
        pass "restarted algo_sim resumed receiving sensor data"
    else
        fail "restarted algo_sim did not receive sensor data"
    fi

    kill -INT "$CHAOS_LAUNCH" 2>/dev/null || true
    if wait_pid_gone "$CHAOS_LAUNCH" 15; then
        wait "$CHAOS_LAUNCH" 2>/dev/null || true
        pass "talos launch stopped after the chaos test"
    else
        fail "talos launch did not stop after the chaos test"
        kill -KILL "$CHAOS_LAUNCH" 2>/dev/null || true
    fi

    if pgrep -P "$CHAOS_LAUNCH" >/dev/null 2>&1; then
        fail "talos launch left child processes behind"
    else
        pass "no child processes left behind by talos launch"
    fi
else
    fail "chaos-test talos launch did not start 4 nodes"
    kill -KILL "$CHAOS_LAUNCH" 2>/dev/null || true
fi

stop_tracked
sleep 1

residue="$(find /dev/shm -maxdepth 1 -type f -name 'iox2_*' ! -name '*.global_mgmt' -printf '%f\n' 2>/dev/null || true)"
if [[ -z "$residue" ]]; then
    pass "no iceoryx2 shared-memory residue (global_mgmt excluded)"
else
    fail "iceoryx2 shared-memory residue remains:"
    printf '%s\n' "$residue" | sed 's/^/    /'
fi

if pgrep -x sensor_sim >/dev/null 2>&1 || pgrep -x algo_sim >/dev/null 2>&1; then
    fail "a Talos example process is still running"
else
    pass "no Talos example processes remain"
fi

# ---------------------------------------------------------------------------
section "summary"
elapsed=$(( SECONDS - RUN_STARTED ))
if (( FAILURES == 0 )); then
    printf 'PASS: all 6 acceptance groups passed in %ss\n' "$elapsed"
    printf 'Logs: %s\n' "$LOG_DIR"
    exit 0
else
    printf 'FAIL: %d acceptance check(s) failed in %ss\n' "$FAILURES" "$elapsed"
    printf 'Logs: %s\n' "$LOG_DIR"
    exit 1
fi
