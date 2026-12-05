#!/usr/bin/env bash
#
# 30 s full-stack stress run: bag_player -> lidar_perception -> lidar_tracker
#                         +-> vision_detector -> talos_viz
#
# Usage (inside the container):  ./scripts/stress_all.sh
set -u
cd /workspace
export PATH=/workspace/target/release:$PATH

NODES=(bag_player lidar_perception lidar_tracker vision_detector talos_viz)
HZ="$(getconf CLK_TCK)"
rm -f /tmp/launch_all.log /tmp/all_rss_cpu.txt /tmp/all_list.txt /tmp/all_list_steady.txt \
      /tmp/all_leftovers.txt /tmp/all_zombies.txt /tmp/shm_before.txt /tmp/shm_after.txt \
      /tmp/m2dgr_all.rrd /tmp/hz__*.log

ls /dev/shm 2>/dev/null | grep '^iox2_' > /tmp/shm_before.txt || true

./target/release/talos launch config/launch_m2dgr_all.toml > /tmp/launch_all.log 2>&1 &
LP=$!

for _ in $(seq 1 100); do
    if ./target/release/talos list 2>/dev/null | grep -q '/perception/bboxes_2d'; then
        break
    fi
    sleep 0.2
done
./target/release/talos list > /tmp/all_list.txt 2>&1
sleep 2

# CPU/RSS sampler: 16 points, 2 s apart.
(
    declare -A prev rss0 rssmin rssmax
    for n in "${NODES[@]}"; do
        prev[$n]=0
        rss0[$n]=0
        rssmin[$n]=99999999
        rssmax[$n]=0
    done
    for s in $(seq 1 16); do
        line="$s"
        total_cpu=0
        total_rss=0
        for n in "${NODES[@]}"; do
            pid="$(pgrep -f "/workspace/target/release/${n}" | head -1)"
            if [[ -z "${pid:-}" || ! -r "/proc/${pid}/stat" ]]; then
                line+=" -1 -1"
                continue
            fi
            vals="$(awk '{print $14+$15, $24}' "/proc/${pid}/stat" 2>/dev/null)"
            ticks="${vals%% *}"
            pages="${vals##* }"
            rss_kb=$((pages * 4))
            if [[ ${prev[$n]} -eq 0 ]]; then
                cpu=0
            else
                cpu=$(( (ticks - prev[$n]) * 100 / (2 * HZ) ))
            fi
            prev[$n]=$ticks
            if [[ ${rss0[$n]} -eq 0 ]]; then rss0[$n]=$rss_kb; fi
            if [[ $rss_kb -lt ${rssmin[$n]} ]]; then rssmin[$n]=$rss_kb; fi
            if [[ $rss_kb -gt ${rssmax[$n]} ]]; then rssmax[$n]=$rss_kb; fi
            line+=" ${cpu} ${rss_kb}"
            total_cpu=$((total_cpu + cpu))
            total_rss=$((total_rss + rss_kb))
        done
        echo "${line} ${total_cpu} ${total_rss}" >> /tmp/all_rss_cpu.txt
        sleep 2
    done
    for n in "${NODES[@]}"; do
        echo "RSS ${n} ${rss0[$n]} ${rssmin[$n]} ${rssmax[$n]}" >> /tmp/all_rss_cpu.txt
    done
) &
SP=$!

sleep 1
for topic in /sensor/imu /sensor/cam_front /sensor/lidar /perception/obstacles \
             /perception/bboxes /perception/tracks /perception/bboxes_2d; do
    file="/tmp/hz_$(echo "$topic" | tr '/' '_').log"
    timeout -s INT -k 2 3 ./target/release/talos hz "$topic" --latency > "$file" 2>&1 || true
done
wait "$SP"

./target/release/talos list > /tmp/all_list_steady.txt 2>&1
sleep 2

kill -INT "$LP" 2>/dev/null
for _ in $(seq 1 200); do
    kill -0 "$LP" 2>/dev/null || break
    sleep 0.1
done
if kill -0 "$LP" 2>/dev/null; then kill -TERM "$LP" 2>/dev/null; fi
wait "$LP" 2>/dev/null
echo "launch_exit=$?" >> /tmp/launch_all.log

pgrep -af '/workspace/target/release/(bag_player|lidar_perception|lidar_tracker|vision_detector|talos_viz)' \
    > /tmp/all_leftovers.txt || true
ps -eo stat,ppid,pid,comm | awk '$1 ~ /^Z/' > /tmp/all_zombies.txt || true
ls /dev/shm 2>/dev/null | grep '^iox2_' > /tmp/shm_after.txt || true

cp /tmp/m2dgr_all.rrd /workspace/data/m2dgr_all.rrd 2>/dev/null || true

OUT=/workspace/data/stress_v05all
mkdir -p "$OUT"
cp /tmp/launch_all.log /tmp/all_list.txt /tmp/all_list_steady.txt /tmp/all_rss_cpu.txt \
   /tmp/all_leftovers.txt /tmp/all_zombies.txt /tmp/shm_before.txt /tmp/shm_after.txt \
   /tmp/hz_*.log "$OUT"/ 2>/dev/null || true
echo "stress run complete"
