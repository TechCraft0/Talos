#!/usr/bin/env bash
#
# One-command Talos live visualization.
#
#   ./scripts/live.sh start     # viewer + 5-node full stack, loops forever
#   ./scripts/live.sh status    # show topics / URL
#   ./scripts/live.sh stop      # stop stack and viewer
#   ./scripts/live.sh logs      # follow stack logs
#
# Use --build with start after changing Rust code:
#   ./scripts/live.sh start --build
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PATH="$HOME/.local/bin:$PATH"

CONTAINER=talos-live-stack
IMAGE=talos-sim:v0.3.0
URL='http://127.0.0.1:9090/?url=rerun%2Bhttp%3A%2F%2F127.0.0.1%3A9876%2Fproxy'
VIEWER_LOG=/tmp/talos_rerun_server.log
NATIVE_LOG=/tmp/talos_rerun_native.log
STACK_LOG=/tmp/talos_live_stack.log

die() { echo "ERROR: $*" >&2; exit 1; }

port_open() {
    (exec 3<>"/dev/tcp/127.0.0.1/$1") >/dev/null 2>&1
}

install_rerun() {
    if command -v rerun >/dev/null 2>&1; then
        return
    fi
    command -v pipx >/dev/null 2>&1 || die "rerun 未安装，且没有 pipx"
    echo "安装 rerun-sdk 0.28.2 ..."
    pipx install rerun-sdk==0.28.2
}

start_viewer() {
    install_rerun
    if port_open 9876; then
        echo "Viewer 已在 127.0.0.1:9876 运行，复用"
    else
        echo "启动 Rerun Viewer ..."
        nohup env DISPLAY="${DISPLAY:-}" rerun \
            --serve-web --web-viewer-port 9090 --port 9876 \
            --memory-limit=75% --server-memory-limit=512MB \
            --expect-data-soon >"$VIEWER_LOG" 2>&1 &
        echo $! >/tmp/talos_rerun_server.pid
        for _ in $(seq 1 50); do
            port_open 9876 && break
            sleep 0.2
        done
        port_open 9876 || { tail -20 "$VIEWER_LOG" >&2; die "Viewer 未能监听 9876"; }
    fi

    if [[ -n "${DISPLAY:-}" ]] &&
       ! pgrep -f 'rerun --connect rerun\+http://127\.0\.0\.1:9876/proxy' >/dev/null; then
        echo "打开原生 Rerun 窗口（DISPLAY=$DISPLAY）..."
        nohup env DISPLAY="$DISPLAY" rerun \
            --connect rerun+http://127.0.0.1:9876/proxy \
            --memory-limit=75% >"$NATIVE_LOG" 2>&1 &
        echo $! >/tmp/talos_rerun_native.pid
    fi
}

build_release() {
    echo "构建 release 二进制（增量）..."
    docker compose run --rm -T sim \
        bash -lc 'cd /workspace && cargo build --release --workspace' >/tmp/talos_live_build.log 2>&1 ||
        { tail -30 /tmp/talos_live_build.log >&2; die "release 构建失败"; }
}

start_stack() {
    if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        echo "全栈容器已在运行，复用"
        return
    fi
    docker rm -f "$CONTAINER" >/dev/null 2>&1 || true

    echo "启动 5 节点全栈 ..."
    docker run -d --init --network host --gpus all --name "$CONTAINER" \
        --shm-size=2gb --cap-add SYS_NICE \
        --ulimit rtprio=99 --ulimit memlock=-1 \
        --tmpfs /tmp:rw,size=2g \
        -e ORT_DYLIB_PATH=/workspace/data/ort-gpu/lib/libonnxruntime.so \
        -e LD_LIBRARY_PATH=/workspace/data/ort-gpu/lib:/usr/local/nvidia/lib:/usr/local/nvidia/lib64 \
        -v "$ROOT:/workspace" \
        -v talos_cargo-target:/workspace/target \
        -w /workspace "$IMAGE" \
        bash -lc 'exec ./target/release/talos launch config/launch_m2dgr_live.toml' \
        >/dev/null

    local ready=0
    for _ in $(seq 1 100); do
        if docker exec -u only -e HOME=/home/only "$CONTAINER" \
            ./target/release/talos list 2>/dev/null | grep -q '/perception/bboxes_2d'; then
            ready=1
            break
        fi
        sleep 0.2
    done
    [[ $ready -eq 1 ]] || { docker logs --tail 30 "$CONTAINER" >&2; die "节点未能全部上线"; }
}

show_summary() {
    echo
    echo "Talos 全栈已启动（bag_player --loop + 3 个算法节点 + talos_viz）"
    if port_open 9090; then
        echo "Viewer: $URL"
    else
        echo "Viewer: 原生窗口（Web Viewer 未监听 9090）"
    fi
    echo "状态:   ./scripts/live.sh status"
    echo "停止:   ./scripts/live.sh stop"
}

check_assets() {
    local bag=data/m2dgr/door_02.bag
    [[ -f "$bag" ]] || die "缺少回放数据: $ROOT/$bag
获取方式: 将 door_02.bag 放到该路径"
    local model=data/models/rfdetr-medium.onnx
    [[ -f "$model" ]] || die "缺少 RF-DETR 模型: $ROOT/$model
获取方式: 手动放置或从 RF-DETR 权重导出 rfdetr-medium.onnx；fetch_vision_assets.sh 只下载 YOLOv8n"
    [[ -f data/ort-gpu/lib/libonnxruntime.so ]] || die "缺少 CUDA ONNX Runtime: $ROOT/data/ort-gpu/lib/libonnxruntime.so
获取方式: ./scripts/fetch_vision_assets.sh --gpu"
    [[ -f data/ort-gpu/lib/libcudnn.so.9 ]] || die "缺少 cuDNN: $ROOT/data/ort-gpu/lib/libcudnn.so.9
获取方式: ./scripts/fetch_vision_assets.sh --gpu"
    docker image inspect "$IMAGE" >/dev/null 2>&1 || die "缺少 Docker 镜像 $IMAGE；请先构建 sim 镜像（docker compose build sim）"
    local missing=()
    for binary in talos bag_player lidar_perception lidar_tracker vision_detector talos_viz; do
        docker run --rm --entrypoint test -v talos_cargo-target:/workspace/target "$IMAGE" \
            -x "/workspace/target/release/$binary" || missing+=("$binary")
    done
    if [[ ${#missing[@]} -gt 0 ]]; then
        die "缺少 release 二进制: ${missing[*]}
构建方式: cargo build --release --workspace（或 ./scripts/live.sh start --build）"
    fi
}

cmd_start() {
    if [[ "${1:-}" == "--build" ]]; then
        build_release
    fi
    check_assets
    start_viewer
    start_stack
    show_summary
}

cmd_stop() {
    if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        echo "停止全栈 ..."
        docker stop -t 15 "$CONTAINER" >/dev/null 2>&1 || docker kill "$CONTAINER" >/dev/null 2>&1 || true
        docker rm -f "$CONTAINER" >/dev/null 2>&1 || true
    fi
    pkill -f 'rerun --serve-web --web-viewer-port 9090 --port 9876' 2>/dev/null || true
    pkill -f 'rerun --connect rerun\+http://127\.0\.0\.1:9876/proxy' 2>/dev/null || true
    echo "已停止全栈与 Viewer"
}

cmd_status() {
    if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
        echo "全栈未运行"
        return 1
    fi
    echo "全栈运行中 ($(docker inspect -f '{{.State.StartedAt}}' "$CONTAINER"))"
    docker exec -u only -e HOME=/home/only "$CONTAINER" ./target/release/talos list
    echo
    if port_open 9090; then echo "Viewer: $URL"; else echo "Viewer: 原生窗口"; fi
}

case "${1:-start}" in
    start) shift || true; cmd_start "${1:-}" ;;
    stop) cmd_stop ;;
    restart) cmd_stop; cmd_start --build ;;
    status) cmd_status ;;
    logs) docker logs -f --tail 50 "$CONTAINER" ;;
    *) die "用法: ./scripts/live.sh {start [--build]|stop|restart|status|logs}" ;;
esac
