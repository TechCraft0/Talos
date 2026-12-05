#!/usr/bin/env bash
#
# Build (if needed) and start the Talos simulation container in the background.
#
#   ./scripts/docker-start.sh            # start, building the image only if missing
#   ./scripts/docker-start.sh --build    # force a rebuild first
#
# The container keeps running with `sleep infinity`; use ./scripts/docker-shell.sh to
# enter it as the unprivileged `only` user.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if ! command -v docker >/dev/null 2>&1; then
    echo "docker: command not found" >&2
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    echo "docker daemon is not reachable (is it running / are you in the docker group?)" >&2
    exit 1
fi

force_build=0
for arg in "$@"; do
    case "$arg" in
        --build | --rebuild) force_build=1 ;;
        -h | --help)
            sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *)
            echo "unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

if (( force_build )) || ! docker image inspect talos-sim:v0.3.0 >/dev/null 2>&1; then
    echo "[talos] building talos-sim:v0.3.0 (this can take several minutes) ..."
    docker compose build
fi

image_id="$(docker image inspect -f '{{.Id}}' talos-sim:v0.3.0 2>/dev/null || true)"
container_image="$(docker inspect -f '{{.Image}}' talos-sim 2>/dev/null || true)"
container_running=0
if docker inspect -f '{{.State.Running}}' talos-sim 2>/dev/null | grep -qx true; then
    container_running=1
fi

if (( container_running )) && [[ -n "$image_id" && "$container_image" == "$image_id" ]]; then
    echo "[talos] container 'talos-sim' is already running with the current image"
else
    if (( container_running )); then
        echo "[talos] container is running an older image/config; recreating it ..."
    fi
    docker compose up -d --force-recreate sim
fi

docker compose ps sim
echo
echo "[talos] enter the container: ./scripts/docker-shell.sh   (user: only, password: 1)"
