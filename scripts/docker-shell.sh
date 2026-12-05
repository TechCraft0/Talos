#!/usr/bin/env bash
#
# Enter the running Talos simulation container as the unprivileged `only` user.
#
#   ./scripts/docker-shell.sh            # interactive shell as only (password 1 for sudo)
#   ./scripts/docker-shell.sh --root     # interactive shell as root
#
# The container is started automatically when it is not running.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

user="only"
if [[ "${1:-}" == "--root" ]]; then
    user="root"
    shift
elif [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    sed -n '2,8p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 0
fi

if ! docker inspect -f '{{.State.Running}}' talos-sim 2>/dev/null | grep -qx true; then
    echo "[talos] container is not running; starting it ..."
    "$ROOT/scripts/docker-start.sh"
fi

if [[ "$user" == "root" ]]; then
    home="/root"
else
    home="/home/only"
fi

exec_args=(-u "$user" -e "HOME=$home" -w /workspace)
# Keep stdin/TTY behaviour natural for pipes as well as interactive terminals.
if [[ ! -t 0 || ! -t 1 ]]; then
    exec_args+=(-T)
fi

exec docker compose exec "${exec_args[@]}" sim bash -l
