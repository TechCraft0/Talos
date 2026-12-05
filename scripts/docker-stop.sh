#!/usr/bin/env bash
#
# Stop and remove the Talos simulation container.
#
#   ./scripts/docker-stop.sh            # keep the Cargo named volumes
#   ./scripts/docker-stop.sh --purge    # also remove cargo-registry/git/target volumes
#
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

purge=0
for arg in "$@"; do
    case "$arg" in
        --purge) purge=1 ;;
        -h | --help)
            sed -n '2,7p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *)
            echo "unknown argument: $arg" >&2
            exit 2
            ;;
    esac
done

if (( purge )); then
    echo "[talos] stopping and removing the container plus Cargo volumes ..."
    docker compose down --volumes --remove-orphans
else
    echo "[talos] stopping and removing the container (Cargo volumes are kept) ..."
    docker compose down --remove-orphans
fi
