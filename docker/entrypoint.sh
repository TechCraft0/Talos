#!/usr/bin/env bash
#
# Talos simulation container entrypoint.
#
# Runs as root for a moment to prepare resources that Docker creates root-owned (the
# PM-QoS device node and the Cargo named volumes), then drops to the unprivileged `only`
# user (uid/gid 1000, matching the typical host desktop user) for the actual command.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    # Already unprivileged (e.g. `docker exec -u only`); nothing to prepare.
    exec "$@"
fi

# The real-time latency script writes to the PM-QoS device, which Docker exposes as a
# root-only char device even when `devices:` is configured.
if [ -e /dev/cpu_dma_latency ]; then
    chmod 0666 /dev/cpu_dma_latency 2>/dev/null || true
fi

# CARGO_HOME lives in the image and is root-owned; only the directory itself needs to be
# writable (the registry/git subdirectories are separate named volumes).
if [ -d /usr/local/cargo ] &&
    [ "$(stat -c '%u' /usr/local/cargo 2>/dev/null || echo 0)" != "1000" ]; then
    chown only:only /usr/local/cargo 2>/dev/null || true
fi

# Named volumes (`cargo-registry`, `cargo-git`, `cargo-target`) are root-owned when Docker
# creates them. Hand them to `only` once; subsequent starts see uid 1000 and skip the walk.
for dir in /workspace/target /usr/local/cargo/registry /usr/local/cargo/git; do
    [ -d "$dir" ] || continue
    if [ "$(stat -c '%u' "$dir" 2>/dev/null || echo 0)" != "1000" ]; then
        echo "talos-entrypoint: taking ownership of $dir (first run only)" >&2
        chown -R only:only "$dir" 2>/dev/null || true
    fi
done

export HOME=/home/only
export USER=only
export LOGNAME=only

if [ "$#" -eq 0 ]; then
    set -- bash
fi

exec gosu only "$@"
