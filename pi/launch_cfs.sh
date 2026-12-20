#!/bin/sh
set -eu
if [ "$#" -ne 1 ]; then
    echo "Usage: sh launch_cfs.sh /absolute/path/to/apollo-cfs/install" >&2
    exit 2
fi
APP_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
CPU_DIR=$(CDPATH= cd -- "$1/cpu1" && pwd)
if [ ! -x "$CPU_DIR/core-cpu1" ]; then
    echo "Missing executable: $CPU_DIR/core-cpu1. Complete mission-install first." >&2
    exit 1
fi
mkdir -p "$APP_DIR/data"
(cd "$CPU_DIR" && exec ./core-cpu1) > "$APP_DIR/data/cfs-runtime.log" 2>&1 &
CFS_PID=$!
cleanup() { kill "$CFS_PID" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
cd "$APP_DIR"
python3 server.py --backend cfs
