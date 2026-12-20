#!/bin/sh
set -eu
cd "$(dirname "$0")"
python3 build.py
exec python3 server.py "$@"
