#!/usr/bin/env bash
# Start this once inside the active runtime; connect both ports over SSH.
set -euo pipefail
export RERUN_ANALYTICS_ENABLED=false
exec rerun --serve-web --bind 127.0.0.1 --port 9876 --web-viewer-port 9090 \
    --threads 2 --server-memory-limit 256MiB
