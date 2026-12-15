#!/usr/bin/env bash
# Linux/Mac launcher. Port defaults to 8790 (8765 is taken on stonewall).
set -e
cd "$(dirname "$0")"
export DEPTHSCAN_PORT="${DEPTHSCAN_PORT:-8790}"
if [ ! -x .venv/bin/python ]; then
    echo "Setting up a Python environment (first run only)..."
    python3 -m venv .venv
fi
.venv/bin/python -m pip install -q --disable-pip-version-check -r requirements.txt
exec .venv/bin/python server.py
