#!/usr/bin/env bash
set -euo pipefail

# StructScan launcher
# Target install location: /home/rpi/structscan

APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$APP_DIR"

# Optional: activate a local virtual environment if present
if [ -f "$APP_DIR/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  source "$APP_DIR/.venv/bin/activate"
elif [ -f "$APP_DIR/venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  source "$APP_DIR/venv/bin/activate"
fi

# Prefer python3
if command -v python3 >/dev/null 2>&1; then
  PY=python3
else
  PY=python
fi

exec "$PY" "$APP_DIR/main.py" "$@"
