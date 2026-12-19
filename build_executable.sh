#!/usr/bin/env bash
set -euo pipefail

# Build a standalone StructScan executable using PyInstaller.
# Run this on the target platform (Raspberry Pi / Linux) for a Linux binary.
#
# Usage:
#   chmod +x build_executable.sh
#   ./build_executable.sh

APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$APP_DIR"

PY=${PYTHON:-python3}

echo "==> Installing build dependency (pyinstaller)..."
"$PY" -m pip install --upgrade pip pyinstaller

echo "==> Building standalone executable..."
"$PY" -m PyInstaller \
  --noconfirm \
  --clean \
  --onefile \
  --windowed \
  --name StructScan \
  --icon "$APP_DIR/assets/structscan_icon.ico" \
  --add-data "assets:assets" \
  main.py

echo ""
echo "Build complete."
echo "Executable: $APP_DIR/dist/StructScan"
echo "Run with:   $APP_DIR/dist/StructScan"
