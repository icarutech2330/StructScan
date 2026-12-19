#!/usr/bin/env bash
set -euo pipefail

# Installs the StructScan desktop launcher for the current user.
# Assumes the app lives at /home/rpi/structscan (or adjust paths below).

APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DESKTOP_SRC="$APP_DIR/StructScan.desktop"
DESKTOP_DST_DIR="$HOME/.local/share/applications"
DESKTOP_DST="$DESKTOP_DST_DIR/StructScan.desktop"

mkdir -p "$DESKTOP_DST_DIR"

# Update Exec/Icon/Path to match the actual install location
sed \
  -e "s|^Exec=.*|Exec=$APP_DIR/run_structscan.sh|" \
  -e "s|^Path=.*|Path=$APP_DIR|" \
  -e "s|^Icon=.*|Icon=$APP_DIR/assets/structscan_logo.png|" \
  "$DESKTOP_SRC" > "$DESKTOP_DST"

chmod +x "$APP_DIR/run_structscan.sh"
chmod +x "$DESKTOP_DST" || true

# Refresh desktop database if available
if command -v update-desktop-database >/dev/null 2>&1; then
  update-desktop-database "$DESKTOP_DST_DIR" || true
fi

echo "Installed desktop entry: $DESKTOP_DST"
echo "You can now launch StructScan from the application menu."
