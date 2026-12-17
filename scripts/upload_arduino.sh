#!/usr/bin/env bash
# Compile + upload sketch Arduino (Jetson Nano -> Arduino Uno via USB).
# Jalankan: bash scripts/upload_arduino.sh [PORT]
# Default PORT=/dev/ttyUSB0. Membutuhkan arduino-cli & akses tulis ke port.

set -euo pipefail

PORT="${1:-/dev/ttyUSB0}"
PROYEK="$(cd "$(dirname "$0")/.." && pwd)"
SKETCH="$PROYEK/arduino/robot_controller.ino"
CLI="${HOME}/.local/bin/arduino-cli"
[ -x "$CLI" ] || CLI="$(command -v arduino-cli || true)"

if [ -z "$CLI" ] || [ ! -x "$CLI" ]; then
  echo "ERROR: arduino-cli tidak ditemukan."
  exit 1
fi

if [ ! -r "$PORT" ] || [ ! -w "$PORT" ]; then
  echo "ERROR: tidak ada akses baca/tulis ke $PORT."
  echo "Solusi: sudo usermod -aG dialout \$USER lalu login ulang."
  exit 1
fi

TMPDIR_SKETCH="/tmp/opencode/robot_controller"
mkdir -p "$TMPDIR_SKETCH"
ln -sf "$SKETCH" "$TMPDIR_SKETCH/robot_controller.ino"

echo "== Compile =="
"$CLI" compile --fqbn arduino:avr:uno "$TMPDIR_SKETCH"

echo "== Upload ke $PORT =="
"$CLI" upload --fqbn arduino:avr:uno -p "$PORT" "$TMPDIR_SKETCH"

echo "Selesai. Sketch robot_controller.ino sudah di-upload."
