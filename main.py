#!/usr/bin/env python3
"""
Titik masuk aplikasi UAS AI for Robotics (Jetson Nano B01 + Arduino Uno).

Jalankan di terminal Jetson (dengan display aktif):
    DISPLAY=:0 python3 main.py

Opsi pengujian otomatis (menjalankan GUI + kamera beberapa detik lalu tutup):
    DISPLAY=:0 python3 main.py --smoke-test 6
"""

import argparse
import os
import sys

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)


def main():
    parser = argparse.ArgumentParser(
        description="UAS AI for Robotics - Stereo Vision & Servo Control"
    )
    parser.add_argument(
        "--smoke-test",
        type=float,
        default=None,
        metavar="DETIK",
        help="jalankan otomatis lalu tutup setelah N detik (untuk pengujian)",
    )
    args = parser.parse_args()

    # Jetson biasanya menjalankan desktop di :0. Bila SSH tidak membawa DISPLAY,
    # arahkan otomatis ke :0 jika X server tersedia.
    if not os.environ.get("DISPLAY") and os.path.exists("/tmp/.X11-unix/X0"):
        os.environ["DISPLAY"] = ":0"

    from gui.main_window import run_app
    return run_app(smoke_test_seconds=args.smoke_test)


if __name__ == "__main__":
    sys.exit(main())
