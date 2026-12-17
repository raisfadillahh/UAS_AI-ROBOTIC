"""
Alat kalibrasi stereo lewat terminal.

Contoh:
  python3 -m calibration.calibrate_stereo info
  python3 -m calibration.calibrate_stereo hitung
  python3 -m calibration.calibrate_stereo hitung --left-dir calibration/images/left \
      --right-dir calibration/images/right --output calibration/stereo_calibration.json

Pengambilan gambar papan catur dilakukan lewat tombol KALIBRASI di GUI.
"""

import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from calibration.stereo_calibration import (
    daftar_pasangan,
    hitung_kalibrasi_stereo,
    simpan_kalibrasi,
)


def perintah_info():
    path = config.CALIB_FILE
    if not os.path.isfile(path):
        print("Belum ada file kalibrasi: %s" % path)
        print("Gunakan tombol KALIBRASI di GUI untuk mengambil gambar & menghitung.")
        return 1
    with open(path, "r") as f:
        data = json.load(f)
    print("File kalibrasi      : %s" % path)
    print("Dibuat              : %s" % data.get("dibuat", "-"))
    print("Resolusi            : %s" % data.get("image_size"))
    print("Jumlah gambar       : %s" % data.get("num_images"))
    print("Pola chessboard     : %s" % data.get("pola"))
    print("RMS kiri / kanan    : %.3f / %.3f px" % (
        data.get("rms_kiri", 0.0), data.get("rms_kanan", 0.0)))
    print("RMS stereo          : %.3f px" % data.get("rms_stereo", 0.0))
    print("Baseline            : %.2f mm" % data.get("baseline_mm", 0.0))
    print("fx, fy, cx, cy      : %.2f, %.2f, %.2f, %.2f" % (
        data.get("fx", 0.0), data.get("fy", 0.0),
        data.get("cx", 0.0), data.get("cy", 0.0)))
    return 0


def perintah_hitung(args):
    pasangan = daftar_pasangan(args.left_dir, args.right_dir)
    print("Menemukan %d pasangan gambar" % len(pasangan))
    try:
        data = hitung_kalibrasi_stereo(pasangan)
    except ValueError as exc:
        print("GAGAL: %s" % exc)
        return 1
    path = simpan_kalibrasi(data, args.output)
    print("OK: kalibrasi disimpan ke %s" % path)
    print("  Gambar dipakai     : %d" % data["num_images"])
    print("  RMS kiri / kanan   : %.3f / %.3f px" % (data["rms_kiri"], data["rms_kanan"]))
    print("  RMS stereo         : %.3f px" % data["rms_stereo"])
    print("  Baseline           : %.2f mm" % data["baseline_mm"])
    return 0


def main():
    parser = argparse.ArgumentParser(description="Kalibrasi stereo kamera")
    sub = parser.add_subparsers(dest="perintah")

    sub.add_parser("info", help="tampilkan info file kalibrasi")

    p_hitung = sub.add_parser("hitung", help="hitung kalibrasi dari gambar tersimpan")
    p_hitung.add_argument("--left-dir", default=config.CALIB_LEFT_DIR)
    p_hitung.add_argument("--right-dir", default=config.CALIB_RIGHT_DIR)
    p_hitung.add_argument("--output", default=config.CALIB_FILE)

    args = parser.parse_args()
    if args.perintah == "info":
        return perintah_info()
    if args.perintah == "hitung":
        return perintah_hitung(args)
    parser.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
