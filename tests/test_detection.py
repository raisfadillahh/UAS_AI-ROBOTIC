"""
Uji unit deteksi target warna + pencocokan stereo kiri-kanan (SINTETIS).

Jalankan: python3 -m tests.test_detection
"""

import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from detection import ColorDetector


def main():
    detektor = ColorDetector()
    citra = np.full((config.PROCESS_H, config.PROCESS_W, 3), 60, dtype=np.uint8)

    # Gambar 3 objek warna: merah (kiri), hijau (tengah), kuning (kanan)
    cv2.rectangle(citra, (40, 90), (120, 170), (0, 0, 255), -1)    # Merah BGR
    cv2.circle(citra, (240, 130), 40, (0, 255, 0), -1)             # Hijau
    cv2.rectangle(citra, (360, 80), (440, 180), (0, 255, 255), -1)  # Kuning

    hasil = detektor.detect(citra)
    label = sorted(d["label"] for d in hasil)
    print("Deteksi sintetis:", label)
    for d in hasil:
        print("  %-6s bbox=%s center=(%.1f, %.1f) fill=%.2f"
              % (d["label"], d["bbox"], d["center"][0], d["center"][1], d["fill"]))

    if label != ["Hijau", "Kuning", "Merah"]:
        print("GAGAL: ketiga target warna tidak terdeteksi lengkap")
        return 1

    # Uji pencocokan kiri-kanan: target merah di kiri x=80, di kanan x=56
    kiri = [{"label": "Merah", "bbox": (40, 90, 80, 80), "center": (80.0, 130.0),
             "area": 6400.0, "fill": 1.0, "score": 9600.0, "bgr": (0, 0, 255)}]
    kanan = [{"label": "Merah", "bbox": (16, 90, 80, 80), "center": (56.0, 130.0),
              "area": 6400.0, "fill": 1.0, "score": 9600.0, "bgr": (0, 0, 255)}]
    pasangan = detektor.pilih_target(kiri, kanan)
    if pasangan is None or abs(pasangan["disparity_px"] - 24.0) > 1e-6:
        print("GAGAL: pencocokan stereo salah:", pasangan)
        return 1
    print("Pencocokan stereo: disparity = %.1f px (OK)" % pasangan["disparity_px"])
    print("HASIL: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
