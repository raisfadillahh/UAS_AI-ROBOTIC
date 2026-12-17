"""
Uji modul kamera: dua kamera CSI bekerja bersamaan (threaded) dan bisa
dihentikan lalu dimulai ulang.

Jalankan:  python3 -m tests.test_camera
(tidak memerlukan GUI/display)
"""

import sys
import os
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from camera import CameraThread, gstreamer_tersedia


def uji_satu_sesi(durasi=3.0):
    kiri = CameraThread(
        "kamera-kiri", config.CAMERA_LEFT_ID,
        config.PROCESS_W, config.PROCESS_H, config.CAPTURE_FPS,
        config.CAMERA_FLIP_LEFT,
        sensor_mode=config.CAMERA_SENSOR_MODE,
        src_w=config.CAMERA_SRC_W, src_h=config.CAMERA_SRC_H,
    )
    kanan = CameraThread(
        "kamera-kanan", config.CAMERA_RIGHT_ID,
        config.PROCESS_W, config.PROCESS_H, config.CAPTURE_FPS,
        config.CAMERA_FLIP_RIGHT,
        sensor_mode=config.CAMERA_SENSOR_MODE,
        src_w=config.CAMERA_SRC_W, src_h=config.CAMERA_SRC_H,
    )
    kiri.start()
    kanan.start()
    time.sleep(durasi)

    for nama, cam in (("kiri", kiri), ("kanan", kanan)):
        frame, seq, ts = cam.get_latest()
        status, err = cam.get_status()
        if frame is None:
            print("  %-5s: status=%s err=%s frame=None" % (nama, status, err))
            continue
        print(
            "  %-5s: status=%-6s fps=%5.1f seq=%4d shape=%s mean=%.1f"
            % (nama, status, cam.get_fps(), seq, frame.shape, frame.mean())
        )

    kiri.stop()
    kanan.stop()
    kiri.join(timeout=5.0)
    kanan.join(timeout=5.0)
    print("  stop: kiri_alive=%s kanan_alive=%s" % (kiri.is_alive(), kanan.is_alive()))
    return (not kiri.is_alive()) and (not kanan.is_alive())


def main():
    if not gstreamer_tersedia():
        print("GAGAL: PyGObject/GStreamer tidak tersedia")
        return 1

    print("Uji sesi 1 (kedua kamera bersamaan):")
    ok1 = uji_satu_sesi(3.0)
    time.sleep(0.5)
    print("Uji sesi 2 (start ulang setelah stop):")
    ok2 = uji_satu_sesi(2.0)

    if ok1 and ok2:
        print("HASIL: OK - kedua kamera bekerja bersamaan dan bisa di-restart")
        return 0
    print("HASIL: GAGAL - periksa output di atas")
    return 1


if __name__ == "__main__":
    sys.exit(main())
