"""
Uji integrasi pipeline stereo + lokalisasi dengan data SINTETIS.

CATATAN PENTING:
  Tes ini membuat gambar papan catur sintetis (bukan kalibrasi kamera nyata)
  dan menyimpan hasilnya di folder SEMENTARA (/tmp), BUKAN di
  calibration/stereo_calibration.json. Tujuan tes ini hanya memverifikasi
  alur kode: kalibrasi -> rectification -> StereoSGBM -> depth -> 3D ->
  referensi pan/tilt -> batas servo. Kalibrasi nyata tetap harus diambil
  lewat tombol KALIBRASI di GUI dengan papan catur fisik.

Jalankan: python3 -m tests.test_pipeline
"""

import json
import os
import shutil
import sys
import tempfile
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from calibration.stereo_calibration import (
    cari_chessboard,
    hitung_kalibrasi_stereo,
    simpan_kalibrasi,
)
from stereo import StereoProcessor
from localization import (
    hitung_xyz,
    hitung_pan_tilt,
    referensi_ke_servo,
    ServoTracker,
)
from detection import ColorDetector


def buat_papan(sq=20):
    cols, rows = config.CHESSBOARD_COLS, config.CHESSBOARD_ROWS
    w = (cols + 1) * sq + 2 * sq
    h = (rows + 1) * sq + 2 * sq
    img = np.full((h, w), 255, dtype=np.uint8)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                y0, x0 = sq + r * sq, sq + c * sq
                img[y0:y0 + sq, x0:x0 + sq] = 0
    return img


PAPAN = buat_papan()


def render_papan(seed, geser_x=0):
    r = np.random.RandomState(seed)
    ph, pw = PAPAN.shape
    skala = r.uniform(0.7, 1.1)
    lebar, tinggi = pw * skala, ph * skala
    cx = config.PROCESS_W / 2.0 + r.uniform(-40, 40)
    cy = config.PROCESS_H / 2.0 + r.uniform(-25, 25)
    sudut = np.float32([
        [cx - lebar / 2, cy - tinggi / 2],
        [cx + lebar / 2, cy - tinggi / 2],
        [cx + lebar / 2, cy + tinggi / 2],
        [cx - lebar / 2, cy + tinggi / 2],
    ])
    sudut += r.uniform(-18, 18, sudut.shape).astype(np.float32)
    src = np.float32([[0, 0], [pw, 0], [pw, ph], [0, ph]])
    H = cv2.getPerspectiveTransform(src, sudut)
    warp = cv2.warpPerspective(
        PAPAN, H, (config.PROCESS_W, config.PROCESS_H), borderValue=128)
    mask = cv2.warpPerspective(
        np.full_like(PAPAN, 255), H, (config.PROCESS_W, config.PROCESS_H))
    out = np.full((config.PROCESS_H, config.PROCESS_W, 3), 128, dtype=np.uint8)
    out[mask > 0] = cv2.cvtColor(warp, cv2.COLOR_GRAY2BGR)[mask > 0]
    if geser_x:
        M = np.float32([[1, 0, geser_x], [0, 1, 0]])
        out = cv2.warpAffine(
            out, M, (config.PROCESS_W, config.PROCESS_H),
            borderValue=(128, 128, 128))
    return out


def uji_lokalisasi_murni():
    xyz = hitung_xyz(320, 180, 100.0, 400.0, 400.0, 320.0, 180.0)
    if abs(xyz["X"]) > 1e-9 or abs(xyz["Y"]) > 1e-9 or abs(xyz["Z"] - 100.0) > 1e-9:
        raise AssertionError("hitung_xyz salah: %s" % xyz)
    xyz2 = hitung_xyz(420, 180, 100.0, 400.0, 400.0, 320.0, 180.0)
    if abs(xyz2["X"] - 25.0) > 1e-6:
        raise AssertionError("hitung_xyz X salah: %s" % xyz2)
    sudut = hitung_pan_tilt(25.0, 0.0, 100.0)
    if abs(sudut["pan_ref"] - 14.036243) > 0.01:
        raise AssertionError("hitung_pan_tilt salah: %s" % sudut)

    # Batas servo: referensi sangat ekstrem harus ter-jepit di batas aman
    p, t = referensi_ke_servo(1000.0, -1000.0)
    if not (config.SERVO_PAN_MIN <= p <= config.SERVO_PAN_MAX):
        raise AssertionError("pan tidak dibatasi: %s" % p)
    if not (config.SERVO_TILT_MIN <= t <= config.SERVO_TILT_MAX):
        raise AssertionError("tilt tidak dibatasi: %s" % t)

    # Tracker: target tetap di kanan-atas harus menghasilkan perintah dalam batas
    tracker = ServoTracker()
    perintah_terakhir = None
    t0 = time.monotonic()
    for i in range(200):
        cmd = tracker.update(60.0, 40.0, sekarang=t0 + i * 0.05)
        if cmd is not None:
            perintah_terakhir = cmd
    if perintah_terakhir is None:
        raise AssertionError("ServoTracker tidak pernah memberi perintah")
    if not (config.SERVO_PAN_MIN <= perintah_terakhir[0] <= config.SERVO_PAN_MAX):
        raise AssertionError("perintah pan di luar batas: %s" % (perintah_terakhir,))
    if not (config.SERVO_TILT_MIN <= perintah_terakhir[1] <= config.SERVO_TILT_MAX):
        raise AssertionError("perintah tilt di luar batas: %s" % (perintah_terakhir,))
    print("Uji lokalisasi murni: OK (XYZ, pan/tilt, batas servo, tracker)")


def main():
    print("=== Uji lokalisasi murni ===")
    uji_lokalisasi_murni()

    print("=== Uji pipeline stereo SINTETIS (file kalibrasi sementara) ===")
    tmp = tempfile.mkdtemp(prefix="uas_synth_")
    try:
        pasangan = []
        for i in range(18):
            kiri = render_papan(seed=100 + i, geser_x=0)
            kanan = render_papan(seed=100 + i, geser_x=-9)
            gk = cv2.cvtColor(kiri, cv2.COLOR_BGR2GRAY)
            gn = cv2.cvtColor(kanan, cv2.COLOR_BGR2GRAY)
            if cari_chessboard(gk) is None or cari_chessboard(gn) is None:
                continue
            lp = os.path.join(tmp, "k_%02d.png" % i)
            rp = os.path.join(tmp, "n_%02d.png" % i)
            cv2.imwrite(lp, kiri)
            cv2.imwrite(rp, kanan)
            pasangan.append((lp, rp))

        print("Pasangan papan catur sintetis valid: %d (min %d)"
              % (len(pasangan), config.CALIB_MIN_IMAGES))
        if len(pasangan) < config.CALIB_MIN_IMAGES:
            print("GAGAL: gambar sintetis tidak cukup")
            return 1

        data = hitung_kalibrasi_stereo(pasangan)
        path_kal = os.path.join(tmp, "synth_calibration.json")
        simpan_kalibrasi(data, path_kal)
        print("Kalibrasi sintetis: RMS kiri %.2f / kanan %.2f / stereo %.2f px, "
              "baseline %.1f mm (BUKAN kalibrasi nyata)"
              % (data["rms_kiri"], data["rms_kanan"], data["rms_stereo"],
                 data["baseline_mm"]))

        # Pastikan file kalibrasi nyata proyek tidak tersentuh
        if os.path.abspath(path_kal) == os.path.abspath(config.CALIB_FILE):
            raise AssertionError("tes menulis ke file kalibrasi proyek!")

        stereo = StereoProcessor(calib_file=path_kal)
        if not stereo.calibrated:
            print("GAGAL: StereoProcessor tidak memuat kalibrasi:", stereo.status)
            return 1
        print("StereoProcessor memuat kalibrasi: %s" % stereo.status)

        # Buat target merah bertekstur dengan pergeseran 56 px (simulasi dekat)
        kiri = pasangan[0][0]
        # pakai gambar asli kiri dari disk (bukan papan) untuk background
        img_kiri = cv2.imread(kiri)
        img_kanan = cv2.imread(pasangan[0][1])
        rng = np.random.RandomState(7)
        teks = rng.randint(0, 80, (70, 80, 3), dtype=np.uint8)
        objek = np.zeros((70, 80, 3), dtype=np.uint8)
        objek[:, :, 2] = 190           # R tinggi
        objek[:, :, 1] = teks[:, :, 1]
        objek[:, :, 0] = teks[:, :, 0]
        img_kiri[90:160, 200:280] = objek
        img_kanan[90:160, 200 - 56:280 - 56] = objek

        detektor = ColorDetector()
        det_kiri = detektor.detect(img_kiri)
        det_kanan = detektor.detect(img_kanan)
        pas = detektor.pilih_target(det_kiri, det_kanan)
        if pas is None:
            print("GAGAL: target merah sintetis tidak terdeteksi")
            return 1
        print("Target terdeteksi: %s, disparity pencocokan = %s px"
              % (pas["kiri"]["label"], pas["disparity_px"]))

        kiri_r, kanan_r = stereo.rectify(img_kiri, img_kanan)
        t0 = time.time()
        disp = stereo.hitung_disparity(kiri_r, kanan_r)
        waktu_sgbm = (time.time() - t0) * 1000.0
        disp_roi = stereo.ukur_disparity_roi(disp, pas["kiri"]["bbox"])
        print("StereoSGBM %.1f ms; disparity ROI = %s px" % (waktu_sgbm, disp_roi))

        if disp_roi is None:
            disp_roi = pas["disparity_px"]
            print("SGBM ROI kosong, memakai fallback deteksi = %s px" % disp_roi)
        kedalaman = stereo.depth_dari_disparity(disp_roi)
        print("Depth: %s" % kedalaman)
        if not kedalaman["valid"]:
            print("GAGAL: depth sintetis tidak valid")
            return 1

        xyz = hitung_xyz(pas["kiri"]["center"][0], pas["kiri"]["center"][1],
                         kedalaman["z_cm"], stereo.fx, stereo.fy,
                         stereo.cx, stereo.cy)
        sudut = hitung_pan_tilt(xyz["X"], xyz["Y"], xyz["Z"])
        print("Koordinat 3D: X=%.2f Y=%.2f Z=%.2f cm"
              % (xyz["X"], xyz["Y"], xyz["Z"]))
        print("Referensi: pan=%.2f deg, tilt=%.2f deg"
              % (sudut["pan_ref"], sudut["tilt_ref"]))
        p, t = referensi_ke_servo(sudut["pan_ref"], sudut["tilt_ref"])
        print("Sudut servo (dalam batas): pan=%d, tilt=%d" % (round(p), round(t)))
        print("HASIL: OK (pipeline stereo+lokalisasi berjalan; kalibrasi nyata "
              "tetap diperlukan di calibration/)")
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
