#!/usr/bin/env python3
"""
Membuat aset dokumentasi dari pipeline proyek:
  - assets/images/deteksi_sintetis.png
  - assets/images/chessboard_sudut_sintetis.png
  - results/kalibrasi/kalibrasi_sintetis_contoh.json
  - assets/video/demo_pipeline_sintetis.mp4

Semua data pada skrip ini SINTETIS dan hanya untuk verifikasi alur kode serta
demonstrasi visual. Kalibrasi kamera nyata tetap harus diambil lewat tombol
KALIBRASI di GUI menggunakan papan catur fisik.
"""

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import cv2
import numpy as np

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

import config
from detection import ColorDetector, gambar_deteksi
from stereo import StereoProcessor
from calibration.stereo_calibration import (
    cari_chessboard,
    hitung_kalibrasi_stereo,
    simpan_kalibrasi,
)
from localization import hitung_xyz, hitung_pan_tilt, referensi_ke_servo, ServoTracker

IMG_DIR = os.path.join(BASE_DIR, "assets", "images")
VID_DIR = os.path.join(BASE_DIR, "assets", "video")
KAL_DIR = os.path.join(BASE_DIR, "results", "kalibrasi")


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


K_SINTETIS = np.array([[300.0, 0.0, 240.0], [0.0, 300.0, 135.0], [0.0, 0.0, 1.0]])
B_SINTETIS_MM = 60.0
IMG_CORNERS = np.float32([[0, 0], [PAPAN.shape[1], 0],
                          [PAPAN.shape[1], PAPAN.shape[0]], [0, PAPAN.shape[0]]])
BOARD_CORNERS = np.float32([
    [-2 * config.CHESSBOARD_SQUARE_MM, -2 * config.CHESSBOARD_SQUARE_MM, 0],
    [(config.CHESSBOARD_COLS + 1) * config.CHESSBOARD_SQUARE_MM,
     -2 * config.CHESSBOARD_SQUARE_MM, 0],
    [(config.CHESSBOARD_COLS + 1) * config.CHESSBOARD_SQUARE_MM,
     (config.CHESSBOARD_ROWS + 1) * config.CHESSBOARD_SQUARE_MM, 0],
    [-2 * config.CHESSBOARD_SQUARE_MM,
     (config.CHESSBOARD_ROWS + 1) * config.CHESSBOARD_SQUARE_MM, 0],
])


def _proyeksi_ke_citra(sudut_proyeksi):
    H = cv2.getPerspectiveTransform(IMG_CORNERS, sudut_proyeksi.astype(np.float32))
    warp = cv2.warpPerspective(
        PAPAN, H, (config.PROCESS_W, config.PROCESS_H),
        borderValue=128, flags=cv2.INTER_AREA)
    mask = cv2.warpPerspective(
        np.full_like(PAPAN, 255), H, (config.PROCESS_W, config.PROCESS_H))
    out = np.full((config.PROCESS_H, config.PROCESS_W, 3), 128, dtype=np.uint8)
    out[mask > 0] = cv2.cvtColor(warp, cv2.COLOR_GRAY2BGR)[mask > 0]
    return out


def render_pair(seed):
    """Render sepasang citra papan catur sintetis dengan model kamera pinhole."""
    rng = np.random.RandomState(seed)
    for _ in range(5000):
        rvec = np.array([rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4),
                         rng.uniform(-0.3, 0.3)])
        tvec = np.array([rng.uniform(-40, 40), rng.uniform(-25, 25),
                         rng.uniform(330, 430)])
        pl, _ = cv2.projectPoints(BOARD_CORNERS, rvec, tvec, K_SINTETIS, None)
        pr, _ = cv2.projectPoints(
            BOARD_CORNERS, rvec, tvec - np.array([B_SINTETIS_MM, 0, 0]),
            K_SINTETIS, None)
        pl = pl.reshape(-1, 2)
        pr = pr.reshape(-1, 2)
        w, h = config.PROCESS_W, config.PROCESS_H
        if (pl[:, 0].min() > 14 and pl[:, 0].max() < w - 14 and
                pl[:, 1].min() > 12 and pl[:, 1].max() < h - 12 and
                pr[:, 0].min() > 14 and pr[:, 0].max() < w - 14 and
                pr[:, 1].min() > 12 and pr[:, 1].max() < h - 12 and
                (pl[:, 0].max() - pl[:, 0].min()) > 230 and
                (pl[:, 1].max() - pl[:, 1].min()) > 160):
            return _proyeksi_ke_citra(pl), _proyeksi_ke_citra(pr)
    raise RuntimeError("Tidak menemukan pose sintetis yang valid")


def buat_kalibrasi_sintetis():
    tmp = tempfile.mkdtemp(prefix="uas_aset_")
    pasangan = []
    contoh = None
    try:
        for i in range(60):
            kiri, kanan = render_pair(seed=500 + i)
            gk = cv2.cvtColor(kiri, cv2.COLOR_BGR2GRAY)
            gn = cv2.cvtColor(kanan, cv2.COLOR_BGR2GRAY)
            if cari_chessboard(gk) is None or cari_chessboard(gn) is None:
                continue
            lp = os.path.join(tmp, "k_%02d.png" % i)
            rp = os.path.join(tmp, "n_%02d.png" % i)
            cv2.imwrite(lp, kiri)
            cv2.imwrite(rp, kanan)
            pasangan.append((lp, rp))
            if contoh is None:
                contoh = (kiri.copy(), kanan.copy())
            if len(pasangan) >= 18:
                break
        data = hitung_kalibrasi_stereo(pasangan)
        if not os.path.isdir(KAL_DIR):
            os.makedirs(KAL_DIR)
        path_json = os.path.join(KAL_DIR, "kalibrasi_sintetis_contoh.json")
        simpan_kalibrasi(data, path_json)
        return data, path_json, contoh
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def buat_gambar_kalibrasi(pair_gambar):
    kiri, kanan = pair_gambar
    hasil = []
    for img, teks in ((kiri, "Kiri"), (kanan, "Kanan")):
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        sudut = cari_chessboard(g)
        salinan = img.copy()
        if sudut is not None:
            cv2.drawChessboardCorners(salinan, (config.CHESSBOARD_COLS,
                                                config.CHESSBOARD_ROWS),
                                      sudut, True)
        cv2.putText(salinan, "%s - papan catur 9x6 (sintetis)" % teks,
                    (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 255, 255), 1, cv2.LINE_AA)
        hasil.append(salinan)
    gabung = np.hstack(hasil)
    cv2.imwrite(os.path.join(IMG_DIR, "chessboard_sudut_sintetis.png"), gabung)


def buat_gambar_deteksi():
    citra = np.full((config.PROCESS_H, config.PROCESS_W, 3), 60, dtype=np.uint8)
    cv2.rectangle(citra, (40, 90), (120, 170), (0, 0, 255), -1)
    cv2.circle(citra, (240, 130), 40, (0, 255, 0), -1)
    cv2.rectangle(citra, (360, 80), (440, 180), (0, 255, 255), -1)
    det = ColorDetector().detect(citra)
    keluar = gambar_deteksi(citra, det, det[0]["label"] if det else None)
    cv2.putText(keluar, "Uji deteksi HSV - citra sintetis",
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imwrite(os.path.join(IMG_DIR, "deteksi_sintetis.png"), keluar)


def _render_bidang(seed=5):
    r = np.random.RandomState(seed)
    latar = np.full((config.PROCESS_H, config.PROCESS_W, 3), 45, dtype=np.uint8)
    noise = r.randint(0, 40, (config.PROCESS_H, config.PROCESS_W, 1),
                      dtype=np.uint8)
    latar = cv2.add(latar, np.repeat(noise, 3, axis=2))
    for _ in range(40):
        x = r.randint(0, config.PROCESS_W)
        y = r.randint(0, config.PROCESS_H)
        c = int(r.randint(40, 120))
        cv2.circle(latar, (x, y), int(r.randint(3, 12)),
                   (c, c, c), -1)
    return latar


def _tempel_objek(frame, cx, cy, w, h, warna_bgr, seed):
    r = np.random.RandomState(seed)
    patch = np.zeros((h, w, 3), dtype=np.uint8)
    noise = r.randint(140, 255, (h, w, 1), dtype=np.uint8) / 255.0
    for k in range(3):
        patch[:, :, k] = np.clip(warna_bgr[k] * noise[:, :, 0], 0, 255).astype(np.uint8)
    x1 = int(cx - w / 2)
    y1 = int(cy - h / 2)
    x2 = x1 + w
    y2 = y1 + h
    x1c, y1c = max(0, x1), max(0, y1)
    x2c, y2c = min(frame.shape[1], x2), min(frame.shape[0], y2)
    if x2c > x1c and y2c > y1c:
        frame[y1c:y2c, x1c:x2c] = patch[y1c - y1:y2c - y1, x1c - x1:x2c - x1]


def buat_video(data_kal, path_out, fps=15, durasi=12.0):
    tmp = tempfile.mkdtemp(prefix="uas_vid_")
    path_kal = os.path.join(tmp, "cal.json")
    simpan_kalibrasi(data_kal, path_kal)
    stereo = StereoProcessor(calib_file=path_kal)

    latar = _render_bidang()
    detektor = ColorDetector()
    tracker = ServoTracker()
    warna_urutan = [("Merah", (0, 0, 220)), ("Kuning", (0, 210, 220)),
                    ("Hijau", (0, 190, 0))]

    W, H = 1280, 720
    empat = cv2.VideoWriter(
        os.path.join(tmp, "demo_mentah.mp4"),
        cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))

    jumlah = int(fps * durasi)
    t0 = 0.0
    for i in range(jumlah):
        t = i / float(fps)
        warna_nama, warna_bgr = warna_urutan[(i // (fps * 4)) % len(warna_urutan)]
        kiri = latar.copy()
        kanan = latar.copy()

        cx_l = 240 + 110 * math.sin(t * 0.9)
        cy = 135 + 55 * math.sin(t * 1.4 + 0.6)
        disp_asli = 32.0 + 12.0 * math.sin(t * 0.7)
        cx_r = cx_l - disp_asli
        _tempel_objek(kiri, cx_l, cy, 72, 72, warna_bgr, seed=10)
        _tempel_objek(kanan, cx_r, cy, 72, 72, warna_bgr, seed=10)

        det_l = detektor.detect(kiri)
        det_r = detektor.detect(kanan)
        pas = detektor.pilih_target(det_l, det_r)
        target = pas["kiri"] if pas is not None else None

        disp_px = None
        z_cm = None
        xyz = None
        sudut = None
        servo_cmd = None
        sumber = "-"
        if target is not None:
            disp_map = stereo.hitung_disparity(kiri, kanan)
            disp_px = stereo.ukur_disparity_roi(disp_map, target["bbox"])
            sumber = "SGBM ROI"
            if disp_px is None and pas is not None:
                disp_px = pas.get("disparity_px")
                sumber = "fallback deteksi"
            kedalaman = stereo.depth_dari_disparity(disp_px)
            if kedalaman["valid"]:
                z_cm = kedalaman["z_cm"]
                xyz = hitung_xyz(target["center"][0], target["center"][1], z_cm,
                                 stereo.fx, stereo.fy, stereo.cx, stereo.cy)
                sudut = hitung_pan_tilt(xyz["X"], xyz["Y"], xyz["Z"])
                servo_cmd = tracker.update(sudut["pan_ref"], sudut["tilt_ref"],
                                           sekarang=t + 0.001)

        label_utama = target["label"] if target is not None else None
        gk = gambar_deteksi(kiri, det_l, label_utama)
        gn = gambar_deteksi(kanan, det_r, label_utama)

        kanvas = np.full((H, W, 3), 18, dtype=np.uint8)
        cv2.putText(kanvas, "DEMO SIMULASI PIPELINE STEREO - DATA SINTETIS",
                    (40, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (80, 220, 255), 2, cv2.LINE_AA)
        cv2.putText(kanvas, "Kalibrasi & frame sintetis; bukan kamera nyata. "
                    "Alur kode: deteksi -> disparity -> depth -> pan/tilt -> servo",
                    (40, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                    (180, 190, 200), 1, cv2.LINE_AA)
        kiri_besar = cv2.resize(gk, (560, 315))
        kanan_besar = cv2.resize(gn, (560, 315))
        kanvas[96:411, 40:600] = kiri_besar
        kanvas[96:411, 680:1240] = kanan_besar
        cv2.putText(kanvas, "Kamera Kiri", (44, 92), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (230, 240, 250), 1, cv2.LINE_AA)
        cv2.putText(kanvas, "Kamera Kanan", (684, 92), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (230, 240, 250), 1, cv2.LINE_AA)

        # Panel info
        cv2.rectangle(kanvas, (40, 440), (780, 690), (35, 42, 54), -1)
        cv2.rectangle(kanvas, (40, 440), (780, 690), (75, 90, 110), 1)
        y = 472
        baris = [
            "Target         : %s" % (label_utama if label_utama else "-"),
            "Disparity      : %s" % (
                "%.1f px (%s)" % (disp_px, sumber) if disp_px else "-"),
            "Kedalaman Z    : %s" % (
                "%.1f cm" % z_cm if z_cm is not None else "-"),
            "Koordinat XYZ  : %s" % (
                "X=%.1f  Y=%.1f  Z=%.1f cm" % (xyz["X"], xyz["Y"], xyz["Z"])
                if xyz is not None else "-"),
            "Referensi      : %s" % (
                "pan=%.1f deg  tilt=%.1f deg" % (
                    sudut["pan_ref"], sudut["tilt_ref"])
                if sudut is not None else "-"),
        ]
        for teks in baris:
            cv2.putText(kanvas, teks, (60, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (225, 235, 245), 1, cv2.LINE_AA)
            y += 28
        p_now, t_now = tracker.sudut_saat_ini()
        cv2.putText(kanvas, "Output servo   : pan=%.1f deg  tilt=%.1f deg  laser=%s"
                    % (p_now, t_now, "ON" if target is not None else "OFF"),
                    (60, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (120, 240, 160), 1, cv2.LINE_AA)

        # Panel servo
        cv2.rectangle(kanvas, (800, 440), (1240, 690), (35, 42, 54), -1)
        cv2.rectangle(kanvas, (800, 440), (1240, 690), (75, 90, 110), 1)
        cv2.putText(kanvas, "Sudut Servo (clamp batas aman)", (820, 472),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (225, 235, 245), 1,
                    cv2.LINE_AA)
        for idx, (nama, nilai, mn, mx, warna) in enumerate((
                ("PAN", p_now, config.SERVO_PAN_MIN, config.SERVO_PAN_MAX,
                 (90, 170, 255)),
                ("TILT", t_now, config.SERVO_TILT_MIN, config.SERVO_TILT_MAX,
                 (120, 240, 160)))):
            y0 = 510 + idx * 78
            cv2.putText(kanvas, "%s: %.1f deg" % (nama, nilai),
                        (820, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (225, 235, 245), 1, cv2.LINE_AA)
            cv2.rectangle(kanvas, (820, y0 + 12), (1210, y0 + 30),
                          (70, 82, 98), -1)
            fraksi = (nilai - mn) / float(mx - mn)
            fraksi = max(0.0, min(1.0, fraksi))
            lebar = int((1210 - 820) * fraksi)
            cv2.rectangle(kanvas, (820, y0 + 12), (820 + lebar, y0 + 30),
                          warna, -1)
            cv2.putText(kanvas, "%.0f" % mn, (820, y0 + 48),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 175, 190), 1)
            cv2.putText(kanvas, "%.0f" % mx, (1180, y0 + 48),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (160, 175, 190), 1)
        cv2.putText(kanvas, "Blok warna berganti tiap 4 detik.", (820, 676),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (160, 175, 190), 1)

        empat.write(kanvas)
    empat.release()

    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        subprocess.call([
            ffmpeg, "-y", "-loglevel", "error",
            "-i", os.path.join(tmp, "demo_mentah.mp4"),
            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            "-crf", "26", path_out,
        ])
    else:
        shutil.copyfile(os.path.join(tmp, "demo_mentah.mp4"), path_out)
    shutil.rmtree(tmp, ignore_errors=True)


def main():
    for d in (IMG_DIR, VID_DIR, KAL_DIR):
        if not os.path.isdir(d):
            os.makedirs(d)

    print("Membuat gambar deteksi sintetis...")
    buat_gambar_deteksi()

    print("Membuat kalibrasi sintetis + gambar papan catur...")
    data, path_json, pair = buat_kalibrasi_sintetis()
    buat_gambar_kalibrasi(pair)
    print("  JSON: %s" % path_json)
    print("  RMS kiri/kanan/stereo: %.3f / %.3f / %.3f px, baseline %.1f mm"
          % (data["rms_kiri"], data["rms_kanan"], data["rms_stereo"],
             data["baseline_mm"]))

    print("Membuat video demo simulasi...")
    vid_path = os.path.join(VID_DIR, "demo_pipeline_sintetis.mp4")
    buat_video(data, vid_path)
    print("  Video: %s" % vid_path)
    print("SELESAI.")


if __name__ == "__main__":
    sys.exit(main())
