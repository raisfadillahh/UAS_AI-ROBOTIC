"""
Kalibrasi stereo kamera menggunakan papan catur (chessboard).

Semua hasil kalibrasi dihitung dari gambar nyata yang diambil pengguna.
Tidak ada parameter kalibrasi yang dikarang / di-hardcode. Bila jumlah
gambar valid kurang dari batas minimum, proses kalibrasi gagal dengan pesan
yang jelas dan file kalibrasi tidak ditulis.
"""

import json
import os
import time

import cv2
import numpy as np

import config


def cari_chessboard(gray):
    """
    Cari sudut dalam papan catur pada citra grayscale.
    Mengembalikan array sudut ter-refine atau None bila tidak terdeteksi.
    """
    pola = (int(config.CHESSBOARD_COLS), int(config.CHESSBOARD_ROWS))
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    ketemu, sudut = cv2.findChessboardCorners(gray, pola, None, flags)
    if not ketemu or sudut is None:
        return None
    kriteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.001)
    sudut = cv2.cornerSubPix(gray, sudut, (11, 11), (-1, -1), kriteria)
    return sudut


def daftar_pasangan(left_dir=None, right_dir=None):
    """Daftar pasangan (kiri, kanan) berdasarkan nama file yang sama."""
    left_dir = left_dir or config.CALIB_LEFT_DIR
    right_dir = right_dir or config.CALIB_RIGHT_DIR
    if not (os.path.isdir(left_dir) and os.path.isdir(right_dir)):
        return []
    nama_kiri = set(
        f for f in os.listdir(left_dir)
        if f.lower().endswith((".png", ".jpg", ".jpeg"))
    )
    nama_kanan = set(
        f for f in os.listdir(right_dir)
        if f.lower().endswith((".png", ".jpg", ".jpeg"))
    )
    nama = sorted(nama_kiri & nama_kanan)
    return [(os.path.join(left_dir, n), os.path.join(right_dir, n)) for n in nama]


def hitung_kalibrasi_stereo(
    pasangan,
    kolom=None,
    baris=None,
    square_mm=None,
    min_gambar=None,
):
    """
    Hitung kalibrasi intrinsik + ekstrinsik stereo dari daftar pasangan gambar.

    MENGEMBALIKAN dict siap-simpan. Melempar ValueError bila data tidak cukup.
    """
    kolom = int(kolom if kolom is not None else config.CHESSBOARD_COLS)
    baris = int(baris if baris is not None else config.CHESSBOARD_ROWS)
    square_mm = float(square_mm if square_mm is not None else config.CHESSBOARD_SQUARE_MM)
    min_gambar = int(min_gambar if min_gambar is not None else config.CALIB_MIN_IMAGES)
    ukuran_proses = (int(config.PROCESS_W), int(config.PROCESS_H))

    if len(pasangan) < min_gambar:
        raise ValueError(
            "Pasangan gambar hanya %d, minimal %d untuk kalibrasi"
            % (len(pasangan), min_gambar)
        )

    objp = np.zeros((baris * kolom, 3), dtype=np.float32)
    grid = np.mgrid[0:kolom, 0:baris].T.reshape(-1, 2)
    objp[:, :2] = grid * square_mm

    obj_points = []
    img_points_kiri = []
    img_points_kanan = []
    dipakai = []
    dilewati = []
    ukuran = None

    for kiri_path, kanan_path in pasangan:
        nama = os.path.basename(kiri_path)
        img_kiri = cv2.imread(kiri_path)
        img_kanan = cv2.imread(kanan_path)
        if img_kiri is None or img_kanan is None:
            dilewati.append((nama, "gambar tidak bisa dibaca"))
            continue
        if img_kiri.shape[:2] != img_kanan.shape[:2]:
            dilewati.append((nama, "ukuran kiri dan kanan berbeda"))
            continue
        if ukuran is None:
            ukuran = (img_kiri.shape[1], img_kiri.shape[0])
        elif ukuran != (img_kiri.shape[1], img_kiri.shape[0]):
            dilewati.append((nama, "ukuran gambar tidak konsisten"))
            continue
        if ukuran != ukuran_proses:
            raise ValueError(
                "Ukuran gambar %dx%d tidak sama dengan ukuran proses %dx%d. "
                "Ambil ulang gambar kalibrasi pada resolusi proses."
                % (ukuran[0], ukuran[1], ukuran_proses[0], ukuran_proses[1])
            )

        abu_kiri = cv2.cvtColor(img_kiri, cv2.COLOR_BGR2GRAY)
        abu_kanan = cv2.cvtColor(img_kanan, cv2.COLOR_BGR2GRAY)
        sudut_kiri = cari_chessboard(abu_kiri)
        sudut_kanan = cari_chessboard(abu_kanan)

        if sudut_kiri is None or sudut_kanan is None:
            sisi = []
            if sudut_kiri is None:
                sisi.append("kiri")
            if sudut_kanan is None:
                sisi.append("kanan")
            dilewati.append((nama, "papan catur tidak terdeteksi di " + "/".join(sisi)))
            continue

        obj_points.append(objp)
        img_points_kiri.append(sudut_kiri)
        img_points_kanan.append(sudut_kanan)
        dipakai.append(nama)

    if len(dipakai) < min_gambar:
        detail = "; ".join("%s: %s" % d for d in dilewati[:5])
        raise ValueError(
            "Hanya %d pasangan valid (minimal %d).%s"
            % (len(dipakai), min_gambar, (" Contoh gagal: " + detail) if detail else "")
        )

    # 1) Kalibrasi intrinsik masing-masing kamera
    rms_kiri, K1, D1, _, _ = cv2.calibrateCamera(
        obj_points, img_points_kiri, ukuran, None, None
    )
    rms_kanan, K2, D2, _, _ = cv2.calibrateCamera(
        obj_points, img_points_kanan, ukuran, None, None
    )

    # 2) Kalibrasi stereo dengan intrinsik yang sudah diperoleh (tetap)
    kriteria_stereo = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-6)
    hasil_stereo = cv2.stereoCalibrate(
        obj_points,
        img_points_kiri,
        img_points_kanan,
        K1, D1, K2, D2, ukuran,
        criteria=kriteria_stereo,
        flags=cv2.CALIB_FIX_INTRINSIC,
    )
    rms_stereo = float(hasil_stereo[0])
    R = np.array(hasil_stereo[5], dtype=np.float64)
    T = np.array(hasil_stereo[6], dtype=np.float64)

    baseline_mm = float(np.linalg.norm(T))
    if baseline_mm <= 1.0:
        raise ValueError(
            "Baseline hasil kalibrasi tidak wajar (%.3f mm); periksa gambar" % baseline_mm
        )

    # 3) Rectification
    hasil_rect = cv2.stereoRectify(
        K1, D1, K2, D2, ukuran, R, T,
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=0,
    )
    R1 = np.array(hasil_rect[0], dtype=np.float64)
    R2 = np.array(hasil_rect[1], dtype=np.float64)
    P1 = np.array(hasil_rect[2], dtype=np.float64)
    P2 = np.array(hasil_rect[3], dtype=np.float64)
    Q = np.array(hasil_rect[4], dtype=np.float64)

    data = {
        "versi": 1,
        "dibuat": time.strftime("%Y-%m-%d %H:%M:%S"),
        "pola": {"kolom": kolom, "baris": baris, "square_mm": square_mm},
        "image_size": [int(ukuran[0]), int(ukuran[1])],
        "num_images": len(dipakai),
        "gambar_dipakai": dipakai,
        "gambar_dilewati": [{"nama": n, "alasan": a} for n, a in dilewati],
        "rms_kiri": float(rms_kiri),
        "rms_kanan": float(rms_kanan),
        "rms_stereo": rms_stereo,
        "baseline_mm": baseline_mm,
        "K1": K1.tolist(),
        "D1": np.asarray(D1).reshape(-1).tolist(),
        "K2": K2.tolist(),
        "D2": np.asarray(D2).reshape(-1).tolist(),
        "R": R.tolist(),
        "T": T.reshape(-1).tolist(),
        "R1": R1.tolist(),
        "R2": R2.tolist(),
        "P1": P1.tolist(),
        "P2": P2.tolist(),
        "Q": Q.tolist(),
        "fx": float(P1[0, 0]),
        "fy": float(P1[1, 1]),
        "cx": float(P1[0, 2]),
        "cy": float(P1[1, 2]),
    }
    return data


def simpan_kalibrasi(data, path=None):
    path = path or config.CALIB_FILE
    folder = os.path.dirname(path)
    if folder and not os.path.isdir(folder):
        os.makedirs(folder)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    return path
