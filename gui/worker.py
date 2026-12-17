"""
Worker pemrosesan latar: deteksi + stereo + lokalisasi + perintah servo.

Berjalan di thread terpisah dari GUI agar tampilan tetap responsif.
Kamera diam (fixed); laser diarahkan oleh servo pan/tilt berdasarkan arah
target yang terdeteksi kamera (3D bila depth valid, fallback 2D dari posisi
piksel bila belum terkalibrasi). Laser dinyalakan hanya saat target
terdeteksi dan dimatikan saat target hilang / E-STOP.
"""

import threading
import time

import cv2
import numpy as np

import config
from detection import ColorDetector, gambar_deteksi
from localization import (
    hitung_xyz,
    hitung_pan_tilt,
    hitung_pan_tilt_piksel,
    ServoTracker,
)


def _perkecil(frame):
    if frame.shape[1] == config.PROCESS_W and frame.shape[0] == config.PROCESS_H:
        return frame
    return cv2.resize(
        frame, (config.PROCESS_W, config.PROCESS_H),
        interpolation=cv2.INTER_AREA,
    )


def _gambar_teks_overlay(frame, baris_teks):
    """Gambar kotak gelap semi-transparan + beberapa baris teks di kiri atas."""
    if not baris_teks:
        return frame
    keluaran = frame.copy()
    tinggi_baris = 20
    lebar_maks = 0
    for teks in baris_teks:
        (w, h), _ = cv2.getTextSize(teks, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        lebar_maks = max(lebar_maks, w)

    tinggi_kotak = tinggi_baris * len(baris_teks) + 10
    lebar_kotak = min(keluaran.shape[1] - 8, lebar_maks + 16)
    sub = keluaran[4:4 + tinggi_kotak, 4:4 + lebar_kotak]
    if sub.size > 0:
        gelap = (sub.astype(np.float32) * 0.45).astype(np.uint8)
        keluaran[4:4 + tinggi_kotak, 4:4 + lebar_kotak] = gelap

    y = 4 + 16
    for teks in baris_teks:
        cv2.putText(
            keluaran, teks, (10, y),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA,
        )
        y += tinggi_baris
    return keluaran


class ProcessWorker(threading.Thread):
    def __init__(self, kamera_kiri, kamera_kanan, stereo, arduino=None):
        super(ProcessWorker, self).__init__(name="process-worker", daemon=True)
        self.kamera_kiri = kamera_kiri
        self.kamera_kanan = kamera_kanan
        self.stereo = stereo
        self.arduino = arduino

        self.detector = ColorDetector()
        self.tracker = ServoTracker()

        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._estop = False
        self._hasil = self._hasil_kosong()
        self._seq_kiri_terakhir = -1
        self._seq_kanan_terakhir = -1
        self._waktu_proses_terakhir = 0.0
        self._fps_proses = 0.0
        self._jumlah_proses = 0
        self._waktu_fps = time.monotonic()
        self._heartbeat_terakhir = 0.0
        self._laser_terakhir = False
        self._waktu_laser_terakhir = 0.0
        self._offset_pan = float(config.SERVO_PAN_OFFSET_DEG)
        self._offset_tilt = float(config.SERVO_TILT_OFFSET_DEG)

    def _hasil_kosong(self):
        return {
            "kiri": None,
            "kanan": None,
            "disparity": None,
            "target": None,
            "det_left": [],
            "det_right": [],
            "depth_valid": False,
            "z_cm": None,
            "disparity_px": None,
            "xyz": None,
            "sudut_ref": None,
            "servo_target": None,
            "servo_now": (config.SERVO_PAN_CENTER, config.SERVO_TILT_CENTER),
            "laser_on": False,
            "status_depth": "Menunggu",
            "calibrated": False,
            "stereo_status": "Menunggu",
            "fps_proses": 0.0,
            "timestamp": 0.0,
        }

    def set_stereo(self, stereo_baru):
        with self._lock:
            self.stereo = stereo_baru

    def set_estop(self, aktif):
        with self._lock:
            self._estop = bool(aktif)

    def set_laser_offset(self, offset_pan, offset_tilt):
        with self._lock:
            self._offset_pan = float(offset_pan)
            self._offset_tilt = float(offset_tilt)

    def get_result(self):
        with self._lock:
            return self._hasil

    def stop(self):
        self._stop_event.set()

    # ------------------------------------------------------------------ internal
    def _atur_laser(self, aktif):
        if self.arduino is None:
            return
        if self._estop or self.arduino.is_estop():
            self._laser_terakhir = False
            return
        status = self.arduino.get_status()
        if not status["connected"]:
            self._laser_terakhir = False
            return
        aktif = bool(aktif)
        sekarang = time.monotonic()
        # Kirim ulang berkala: perintah bisa hilang saat Arduino reset atau
        # saat status belum sinkron; laser idempoten.
        if (aktif == self._laser_terakhir
                and bool(status.get("laser")) == aktif
                and sekarang - self._waktu_laser_terakhir < 0.5):
            return
        if self.arduino.set_laser(aktif):
            self._laser_terakhir = aktif
            self._waktu_laser_terakhir = sekarang

    def _kirim_heartbeat(self, sekarang):
        if sekarang - self._heartbeat_terakhir < float(config.HEARTBEAT_INTERVAL):
            return
        self._heartbeat_terakhir = sekarang
        if self.arduino is None:
            return
        if self._estop or self.arduino.is_estop():
            return
        self.arduino.kirim_hold()

    def run(self):
        interval = 1.0 / max(1.0, float(config.PROCESS_TARGET_FPS))

        while not self._stop_event.is_set():
            sekarang = time.monotonic()
            self._kirim_heartbeat(sekarang)

            frame_kiri, seq_kiri, _ = self.kamera_kiri.get_latest()
            frame_kanan, seq_kanan, _ = self.kamera_kanan.get_latest()

            if frame_kiri is None or frame_kanan is None:
                self._atur_laser(False)
                time.sleep(0.02)
                continue

            if (seq_kiri == self._seq_kiri_terakhir and
                    seq_kanan == self._seq_kanan_terakhir):
                time.sleep(0.005)
                continue

            if sekarang - self._waktu_proses_terakhir < interval:
                time.sleep(0.005)
                continue

            self._waktu_proses_terakhir = sekarang
            self._seq_kiri_terakhir = seq_kiri
            self._seq_kanan_terakhir = seq_kanan

            try:
                hasil = self._proses_sepasang(frame_kiri, frame_kanan)
            except Exception as exc:
                hasil = self._hasil_kosong()
                hasil["status_depth"] = "Error pemrosesan: %s" % exc
                hasil["timestamp"] = time.time()

            # Hitung FPS pemrosesan (diperbarui tiap ~0.5 detik)
            self._jumlah_proses += 1
            if sekarang - self._waktu_fps >= 0.5:
                self._fps_proses = self._jumlah_proses / (sekarang - self._waktu_fps)
                self._jumlah_proses = 0
                self._waktu_fps = sekarang
            hasil["fps_proses"] = self._fps_proses
            hasil["timestamp"] = time.time()

            with self._lock:
                self._hasil = hasil

        self._atur_laser(False)

    def _proses_sepasang(self, frame_kiri_penuh, frame_kanan_penuh):
        kiri = _perkecil(frame_kiri_penuh)
        kanan = _perkecil(frame_kanan_penuh)

        with self._lock:
            stereo = self.stereo
            estop = self._estop

        calibrated = bool(stereo.calibrated)
        if calibrated:
            kiri, kanan = stereo.rectify(kiri, kanan)

        det_kiri = self.detector.detect(kiri)
        det_kanan = self.detector.detect(kanan)
        pasangan = self.detector.pilih_target(det_kiri, det_kanan)

        target = pasangan["kiri"] if pasangan is not None else None
        label_utama = target["label"] if target is not None else None

        disp = None
        disp_vis = None
        if calibrated:
            disp = stereo.hitung_disparity(kiri, kanan)
            disp_vis = stereo.disparity_untuk_tampilan(disp)

        depth_valid = False
        z_cm = None
        disp_px = None
        xyz = None
        sudut_ref = None
        servo_target = None
        status_depth = "Belum terkalibrasi" if not calibrated else "Tidak ada target"

        if target is not None:
            if not calibrated:
                status_depth = "Belum terkalibrasi (tracking 2D)"
            else:
                # Utamakan disparity StereoSGBM pada ROI target.
                disp_px = stereo.ukur_disparity_roi(disp, target["bbox"])
                sumber_depth = "SGBM"
                if disp_px is None and pasangan is not None:
                    # Fallback aman: target bertekstur rendah (mis. bidang
                    # warna polos) bisa membuat SGBM kosong di ROI. Gunakan
                    # disparity dari pencocokan deteksi kiri-kanan.
                    disp_px = pasangan.get("disparity_px")
                    sumber_depth = "Deteksi"
                kedalaman = stereo.depth_dari_disparity(disp_px)
                if kedalaman["valid"]:
                    depth_valid = True
                    z_cm = kedalaman["z_cm"]
                    xyz = hitung_xyz(
                        target["center"][0], target["center"][1], z_cm,
                        stereo.fx, stereo.fy, stereo.cx, stereo.cy,
                    )
                    sudut_ref = hitung_pan_tilt(
                        xyz["X"], xyz["Y"], xyz["Z"]
                    )
                    status_depth = (
                        "Valid" if sumber_depth == "SGBM"
                        else "Valid (fallback deteksi)"
                    )
                else:
                    status_depth = "Tidak valid: %s" % kedalaman["alasan"]

            # Fallback tracking 2D: bila depth tidak tersedia (belum
            # terkalibrasi / tidak valid), arahkan servo berdasarkan posisi
            # piksel target terhadap pusat kamera.
            if sudut_ref is None:
                sudut_ref = hitung_pan_tilt_piksel(
                    target["center"][0], target["center"][1],
                    kiri.shape[1], kiri.shape[0],
                )

            if not estop and (self.arduino is None or not self.arduino.is_estop()):
                if sudut_ref is not None:
                    with self._lock:
                        self.tracker.set_offset(self._offset_pan, self._offset_tilt)
                    perintah = self.tracker.update(
                        sudut_ref["pan_ref"], sudut_ref["tilt_ref"]
                    )
                    if perintah is not None and self.arduino is not None:
                        if self.arduino.send_pan_tilt(perintah[0], perintah[1]):
                            servo_target = perintah
                self._atur_laser(True)
            else:
                self._atur_laser(False)
        else:
            self._atur_laser(False)

        # Overlay bounding box + label target
        gambar_kiri = gambar_deteksi(kiri, det_kiri, label_utama)
        gambar_kanan = gambar_deteksi(kanan, det_kanan, label_utama)

        baris_teks = []
        if target is not None:
            baris_teks.append("Target: %s | Terdeteksi" % target["label"])
        else:
            baris_teks.append("Target: - | Tidak ada target")

        if xyz is not None:
            baris_teks.append(
                "X: %.1f cm  Y: %.1f cm  Z: %.1f cm" % (xyz["X"], xyz["Y"], xyz["Z"])
            )
            baris_teks.append(
                "Jarak: %.1f cm | Disparity: %.1f px" % (z_cm, disp_px)
            )
        elif target is not None:
            baris_teks.append("Depth: %s" % status_depth)
        elif not calibrated:
            baris_teks.append("Depth: nonaktif (kalibrasi belum ada)")

        gambar_kiri = _gambar_teks_overlay(gambar_kiri, baris_teks)

        servo_now = self.tracker.sudut_saat_ini()
        return {
            "kiri": gambar_kiri,
            "kanan": gambar_kanan,
            "disparity": disp_vis,
            "target": target,
            "det_left": det_kiri,
            "det_right": det_kanan,
            "depth_valid": depth_valid,
            "z_cm": z_cm,
            "disparity_px": disp_px,
            "xyz": xyz,
            "sudut_ref": sudut_ref,
            "servo_target": servo_target,
            "servo_now": servo_now,
            "laser_on": self._laser_terakhir,
            "status_depth": status_depth,
            "calibrated": calibrated,
            "stereo_status": stereo.status,
            "fps_proses": self._fps_proses,
            "timestamp": time.time(),
        }
