"""
Dialog kalibrasi stereo (papan catur) di dalam GUI.

Alur:
  1. Pengguna mengarahkan papan catur (9x6 inner corners) ke kedua kamera.
  2. Tekan "AMBIL PASANGAN" untuk menyimpan sepasang gambar (resolusi proses).
  3. Ulangi dari berbagai sudut/jarak hingga minimal CALIB_MIN_IMAGES pasangan.
  4. Tekan "HITUNG & SIMPAN" -> kalibrasi dihitung di thread latar dan
     disimpan ke calibration/stereo_calibration.json.

Tidak ada hasil kalibrasi yang dikarang: bila gambar valid kurang, proses
gagal dan file tidak ditulis.
"""

import os
import threading
import time

import cv2
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QDialog,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
)

import config
from calibration.stereo_calibration import (
    cari_chessboard,
    daftar_pasangan,
    hitung_kalibrasi_stereo,
    simpan_kalibrasi,
)


def _frame_ke_pixmap(frame_bgr, lebar, tinggi):
    if frame_bgr is None:
        return None
    kecil = cv2.resize(frame_bgr, (lebar, tinggi), interpolation=cv2.INTER_AREA)
    rgb = cv2.cvtColor(kecil, cv2.COLOR_BGR2RGB)
    qimg = QImage(rgb.data, lebar, tinggi, 3 * lebar, QImage.Format_RGB888).copy()
    return QPixmap.fromImage(qimg)


class CalibrationDialog(QDialog):
    kalibrasi_diperbarui = pyqtSignal()

    def __init__(self, kamera_kiri, kamera_kanan, parent=None):
        super(CalibrationDialog, self).__init__(parent)
        self.kamera_kiri = kamera_kiri
        self.kamera_kanan = kamera_kanan
        self.setWindowTitle("Kalibrasi Stereo - Papan Catur %dx%d" % (
            config.CHESSBOARD_COLS, config.CHESSBOARD_ROWS))
        self.setModal(True)
        self.setMinimumSize(1040, 700)

        self._ukuran_tampil = (480, 270)
        self._sudut_kiri = None
        self._sudut_kanan = None
        self._waktu_deteksi_terakhir = 0.0
        self._hitung_thread = None
        self._hasil_hitung = None

        self._bangun_ui()
        self._perbarui_hitungan_pasangan()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._perbarui)
        self._timer.start(40)

    def _bangun_ui(self):
        akar = QVBoxLayout(self)

        info = QLabel(
            "Arahkan papan catur %dx%d sudut dalam ke KEDUA kamera. "
            "Tekan AMBIL PASANGAN dari berbagai sudut dan jarak "
            "(minimal %d pasangan). Resolusi gambar: %dx%d."
            % (
                config.CHESSBOARD_COLS, config.CHESSBOARD_ROWS,
                config.CALIB_MIN_IMAGES, config.PROCESS_W, config.PROCESS_H,
            )
        )
        info.setWordWrap(True)
        info.setStyleSheet("color:#cfd8e3; padding:4px;")
        akar.addWidget(info)

        baris_kamera = QHBoxLayout()
        self.label_kiri = self._buat_label_gambar()
        self.label_kanan = self._buat_label_gambar()
        baris_kamera.addWidget(self._bungkus("Kamera Kiri", self.label_kiri))
        baris_kamera.addWidget(self._bungkus("Kamera Kanan", self.label_kanan))
        akar.addLayout(baris_kamera)

        self.label_status_papan = QLabel("Papan catur: menunggu...")
        self.label_status_papan.setStyleSheet("color:#e6edf3; padding:4px;")
        akar.addWidget(self.label_status_papan)

        self.label_jumlah = QLabel("Pasangan tersimpan: 0")
        self.label_jumlah.setStyleSheet("color:#9fc1ff; padding:4px;")
        akar.addWidget(self.label_jumlah)

        self.label_pesan = QLabel("")
        self.label_pesan.setWordWrap(True)
        self.label_pesan.setStyleSheet("color:#ffd479; padding:4px;")
        akar.addWidget(self.label_pesan)

        baris_tombol = QHBoxLayout()
        self.tombol_ambil = QPushButton("AMBIL PASANGAN")
        self.tombol_ambil.clicked.connect(self._ambil_pasangan)
        self.tombol_hitung = QPushButton("HITUNG & SIMPAN")
        self.tombol_hitung.clicked.connect(self._hitung_kalibrasi)
        self.tombol_bersihkan = QPushButton("BERSIHKAN GAMBAR")
        self.tombol_bersihkan.clicked.connect(self._bersihkan_gambar)
        self.tombol_tutup = QPushButton("TUTUP")
        self.tombol_tutup.clicked.connect(self._tutup)
        baris_tombol.addWidget(self.tombol_ambil)
        baris_tombol.addWidget(self.tombol_hitung)
        baris_tombol.addWidget(self.tombol_bersihkan)
        baris_tombol.addStretch(1)
        baris_tombol.addWidget(self.tombol_tutup)
        akar.addLayout(baris_tombol)

    def _buat_label_gambar(self):
        label = QLabel("Menunggu frame...")
        label.setAlignment(Qt.AlignCenter)
        label.setFixedSize(self._ukuran_tampil[0], self._ukuran_tampil[1])
        label.setStyleSheet(
            "background-color:#0a0e14; color:#7f8c9b; border-radius:6px;"
        )
        return label

    def _bungkus(self, judul, widget):
        kotak = QGroupBox(judul)
        tata = QVBoxLayout(kotak)
        tata.addWidget(widget)
        return kotak

    # ------------------------------------------------------------------ bantu
    def _perkecil(self, frame):
        if frame.shape[1] == config.PROCESS_W and frame.shape[0] == config.PROCESS_H:
            return frame
        return cv2.resize(
            frame, (config.PROCESS_W, config.PROCESS_H),
            interpolation=cv2.INTER_AREA,
        )

    def _perbarui_hitungan_pasangan(self):
        jumlah = len(daftar_pasangan())
        self.label_jumlah.setText(
            "Pasangan tersimpan: %d (minimal %d)"
            % (jumlah, config.CALIB_MIN_IMAGES)
        )

    def _tampilkan(self, label, frame):
        if frame is None:
            label.setPixmap(QPixmap())
            label.setText("Menunggu frame...")
            return
        pix = _frame_ke_pixmap(frame, self._ukuran_tampil[0], self._ukuran_tampil[1])
        label.setPixmap(pix)

    def _gambar_sudut(self, frame, sudut):
        if frame is None or sudut is None:
            return frame
        keluaran = frame.copy()
        cv2.drawChessboardCorners(
            keluaran,
            (config.CHESSBOARD_COLS, config.CHESSBOARD_ROWS),
            sudut, True,
        )
        return keluaran

    # ------------------------------------------------------------------ live
    def _perbarui(self):
        if self._hitung_thread is not None and not self._hitung_thread.is_alive():
            self._selesai_hitung()

        frame_kiri, _, _ = self.kamera_kiri.get_latest()
        frame_kanan, _, _ = self.kamera_kanan.get_latest()

        sekarang = time.monotonic()
        if (frame_kiri is not None and frame_kanan is not None and
                sekarang - self._waktu_deteksi_terakhir >= 0.25):
            self._waktu_deteksi_terakhir = sekarang
            kiri_kecil = self._perkecil(frame_kiri)
            kanan_kecil = self._perkecil(frame_kanan)
            self._sudut_kiri = cari_chessboard(cv2.cvtColor(kiri_kecil, cv2.COLOR_BGR2GRAY))
            self._sudut_kanan = cari_chessboard(cv2.cvtColor(kanan_kecil, cv2.COLOR_BGR2GRAY))
            status_kiri = "TERDETEKSI" if self._sudut_kiri is not None else "tidak"
            status_kanan = "TERDETEKSI" if self._sudut_kanan is not None else "tidak"
            self.label_status_papan.setText(
                "Papan catur - Kiri: %s | Kanan: %s"
                % (status_kiri, status_kanan)
            )
            if self._sudut_kiri is not None and self._sudut_kanan is not None:
                self.label_status_papan.setStyleSheet(
                    "color:#7dffb3; padding:4px; font-weight:bold;")
            else:
                self.label_status_papan.setStyleSheet("color:#ffd479; padding:4px;")

        if frame_kiri is not None:
            kiri = self._perkecil(frame_kiri)
            kiri = self._gambar_sudut(kiri, self._sudut_kiri)
            self._tampilkan(self.label_kiri, kiri)
        if frame_kanan is not None:
            kanan = self._perkecil(frame_kanan)
            kanan = self._gambar_sudut(kanan, self._sudut_kanan)
            self._tampilkan(self.label_kanan, kanan)

    # ------------------------------------------------------------------ aksi
    def _ambil_pasangan(self):
        if self._hitung_thread is not None and self._hitung_thread.is_alive():
            return
        frame_kiri, _, _ = self.kamera_kiri.get_latest()
        frame_kanan, _, _ = self.kamera_kanan.get_latest()
        if frame_kiri is None or frame_kanan is None:
            self.label_pesan.setText("GAGAL: frame kamera belum tersedia.")
            return

        kiri = self._perkecil(frame_kiri)
        kanan = self._perkecil(frame_kanan)
        sudut_kiri = cari_chessboard(cv2.cvtColor(kiri, cv2.COLOR_BGR2GRAY))
        sudut_kanan = cari_chessboard(cv2.cvtColor(kanan, cv2.COLOR_BGR2GRAY))
        if sudut_kiri is None or sudut_kanan is None:
            sisi = []
            if sudut_kiri is None:
                sisi.append("kiri")
            if sudut_kanan is None:
                sisi.append("kanan")
            self.label_pesan.setText(
                "Papan catur belum terdeteksi di kamera %s. "
                "Perbaiki posisi/pencahayaan lalu coba lagi." % " & ".join(sisi)
            )
            return

        nama = "kal_%s.png" % time.strftime("%Y%m%d_%H%M%S")
        if os.path.exists(os.path.join(config.CALIB_LEFT_DIR, nama)):
            nama = "kal_%s_%d.png" % (
                time.strftime("%Y%m%d_%H%M%S"), int((time.time() % 1) * 1000))

        ok_kiri = cv2.imwrite(os.path.join(config.CALIB_LEFT_DIR, nama), kiri)
        ok_kanan = cv2.imwrite(os.path.join(config.CALIB_RIGHT_DIR, nama), kanan)
        if not (ok_kiri and ok_kanan):
            self.label_pesan.setText("GAGAL menulis gambar kalibrasi ke disk.")
            return
        self.label_pesan.setText("Tersimpan: %s" % nama)
        self._perbarui_hitungan_pasangan()

    def _hitung_kalibrasi(self):
        if self._hitung_thread is not None and self._hitung_thread.is_alive():
            return
        pasangan = daftar_pasangan()
        if len(pasangan) < config.CALIB_MIN_IMAGES:
            QMessageBox.warning(
                self, "Kalibrasi",
                "Pasangan gambar hanya %d, minimal %d. Ambil lebih banyak "
                "pasangan terlebih dahulu."
                % (len(pasangan), config.CALIB_MIN_IMAGES),
            )
            return

        self.label_pesan.setText("Menghitung kalibrasi di latar... mohon tunggu.")
        self.tombol_ambil.setEnabled(False)
        self.tombol_hitung.setEnabled(False)
        self.tombol_bersihkan.setEnabled(False)
        self.tombol_tutup.setEnabled(False)

        self._hasil_hitung = None

        def kerja():
            try:
                data = hitung_kalibrasi_stereo(pasangan)
                path = simpan_kalibrasi(data)
                self._hasil_hitung = {"ok": True, "data": data, "path": path}
            except Exception as exc:
                self._hasil_hitung = {"ok": False, "error": str(exc)}

        self._hitung_thread = threading.Thread(target=kerja, daemon=True)
        self._hitung_thread.start()

    def _selesai_hitung(self):
        self._hitung_thread = None
        hasil = self._hasil_hitung
        self.tombol_ambil.setEnabled(True)
        self.tombol_hitung.setEnabled(True)
        self.tombol_bersihkan.setEnabled(True)
        self.tombol_tutup.setEnabled(True)

        if not hasil:
            return
        if hasil.get("ok"):
            data = hasil["data"]
            self.label_pesan.setText(
                "KALIBRASI BERHASIL disimpan ke %s (RMS stereo %.3f px, "
                "baseline %.2f mm, %d gambar)"
                % (hasil["path"], data["rms_stereo"], data["baseline_mm"],
                   data["num_images"])
            )
            self.kalibrasi_diperbarui.emit()
            QMessageBox.information(
                self, "Kalibrasi Berhasil",
                "Kalibrasi stereo tersimpan.\nRMS stereo: %.3f px\nBaseline: %.2f mm"
                % (data["rms_stereo"], data["baseline_mm"]),
            )
        else:
            self.label_pesan.setText("KALIBRASI GAGAL: %s" % hasil.get("error"))
            QMessageBox.warning(
                self, "Kalibrasi Gagal",
                "Kalibrasi tidak berhasil:\n%s" % hasil.get("error"),
            )

    def _bersihkan_gambar(self):
        if self._hitung_thread is not None and self._hitung_thread.is_alive():
            return
        jawab = QMessageBox.question(
            self, "Bersihkan Gambar",
            "Hapus semua gambar kalibrasi yang tersimpan?",
            QMessageBox.Yes | QMessageBox.No,
        )
        if jawab != QMessageBox.Yes:
            return
        for folder in (config.CALIB_LEFT_DIR, config.CALIB_RIGHT_DIR):
            for nama in os.listdir(folder):
                if nama.lower().endswith((".png", ".jpg", ".jpeg")):
                    try:
                        os.remove(os.path.join(folder, nama))
                    except OSError:
                        pass
        self._perbarui_hitungan_pasangan()
        self.label_pesan.setText("Gambar kalibrasi dibersihkan.")

    def _tutup(self):
        if self._hitung_thread is not None and self._hitung_thread.is_alive():
            return
        self._timer.stop()
        self.accept()

    def closeEvent(self, event):
        if self._hitung_thread is not None and self._hitung_thread.is_alive():
            event.ignore()
            return
        self._timer.stop()
        super(CalibrationDialog, self).closeEvent(event)
