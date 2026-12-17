"""
GUI utama UAS AI for Robotics (PyQt5).

Menampilkan:
  - Live kamera kiri & kanan (dengan bounding box + label + teks overlay)
  - Disparity map (StereoSGBM)
  - Informasi target, koordinat 3D X/Y/Z (cm), jarak, disparity
  - Referensi sudut PAN/TILT dan sudut servo
  - FPS, status kamera, status Arduino, status depth, status servo
  - Tombol MULAI, STOP, KALIBRASI, EMERGENCY STOP

GUI tetap responsif karena penangkapan kamera dan pemrosesan berat berjalan
di thread terpisah; GUI hanya menarik hasil terbaru lewat QTimer.
"""

import cv2
import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

import config
from camera import CameraThread
from stereo import StereoProcessor
from control import ArduinoController
from gui.worker import ProcessWorker
from gui.calibration_dialog import CalibrationDialog


STYLE_APLIKASI = """
QMainWindow, QDialog { background-color: #12161f; }
QWidget { color: #e6edf3; font-family: "DejaVu Sans", sans-serif; font-size: 12px; }
QGroupBox {
    border: 1px solid #2a3342;
    border-radius: 8px;
    margin-top: 12px;
    padding-top: 10px;
    font-weight: bold;
    color: #9fb3c8;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
}
QLabel#judul { font-size: 18px; font-weight: bold; color: #f0f6fc; }
QLabel#fps { color: #9fb3c8; font-family: "DejaVu Sans Mono", monospace; }
QLabel#footer { padding: 6px 4px; font-weight: bold; }
QPushButton {
    background-color: #223047;
    color: #e6edf3;
    border: 1px solid #33455f;
    border-radius: 6px;
    padding: 9px 18px;
    font-weight: bold;
    min-height: 22px;
}
QPushButton:hover { background-color: #2c3e5c; }
QPushButton:disabled { background-color: #1a212d; color: #5b6775; border-color: #222c3a; }
QPushButton#mulai { background-color: #166534; border-color: #22c55e; }
QPushButton#mulai:hover { background-color: #15803d; }
QPushButton#stop { background-color: #7c2d12; border-color: #fb923c; }
QPushButton#stop:hover { background-color: #9a3412; }
QPushButton#kalibrasi { background-color: #1e3a8a; border-color: #60a5fa; }
QPushButton#kalibrasi:hover { background-color: #1d4ed8; }
QPushButton#estop {
    background-color: #991b1b;
    border: 2px solid #ef4444;
    color: #ffffff;
    font-size: 15px;
    padding: 11px 26px;
}
QPushButton#estop:hover { background-color: #b91c1c; }
"""

WARNA_CHIP = {
    "ok": "background-color:#14532d; color:#bbf7d0;",
    "warn": "background-color:#713f12; color:#fde68a;",
    "err": "background-color:#7f1d1d; color:#fecaca;",
    "info": "background-color:#1e3a5f; color:#bfdbfe;",
    "off": "background-color:#1f2937; color:#9ca3af;",
    "estop": "background-color:#b91c1c; color:#ffffff; border:1px solid #ef4444;",
}


def _frame_ke_pixmap(frame_bgr, lebar, tinggi):
    if frame_bgr is None:
        return None
    if frame_bgr.shape[1] == lebar and frame_bgr.shape[0] == tinggi:
        kecil = frame_bgr
    elif frame_bgr.shape[1] > lebar or frame_bgr.shape[0] > tinggi:
        kecil = cv2.resize(frame_bgr, (lebar, tinggi), interpolation=cv2.INTER_AREA)
    else:
        kecil = cv2.resize(frame_bgr, (lebar, tinggi), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(kecil, cv2.COLOR_BGR2RGB)
    qimg = QImage(rgb.data, lebar, tinggi, 3 * lebar, QImage.Format_RGB888).copy()
    return QPixmap.fromImage(qimg)


class MainWindow(QMainWindow):
    def __init__(self, smoke_test_seconds=None):
        super(MainWindow, self).__init__()
        self.smoke_test_seconds = smoke_test_seconds
        self.setWindowTitle(config.WINDOW_TITLE)
        self.resize(1240, 900)
        self.setStyleSheet(STYLE_APLIKASI)

        self.running = False
        self.cam_kiri = None
        self.cam_kanan = None
        self.worker = None
        self.stereo = StereoProcessor()
        self.arduino = ArduinoController()
        self.arduino.start()
        self._estop_terlihat = False
        self._hasil_terakhir = None
        self._dibersihkan = False

        self._bangun_ui()
        self._tampilkan_placeholder()
        self._perbarui_tombol()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(int(config.GUI_TIMER_MS))

        if self.smoke_test_seconds:
            QTimer.singleShot(500, self._mulai)
            QTimer.singleShot(
                int(float(self.smoke_test_seconds) * 1000), self._smoke_selesai
            )

    # ------------------------------------------------------------------ UI
    def _buat_chip(self, teks="-" ):
        chip = QLabel(teks)
        chip.setAlignment(Qt.AlignCenter)
        chip.setMinimumWidth(120)
        self._set_chip(chip, teks, "off")
        return chip

    def _set_chip(self, label, teks, state):
        label.setText(teks)
        label.setStyleSheet(
            "QLabel { border-radius: 10px; padding: 4px 10px; font-weight: bold; %s }"
            % WARNA_CHIP.get(state, WARNA_CHIP["off"])
        )

    def _bangun_ui(self):
        pusat = QWidget()
        self.setCentralWidget(pusat)
        akar = QVBoxLayout(pusat)
        akar.setContentsMargins(12, 10, 12, 10)
        akar.setSpacing(8)

        # ----- Header: judul + chip status + FPS -----
        header = QHBoxLayout()
        judul = QLabel("UAS AI for Robotics - Stereo Vision & Servo Control")
        judul.setObjectName("judul")
        header.addWidget(judul)
        header.addStretch(1)

        self.chip_kamera_kiri = self._buat_chip("Kamera Kiri: -")
        self.chip_kamera_kanan = self._buat_chip("Kamera Kanan: -")
        self.chip_arduino = self._buat_chip("Arduino: -")
        self.chip_depth = self._buat_chip("Depth: -")
        self.chip_servo = self._buat_chip("Servo: -")
        for chip in (self.chip_kamera_kiri, self.chip_kamera_kanan,
                     self.chip_arduino, self.chip_depth, self.chip_servo):
            header.addWidget(chip)
        akar.addLayout(header)

        self.label_fps = QLabel("FPS Kam L/R: - | FPS Proses: -")
        self.label_fps.setObjectName("fps")
        akar.addWidget(self.label_fps)

        # ----- Kamera kiri & kanan -----
        baris_kamera = QHBoxLayout()
        self.label_kiri = self._buat_label_kamera()
        self.label_kanan = self._buat_label_kamera()
        baris_kamera.addWidget(self._bungkus("Kamera Kiri", self.label_kiri))
        baris_kamera.addWidget(self._bungkus("Kamera Kanan", self.label_kanan))
        akar.addLayout(baris_kamera)

        # ----- Disparity map + panel informasi -----
        baris_tengah = QHBoxLayout()
        self.label_disparity = self._buat_label_kamera()
        baris_tengah.addWidget(self._bungkus("Disparity Map (StereoSGBM)", self.label_disparity))

        kotak_info = QGroupBox("Informasi Target & Sistem")
        grid = QGridLayout(kotak_info)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(4)

        self.info_labels = {}
        baris = [
            ("target", "Target"),
            ("status_deteksi", "Status Deteksi"),
            ("x", "Koordinat X"),
            ("y", "Koordinat Y"),
            ("z", "Koordinat Z"),
            ("jarak", "Jarak (Z)"),
            ("disparity", "Disparity"),
            ("pan_ref", "Referensi PAN"),
            ("tilt_ref", "Referensi TILT"),
            ("sudut_servo", "Sudut Servo"),
            ("status_depth", "Status Depth"),
            ("status_kalibrasi", "Kalibrasi"),
            ("fps_proses", "FPS Proses"),
            ("status_serial", "Serial Arduino"),
            ("laser", "Laser"),
        ]
        for i, (kunci, nama) in enumerate(baris):
            lbl_nama = QLabel(nama)
            lbl_nama.setStyleSheet("color:#8fa3b8; font-weight:normal;")
            lbl_nilai = QLabel("-")
            lbl_nilai.setStyleSheet(
                "color:#e6edf3; font-family:'DejaVu Sans Mono', monospace;"
            )
            lbl_nilai.setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(lbl_nama, i, 0)
            grid.addWidget(lbl_nilai, i, 1)
            self.info_labels[kunci] = lbl_nilai

        baris_offset = len(baris)
        self.spin_offset_pan = self._buat_spin_offset(
            config.SERVO_PAN_OFFSET_DEG
        )
        self.spin_offset_tilt = self._buat_spin_offset(
            config.SERVO_TILT_OFFSET_DEG
        )
        for i, (nama, spin) in enumerate((
            ("Koreksi Laser PAN", self.spin_offset_pan),
            ("Koreksi Laser TILT", self.spin_offset_tilt),
        )):
            lbl_nama = QLabel(nama)
            lbl_nama.setStyleSheet("color:#8fa3b8; font-weight:normal;")
            grid.addWidget(lbl_nama, baris_offset + i, 0)
            grid.addWidget(spin, baris_offset + i, 1)
        self.spin_offset_pan.valueChanged.connect(self._offset_laser_changed)
        self.spin_offset_tilt.valueChanged.connect(self._offset_laser_changed)
        grid.setColumnStretch(1, 1)
        baris_tengah.addWidget(kotak_info, 1)
        akar.addLayout(baris_tengah)

        # ----- Tombol -----
        baris_tombol = QHBoxLayout()
        self.tombol_mulai = QPushButton("MULAI")
        self.tombol_mulai.setObjectName("mulai")
        self.tombol_stop = QPushButton("STOP")
        self.tombol_stop.setObjectName("stop")
        self.tombol_kalibrasi = QPushButton("KALIBRASI")
        self.tombol_kalibrasi.setObjectName("kalibrasi")
        self.tombol_estop = QPushButton("EMERGENCY STOP")
        self.tombol_estop.setObjectName("estop")

        self.tombol_mulai.clicked.connect(self._mulai)
        self.tombol_stop.clicked.connect(self._stop)
        self.tombol_kalibrasi.clicked.connect(self._kalibrasi)
        self.tombol_estop.clicked.connect(self._estop)

        baris_tombol.addWidget(self.tombol_mulai)
        baris_tombol.addWidget(self.tombol_stop)
        baris_tombol.addWidget(self.tombol_kalibrasi)
        baris_tombol.addStretch(1)
        baris_tombol.addWidget(self.tombol_estop)
        akar.addLayout(baris_tombol)

        self.label_footer = QLabel("Siap. Tekan MULAI untuk memulai.")
        self.label_footer.setObjectName("footer")
        self.label_footer.setWordWrap(True)
        self.label_footer.setStyleSheet("color:#9fb3c8;")
        akar.addWidget(self.label_footer)

    def _buat_spin_offset(self, nilai_awal):
        spin = QDoubleSpinBox()
        spin.setRange(-30.0, 30.0)
        spin.setSingleStep(0.5)
        spin.setDecimals(1)
        spin.setSuffix(" deg")
        spin.setValue(float(nilai_awal))
        spin.setStyleSheet(
            "QDoubleSpinBox { background-color:#1a2333; color:#e6edf3; "
            "border:1px solid #33455f; border-radius:4px; padding:2px 6px; }"
        )
        return spin

    def _offset_laser_changed(self, *_args):
        if self.worker is not None:
            self.worker.set_laser_offset(
                self.spin_offset_pan.value(),
                self.spin_offset_tilt.value(),
            )

    def _buat_label_kamera(self):
        label = QLabel()
        label.setAlignment(Qt.AlignCenter)
        label.setFixedSize(config.DISPLAY_W, config.DISPLAY_H)
        label.setStyleSheet(
            "background-color:#0a0e14; color:#7f8c9b; border-radius:6px;"
        )
        return label

    def _bungkus(self, judul, widget):
        kotak = QGroupBox(judul)
        tata = QVBoxLayout(kotak)
        tata.addWidget(widget)
        return kotak

    def _pesan(self, teks, level="info"):
        warna = {
            "ok": "#7dffb3",
            "warn": "#ffd479",
            "err": "#ff8a8a",
            "info": "#9fb3c8",
        }.get(level, "#9fb3c8")
        self.label_footer.setStyleSheet("color:%s;" % warna)
        self.label_footer.setText(teks)

    # ------------------------------------------------------------------ status
    def _perbarui_tombol(self):
        self.tombol_stop.setEnabled(self.running)
        self.tombol_kalibrasi.setEnabled(self.running)
        self.tombol_mulai.setEnabled(True)
        self.tombol_estop.setEnabled(True)

    def _tampilkan_placeholder(self):
        for label in (self.label_kiri, self.label_kanan):
            label.setPixmap(QPixmap())
            label.setText("Tidak ada frame\n(tekan MULAI)")
        self.label_disparity.setPixmap(QPixmap())
        self.label_disparity.setText("Disparity belum tersedia")
        for kunci, label in self.info_labels.items():
            if kunci == "status_serial":
                continue
            if kunci == "status_kalibrasi":
                label.setText(self.stereo.status)
            else:
                label.setText("-")

    def _set_gambar(self, label, frame_bgr, teks_kosong="Menunggu frame..."):
        if frame_bgr is None:
            label.setPixmap(QPixmap())
            label.setText(teks_kosong)
            return
        label.setPixmap(_frame_ke_pixmap(
            frame_bgr, config.DISPLAY_W, config.DISPLAY_H
        ))

    def _refresh(self):
        st_arduino = self.arduino.get_status()

        # Chip Arduino
        if st_arduino["estop"]:
            self._set_chip(self.chip_arduino, "Arduino: E-STOP", "estop")
        elif st_arduino["connected"] and st_arduino["responsive"]:
            self._set_chip(self.chip_arduino, "Arduino: Terhubung", "ok")
        elif st_arduino["connected"]:
            self._set_chip(self.chip_arduino, "Arduino: Menunggu", "warn")
        else:
            self._set_chip(self.chip_arduino, "Arduino: Terputus", "err")

        info_serial = "Terputus"
        if st_arduino["connected"]:
            if st_arduino["responsive"]:
                info_serial = "Terhubung %s @ %d" % (
                    st_arduino["port"], st_arduino["baud"])
            else:
                info_serial = "Port terbuka, menunggu status..."
        if st_arduino["last_error"] and not st_arduino["responsive"]:
            info_serial += " | %s" % st_arduino["last_error"]
        self.info_labels["status_serial"].setText(info_serial)

        # Banner E-STOP
        if st_arduino["estop"]:
            if not self._estop_terlihat:
                self._estop_terlihat = True
                self._pesan(
                    "EMERGENCY STOP AKTIF - servo dikunci. Tekan MULAI untuk reset.",
                    "err",
                )
        elif self._estop_terlihat:
            self._estop_terlihat = False
            if self.running:
                self._pesan("E-STOP dilepas. Sistem melanjutkan.", "ok")
            else:
                self._pesan("E-STOP dilepas.", "info")

        if not (self.running and self.worker is not None):
            self._set_chip(self.chip_kamera_kiri, "Kamera Kiri: Mati", "off")
            self._set_chip(self.chip_kamera_kanan, "Kamera Kanan: Mati", "off")
            self._set_chip(self.chip_depth, "Depth: Menunggu", "off")
            self._set_chip(self.chip_servo, "Servo: Menunggu", "off")
            self.label_fps.setText("FPS Kam L/R: - | FPS Proses: -")
            return

        hasil = self.worker.get_result()
        self._hasil_terakhir = hasil

        # Chip kamera
        for chip, nama, cam in (
            (self.chip_kamera_kiri, "Kamera Kiri", self.cam_kiri),
            (self.chip_kamera_kanan, "Kamera Kanan", self.cam_kanan),
        ):
            if cam is None:
                self._set_chip(chip, "%s: Mati" % nama, "off")
                continue
            status, _err = cam.get_status()
            if status == "Aktif":
                self._set_chip(chip, "%s: OK (%.0f)" % (nama, cam.get_fps()), "ok")
            elif status == "Error":
                self._set_chip(chip, "%s: Error" % nama, "err")
            else:
                self._set_chip(chip, "%s: %s" % (nama, status), "warn")

        # Gambar
        self._set_gambar(self.label_kiri, hasil["kiri"])
        self._set_gambar(self.label_kanan, hasil["kanan"])
        if hasil["disparity"] is not None:
            self._set_gambar(self.label_disparity, hasil["disparity"])
        else:
            self.label_disparity.setPixmap(QPixmap())
            if not hasil["calibrated"]:
                self.label_disparity.setText(
                    "Disparity nonaktif\nkalibrasi stereo belum dilakukan"
                )
            else:
                self.label_disparity.setText("Menghitung disparity...")

        # Info target & sistem
        target = hasil["target"]
        if target is not None:
            self.info_labels["target"].setText(target["label"])
            self.info_labels["status_deteksi"].setText("Terdeteksi")
        else:
            self.info_labels["target"].setText("-")
            self.info_labels["status_deteksi"].setText("Tidak ada target")

        xyz = hasil["xyz"]
        if xyz is not None:
            self.info_labels["x"].setText("%.2f cm" % xyz["X"])
            self.info_labels["y"].setText("%.2f cm" % xyz["Y"])
            self.info_labels["z"].setText("%.2f cm" % xyz["Z"])
            self.info_labels["jarak"].setText("%.2f cm" % hasil["z_cm"])
        else:
            for k in ("x", "y", "z", "jarak"):
                self.info_labels[k].setText("-")

        if hasil["disparity_px"] is not None:
            self.info_labels["disparity"].setText("%.2f px" % hasil["disparity_px"])
        else:
            self.info_labels["disparity"].setText("-")

        sudut = hasil["sudut_ref"]
        if sudut is not None:
            self.info_labels["pan_ref"].setText("%.2f deg" % sudut["pan_ref"])
            self.info_labels["tilt_ref"].setText("%.2f deg" % sudut["tilt_ref"])
        else:
            self.info_labels["pan_ref"].setText("-")
            self.info_labels["tilt_ref"].setText("-")

        servo_target = hasil["servo_target"]
        if servo_target is not None:
            self.info_labels["sudut_servo"].setText(
                "PAN %d deg / TILT %d deg (aktif)"
                % (int(round(servo_target[0])), int(round(servo_target[1])))
            )
        else:
            pn, tl = hasil["servo_now"]
            self.info_labels["sudut_servo"].setText(
                "PAN %d deg / TILT %d deg (tahan)"
                % (int(round(pn)), int(round(tl)))
            )

        self.info_labels["status_depth"].setText(hasil["status_depth"])
        self.info_labels["laser"].setText(
            "Aktif (mengikuti target)" if hasil.get("laser_on") else "Mati"
        )
        self.info_labels["status_kalibrasi"].setText(hasil["stereo_status"])
        self.info_labels["fps_proses"].setText("%.1f" % hasil["fps_proses"])

        # Chip Depth
        if not hasil["calibrated"]:
            self._set_chip(self.chip_depth, "Depth: Belum kalibrasi", "warn")
        elif hasil["depth_valid"]:
            self._set_chip(self.chip_depth, "Depth: Valid", "ok")
        elif target is not None:
            self._set_chip(self.chip_depth, "Depth: Tidak valid", "warn")
        else:
            self._set_chip(self.chip_depth, "Depth: Menunggu target", "off")

        # Chip Servo
        if st_arduino["estop"]:
            self._set_chip(self.chip_servo, "Servo: E-STOP", "estop")
        elif not (st_arduino["connected"] and st_arduino["responsive"]):
            self._set_chip(self.chip_servo, "Servo: Tidak terhubung", "off")
        elif servo_target is not None:
            self._set_chip(self.chip_servo, "Servo: Aktif", "ok")
        else:
            self._set_chip(self.chip_servo, "Servo: Hold", "info")

        # FPS
        f_l = self.cam_kiri.get_fps() if self.cam_kiri is not None else 0.0
        f_r = self.cam_kanan.get_fps() if self.cam_kanan is not None else 0.0
        self.label_fps.setText(
            "FPS Kam L/R: %.1f / %.1f | FPS Proses: %.1f"
            % (f_l, f_r, hasil["fps_proses"])
        )

    # ------------------------------------------------------------------ aksi
    def _mulai(self):
        if self.running:
            if self.arduino.is_estop():
                if self.arduino.reset_estop():
                    if self.worker is not None:
                        self.worker.set_estop(False)
                    self._pesan("E-STOP direset. Sistem melanjutkan.", "ok")
                else:
                    self._pesan(
                        "Reset E-STOP gagal (Arduino belum terhubung). "
                        "Pastikan kabel serial terpasang lalu tekan MULAI lagi.",
                        "err",
                    )
            return

        self.stereo = StereoProcessor()
        self.cam_kiri = CameraThread(
            "kamera-kiri", config.CAMERA_LEFT_ID,
            config.PROCESS_W, config.PROCESS_H, config.CAPTURE_FPS,
            config.CAMERA_FLIP_LEFT,
            sensor_mode=config.CAMERA_SENSOR_MODE,
            src_w=config.CAMERA_SRC_W, src_h=config.CAMERA_SRC_H,
        )
        self.cam_kanan = CameraThread(
            "kamera-kanan", config.CAMERA_RIGHT_ID,
            config.PROCESS_W, config.PROCESS_H, config.CAPTURE_FPS,
            config.CAMERA_FLIP_RIGHT,
            sensor_mode=config.CAMERA_SENSOR_MODE,
            src_w=config.CAMERA_SRC_W, src_h=config.CAMERA_SRC_H,
        )
        self.cam_kiri.start()
        self.cam_kanan.start()

        self.worker = ProcessWorker(
            self.cam_kiri, self.cam_kanan, self.stereo, self.arduino
        )
        self.worker.set_laser_offset(
            self.spin_offset_pan.value(),
            self.spin_offset_tilt.value(),
        )
        self.worker.start()
        self.running = True
        self._perbarui_tombol()

        if self.arduino.is_estop():
            QTimer.singleShot(2500, self._coba_reset_estop_awal)
        self._pesan(
            "Sistem dimulai: kamera, deteksi, servo tracking, dan laser "
            "mengikuti target berjalan.",
            "ok",
        )

    def _coba_reset_estop_awal(self):
        if not self.running:
            return
        if self.arduino.is_estop() and self.arduino.reset_estop():
            if self.worker is not None:
                self.worker.set_estop(False)
            self._pesan("E-STOP direset otomatis setelah Arduino siap.", "ok")

    def _stop(self):
        if not self.running:
            return
        if self.worker is not None:
            self.worker.stop()
            self.worker.join(timeout=2.0)
            self.worker = None
        for cam, nama in ((self.cam_kiri, "kiri"), (self.cam_kanan, "kanan")):
            if cam is not None:
                cam.stop()
        for cam in (self.cam_kiri, self.cam_kanan):
            if cam is not None:
                cam.join(timeout=3.0)
        self.cam_kiri = None
        self.cam_kanan = None
        self.running = False
        self.arduino.kirim_hold()
        self._tampilkan_placeholder()
        self._perbarui_tombol()
        self._pesan(
            "Sistem dihentikan. Kamera mati; servo menahan posisi (watchdog).",
            "info",
        )

    def _kalibrasi(self):
        if not self.running or self.cam_kiri is None or self.cam_kanan is None:
            self._pesan("Tekan MULAI dulu sebelum membuka kalibrasi.", "warn")
            return
        dialog = CalibrationDialog(self.cam_kiri, self.cam_kanan, self)
        dialog.kalibrasi_diperbarui.connect(self._muat_ulang_kalibrasi)
        dialog.exec_()

    def _muat_ulang_kalibrasi(self):
        self.stereo = StereoProcessor()
        if self.worker is not None:
            self.worker.set_stereo(self.stereo)
        state = "ok" if self.stereo.calibrated else "warn"
        self._pesan("Kalibrasi dimuat: %s" % self.stereo.status, state)

    def _estop(self):
        self.arduino.emergency_stop()
        if self.worker is not None:
            self.worker.set_estop(True)
        self._pesan(
            "EMERGENCY STOP ditekan! Servo dikunci dan laser dimatikan. "
            "Tekan MULAI untuk reset.",
            "err",
        )

    # ------------------------------------------------------------------ tutup
    def _smoke_selesai(self):
        try:
            self.grab().save("/tmp/opencode/gui_smoke.png")
        except Exception:
            pass
        hasil = self.worker.get_result() if self.worker is not None else {}
        st_arduino = self.arduino.get_status()
        status_kiri = self.cam_kiri.get_status()[0] if self.cam_kiri else "Mati"
        status_kanan = self.cam_kanan.get_status()[0] if self.cam_kanan else "Mati"
        print(
            "SMOKE TEST: running=%s kamL=%s kamR=%s fps_proc=%.1f "
            "target=%s calibrated=%s arduino_connected=%s estop=%s"
            % (
                self.running,
                status_kiri,
                status_kanan,
                float(hasil.get("fps_proses", 0.0)),
                "ya" if hasil.get("target") is not None else "tidak",
                "ya" if hasil.get("calibrated") else "tidak",
                "ya" if st_arduino["connected"] else "tidak",
                "ya" if st_arduino["estop"] else "tidak",
            )
        )
        self._stop()
        self.close()

    def closeEvent(self, event):
        self._timer.stop()
        try:
            self._stop()
        except Exception:
            pass
        try:
            self.arduino.stop()
        except Exception:
            pass
        super(MainWindow, self).closeEvent(event)


def run_app(smoke_test_seconds=None):
    aplikasi = QApplication.instance()
    if aplikasi is None:
        aplikasi = QApplication([])
    aplikasi.setStyle("Fusion")
    jendela = MainWindow(smoke_test_seconds=smoke_test_seconds)
    jendela.show()
    return aplikasi.exec_()
