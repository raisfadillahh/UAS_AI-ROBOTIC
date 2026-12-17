"""
Lokalisasi 3D dari piksel + kedalaman, referensi sudut pan/tilt, dan
pelacak sudut servo (smoothing, deadband, batas aman).

Konvensi koordinat kamera OpenCV:
  X = kanan (cm), Y = bawah (cm), Z = depan (cm)
Referensi sudut:
  pan  = atan2(X, Z)      (positif = target di kanan)
  tilt = atan2(-Y, Z)     (positif = target di atas)
"""

import math
import time

import config


def hitung_xyz(u, v, depth_cm, fx, fy, cx, cy):
    """Proyeksi balik piksel (u, v) + kedalaman Z menjadi koordinat 3D (cm)."""
    if depth_cm is None or depth_cm <= 0:
        return None
    Z = float(depth_cm)
    X = (float(u) - float(cx)) * Z / float(fx)
    Y = (float(v) - float(cy)) * Z / float(fy)
    return {"X": X, "Y": Y, "Z": Z}


def hitung_pan_tilt(X, Y, Z):
    """Referensi sudut pan/tilt (derajat) dari koordinat 3D kamera."""
    if Z is None or Z <= 0:
        return None
    pan = math.degrees(math.atan2(float(X), float(Z)))
    tilt = math.degrees(math.atan2(-float(Y), float(Z)))
    return {"pan_ref": pan, "tilt_ref": tilt}


def hitung_pan_tilt_piksel(u, v, lebar, tinggi, hfov_deg=None):
    """
    Referensi sudut pan/tilt (derajat) dari posisi piksel target (tracking 2D).
    Dipakai saat kalibrasi stereo belum ada / depth tidak valid agar servo
    tetap mengikuti objek yang terdeteksi kamera.
    """
    if lebar is None or tinggi is None or lebar <= 0 or tinggi <= 0:
        return None
    hfov = float(hfov_deg if hfov_deg is not None else config.CAMERA_HFOV_DEG)
    fx = (float(lebar) / 2.0) / math.tan(math.radians(hfov) / 2.0)
    fy = fx
    cx = float(lebar) / 2.0
    cy = float(tinggi) / 2.0
    pan = math.degrees(math.atan2(float(u) - cx, fx))
    tilt = math.degrees(math.atan2(-(float(v) - cy), fy))
    return {"pan_ref": pan, "tilt_ref": tilt}


def _jepit(nilai, batas_min, batas_max):
    return max(batas_min, min(batas_max, float(nilai)))


def referensi_ke_servo(pan_ref, tilt_ref):
    """Konversi referensi sudut kamera menjadi sudut servo (dalam batas aman)."""
    pan = config.SERVO_PAN_CENTER + config.SERVO_PAN_SIGN * float(pan_ref)
    tilt = config.SERVO_TILT_CENTER + config.SERVO_TILT_SIGN * float(tilt_ref)
    return (
        _jepit(pan, config.SERVO_PAN_MIN, config.SERVO_PAN_MAX),
        _jepit(tilt, config.SERVO_TILT_MIN, config.SERVO_TILT_MAX),
    )


class ServoTracker(object):
    """
    Menghaluskan sudut servo (EMA), menerapkan deadband dan interval minimum
    antar perintah. update() mengembalikan (pan, tilt) bila ada perintah baru
    yang layak dikirim, atau None bila servo harus menahan posisi.
    """

    def __init__(self):
        self.pan = float(config.SERVO_PAN_CENTER)
        self.tilt = float(config.SERVO_TILT_CENTER)
        self._kirim_pan = self.pan
        self._kirim_tilt = self.tilt
        self._waktu_kirim_terakhir = 0.0
        self._offset_pan = float(config.SERVO_PAN_OFFSET_DEG)
        self._offset_tilt = float(config.SERVO_TILT_OFFSET_DEG)

    def set_offset(self, offset_pan, offset_tilt):
        self._offset_pan = float(offset_pan)
        self._offset_tilt = float(offset_tilt)

    def pusatkan(self):
        self.pan = float(config.SERVO_PAN_CENTER)
        self.tilt = float(config.SERVO_TILT_CENTER)
        self._kirim_pan = self.pan
        self._kirim_tilt = self.tilt

    def sudut_saat_ini(self):
        return self.pan, self.tilt

    def _perbarui(self, target_pan, target_tilt, sekarang):
        a = float(config.SERVO_SMOOTHING)
        self.pan += (target_pan - self.pan) * a
        self.tilt += (target_tilt - self.tilt) * a

        if sekarang - self._waktu_kirim_terakhir < float(config.SERVO_COMMAND_MIN_INTERVAL):
            return None

        d_pan = abs(self.pan - self._kirim_pan)
        d_tilt = abs(self.tilt - self._kirim_tilt)
        if d_pan < float(config.SERVO_DEADBAND_DEG) and d_tilt < float(config.SERVO_DEADBAND_DEG):
            return None

        self._waktu_kirim_terakhir = sekarang
        self._kirim_pan = round(self.pan, 1)
        self._kirim_tilt = round(self.tilt, 1)
        return self._kirim_pan, self._kirim_tilt

    def update(self, pan_ref, tilt_ref, sekarang=None):
        if sekarang is None:
            sekarang = time.monotonic()
        target_pan, target_tilt = referensi_ke_servo(pan_ref, tilt_ref)
        target_pan = _jepit(
            target_pan + self._offset_pan,
            config.SERVO_PAN_MIN, config.SERVO_PAN_MAX,
        )
        target_tilt = _jepit(
            target_tilt + self._offset_tilt,
            config.SERVO_TILT_MIN, config.SERVO_TILT_MAX,
        )
        return self._perbarui(target_pan, target_tilt, sekarang)

    def update_rel(self, d_pan_ref, d_tilt_ref, sekarang=None):
        """
        Tracking closed-loop: koreksi sudut relatif terhadap orientasi kamera
        saat ini (dipakai saat kamera/laser terpasang di mekanik pan/tilt).
        """
        if sekarang is None:
            sekarang = time.monotonic()
        gain = float(config.SERVO_TRACK_GAIN)
        target_pan = _jepit(
            self.pan + config.SERVO_PAN_SIGN * gain * float(d_pan_ref)
            + self._offset_pan,
            config.SERVO_PAN_MIN, config.SERVO_PAN_MAX,
        )
        target_tilt = _jepit(
            self.tilt + config.SERVO_TILT_SIGN * gain * float(d_tilt_ref)
            + self._offset_tilt,
            config.SERVO_TILT_MIN, config.SERVO_TILT_MAX,
        )
        return self._perbarui(target_pan, target_tilt, sekarang)
