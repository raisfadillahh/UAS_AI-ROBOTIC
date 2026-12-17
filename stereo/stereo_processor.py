"""
Pemrosesan stereo: rectification, disparity StereoSGBM, dan estimasi depth.

PENTING: modul ini TIDAK pernah membuat parameter kalibrasi palsu. Bila file
kalibrasi tidak ada / tidak valid / ukurannya tidak cocok dengan resolusi
proses, maka calibrated=False dan semua fungsi depth mengembalikan status
tidak valid sehingga sistem tetap aman (servo menahan posisi).
"""

import json
import os

import cv2
import numpy as np

import config


class StereoProcessor(object):
    def __init__(self, calib_file=None):
        self.calib_file = calib_file or config.CALIB_FILE
        self.calibrated = False
        self.status = "Belum terkalibrasi"
        self.data = None

        self.map1_l = None
        self.map2_l = None
        self.map1_r = None
        self.map2_r = None
        self.sgbm = None

        # Intrinsik hasil stereoRectify (kamera kiri ter-rektifikasi)
        self.fx = 0.0
        self.fy = 0.0
        self.cx = 0.0
        self.cy = 0.0
        self.baseline_mm = 0.0
        self.size = (config.PROCESS_W, config.PROCESS_H)

        self._muat()

    def _reset(self):
        self.calibrated = False
        self.data = None
        self.map1_l = self.map2_l = self.map1_r = self.map2_r = None
        self.sgbm = None
        self.fx = self.fy = self.cx = self.cy = 0.0
        self.baseline_mm = 0.0

    def _muat(self):
        self._reset()
        path = self.calib_file
        if not os.path.isfile(path):
            self.status = "Belum terkalibrasi (file kalibrasi belum ada)"
            return
        try:
            with open(path, "r") as f:
                data = json.load(f)

            wajib = [
                "image_size", "K1", "D1", "K2", "D2", "R", "T",
                "R1", "R2", "P1", "P2", "Q", "baseline_mm",
            ]
            for k in wajib:
                if k not in data:
                    raise ValueError("kunci '%s' tidak ada" % k)

            lebar = int(data["image_size"][0])
            tinggi = int(data["image_size"][1])
            if (lebar, tinggi) != (config.PROCESS_W, config.PROCESS_H):
                self.status = (
                    "Kalibrasi tidak cocok: %dx%d vs proses %dx%d"
                    % (lebar, tinggi, config.PROCESS_W, config.PROCESS_H)
                )
                return

            K1 = np.array(data["K1"], dtype=np.float64)
            D1 = np.array(data["D1"], dtype=np.float64).reshape(-1)
            R1 = np.array(data["R1"], dtype=np.float64)
            P1 = np.array(data["P1"], dtype=np.float64)
            R2 = np.array(data["R2"], dtype=np.float64)
            P2 = np.array(data["P2"], dtype=np.float64)

            ukuran = (config.PROCESS_W, config.PROCESS_H)
            self.map1_l, self.map2_l = cv2.initUndistortRectifyMap(
                K1, D1, R1, P1, ukuran, cv2.CV_32FC1
            )
            self.map1_r, self.map2_r = cv2.initUndistortRectifyMap(
                K1, D1, R2, P2, ukuran, cv2.CV_32FC1
            )

            self.fx = float(P1[0, 0])
            self.fy = float(P1[1, 1])
            self.cx = float(P1[0, 2])
            self.cy = float(P1[1, 2])
            self.baseline_mm = float(data["baseline_mm"])
            if self.fx <= 0 or self.baseline_mm <= 0:
                raise ValueError("fx/baseline tidak valid")

            mode_sgbm = {
                "SGBM": cv2.STEREO_SGBM_MODE_SGBM,
                "3WAY": cv2.STEREO_SGBM_MODE_SGBM_3WAY,
                "HH": cv2.STEREO_SGBM_MODE_HH,
            }.get(getattr(config, "SGBM_MODE", "SGBM"), cv2.STEREO_SGBM_MODE_SGBM)

            self.sgbm = cv2.StereoSGBM_create(
                minDisparity=config.SGBM_MIN_DISPARITY,
                numDisparities=config.SGBM_NUM_DISPARITIES,
                blockSize=config.SGBM_BLOCK_SIZE,
                P1=config.SGBM_P1,
                P2=config.SGBM_P2,
                disp12MaxDiff=config.SGBM_DISP12_MAX_DIFF,
                preFilterCap=config.SGBM_PRE_FILTER_CAP,
                uniquenessRatio=config.SGBM_UNIQUENESS_RATIO,
                speckleWindowSize=config.SGBM_SPECKLE_WINDOW_SIZE,
                speckleRange=config.SGBM_SPECKLE_RANGE,
                mode=mode_sgbm,
            )

            self.data = data
            self.size = ukuran
            self.calibrated = True
            self.status = "Terkalibrasi (%d gambar, RMS stereo %.3f px)" % (
                int(data.get("num_images", 0)),
                float(data.get("rms_stereo", 0.0)),
            )
        except Exception as exc:
            self._reset()
            self.status = "Kalibrasi tidak valid: %s" % exc

    def reload(self):
        """Muat ulang file kalibrasi dari disk."""
        self._muat()
        return self.calibrated

    def rectify(self, kiri, kanan):
        """Rectify pasangan frame. Bila belum terkalibrasi, kembalikan apa adanya."""
        if not self.calibrated:
            return kiri, kanan
        kiri_r = cv2.remap(kiri, self.map1_l, self.map2_l, cv2.INTER_LINEAR)
        kanan_r = cv2.remap(kanan, self.map1_r, self.map2_r, cv2.INTER_LINEAR)
        return kiri_r, kanan_r

    def hitung_disparity(self, kiri_rect, kanan_rect):
        """
        Hitung disparity map (float32, piksel) dengan StereoSGBM.
        Mengembalikan None bila belum terkalibrasi.
        """
        if not self.calibrated or self.sgbm is None:
            return None
        abu_kiri = cv2.cvtColor(kiri_rect, cv2.COLOR_BGR2GRAY)
        abu_kanan = cv2.cvtColor(kanan_rect, cv2.COLOR_BGR2GRAY)
        disp16 = self.sgbm.compute(abu_kiri, abu_kanan)
        return disp16.astype(np.float32) / 16.0

    def disparity_untuk_tampilan(self, disp):
        """Ubah disparity float menjadi citra BGR berwarna (JET) untuk GUI."""
        if disp is None:
            return None
        h, w = disp.shape[:2]
        valid = disp >= float(max(1.0, config.DISPARITY_MIN_PX))
        if not np.any(valid):
            return np.zeros((h, w, 3), dtype=np.uint8)
        skala = 255.0 / float(config.SGBM_NUM_DISPARITIES)
        normal = np.clip(disp * skala, 0, 255).astype(np.uint8)
        warna = cv2.applyColorMap(normal, cv2.COLORMAP_JET)
        warna[~valid] = (0, 0, 0)
        return warna

    def ukur_disparity_roi(self, disp, bbox, rasio_margin=0.15):
        """
        Ambil median disparity valid di dalam ROI bounding box target.
        Mengembalikan float px atau None bila tidak cukup sampel valid.
        """
        if disp is None or bbox is None:
            return None
        x, y, w, h = [int(v) for v in bbox]

        # Coba ROI bagian dalam dulu (menghindari tepi/latar); bila kurang
        # sampel valid, coba seluruh bounding box.
        for rasio in (rasio_margin, 0.0):
            mx = int(w * rasio)
            my = int(h * rasio)
            x1 = max(0, x + mx)
            y1 = max(0, y + my)
            x2 = min(disp.shape[1], x + w - mx)
            y2 = min(disp.shape[0], y + h - my)
            if x2 - x1 < 3 or y2 - y1 < 3:
                continue
            roi = disp[y1:y2, x1:x2].reshape(-1)
            valid = roi[
                np.isfinite(roi)
                & (roi >= float(max(1.0, config.DISPARITY_MIN_PX)))
                & (roi < float(config.SGBM_NUM_DISPARITIES))
            ]
            if valid.size >= 20:
                return float(np.median(valid))
        return None

    def depth_dari_disparity(self, disparity_px):
        """
        Konversi disparity (px) menjadi kedalaman Z (cm).
        Mengembalikan dict: {"valid": bool, "z_cm": float, "alasan": str}
        """
        if not self.calibrated:
            return {"valid": False, "z_cm": None, "alasan": "Kalibrasi belum tersedia"}
        if disparity_px is None or not np.isfinite(disparity_px):
            return {"valid": False, "z_cm": None, "alasan": "Disparity tidak tersedia"}
        if disparity_px < float(config.DISPARITY_MIN_PX):
            return {"valid": False, "z_cm": None, "alasan": "Disparity terlalu kecil"}
        z_mm = self.fx * self.baseline_mm / float(disparity_px)
        z_cm = z_mm / 10.0
        if z_cm < config.DEPTH_MIN_CM or z_cm > config.DEPTH_MAX_CM:
            return {
                "valid": False,
                "z_cm": z_cm,
                "alasan": "Di luar batas jarak valid (%.0f-%.0f cm)"
                % (config.DEPTH_MIN_CM, config.DEPTH_MAX_CM),
            }
        return {"valid": True, "z_cm": float(z_cm), "alasan": ""}
