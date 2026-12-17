"""
Deteksi target berwarna (Merah, Kuning, Hijau) menggunakan segmentasi HSV.

OpenCV 3.2.0 di Jetson ini tidak memiliki modul DNN/CUDA, sehingga deteksi
memakai computer vision klasik yang ringan di CPU: konversi HSV, threshold
per warna, morfologi, dan pencarian kontur.

Target yang dipilih sebagai target utama adalah deteksi dengan skor
(luas * rasio isi bounding box) tertinggi pada kamera kiri.
"""

import cv2
import numpy as np

import config


class ColorDetector(object):
    def __init__(self, colors=None, min_area=None, max_targets=None):
        self.colors = colors if colors is not None else config.TARGET_COLORS
        self.min_area = (
            float(min_area) if min_area is not None else float(config.DETECTION_MIN_AREA)
        )
        self.max_targets = (
            int(max_targets) if max_targets is not None else int(config.DETECTION_MAX_TARGETS)
        )
        # Kernel persegi lebih cepat daripada elips di CPU Jetson Nano
        self._kernel_buka = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        self._kernel_tutup = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

    def detect(self, frame_bgr):
        """
        Kembalikan daftar deteksi, terurut dari skor terbesar:
        {
            "label": "Merah",
            "bbox": (x, y, w, h),
            "center": (cx, cy),
            "area": float,
            "fill": float,
            "score": float,
            "bgr": (b, g, r),
        }
        """
        if frame_bgr is None or frame_bgr.size == 0:
            return []

        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        semua = []

        for label, spesifikasi in self.colors.items():
            # Gabungkan semua rentang HSV satu warna dulu, baru morfologi
            # SEKALI per warna (lebih cepat daripada morfologi per rentang).
            mask = None
            for batas_bawah, batas_atas in spesifikasi["hsv"]:
                m = cv2.inRange(
                    hsv,
                    np.array(batas_bawah, dtype=np.uint8),
                    np.array(batas_atas, dtype=np.uint8),
                )
                mask = m if mask is None else cv2.bitwise_or(mask, m)
            if mask is None:
                continue

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel_buka)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel_tutup)

            # OpenCV 3.x mengembalikan (image, contours, hierarchy),
            # OpenCV 4.x mengembalikan (contours, hierarchy).
            hasil_kontur = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            contours = hasil_kontur[-2]

            temuan = []
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < self.min_area:
                    continue
                x, y, w, h = cv2.boundingRect(cnt)
                if w <= 0 or h <= 0:
                    continue
                fill = area / float(w * h)
                cx = x + w / 2.0
                cy = y + h / 2.0
                temuan.append({
                    "label": label,
                    "bbox": (int(x), int(y), int(w), int(h)),
                    "center": (float(cx), float(cy)),
                    "area": area,
                    "fill": float(fill),
                    "score": float(area * (0.5 + fill)),
                    "bgr": spesifikasi["bgr"],
                })

            # Non-max suppression ringan per warna: buang kotak yang saling
            # tumpang tindih agar satu objek tidak digambar berulang.
            temuan.sort(key=lambda d: d["score"], reverse=True)
            dipilih = []
            for det in temuan:
                x1, y1, w1, h1 = det["bbox"]
                tumpang = False
                for lain in dipilih:
                    x2, y2, w2, h2 = lain["bbox"]
                    ix = min(x1 + w1, x2 + w2) - max(x1, x2)
                    iy = min(y1 + h1, y2 + h2) - max(y1, y2)
                    if ix <= 0 or iy <= 0:
                        continue
                    inter = float(ix * iy)
                    kecil = float(min(w1 * h1, w2 * h2))
                    if kecil > 0 and inter / kecil > 0.3:
                        tumpang = True
                        break
                if not tumpang:
                    dipilih.append(det)
            semua.extend(dipilih)

        semua.sort(key=lambda d: d["score"], reverse=True)
        return semua[: self.max_targets]

    def pilih_target(self, deteksi_kiri, deteksi_kanan):
        """
        Pasangkan target utama (kamera kiri) dengan deteksi serupa di kamera
        kanan. Mengembalikan dict:
        {"kiri": det, "kanan": det_kanan atau None, "disparity_px": float atau None}
        atau None bila tidak ada deteksi kiri.
        """
        if not deteksi_kiri:
            return None
        target = deteksi_kiri[0]
        terbaik = None
        biaya_terbaik = None
        for kanan in deteksi_kanan:
            if kanan["label"] != target["label"]:
                continue
            dy = abs(target["center"][1] - kanan["center"][1])
            dx = target["center"][0] - kanan["center"][0]
            if dy > config.DETECTION_MATCH_Y_TOL:
                continue
            if dx <= 0.0 or dx > config.DETECTION_MATCH_MAX_DISP:
                continue
            rasio = min(target["area"], kanan["area"]) / max(target["area"], kanan["area"])
            if rasio < 0.4:
                continue
            biaya = dy + (1.0 - rasio) * 100.0 + dx * 0.05
            if biaya_terbaik is None or biaya < biaya_terbaik:
                biaya_terbaik = biaya
                terbaik = kanan
        if terbaik is None:
            return {"kiri": target, "kanan": None, "disparity_px": None}
        disp = float(target["center"][0] - terbaik["center"][0])
        return {"kiri": target, "kanan": terbaik, "disparity_px": disp}


def gambar_deteksi(frame_bgr, deteksi, target_utama_label=None):
    """
    Gambar bounding box + label pada salinan frame. Mengembalikan salinan.
    """
    keluaran = frame_bgr.copy()
    for det in deteksi:
        x, y, w, h = det["bbox"]
        warna = det["bgr"]
        tebal = 3 if det["label"] == target_utama_label and det["area"] == max(
            [d["area"] for d in deteksi if d["label"] == target_utama_label] or [0]
        ) else 2
        cv2.rectangle(keluaran, (x, y), (x + w, y + h), warna, tebal)
        cx, cy = int(det["center"][0]), int(det["center"][1])
        cv2.drawMarker(
            keluaran, (cx, cy), warna, cv2.MARKER_CROSS, 14, 1
        )
        teks = "%s %.2f" % (det["label"], det["fill"])
        ukuran_teks, _ = cv2.getTextSize(
            teks, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1
        )
        y_atas = max(0, y - ukuran_teks[1] - 8)
        cv2.rectangle(
            keluaran,
            (x, y_atas),
            (x + ukuran_teks[0] + 8, y_atas + ukuran_teks[1] + 8),
            warna,
            -1,
        )
        cv2.putText(
            keluaran, teks, (x + 4, y_atas + ukuran_teks[1] + 2),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA,
        )
    return keluaran
