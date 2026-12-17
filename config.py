"""
Konfigurasi global proyek UAS AI for Robotics.

Semua parameter yang bisa disesuaikan (resolusi, ambang deteksi, batas servo,
port serial, dan parameter stereo) dikumpulkan di sini agar mudah diubah
tanpa menyentuh kode modul.
"""

import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# KAMERA (2x CSI IMX219 di Jetson Nano B01)
# ---------------------------------------------------------------------------
CAMERA_LEFT_ID = 0          # sensor-id Argus untuk kamera kiri
CAMERA_RIGHT_ID = 1         # sensor-id Argus untuk kamera kanan
CAMERA_SENSOR_MODE = 2      # IMX219 mode 2 = 1920x1080@30 (hemat bandwidth)
CAMERA_SRC_W = 1920
CAMERA_SRC_H = 1080
CAPTURE_FPS = 30

# Resolusi pemrosesan (deteksi, stereo, disparitas, kalibrasi).
# nvvidconv (hardware VIC) langsung menskalakan 1920x1080 -> 480x270 sehingga
# CPU tidak perlu mengonversi frame besar. 480x270 dipilih dari hasil benchmark
# Jetson Nano: deteksi ~25 ms/gambar, StereoSGBM 3WAY ~60 ms -> ~7 FPS.
PROCESS_W = 480
PROCESS_H = 270

# Ukuran tampilan di GUI (sama dengan resolusi proses, rasio 16:9)
DISPLAY_W = 480
DISPLAY_H = 270

# Orientasi kamera: "none" | "horizontal" | "vertical" |
# "rotate180" | "rotate180_mirror" (tegak + mirror kiri-kanan)
CAMERA_FLIP_LEFT = "rotate180_mirror"
CAMERA_FLIP_RIGHT = "rotate180_mirror"

# Field of view horizontal kamera (derajat), dipakai untuk tracking 2D saat
# kalibrasi stereo belum tersedia / depth tidak valid.
CAMERA_HFOV_DEG = 62.0

# ---------------------------------------------------------------------------
# GUI & THREADING
# ---------------------------------------------------------------------------
WINDOW_TITLE = "UAS AI for Robotics - Stereo Vision & Servo Control"
GUI_TIMER_MS = 33               # periode refresh tampilan (~30 Hz)
PROCESS_TARGET_FPS = 8.0        # batas laju pipeline deteksi+stereo (Hz)
HEARTBEAT_INTERVAL = 0.25       # kirim "hold" berkala ke Arduino (detik)

# ---------------------------------------------------------------------------
# DETEKSI TARGET (warna HSV OpenCV: H 0-179, S 0-255, V 0-255)
# Target yang dideteksi: Merah, Kuning, Hijau.
# ---------------------------------------------------------------------------
TARGET_COLORS = {
    "Merah": {
        "hsv": [((0, 70, 50), (12, 255, 255)), ((168, 70, 50), (179, 255, 255))],
        "bgr": (0, 0, 255),
    },
    "Kuning": {
        "hsv": [((15, 80, 60), (35, 255, 255))],
        "bgr": (0, 255, 255),
    },
    "Hijau": {
        "hsv": [((36, 60, 50), (90, 255, 255))],
        "bgr": (0, 255, 0),
    },
}
DETECTION_MIN_AREA = 250       # luas minimum kontur (piksel pada PROCESS_W x H)
DETECTION_MAX_TARGETS = 5      # jumlah maksimum deteksi per frame
DETECTION_MATCH_Y_TOL = 45     # toleransi selisih koordinat Y kiri-kanan (piksel)
DETECTION_MATCH_MAX_DISP = 320 # disparity maksimum yang dianggap wajar (piksel)

# ---------------------------------------------------------------------------
# KALIBRASI STEREO
# ---------------------------------------------------------------------------
CALIB_DIR = os.path.join(BASE_DIR, "calibration")
CALIB_FILE = os.path.join(CALIB_DIR, "stereo_calibration.json")
CALIB_IMAGES_DIR = os.path.join(CALIB_DIR, "images")
CALIB_LEFT_DIR = os.path.join(CALIB_IMAGES_DIR, "left")
CALIB_RIGHT_DIR = os.path.join(CALIB_IMAGES_DIR, "right")

CHESSBOARD_COLS = 9             # jumlah sudut dalam (inner corners) horizontal
CHESSBOARD_ROWS = 6             # jumlah sudut dalam (inner corners) vertikal
CHESSBOARD_SQUARE_MM = 25.0     # ukuran sisi kotak papan catur (mm)
CALIB_MIN_IMAGES = 15           # minimal pasangan gambar valid untuk kalibrasi

# ---------------------------------------------------------------------------
# STEREO / DISPARITY (StereoSGBM)
# ---------------------------------------------------------------------------
SGBM_MIN_DISPARITY = 0
SGBM_NUM_DISPARITIES = 64       # harus kelipatan 16
SGBM_BLOCK_SIZE = 5             # bilangan ganjil 5..21
SGBM_MODE = "3WAY"              # "SGBM" | "3WAY" | "HH" (3WAY ~3x lebih cepat)
SGBM_UNIQUENESS_RATIO = 10
SGBM_SPECKLE_WINDOW_SIZE = 100
SGBM_SPECKLE_RANGE = 32
SGBM_PRE_FILTER_CAP = 63
SGBM_DISP12_MAX_DIFF = 1
SGBM_P1 = 8 * 1 * (SGBM_BLOCK_SIZE ** 2)
SGBM_P2 = 32 * 1 * (SGBM_BLOCK_SIZE ** 2)

DEPTH_MIN_CM = 15.0             # batas validitas kedalaman (cm)
DEPTH_MAX_CM = 200.0
DISPARITY_MIN_PX = 1.0          # disparity di bawah ini dianggap tidak valid

# ---------------------------------------------------------------------------
# LOKALISASI 3D & REFERENSI SUDUT SERVO
# Koordinat kamera OpenCV: X kanan, Y bawah, Z depan (cm)
# ---------------------------------------------------------------------------
SERVO_PAN_MIN = 30.0
SERVO_PAN_MAX = 150.0
SERVO_TILT_MIN = 45.0
SERVO_TILT_MAX = 135.0
SERVO_PAN_CENTER = 90.0
SERVO_TILT_CENTER = 90.0
SERVO_PAN_SIGN = 1.0            # ubah ke -1 bila arah pan terbalik
SERVO_TILT_SIGN = 1.0           # ubah ke -1 bila arah tilt terbalik
SERVO_DEADBAND_DEG = 1.5        # abaikan perubahan sudut lebih kecil dari ini
SERVO_SMOOTHING = 0.35          # faktor EMA 0..1 (kecil = lebih halus)
SERVO_COMMAND_MIN_INTERVAL = 0.08  # jarak minimum antar perintah gerak (detik)
SERVO_TRACK_GAIN = 1.0          # penguatan koreksi error sudut per siklus
SERVO_PAN_OFFSET_DEG = 0.0      # koreksi arah laser (geser sudut servo PAN)
SERVO_TILT_OFFSET_DEG = 0.0     # koreksi arah laser (geser sudut servo TILT)

# ---------------------------------------------------------------------------
# ARDUINO UNO (USB Serial, JSON, 115200 baud)
# Pin: PAN=D10, TILT=D11, LASER(KY-008)=D9 (TIDAK diaktifkan otomatis)
# ---------------------------------------------------------------------------
ARDUINO_PORT = "/dev/ttyUSB0"
ARDUINO_BAUD = 115200
ARDUINO_RECONNECT_INTERVAL = 2.0
ARDUINO_SERIAL_TIMEOUT = 0.05
ARDUINO_STATUS_TIMEOUT = 2.0    # anggap terputus bila tak ada status > 2 detik

# ---------------------------------------------------------------------------
# LAIN-LAIN
# ---------------------------------------------------------------------------
os.makedirs(CALIB_DIR, exist_ok=True)
os.makedirs(CALIB_LEFT_DIR, exist_ok=True)
os.makedirs(CALIB_RIGHT_DIR, exist_ok=True)
