# LAPORAN PROYEK UAS AI FOR ROBOTICS

## Sistem Visi Stereo dan Kontrol Pan-Tilt Laser Berbasis Jetson Nano dan Arduino Uno

---

## Bab 1 — Pendahuluan

### 1.1 Latar Belakang

Pada robotika, kemampuan mengetahui posisi suatu objek di ruang 3D merupakan
dasar untuk pengendalian aktuator seperti lengan robot, kamera pan-tilt, atau
pointer laser. Salah satu cara memperoleh informasi kedalaman tanpa sensor
jarak tambahan adalah **stereo vision**, yaitu menggunakan dua kamera yang
terpisah pada jarak tertentu (baseline). Perbedaan posisi objek pada kedua
citra (disparity) berbanding terbalik dengan jarak objek terhadap kamera.

Proyek ini membangun sistem stereo vision sederhana namun lengkap di atas
**NVIDIA Jetson Nano B01** dengan dua kamera CSI IMX219. Sistem mendeteksi objek
target berwarna, menghitung disparity dan kedalaman, mengubahnya menjadi
koordinat 3D serta sudut pan/tilt, lalu menggerakkan mekanisme pan-tilt melalui
**Arduino Uno** agar berkas laser mengarah ke objek. Sistem dilengkapi GUI
berbahasa Indonesia, prosedur kalibrasi papan catur, serta pengaman perangkat
keras dan perangkat lunak.

### 1.2 Tujuan Proyek

1. Mengakuisisi dua kamera CSI IMX219 secara bersamaan pada Jetson Nano.
2. Mendeteksi objek target berwarna merah, kuning, dan hijau.
3. Mengestimasi kedalaman objek menggunakan stereo vision.
4. Menghitung koordinat 3D dan sudut referensi pan/tilt objek.
5. Mengendalikan servo pan-tilt dan laser melalui Arduino Uno dengan aman.
6. Menyediakan GUI untuk memantau dan mengendalikan sistem.
7. Menyediakan prosedur kalibrasi stereo yang dapat diikuti kembali.

---

## Bab 2 — Spesifikasi Sistem

### 2.1 Hardware

| Komponen | Spesifikasi |
|---|---|
| Komputer utama | NVIDIA Jetson Nano B01 4GB |
| Sistem kamera | 2x kamera CSI IMX219 (sensor-id 0 kiri, 1 kanan) |
| Mikrokontroler | Arduino Uno (ATmega328P) via USB `/dev/ttyUSB0` |
| Aktuator | 2x servo (PAN dan TILT) |
| Pointer | Modul laser KY-008 |
| Catu servo | Catu 5V eksternal (GND disatukan dengan Arduino) |
| Kalibrasi | Papan catur 9x6 sudut dalam, kotak 25 mm |

### 2.2 Software

| Software | Versi |
|---|---|
| OS | Ubuntu 18.04 / JetPack 4.6.2 (L4T) |
| Python | 3.6.9 |
| OpenCV | 3.2.0 |
| NumPy | 1.13.3 |
| PyQt5 | 5.10.1 |
| GStreamer/Argus | `nvarguscamerasrc`, `nvvidconv`, PyGObject |
| pyserial | 3.5 |
| Arduino | `arduino-cli`, core `arduino:avr`, library `Servo` |

### 2.3 Konfigurasi Utama (`config.py`)

| Parameter | Nilai | Keterangan |
|---|---|---|
| `CAMERA_LEFT_ID` / `CAMERA_RIGHT_ID` | 0 / 1 | Sensor-id Argus kiri/kanan |
| `CAMERA_SENSOR_MODE` | 2 | 1920x1080@30 |
| `PROCESS_W` × `PROCESS_H` | 480 × 270 | Resolusi deteksi, stereo, kalibrasi |
| `CAMERA_FLIP_LEFT/RIGHT` | `rotate180_mirror` | Orientasi citra |
| `PROCESS_TARGET_FPS` | 8,0 | Batas laju pipeline |
| `DETECTION_MIN_AREA` | 250 px | Luas kontur minimum |
| `CHESSBOARD_COLS` × `ROWS` | 9 × 6 | Sudut dalam papan catur |
| `CHESSBOARD_SQUARE_MM` | 25,0 mm | Ukuran kotak |
| `CALIB_MIN_IMAGES` | 15 | Minimal pasangan gambar valid |
| `SGBM_NUM_DISPARITIES` | 64 | Harus kelipatan 16 |
| `SGBM_BLOCK_SIZE` | 5 | Ganjil 5–21 |
| `SGBM_MODE` | 3WAY | ~3x lebih cepat dari mode standar |
| `DEPTH_MIN_CM` / `DEPTH_MAX_CM` | 15 / 200 | Batas validitas kedalaman |
| `SERVO_PAN_MIN/MAX` | 30° / 150° | Batas aman PAN |
| `SERVO_TILT_MIN/MAX` | 45° / 135° | Batas aman TILT |
| `SERVO_SMOOTHING` | 0,35 | Faktor EMA |
| `SERVO_DEADBAND_DEG` | 1,5° | Deadband perubahan sudut |
| `SERVO_COMMAND_MIN_INTERVAL` | 0,08 s | Interval minimum perintah gerak |
| `ARDUINO_PORT` / `BAUD` | `/dev/ttyUSB0` / 115200 | Serial JSON |

---

## Bab 3 — Perancangan Sistem

### 3.1 Arsitektur Sistem

![Arsitektur Sistem](assets/diagrams/arsitektur.svg)

Sistem terbagi menjadi beberapa modul:

1. **Akuisisi kamera** (`camera/gst_camera.py`): pipeline GStreamer per kamera
   `nvarguscamerasrc → nvvidconv → videoconvert BGR → appsink`, dengan callback
   `new-sample` pada `CameraThread`. Setiap kamera menyimpan frame terbaru,
   nomor urut, timestamp, dan FPS.
2. **Deteksi target** (`detection/color_detector.py`): segmentasi HSV, morfologi,
   kontur, skoring, NMS, dan pencocokan target kiri-kanan.
3. **Pemrosesan stereo** (`stereo/stereo_processor.py`): memuat kalibrasi,
   rectification, StereoSGBM, disparity ROI, dan konversi ke kedalaman.
4. **Lokalisasi** (`localization/localizer.py`): proyeksi balik ke XYZ, sudut
   referensi pan/tilt (3D atau fallback 2D), dan `ServoTracker`.
5. **Komunikasi Arduino** (`control/arduino_controller.py`): thread I/O serial,
   antrean perintah, validasi, reconnect, E-STOP, dan status.
6. **GUI** (`gui/main_window.py`, `gui/worker.py`, `gui/calibration_dialog.py`):
   tampilan PyQt5, worker pemrosesan latar, dialog kalibrasi.
7. **Firmware Arduino** (`arduino/robot_controller.ino`): penerima JSON,
   validasi, gerak servo bertahap, laser, watchdog, E-STOP.

### 3.2 Alur Data

```
Kamera kiri & kanan (480x270)
        │
        ▼
Deteksi HSV kiri & kanan ──► pencocokan kiri-kanan (fallback disparity)
        │
        ▼
Rectify + StereoSGBM ──► median disparity ROI target
        │
        ▼
Depth Z = fx·B/d ──► koordinat 3D X,Y,Z
        │
        ▼
Sudut referensi pan/tilt ──► ServoTracker (EMA, deadband, clamp)
        │
        ▼
ArduinoController (JSON serial) ──► Arduino Uno ──► Servo PAN/TILT + Laser
```

### 3.3 Diagram Wiring

![Diagram Wiring](assets/diagrams/wiring.svg)

| Komponen | Pin Arduino | Keterangan |
|---|---|---|
| Servo PAN | D10 | Sinyal; VCC ke 5V eksternal; GND bersama |
| Servo TILT | D11 | Sinyal; VCC ke 5V eksternal; GND bersama |
| Laser KY-008 | D9 | Pin S ke D9; pin tengah tidak dihubungkan; GND ke GND |
| GND | GND | Menyatukan GND Arduino, servo, laser, dan catu 5V |
| USB | USB-B | Ke Jetson (`/dev/ttyUSB0`), 115200 baud |
| Kamera kiri | — | CSI 0 Jetson (`sensor-id=0`) |
| Kamera kanan | — | CSI 1 Jetson (`sensor-id=1`) |

Hal penting: daya servo tidak boleh diambil dari pin 5V Arduino karena arus
servo dapat merusak regulator/board. Semua GND wajib disatukan (common ground).

### 3.4 Konfigurasi Mekanik

![Konfigurasi Mekanik](assets/diagrams/mekanik.svg)

- Dua kamera dipasang kaku (fixed) pada dudukan yang sama sehingga baseline dan
  orientasi relatif tidak berubah. Baseline hasil kalibrasi adalah `||T||`.
- Servo PAN memutar bracket terhadap sumbu vertikal (yaw, 30°–150°, tengah 90°).
- Servo TILT memutar terhadap sumbu horizontal (pitch, 45°–135°, tengah 90°).
- Laser dipasang pada bracket pan-tilt sejajar sumbu optik kamera kiri saat
  posisi tengah. Koreksi halus memakai `SERVO_PAN_OFFSET_DEG` dan
  `SERVO_TILT_OFFSET_DEG` (bisa diatur dari GUI).

---

## Bab 4 — Metode dan Implementasi

### 4.1 Deteksi Target Berwarna

Deteksi memakai ruang warna HSV karena lebih tahan terhadap perubahan
intensitas cahaya dibanding RGB. Tahapan pada `ColorDetector.detect()`:

1. Konversi frame BGR ke HSV.
2. `cv2.inRange` untuk setiap rentang warna (merah memiliki dua rentang karena
   hue merah berada di sekitar 0 dan 179).
3. Morfologi `MORPH_OPEN` (kernel 3x3) dan `MORPH_CLOSE` (kernel 5x5) untuk
   menghilangkan noise dan menutup lubang.
4. `cv2.findContours` (`RETR_EXTERNAL`, `CHAIN_APPROX_SIMPLE`).
5. Filter kontur dengan luas ≥ `DETECTION_MIN_AREA` (250 px).
6. Hitung bounding box, pusat, `fill = area/(w·h)`, dan
   `score = area × (0,5 + fill)`.
7. Non-maximum suppression ringan: buang kotak yang tumpang tindih > 30% dengan
   kotak ber-skor lebih tinggi.
8. Sortir semua deteksi berdasarkan skor dan ambil maksimal 5 target.

| Warna | Rentang HSV |
|---|---|
| Merah | (0,70,50)–(12,255,255) dan (168,70,50)–(179,255,255) |
| Kuning | (15,80,60)–(35,255,255) |
| Hijau | (36,60,50)–(90,255,255) |

Pencocokan stereo kiri-kanan (`pilih_target`): target utama adalah deteksi
kiri dengan skor tertinggi. Kandidat kanan harus berlabel sama, `|dy| ≤ 45 px`,
`0 < dx ≤ 320 px`, dan rasio luas ≥ 0,4. Kandidat dengan biaya terkecil
`dy + (1 − rasio_luas)·100 + 0,05·dx` dipilih. Disparity fallback = `x_kiri − x_kanan`.

### 4.2 Kalibrasi Stereo

Prosedur:
1. Papan catur 9x6 sudut dalam (kotak 25 mm) diambil minimal 15 pasangan gambar
   pada resolusi proses 480x270 melalui dialog **KALIBRASI** di GUI.
2. Sudut papan dideteksi dengan `cv2.findChessboardCorners` lalu diperhalus
   dengan `cv2.cornerSubPix` (window 11x11, kriteria 30 iterasi/0,001).
3. Intrinsik masing-masing kamera dihitung dengan `cv2.calibrateCamera`.
4. Ekstrinsik stereo dihitung dengan `cv2.stereoCalibrate` (`CALIB_FIX_INTRINSIC`),
   menghasilkan `R`, `T`, dan baseline `B = ||T||`.
5. Rectification dengan `cv2.stereoRectify` (`CALIB_ZERO_DISPARITY`, `alpha=0`)
   menghasilkan `R1, R2, P1, P2, Q`.
6. `fx, fy, cx, cy` diambil dari `P1` kamera kiri ter-rektifikasi.

Sistem tidak pernah membuat parameter kalibrasi palsu. Jika file kalibrasi tidak
ada, tidak valid, atau resolusi tidak cocok, `StereoProcessor` menandai
`calibrated = False` dan jalur depth dinonaktifkan.

**Hasil verifikasi kalibrasi sintetis** (18 pasangan papan catur sintetis,
ground truth fx=300 px, baseline=60 mm) tersimpan di
`results/kalibrasi/kalibrasi_sintetis_contoh.json`:

| Parameter | Hasil |
|---|---|
| Jumlah gambar | 18 pasangan |
| RMS kiri / kanan | 0,085 px / 0,064 px |
| RMS stereo | 0,076 px |
| Baseline | 59,956 mm |
| fx, fy | 303,057 px |
| cx, cy | 244,755 px / 135,385 px |

> Catatan: angka tersebut adalah verifikasi algoritma pada data sintetis.
> Kalibrasi kamera nyata belum disimpan di repositori karena membutuhkan
> pengambilan gambar papan catur fisik melalui tombol KALIBRASI.

### 4.3 Estimasi Kedalaman

1. Frame kiri dan kanan di-rectify menggunakan `cv2.remap` dengan map hasil
   `cv2.initUndistortRectifyMap` (dari `K1, D1, R1, P1` dan `K2, D2, R2, P2`).
2. Grayscale kiri dan kanan dihitung disparity map-nya dengan `StereoSGBM`:

   | Parameter SGBM | Nilai |
   |---|---|
   | `minDisparity` | 0 |
   | `numDisparities` | 64 |
   | `blockSize` | 5 |
   | `P1` | 8 × 1 × 5² = 200 |
   | `P2` | 32 × 1 × 5² = 800 |
   | `uniquenessRatio` | 10 |
   | `speckleWindowSize` | 100 |
   | `speckleRange` | 32 |
   | `preFilterCap` | 63 |
   | `disp12MaxDiff` | 1 |
   | mode | `STEREO_SGBM_MODE_SGBM_3WAY` |

3. Keluaran SGBM (fixed-point 1/16) dikonversi ke piksel dengan membagi 16.
4. Disparity target diambil dari **median** nilai valid pada ROI bounding box
   (margin dalam 15% dicoba lebih dulu, lalu bbox penuh; minimal 20 sampel).
5. Konversi ke kedalaman:

   ```
   Z (mm) = fx · B / d
   Z (cm) = Z (mm) / 10
   ```

   Valid bila `d ≥ 1 px` dan `15 cm ≤ Z ≤ 200 cm`.
6. Bila SGBM tidak menghasilkan sampel valid di ROI (misalnya objek warna polos
   tanpa tekstur), sistem memakai disparity hasil pencocokan deteksi kiri-kanan
   dan menandai status "Valid (fallback deteksi)".

### 4.4 Transformasi Koordinat ke Pointer

Koordinat kamera OpenCV: X ke kanan, Y ke bawah, Z ke depan (cm). Pusat target
pada citra kiri ter-rektifikasi adalah `(u, v)`.

```
X = (u − cx) · Z / fx
Y = (v − cy) · Z / fy
Z = fx · B / d

pan_ref  = atan2(X, Z)        (derajat; positif = target di kanan)
tilt_ref = atan2(−Y, Z)       (derajat; positif = target di atas)
```

Konversi ke sudut servo:

```
pan_servo  = clamp(90 + SERVO_PAN_SIGN  · pan_ref  + offset_pan,  30, 150)
tilt_servo = clamp(90 + SERVO_TILT_SIGN · tilt_ref + offset_tilt, 45, 135)
```

Bila kalibrasi belum ada atau depth tidak valid, digunakan fallback tracking 2D:

```
f = (W/2) / tan(HFOV/2),  HFOV = 62°
pan_ref  = atan2(u − W/2, f)
tilt_ref = atan2(−(v − H/2), f)
```

Offset `SERVO_PAN_OFFSET_DEG` / `SERVO_TILT_OFFSET_DEG` mengoreksi selisih arah
laser terhadap sumbu optik kamera.

### 4.5 Kontrol Servo dan Firmware Arduino

**ServoTracker (Jetson):**

- EMA smoothing: `sudut += (target − sudut) × 0,35`.
- Deadband 1,5°: perubahan lebih kecil diabaikan.
- Interval minimum antar perintah 0,08 s.
- Sudut selalu di-clamp ke batas aman.

**ArduinoController (Jetson):**

- Thread I/O serial terpisah dan antrean keluar (kapasitas 100) agar GUI tidak
  pernah terblokir.
- Validasi angka finite, clamp sudut, reconnect otomatis tiap 2 s, timeout status
  2 s, E-STOP latching yang dikirim ulang saat tersambung, heartbeat `hold` tiap
  0,25 s.

**Firmware `robot_controller.ino` (Arduino Uno):**

- Pin: PAN=D10, TILT=D11, LASER=D9.
- Menerima JSON per baris pada 115200 baud: `pan_tilt`, `laser`, `center`,
  `hold`, `ping`, `estop`, `reset`.
- Sudut di luar batas ditolak (`{"event":"error",...}`).
- Gerak servo bertahap maksimal 1° setiap 20 ms (~50°/s) untuk mengurangi
  lonjakan arus.
- Watchdog 1500 ms: tanpa perintah valid, servo dibekukan dan laser dimatikan.
- E-STOP latching: menolak gerakan sampai perintah `reset`.
- Status JSON dikirim setiap 300 ms: `pan, tilt, estop, watchdog, laser`.
- Laser dinyalakan hanya saat target terdeteksi dan tidak E-STOP, serta otomatis
  mati saat target hilang, watchdog, atau E-STOP.

---

## Bab 5 — Hasil Pengujian

Pengujian dilakukan pada Jetson Nano B01 dengan dua kamera IMX219 nyata, Arduino
Uno di `/dev/ttyUSB0`, dua servo, dan laser KY-008. Log lengkap tersedia di
folder `results/logs/`.

| No | Pengujian | Perintah | Hasil |
|---|---|---|---|
| 1 | Deteksi HSV & pencocokan stereo (sintetis) | `python3 -m tests.test_detection` | **LULUS** — 3 warna terdeteksi; disparity 24,0 px |
| 2 | Pipeline stereo + lokalisasi (sintetis) | `python3 -m tests.test_pipeline` | **LULUS** — 18 pasangan; RMS kiri/kanan/stereo 1,78/1,78/3,23 px; baseline 470,6 mm; SGBM 60 ms; fallback disparity 56 px; Z 191,43 cm; servo pan 150° tilt 98° |
| 3 | Kamera CSI ganda + restart | `python3 -m tests.test_camera` | **LULUS** — ~29,7–30,0 fps, 480x270, stop/restart OK |
| 4 | Komunikasi Arduino nyata | `python3 -m tests.test_arduino` | **LULUS** — 115200 baud; pan 90° tilt 90°; ping/pong OK |
| 5 | E-STOP + reset Arduino | `python3 -m tests.test_arduino --uji-estop` | **LULUS** — gerak ditolak saat E-STOP; reset OK |
| 6 | Logika controller (simulator pty) | `python3 -m tests.test_arduino_sim` | **LULUS** — validasi NaN/string, clamp, E-STOP, reset |
| 7 | Sapuan servo aman | `python3 -m tests.test_servo --konfirmasi` | **LULUS** — pan 70–110°, tilt 75–105°, kembali ke tengah |
| 8 | Smoke test GUI + kamera + Arduino | `python3 main.py --smoke-test 12` | **LULUS** — kamera aktif, fps proses 7,7–7,9, Arduino terhubung |
| 9 | Verifikasi pipeline demo sintetis | `python3 tools/buat_aset.py` | **LULUS** — target Merah, disparity 44,0 px, Z 41,3 cm, servo PAN 108,8° TILT 91,1°, laser ON |

### 5.1 Screenshot dan Foto

| Gambar | Keterangan |
|---|---|
| ![GUI](assets/images/gui_smoke.png) | GUI nyata saat berjalan (kamera kiri/kanan, disparity, panel info, status Arduino) |
| ![Kamera Kiri](assets/images/kamera_kiri.jpg) | Frame nyata kamera kiri |
| ![Kamera Kanan](assets/images/kamera_kanan.jpg) | Frame nyata kamera kanan |
| ![Deteksi](assets/images/deteksi_sintetis.png) | Hasil deteksi HSV pada citra sintetis |
| ![Chessboard](assets/images/chessboard_sudut_sintetis.png) | Deteksi sudut papan catur sintetis 9x6 |

### 5.2 Video Demonstrasi

- `assets/video/demo_gui_nyata.mp4` — rekaman layar GUI nyata di Jetson Nano.
- `assets/video/demo_pipeline_sintetis.mp4` — simulasi alur deteksi, disparity,
  depth, pan/tilt, dan servo pada data sintetis.

### 5.3 Pembahasan

- Kedua kamera CSI dapat berjalan bersamaan pada ~30 fps; pipeline pemrosesan
  berjalan sekitar 7–8 fps karena beban deteksi HSV dan StereoSGBM di CPU.
- Pengujian pipeline sintetis membuktikan alur kalibrasi → rectification →
  SGBM → depth → 3D → sudut → batas servo berjalan sesuai rancangan, termasuk
  fallback disparity ketika ROI SGBM kosong.
- Komunikasi serial JSON dengan Arduino terbukti andal; fitur keamanan (clamp
  sudut, E-STOP, watchdog) lolos pengujian.
- Akurasi kedalaman pada implementasi nyata bergantung pada kualitas kalibrasi
  papan catur fisik dan baseline kamera.

### 5.4 Keterbatasan

- Deteksi berbasis HSV sensitif terhadap pencahayaan dan latar berwarna mirip.
- Objek polos tanpa tekstur dapat menghasilkan disparity SGBM kosong sehingga
  memakai fallback disparity dari ukuran/posisi deteksi.
- Kalibrasi kamera nyata harus dilakukan pengguna melalui GUI dengan papan catur
  fisik; repositori ini menyertakan verifikasi kalibrasi sintetis dan alat
  kalibrasinya.

---

## Bab 6 — Pembagian Tugas Anggota Kelompok

| Nama / NIM | Tugas / peran dalam kelompok | Persentase peran (%) |
|---|---|---:|
| Nama Anggota 1 / NIM ................ | Ketua; koordinasi, integrasi pipeline stereo & GUI, dokumentasi | 30 |
| Nama Anggota 2 / NIM ................ | Mekanik kamera stereo & pan-tilt, wiring Arduino, upload firmware | 25 |
| Nama Anggota 3 / NIM ................ | Deteksi warna & stereo matching, kalibrasi papan catur | 25 |
| Nama Anggota 4 / NIM ................ | Pengujian kamera/Arduino/servo, foto & video, laporan | 20 |
| **Total** | | **100** |

> Ganti nama dan NIM placeholder dengan data anggota kelompok sebelum
> dikumpulkan.

---

## Bab 7 — Kesimpulan

Sistem visi stereo dan kontrol pan-tilt laser telah berhasil dirancang dan
diimplementasikan menggunakan Jetson Nano B01, dua kamera CSI IMX219, Arduino
Uno, dua servo, dan laser KY-008. Sistem mampu mendeteksi tiga warna target,
menghitung disparity dan kedalaman, mengubahnya menjadi koordinat 3D serta sudut
pan/tilt, dan menggerakkan servo melalui komunikasi serial JSON yang dilengkapi
pengaman sudut, watchdog, serta E-STOP. Seluruh pengujian fungsional dan
integrasi dasar lulus. Untuk memperoleh akurasi kedalaman yang baik pada
implementasi nyata, pengguna perlu melakukan kalibrasi stereo dengan papan catur
fisik melalui tombol **KALIBRASI** di GUI.
