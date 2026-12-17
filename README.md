# UAS AI for Robotics — Stereo Vision & Pan-Tilt Laser Pointer

Sistem visi stereo berbasis **NVIDIA Jetson Nano B01** dan **Arduino Uno** untuk
mendeteksi objek target berwarna (merah, kuning, hijau), mengukur jarak/koordinat
3D, lalu mengarahkan modul laser pada mekanisme pan-tilt ke arah target.
Seluruh antarmuka dan logika sistem ditulis dalam bahasa Indonesia.

| Ringkasan | |
|---|---|
| Platform | Jetson Nano B01 (JetPack 4.6.2, Ubuntu 18.04) + Arduino Uno |
| Sensor | 2x kamera CSI IMX219 (stereo), laser KY-008, 2x servo pan-tilt |
| Bahasa | Python 3.6.9, C++ (Arduino sketch) |
| Antarmuka | GUI PyQt5 + CLI kalibrasi sterero + firmware serial JSON |
| Status pengujian | Semua pengujian unit/integrasi/hardware dasar lulus (lihat bagian Hasil Pengujian) |

---

## 1. Ringkasan Proyek

Kamera stereo menangkap citra kiri dan kanan secara bersamaan, kemudian pipeline
mendeteksi objek berwarna pada kedua citra, mencocokkannya, menghitung disparity
dan kedalaman, mengubahnya menjadi koordinat 3D, lalu menghitung sudut pan/tilt
yang dikirim ke Arduino melalui serial USB. Arduino menggerakkan dua servo
(PAN dan TILT) secara bertahap dan menyalakan laser KY-008 hanya saat target
terdeteksi. Sistem dilengkapi pengaman: batas sudut servo, watchdog, dan
emergency stop (E-STOP) yang terkunci sampai di-reset.

**Struktur repositori utama:**

```
README.md                    Laporan ringkas proyek (dokumen ini)
LAPORAN.md                   Laporan lengkap untuk bahan presentasi/tugas
config.py                    Semua parameter sistem (kamera, HSV, SGBM, servo, serial)
main.py                      Entry point aplikasi GUI
camera/gst_camera.py         Akuisisi 2 kamera CSI via GStreamer/Argus
detection/color_detector.py  Deteksi warna HSV + pencocokan stereo kiri-kanan
stereo/stereo_processor.py   Rectification, StereoSGBM, disparity, depth
localization/localizer.py    Koordinat XYZ, sudut pan/tilt, ServoTracker
calibration/                 Kalibrasi stereo (papan catur) + CLI
control/arduino_controller.py Komunikasi serial JSON ke Arduino
gui/                         GUI PyQt5: worker, dialog kalibrasi, jendela utama
arduino/robot_controller.ino Firmware Arduino Uno
tests/                       Pengujian kamera, deteksi, pipeline, Arduino, servo
tools/buat_aset.py           Pembuat aset demo sintetis (gambar & video)
assets/diagrams/             Diagram arsitektur, wiring, mekanik (SVG)
assets/images/               Screenshot GUI, frame kamera nyata, citra uji sintetis
assets/video/                Video demo GUI nyata & demo pipeline sintetis
results/logs/                Log keluaran pengujian
results/kalibrasi/           Contoh hasil kalibrasi sintetis (verifikasi pipeline)
docs/                        Dokumen penjelasan detail tiap aspek
```

---

## 2. Tujuan

1. Mengakuisisi dua kamera CSI IMX219 secara bersamaan di Jetson Nano.
2. Mendeteksi objek target warna merah, kuning, dan hijau pada kedua kamera.
3. Mengestimasi kedalaman objek menggunakan stereo vision (rectification + StereoSGBM).
4. Menghitung koordinat 3D objek dan sudut referensi pan/tilt.
5. Mengarahkan laser pada mekanisme pan-tilt melalui Arduino Uno secara halus dan aman.
6. Menyediakan GUI yang menampilkan kamera, disparity, informasi target, status
   Arduino, serta tombol kendali (MULAI, STOP, KALIBRASI, EMERGENCY STOP).
7. Menyediakan prosedur kalibrasi stereo yang dapat direproduksi dengan papan catur.

---

## 3. Spesifikasi Hardware dan Software

### 3.1 Hardware

| Komponen | Spesifikasi / Keterangan |
|---|---|
| Komputer utama | NVIDIA Jetson Nano B01 4GB, JetPack 4.6.2 |
| Kamera | 2x kamera CSI IMX219 (Raspberry Pi Camera v2), sensor-id 0 = kiri, 1 = kanan |
| Mikrokontroler | Arduino Uno (ATmega328P), dihubungkan via USB ke Jetson (`/dev/ttyUSB0`) |
| Aktuator | 2x servo (PAN dan TILT) |
| Pointer | Modul laser KY-008 (3 pin), dipasang pada bracket pan-tilt |
| Catu daya servo | Adaptor/catu 5V eksternal; GND disatukan dengan Arduino |
| Kalibrasi | Papan catur 9x6 sudut dalam (inner corners), ukuran kotak 25 mm |
| Lain-lain | Kabel USB Arduino, kabel jumper, breadboard, dudukan kamera stereo |

### 3.2 Software

| Software | Versi / Keterangan |
|---|---|
| Sistem operasi | Ubuntu 18.04 (L4T, JetPack 4.6.2) |
| Python | 3.6.9 |
| OpenCV | 3.2.0 (`python3-opencv`, bawaan JetPack) |
| NumPy | 1.13.3 |
| PyQt5 | 5.10.1 (`python3-pyqt5`) |
| GStreamer / Argus | `python3-gi`, `gir1.2-gstreamer-1.0`, `nvarguscamerasrc`, `nvvidconv` |
| pyserial | 3.5 (`pip3 install --user -r requirements.txt`) |
| Arduino toolchain | `arduino-cli`, core `arduino:avr`, library `Servo` |

> Catatan: Jangan menjalankan `pip install opencv-python` di Jetson ini karena
> OpenCV sistem (3.2.0) sudah terpasang dan tidak boleh di-upgrade sembarangan.

Daftar dependensi Python ada di [`requirements.txt`](requirements.txt).

---

## 4. Cara Kerja Sistem

![Arsitektur Sistem](assets/diagrams/arsitektur.svg)

Alur utama yang berjalan di `ProcessWorker` (thread latar, target 8 Hz):

1. **Akuisisi citra.** Dua kamera CSI dibaca melalui pipeline GStreamer
   `nvarguscamerasrc sensor-id=0/1 → nvvidconv (scale hardware) → videoconvert BGR → appsink`.
   Setiap kamera berjalan pada `CameraThread` sendiri dan menyimpan frame terbaru,
   nomor urut, timestamp, serta FPS terukur. Resolusi pemrosesan 480x270 (dari
   sensor mode 1920x1080@30).
2. **Rectification (bila terkalibrasi).** Frame kiri dan kanan di-rectify dengan
   `cv2.initUndistortRectifyMap` + `cv2.remap` menggunakan hasil kalibrasi stereo.
3. **Deteksi target warna.** Segmentasi HSV untuk merah, kuning, hijau dilanjutkan
   morfologi (open 3x3, close 5x5), pencarian kontur, filter luas minimum,
   skoring, dan non-maximum suppression ringan. Target utama adalah deteksi dengan
   skor terbesar pada kamera kiri.
4. **Pencocokan stereo kiri-kanan.** Deteksi kiri dipasangkan dengan deteksi kanan
   berlabel sama berdasarkan toleransi `|dy| ≤ 45 px`, rasio luas ≥ 0,4, dan
   disparity wajar. Nilai `dx = x_kiri − x_kanan` menjadi disparity fallback.
5. **Disparity & kedalaman.** Bila terkalibrasi, `StereoSGBM` (mode 3WAY, 64
   disparity, block 5) menghitung disparity map. Disparity target diambil dari
   median nilai valid di ROI bounding box (bagian dalam 15% lebih dulu). Bila ROI
   SGBM kosong (objek polos tanpa tekstur), sistem memakai disparity hasil
   pencocokan deteksi dan menandai status "Valid (fallback deteksi)".
   Kedalaman: `Z = fx · B / d`, dibatasi valid pada rentang 15–200 cm.
6. **Koordinat 3D & sudut referensi.** Dari pusat piksel `(u,v)` dan `Z`:
   `X = (u − cx)·Z / fx`, `Y = (v − cy)·Z / fy`.
   Sudut referensi: `pan_ref = atan2(X, Z)`, `tilt_ref = atan2(−Y, Z)`.
   Bila kalibrasi belum tersedia atau depth tidak valid, dipakai fallback
   tracking 2D dari posisi piksel dengan HFOV 62°.
7. **Kontrol servo.** `ServoTracker` mengubah sudut referensi menjadi sudut servo
   (`tengah ± sudut + offset`), menerapkan EMA smoothing, deadband 1,5°,
   interval minimum perintah 0,08 s, dan clamp batas aman.
8. **Komunikasi & aktuasi.** `ArduinoController` mengirim perintah JSON per baris
   pada 115200 baud melalui serial. Firmware Arduino memvalidasi sudut,
   menggerakkan servo bertahap 1°/20 ms, mengatur laser KY-008, menjalankan
   watchdog 1500 ms, dan E-STOP latching.
9. **GUI.** `MainWindow` PyQt5 menampilkan kamera kiri/kanan (dengan bounding box
   dan overlay), disparity map, panel informasi target/XYZ/jarak/sudut/status,
   serta tombol MULAI, STOP, KALIBRASI, dan EMERGENCY STOP.

Diagram dataflow dan pembagian modul lebih rinci ada di
[`docs/ARSITEKTUR.md`](docs/ARSITEKTUR.md).

---

## 5. Wiring

![Diagram Wiring](assets/diagrams/wiring.svg)

| Komponen | Pin / Terminal | Tujuan | Catatan |
|---|---|---|---|
| Servo PAN | Sinyal (kuning/oranye) | Arduino **D10** | VCC ke 5V eksternal |
| Servo TILT | Sinyal (kuning/oranye) | Arduino **D11** | VCC ke 5V eksternal |
| Laser KY-008 | Pin **S** | Arduino **D9** | Pin VCC tengah tidak dihubungkan |
| Laser KY-008 | Pin GND (−) | GND bersama | |
| Servo PAN & TILT | VCC (merah) | +5V catu eksternal | Jangan dari pin 5V Arduino |
| Semua modul | GND | GND Arduino / Jetson / catu | Wajib common ground |
| Arduino Uno | USB | Jetson USB (`/dev/ttyUSB0`) | Data serial + 5V logika |
| Kamera kiri | CSI 0 | Jetson CSI | `sensor-id=0` |
| Kamera kanan | CSI 1 | Jetson CSI | `sensor-id=1` |

Catatan keamanan:
- Jangan memberi daya servo dari pin 5V Arduino; gunakan catu 5V eksternal
  dengan GND yang disatukan.
- Laser KY-008 dihubungkan dengan pin S ke D9 dan GND ke GND; pin VCC tengah
  dibiarkan tidak tersambung (sesuai modul). Laser hanya menyala saat target
  terdeteksi dan otomatis mati saat target hilang, E-STOP, atau watchdog.
- Rentang sudut aman: PAN 30°–150°, TILT 45°–135° (juga di-clamp firmware).

Detail wiring ada di [`docs/WIRING.md`](docs/WIRING.md).

---

## 6. Konfigurasi Mekanik Kamera dan Pan-Tilt

![Konfigurasi Mekanik](assets/diagrams/mekanik.svg)

- **Rig kamera stereo:** dua kamera IMX219 dipasang kaku pada dudukan yang sama
  (fixed), menghadap depan. Baseline `B` dan orientasi relatif kedua kamera tidak
  boleh berubah setelah kalibrasi. Baseline hasil kalibrasi adalah `||T||`.
- **Orientasi citra:** `CAMERA_FLIP_LEFT` dan `CAMERA_FLIP_RIGHT` di `config.py`
  diatur agar citra tegak dan tidak terbalik (saat ini `rotate180_mirror`).
- **Mekanisme pan-tilt:** servo PAN memutar bracket terhadap sumbu vertikal
  (yaw, rentang 30°–150°, tengah 90°); servo TILT memutar terhadap sumbu
  horizontal (pitch, rentang 45°–135°, tengah 90°).
- **Laser:** modul KY-008 dipasang pada bracket pan-tilt sejajar sumbu optik
  kamera kiri saat posisi tengah. Koreksi arah halus dapat diberikan melalui
  `SERVO_PAN_OFFSET_DEG` dan `SERVO_TILT_OFFSET_DEG` atau spinbox
  "Koreksi Laser PAN/TILT" di GUI.
- **Area gerak:** pastikan bracket dan kabel tidak terhalang pada seluruh rentang
  sudut aman.

Detail ada di [`docs/MEKANIK.md`](docs/MEKANIK.md).

---

## 7. Instalasi dan Menjalankan Program

### 7.1 Persiapan Jetson Nano

```bash
# Paket sistem (umumnya sudah tersedia di JetPack 4.6.2)
sudo apt-get install -y python3-opencv python3-pyqt5 python3-numpy \
  python3-gi gir1.2-gstreamer-1.0

# Dependensi Python user-level
pip3 install --user -r requirements.txt    # pyserial>=3.5

# Akses port serial Arduino (sekali saja, lalu login ulang / reboot)
sudo usermod -aG dialout $USER
```

### 7.2 Upload Firmware Arduino

```bash
# Opsi A: skrip bantuan (membutuhkan arduino-cli, core arduino:avr, library Servo)
bash scripts/upload_arduino.sh /dev/ttyUSB0

# Opsi B: manual dengan arduino-cli
arduino-cli core install arduino:avr
arduino-cli lib install Servo
mkdir -p /tmp/robot_controller
ln -sf "$PWD/arduino/robot_controller.ino" /tmp/robot_controller/robot_controller.ino
arduino-cli compile --fqbn arduino:avr:uno /tmp/robot_controller
arduino-cli upload --fqbn arduino:avr:uno -p /dev/ttyUSB0 /tmp/robot_controller
```

Sketch juga dapat dibuka di Arduino IDE (folder harus bernama `robot_controller`).

### 7.3 Menjalankan Aplikasi

```bash
cd ~/uas_ai_robotics
python3 main.py
```

- Bila dijalankan lewat SSH, `main.py` otomatis mengatur `DISPLAY=:0` jika X
  server tersedia.
- Klik **MULAI** untuk menjalankan kamera, deteksi, stereo, tracking, dan kontrol
  servo/laser.
- Klik **KALIBRASI** untuk membuka dialog pengambilan gambar papan catur dan
  menghitung kalibrasi stereo.
- Klik **STOP** untuk menghentikan kamera (servo menahan posisi via watchdog).
- Klik **EMERGENCY STOP** untuk mengunci servo dan mematikan laser; tekan MULAI
  untuk reset.

Uji GUI singkat (otomatis berhenti setelah N detik):

```bash
python3 main.py --smoke-test 6
```

Tanpa file kalibrasi `calibration/stereo_calibration.json`, jalur depth dinonaktifkan
(status "Belum terkalibrasi"), tetapi servo dan laser tetap mengikuti target melalui
tracking piksel 2D.

---

## 8. Kalibrasi Stereo dan Transformasi Koordinat ke Pointer

### 8.1 Prosedur kalibrasi

1. Siapkan papan catur **9x6 sudut dalam** dengan ukuran kotak 25 mm
   (`CHESSBOARD_COLS=9`, `CHESSBOARD_ROWS=6`, `CHESSBOARD_SQUARE_MM=25`).
2. Pastikan papan terlihat utuh di kedua kamera pada resolusi proses 480x270.
3. Jalankan GUI → **MULAI** → **KALIBRASI** → ambil minimal 15 pasangan gambar
   (disarankan 20–25) dari posisi, jarak, dan kemiringan berbeda dengan tombol
   **AMBIL PASANGAN**, lalu tekan **HITUNG & SIMPAN**.
4. File hasil tersimpan di `calibration/stereo_calibration.json`.

Alternatif CLI untuk menghitung dari gambar di `calibration/images/left` dan
`calibration/images/right` (nama file harus sama):

```bash
python3 -m calibration.calibrate_stereo info
python3 -m calibration.calibrate_stereo hitung
```

### 8.2 Metode kalibrasi

- Deteksi sudut papan catur dengan `cv2.findChessboardCorners` + `cornerSubPix`.
- Kalibrasi intrinsik masing-masing kamera dengan `cv2.calibrateCamera`.
- Kalibrasi ekstrinsik stereo dengan `cv2.stereoCalibrate`
  (`CALIB_FIX_INTRINSIC`), menghasilkan `R`, `T`, dan baseline `B = ||T||`.
- Rectification dengan `cv2.stereoRectify` (`CALIB_ZERO_DISPARITY`, `alpha=0`)
  menghasilkan `R1, R2, P1, P2, Q`.
- Parameter `fx, fy, cx, cy` diambil dari `P1` kamera kiri ter-rektifikasi.

File kalibrasi JSON berisi: `image_size, K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q,
baseline_mm, fx, fy, cx, cy, rms_kiri, rms_kanan, rms_stereo, num_images`, dll.

### 8.3 Transformasi koordinat ke pointer

Dengan `d` = disparity (piksel) pada ROI target, `B` = baseline (mm), dan
`(u, v)` = pusat bounding box target pada kamera kiri ter-rektifikasi:

```
Z (mm)   = fx · B / d
Z (cm)   = Z (mm) / 10
X (cm)   = (u − cx) · Z / fx
Y (cm)   = (v − cy) · Z / fy

pan_ref  = atan2(X, Z)          (positif = target di kanan)
tilt_ref = atan2(−Y, Z)         (positif = target di atas)

pan_servo  = clamp(90 + SERVO_PAN_SIGN  · pan_ref  + offset_pan,  30, 150)
tilt_servo = clamp(90 + SERVO_TILT_SIGN · tilt_ref + offset_tilt, 45, 135)
```

Fallback tanpa depth (tracking 2D): `f = (W/2) / tan(HFOV/2)`,
`pan_ref = atan2(u − W/2, f)`, `tilt_ref = atan2(−(v − H/2), f)` dengan
`HFOV = 62°`.

### 8.4 Hasil kalibrasi di repositori ini

- **Kalibrasi kamera nyata belum disimpan** di repositori (file
  `calibration/stereo_calibration.json` di-ignore oleh `.gitignore`). Karena itu
  saat ini sistem berjalan pada mode tracking 2D dan disparity nonaktif.
- **Verifikasi kalibrasi sintetis** (papan catur sintetis 9x6, 18 pasangan,
  fx=300 px, baseline=60 mm sebagai ground truth) tersimpan di
  [`results/kalibrasi/kalibrasi_sintetis_contoh.json`](results/kalibrasi/kalibrasi_sintetis_contoh.json):

| Parameter | Hasil sintetis |
|---|---|
| Jumlah gambar | 18 pasangan |
| RMS kiri / kanan | 0,085 px / 0,064 px |
| RMS stereo | 0,076 px |
| Baseline | 59,956 mm (ground truth 60 mm) |
| fx, fy | 303,057 px |
| cx, cy | 244,755 px / 135,385 px |

> Angka di atas adalah **verifikasi algoritma pada data sintetis**, bukan
> kalibrasi kamera fisik. Untuk akurasi nyata, lakukan kalibrasi dengan papan
> catur fisik melalui tombol **KALIBRASI**.

Penjelasan lengkap ada di [`docs/KALIBRASI.md`](docs/KALIBRASI.md).

---

## 9. Penjelasan Metode

### 9.1 Deteksi target (HSV)

OpenCV 3.2 di JetPack 4.6 tidak menyertakan modul DNN/CUDA, sehingga deteksi
memakai computer vision klasik yang ringan di CPU:
`BGR → HSV → inRange per warna → morfologi open (3x3) & close (5x5) →
findContours (RETR_EXTERNAL) → filter luas minimum 250 px → skor → NMS`.

| Warna | Rentang HSV (H 0–179, S 0–255, V 0–255) |
|---|---|
| Merah | (0,70,50)–(12,255,255) dan (168,70,50)–(179,255,255) |
| Kuning | (15,80,60)–(35,255,255) |
| Hijau | (36,60,50)–(90,255,255) |

Skor deteksi = `area × (0,5 + fill)`, dengan `fill = area / (w·h)`.
NMS membuang kotak yang tumpang tindih > 30% terhadap kotak ber-skor lebih tinggi.
Target utama = deteksi skor tertinggi pada kamera kiri, dipasangkan ke deteksi
kanan berlabel sama dengan biaya `dy + (1 − rasio_luas)·100 + 0,05·dx`.

### 9.2 Estimasi kedalaman

- Rectification `cv2.remap` dengan `map1/map2` hasil `initUndistortRectifyMap`.
- `cv2.StereoSGBM_create`: `minDisparity=0`, `numDisparities=64`, `blockSize=5`,
  `P1=8·1·5²`, `P2=32·1·5²`, `uniquenessRatio=10`, `speckleWindowSize=100`,
  `speckleRange=32`, `preFilterCap=63`, `disp12MaxDiff=1`, mode `SGBM_3WAY`.
- Disparity dalam piksel = keluaran SGBM (fixed-point 1/16) dibagi 16.
- ROI target: ambil median disparity valid pada bbox bagian dalam (margin 15%),
  fallback ke bbox penuh; minimal 20 sampel valid.
- `Z = fx·B/d`; valid bila 15 cm ≤ Z ≤ 200 cm dan `d ≥ 1 px`.
- Fallback disparity dari pencocokan deteksi kiri-kanan bila SGBM kosong.

### 9.3 Perhitungan sudut pan-tilt

Lihat persamaan pada bagian 8.3. Referensi sudut dihitung dari koordinat 3D
kamera OpenCV (X kanan, Y bawah, Z depan). Untuk tracking 2D tanpa kalibrasi,
sudut dihitung dari offset piksel terhadap pusat citra dengan HFOV 62°.

### 9.4 Kontrol servo

- `ServoTracker`: EMA `sudut += (target − sudut) · 0,35`; deadband 1,5°; interval
  minimum antar perintah 0,08 s; sudut servo = `center + sign·referensi + offset`,
  di-clamp ke batas aman. Mode `update_rel` tersedia untuk koreksi relatif
  closed-loop.
- `ArduinoController`: thread I/O serial, antrean perintah (max 100), validasi
  angka finite, clamp sudut, reconnect otomatis tiap 2 s, timeout status 2 s,
  E-STOP latching yang dikirim ulang saat tersambung, heartbeat `hold` tiap 0,25 s.
- Firmware Arduino: servo digerakkan bertahap maksimal 1° per 20 ms (~50°/s),
  sudut divalidasi terhadap batas aman, watchdog 1500 ms membekukan servo dan
  mematikan laser, E-STOP menolak gerakan sampai perintah `reset`, status JSON
  dikirim tiap 300 ms.
- Laser KY-008 (D9) dinyalakan hanya saat target terdeteksi dan kondisi tidak
  E-STOP; dimatikan saat target hilang, E-STOP, atau watchdog.

Protokol serial (JSON per baris, 115200 baud):

```
Jetson → Arduino : {"cmd":"pan_tilt","pan":90.0,"tilt":90.0}
                   {"cmd":"laser","on":1}  {"cmd":"center"}  {"cmd":"hold"}
                   {"cmd":"ping"}          {"cmd":"estop"}   {"cmd":"reset"}
Arduino → Jetson : {"event":"ready","baud":115200}  {"ack":"pong"}
                   {"status":"ok","pan":90.0,"tilt":90.0,"estop":0,"watchdog":0,"laser":0}
                   {"event":"error","msg":"..."}
```

Detail metode ada di [`docs/METODE.md`](docs/METODE.md).

---

## 10. Hasil Pengujian

Lingkungan pengujian: Jetson Nano B01, JetPack 4.6.2, 2 kamera IMX219 nyata,
Arduino Uno di `/dev/ttyUSB0`, 2 servo, laser KY-008. Log lengkap ada di
[`results/logs/`](results/logs/), ringkasan di [`docs/PENGUJIAN.md`](docs/PENGUJIAN.md).

| No | Pengujian | Perintah | Hasil |
|---|---|---|---|
| 1 | Deteksi warna HSV + pencocokan stereo (sintetis) | `python3 -m tests.test_detection` | **LULUS** — Merah/Kuning/Hijau terdeteksi; disparity uji 24,0 px |
| 2 | Pipeline stereo + lokalisasi (sintetis) | `python3 -m tests.test_pipeline` | **LULUS** — 18 pasangan sintetis; RMS kiri 1,78 / kanan 1,78 / stereo 3,23 px; baseline 470,6 mm; SGBM 60 ms; fallback disparity 56 px; Z 191,43 cm; servo pan 150°, tilt 98° |
| 3 | Kamera CSI ganda + restart | `python3 -m tests.test_camera` | **LULUS** — 2 kamera aktif bersamaan, ~29,7–30,0 fps, 480x270, stop/restart OK |
| 4 | Komunikasi Arduino nyata | `python3 -m tests.test_arduino` | **LULUS** — `/dev/ttyUSB0` 115200 baud; status awal pan 90°/tilt 90°; ping/pong OK |
| 5 | E-STOP + reset Arduino | `python3 -m tests.test_arduino --uji-estop` | **LULUS** — perintah gerak ditolak saat E-STOP; reset OK |
| 6 | Logika controller tanpa hardware | `python3 -m tests.test_arduino_sim` | **LULUS** — NaN/string ditolak; clamp pan 150°/tilt 45°; E-STOP & reset OK |
| 7 | Sapuan servo aman | `python3 -m tests.test_servo --konfirmasi` | **LULUS** — pan 70–110°, tilt 75–105°, kembali ke tengah |
| 8 | Smoke test GUI + kamera + Arduino | `python3 main.py --smoke-test 12` | **LULUS** — kamera aktif, fps proses 7,7–7,9, Arduino terhubung, E-STOP tidak aktif |
| 9 | Verifikasi pipeline demo (sintetis) | `python3 tools/buat_aset.py` | **LULUS** — video demo: target Merah, disparity 44,0 px (SGBM ROI), Z 41,3 cm, servo PAN 108,8°/TILT 91,1°, laser ON |

### 10.1 Foto / screenshot

| Gambar | Keterangan |
|---|---|
| ![GUI](assets/images/gui_smoke.png) | Tampilan GUI nyata saat sistem berjalan (kamera kiri/kanan, disparity, panel info, status Arduino) |
| ![Kamera Kiri](assets/images/kamera_kiri.jpg) | Frame nyata kamera kiri (CSI 0, 480x270) |
| ![Kamera Kanan](assets/images/kamera_kanan.jpg) | Frame nyata kamera kanan (CSI 1, 480x270) |
| ![Deteksi Sintetis](assets/images/deteksi_sintetis.png) | Hasil deteksi HSV pada citra sintetis (Merah, Hijau, Kuning) |
| ![Chessboard Sintetis](assets/images/chessboard_sudut_sintetis.png) | Deteksi sudut papan catur sintetis 9x6 untuk verifikasi kalibrasi |

### 10.2 Video demonstrasi

- [`assets/video/demo_gui_nyata.mp4`](assets/video/demo_gui_nyata.mp4) — rekaman
  layar GUI nyata di Jetson Nano (2 kamera aktif, status Arduino terhubung).
- [`assets/video/demo_pipeline_sintetis.mp4`](assets/video/demo_pipeline_sintetis.mp4)
  — simulasi alur deteksi → disparity → depth → pan/tilt → servo pada data
  sintetis (objek bergerak dan berganti warna).

### 10.3 Keterbatasan

- Deteksi memakai HSV klasik (bukan deep learning) sehingga sensitif terhadap
  pencahayaan; ambang warna diatur di `config.py`.
- StereoSGBM berjalan di CPU (~60 ms per pasangan pada 480x270, ±7–8 FPS).
- Objek berwarna polos tanpa tekstur dapat membuat disparity SGBM kosong di ROI;
  sistem memakai fallback disparity hasil pencocokan deteksi.
- Akurasi kedalaman sangat bergantung pada kalibrasi kamera nyata dan baseline.
- Kalibrasi kamera nyata belum dilakukan pada repositori ini; lihat bagian 8.4.

---

## 11. Pembagian Tugas Anggota Kelompok

> Ganti nama, NIM, dan persentase di bawah dengan data anggota kelompok Anda
> sebelum dikumpulkan. Total persentase = 100%.

| Nama / NIM | Tugas / peran dalam kelompok | Persentase peran (%) |
|---|---|---:|
| Nama Anggota 1 / NIM ................ | Ketua; koordinasi proyek, integrasi pipeline stereo & GUI, dokumentasi | 30 |
| Nama Anggota 2 / NIM ................ | Perakitan mekanik kamera stereo & pan-tilt, wiring Arduino, upload firmware | 25 |
| Nama Anggota 3 / NIM ................ | Implementasi deteksi warna & stereo matching, kalibrasi papan catur | 25 |
| Nama Anggota 4 / NIM ................ | Pengujian kamera/Arduino/servo, pengambilan foto & video demonstrasi, laporan | 20 |
| **Total** | | **100** |

---

## 12. Pemecahan Masalah

| Masalah | Solusi |
|---|---|
| `Permission denied: /dev/ttyUSB0` | Tambahkan user ke grup `dialout`, lalu login ulang/reboot |
| Arduino tidak merespons | Pastikan sketch sudah di-upload dan tidak ada serial monitor lain yang memakai port |
| Kamera tidak aktif | Cek `ls /dev/video*`, tutup proses lain yang memakai kamera, reset `nvargus-daemon` bila perlu |
| Error GStreamer saat mulai | Pastikan `nvarguscamerasrc` tersedia (`gst-inspect-1.0 nvarguscamerasrc`) |
| Depth selalu tidak valid | Pastikan file kalibrasi ada dan `image_size` sama dengan `PROCESS_W×PROCESS_H` (480x270); lakukan kalibrasi ulang dengan papan catur fisik |
| Arah pan/tilt terbalik | Ubah `SERVO_PAN_SIGN` / `SERVO_TILT_SIGN` menjadi `-1` di `config.py` |
| Laser tidak tepat di target | Sesuaikan `SERVO_PAN_OFFSET_DEG` / `SERVO_TILT_OFFSET_DEG` atau spinbox koreksi laser di GUI |

---

## 13. Lisensi

Proyek ini dibuat untuk keperluan UAS mata kuliah AI for Robotics. Bebas
digunakan dan dimodifikasi untuk pembelajaran dengan tetap mencantumkan sumber.
