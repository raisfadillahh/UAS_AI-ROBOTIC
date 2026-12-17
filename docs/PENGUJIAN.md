# Hasil Pengujian

Lingkungan: Jetson Nano B01 (JetPack 4.6.2), 2x kamera CSI IMX219 nyata,
Arduino Uno `/dev/ttyUSB0`, 2 servo, laser KY-008.

Log lengkap: `results/logs/`.

| No | Pengujian | Perintah | Hasil | Log |
|---|---|---|---|---|
| 1 | Deteksi HSV + pencocokan (sintetis) | `python3 -m tests.test_detection` | LULUS — 3 warna, disparity 24,0 px | `test_detection.txt` |
| 2 | Pipeline stereo + lokalisasi (sintetis) | `python3 -m tests.test_pipeline` | LULUS — 18 pasangan; RMS 1,78/1,78/3,23 px; baseline 470,6 mm; SGBM 60 ms; fallback 56 px; Z 191,43 cm; servo pan 150° tilt 98° | `test_pipeline.txt` |
| 3 | Kamera CSI ganda + restart | `python3 -m tests.test_camera` | LULUS — ~29,7–30,0 fps, 480x270 | `test_camera.txt` |
| 4 | Arduino nyata | `python3 -m tests.test_arduino` | LULUS — 115200 baud, pan/tilt 90°, ping/pong | (output terminal) |
| 5 | E-STOP + reset | `python3 -m tests.test_arduino --uji-estop` | LULUS | `test_arduino_estop.txt` |
| 6 | Simulator controller | `python3 -m tests.test_arduino_sim` | LULUS — validasi, clamp, E-STOP, reset | `test_arduino_sim.txt` |
| 7 | Sapuan servo aman | `python3 -m tests.test_servo --konfirmasi` | LULUS — pan 70–110°, tilt 75–105°, kembali tengah | `test_servo.txt` |
| 8 | Smoke test GUI | `python3 main.py --smoke-test 12` | LULUS — kamera aktif, fps proses 7,7–7,9, Arduino terhubung | `gui_smoke.txt` |
| 9 | Demo pipeline sintetis | `python3 tools/buat_aset.py` | LULUS — target Merah, disparity 44,0 px, Z 41,3 cm, servo 108,8°/91,1°, laser ON | video |

## Screenshot

- `assets/images/gui_smoke.png` — GUI nyata.
- `assets/images/kamera_kiri.jpg`, `kamera_kanan.jpg` — frame kamera nyata.
- `assets/images/deteksi_sintetis.png` — deteksi HSV sintetis.
- `assets/images/chessboard_sudut_sintetis.png` — sudut papan catur sintetis.

## Video

- `assets/video/demo_gui_nyata.mp4`
- `assets/video/demo_pipeline_sintetis.mp4`

## Catatan

- `tests/test_pipeline.py` dan `tools/buat_aset.py` memakai papan catur
  sintetis dan file kalibrasi sementara; hasilnya bukan pengganti kalibrasi
  kamera nyata.
- Kalibrasi nyata dilakukan melalui tombol **KALIBRASI** di GUI dengan papan
  catur fisik (lihat `docs/KALIBRASI.md`).
