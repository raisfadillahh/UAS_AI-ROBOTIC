# Arsitektur Sistem

![Arsitektur](../assets/diagrams/arsitektur.svg)

## Modul Utama

| Modul | File | Tanggung jawab |
|---|---|---|
| Konfigurasi | `config.py` | Semua parameter kamera, HSV, SGBM, servo, serial |
| Kamera | `camera/gst_camera.py` | `GstCamera` + `CameraThread` (GStreamer/Argus, callback appsink) |
| Deteksi | `detection/color_detector.py` | Deteksi HSV, skoring, NMS, pencocokan stereo kiri-kanan |
| Stereo | `stereo/stereo_processor.py` | Muat kalibrasi, rectify, SGBM, median ROI, depth |
| Lokalisasi | `localization/localizer.py` | XYZ, pan/tilt referensi, fallback 2D, `ServoTracker` |
| Arduino | `control/arduino_controller.py` | Serial JSON, antrean, validasi, reconnect, E-STOP |
| Worker | `gui/worker.py` | Pipeline latar: deteksi → stereo → lokalisasi → servo/laser |
| GUI | `gui/main_window.py`, `gui/calibration_dialog.py` | Tampilan, tombol, dialog kalibrasi |
| Firmware | `arduino/robot_controller.ino` | Validasi perintah, gerak servo bertahap, laser, watchdog, E-STOP |

## Threading

- **CameraThread kiri & kanan**: menerima frame lewat callback GStreamer; tidak
  memblokir pembaca.
- **ProcessWorker**: memproses pasangan frame terbaru, target 8 Hz; hasil
  disimpan untuk GUI.
- **Arduino I/O thread**: mengirim antrean perintah dan membaca status JSON.
- **GUI thread (Qt)**: menggambar hasil terbaru lewat `QTimer` (33 ms) sehingga
  tetap responsif.

## Alur Data

```
2x kamera CSI (480x270 BGR)
  → deteksi HSV kiri/kanan
  → pencocokan stereo (label, |dy|, luas) → disparity fallback
  → rectify + StereoSGBM → median disparity ROI
  → Z = fx·B/d → X,Y = (u-cx)Z/fx, (v-cy)Z/fy
  → pan=atan2(X,Z), tilt=atan2(-Y,Z)
  → ServoTracker (EMA, deadband, clamp)
  → ArduinoController → Arduino Uno → Servo PAN(D10), TILT(D11), Laser(D9)
```

## Status di GUI

- Kamera kiri/kanan aktif beserta FPS.
- Disparity map (JET) atau pesan "nonaktif" bila kalibrasi belum ada.
- Target, status deteksi, koordinat X/Y/Z, jarak Z, disparity, referensi PAN/TILT,
  sudut servo, status depth, status kalibrasi, FPS proses, status serial Arduino,
  laser, serta spinbox koreksi laser PAN/TILT.
