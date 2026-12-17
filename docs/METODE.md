# Penjelasan Metode

## 1. Deteksi Target (HSV)

Pipeline pada `detection/color_detector.py`:

```
BGR → HSV → inRange(rentang warna) → OR rentang → MORPH_OPEN(3x3)
→ MORPH_CLOSE(5x5) → findContours(RETR_EXTERNAL) → filter area ≥ 250
→ skor = area × (0,5 + fill) → NMS (overlap > 30%) → urutkan skor
```

| Warna | Rentang HSV (H 0–179, S 0–255, V 0–255) |
|---|---|
| Merah | (0,70,50)–(12,255,255) dan (168,70,50)–(179,255,255) |
| Kuning | (15,80,60)–(35,255,255) |
| Hijau | (36,60,50)–(90,255,255) |

`fill = area / (w·h)`. Target utama = skor tertinggi di kamera kiri.
Pencocokan ke kanan: label sama, `|dy| ≤ 45 px`, `0 < dx ≤ 320 px`,
rasio luas ≥ 0,4; biaya = `dy + (1 − rasio)·100 + 0,05·dx`.
Disparity fallback = `x_kiri − x_kanan`.

## 2. Kalibrasi dan Rectification

- Deteksi sudut papan catur dengan `findChessboardCorners` + `cornerSubPix`.
- `calibrateCamera` per kamera → `K1,D1,K2,D2`.
- `stereoCalibrate(CALIB_FIX_INTRINSIC)` → `R,T`, baseline `B=||T||`.
- `stereoRectify(CALIB_ZERO_DISPARITY, alpha=0)` → `R1,R2,P1,P2,Q`.
- Rectification frame dengan `initUndistortRectifyMap` + `remap`.

## 3. Estimasi Kedalaman

`StereoSGBM` mode 3WAY: `minDisparity=0`, `numDisparities=64`, `blockSize=5`,
`P1=200`, `P2=800`, `uniquenessRatio=10`, `speckleWindowSize=100`,
`speckleRange=32`, `preFilterCap=63`, `disp12MaxDiff=1`.

- Disparity (px) = keluaran SGBM / 16.
- Ambil median disparity valid di ROI target (margin dalam 15%, fallback bbox
  penuh; minimal 20 sampel).
- `Z (mm) = fx · B / d`; valid bila `1 px ≤ d` dan `15 cm ≤ Z ≤ 200 cm`.
- Bila ROI SGBM kosong, gunakan disparity pencocokan deteksi (fallback).

## 4. Koordinat 3D dan Sudut Pan-Tilt

Koordinat kamera OpenCV: X kanan, Y bawah, Z depan (cm).

```
X = (u − cx)·Z / fx
Y = (v − cy)·Z / fy
pan_ref  = atan2(X, Z)
tilt_ref = atan2(−Y, Z)
```

Fallback 2D (tanpa depth): `f = (W/2)/tan(HFOV/2)` dengan HFOV 62°,
`pan_ref = atan2(u − W/2, f)`, `tilt_ref = atan2(−(v − H/2), f)`.

Konversi ke servo:

```
pan_servo  = clamp(90 + SERVO_PAN_SIGN  · pan_ref  + offset_pan,  30, 150)
tilt_servo = clamp(90 + SERVO_TILT_SIGN · tilt_ref + offset_tilt, 45, 135)
```

## 5. Kontrol Servo

- `ServoTracker`: EMA 0,35; deadband 1,5°; interval minimum 0,08 s; clamp batas
  aman; offset koreksi laser.
- `ArduinoController`: antrean perintah, validasi finite, clamp, reconnect 2 s,
  timeout status 2 s, E-STOP latching, heartbeat `hold` 0,25 s.
- Firmware: gerak bertahap 1° per 20 ms (~50°/s), validasi batas sudut,
  watchdog 1500 ms (servo freeze + laser mati), E-STOP latching, status tiap
  300 ms.

## 6. Protokol Serial

```json
{"cmd":"pan_tilt","pan":90.0,"tilt":90.0}
{"cmd":"laser","on":1}
{"cmd":"center"}  {"cmd":"hold"}  {"cmd":"ping"}  {"cmd":"estop"}  {"cmd":"reset"}
{"status":"ok","pan":90.0,"tilt":90.0,"estop":0,"watchdog":0,"laser":0}
{"ack":"pong"}
```

Laser D9 dinyalakan hanya saat target terdeteksi dan tidak E-STOP; dimatikan
saat target hilang, E-STOP, atau watchdog.
