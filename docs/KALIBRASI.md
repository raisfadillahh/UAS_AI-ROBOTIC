# Kalibrasi Stereo dan Transformasi Koordinat

## Prosedur

1. Siapkan papan catur **9x6 sudut dalam**, kotak **25 mm**.
2. Jalankan GUI → **MULAI** → **KALIBRASI**.
3. Arahkan papan ke kedua kamera, tekan **AMBIL PASANGAN** minimal 15 kali
   (disarankan 20–25) dengan variasi posisi/jarak/kemiringan.
4. Tekan **HITUNG & SIMPAN** → file `calibration/stereo_calibration.json`.

CLI:

```bash
python3 -m calibration.calibrate_stereo info
python3 -m calibration.calibrate_stereo hitung
```

## Isi File Kalibrasi

`image_size`, `K1, D1, K2, D2, R, T, R1, R2, P1, P2, Q`, `baseline_mm`,
`fx, fy, cx, cy`, `rms_kiri, rms_kanan, rms_stereo`, `num_images`, `pola`,
`gambar_dipakai`, `gambar_dilewati`.

## Syarat Validasi

- Minimal 15 pasangan gambar valid.
- Resolusi gambar harus sama dengan resolusi proses 480x270.
- Baseline harus wajar (> 1 mm).
- Bila gagal, file kalibrasi tidak ditulis dan pesan kesalahan ditampilkan.

## Transformasi ke Pointer

Dengan `d` = disparity (px), `B` = baseline (mm), `(u,v)` = pusat target kiri:

```
Z (cm)   = fx · B / (10 · d)
X (cm)   = (u − cx) · Z / fx
Y (cm)   = (v − cy) · Z / fy
pan_ref  = atan2(X, Z)
tilt_ref = atan2(−Y, Z)
pan_servo  = clamp(90 + sign·pan_ref  + offset_pan,  30, 150)
tilt_servo = clamp(90 + sign·tilt_ref + offset_tilt, 45, 135)
```

Fallback tanpa depth: `f=(W/2)/tan(HFOV/2)`, `pan_ref=atan2(u−W/2,f)`,
`tilt_ref=atan2(−(v−H/2),f)`, `HFOV=62°`.

## Status dan Hasil

- **Kalibrasi kamera nyata belum tersimpan** di repositori (file JSON
  di-ignore). Tanpa file ini sistem memakai tracking 2D dan disparity nonaktif.
- **Verifikasi sintetis** (18 pasangan papan catur sintetis, ground truth
  fx=300 px, baseline=60 mm): lihat
  `results/kalibrasi/kalibrasi_sintetis_contoh.json`.

| Parameter | Hasil sintetis |
|---|---|
| Jumlah gambar | 18 |
| RMS kiri / kanan | 0,085 px / 0,064 px |
| RMS stereo | 0,076 px |
| Baseline | 59,956 mm |
| fx, fy | 303,057 px |
| cx, cy | 244,755 / 135,385 px |

Gambar verifikasi: `assets/images/chessboard_sudut_sintetis.png`.
