# Konfigurasi Mekanik Kamera dan Pan-Tilt

![Konfigurasi Mekanik](../assets/diagrams/mekanik.svg)

## Rig Kamera Stereo

- Dua kamera IMX219 dipasang kaku pada dudukan yang sama dan menghadap ke depan.
- Jarak antar pusat lensa adalah baseline `B` (diperoleh dari `||T||` hasil
  kalibrasi stereo). Posisi kamera tidak boleh bergeser setelah kalibrasi.
- Orientasi citra diatur lewat `CAMERA_FLIP_LEFT` dan `CAMERA_FLIP_RIGHT`
  (`none`, `horizontal`, `vertical`, `rotate180`, `rotate180_mirror`).
  Konfigurasi saat ini: `rotate180_mirror` untuk keduanya.
- Resolusi proses 480x270 dengan HFOV kamera ±62° (`CAMERA_HFOV_DEG`).

## Mekanisme Pan-Tilt

| Sumbu | Servo | Pin | Rentang aman | Posisi tengah | Fungsi |
|---|---|---|---|---|---|
| PAN | Servo bawah | D10 | 30°–150° | 90° | Rotasi yaw (kiri-kanan) |
| TILT | Servo atas | D11 | 45°–135° | 90° | Rotasi pitch (atas-bawah) |

- Modul laser KY-008 dipasang pada bracket pan-tilt.
- Pada posisi tengah (90°, 90°), berkas laser diusahakan sejajar sumbu optik
  kamera kiri.
- Koreksi arah halus menggunakan `SERVO_PAN_OFFSET_DEG` dan
  `SERVO_TILT_OFFSET_DEG` atau spinbox "Koreksi Laser PAN/TILT" di GUI.
- Jika arah gerak terbalik, ubah `SERVO_PAN_SIGN` / `SERVO_TILT_SIGN` menjadi -1.

## Kebutuhan Kalibrasi

Papan catur 9x6 sudut dalam (kotak 25 mm) harus terlihat utuh di kedua kamera dan
diambil minimal 15 pasangan gambar dari berbagai posisi/jarak/kemiringan.
Lihat [KALIBRASI.md](KALIBRASI.md).
