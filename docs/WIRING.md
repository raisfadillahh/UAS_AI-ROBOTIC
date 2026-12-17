# Wiring dan Rangkaian

![Diagram Wiring](../assets/diagrams/wiring.svg)

## Tabel Koneksi

| Komponen | Terminal | Terhubung ke | Catatan |
|---|---|---|---|
| Servo PAN | Sinyal | Arduino **D10** | VCC ke 5V eksternal |
| Servo TILT | Sinyal | Arduino **D11** | VCC ke 5V eksternal |
| Laser KY-008 | Pin S | Arduino **D9** | Pin VCC tengah tidak dihubungkan |
| Laser KY-008 | GND (−) | GND bersama | |
| Servo PAN/TILT | VCC (merah) | +5V catu eksternal | Jangan dari pin 5V Arduino |
| Semua | GND | GND Arduino/Jetson/catu | Harus common ground |
| Arduino Uno | USB | Jetson USB (`/dev/ttyUSB0`) | 115200 baud, JSON per baris |
| Kamera kiri | CSI | Jetson CSI 0 | `sensor-id=0` |
| Kamera kanan | CSI | Jetson CSI 1 | `sensor-id=1` |

## Catatan Keselamatan

1. Daya servo memakai catu 5V eksternal; pin 5V Arduino hanya untuk logika.
2. GND catu, Arduino, servo, dan laser wajib disatukan.
3. Laser KY-008: pin S ke D9, GND ke GND; pin VCC tengah tidak dipakai.
4. Rentang aman servo: PAN 30°–150°, TILT 45°–135°.
5. Hamparan kabel dan mekanik harus bebas hambatan pada seluruh rentang gerak.
