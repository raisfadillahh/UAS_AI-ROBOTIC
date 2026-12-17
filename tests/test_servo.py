"""
Uji kedua servo pan/tilt melalui Arduino (gerakan kecil dalam batas aman).

Tanpa --konfirmasi: hanya menampilkan status Arduino dan petunjuk (tidak
menggerakkan servo).
  python3 -m tests.test_servo
Dengan --konfirmasi: jalankan sapuan kecil:
  python3 -m tests.test_servo --konfirmasi

Pastikan mekanik servo bebas hambatan, daya servo eksternal 5V terpasang,
dan GND servo menyatu dengan GND Arduino sebelum menjalankan.
"""

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from control import ArduinoController


def tunggu(kondisi, batas=4.0):
    akhir = time.monotonic() + batas
    while time.monotonic() < akhir:
        if kondisi():
            return True
        time.sleep(0.05)
    return False


def main(argv):
    konfirmasi = "--konfirmasi" in argv
    ctrl = ArduinoController()
    ctrl.start()
    try:
        if not tunggu(lambda: ctrl.get_status()["responsive"], batas=6.0):
            st = ctrl.get_status()
            print("GAGAL: Arduino tidak merespons. last_error=%s"
                  % st.get("last_error"))
            return 1
        st = ctrl.get_status()
        print("Status: pan=%.1f tilt=%.1f estop=%s"
              % (st["pan"], st["tilt"], st["estop"]))

        if not konfirmasi:
            print("Mode aman: servo TIDAK digerakkan.")
            print("Jalankan ulang dengan --konfirmasi untuk uji sapuan kecil.")
            return 0

        if st["estop"]:
            print("GAGAL: E-STOP aktif. Reset dulu sebelum menguji servo.")
            return 1

        p0 = config.SERVO_PAN_CENTER
        t0 = config.SERVO_TILT_CENTER
        jadwal = [
            ("tengah", p0, t0, 0.8),
            ("pan kanan +20", p0 + 20, t0, 0.8),
            ("tengah", p0, t0, 0.8),
            ("pan kiri -20", p0 - 20, t0, 0.8),
            ("tengah", p0, t0, 0.8),
            ("tilt atas +15", p0, t0 + 15, 0.8),
            ("tengah", p0, t0, 0.8),
            ("tilt bawah -15", p0, t0 - 15, 0.8),
            ("tengah", p0, t0, 0.8),
        ]
        for nama, p, t, jeda in jadwal:
            p = max(config.SERVO_PAN_MIN, min(config.SERVO_PAN_MAX, p))
            t = max(config.SERVO_TILT_MIN, min(config.SERVO_TILT_MAX, t))
            if not ctrl.send_pan_tilt(p, t):
                print("GAGAL: perintah '%s' ditolak" % nama)
                return 1
            time.sleep(jeda)
            st = ctrl.get_status()
            print("  %-15s target=(%d,%d) status=(%.1f,%.1f)"
                  % (nama, p, t, st["pan"], st["tilt"]))
        print("HASIL: OK - sapuan servo selesai, kembali ke tengah")
        return 0
    finally:
        ctrl.stop()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
