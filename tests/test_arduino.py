"""
Uji komunikasi Arduino nyata lewat serial (/dev/ttyUSB0).

Tanpa argumen: hanya cek koneksi, status, dan ping (tidak menggerakkan servo).
  python3 -m tests.test_arduino
Dengan --uji-gerak: tambahkan gerakan servo kecil di sekitar tengah (aman).
  python3 -m tests.test_arduino --uji-gerak
Dengan --uji-estop: uji E-STOP lalu reset (tanpa gerakan).
  python3 -m tests.test_arduino --uji-estop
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
    uji_gerak = "--uji-gerak" in argv
    uji_estop = "--uji-estop" in argv

    port = config.ARDUINO_PORT
    if not os.path.exists(port):
        print("GAGAL: %s tidak ditemukan. Cek kabel USB Arduino." % port)
        return 1

    ctrl = ArduinoController()
    ctrl.start()
    try:
        if not tunggu(lambda: ctrl.get_status()["connected"], batas=3.0):
            st = ctrl.get_status()
            print("GAGAL: tidak bisa membuka %s: %s"
                  % (port, st.get("last_error")))
            if "Permission" in str(st.get("last_error")):
                print("Petunjuk: tambahkan user ke grup dialout lalu login ulang:")
                print("  sudo usermod -aG dialout $USER")
            return 1

        if not tunggu(lambda: ctrl.get_status()["responsive"], batas=5.0):
            st = ctrl.get_status()
            print("GAGAL: port terbuka tetapi Arduino tidak mengirim status.")
            print("Pastikan sketch robot_controller.ino sudah di-upload.",
                  st.get("last_error"))
            return 1

        st = ctrl.get_status()
        print("Koneksi Arduino: OK - %s @ %d baud" % (st["port"], st["baud"]))
        print("Status awal: pan=%.1f tilt=%.1f estop=%s watchdog=%s"
              % (st["pan"], st["tilt"], st["estop"], st["watchdog"]))

        if not ctrl.ping():
            print("GAGAL: gagal mengantrekan ping")
            return 1
        if not tunggu(lambda: ctrl.get_status().get("last_event") == "ack:pong",
                      batas=2.0):
            print("GAGAL: ping tidak dijawab 'pong'")
            return 1
        print("Ping: OK (pong diterima)")

        if uji_estop:
            ctrl.emergency_stop()
            if not tunggu(lambda: ctrl.get_status()["estop"], batas=2.0):
                print("GAGAL: E-STOP tidak terkonfirmasi")
                return 1
            if ctrl.send_pan_tilt(90, 90):
                print("GAGAL: gerakan masih diterima saat E-STOP")
                return 1
            print("E-STOP: OK (perintah gerak ditolak)")
            ctrl.reset_estop()
            if not tunggu(lambda: not ctrl.get_status()["estop"], batas=2.0):
                print("GAGAL: reset E-STOP tidak terkonfirmasi")
                return 1
            print("Reset E-STOP: OK")

        if uji_gerak:
            if ctrl.get_status()["estop"]:
                print("GAGAL: E-STOP masih aktif, gerakan dibatalkan")
                return 1
            pusat_p, pusat_t = (config.SERVO_PAN_CENTER,
                                config.SERVO_TILT_CENTER)
            langkah = [
                ("tengah", pusat_p, pusat_t),
                ("pan +15", pusat_p + 15, pusat_t),
                ("tengah", pusat_p, pusat_t),
                ("tilt +10", pusat_p, pusat_t + 10),
                ("tengah", pusat_p, pusat_t),
            ]
            for nama, p, t in langkah:
                if ctrl.get_status()["estop"]:
                    print("E-STOP aktif di tengah uji, berhenti.")
                    return 1
                if not ctrl.send_pan_tilt(p, t):
                    print("GAGAL: perintah '%s' ditolak" % nama)
                    return 1
                time.sleep(0.9)
                st = ctrl.get_status()
                print("  %-8s -> pan=%.1f tilt=%.1f (target %d/%d)"
                      % (nama, st["pan"], st["tilt"], p, t))
            print("Uji gerak kecil: OK")

        print("HASIL: OK")
        return 0
    finally:
        ctrl.stop()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
