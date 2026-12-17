"""
Uji logika ArduinoController tanpa hardware (SINTETIS, memakai pseudo-terminal).

Mensimulasikan Arduino di sisi lain pty: membalas status JSON, menerima
perintah, dan memeriksa validasi sudut, emergency stop, serta reset.

Jalankan: python3 -m tests.test_arduino_sim
"""

import json
import os
import pty
import select
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from control import ArduinoController


class ArduinoPalsu(threading.Thread):
    """Simulator sederhana Arduino di ujung pseudo-terminal."""

    def __init__(self, fd_baca_tulis):
        super(ArduinoPalsu, self).__init__(daemon=True)
        self.fd = fd_baca_tulis
        self.berhenti = threading.Event()
        self.diterima = []
        self.pan = config.SERVO_PAN_CENTER
        self.tilt = config.SERVO_TILT_CENTER
        self.estop = False

    def kirim(self, obj):
        data = (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")
        os.write(self.fd, data)

    def run(self):
        buffer = b""
        self.kirim({"event": "ready", "baud": 115200})
        self.kirim({"status": "ok", "pan": self.pan, "tilt": self.tilt,
                    "estop": 0, "watchdog": 0})
        terakhir_status = time.monotonic()
        while not self.berhenti.is_set():
            r, _, _ = select.select([self.fd], [], [], 0.05)
            if r:
                try:
                    data = os.read(self.fd, 256)
                except OSError:
                    break
                buffer += data
                while b"\n" in buffer:
                    baris, buffer = buffer.split(b"\n", 1)
                    self._proses(baris.decode("utf-8", errors="ignore").strip())
            if time.monotonic() - terakhir_status > 0.3:
                terakhir_status = time.monotonic()
                self.kirim({"status": "ok", "pan": self.pan, "tilt": self.tilt,
                            "estop": 1 if self.estop else 0, "watchdog": 0})

    def _proses(self, teks):
        if not teks:
            return
        try:
            msg = json.loads(teks)
        except Exception:
            return
        self.diterima.append(msg)
        cmd = msg.get("cmd")
        if cmd == "ping":
            self.kirim({"ack": "pong"})
        elif cmd == "hold":
            self.kirim({"ack": "hold"})
        elif cmd == "pan_tilt":
            if self.estop:
                self.kirim({"event": "error", "msg": "estop aktif"})
                return
            self.pan = float(msg["pan"])
            self.tilt = float(msg["tilt"])
            self.kirim({"ack": "pan_tilt"})
        elif cmd == "estop":
            self.estop = True
            self.kirim({"ack": "estop"})
            self.kirim({"status": "ok", "pan": self.pan, "tilt": self.tilt,
                        "estop": 1, "watchdog": 0})
        elif cmd == "reset":
            self.estop = False
            self.kirim({"ack": "reset"})
            self.kirim({"status": "ok", "pan": self.pan, "tilt": self.tilt,
                        "estop": 0, "watchdog": 0})


def tunggu(kondisi, batas=3.0):
    akhir = time.monotonic() + batas
    while time.monotonic() < akhir:
        if kondisi():
            return True
        time.sleep(0.02)
    return False


def main():
    master, slave = pty.openpty()
    nama_slave = os.ttyname(slave)
    palsu = ArduinoPalsu(master)
    palsu.start()

    ctrl = ArduinoController(port=nama_slave, baud=115200)
    ctrl.start()
    try:
        if not tunggu(lambda: ctrl.get_status()["responsive"]):
            print("GAGAL: controller tidak menerima status dari Arduino palsu")
            return 1
        print("Koneksi & status: OK -", ctrl.get_status()["port"])

        # Validasi data tidak valid
        if ctrl.send_pan_tilt(float("nan"), 90):
            print("GAGAL: NaN seharusnya ditolak")
            return 1
        if ctrl.send_pan_tilt("abc", 90):
            print("GAGAL: string seharusnya ditolak")
            return 1
        print("Validasi NaN/string: OK (ditolak)")

        # Clamp batas sudut servo
        if not ctrl.send_pan_tilt(500.0, -500.0):
            print("GAGAL: perintah clamp gagal masuk antrean")
            return 1
        if not tunggu(lambda: any(m.get("cmd") == "pan_tilt" for m in palsu.diterima)):
            print("GAGAL: perintah pan_tilt tidak terkirim")
            return 1
        terakhir = [m for m in palsu.diterima if m.get("cmd") == "pan_tilt"][-1]
        if not (config.SERVO_PAN_MIN <= terakhir["pan"] <= config.SERVO_PAN_MAX):
            print("GAGAL: pan tidak di-clamp:", terakhir)
            return 1
        if not (config.SERVO_TILT_MIN <= terakhir["tilt"] <= config.SERVO_TILT_MAX):
            print("GAGAL: tilt tidak di-clamp:", terakhir)
            return 1
        print("Clamp sudut servo: OK (pan=%.1f tilt=%.1f)"
              % (terakhir["pan"], terakhir["tilt"]))

        # Emergency stop
        if not ctrl.emergency_stop():
            print("GAGAL: emergency_stop tidak mengembalikan True")
            return 1
        if not tunggu(lambda: any(m.get("cmd") == "estop" for m in palsu.diterima)):
            print("GAGAL: perintah estop tidak terkirim")
            return 1
        if ctrl.send_pan_tilt(90, 90):
            print("GAGAL: gerakan masih diterima saat E-STOP")
            return 1
        if not tunggu(lambda: ctrl.get_status()["estop"]):
            print("GAGAL: status estop tidak tercermin")
            return 1
        print("Emergency stop: OK (gerakan terkunci)")

        # Reset estop
        if not ctrl.reset_estop():
            print("GAGAL: reset_estop gagal")
            return 1
        if not tunggu(lambda: not ctrl.get_status()["estop"]):
            print("GAGAL: status estop tidak lepas")
            return 1
        if not ctrl.send_pan_tilt(90, 90):
            print("GAGAL: gerakan tidak diterima setelah reset estop")
            return 1
        print("Reset E-STOP: OK (gerakan kembali diizinkan)")
        print("HASIL: OK (logika ArduinoController tervalidasi di simulator)")
        return 0
    finally:
        ctrl.stop()
        palsu.berhenti.set()
        palsu.join(timeout=1.0)
        try:
            os.close(master)
            os.close(slave)
        except OSError:
            pass


if __name__ == "__main__":
    sys.exit(main())
