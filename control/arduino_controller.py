"""
Komunikasi Jetson Nano <-> Arduino Uno melalui USB Serial (pyserial).

Format pesan: JSON satu baris, baud 115200.

Fitur keamanan:
  - Validasi data (angka finite) dan batas sudut servo (clamp ke batas aman).
  - Emergency stop terkunci sampai reset (tetap diingat walau serial putus,
    dan dikirim ulang otomatis saat tersambung kembali).
  - Watchdog sisi Jetson: status terputus bila Arduino tidak mengirim status
    dalam ARDUINO_STATUS_TIMEOUT detik.
  - Reconnect otomatis berkala saat kabel dicabut / port error.
  - Antrean keluar agar pemanggil (GUI/worker) tidak pernah terblokir oleh I/O.
"""

import json
import math
import queue
import threading
import time

try:
    import serial
    _HAS_SERIAL = True
except Exception:  # pragma: no cover
    serial = None
    _HAS_SERIAL = False

import config


class ArduinoController(object):
    def __init__(
        self,
        port=None,
        baud=None,
        pan_min=None,
        pan_max=None,
        tilt_min=None,
        tilt_max=None,
    ):
        self.port = port or config.ARDUINO_PORT
        self.baud = int(baud or config.ARDUINO_BAUD)
        self.pan_min = float(pan_min if pan_min is not None else config.SERVO_PAN_MIN)
        self.pan_max = float(pan_max if pan_max is not None else config.SERVO_PAN_MAX)
        self.tilt_min = float(tilt_min if tilt_min is not None else config.SERVO_TILT_MIN)
        self.tilt_max = float(tilt_max if tilt_max is not None else config.SERVO_TILT_MAX)

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread = None
        self._serial = None
        self._out_queue = queue.Queue(maxsize=100)

        self._connected = False       # port serial terbuka
        self._responsive = False      # ada status dari Arduino dalam batas waktu
        self._estop = False           # kunci emergency stop
        self._watchdog = False        # flag watchdog dari Arduino
        self._laser_on = False        # status laser KY-008
        self._arduino_pan = float(config.SERVO_PAN_CENTER)
        self._arduino_tilt = float(config.SERVO_TILT_CENTER)
        self._last_rx_time = 0.0
        self._last_error = ""
        self._last_event = ""
        self._last_command_time = 0.0

    # ------------------------------------------------------------------ publik
    def start(self):
        if not _HAS_SERIAL:
            with self._lock:
                self._last_error = "pyserial belum terpasang"
            return False
        if self._thread is not None and self._thread.is_alive():
            return True
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._loop_io, name="arduino-io", daemon=True
        )
        self._thread.start()
        return True

    def stop(self):
        self._stop_event.set()
        self._tutup_port()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def send_pan_tilt(self, pan, tilt):
        """
        Validasi + kirim perintah gerak. True bila perintah masuk antrean.
        Sudut bukan angka / tak hingga ditolak; di luar batas di-clamp.
        """
        try:
            pan = float(pan)
            tilt = float(tilt)
        except (TypeError, ValueError):
            with self._lock:
                self._last_error = "pan/tilt bukan angka"
            return False
        if not (math.isfinite(pan) and math.isfinite(tilt)):
            with self._lock:
                self._last_error = "pan/tilt tidak hingga (NaN/Inf)"
            return False

        pan = max(self.pan_min, min(self.pan_max, pan))
        tilt = max(self.tilt_min, min(self.tilt_max, tilt))

        with self._lock:
            if self._estop:
                return False
            if not self._connected:
                return False
        return self._masukkan_antrean({"cmd": "pan_tilt", "pan": round(pan, 1),
                                       "tilt": round(tilt, 1)})

    def kirim_hold(self):
        with self._lock:
            if not self._connected:
                return False
        return self._masukkan_antrean({"cmd": "hold"})

    def ping(self):
        with self._lock:
            if not self._connected:
                return False
        return self._masukkan_antrean({"cmd": "ping"})

    def center(self):
        with self._lock:
            if self._estop or not self._connected:
                return False
        return self._masukkan_antrean({"cmd": "center"})

    def set_laser(self, aktif):
        """Nyalakan/matikan laser KY-008. Ditolak saat E-STOP / belum terhubung."""
        with self._lock:
            if self._estop or not self._connected:
                return False
            self._laser_on = bool(aktif)
        return self._masukkan_antrean(
            {"cmd": "laser", "on": 1 if aktif else 0}
        )

    def emergency_stop(self):
        """Kunci E-STOP secara lokal dan kirim segera ke Arduino (prioritas)."""
        with self._lock:
            self._estop = True
            self._laser_on = False
        # Buang antrean lama supaya perintah estop tidak tertunda perintah gerak
        while True:
            try:
                self._out_queue.get_nowait()
            except queue.Empty:
                break
        if self._connected:
            return self._masukkan_antrean({"cmd": "estop"}, paksa=True)
        return True  # tetap terkunci; dikirim ulang saat tersambung

    def reset_estop(self):
        """Lepas kunci estop. Mengembalikan True bila perintah reset terkirim."""
        with self._lock:
            if not self._connected:
                self._last_error = "Tidak terhubung, reset estop belum terkirim"
                return False
        ok = self._masukkan_antrean({"cmd": "reset"})
        if ok:
            with self._lock:
                self._estop = False
        return ok

    def is_estop(self):
        with self._lock:
            return self._estop

    def get_status(self):
        with self._lock:
            sekarang = time.monotonic()
            umur = (sekarang - self._last_rx_time) if self._last_rx_time > 0 else None
            responsif = (
                self._connected
                and umur is not None
                and umur <= float(config.ARDUINO_STATUS_TIMEOUT)
            )
            return {
                "connected": bool(self._connected),
                "responsive": bool(responsif),
                "port": self.port,
                "baud": self.baud,
                "estop": bool(self._estop),
                "watchdog": bool(self._watchdog),
                "laser": bool(self._laser_on),
                "pan": float(self._arduino_pan),
                "tilt": float(self._arduino_tilt),
                "last_error": self._last_error,
                "last_event": self._last_event,
                "rx_age": umur,
            }

    # ------------------------------------------------------------------ internal
    def _masukkan_antrean(self, pesan, paksa=False):
        data = (json.dumps(pesan, separators=(",", ":")) + "\n").encode("utf-8")
        try:
            self._out_queue.put_nowait(data)
            return True
        except queue.Full:
            if paksa:
                try:
                    self._out_queue.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._out_queue.put_nowait(data)
                    return True
                except queue.Full:
                    return False
            # Buang satu perintah lama lalu coba lagi
            try:
                self._out_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._out_queue.put_nowait(data)
                return True
            except queue.Full:
                return False

    def _tutup_port(self):
        with self._lock:
            port_obj = self._serial
            self._serial = None
            self._connected = False
            self._responsive = False
            self._laser_on = False
        if port_obj is not None:
            try:
                port_obj.close()
            except Exception:
                pass

    def _buka_port(self):
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                timeout=float(config.ARDUINO_SERIAL_TIMEOUT),
                write_timeout=0.2,
            )
        except Exception as exc:
            with self._lock:
                self._connected = False
                self._responsive = False
                self._last_error = "Gagal membuka %s: %s" % (self.port, exc)
            return False

        # Arduino Uno reset saat port dibuka; tunggu bootloader selesai agar
        # perintah awal tidak hilang.
        self._tidur_terpotong(1.0)
        if self._stop_event.is_set():
            try:
                ser.close()
            except Exception:
                pass
            return False

        with self._lock:
            self._serial = ser
            self._connected = True
            self._responsive = False
            self._last_rx_time = 0.0
            self._last_error = ""
            perlu_estop = self._estop

        if perlu_estop:
            self._masukkan_antrean({"cmd": "estop"}, paksa=True)
        return True

    def _loop_io(self):
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._serial
                connected = self._connected

            if not connected or ser is None:
                if not self._buka_port():
                    self._tidur_terpotong(float(config.ARDUINO_RECONNECT_INTERVAL))
                    continue
                with self._lock:
                    ser = self._serial

            # 1) Kirim satu perintah dari antrean (bila ada)
            try:
                data = self._out_queue.get_nowait()
                try:
                    ser.write(data)
                    ser.flush()
                    with self._lock:
                        self._last_command_time = time.monotonic()
                except Exception as exc:
                    with self._lock:
                        self._last_error = "Gagal menulis serial: %s" % exc
                    self._tutup_port()
                    self._tidur_terpotong(0.5)
                    continue
            except queue.Empty:
                pass

            # 2) Baca balasan/status dari Arduino
            try:
                baris = ser.readline()
            except Exception as exc:
                with self._lock:
                    self._last_error = "Serial terputus: %s" % exc
                self._tutup_port()
                self._tidur_terpotong(0.5)
                continue

            if baris:
                self._proses_baris(baris)

            with self._lock:
                umur = (
                    time.monotonic() - self._last_rx_time
                    if self._last_rx_time > 0 else None
                )
                if umur is not None and umur > float(config.ARDUINO_STATUS_TIMEOUT):
                    self._responsive = False

    def _proses_baris(self, baris):
        try:
            teks = baris.decode("utf-8", errors="ignore").strip()
        except Exception:
            return
        if not teks or not teks.startswith("{"):
            return
        try:
            pesan = json.loads(teks)
        except Exception:
            with self._lock:
                self._last_error = "JSON dari Arduino tidak valid"
            return
        if not isinstance(pesan, dict):
            return

        sekarang = time.monotonic()
        with self._lock:
            self._last_rx_time = sekarang
            self._responsive = True
            if pesan.get("status") == "ok":
                for kunci, attr in (("pan", "_arduino_pan"), ("tilt", "_arduino_tilt")):
                    nilai = pesan.get(kunci)
                    if isinstance(nilai, (int, float)) and math.isfinite(nilai):
                        setattr(self, attr, float(nilai))
                if "estop" in pesan:
                    status_estop = bool(pesan.get("estop"))
                    # Sinkronkan: bila Arduino masih estop, kunci lokal aktif.
                    if status_estop:
                        self._estop = True
                if "watchdog" in pesan:
                    self._watchdog = bool(pesan.get("watchdog"))
                if "laser" in pesan:
                    self._laser_on = bool(pesan.get("laser"))
                self._last_error = ""
            elif "ack" in pesan:
                self._last_event = "ack:%s" % pesan.get("ack")
            elif "event" in pesan:
                self._last_event = "%s" % pesan.get("event")
                if pesan.get("event") == "error":
                    self._last_error = str(pesan.get("msg", "error Arduino"))

    def _tidur_terpotong(self, durasi):
        akhir = time.monotonic() + durasi
        while not self._stop_event.is_set() and time.monotonic() < akhir:
            time.sleep(0.05)
