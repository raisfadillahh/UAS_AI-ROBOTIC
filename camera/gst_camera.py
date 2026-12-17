"""
Penangkapan kamera CSI IMX219 di Jetson Nano melalui GStreamer.

OpenCV 3.2.0 hasil apt di Jetson ini dibuild TANPA dukungan GStreamer,
sehingga cv2.VideoCapture tidak dapat memakai nvarguscamerasrc. Modul ini
menggunakan PyGObject (gi) + appsink untuk mengambil frame BGR mentah lalu
mengubahnya menjadi array numpy yang siap dipakai OpenCV.

Setiap kamera berjalan di thread sendiri agar kedua kamera dapat bekerja
bersamaan tanpa saling menunggu.
"""

import threading
import time

import numpy as np

_GST_LOCK = threading.Lock()
_GST_READY = False

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    _HAS_GST = True
except Exception:  # pragma: no cover - tergantung lingkungan Jetson
    Gst = None
    _HAS_GST = False


def gstreamer_tersedia():
    """True bila PyGObject + GStreamer dapat digunakan."""
    return _HAS_GST


def _pastikan_gst():
    global _GST_READY
    with _GST_LOCK:
        if not _GST_READY:
            Gst.init(None)
            _GST_READY = True


def _flip_frame(frame, mode):
    if frame is None:
        return frame
    if mode == "horizontal":
        return np.ascontiguousarray(frame[:, ::-1, :])
    if mode == "vertical":
        return np.ascontiguousarray(frame[::-1, :, :])
    if mode in ("rotate180", "both"):
        return np.ascontiguousarray(frame[::-1, ::-1, :])
    if mode in ("rotate180_mirror", "mirror"):
        return np.ascontiguousarray(frame[::-1, :, :])
    return frame


class GstCamera:
    """
    Kamera CSI via nvarguscamerasrc -> nvvidconv (scale hardware) -> appsink.

    Sensor membaca mode tertentu (mis. mode 2: 1920x1080@30), lalu nvvidconv
    menskalakan langsung ke resolusi keluaran (mis. 480x270) agar beban
    videoconvert di CPU kecil.
    """

    def __init__(self, sensor_id, out_w, out_h, fps=30, flip="none",
                 sensor_mode=2, src_w=1920, src_h=1080, on_frame=None):
        if not _HAS_GST:
            raise RuntimeError("PyGObject/GStreamer tidak tersedia di sistem")
        _pastikan_gst()
        self.sensor_id = int(sensor_id)
        self.width = int(out_w)
        self.height = int(out_h)
        self.flip = flip
        self._on_frame = on_frame
        self._release_lock = threading.Lock()
        self._released = False
        self._opened = False

        # Mode callback (emit-signals) dipakai CameraThread: sampling terjadi
        # di thread streaming GStreamer tanpa thread Python yang memblokir
        # pull-sample (menghindari kontensi GIL).
        mode_sinyal = "true" if on_frame is not None else "false"
        pipeline_str = (
            "nvarguscamerasrc sensor-id=%d sensor-mode=%d ! "
            "video/x-raw(memory:NVMM),width=%d,height=%d,"
            "framerate=%d/1,format=NV12 ! "
            "nvvidconv ! video/x-raw,width=%d,height=%d,format=BGRx ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink max-buffers=1 drop=true sync=false "
            "emit-signals=%s"
            % (
                self.sensor_id, int(sensor_mode),
                int(src_w), int(src_h), int(fps),
                self.width, self.height, mode_sinyal,
            )
        )
        self.pipeline = Gst.parse_launch(pipeline_str)
        if self.pipeline is None:
            raise RuntimeError("Gagal membuat pipeline GStreamer")
        self.sink = self.pipeline.get_by_name("sink")
        if self.sink is None:
            self.pipeline.set_state(Gst.State.NULL)
            raise RuntimeError("appsink tidak ditemukan pada pipeline")

        if on_frame is not None:
            self.sink.connect("new-sample", self._on_new_sample)

        ret = self.pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            self.pipeline.set_state(Gst.State.NULL)
            raise RuntimeError(
                "Gagal memulai kamera sensor-id=%d (periksa koneksi CSI)"
                % self.sensor_id
            )
        self._opened = True

    def is_opened(self):
        return self._opened

    def _sample_ke_frame(self, sample):
        buf = sample.get_buffer()
        caps = sample.get_caps()
        structure = caps.get_structure(0)
        w = structure.get_value("width")
        h = structure.get_value("height")
        ok, map_info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return None
        try:
            frame = np.ndarray(
                (h, w, 3), buffer=map_info.data, dtype=np.uint8
            ).copy()
        finally:
            buf.unmap(map_info)
        return _flip_frame(frame, self.flip)

    def _on_new_sample(self, sink):
        try:
            sample = sink.emit("pull-sample")
            if sample is not None:
                frame = self._sample_ke_frame(sample)
                if frame is not None and self._on_frame is not None:
                    self._on_frame(frame)
        except Exception:
            pass
        return Gst.FlowReturn.OK

    def read(self):
        """Ambil satu frame BGR. Mengembalikan None bila kamera dihentikan."""
        if not self._opened:
            return None
        sample = self.sink.emit("pull-sample")
        if sample is None:
            return None
        return self._sample_ke_frame(sample)

    def release(self):
        with self._release_lock:
            if self._released:
                return
            self._released = True
            self._opened = False
            if self.pipeline is not None:
                try:
                    self.pipeline.set_state(Gst.State.NULL)
                except Exception:
                    pass


class CameraThread(threading.Thread):
    """
    Thread penangkap frame untuk satu kamera.

    Menyimpan frame terbaru, nomor urut, timestamp, dan FPS terukur.
    Pembaca (worker stereo / GUI) cukup mengambil frame terbaru dengan
    get_latest() tanpa memblokir thread kamera.
    """

    def __init__(self, nama, sensor_id, width, height, fps=30, flip="none",
                 sensor_mode=2, src_w=1920, src_h=1080):
        super(CameraThread, self).__init__(name=nama, daemon=True)
        self.nama = nama
        self.sensor_id = int(sensor_id)
        self.width = int(width)
        self.height = int(height)
        self.fps_target = int(fps)
        self.flip = flip
        self.sensor_mode = int(sensor_mode)
        self.src_w = int(src_w)
        self.src_h = int(src_h)

        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._frame = None
        self._seq = 0
        self._timestamp = 0.0
        self._fps = 0.0
        self._jumlah_frame = 0
        self._waktu_fps = 0.0
        self._status = "Berhenti"
        self._error = ""
        self._camera = None

    def _set_status(self, status, error=""):
        with self._lock:
            self._status = status
            self._error = error

    def _terima_frame(self, frame):
        """Callback dari thread streaming GStreamer (harus cepat)."""
        sekarang = time.monotonic()
        with self._lock:
            self._frame = frame
            self._seq += 1
            self._timestamp = sekarang
            self._jumlah_frame += 1
            if self._waktu_fps == 0.0:
                self._waktu_fps = sekarang
            elif sekarang - self._waktu_fps >= 0.5:
                self._fps = self._jumlah_frame / (sekarang - self._waktu_fps)
                self._jumlah_frame = 0
                self._waktu_fps = sekarang

    def run(self):
        try:
            self._camera = GstCamera(
                self.sensor_id, self.width, self.height,
                self.fps_target, self.flip,
                sensor_mode=self.sensor_mode,
                src_w=self.src_w, src_h=self.src_h,
                on_frame=self._terima_frame,
            )
        except Exception as exc:
            self._set_status("Error", str(exc))
            return

        self._set_status("Aktif")
        try:
            # Frame datang lewat callback GStreamer; thread ini hanya
            # menunggu sampai diminta berhenti.
            while not self._stop_event.is_set():
                self._stop_event.wait(0.1)
        except Exception as exc:
            if not self._stop_event.is_set():
                self._set_status("Error", str(exc))
        finally:
            if self._camera is not None:
                self._camera.release()
                self._camera = None
            if self._status != "Error":
                self._set_status("Berhenti")

    def stop(self):
        self._stop_event.set()
        cam = self._camera
        if cam is not None:
            # Set pipeline ke NULL agar pull-sample yang sedang menunggu
            # langsung kembali None dan thread bisa berhenti.
            try:
                cam.release()
            except Exception:
                pass

    def get_latest(self):
        """Kembalikan (frame, seq, timestamp). Frame bisa None."""
        with self._lock:
            return self._frame, self._seq, self._timestamp

    def get_fps(self):
        with self._lock:
            return self._fps

    def get_status(self):
        with self._lock:
            return self._status, self._error

    def is_aktif(self):
        with self._lock:
            return self._status == "Aktif"
