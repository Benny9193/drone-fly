"""Live camera window for the Tello (needs: pip install opencv-python).

The Tello sends H.264 video to UDP port 11111 on this PC after "streamon".
OpenCV's FFmpeg backend decodes it on a background thread; the window itself
is drawn from the main thread by calling VideoWindow.update() regularly.

In the window: P = save photo, V = start/stop recording. Other keys are passed
back to the caller so the flight controls keep working while the window has focus.
"""
import math
import os
import threading
import time

os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "fflags;nobuffer|flags;low_delay")
import cv2  # noqa: E402
import numpy as np  # noqa: E402

VIDEO_URL = "udp://0.0.0.0:11111?overrun_nonfatal=1&fifo_size=5000000"
WINDOW = "Tello camera"
SIZE = (960, 720)            # Tello stream resolution
REC_FPS = 20
CAPTURE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "captures")


_silenced = False


def _silence_native_stderr():
    """FFmpeg floods stderr with 'non-existing PPS' / 'decode_slice_header error' lines
    whenever packets drop (normal over Wi-Fi). Point the OS-level stderr at the null
    device, but keep Python's own error output on the real console.
    Set TELLO_VIDEO_DEBUG=1 to see the FFmpeg messages."""
    global _silenced
    if _silenced:
        return
    import sys
    try:
        sys.stderr.flush()
        real = os.dup(2)
        devnull = os.open(os.devnull, os.O_WRONLY)
        os.dup2(devnull, 2)
        os.close(devnull)
        sys.stderr = os.fdopen(real, "w", buffering=1)
        _silenced = True
    except OSError:
        pass


class TelloStream:
    """Decodes the real drone's video stream on a background thread."""

    def __init__(self, url=VIDEO_URL):
        self.url = url
        if not os.environ.get("TELLO_VIDEO_DEBUG"):
            _silence_native_stderr()
        self.frame = None
        self.frame_time = 0.0
        self.status = "waiting for video..."
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self._running:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self.status = "no video yet - retrying"
                time.sleep(1)
                continue
            self.status = "live"
            while self._running:
                ok, frame = cap.read()
                if not ok:
                    self.status = "video lost - reconnecting"
                    break
                self.frame, self.frame_time = frame, time.time()
            cap.release()

    def read(self):
        return self.frame if time.time() - self.frame_time < 2 else None

    def close(self):
        self._running = False


class SimStream:
    """Fake camera for --sim: draws a horizon and compass from the drone's telemetry."""

    status = "simulated camera"

    def __init__(self, drone):
        self.drone = drone

    def read(self):
        w, h = SIZE
        s = self.drone.state
        height = float(s.get("h", 0) or 0)
        yaw = float(s.get("yaw", 0) or 0)
        img = np.zeros((h, w, 3), np.uint8)
        horizon = int(h * 0.5 + min(height, 300) * 0.6)      # higher drone -> lower horizon
        img[:horizon] = (200, 160, 90)                        # sky (BGR)
        img[horizon:] = (60, 110, 60)                         # ground
        # ground grid lines that slide sideways as the drone turns
        for i in range(-20, 21):
            x = int(w / 2 + ((i * 30 - yaw + 180) % 600 - 300) * 3)
            cv2.line(img, (x, horizon), (int(w / 2 + (x - w / 2) * 4), h), (50, 90, 50), 2)
        # compass strip
        for deg in range(0, 360, 15):
            off = (deg - yaw + 540) % 360 - 180
            if abs(off) < 60:
                x = int(w / 2 + off * 6)
                big = deg % 90 == 0
                cv2.line(img, (x, 0), (x, 25 if big else 12), (255, 255, 255), 2)
                if big:
                    cv2.putText(img, "NESW"[deg // 90], (x - 8, 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self._draw_person(img, s)
        cv2.drawMarker(img, (w // 2, h // 2), (0, 0, 255), cv2.MARKER_CROSS, 40, 2)
        if not self.drone.flying:
            cv2.putText(img, "ON THE GROUND", (w // 2 - 130, h // 2 + 80),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        return img

    @staticmethod
    def _draw_person(img, s):
        """Project the simulator's person into this camera view (82.6 deg FOV like a Tello)."""
        try:
            dx = float(s["px"]) - float(s["simx"])
            dy = float(s["py"]) - float(s["simy"])
            dz = float(s["pz"]) - float(s["simz"])
            hd = math.radians(float(s["simyaw"]))
        except (KeyError, ValueError):
            return
        fwd = dx * math.cos(hd) + dy * math.sin(hd)
        left = -dx * math.sin(hd) + dy * math.cos(hd)
        if fwd < 15:
            return                                     # behind the camera / too close
        h, w = img.shape[:2]
        f = (w / 2) / math.tan(math.radians(41.3))
        u = int(w / 2 - f * left / fwd)
        v = int(h / 2 - f * dz / fwd)
        px = lambda cm: max(1, int(f * cm / fwd))
        # body, then head (the colour is what SimPersonDetector looks for), then eyes
        cv2.rectangle(img, (u - px(22), v + px(14)), (u + px(22), v + px(110)), (150, 60, 40), -1)
        cv2.ellipse(img, (u, v), (px(8), px(11)), 0, 0, 360, (140, 180, 230), -1)
        for ex in (-3, 3):
            cv2.circle(img, (u + px(ex), v - px(2)), max(1, px(1)), (40, 40, 40), -1)

    def close(self):
        pass


class VideoWindow:
    def __init__(self, drone, sim=False, log=print):
        self.drone = drone
        self.log = log
        if not sim:
            drone.send("streamon")
        self.stream = SimStream(drone) if sim else TelloStream()
        self.writer = None
        self.rec_path = None
        self.rec_start = 0.0
        self.rec_frames = 0
        self.banner = ""             # extra status line (used by the showreel)
        self.key_list = []           # (key, description) rows, shown when show_keys
        self.show_keys = False
        self.last_frame = None
        self.flash_until = 0.0
        self.tracker = None          # set to a tracker.FaceTracker to run face detection
        self._follow = False         # True while the tracker is steering the drone
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, *SIZE)

    @property
    def follow(self):
        return self._follow

    @follow.setter
    def follow(self, on):
        if on and not self._follow and self.tracker is not None:
            self.tracker.start_follow()
        elif not on and self._follow and self.tracker is not None:
            self.tracker.stop_follow()
        self._follow = bool(on)

    def update(self, status_text=""):
        """Draw one frame. Returns the key pressed in the window ('esc', 'w', ...) or None."""
        frame = self.stream.read()
        if self.tracker is not None:
            self.tracker.blind = frame is None
        if frame is None:
            if self.tracker is not None:
                self.tracker.reset()     # no picture -> never steer on stale data
            frame = np.zeros((SIZE[1], SIZE[0], 3), np.uint8)
            cv2.putText(frame, self.stream.status, (40, SIZE[1] // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (200, 200, 200), 2)
        else:
            new = frame is not self.last_frame
            self.last_frame = frame
            if self.writer is not None:
                self._record(frame)
            if self.tracker is not None and new:
                self.tracker.process(frame)

        view = frame.copy()
        if self.tracker is not None:
            self.tracker.draw(view, self.follow)
        self._overlay(view, status_text)
        cv2.imshow(WINDOW, view)

        code = cv2.waitKeyEx(1)
        if code == -1:
            return None
        if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return None
        code &= 0xFF
        if code == 27:
            return "esc"
        key = chr(code).lower() if 32 <= code < 127 else None
        if key == "p":
            self.photo()
            return None
        if key == "v":
            self.toggle_recording()
            return None
        return key

    def _record(self, frame):
        """Write at REC_FPS by the clock (repeating or skipping frames), so playback
        runs at real speed however fast the main loop is going."""
        due = int((time.time() - self.rec_start) * REC_FPS) + 1 - self.rec_frames
        if due > 0:
            resized = cv2.resize(frame, SIZE)
            for _ in range(min(due, REC_FPS * 2)):
                self.writer.write(resized)
            self.rec_frames += due

    def photo(self):
        if self.last_frame is None:
            self.log("no frame to save yet")
            return
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        path = os.path.join(CAPTURE_DIR, time.strftime("photo_%Y%m%d_%H%M%S.png"))
        cv2.imwrite(path, self.last_frame)
        self.flash_until = time.time() + 0.3
        self.log(f"photo saved: {path}")

    def toggle_recording(self):
        if self.writer is None:
            os.makedirs(CAPTURE_DIR, exist_ok=True)
            self.rec_path = os.path.join(CAPTURE_DIR, time.strftime("video_%Y%m%d_%H%M%S.mp4"))
            self.writer = cv2.VideoWriter(self.rec_path, cv2.VideoWriter_fourcc(*"mp4v"), REC_FPS, SIZE)
            self.rec_start, self.rec_frames = time.time(), 0
            self.log(f"recording -> {self.rec_path}")
        else:
            self.writer.release()
            self.writer = None
            self.log(f"recording saved: {self.rec_path}")

    def _overlay(self, img, status_text):
        h, w = img.shape[:2]
        cv2.rectangle(img, (0, h - 40), (w, h), (0, 0, 0), -1)
        line = status_text or self.drone.telemetry_line()
        cv2.putText(img, line, (10, h - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        bat = self.drone.state.get("bat", "")
        if bat.isdigit() and int(bat) < 20 and int(time.time() * 2) % 2:
            cv2.putText(img, "LOW BATTERY", (w - 230, 40), cv2.FONT_HERSHEY_SIMPLEX,
                        1, (0, 0, 255), 3)
        if self.key_list:
            if self.show_keys:
                self._draw_keys(img)
            else:
                cv2.putText(img, "H = keys", (w - 105, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                cv2.putText(img, "H = keys", (w - 105, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (255, 255, 255), 1)
        if self.banner:
            cv2.putText(img, self.banner, (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5)
            cv2.putText(img, self.banner, (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        if self.writer is not None:
            cv2.circle(img, (25, 25), 10, (0, 0, 255), -1)
            cv2.putText(img, "REC", (42, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        if time.time() < self.flash_until:
            cv2.rectangle(img, (0, 0), (w - 1, h - 1), (255, 255, 255), 12)

    def _draw_keys(self, img):
        """Semi-transparent two-column key list. Only on screen, never in recordings."""
        h, w = img.shape[:2]
        rows = (len(self.key_list) + 1) // 2
        x0, y0, x1 = 20, 130, w - 20
        y1 = min(h - 50, y0 + rows * 34 + 20)
        panel = img[y0:y1, x0:x1]
        panel[:] = (panel * 0.25).astype(panel.dtype)
        for i, (key, text) in enumerate(self.key_list):
            x = x0 + 15 + (i // rows) * (x1 - x0) // 2
            y = y0 + 35 + (i % rows) * 34
            cv2.putText(img, key, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2)
            cv2.putText(img, text, (x + 130, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

    def close(self):
        if self.writer is not None:
            self.toggle_recording()
        self.stream.close()
        try:
            if not isinstance(self.stream, SimStream):
                self.drone.send("streamoff")
        except Exception:
            pass
        cv2.destroyAllWindows()
