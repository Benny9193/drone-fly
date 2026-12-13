"""Minimal DJI Tello SDK client (UDP), standard library only.

Protocol (Tello SDK 2.0):
  * text commands to <drone>:8889, the drone answers "ok" / "error ..." / a value
  * state broadcast to <this PC>:8890, e.g. "pitch:0;roll:0;...;bat:87;h:0;..."
  * "rc a b c d" (-100..100) is fire-and-forget joystick control
  * the drone lands by itself if it hears nothing for ~15 s
"""
import socket
import threading
import time

TELLO_IP = "192.168.10.1"
CMD_PORT = 8889
STATE_PORT = 8890

# Commands whose reply only arrives once the manoeuvre is finished.
_SLOW = ("takeoff", "land", "up", "down", "left", "right", "forward", "back",
         "cw", "ccw", "flip", "go", "curve")


class TelloError(RuntimeError):
    pass


class Tello:
    def __init__(self, host=TELLO_IP, cmd_port=CMD_PORT, state_port=STATE_PORT, log=print):
        self.addr = (host, cmd_port)
        self.log = log
        self.state = {}
        self.state_time = 0.0
        self.flying = False

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("", 0))
        self._lock = threading.Lock()
        self._busy = False
        self._last_tx = time.time()
        self._running = True

        self._state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._state_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._state_sock.bind(("", state_port))
        self._state_sock.settimeout(1.0)

        threading.Thread(target=self._state_loop, daemon=True).start()
        threading.Thread(target=self._keepalive_loop, daemon=True).start()

    # ------------------------------------------------------------------ core
    def send(self, cmd, timeout=None, retries=None):
        """Send a command and wait for the reply. Raises TelloError on error/timeout."""
        slow = cmd.split()[0] in _SLOW
        timeout = timeout or (25.0 if slow else 7.0)
        # Never retry a movement: a lost reply would make the drone move twice.
        retries = retries if retries is not None else (0 if slow else 2)

        with self._lock:
            self._busy = True
            try:
                for attempt in range(retries + 1):
                    self._drain()
                    self._sock.sendto(cmd.encode(), self.addr)
                    self._last_tx = time.time()
                    self._sock.settimeout(timeout)
                    try:
                        data, _ = self._sock.recvfrom(1024)
                    except socket.timeout:
                        if attempt < retries:
                            continue
                        raise TelloError(f"no reply to '{cmd}' after {timeout:.0f}s")
                    reply = data.decode(errors="replace").strip()
                    if reply.lower().startswith("error"):
                        raise TelloError(f"'{cmd}' -> {reply}")
                    if cmd == "takeoff":
                        self.flying = True
                    elif cmd in ("land", "emergency"):
                        self.flying = False
                    return reply
            finally:
                self._busy = False

    def rc(self, lr, fb, ud, yaw):
        """Joystick: left/right, forward/back, up/down, yaw, each -100..100. No reply."""
        clamp = lambda v: max(-100, min(100, int(v)))
        msg = f"rc {clamp(lr)} {clamp(fb)} {clamp(ud)} {clamp(yaw)}"
        self._sock.sendto(msg.encode(), self.addr)
        self._last_tx = time.time()

    def emergency(self):
        """Cut the motors immediately (drone will fall). Bypasses the command lock."""
        for _ in range(3):
            self._sock.sendto(b"emergency", self.addr)
        self.flying = False

    def connect(self):
        self.send("command")          # enter SDK mode
        return self.send("battery?")

    def close(self):
        self._running = False
        self._sock.close()
        self._state_sock.close()

    # --------------------------------------------------------------- helpers
    def battery(self):
        return self.state.get("bat", "?")

    def telemetry_line(self):
        if time.time() - self.state_time > 3:
            return "telemetry: (no state data)"
        s = self.state
        return (f"bat {s.get('bat','?')}%  h {s.get('h','?')}cm  tof {s.get('tof','?')}cm  "
                f"yaw {s.get('yaw','?')}  temp {s.get('templ','?')}-{s.get('temph','?')}C  "
                f"t {s.get('time','?')}s")

    def _drain(self):
        self._sock.setblocking(False)
        try:
            while True:
                self._sock.recvfrom(1024)
        except (BlockingIOError, OSError):
            pass
        finally:
            self._sock.setblocking(True)

    def _state_loop(self):
        while self._running:
            try:
                data, _ = self._state_sock.recvfrom(1024)
            except (socket.timeout, OSError):
                continue
            parsed = {}
            for field in data.decode(errors="replace").strip().strip(";").split(";"):
                if ":" in field:
                    k, v = field.split(":", 1)
                    parsed[k] = v
            self.state = parsed
            self.state_time = time.time()

    def _keepalive_loop(self):
        # Stop the drone auto-landing when nothing has been sent for a while.
        while self._running:
            time.sleep(1)
            if self.flying and not self._busy and time.time() - self._last_tx > 8:
                try:
                    self.rc(0, 0, 0, 0)
                except OSError:
                    pass
