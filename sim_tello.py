"""A fake Tello for testing on this PC. Run it, then: python fly.py --sim keys

Listens for commands on 127.0.0.1:8889 and broadcasts state to 127.0.0.1:8890,
like the real drone. It tracks position/battery and prints what it is doing.
"""
import math
import socket
import sys
import threading
import time

HOST, CMD_PORT, STATE_PORT = "127.0.0.1", 8889, 8890


class SimTello:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((HOST, CMD_PORT))
        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sdk = False
        self.flying = False
        self.x = self.y = self.z = 0.0   # cm; x forward, y left
        self.yaw = 0.0                    # degrees
        self.speed = 50                   # cm/s for move commands
        self.rc = (0, 0, 0, 0)
        self.battery = 100.0
        self.t_flight = 0.0
        self.last_rx = time.time()
        self.busy = False
        self.lock = threading.Lock()
        # A person for face-follow testing: starts 2.5 m in front of the drone and
        # (with --walk) strolls round a 1.5 m circle.
        self.walk = "--walk" in sys.argv
        self.person = [250.0, 0.0, 165.0]   # x, y, face height (cm)
        self.person_t = 0.0

    def log(self, msg):
        print(f"[sim] {msg:<40} pos=({self.x:6.0f},{self.y:6.0f},{self.z:5.0f})cm "
              f"yaw={self.yaw:5.0f}  bat={self.battery:3.0f}%", flush=True)

    # ------------------------------------------------------------ physics
    def physics_loop(self):
        dt = 0.1
        last_print = 0
        while True:
            time.sleep(dt)
            with self.lock:
                if self.walk:
                    self.person_t += dt
                    a = self.person_t * 0.12                 # ~18 cm/s walking pace
                    self.person[0] = 250 + 150 * math.sin(a)
                    self.person[1] = 150 - 150 * math.cos(a)
                if self.flying:
                    lr, fb, ud, yw = self.rc
                    if any(self.rc):
                        h = math.radians(self.yaw)
                        vf, vl = fb * 1.0, -lr * 1.0      # 100 -> 100 cm/s
                        self.x += (vf * math.cos(h) - vl * math.sin(h)) * dt
                        self.y += (vf * math.sin(h) + vl * math.cos(h)) * dt
                        self.z = max(20, self.z + ud * 1.0 * dt)
                        # internal yaw is counter-clockwise; rc yaw > 0 turns clockwise
                        self.yaw = (self.yaw - yw * 1.0 * dt) % 360
                        if time.time() - last_print > 0.5:
                            self.log(f"rc {lr} {fb} {ud} {yw}")
                            last_print = time.time()
                    self.battery = max(0, self.battery - 0.02)
                    self.t_flight += dt
                    if time.time() - self.last_rx > 15:
                        self.flying, self.z = False, 0
                        self.log("no commands for 15s -> auto-land")
                    if self.battery <= 5:
                        self.flying, self.z = False, 0
                        self.log("battery critical -> auto-land")
            state = (f"pitch:0;roll:0;yaw:{int((self.yaw + 180) % 360 - 180)};vgx:0;vgy:0;vgz:0;"
                     f"templ:60;temph:63;tof:{int(self.z) + 10};h:{int(self.z)};"
                     f"bat:{int(self.battery)};baro:0.00;time:{int(self.t_flight)};"
                     f"agx:0.00;agy:0.00;agz:-1000.00;"
                     # sim-only fields, used to draw the simulated camera view
                     f"simx:{self.x:.1f};simy:{self.y:.1f};simz:{self.z:.1f};"
                     f"simyaw:{self.yaw:.1f};px:{self.person[0]:.1f};py:{self.person[1]:.1f};"
                     f"pz:{self.person[2]:.1f};\r\n")
            self.state_sock.sendto(state.encode(), (HOST, STATE_PORT))

    # ----------------------------------------------------------- commands
    def handle(self, cmd, addr):
        reply = self.execute(cmd)
        if reply is not None:
            self.sock.sendto(reply.encode(), addr)

    def move(self, dist, heading_offset=0.0, dz=0.0):
        dur = abs(dist or dz) / self.speed
        time.sleep(min(dur, 5))
        with self.lock:
            h = math.radians(self.yaw + heading_offset)
            self.x += dist * math.cos(h)
            self.y += dist * math.sin(h)
            self.z = max(20, self.z + dz)

    def execute(self, cmd):
        parts = cmd.split()
        if not parts:
            return None
        name, args = parts[0], parts[1:]
        self.last_rx = time.time()

        if name == "command":
            self.sdk = True
            self.log("entered SDK mode")
            return "ok"
        if not self.sdk:
            return None                       # real Tello ignores until "command"
        if name == "rc":
            try:
                self.rc = tuple(int(a) for a in args[:4])
            except ValueError:
                pass
            return None
        if name == "emergency":
            self.flying, self.z, self.rc = False, 0, (0, 0, 0, 0)
            self.log("EMERGENCY - motors cut")
            return "ok"
        if name.endswith("?"):
            return {"battery?": str(int(self.battery)), "speed?": str(self.speed),
                    "height?": f"{int(self.z / 10)}dm", "time?": f"{int(self.t_flight)}s",
                    "sdk?": "30"}.get(name, "ok")
        if name == "streamon" or name == "streamoff":
            return "ok"
        if name == "speed":
            self.speed = int(args[0])
            return "ok"
        if name == "takeoff":
            if self.flying:
                return "error Already flying"
            if self.battery < 10:
                return "error Low battery"
            time.sleep(2)
            self.flying, self.z = True, 80
            self.log("takeoff")
            return "ok"
        if not self.flying:
            return "error Not flying"
        if name == "land":
            time.sleep(2)
            self.flying, self.z, self.rc = False, 0, (0, 0, 0, 0)
            self.log("landed")
            return "ok"
        if name == "stop":
            self.rc = (0, 0, 0, 0)
            return "ok"

        try:
            n = int(args[0]) if args else 0
        except ValueError:
            n = 0
        moves = {"forward": (n, 0), "back": (n, 180), "left": (n, 90), "right": (n, -90)}
        if name in moves:
            if not 20 <= n <= 500:
                return "error Out of range"
            self.move(*moves[name])
        elif name in ("up", "down"):
            if not 20 <= n <= 500:
                return "error Out of range"
            self.move(0, dz=n if name == "up" else -n)
        elif name in ("cw", "ccw"):
            if not 1 <= n <= 360:
                return "error Out of range"
            time.sleep(n / 90)
            with self.lock:
                self.yaw = (self.yaw + (-n if name == "cw" else n)) % 360
        elif name == "flip":
            if self.battery < 50:
                return "error Low battery for flip"
            time.sleep(1.5)
        elif name == "go":
            x, y, z = (int(a) for a in args[:3])
            time.sleep(min(math.dist((0, 0, 0), (x, y, z)) / self.speed, 5))
            with self.lock:
                h = math.radians(self.yaw)
                self.x += x * math.cos(h) - y * math.sin(h)
                self.y += x * math.sin(h) + y * math.cos(h)
                self.z = max(20, self.z + z)
        else:
            return "error Unknown command"
        self.log(cmd)
        return "ok"

    def run(self):
        threading.Thread(target=self.physics_loop, daemon=True).start()
        print(f"Simulated Tello listening on {HOST}:{CMD_PORT} (Ctrl+C to stop)")
        while True:
            data, addr = self.sock.recvfrom(1024)
            cmd = data.decode(errors="replace").strip()
            # handle each command in its own thread so "emergency" works mid-move
            threading.Thread(target=self.handle, args=(cmd, addr), daemon=True).start()


if __name__ == "__main__":
    try:
        SimTello().run()
    except KeyboardInterrupt:
        pass
