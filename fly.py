"""Control a DJI Tello from your PC: live keyboard flight or scripted missions.

  python fly.py keys                           # fly with the keyboard
  python fly.py keys --mission missions/square.txt   # ...and press M to run a mission
  python fly.py mission missions/square.txt    # run a mission start to finish
  python fly.py mission missions/square.txt --dry-run   # just check the file
  add --sim to any of these to use sim_tello.py instead of a real drone
"""
import argparse
import os
import queue
import sys
import threading
import time

from tello import Tello, TelloError

DEFAULT_REEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reels", "default.txt")

HELP = """
  T takeoff     G land        ESC EMERGENCY (cuts motors!)   X land + quit
  W/S forward/back   A/D left/right   R/F up/down   Q/E rotate left/right
  I/J/K/L flip fwd/left/back/right    1/2/3 speed slow/medium/fast
  M run mission (if --mission given)  B battery     H this help
  P photo   V start/stop video recording   (camera window must have focus; --video)
  O follow my face on/off   [ / ] follow distance closer/farther   (--video)
    while following, any move key overrides it; G, Esc or X also stop following
  C orbit me: right -> left -> off (keeps circling)   Z one orbit lap to the right
  U spiral shot: 1 lap rising and widening, 1 lap back down and in (U again cancels)
  Y dronie: fly back and up away from you, pause, come back (Y again cancels)
  N showreel: the shots in the reel file, recorded as one video (N again cancels)
"""

# Shown in the camera window when H is pressed.
KEY_LIST = [
    ("T / G", "take off / land"), ("ESC", "EMERGENCY motor cut"), ("X", "land and quit"),
    ("W S A D", "forward back left right"), ("R / F", "up / down"), ("Q / E", "turn left / right"),
    ("1 2 3", "speed"), ("I J K L", "flips"), ("B", "battery (console)"),
    ("M", "run mission"),
    ("O", "follow me on/off"), ("[ / ]", "closer / farther"), ("C", "orbit right/left/off"),
    ("Z", "one orbit lap"), ("U", "spiral"), ("Y", "dronie"), ("N", "showreel"),
    ("P / V", "photo / record"), ("H", "hide this list"),
]
MISSION_KEY_LIST = [("ESC", "EMERGENCY motor cut"), ("G", "stop mission and land"),
                    ("P / V", "photo / record"), ("H", "hide this list")]

MOVE_KEYS = {  # key -> (axis index in rc(lr, fb, ud, yaw), direction)
    "a": (0, -1), "d": (0, 1), "w": (1, 1), "s": (1, -1),
    "r": (2, 1), "f": (2, -1), "q": (3, -1), "e": (3, 1),
}
SPEEDS = {"1": 30, "2": 60, "3": 100}
FLIPS = {"i": "f", "j": "l", "k": "b", "l": "r"}

MISSION_COMMANDS = {
    "takeoff", "land", "up", "down", "left", "right", "forward", "back", "cw", "ccw",
    "flip", "go", "curve", "speed", "stop", "streamon", "streamoff", "battery?", "wait",
}


# ====================================================================== missions
def load_mission(path):
    """Parse a mission file: one SDK command per line, '#' comments, 'wait <seconds>'."""
    steps, problems = [], []
    with open(path, encoding="utf-8") as fh:
        for num, raw in enumerate(fh, 1):
            line = raw.split("#", 1)[0].strip().lower()
            if not line:
                continue
            word = line.split()[0]
            if word not in MISSION_COMMANDS:
                problems.append(f"line {num}: unknown command '{word}'")
            steps.append((num, line))
    if problems:
        raise ValueError("mission file has errors:\n  " + "\n  ".join(problems))
    return steps


def run_mission(drone, steps, abort=lambda: False, log=print):
    log(f"mission: {len(steps)} steps")
    try:
        for num, line in steps:
            if abort():
                log("mission aborted")
                return False
            log(f"  [{num}] {line}")
            if line.startswith("wait"):
                end = time.time() + float(line.split()[1])
                while time.time() < end and not abort():
                    time.sleep(0.1)
                continue
            reply = drone.send(line)
            if reply != "ok":
                log(f"      -> {reply}")
        log("mission complete")
        return True
    except (TelloError, ValueError, IndexError) as exc:
        log(f"mission FAILED: {exc}")
        if drone.flying:
            log("landing for safety...")
            try:
                drone.send("land")
            except TelloError as exc2:
                log(f"land failed: {exc2}")
        return False


# ====================================================================== keyboard
class Keyboard:
    """Reports which keys are held and queues fresh key presses.

    Uses pynput (true key-up/key-down, smooth flight) when installed, otherwise
    falls back to msvcrt on Windows (works, but stops ~0.1-0.5 s after release).
    """

    def __init__(self):
        self.events = queue.Queue()
        self._held = {}           # key -> expiry time (msvcrt) or None (pynput)
        self._lock = threading.Lock()
        try:
            from pynput import keyboard as kb
            self._kb = kb
            self.backend = "pynput"
            kb.Listener(on_press=self._press, on_release=self._release, daemon=True).start()
        except ImportError:
            import msvcrt  # noqa: F401  (Windows only)
            self.backend = "msvcrt"

    # --- pynput callbacks
    def _name(self, key):
        if key == self._kb.Key.esc:
            return "esc"
        return getattr(key, "char", None) and key.char.lower()

    def _press(self, key):
        name = self._name(key)
        if name:
            with self._lock:
                if name not in self._held:
                    self.events.put(name)
                self._held[name] = None

    def _release(self, key):
        name = self._name(key)
        with self._lock:
            self._held.pop(name, None)

    # --- polling
    def feed(self, name):
        """Register a key press that arrives without a key-up event (console, video window)."""
        with self._lock:
            fresh = name not in self._held
            if fresh:
                self.events.put(name)
            # First press must outlast the OS key-repeat delay; repeats are ~30 ms apart.
            self._held[name] = time.time() + (0.55 if fresh else 0.12)

    def poll(self):
        if self.backend != "msvcrt":
            return
        import msvcrt
        now = time.time()
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):          # arrow / function keys: ignore
                msvcrt.getwch()
                continue
            self.feed("esc" if ch == "\x1b" else ch.lower())
        for k, exp in list(self._held.items()):
            if exp is not None and exp < now:
                del self._held[k]

    def held(self):
        with self._lock:
            return set(self._held)


def keyboard_mode(drone, mission_steps=None, video=None, reel_file=DEFAULT_REEL):
    kb = Keyboard()
    if video is not None:
        video.key_list = KEY_LIST
    print(f"keyboard backend: {kb.backend}"
          + ("  (pip install pynput for smoother control)" if kb.backend == "msvcrt" else
             "  (note: pynput reads keys from ALL windows)"))
    print(HELP)

    speed = SPEEDS["2"]
    worker = {"thread": None}
    abort = threading.Event()
    last_rc, last_rc_time, last_status = None, 0.0, 0.0
    last_follow_state = None
    reel = None
    if video is not None and video.tracker is not None:
        from showreel import Showreel
        from titles import add_titles_in_background
        say = lambda m: print("\n" + m)
        reel = Showreel(video, reel_file, log=say, on_complete=lambda path, plan:
                        add_titles_in_background(path, plan["title"], plan["end"], say))

    def battery():
        b = drone.state.get("bat", "")
        return int(b) if b.isdigit() else None

    def busy():
        t = worker["thread"]
        return t is not None and t.is_alive()

    def run_bg(label, fn):
        if busy():
            print(f"\n(busy - '{label}' ignored)")
            return
        def wrap():
            try:
                fn()
            except TelloError as exc:
                print(f"\n{label}: {exc}")
        worker["thread"] = threading.Thread(target=wrap, daemon=True)
        worker["thread"].start()

    quitting = False
    try:
        while True:
            kb.poll()
            if video is not None:
                state = "FLYING" if drone.flying else "landed"
                key = video.update(f"[{state}] speed {speed}  {drone.telemetry_line()}")
                # pynput already sees every key globally; only msvcrt needs the window's keys
                if key and kb.backend == "msvcrt":
                    kb.feed(key)
            while not kb.events.empty():
                key = kb.events.get()
                # any other flight control takes over from a running showreel
                if reel is not None and reel.active and (
                        key in ("esc", "g", "x", "o", "c", "z", "u", "y", "m", "[", "]")
                        or key in FLIPS or key in MOVE_KEYS):
                    reel.cancel(f"'{key}' pressed")
                    if key in ("c", "z", "u", "y", "o"):
                        continue         # that press only cancels
                if key in ("esc", "g", "x") and video is not None:
                    video.follow = False
                if key == "n":
                    if reel is None:
                        print("\nshowreel needs the camera: start with --video")
                    elif reel.active:
                        reel.cancel("'n' pressed")
                    elif not drone.flying:
                        print("\ntake off first (T)")
                    else:
                        reel.start(battery())
                elif key == "o":
                    if video is None or video.tracker is None:
                        print("\nface follow needs the camera: start with --video")
                    elif video.follow:
                        video.follow = False
                        print("\nfollow OFF - hovering")
                    elif not drone.flying:
                        print("\ntake off first (T), then press O to follow")
                    else:
                        video.follow = True
                        print("\nfollow ON - look at the drone; if it can't see you it "
                              "searches after 1.5 s")
                elif key == "y":
                    if video is None or video.tracker is None:
                        print("\ndronie needs the camera: start with --video")
                    elif not drone.flying:
                        print("\ntake off first (T)")
                    elif video.tracker.dronie:
                        video.tracker.set_orbit(0)       # cancels the dronie too
                        print("\ndronie cancelled - coming back to normal follow distance")
                    else:
                        if not video.follow:
                            video.follow = True
                        video.tracker.start_dronie()
                        print("\ndronie: flying back and up, then returning. Press V to record. "
                              "Starts once it has locked onto your face.")
                elif key == "u":
                    if video is None or video.tracker is None:
                        print("\nspiral needs the camera: start with --video")
                    elif not drone.flying:
                        print("\ntake off first (T)")
                    elif video.tracker.spiral:
                        video.tracker.set_orbit(0)
                        print("\nspiral cancelled - easing back to normal follow distance/height")
                    else:
                        if not video.follow:
                            video.follow = True
                        video.tracker.set_orbit(1, spiral=True)
                        print("\nspiral shot: rising and widening for one lap, then back down. "
                              "Press V to record. Starts once it has locked onto your face.")
                elif key in ("c", "z"):
                    if video is None or video.tracker is None:
                        print("\norbit needs the camera: start with --video")
                    elif not drone.flying:
                        print("\ntake off first (T)")
                    else:
                        tr = video.tracker
                        if key == "z":
                            new_dir, laps = 1, 1
                        else:   # cycle: off -> right -> left -> off
                            new_dir, laps = {0: 1, 1: -1, -1: 0}[tr.orbit_dir], 0
                        if new_dir and not video.follow:
                            video.follow = True          # orbit is built on follow
                        tr.set_orbit(new_dir, laps)
                        print("\n" + ("orbit OFF - following" if not new_dir else
                                      f"orbit {'right' if new_dir > 0 else 'left'}"
                                      + (" - one lap" if laps else " (C again to change)")
                                      + "; it waits until it has locked onto your face"))
                elif key in ("[", "]") and video is not None and video.tracker is not None:
                    (video.tracker.closer if key == "[" else video.tracker.farther)()
                    print(f"\nfollow distance: face width {video.tracker.target:.2f} of frame")
                elif key == "esc":
                    abort.set()
                    drone.emergency()
                    print("\n!!! EMERGENCY: motors cut")
                elif key == "t":
                    abort.clear()
                    print("\ntakeoff...")
                    run_bg("takeoff", lambda: drone.send("takeoff"))
                elif key == "g":
                    abort.set()
                    print("\nlanding...")
                    if busy():
                        worker["thread"].join(timeout=30)
                    run_bg("land", lambda: drone.send("land"))
                elif key == "x":
                    quitting = True
                elif key in SPEEDS:
                    speed = SPEEDS[key]
                    print(f"\nspeed {speed}")
                elif key in FLIPS:
                    run_bg("flip", lambda d=FLIPS[key]: drone.send(f"flip {d}"))
                elif key == "b":
                    print(f"\nbattery {drone.battery()}%")
                elif key == "h":
                    if video is not None:
                        video.show_keys = not video.show_keys
                    if video is None or video.show_keys:
                        print(HELP)
                elif key == "m":
                    if not mission_steps:
                        print("\nno mission loaded (use --mission FILE)")
                    else:
                        abort.clear()
                        run_bg("mission", lambda: run_mission(drone, mission_steps, abort.is_set,
                                                              log=lambda m: print("\n" + m)))
            if quitting:
                break

            # Joystick: only while flying and no blocking command is running.
            if video is not None and video.follow and not drone.flying:
                video.follow = False                       # landed / emergency
            if video is not None and video.follow:
                bat = drone.state.get("bat", "")
                if bat.isdigit() and int(bat) < 15:
                    video.follow = False
                    print("\nbattery below 15% - follow OFF, land soon")
            if reel is not None and reel.active and not video.follow:
                reel.cancel("following stopped")
            if drone.flying and not busy():
                rc = [0, 0, 0, 0]
                manual = False
                for k in kb.held():
                    if k in MOVE_KEYS:
                        axis, sign = MOVE_KEYS[k]
                        rc[axis] += sign * speed
                        manual = True
                if video is not None and video.follow:
                    yaw = drone.state.get("yaw")
                    fresh = time.time() - drone.state_time < 1
                    h = drone.state.get("h")
                    follow_rc = video.tracker.follow_step(
                        float(yaw) if fresh and yaw not in (None, "") else None,
                        float(h) if fresh and h not in (None, "") else None)
                    st = video.tracker.follow_state
                    if st != last_follow_state:
                        msg = {"tracking": "follow: locked on",
                               "orbiting": "orbit: circling you",
                               "orbit done": "orbit: lap complete - back to following",
                               "spiral": "spiral: circling you",
                               "spiral done": "spiral: complete - back to following",
                               "dronie": "dronie: flying",
                               "dronie done": "dronie: complete - back to following",
                               "dronie timeout": "dronie: taking too long (is the drone "
                                                 "keeping up?) - returning to normal follow",
                               "lost": "follow: lost you - holding position",
                               "searching": "follow: searching (turning to find you)",
                               "gave up": "follow: not found after a full turn - hovering. "
                                          "Walk into view, or press O twice to search again"}
                        if st in msg:
                            print("\n" + msg[st])
                        last_follow_state = st
                    reel.step(battery())
                    if not manual:      # a held move key always overrides follow/search
                        rc = list(follow_rc)
                else:
                    last_follow_state = None
                now = time.time()
                if rc != last_rc or now - last_rc_time > 0.5:
                    drone.rc(*rc)
                    last_rc, last_rc_time = rc, now

            if time.time() - last_status > 1:
                state = "FLYING" if drone.flying else "landed"
                sys.stdout.write(f"\r[{state}] speed {speed}  {drone.telemetry_line()}   ")
                sys.stdout.flush()
                last_status = time.time()
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        abort.set()
        if drone.flying:
            print("\nlanding before exit...")
            if busy():
                worker["thread"].join(timeout=30)
            try:
                drone.rc(0, 0, 0, 0)
                drone.send("land")
            except TelloError as exc:
                print(f"land failed: {exc}")
        print("\nbye")


# ========================================================================== main
def main():
    ap = argparse.ArgumentParser(description="Control a DJI Tello drone.")
    ap.add_argument("--sim", action="store_true", help="use sim_tello.py on this PC")
    ap.add_argument("--host", default=None, help="drone IP (default 192.168.10.1)")
    ap.add_argument("--video", action="store_true",
                    help="show the live camera window (needs opencv-python)")
    sub = ap.add_subparsers(dest="mode", required=True)
    k = sub.add_parser("keys", help="fly with the keyboard")
    k.add_argument("--mission", help="mission file to run with the M key")
    k.add_argument("--reel", default=DEFAULT_REEL, help="shot list for the N key")
    c = sub.add_parser("check-reel", help="check a showreel file without flying")
    c.add_argument("reel")
    m = sub.add_parser("mission", help="run a mission file")
    m.add_argument("file")
    m.add_argument("--dry-run", action="store_true", help="check the file without flying")
    m.add_argument("--min-battery", type=int, default=25)
    args = ap.parse_args()

    if args.mode in ("keys", "check-reel"):
        from_user = args.mode == "check-reel" or args.reel != DEFAULT_REEL
        if from_user or args.video:          # catch mistakes before connecting
            from showreel import describe, load_reel
            try:
                plan = load_reel(args.reel)
            except (OSError, ValueError) as exc:
                sys.exit(str(exc))
            if args.mode == "check-reel":
                print(f"OK: {describe(plan)}")
                return

    path = getattr(args, "mission", None) or getattr(args, "file", None)
    steps = None
    if path:
        try:
            steps = load_mission(path)
        except (OSError, ValueError) as exc:
            sys.exit(str(exc))
        if args.mode == "mission" and args.dry_run:
            for num, line in steps:
                print(f"  [{num}] {line}")
            print(f"{len(steps)} steps OK")
            return

    host = "127.0.0.1" if args.sim else (args.host or "192.168.10.1")
    drone = Tello(host=host)
    try:
        print(f"connecting to {host}...")
        bat = drone.connect()
        print(f"connected - battery {bat}%")
    except TelloError as exc:
        drone.close()
        sys.exit(f"could not connect: {exc}\n"
                 "Is the PC on the drone's TELLO-xxxx Wi-Fi (or sim_tello.py running)?")

    video = None
    if args.video:
        try:
            from video import VideoWindow
        except ImportError:
            drone.close()
            sys.exit("--video needs OpenCV:  pip install opencv-python")
        video = VideoWindow(drone, sim=args.sim)
        if args.mode == "keys":
            from tracker import FaceTracker, HaarDetector, SimPersonDetector
            video.tracker = FaceTracker(SimPersonDetector() if args.sim else HaarDetector())

    try:
        if args.mode == "keys":
            keyboard_mode(drone, steps, video, args.reel)
        else:
            if bat.isdigit() and int(bat) < args.min_battery:
                sys.exit(f"battery {bat}% is below --min-battery {args.min_battery}%")
            try:
                ok = mission_with_video(drone, steps, video) if video else run_mission(drone, steps)
            except KeyboardInterrupt:
                print("\ninterrupted - landing")
                drone.send("land")
                ok = False
            sys.exit(0 if ok else 1)
    finally:
        if video is not None:
            video.close()
        drone.close()


def mission_with_video(drone, steps, video):
    """Fly the mission on a worker thread while the main thread draws the camera window.
    Esc in the window = emergency stop, G = abort the mission and land."""
    abort = threading.Event()
    result = {}
    t = threading.Thread(target=lambda: result.setdefault(
        "ok", run_mission(drone, steps, abort.is_set)), daemon=True)
    t.start()
    video.key_list = MISSION_KEY_LIST
    while t.is_alive():
        key = video.update()
        if key == "h":
            video.show_keys = not video.show_keys
        if key == "esc":
            abort.set()
            drone.emergency()
            print("!!! EMERGENCY: motors cut")
        elif key == "g":
            abort.set()
            print("abort requested - landing after the current step")
        time.sleep(0.03)
    if abort.is_set() and drone.flying:
        drone.send("land")
    for _ in range(30):              # keep the last frames visible briefly
        video.update()
        time.sleep(0.03)
    return result.get("ok", False)


if __name__ == "__main__":
    main()
