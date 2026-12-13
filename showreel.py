"""One-key showreel: a list of shots from a text file, all in one recording.

Sits on top of tracker.FaceTracker: call step() once per control tick, after
tracker.follow_step(). Cancel with cancel(); the drone then just keeps following.
"""
import time

MIN_BATTERY_START = 40   # % - the reel takes about 2.5 minutes
MIN_BATTERY_RUN = 25     # % - abandon the reel below this
PAUSE_S = 3.0            # steady follow footage before, between and after the shots
LOCK_TIMEOUT = 30.0      # s to lock onto a face at the start

MAX_LAPS, MAX_SECONDS = 5, 60
DIRECTIONS = {"right": 1, "left": -1}


def load_reel(path):
    """Parse a reel file (see reels/default.txt). Raises ValueError listing every bad line."""
    plan = {"title": "", "end": "", "pause": PAUSE_S, "shots": [], "tail": 0.0}
    problems, wait = [], 0.0
    with open(path, encoding="utf-8-sig") as fh:
        for num, raw in enumerate(fh, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            word, _, rest = line.partition(" ")
            word, args = word.lower(), rest.lower().split()
            try:
                if word in ("title", "end"):
                    plan[word] = rest.strip()
                    continue
                if word in ("wait", "pause"):
                    secs = float(args[0])
                    if len(args) != 1 or not 0 <= secs <= MAX_SECONDS:
                        raise ValueError
                    if word == "wait":
                        wait += secs
                    else:
                        plan["pause"] = secs
                    continue
                direction, laps = 1, 1
                if word in ("orbit", "spiral") and args and args[0] in DIRECTIONS:
                    direction = DIRECTIONS[args.pop(0)]
                if word == "orbit" and args:
                    laps = int(args.pop(0))
                if word not in ("dronie", "orbit", "spiral"):
                    problems.append(f"line {num}: unknown command '{word}'")
                    continue
                if args or not 1 <= laps <= MAX_LAPS:
                    raise ValueError
                plan["shots"].append({"name": word, "dir": direction, "laps": laps,
                                      "wait": wait})
                wait = 0.0
            except (ValueError, IndexError):
                problems.append(f"line {num}: can't understand '{line}'")
    plan["tail"] = wait
    if not plan["shots"] and not problems:
        problems.append("no shots listed (dronie, orbit or spiral)")
    if problems:
        raise ValueError(f"{path} has errors:\n  " + "\n  ".join(problems))
    return plan


def describe(plan):
    side = {1: "right", -1: "left"}
    return ", ".join(s["name"] if s["name"] == "dronie" else
                     f"{s['name']} {side[s['dir']]}" + (f" x{s['laps']}" if s["laps"] > 1 else "")
                     for s in plan["shots"])


def _begin(tracker, shot):
    """Start a shot. Returns (follow_state that means finished, time limit in seconds)."""
    if shot["name"] == "dronie":
        tracker.start_dronie()
        return "dronie done", 90
    if shot["name"] == "orbit":
        tracker.set_orbit(shot["dir"], laps=shot["laps"])
        return "orbit done", 120 * shot["laps"]
    tracker.set_orbit(shot["dir"], spiral=True)
    return "spiral done", 220


class Showreel:
    def __init__(self, video, path, log=print, on_complete=None):
        self.path = path                         # reel file, re-read at every start
        self.on_complete = on_complete           # called with (video_path, plan)
        self.video = video
        self.log = log
        self.active = False

    def start(self, battery=None):
        """battery: percent, or None if unknown. Returns True if the reel started."""
        if battery is not None and battery < MIN_BATTERY_START:
            self.log(f"showreel needs at least {MIN_BATTERY_START}% battery (now {battery}%)")
            return False
        try:
            self.plan = load_reel(self.path)
        except (OSError, ValueError) as exc:
            self.log(str(exc))
            return False
        self.video.follow = True
        self.video.tracker.set_orbit(0)          # clear any shot already running
        self.active = True
        self.index = 0
        self.stage = "lock"                      # lock -> (pause -> shot)... -> outro
        self.since = time.time()
        self.waited = 0.0
        self.last = None
        self.our_recording = None
        self.log(f"showreel: {describe(self.plan)} - waiting to lock onto your face...")
        return True

    def cancel(self, reason):
        if not self.active:
            return
        self.active = False
        self.video.tracker.set_orbit(0)          # also cancels a dronie
        self._end_recording()
        self.video.banner = ""
        self.log(f"showreel cancelled: {reason}")

    def step(self, battery=None):
        if not self.active:
            return
        now = time.time()
        dt = 0.0 if self.last is None else min(now - self.last, 0.2)
        self.last = now
        tr = self.video.tracker
        if not self.video.follow:
            return self.cancel("following stopped")
        if battery is not None and battery < MIN_BATTERY_RUN:
            return self.cancel(f"battery below {MIN_BATTERY_RUN}% - land soon")
        if tr.follow_state == "gave up":
            return self.cancel("lost you")

        if self.stage == "lock":
            if tr.follow_state == "tracking":
                if self.video.writer is None:    # leave a recording you started alone
                    self.video.toggle_recording()
                    self.our_recording = self.video.rec_path
                self._go("pause", now)
            elif now - self.since > LOCK_TIMEOUT:
                return self.cancel("could not lock onto a face")
        elif self.stage in ("pause", "outro"):
            if tr.follow_state == "tracking":    # only count steady, locked-on time
                self.waited += dt
            shots = self.plan["shots"]
            extra = self.plan["tail"] if self.stage == "outro" else shots[self.index]["wait"]
            if self.waited >= self.plan["pause"] + extra:
                if self.stage == "outro":
                    self.active = False
                    recording = self.our_recording
                    finished = self._end_recording()
                    self.video.banner = ""
                    self.log("showreel complete")
                    if finished and self.on_complete:
                        self.on_complete(recording, self.plan)
                    return
                self.done_state, self.limit = _begin(tr, shots[self.index])
                self.log(f"showreel: {shots[self.index]['name']} "
                         f"({self.index + 1}/{len(shots)})")
                self._go("shot", now)
        else:
            name = self.plan["shots"][self.index]["name"]
            if tr.follow_state == self.done_state:
                self.index += 1
                self._go("pause" if self.index < len(self.plan["shots"]) else "outro", now)
            elif tr.follow_state == "dronie timeout" or now - self.since > self.limit:
                return self.cancel(f"the {name} took too long")

        shots = self.plan["shots"]
        part = shots[min(self.index, len(shots) - 1)]["name"]
        self.video.banner = ("SHOWREEL  " + {"lock": "locking on", "outro": "finishing"}.get(
            self.stage, f"{self.index + 1}/{len(shots)} {part}"))

    def _go(self, stage, now):
        self.stage, self.since, self.waited = stage, now, 0.0

    def _end_recording(self):
        """Stop the recording if it is still the one we started. Returns True if so."""
        ours = bool(self.our_recording and self.video.writer is not None
                    and self.video.rec_path == self.our_recording)
        if ours:
            self.video.toggle_recording()
        self.our_recording = None
        return ours
