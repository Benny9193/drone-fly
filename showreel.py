"""One-key showreel: dronie, one orbit lap, spiral - all in one recording.

Sits on top of tracker.FaceTracker: call step() once per control tick, after
tracker.follow_step(). Cancel with cancel(); the drone then just keeps following.
"""
import time

MIN_BATTERY_START = 40   # % - the reel takes about 2.5 minutes
MIN_BATTERY_RUN = 25     # % - abandon the reel below this
PAUSE_S = 3.0            # steady follow footage before, between and after the shots
LOCK_TIMEOUT = 30.0      # s to lock onto a face at the start

# name, how to start it, follow_state that means it finished, max seconds
SHOTS = (
    ("dronie", lambda t: t.start_dronie(), "dronie done", 90),
    ("orbit", lambda t: t.set_orbit(1, laps=1), "orbit done", 120),
    ("spiral", lambda t: t.set_orbit(1, spiral=True), "spiral done", 220),
)


class Showreel:
    def __init__(self, video, log=print):
        self.video = video
        self.log = log
        self.active = False

    def start(self, battery=None):
        """battery: percent, or None if unknown. Returns True if the reel started."""
        if battery is not None and battery < MIN_BATTERY_START:
            self.log(f"showreel needs at least {MIN_BATTERY_START}% battery (now {battery}%)")
            return False
        self.video.follow = True
        self.video.tracker.set_orbit(0)          # clear any shot already running
        self.active = True
        self.index = 0
        self.stage = "lock"                      # lock -> (pause -> shot) x3 -> outro
        self.since = time.time()
        self.waited = 0.0
        self.last = None
        self.our_recording = None
        self.log("showreel: waiting to lock onto your face...")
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
            if self.waited >= PAUSE_S:
                if self.stage == "outro":
                    self.active = False
                    self._end_recording()
                    self.video.banner = ""
                    self.log("showreel complete")
                    return
                name, begin, _, _ = SHOTS[self.index]
                begin(tr)
                self.log(f"showreel: {name} ({self.index + 1}/{len(SHOTS)})")
                self._go("shot", now)
        else:
            name, _, done, limit = SHOTS[self.index]
            if tr.follow_state == done:
                self.index += 1
                self._go("pause" if self.index < len(SHOTS) else "outro", now)
            elif tr.follow_state == "dronie timeout" or now - self.since > limit:
                return self.cancel(f"the {name} took too long")

        part = SHOTS[min(self.index, len(SHOTS) - 1)][0]
        self.video.banner = ("SHOWREEL  " + {"lock": "locking on", "outro": "finishing"}.get(
            self.stage, f"{self.index + 1}/{len(SHOTS)} {part}"))

    def _go(self, stage, now):
        self.stage, self.since, self.waited = stage, now, 0.0

    def _end_recording(self):
        if (self.our_recording and self.video.writer is not None
                and self.video.rec_path == self.our_recording):
            self.video.toggle_recording()
        self.our_recording = None
