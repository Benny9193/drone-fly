"""Face following: find a face in the camera image and steer the drone to keep it
centred and at a set distance.

  face left/right of centre  -> turn (yaw)
  face above/below           -> climb / descend
  face smaller/larger than target size -> fly forward / back

Uses OpenCV's built-in Haar face detector (no downloads). It detects faces looking
roughly towards the camera; if you turn away the drone stops and hovers.
"""
import math
import time

import cv2

LOST_AFTER = 0.6        # seconds without a detection before we stop moving
LOCK_HITS = 3           # detections needed before we start moving
MAX_YAW, MAX_UD, MAX_FB = 50, 35, 30   # rc limits (-100..100) while following

# Search mode: after losing the face, hover SEARCH_DELAY s, then turn on the spot
# towards the side the face was last seen, for at most one full turn / SEARCH_TIMEOUT s.
SEARCH_DELAY = 1.5
SEARCH_YAW = 30         # rc yaw speed while searching (slow, so frames aren't blurred)
SEARCH_TIMEOUT = 30.0

# Orbit mode: while locked on, slide sideways and turn to keep facing the person, so the
# drone circles them at the follow distance.
ORBIT_SPEED = 25        # rc sideways speed while orbiting
ORBIT_CM_S_PER_RC = 1.0 # assumed cm/s per rc unit (sideways) - used for the turn feed-forward
ORBIT_DEG_S_PER_RC = 1.0  # assumed deg/s per rc unit (yaw)
FACE_WIDTH_CM = 16.0    # typical face width, to estimate distance from the face box
CAMERA_HFOV = 82.6      # Tello horizontal field of view (degrees)

# Spiral shot: two orbit laps. Lap 1 rises and widens, lap 2 comes back down and in.
# Done by moving the set-points: the face is aimed lower in the frame (so the drone climbs
# to look down at you - the Tello camera can't tilt) and kept smaller (so it backs away).
SPIRAL_AIM_Y = 0.8      # face height in frame at the top of the spiral (0.4 normally)
SPIRAL_DISTANCE = 2.0   # distance multiplier at the top of the spiral
SHOT_MAX_H = 300        # spiral/dronie never climb above this height (cm, from telemetry)

# Dronie: fly back and up away from the person while keeping them in frame, pause, return.
# Progress only advances while the drone is keeping up with the moving set-points.
DRONIE_AIM_Y = 0.8      # face height in frame at the far point (drone above, looking down)
DRONIE_DISTANCE = 2.5   # distance multiplier at the far point (~1.3 m -> ~3 m)
DRONIE_OUT_S = 10.0     # seconds to fly out (if the drone keeps up)
DRONIE_HOLD_S = 2.0     # seconds to hover at the far point
DRONIE_BACK_S = 8.0     # seconds to come back
DRONIE_TIMEOUT = 60.0   # give up and return to normal following after this long


def _clamp(v, lim):
    return int(max(-lim, min(lim, v)))


class HaarDetector:
    """Frontal faces, with the profile detector as a fallback for side-on faces."""

    def __init__(self):
        base = cv2.data.haarcascades
        self.front = cv2.CascadeClassifier(base + "haarcascade_frontalface_default.xml")
        self.profile = cv2.CascadeClassifier(base + "haarcascade_profileface.xml")
        if self.front.empty():
            raise RuntimeError("OpenCV face model not found")
        # Set by the tracker when the face should look small (drone far away): search
        # the full-resolution image so faces down to ~2% of the frame width are found.
        self.small_faces = False
        self.roi = None   # (cx, cy, w, h) 0..1 of the last face, set by the tracker

    def __call__(self, frame):
        if self.small_faces and self.roi is not None:
            # Fast path for small faces: full resolution, but only around the last face.
            H, W = frame.shape[:2]
            cx, cy, w, h = self.roi
            half = max(w * W, h * H) * 2.5
            x0, y0 = max(0, int(cx * W - half)), max(0, int(cy * H - half))
            x1, y1 = min(W, int(cx * W + half)), min(H, int(cy * H + half))
            if x1 - x0 > 30 and y1 - y0 > 30:
                faces = self._detect(frame[y0:y1, x0:x1], 1.0)
                if faces:
                    return [(x + x0, y + y0, w_, h_) for (x, y, w_, h_) in faces]
        return self._detect(frame, 1.0 if self.small_faces else 0.5)

    def _detect(self, frame, scale):
        small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        gray = cv2.equalizeHist(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY))
        faces = self.front.detectMultiScale(gray, 1.15, 6, minSize=(18, 18))
        if len(faces) == 0:
            faces = self.profile.detectMultiScale(gray, 1.15, 6, minSize=(18, 18))
            if len(faces) == 0:   # profile model only finds one side; try mirrored
                flipped = self.profile.detectMultiScale(cv2.flip(gray, 1), 1.15, 6,
                                                        minSize=(18, 18))
                faces = [(gray.shape[1] - x - w, y, w, h) for (x, y, w, h) in flipped]
        return [tuple(int(v / scale) for v in f) for f in faces]


class SimPersonDetector:
    """For the simulator: finds the skin-coloured head that sim_tello draws."""

    def __call__(self, frame):
        mask = cv2.inRange(frame, (125, 165, 215), (155, 195, 245))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 30]


class FaceTracker:
    def __init__(self, detector, target_width=0.08):
        self.detector = detector
        self.target = target_width      # face width as a fraction of image width
        self.box = None                 # smoothed (cx, cy, w, h), all 0..1
        self.raw = []                   # last raw detections, pixels
        self.hits = 0
        self.last_seen = 0.0
        self.command = (0, 0, 0, 0)
        # follow / search state
        self.last_ex = 0.0              # where the face was last seen (+ = right of centre)
        self.blind = False              # True when there is no camera picture
        self.follow_state = "off"       # off, tracking, acquiring, lost, searching, gave up
        self._lock_time = 0.0
        self._search_start = None
        self._search_turned = 0.0
        self._last_yaw = None
        # orbit state
        self.orbit_dir = 0              # 0 off, +1 slide right, -1 slide left
        self.orbit_laps = 0             # stop after this many laps (0 = keep going)
        self.orbit_turned = 0.0         # degrees of heading change while orbiting
        self.orbit_rc = (0, 0, 0, 0)
        self._orbit_yaw = None
        # set-points the controller steers to (moved during a spiral)
        self.spiral = False
        self.aim_y = 0.4                # where in the frame (0 top, 1 bottom) to hold the face
        self.spiral_p = 0.0             # 0 = start of spiral, 1 = top
        self.dist_scale = 1.0           # follow distance multiplier
        # dronie state
        self.dronie = False
        self.dronie_phase = ""          # out, hold, back
        self.dronie_p = 0.0             # 0 = start, 1 = far point
        self._dronie_last = None
        self._dronie_hold = 0.0
        self._dronie_start = 0.0

    # ---------------------------------------------------------------- shots
    def _apply_shot(self, p, aim_end, dist_end):
        """Move the set-points a fraction p of the way to a shot's far point."""
        self.aim_y = 0.4 + (aim_end - 0.4) * p
        self.dist_scale = 1 + (dist_end - 1) * p
        if hasattr(self.detector, "small_faces"):
            self.detector.small_faces = self.target / self.dist_scale < 0.055

    def set_orbit(self, direction, laps=0, spiral=False):
        """Start/stop orbiting. Also cancels any dronie."""
        self.dronie = False
        self.orbit_dir = direction
        self.orbit_laps = 2 if spiral else laps
        self.orbit_turned = 0.0
        self._orbit_yaw = None
        self.spiral = spiral and direction != 0
        self._set_spiral_progress(0.0)

    def _set_spiral_progress(self, p):
        self.spiral_p = p
        self._apply_shot(p, SPIRAL_AIM_Y, SPIRAL_DISTANCE)

    def start_dronie(self):
        self.set_orbit(0)                       # cancels orbit / spiral, resets set-points
        self.dronie = True
        self.dronie_phase = "out"
        self.dronie_p = 0.0
        self._dronie_last = None
        self._dronie_hold = 0.0
        self._dronie_start = time.time()

    def _dronie_step(self, cmd, height):
        now = time.time()
        dt = 0.0 if self._dronie_last is None else min(now - self._dronie_last, 0.2)
        self._dronie_last = now
        at_ceiling = height is not None and height >= SHOT_MAX_H
        _, cy, w, _ = self.box
        ey = cy - self.aim_y
        vert_lag = abs(ey) > 0.15 and not (at_ceiling and ey < 0)
        tgt = self.effective_target

        if self.dronie_phase == "out":
            if w <= tgt * 1.35 and not vert_lag:       # keeping up: move the set-points on
                self.dronie_p = min(1.0, self.dronie_p + dt / DRONIE_OUT_S)
            if self.dronie_p >= 1.0 or at_ceiling and w <= tgt * 1.15:
                self.dronie_phase = "hold"
        elif self.dronie_phase == "hold":
            self._dronie_hold += dt
            if self._dronie_hold >= DRONIE_HOLD_S:
                self.dronie_phase = "back"
        else:  # back
            if w >= tgt / 1.35 and not vert_lag:
                self.dronie_p = max(0.0, self.dronie_p - dt / DRONIE_BACK_S)
            if self.dronie_p <= 0.0:
                self.dronie = False
                self.follow_state = "dronie done"
        if now - self._dronie_start > DRONIE_TIMEOUT:
            self.dronie = False
            self.dronie_p = 0.0
            self.follow_state = "dronie timeout"
        self._apply_shot(self.dronie_p, DRONIE_AIM_Y, DRONIE_DISTANCE)
        if at_ceiling and cmd[2] > 0:
            cmd = (cmd[0], cmd[1], 0, cmd[3])
        return cmd

    @property
    def effective_target(self):
        return self.target / self.dist_scale

    def distance_cm(self):
        """Rough distance to the face from its apparent width."""
        if self.box is None:
            return None
        f = 0.5 / math.tan(math.radians(CAMERA_HFOV / 2))   # focal length in image widths
        return FACE_WIDTH_CM * f / max(self.box[2], 1e-3)

    def _orbit(self, cmd, yaw, height=None):
        if yaw is not None and self._orbit_yaw is not None:
            self.orbit_turned += abs((yaw - self._orbit_yaw + 180) % 360 - 180)
        self._orbit_yaw = yaw
        if self.orbit_laps and self.orbit_turned >= 360 * self.orbit_laps:
            self.follow_state = "spiral done" if self.spiral else "orbit done"
            self.set_orbit(0)                    # finished: back to plain following
            return cmd
        if self.spiral:                          # up and out on lap 1, down and in on lap 2
            t = self.orbit_turned / 360
            self._set_spiral_progress(max(0.0, min(1.0, t if t < 1 else 2 - t)))
            if height is not None and height >= SHOT_MAX_H and cmd[2] > 0:
                cmd = (cmd[0], cmd[1], 0, cmd[3])          # height ceiling
        ex = self.last_ex
        if abs(ex) > 0.2:
            self.orbit_rc = cmd
            return cmd                           # let the turn catch up before sliding on
        radius = min(max(self.distance_cm() or 150, 60), 400)
        speed = ORBIT_SPEED
        if self.spiral:                          # keep lap time similar on the wider circle
            speed = min(ORBIT_SPEED * max(1.0, radius / 130), 40)
        lr = self.orbit_dir * speed * (1 - abs(ex) / 0.2)         # ease off near the edge
        yaw_ff = -math.degrees(lr * ORBIT_CM_S_PER_RC / radius) / ORBIT_DEG_S_PER_RC
        _, fb, ud, yw = cmd
        self.orbit_rc = (int(lr), fb, ud, int(max(-MAX_YAW, min(MAX_YAW, yw + yaw_ff))))
        return self.orbit_rc

    # ------------------------------------------------------- follow / search
    def start_follow(self):
        self.follow_state = "lost"
        self._lock_time = time.time()   # counts as "just seen": search starts after the delay
        self._search_start = None

    def stop_follow(self):
        self.follow_state = "off"
        self.set_orbit(0)
        self._search_start = None

    def follow_step(self, yaw=None, height=None):
        """Call every control tick while following. `yaw` is the drone's heading in
        degrees and `height` its height in cm, from telemetry (None if unknown).
        Returns the rc command to send."""
        now = time.time()
        if self.locked:
            if self.dronie:
                self.follow_state = "dronie"
            elif self.orbit_dir:
                self.follow_state = "spiral" if self.spiral else "orbiting"
            else:
                self.follow_state = "tracking"
            self._lock_time = now
            self._search_start = None
            if self.dronie:
                return self._dronie_step(self.command, height)
            if self.orbit_dir:
                return self._orbit(self.command, yaw, height)
            return self.command
        self._orbit_yaw = None                   # pause lap counting while not locked
        self._dronie_last = None                 # ...and dronie progress
        if self.box is not None:                 # a face is in view but not locked yet:
            self.follow_state = "acquiring"      # hold still so the lock can form
            self._last_yaw = yaw
            return (0, 0, 0, 0)
        if self.blind:                           # frozen/no video: hover, don't search
            self.follow_state = "lost"
            self._lock_time, self._search_start = now, None
            return (0, 0, 0, 0)
        if self.follow_state == "gave up":
            return (0, 0, 0, 0)
        if now - self._lock_time < SEARCH_DELAY:
            self.follow_state = "lost"
            return (0, 0, 0, 0)

        if self._search_start is None:           # begin a new search
            self._search_start = now
            self._search_turned = 0.0
            self._last_yaw = yaw
        self.follow_state = "searching"
        if yaw is not None and self._last_yaw is not None:
            self._search_turned += abs((yaw - self._last_yaw + 180) % 360 - 180)
        self._last_yaw = yaw
        if self._search_turned >= 360 or now - self._search_start > SEARCH_TIMEOUT:
            self.follow_state = "gave up"
            return (0, 0, 0, 0)
        return (0, 0, 0, SEARCH_YAW if self.last_ex >= 0 else -SEARCH_YAW)

    def search_progress(self):
        return self._search_turned

    # ------------------------------------------------------------ settings
    def closer(self):
        self.target = min(0.25, self.target * 1.2)

    def farther(self):
        self.target = max(0.04, self.target / 1.2)

    def reset(self):
        self.box, self.hits, self.command = None, 0, (0, 0, 0, 0)

    @property
    def locked(self):
        return (self.box is not None and self.hits >= LOCK_HITS
                and time.time() - self.last_seen < LOST_AFTER)

    def status(self):
        if self.locked:
            return "locked"
        return "acquiring" if self.box is not None else "searching"

    # ---------------------------------------------------------- per frame
    def process(self, frame):
        H, W = frame.shape[:2]
        now = time.time()
        if hasattr(self.detector, "roi"):
            self.detector.roi = self.box
        self.raw = self.detector(frame)
        if self.raw:
            boxes = [((x + w / 2) / W, (y + h / 2) / H, w / W, h / H) for x, y, w, h in self.raw]
            if self.box is None:
                pick = max(boxes, key=lambda b: b[2])                 # biggest face
            else:                                                     # stay on same person
                pick = min(boxes, key=lambda b: (b[0] - self.box[0]) ** 2
                           + (b[1] - self.box[1]) ** 2)
            if self.box is None:
                self.box = pick
            else:
                a = 0.5   # smoothing: higher = snappier, lower = steadier
                self.box = tuple(a * n + (1 - a) * o for n, o in zip(pick, self.box))
            self.hits += 1
            self.last_seen = now
        elif now - self.last_seen > LOST_AFTER:
            self.reset()
        self.command = self._control() if self.locked else (0, 0, 0, 0)
        return self.command

    def _control(self):
        cx, cy, w, _ = self.box
        ex = cx - 0.5                  # + : face is right of centre
        ey = cy - self.aim_y           # + : face is below the aim point (a bit above centre)
        tgt = self.effective_target
        es = (tgt - w) / tgt           # + : face too small = too far away
        self.last_ex = ex

        yaw = 0 if abs(ex) < 0.04 else _clamp(ex * 2 * 0.55 * 100, MAX_YAW)
        ud = 0 if abs(ey) < 0.05 else _clamp(-ey * 2 * 0.6 * 100, MAX_UD)
        fb = 0 if abs(es) < 0.15 else _clamp(es * 60, MAX_FB)
        if abs(ex) > 0.25 and fb > 0:
            fb = 0                     # turn towards the person before closing in
        return (0, fb, ud, yaw)

    # ------------------------------------------------------------ drawing
    def draw(self, img, active):
        H, W = img.shape[:2]
        for x, y, w, h in self.raw:
            cv2.rectangle(img, (x, y), (x + w, y + h), (0, 200, 255), 1)
        if self.box is not None:
            cx, cy, w, h = self.box
            col = (0, 255, 0) if self.locked else (0, 255, 255)
            p1 = (int((cx - w / 2) * W), int((cy - h / 2) * H))
            p2 = (int((cx + w / 2) * W), int((cy + h / 2) * H))
            cv2.rectangle(img, p1, p2, col, 3)
            # target-size guide around the face
            tw = int(self.effective_target * W)
            c = (int(cx * W), int(cy * H))
            cv2.rectangle(img, (c[0] - tw // 2, c[1] - tw // 2), (c[0] + tw // 2, c[1] + tw // 2),
                          (255, 255, 255), 1)
        aim = (W // 2, int(self.aim_y * H))
        cv2.circle(img, aim, 6, (0, 255, 0) if active else (180, 180, 180), 1)
        st = self.follow_state
        colour = (0, 255, 0)
        if not active:
            label, colour = f"follow off (O)  face: {self.status()}", (220, 220, 220)
        elif st == "tracking":
            label = (f"FOLLOW tracking  rc fb {self.command[1]} ud {self.command[2]} "
                     f"yaw {self.command[3]}  dist [{self.target:.2f}]")
        elif st == "orbiting":
            side = "right" if self.orbit_dir > 0 else "left"
            laps = (f"{self.orbit_turned:.0f}/{360 * self.orbit_laps} deg" if self.orbit_laps
                    else f"{self.orbit_turned:.0f} deg")
            dist = self.distance_cm()
            label, colour = (f"ORBIT {side}  {laps}  ~{dist / 100:.1f} m  "
                             f"rc lr {self.orbit_rc[0]} yaw {self.orbit_rc[3]}", (255, 200, 0))
        elif st == "spiral":
            phase = "rising" if self.orbit_turned < 360 else "descending"
            dist = self.distance_cm()
            label, colour = (f"SPIRAL {phase}  lap {min(2, int(self.orbit_turned // 360) + 1)}/2  "
                             f"{self.orbit_turned:.0f}/720 deg  ~{dist / 100:.1f} m", (255, 0, 255))
        elif st == "dronie":
            phase = {"out": "flying out", "hold": "holding", "back": "returning"}[self.dronie_phase]
            dist = self.distance_cm()
            label, colour = (f"DRONIE {phase}  {self.dronie_p * 100:3.0f}%  ~{dist / 100:.1f} m",
                             (0, 200, 255))
        elif st == "searching":
            side = "right" if self.last_ex >= 0 else "left"
            label, colour = (f"SEARCHING - turning {side}  {self._search_turned:.0f}/360 deg",
                             (0, 165, 255))
        elif st == "gave up":
            label, colour = "LOST - not found after a full turn, hovering (O O to retry)", (0, 0, 255)
        else:
            label, colour = f"FOLLOW {st}", (0, 255, 255)
        cv2.putText(img, label, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 5)
        cv2.putText(img, label, (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.65, colour, 2)
