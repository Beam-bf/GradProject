"""Virtual heat camera on a simulated robot. Plain Python and numpy, no ROS, so it can be tested anywhere.

SIMULATED HEAT: the hot spots and their temperatures are typed in (config/sources.yaml).
What is real in the Gazebo demo: the robot's position, heading and laser scan.
The camera looks forward. A hot spot is seen when it is inside the lens's field of view,
0.4 to 3.5 m away (the range the model was trained on), and not hidden behind a wall in /scan.
"""
import math
import numpy as np

import mlx_sim
from thermal_core import clean_frame_v3
from hazard_ai.detector import CONFIRM_M, MIN_M, MAX_M   # one home for these distances

ROWS, COLS = 24, 32
ROOM_C, NOISE_C = 23.0, 0.3
# MIN_M, MAX_M: trained range; closer spots are drawn as if at MIN_M


class Source(object):
    def __init__(self, name, x, y, temp_c, size_cm):
        self.name, self.x, self.y = name, float(x), float(y)
        self.temp_c, self.size_cm = float(temp_c), float(size_cm)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VirtualView(object):
    def __init__(self, model, lens="BAA", camera_yaw=0.0, laser_yaw=0.0, frames=5, seed=None):  # frames: odd number
        if lens not in mlx_sim.FOV_DEG:
            raise ValueError("lens must be BAA or BAB")
        if frames < 1:
            raise ValueError("frames must be 1 or more")
        self.model, self.lens, self.frames = model, lens, int(frames)
        self.camera_yaw, self.laser_yaw = float(camera_yaw), float(laser_yaw)
        self.half_fov = math.radians(mlx_sim.FOV_DEG[lens][0]) / 2
        self.rng = np.random.RandomState(seed)

    def _hidden(self, angle, dist, size_cm, scan):
        """True when /scan sees a wall clearly in front of the spot."""
        if scan is None or not scan.get("ranges") or scan["angle_increment"] <= 0:
            return False
        rs, inc = scan["ranges"], scan["angle_increment"]
        n = len(rs)
        a = (angle - self.laser_yaw - scan["angle_min"]) % (2 * math.pi)
        i = int(round(a / inc))
        if n * inc >= 2 * math.pi - 2 * inc:                     # full circle: wrap round the seam
            window = [rs[(i + k) % n] for k in range(-2, 3)]
        else:
            if i > n - 1 + 2:
                return False                                     # outside the laser's view
            window = rs[max(i - 2, 0):min(i + 3, n)]
        r = [v for v in window if math.isfinite(v) and scan["range_min"] <= v <= scan["range_max"]]
        return bool(r) and float(np.median(r)) < dist - 0.25 - size_cm / 200.0

    def visible(self, pose, sources, scan=None):
        """[(source, distance m, bearing rad, column)] for the spots the camera can see."""
        x, y, yaw = pose
        out = []
        for s in sources:
            d = math.hypot(s.x - x, s.y - y)
            if d > MAX_M:
                continue
            b = wrap(math.atan2(s.y - y, s.x - x) - yaw - self.camera_yaw)   # + is to the left
            if abs(b) > self.half_fov:
                continue
            col = COLS / 2.0 - b / self.half_fov * COLS / 2.0                # left in view = low column
            if self._hidden(b + self.camera_yaw, d, s.size_cm, scan):
                continue
            out.append((s, d, b, col))
        return out

    def frame(self, seen):
        objs = []
        for s, d, _, col in seen:
            pw, ph = mlx_sim.pixel_footprint_cm(max(d, MIN_M), self.lens)
            objs.append(dict(t=s.temp_c, h=s.size_cm / ph, w=s.size_cm / pw, flicker=0.0,
                             cy=ROWS / 2.0 + self.rng.uniform(-0.5, 0.5), cx=col + self.rng.uniform(-0.5, 0.5)))
        scene = dict(bg=np.full((ROWS, COLS), ROOM_C), noise=NOISE_C, objects=objs)
        return clean_frame_v3(mlx_sim.render(self.rng, scene))[0]

    def _score(self, seen):
        """Middle probability of several frames, and the frame that gave it."""
        fs = [self.frame(seen) for _ in range(self.frames)]
        ps = np.array([self.model.hazard_probability(f) for f in fs])
        p = float(np.median(ps))
        return p, fs[int(np.argmin(np.abs(ps - p)))]

    def look(self, pose, sources, scan=None):
        """SAFE, MOVE_CLOSER or HAZARD. Each visible spot is judged on its own, so a warm
        radiator can neither hide a hot socket nor 'confirm' one that is far away."""
        seen = self.visible(pose, sources, scan)
        p_all, image = self._score(seen)                         # what the camera shows, for display
        scored = [(self._score([t])[0], t) for t in seen]
        flagged = [(p, t) for p, t in scored if p >= self.model.cutoff]
        if flagged:
            p, t = min(flagged, key=lambda pt: pt[1][1])          # nearest flagged spot
            decision = "HAZARD" if t[1] <= CONFIRM_M else "MOVE_CLOSER"
        elif scored:
            p, t = max(scored, key=lambda pt: pt[0])
            decision = "SAFE"
        else:
            p, t, decision = p_all, None, ("SAFE" if p_all < self.model.cutoff else "MOVE_CLOSER")
        return dict(decision=decision, probability=float(p), max_temp_c=float(image.max()),
                    distance_m=None if t is None else t[1], source=None if t is None else t[0].name,
                    seen=[u[0].name for u in seen], image=image)
