"""Simulated MLX90640 frames (24 rows x 32 columns, values in degrees Celsius).

Why this file exists: no public fire or overheating dataset was recorded with
the MLX90640, so until we capture real frames in the lab we test the pipeline
on simulated frames. SIMULATED DATA IS NOT A REAL RESULT. Label it as
simulation in the report.

The one piece of physics that matters: a pixel reports the average radiation
over the area it sees. A small hot object that fills only part of a pixel is
"diluted" by the cooler background, so it reads much colder than it really is.
"""
import math
import numpy as np

ROWS, COLS = 24, 32
T_MIN, T_MAX = -40.0, 300.0          # MLX90640 object temperature range
FOV_DEG = {"BAA": (110.0, 75.0), "BAB": (55.0, 35.0)}   # wide / narrow lens

CLASSES = ["normal", "person", "warm_object", "overheat", "fire"]
HAZARD_FROM = 3                      # classes 3 and 4 are hazards


def pixel_footprint_cm(distance_m, lens="BAA"):
    """Width and height (cm) of the area one pixel sees at a given distance."""
    h, v = FOV_DEG[lens]
    w = 2 * distance_m * math.tan(math.radians(h / 2)) / COLS * 100
    hgt = 2 * distance_m * math.tan(math.radians(v / 2)) / ROWS * 100
    return w, hgt


def mixed_temp_c(t_obj_c, t_bg_c, fill):
    """Apparent temperature of a pixel partly filled by a hot object.

    Radiated power goes with T^4 (Stefan-Boltzmann), so we mix in T^4, not in T.
    This is an approximation: the real sensor only sees the 8-14 um band.
    """
    a = (np.asarray(t_obj_c) + 273.15) ** 4
    b = (np.asarray(t_bg_c) + 273.15) ** 4
    return (fill * a + (1 - fill) * b) ** 0.25 - 273.15


def _blur(img, sigma=0.6):
    """Small optical blur: heat from one pixel leaks a little into neighbours."""
    r = 2
    x = np.arange(-r, r + 1)
    k = np.exp(-x**2 / (2 * sigma**2))
    k /= k.sum()
    p = np.pad(img, r, mode="edge")
    tmp = sum(k[i] * p[:, i:i + img.shape[1]] for i in range(2 * r + 1))
    return sum(k[i] * tmp[i:i + img.shape[0], :] for i in range(2 * r + 1))


def _background(rng, ambient):
    yy, xx = np.mgrid[0:ROWS, 0:COLS]
    gx, gy = rng.uniform(-1.5, 1.5, 2)          # slow gradient (walls, floor)
    return ambient + gx * (xx / COLS - 0.5) + gy * (yy / ROWS - 0.5)


def _coverage(cy, cx, h_px, w_px):
    """Fraction of every pixel covered by a rectangle of h_px x w_px pixels."""
    ys = np.arange(ROWS)[:, None]
    xs = np.arange(COLS)[None, :]
    oy = np.clip(np.minimum(ys + 1, cy + h_px / 2) - np.maximum(ys, cy - h_px / 2), 0, 1)
    ox = np.clip(np.minimum(xs + 1, cx + w_px / 2) - np.maximum(xs, cx - w_px / 2), 0, 1)
    return oy * ox


def make_scene(rng, cls, lens="BAA"):
    """Return (static parameters) for one scene; frames are drawn from it."""
    ambient = rng.uniform(18, 32)
    scene = {
        "cls": cls, "lens": lens, "ambient": ambient,
        "bg": _background(rng, ambient),
        "noise": rng.uniform(0.15, 0.5),         # per-pixel noise, deg C
        "distance_m": np.nan, "size_cm": np.nan, "true_temp_c": np.nan,
        "objects": [],
    }

    def add(true_t, size_cm, dist, flicker=0.0):
        pw, ph = pixel_footprint_cm(dist, lens)
        scene["objects"].append({
            "t": true_t, "h": size_cm[0] / ph, "w": size_cm[1] / pw,
            "cy": rng.uniform(2, ROWS - 2), "cx": rng.uniform(2, COLS - 2),
            "flicker": flicker,
        })

    # People and warm objects can appear in ANY scene: they are the things
    # that must not trigger a false alarm.
    if cls == 1 or (cls != 0 and rng.random() < 0.25):
        add(rng.uniform(27, 35), (rng.uniform(60, 170), rng.uniform(30, 50)),
            rng.uniform(0.8, 4.0))
    if cls == 2 or (cls != 0 and rng.random() < 0.25):
        # laptop charger, monitor, kettle, radiator, sunlit wall
        add(rng.uniform(38, 75), (rng.uniform(8, 60), rng.uniform(8, 60)),
            rng.uniform(0.5, 3.5))
    if cls in (3, 4):
        dist = rng.uniform(0.4, 3.5)
        if cls == 3:        # overheating part: socket, battery, motor, wire
            true_t, s = rng.uniform(80, 220), rng.uniform(2, 12)
            size, flick = (s, s * rng.uniform(0.6, 1.6)), 0.0
        else:               # open flame
            true_t, s = rng.uniform(450, 900), rng.uniform(3, 30)
            size, flick = (s * rng.uniform(1.0, 2.0), s), 0.25
        add(true_t, size, dist, flick)
        scene.update(distance_m=dist, size_cm=max(size), true_temp_c=true_t)
    return scene


def render(rng, scene):
    """Draw one noisy frame from a scene."""
    img = scene["bg"].copy()
    for o in scene["objects"]:
        k = 1 + o["flicker"] * rng.normal()          # flames change size
        cov = _coverage(o["cy"], o["cx"], max(o["h"] * k, 0.05), max(o["w"] * k, 0.05))
        img = mixed_temp_c(o["t"], img, cov)
    img = _blur(img)
    img = img + rng.normal(0, scene["noise"], img.shape)
    return np.clip(img, T_MIN, T_MAX).astype(np.float32)


def add_defects(rng, frame):
    """Rare sensor faults, so the cleaning step has something to clean."""
    f = frame.copy()
    u = rng.random()
    if u < 0.02:                                     # stuck / spiking pixel
        for _ in range(rng.integers(1, 3)):
            f[rng.integers(ROWS), rng.integers(COLS)] = rng.choice([T_MIN, 120.0, T_MAX])
    elif u < 0.025:                                  # failed I2C read
        f[rng.integers(ROWS), :] = np.nan
    return f
