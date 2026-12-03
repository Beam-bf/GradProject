"""Cleaning, features, the threshold detector and the tiny ML model's inference.

Only needs numpy, so this same file runs on the robot's Jetson.
A frame is always a 24 x 32 array of temperatures in degrees Celsius.
"""
import json
import os
import numpy as np

ROWS, COLS = 24, 32
T_MIN, T_MAX = -40.0, 300.0

FEATURES = ["tmax", "tmedian", "tstd", "p99", "rise", "top5_rise",
            "n_hot10", "n_hot25", "frac_over45", "max_grad", "hot_spread"]


# ---------------------------------------------------------------- cleaning
def _neighbour_stats(f):
    """Median and max of the 8 neighbours of every pixel."""
    p = np.pad(f, 1, mode="edge")
    n = np.stack([p[1 + dy:1 + dy + ROWS, 1 + dx:1 + dx + COLS]
                  for dy in (-1, 0, 1) for dx in (-1, 0, 1) if (dy, dx) != (0, 0)])
    return np.median(n, axis=0), n.max(axis=0), n.min(axis=0)


def clean_frame(frame, max_bad_fraction=0.02):
    """Return (clean_frame, ok). ok=False means: drop this frame.

    1. Wrong shape, or too many missing values (failed read) -> drop.
    2. A few missing values -> fill from neighbours.
    3. A single pixel far hotter/colder than ALL its neighbours -> dead pixel,
       replace it. A real hot spot always warms its neighbours a little because
       of the lens blur; a dead pixel does not.
    """
    f = np.array(frame, dtype=np.float32)
    if f.shape != (ROWS, COLS):
        return None, False
    bad = ~np.isfinite(f)
    if bad.mean() > max_bad_fraction:
        return None, False
    if bad.any():
        f[bad] = np.nanmedian(f)
    f = np.clip(f, T_MIN, T_MAX)

    med = float(np.median(f))
    n_med, n_max, n_min = _neighbour_stats(f)
    rise = f - med
    hot_spike = (rise > 8) & ((n_max - med) < np.maximum(1.5, 0.05 * rise))
    cold_spike = (rise < -8) & ((n_min - med) > -1.5)
    spikes = hot_spike | cold_spike
    f[spikes] = n_med[spikes]
    return f, True


def _ring(f):
    """The 8 real neighbours of every pixel; NaN where there is none."""
    p = np.pad(f, 1, mode="constant", constant_values=np.nan)
    return np.stack([p[1 + dy:1 + dy + ROWS, 1 + dx:1 + dx + COLS]
                     for dy in (-1, 0, 1) for dx in (-1, 0, 1) if (dy, dx) != (0, 0)])


def clean_frame_v3(frame, max_bad_fraction=0.02):
    """Fixed cleaning, used by v3 and the live tool. Returns (frame, ok).

    Unlike clean_frame (kept unchanged so v1 and v2 stay reproducible):
    border pixels are checked against real neighbours only, missing pixels are
    filled from their neighbours, and +inf counts as hot instead of missing.
    """
    try:
        f = np.array(frame, dtype=np.float32)
    except (ValueError, TypeError, OverflowError):
        return None, False
    if f.shape != (ROWS, COLS):
        return None, False
    f[np.isposinf(f)] = T_MAX
    f[np.isneginf(f)] = np.nan
    if np.isnan(f).mean() > max_bad_fraction:
        return None, False
    while np.isnan(f).any():                # fill from the edge of a hole inwards
        n = _ring(f)
        todo = np.isnan(f) & ~np.isnan(n).all(axis=0)
        f[todo] = np.nanmedian(n[:, todo], axis=0)
    f = np.clip(f, T_MIN, T_MAX)
    med = float(np.median(f))
    n, rise = _ring(f), f - med
    hi, lo = np.nanmax(n, axis=0), np.nanmin(n, axis=0)
    spikes = (((rise > 8) & ((hi - med) < np.maximum(1.5, 0.05 * rise))) |
              ((rise < -8) & ((lo - med) > -1.5)))
    if spikes.any():
        f[spikes] = np.nanmedian(n[:, spikes], axis=0)
    return f, True


# ---------------------------------------------------------------- features
def features(f):
    """11 numbers that describe one clean frame (order = FEATURES)."""
    med = float(np.median(f))
    flat = np.sort(f.ravel())
    tmax = float(flat[-1])
    gy, gx = np.gradient(f)
    hot = f > med + 10
    if hot.any():
        ys, xs = np.nonzero(hot)
        spread = float((np.ptp(ys) + 1) * (np.ptp(xs) + 1))   # bounding box, px
    else:
        spread = 0.0
    return np.array([
        tmax, med, float(f.std()), float(np.percentile(f, 99)),
        tmax - med, float(flat[-5:].mean()) - med,
        float(hot.sum()), float((f > med + 25).sum()),
        float((f > 45).mean()), float(np.hypot(gx, gy).max()), spread,
    ], dtype=np.float32)


# ------------------------------------------------------- threshold detector
DEFAULT_THRESHOLDS = {
    "abs_alert_c": 60.0,     # hotter than anything a person or warm drink shows
    "abs_fire_c": 150.0,     # nothing normal in a building reads this hot
    "rise_alert_c": 25.0,    # hottest pixel minus scene median
    "rise_fire_c": 80.0,
    "min_hot_pixels": 2,     # pixels above median+15, to ignore a single glitch
}
LEVELS = ["normal", "alert", "fire"]


def threshold_detect(f, th=DEFAULT_THRESHOLDS):
    """Rule-based detector. Returns 0 normal, 1 alert (overheat), 2 fire."""
    med = float(np.median(f))
    tmax = float(f.max())
    rise = tmax - med
    n_hot = int((f > med + 15).sum())
    if tmax >= th["abs_fire_c"] or (rise >= th["rise_fire_c"] and n_hot >= th["min_hot_pixels"]):
        return 2
    if tmax >= th["abs_alert_c"] or (rise >= th["rise_alert_c"] and n_hot >= th["min_hot_pixels"]):
        return 1
    return 0


class Persistence:
    """Only raise an alarm if k of the last n frames agree (kills flicker)."""

    def __init__(self, k=2, n=3):
        self.k, self.n, self.hist = k, n, []

    def update(self, level):
        self.hist = (self.hist + [level])[-self.n:]
        for lvl in (2, 1):
            if sum(h >= lvl for h in self.hist) >= self.k:
                return lvl
        return 0


def hottest_pixel(f):
    """(row, col, temperature) of the hottest pixel, for the dashboard/log."""
    r, c = np.unravel_index(int(np.argmax(f)), f.shape)
    return int(r), int(c), float(f[r, c])


# ------------------------------------------------- tiny ML model (numpy only)
class TinyModel:
    """Logistic regression exported by train_eval.py as plain JSON."""

    def __init__(self, path):
        m = json.load(open(path))
        self.mean = np.array(m["mean"])
        self.scale = np.array(m["scale"])
        self.coef = np.array(m["coef"])
        self.intercept = float(m["intercept"])
        self.cutoff = float(m["cutoff"])

    def hazard_probability(self, f):
        z = (features(f) - self.mean) / self.scale
        return float(1 / (1 + np.exp(-(z @ self.coef + self.intercept))))

    def is_hazard(self, f):
        return self.hazard_probability(f) >= self.cutoff


class ForestModel:
    """Model B (random forest) exported by train_v2.py as plain JSON."""

    def __init__(self, path):
        m = json.load(open(path))
        if m["features"] != FEATURES:
            raise ValueError("model was trained on different features")
        self.trees, self.cutoff = m["trees"], float(m["cutoff"])

    def hazard_probability(self, f):
        # float64 on purpose: numpy 2 would round the thresholds to float32
        x = features(f).astype(np.float64).tolist()
        total = 0.0
        for t in self.trees:
            i = 0
            while t["l"][i] != -1:
                i = t["l"][i] if x[t["f"][i]] <= t["t"][i] else t["r"][i]
            total += t["p"][i]
        return total / len(self.trees)

    def is_hazard(self, f):
        return self.hazard_probability(f) >= self.cutoff


def load_model(name):
    """'v1' = Model A (logistic regression); 'v2', 'v3' = Model B (random forest)."""
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "model")
    if name == "v1":
        return TinyModel(os.path.join(here, "tiny_model.json"))
    return ForestModel(os.path.join(here, f"forest_{name}.json"))
