"""Record labelled MLX90640 frames in the lab and show the live detector output.

Examples
  python3 capture_mlx90640.py --source sim    --label test --seconds 5 --scene fire
  python3 capture_mlx90640.py --source i2c    --label normal_room --hazard 0 --lens BAA --seconds 30
  python3 capture_mlx90640.py --source serial --port /dev/ttyUSB0 --label kettle_1m --hazard 0 --lens BAA \
        --distance 1.0 --true-temp 85 --notes "kettle just boiled"

Sources
  i2c     sensor wired to the Jetson/Raspberry Pi I2C pins
          (pip3 install adafruit-circuitpython-mlx90640)
  serial  sensor on an Arduino/ESP32 that prints one frame per line as
          768 comma-separated temperatures (pip3 install pyserial)
  sim     no sensor: simulated frames, only to test that this script runs

Real runs save captures/<time>_<label>.npz (simulated runs: captures_sim/) with the frames and what you typed,
so the label, distance and true temperature stay attached to the data.
NOT YET TESTED ON THE REAL SENSOR: check the first i2c/serial run by eye.
"""
import argparse
import os
import re
import signal
import tempfile
import time
import numpy as np

from thermal_core import (LEVELS, Persistence, clean_frame_v3, hottest_pixel,
                          load_model, threshold_detect)

ROWS, COLS = 24, 32


# Sources yield a frame, or None when a read failed, so the time limit always works.
def i2c_frames():
    import board, busio, adafruit_mlx90640          # noqa: E401
    mlx = adafruit_mlx90640.MLX90640(busio.I2C(board.SCL, board.SDA, frequency=400000))
    mlx.refresh_rate = adafruit_mlx90640.RefreshRate.REFRESH_4_HZ
    buf = [0.0] * (ROWS * COLS)
    while True:
        try:
            mlx.getFrame(buf)
            yield np.array(buf, dtype=np.float32).reshape(ROWS, COLS)
        except (ValueError, RuntimeError, OSError):
            time.sleep(0.05)
            yield None


def serial_frames(port, baud):
    import serial
    with serial.Serial(port, baud, timeout=1) as s:
        while True:
            parts = s.readline(16384).decode(errors="ignore").strip().rstrip(",").split(",")
            try:
                yield np.array(parts, dtype=np.float32).reshape(ROWS, COLS)
            except ValueError:
                yield None


def sim_frames(rng, scene):
    import mlx_sim
    while True:
        time.sleep(0.25)
        yield mlx_sim.render(rng, scene)


def stop(*_):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", choices=["i2c", "serial", "sim"], required=True)
    ap.add_argument("--label", required=True, help="what is in front of the sensor")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--distance", type=float, default=float("nan"), help="metres to target")
    ap.add_argument("--true-temp", type=float, default=float("nan"),
                    help="target temperature from a reference thermometer, deg C")
    ap.add_argument("--scene", default="random",
                    choices=["random", "normal", "person", "warm_object", "overheat", "fire"],
                    help="sim only: what the fake sensor is looking at")
    ap.add_argument("--hazard", type=int, choices=[0, 1], help="required for a real sensor")
    ap.add_argument("--lens", choices=["BAA", "BAB", "unknown"], default="unknown",
                    help="BAA wide, BAB narrow")
    ap.add_argument("--model", choices=["v1", "v2", "v3"], default="v3")
    ap.add_argument("--notes", default="")
    a = ap.parse_args()
    if a.source != "sim" and a.hazard is None:
        ap.error("say whether the target is dangerous: --hazard 0 or --hazard 1")

    model = load_model(a.model)
    meta = dict(label=a.label, hazard=a.hazard, distance_m=a.distance, true_temp_c=a.true_temp,
                source=a.source, notes=a.notes, lens=a.lens, scene="", model=a.model,
                cutoff=model.cutoff)
    if a.source == "sim":
        import mlx_sim
        rng = np.random.default_rng()
        cls = int(rng.integers(5)) if a.scene == "random" else mlx_sim.CLASSES.index(a.scene)
        lens = "BAA" if a.lens == "unknown" else a.lens
        scene = mlx_sim.make_scene(rng, cls, lens)
        meta.update(hazard=int(cls >= mlx_sim.HAZARD_FROM), scene=mlx_sim.CLASSES[cls], lens=lens,
                    distance_m=scene["distance_m"], true_temp_c=scene["true_temp_c"])
        extra = "" if cls < 3 else (f", real temperature {scene['true_temp_c']:.0f}C, "
                                    f"size {scene['size_cm']:.0f}cm, {scene['distance_m']:.1f}m away")
        print(f"simulated scene: {mlx_sim.CLASSES[cls]}, room {scene['ambient']:.0f}C{extra}")
        src = sim_frames(rng, scene)
    else:
        src = i2c_frames() if a.source == "i2c" else serial_frames(a.port, a.baud)
    print(f"model {a.model}: hazard when ml_p is {model.cutoff:.3f} or more")

    rule, ml = Persistence(), Persistence()
    for name in ("SIGTERM", "SIGHUP"):           # a dropped SSH session must still save
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop)
    here = os.path.dirname(os.path.abspath(__file__))
    folder = os.path.join(here, "captures_sim" if a.source == "sim" else "captures")
    os.makedirs(folder, exist_ok=True)           # fail before recording, not after
    raw, stamps, t0, bad = [], [], time.monotonic(), 0
    try:
        for frame in src:
            now = time.monotonic()
            f, ok = clean_frame_v3(frame) if frame is not None else (None, False)
            if frame is not None:
                raw.append(frame); stamps.append(time.time())
            if ok:
                bad = 0
                r, c, t = hottest_pixel(f)
                level = rule.update(threshold_detect(f))
                p = model.hazard_probability(f)
                alarm = ml.update(int(p >= model.cutoff))
                print(f"{now - t0:5.1f}s  max {t:6.1f}C at (row {r}, col {c})  "
                      f"median {np.median(f):5.1f}C  rule={LEVELS[level]}  "
                      f"ml_p={p:.2f} ml={'HAZARD' if alarm else 'safe'}"
                      + (f"  raw max {np.nanmax(frame):.0f}C" if np.nanmax(frame) > t + 5 else ""))
            else:
                bad += 1
                if bad == 3:                    # too long without data: forget old alarms
                    rule, ml = Persistence(), Persistence()
                print(f"{now - t0:5.1f}s  bad or missing frame")
            if now - t0 >= a.seconds:
                break
    except KeyboardInterrupt:
        pass                                     # stopped early: save below
    finally:                                    # never lose what was recorded
        if raw:
            base = f"{time.strftime('%Y%m%d-%H%M%S')}_{re.sub(r'[^A-Za-z0-9_.-]', '_', a.label)[:80]}"
            name, k = os.path.join(folder, base + ".npz"), 2
            while os.path.exists(name):
                name, k = os.path.join(folder, f"{base}_{k}.npz"), k + 1
            data = dict(frames=np.array(raw), timestamps=np.array(stamps), **meta)
            try:
                np.savez_compressed(name, **data)
            except OSError:
                name = os.path.join(tempfile.gettempdir(), os.path.basename(name))
                np.savez_compressed(name, **data)
            print(f"saved {len(raw)} frames to {name}")
        else:
            print("no frames received, nothing saved: check the wiring, port and baud rate")


if __name__ == "__main__":
    main()
