"""Build the dataset: generate -> clean -> label -> split.

Usage:  .venv/bin/python make_dataset.py
Output: data/sim_v1.npz  and  data/sim_v1_summary.json

The split is done by SCENE, not by frame. Frames from one scene look almost
the same, so putting some in train and some in test would be cheating
(data leakage) and would make the scores look better than they are.
"""
import json
import os
import numpy as np

import mlx_sim
from thermal_core import clean_frame, features

SEED = 401
N_SCENES = 3000
FRAMES_PER_SCENE = 4
CLASS_MIX = [0.25, 0.20, 0.20, 0.20, 0.15]     # normal, person, warm, overheat, fire
SPLIT = {"train": 0.70, "val": 0.15, "test": 0.15}


def main():
    rng = np.random.default_rng(SEED)
    frames, feats, cls, scene_id, dist, size, true_t, lens = ([] for _ in range(8))
    dropped = repaired = 0

    for s in range(N_SCENES):
        c = int(rng.choice(5, p=CLASS_MIX))
        ln = "BAA" if rng.random() < 0.5 else "BAB"
        scene = mlx_sim.make_scene(rng, c, ln)
        for _ in range(FRAMES_PER_SCENE):
            raw = mlx_sim.add_defects(rng, mlx_sim.render(rng, scene))
            f, ok = clean_frame(raw)
            if not ok:
                dropped += 1
                continue
            if not np.array_equal(np.nan_to_num(raw, nan=-999), f):
                repaired += 1
            frames.append(f); feats.append(features(f)); cls.append(c)
            scene_id.append(s); dist.append(scene["distance_m"])
            size.append(scene["size_cm"]); true_t.append(scene["true_temp_c"])
            lens.append(ln)

    cls = np.array(cls); scene_id = np.array(scene_id)

    # split by scene, keeping the class mix the same in each part
    part = np.empty(len(cls), dtype="U5")
    for c in range(5):
        ids = np.unique(scene_id[cls == c])
        rng.shuffle(ids)
        a = int(len(ids) * SPLIT["train"]); b = a + int(len(ids) * SPLIT["val"])
        for name, chunk in (("train", ids[:a]), ("val", ids[a:b]), ("test", ids[b:])):
            part[np.isin(scene_id, chunk)] = name

    os.makedirs("data", exist_ok=True)
    np.savez_compressed(
        "data/sim_v1.npz",
        frames=np.array(frames, dtype=np.float32), features=np.array(feats),
        cls=cls, hazard=(cls >= mlx_sim.HAZARD_FROM).astype(np.int8),
        scene_id=scene_id, split=part, lens=np.array(lens),
        distance_m=np.array(dist), size_cm=np.array(size), true_temp_c=np.array(true_t),
    )
    summary = {
        "source": "SIMULATED MLX90640 frames (mlx_sim.py), not real sensor data",
        "seed": SEED, "scenes": N_SCENES, "frames_kept": int(len(cls)),
        "frames_dropped_bad_read": dropped, "frames_with_repaired_pixels": repaired,
        "per_split": {p: {mlx_sim.CLASSES[c]: int(((part == p) & (cls == c)).sum())
                          for c in range(5)} for p in SPLIT},
        "scene_overlap_between_splits": int(len(
            set(scene_id[part == "train"]) & set(scene_id[part == "test"]))),
    }
    json.dump(summary, open("data/sim_v1_summary.json", "w"), indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
