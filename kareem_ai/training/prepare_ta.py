"""Shrink the public Thermal Anomalies (TA) dataset to MLX90640 size (32 x 24).

Usage:  python3 prepare_ta.py   (run from kareem_ai/training/; needs numpy and pillow)
Input:  data/ta_raw/unzipped/TA dataset/Thermal images (ours)/{train,valid}
Output: data/ta_32x24.npz and data/ta_32x24_summary.json

IMPORTANT: these are JPEG pictures from FLIR/Seek cameras. A pixel value is
BRIGHTNESS (0-255), not temperature: the camera stretches every picture so the
hottest thing is white, whatever its real temperature. So this data can teach
"what does a hot spot LOOK like in a real scene", but it cannot be used to test
temperature thresholds like 60 C.

Label: the dataset gives YOLO boxes around heat anomalies. A picture with at
least one box -> hazard 1, a picture with no box -> hazard 0.
"""
import glob
import json
import os
import numpy as np
from PIL import Image

ROOT = "data/ta_raw/unzipped/TA dataset/Thermal images (ours)"
ROWS, COLS = 24, 32


def shrink(path):
    """Grey picture -> 24 x 32 by averaging blocks (like a big sensor pixel does)."""
    img = Image.open(path).convert("L")
    return np.asarray(img.resize((COLS, ROWS), Image.BOX), dtype=np.float32), img.size


def main():
    frames, hazard, part, names, n_boxes, box_px = [], [], [], [], [], []
    skipped = 0
    for split in ("train", "valid"):
        for p in sorted(glob.glob(f"{ROOT}/{split}/images/*.jpeg")):
            stem = os.path.splitext(os.path.basename(p))[0]
            lab = f"{ROOT}/{split}/labels/{stem}.txt"
            if not os.path.exists(lab):
                skipped += 1
                continue
            boxes = [ln.split() for ln in open(lab) if ln.strip()]
            f, _ = shrink(p)
            if f.std() < 1.0:                       # blank picture: nothing to learn
                skipped += 1
                continue
            frames.append(f); hazard.append(int(len(boxes) > 0))
            part.append(split); names.append(stem); n_boxes.append(len(boxes))
            # size of the biggest anomaly once shrunk, in MLX pixels
            box_px.append(max((float(b[3]) * COLS * float(b[4]) * ROWS for b in boxes), default=0.0))

    hazard = np.array(hazard); part = np.array(part); box_px = np.array(box_px)
    np.savez_compressed("data/ta_32x24.npz", frames=np.array(frames), hazard=hazard,
                        split=part, name=np.array(names), n_boxes=np.array(n_boxes),
                        biggest_box_px=box_px)
    summary = {
        "source": "TA dataset, Mendeley Data, doi 10.17632/pjh49p8c3r, CC BY-NC 4.0",
        "values": "brightness 0-255, NOT temperature",
        "kept": int(len(hazard)), "skipped": skipped,
        "per_split": {s: {"hazard": int(((part == s) & (hazard == 1)).sum()),
                          "no_hazard": int(((part == s) & (hazard == 0)).sum())}
                      for s in ("train", "valid")},
        "biggest_anomaly_in_mlx_pixels_median": round(float(np.median(box_px[hazard == 1])), 2),
        "share_of_anomalies_smaller_than_1_pixel": round(float((box_px[hazard == 1] < 1).mean()), 3),
    }
    json.dump(summary, open("data/ta_32x24_summary.json", "w"), indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
