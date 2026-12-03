# How training and testing were separated

All data is SIMULATED. Code: `training/train_v3.py`.

Training: 16,000 rooms, seed 1601. Validation (cut-off only): 20,000 rooms, seed 1702. Test (results only): 10,000 rooms, seed 1703.

In one sentence: we split by room, not by frame; training, validation and test are different simulated rooms, and the cut-off comes from validation rooms only.

Both frames of a room stay in one set. v1 was split by scene (overlap 0). Different simulated rooms can still look almost the same, especially empty rooms. This is the simulator, not leakage, but it makes scores optimistic.

## What we checked (verdict: no leakage found)

- Same forest settings in every version; no tuning.
- Rebuild gave the same cut-off 0.2336 and TP 6771, FP 1966, FN 358, TN 10802.
- 0 duplicate feature rows or room setups across sets.
- Nearest-neighbour medians: test-to-train 0.0372, train-to-other-room 0.0356, same-room sibling 0.0093.
- Frame vs room split (one split): AUC 0.977 vs 0.976.

## Limits

- The equal-test-miss false-alarm table uses test labels: diagnostic only.
- Earlier test results were seen during v1 to v3, and the files cannot prove v3 was scored on its test rooms only once (small risk).
- The 95% interval ignores retraining and the reality gap.
- Demo targets and the 1 m limit were set after v3.
- v3 detects heat, not danger.
- One simulator: no real-world claim.
