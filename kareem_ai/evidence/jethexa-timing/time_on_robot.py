"""Real decision time of v3 on this computer. The heat pictures are simulated."""
import platform
import time
import numpy as np
from virtual_thermal import VirtualThermal, TARGETS
from thermal_core import clean_frame_v3

vt = VirtualThermal("BAB", seed=5)
frames = [vt.frame(t, d) for t in sorted(TARGETS) for d in (0.5, 1.0, 1.5, 2.0, 2.5) for _ in range(30)]
for f in frames[:20]:
    vt.model.is_hazard(clean_frame_v3(f)[0])          # warm up
ms = []
for f in frames:
    t0 = time.perf_counter()
    vt.model.is_hazard(clean_frame_v3(f)[0])
    ms.append(1000 * (time.perf_counter() - t0))
print("computer: {} python {} numpy {}".format(platform.machine(), platform.python_version(), np.__version__))
print("REAL TIMING: {} frames, clean + decide: median {:.1f} ms, 95% under {:.1f} ms, worst {:.1f} ms".format(
    len(ms), np.median(ms), np.percentile(ms, 95), max(ms)))
