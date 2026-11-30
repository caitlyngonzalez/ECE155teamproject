"""Plot a sim.cpp run (or a real ride log with the same columns).

Usage:  python3 plot.py stand.csv
Prints rise time / overshoot for each current step and saves <name>.png.
"""
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = sys.argv[1]
d = np.genfromtxt(path, delimiter=",", names=True)
t = d["t"]

# Step metrics for every jump in i_ref
jumps = np.where(np.abs(np.diff(d["i_ref"])) > 1.0)[0]
for j in jumps:
    t0, r0, r1 = t[j + 1], d["i_ref"][j], d["i_ref"][j + 1]
    w = (t >= t0) & (t < t0 + 2.0)
    y = d["i_batt"][w]
    tt = t[w] - t0
    step = r1 - r0
    frac = (y - r0) / step
    rise = tt[np.argmax(frac >= 0.9)] if np.any(frac >= 0.9) else float("nan")
    over = max(0.0, (frac.max() - 1.0) * 100) if step > 0 else max(0.0, (-frac.min()) * 100)
    print(f"step {r0:.1f} -> {r1:.1f} A at t={t0:.2f}s: rise(90%)={rise:.3f}s overshoot={over:.1f}%")

fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
ax[0].plot(t, d["i_ref"], label="i_ref")
ax[0].plot(t, d["i_batt"], label="measured (INA260)", alpha=0.8)
ax[0].set_ylabel("current (A)"); ax[0].legend()
ax[1].plot(t, d["throttle"]); ax[1].set_ylabel("throttle (0-1)")
ax[2].plot(t, d["speed_kmh"], label="speed (km/h)")
if d["grade_pct"].max() > 0:
    ax[2].plot(t, d["grade_pct"], label="grade (%)")
ax[2].set_ylabel("speed / grade"); ax[2].set_xlabel("time (s)"); ax[2].legend()
fig.tight_layout()
out = path.rsplit(".", 1)[0] + ".png"
fig.savefig(out, dpi=110)
print("saved", out)
