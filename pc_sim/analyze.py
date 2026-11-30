"""Compare static vs dynamic assist from a road run.

Usage:  python3 analyze.py road.csv

First 30 s of the run = static assist, last 30 s = dynamic assist.
Prints Wh/km and average speed for each half, and the % energy savings.
"""
import sys
import numpy as np

d = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
t = d["t"]
v = d["speed_kmh"] / 3.6        # m/s
s = t < 30                      # first half = static, second half = dynamic


def km(mask):
    return np.trapezoid(v[mask], t[mask]) / 1000


wh30 = d["wh"][s][-1]
static = wh30 / km(s)
dynamic = (d["wh"][-1] - wh30) / km(~s)

print(f"static : {static:.2f} Wh/km   avg speed {d['speed_kmh'][s].mean():.1f} km/h")
print(f"dynamic: {dynamic:.2f} Wh/km   avg speed {d['speed_kmh'][~s].mean():.1f} km/h")
print(f"savings: {100 * (1 - dynamic / static):.0f}%")
