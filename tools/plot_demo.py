"""Plot the CSV written by the cruise control demo.

Usage:  python3 tools/plot_demo.py cruise_demo.csv
Output: cruise_demo.png

The event windows (uphill, brake, speed signal invalid) come from the "demo"
scenario in tools/simulation.py, which uses the same timing as src/main.c.
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # no window needed (works in WSL)
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from simulation import SCENARIOS  # noqa: E402

path = sys.argv[1] if len(sys.argv) > 1 else "cruise_demo.csv"
scenario = SCENARIOS["demo"]

t, speed, throttle, state = [], [], [], []
with open(path, newline="") as f:
    for row in csv.DictReader(f):
        t.append(float(row["time_s"]))
        speed.append(float(row["speed_kmh"]))
        throttle.append(float(row["throttle_pct"]))
        state.append(row["state"])

# Target speed: the speed when the controller became ACTIVE, shown only while ACTIVE
target, held = [], None
for v, s in zip(speed, state):
    if s == "ACTIVE":
        if held is None:
            held = v
        target.append(held)
    else:
        held = None
        target.append(math.nan)

fig, (ax1, ax2, ax3) = plt.subplots(
    3, 1, sharex=True, figsize=(10, 8),
    gridspec_kw={"height_ratios": [3, 2, 1.4]})

ax1.plot(t, speed, lw=2, color="tab:blue", label="Vehicle speed")
ax1.plot(t, target, "--", lw=1.6, color="tab:red", label="Target (while ACTIVE)")
ax1.set_ylabel("Speed [km/h]")
ax1.legend(loc="lower left")

ax2.plot(t, throttle, lw=2, color="tab:orange")
ax2.axhline(100, ls=":", color="gray", lw=1)
ax2.set_ylabel("Throttle request [%]")

levels = {"OFF": 0, "STANDBY": 1, "ACTIVE": 2, "FAULT": 3}
ax3.step(t, [levels[s] for s in state], where="post", lw=2, color="tab:green")
ax3.set_yticks(list(levels.values()))
ax3.set_yticklabels(list(levels.keys()))
ax3.set_ylim(-0.5, 3.5)
ax3.set_ylabel("State")
ax3.set_xlabel("Time [s]")

for ax in (ax1, ax2, ax3):
    ax.grid(True, alpha=0.4)

# Mark the events of the scenario on all three plots, label them on the speed plot
events = [
    (scenario.uphill, "uphill", "tab:brown"),
    (scenario.brake, "brake", "tab:red"),
    (scenario.fault, "speed signal invalid", "black"),
]
for window, label, color in events:
    if window is None:
        continue
    start, end = window[0], window[1]
    for ax in (ax1, ax2, ax3):
        ax.axvspan(start, end, color=color, alpha=0.12)
    ax1.text(start, 1.02, label, transform=ax1.get_xaxis_transform(),
             fontsize=8, color=color, ha="left", va="bottom")

fig.suptitle("Cruise control demo: " + scenario.description, fontsize=11)
fig.tight_layout()
fig.savefig("cruise_demo.png", dpi=150)
print("saved cruise_demo.png")
