#!/usr/bin/env python3
"""Check the surface-angle estimator used in firmware/gimbal_board/gimbal_board.ino.

The gimbal board reads a 4x4 range image from a VL53L5CX time-of-flight sensor, averages each
column (and row), and turns the differences into a pitch (and yaw) angle of the surface in front of
the camera with the same weights and signs as the firmware:

    angle = (1/4) * sum_i  s_i * atan2(mean_col[i] - mean_range, mean_range * w_i)

Here that formula is run on synthetic range images of a flat wall tilted by a known angle,
so the estimator's gain and linearity can be seen. Model assumptions: square 45 deg field of view
split into 4 equal zones per axis (VL53L5CX datasheet), each zone's range = mean distance along its
rays, no noise. This is a model check, not flight data.

Usage: python3 tools/tof_angle_check.py  ->  docs/media/tof_angle_check.png
"""
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

W = np.array([0.411421, 0.13165, 0.13165, 0.411421])   # regression_weights (firmware)
S = np.array([1.0, 1.0, -1.0, -1.0])                    # regression_signs (firmware)


def zone_ranges(tilt_deg, dist=2.0, fov_deg=45.0, n=4, sub=16):
    """Mean range of each of n zone columns for a wall at `dist` tilted by `tilt_deg`."""
    tilt = np.radians(tilt_deg)
    edges = np.radians(np.linspace(-fov_deg / 2, fov_deg / 2, n + 1))
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        phi = np.linspace(a, b, sub + 2)[1:-1]
        out.append(np.mean(dist / np.cos(phi - tilt)))
    return np.array(out)


def estimate(cols):
    m = cols.mean()
    return np.sum(S * np.degrees(np.arctan2(cols - m, m * W))) / 4.0


true = np.linspace(-25, 25, 101)
est = np.array([estimate(zone_ranges(t)) for t in true])
gain = np.polyfit(true, est, 1)[0]

BG, FG, AMBER, CYAN, GRID = "#07111D", "#DCE6F0", "#F2A900", "#4CC3E8", "#22344A"
plt.rcParams.update({"text.color": FG, "axes.labelcolor": FG, "xtick.color": FG,
                     "ytick.color": FG, "axes.edgecolor": GRID, "font.size": 11})
fig, ax = plt.subplots(figsize=(8, 4.6), facecolor=BG)
ax.set_facecolor(BG)
ax.plot(true, true, color="#7F93A8", lw=1.4, ls="--", label="ideal (estimate = true)")
ax.plot(true, est, color=AMBER, lw=2.4, label=f"firmware estimator, 4×4 zones, 45° FoV  (slope {gain:.2f})")
for d in (0.5, 3.5):
    e = np.array([estimate(zone_ranges(t, dist=d)) for t in true])
    ax.plot(true, e, color=CYAN, lw=1, alpha=0.7, ls=":")
ax.plot([], [], color=CYAN, lw=1, ls=":", label="same at 0.5 m and 3.5 m (range-independent)")
ax.set_xlabel("true surface tilt [deg]")
ax.set_ylabel("estimated tilt [deg]")
ax.set_title("ToF surface-angle estimator on a synthetic tilted wall", color=FG, fontsize=12)
ax.grid(color=GRID, lw=0.6)
ax.legend(facecolor=BG, edgecolor=GRID, labelcolor=FG, fontsize=9.5, loc="upper left")
fig.tight_layout()
out = pathlib.Path(__file__).resolve().parents[1] / "docs" / "media" / "tof_angle_check.png"
fig.savefig(out, dpi=150, facecolor=BG)
print(f"slope = {gain:.3f}  ->  {out}")
