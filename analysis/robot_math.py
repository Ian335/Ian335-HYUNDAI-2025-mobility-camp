"""Kinematics behind the tuned constants in hyundai_mobility_2025_main.py.

Lengths are in wheel radii, so no tape measure is needed: the ratio of track
width to wheel radius comes out of the turn calibration itself.

    python analysis/robot_math.py [--plot]
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

CAMP = dict(gain=5, speed=200, spin=205, pivot=415, park=[(200, -1, 0), (300, -1, -1), (200, 0, -1)])
TUNED = dict(gain=2, speed=500, spin=200, pivot=370,
             park=[(300, -1, 0), (280, -1, -1), (300, 0, -1), (185, 1, 1)])
PARK_OUT = [(185, -1, -1), (300, 0, 1), (280, 1, 1), (300, 1, 0)]
TARGET, DARK, BRIGHT, NO_LOAD = 50, 30, 90, 175 * 6     # reflectance %, deg/s


def ratio_from_spin(deg):
    return deg / 45          # both wheels turn, r*wheel = (b/2)*90 deg


def ratio_from_pivot(deg):
    return deg / 90          # one wheel turns, r*wheel = b*90 deg


def drive(moves, ratio, pose=(0.0, 0.0, 0.0), n=60):
    """Integrate a differential drive exactly along each arc."""
    x, y, h = pose
    path = [(x, y, h)]
    for deg, left, right in moves:
        for _ in range(n):
            l, r = np.radians(deg) * left / n, np.radians(deg) * right / n
            s, dh = (l + r) / 2, (r - l) / ratio
            chord = s if abs(dh) < 1e-12 else s * np.sin(dh / 2) / (dh / 2)
            x += chord * np.cos(h + dh / 2)
            y += chord * np.sin(h + dh / 2)
            h += dh
            path.append((x, y, h))
    return np.array(path)


if __name__ == "__main__":
    b = np.mean([ratio_from_spin(CAMP["spin"]), ratio_from_pivot(CAMP["pivot"]), ratio_from_spin(TUNED["spin"])])
    print("track / wheel radius")
    print(f"  camp spin {ratio_from_spin(205):.2f}, camp pivot {ratio_from_pivot(415):.2f}, "
          f"tuned spin {ratio_from_spin(200):.2f}, mean {b:.2f}")
    print(f"  tuned pivot turns {370 / b:.0f} deg")

    print("line following")
    for name, c in (("camp", CAMP), ("tuned", TUNED)):
        lo, hi = c["gain"] * (DARK - TARGET), c["gain"] * (BRIGHT - TARGET)
        print(f"  {name:<6} gain {c['gain']}, {c['speed']} deg/s: steering {lo:+d} to {hi:+d}, "
              f"gain x speed {c['gain'] * c['speed']}, {100 * c['speed'] / NO_LOAD:.0f} % of no-load speed")

    print("parking")
    for name, c in (("camp", CAMP), ("tuned", TUNED)):
        p = drive(c["park"], b)
        peak = np.degrees(np.abs(p[:, 2]).max())
        print(f"  {name:<6} turns {peak:.0f} deg, moves {abs(p[-1, 1]):.2f} radii sideways "
              f"({abs(p[-1, 1]) / b:.2f} track widths), final heading {np.degrees(p[-1, 2]):+.1f} deg")
    end = drive(TUNED["park"], b)[-1]
    back = drive(PARK_OUT, b, tuple(end))[-1]
    print(f"  after parking out, distance from the start pose {np.hypot(*back[:2]):.1e} radii")

    if "--plot" in sys.argv:
        import matplotlib.pyplot as plt
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.6, 3.9), dpi=170, width_ratios=[1, 1.25])
        e = np.linspace(DARK - TARGET, BRIGHT - TARGET, 200)
        for c, col, lab in ((CAMP, "#8a8a8a", "camp: gain 5, 200°/s"), (TUNED, "#257de0", "tuned: gain 2, 500°/s")):
            a1.plot(e + TARGET, np.clip(c["gain"] * e, -100, 100), color=col, lw=2, label=lab)
        a1.set(xlabel="Reflected light (%)", ylabel="Steering command", ylim=(-115, 115))
        a1.axhline(0, color="#ccc", lw=1, zorder=0)
        a1.text(88, 104, "limit", ha="right", fontsize=9, color="#555")
        a1.legend(frameon=False, loc="lower right", fontsize=9)
        for c, col, lab in ((CAMP, "#8a8a8a", "camp example"), (TUNED, "#257de0", "tuned")):
            p = drive(c["park"], b) / b
            a2.plot(p[:, 0], p[:, 1], color=col, lw=2, label=lab)
            for q in (p[0], p[-1]):
                th = q[2] * b
                L, W = .95, .5
                box = np.array([[-L/2, -W], [L/2, -W], [L/2, W], [-L/2, W], [-L/2, -W]])
                R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                bx = box @ R.T + q[:2]
                a2.plot(bx[:, 0], bx[:, 1], color=col, lw=1, alpha=.7)
        a2.set(xlabel="Along the road (track widths)", ylabel="Sideways (track widths)", aspect="equal")
        a2.legend(frameon=False, loc="best", fontsize=9)
        for a in (a1, a2):
            a.spines[["top", "right"]].set_visible(False)
        fig.tight_layout()
        fig.savefig(ROOT / "images/tuning.png")
