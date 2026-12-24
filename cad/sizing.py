"""What the arm can lift, from the real part shapes, their print settings and bought-part weights.

Run build.py and export.py first. The two guesses, motor torque and gearbox
efficiency, are what the shoulder test is there to measure.
"""
import csv
from pathlib import Path
import numpy as np
import trimesh
from actuator import LARGE, MEDIUM, SMALL
from arm import L1, L2, TOOL
from assembly import frames

ROOT = Path(__file__).parent.parent
G = 9.81
USABLE = 0.22                                   # Nm per motor, moving, at 1.1 A on 12 V
HOLD = 0.31                                     # Nm per motor, standing still
EFF = {"shoulder": 0.80, "elbow": 0.80, "wrist": 0.90}
RATIO = {"shoulder": LARGE.ratio, "elbow": MEDIUM.ratio, "wrist": SMALL.ratio}
MOVE = 1.15                                     # margin for getting moving
STEEL = 7.85e-3
FASTENERS = 1.06


def load():
    grams = {}
    for r in csv.DictReader(open(ROOT / "docs" / "print-list.csv")):
        n = Path(r["file"]).stem
        n = n.rsplit("_x", 1)[0] if int(r["qty"]) > 1 else n
        grams[n] = float(r["grams_each"])
    alias = {"elbow_gearbox": "medium_gearbox_elbow", "base_gearbox": "medium_gearbox_base", "tilt_gearbox": "wrist_gearbox",
             "jaw_a": "jaw", "jaw_b": "jaw", "grip_lid_a": "grip_lid", "grip_lid_b": "grip_lid"}
    kind = {"shoulder": "shoulder", "elbow": "medium", "base": "medium", "tilt": "wrist"}
    last = {"shoulder": "2", "medium": "2", "wrist": "1"}
    out = []
    for f in sorted((ROOT / "build").glob("*.ply")):
        g, n = f.stem.split("__")
        t = trimesh.load(f, process=False)
        c = t.bounds.mean(axis=0) if "motor" in n and "flange" not in n else t.center_mass
        base = n.split("_")[0]
        if n in ("shoulder_motor", "elbow_motor", "base_motor", "tilt_motor", "roll_motor"):
            m = 280
        elif "bearing_" in n:
            m = 24 if base == "tilt" else 52
        elif "_needle" in n:
            m = 2
        elif "_pin" in n:
            m = t.volume * STEEL
        elif n in grams or n in alias:
            m = grams[alias.get(n, n)]
        elif base in kind:
            k, rest = kind[base], n[len(base) + 1:].split("_")[0]
            if rest.startswith("carrier"):
                key = f"{k}_output" if rest[-1] == last[k] else f"{k}_carrier_1"
            elif rest.startswith("planet"):
                key = f"{k}_planet" + ("" if k == "wrist" else f"_{rest[-1]}")
            else:
                key = {"sun": f"{k}_sun", "spacer": "bearing_spacer_6810", "sleeve": "journal_sleeve_6810"}[rest]
            m = grams[key]
        else:
            raise SystemExit(f"no weight for {n}")
        out.append((g, n, m / 1000 * FASTENERS, c))
    out.append(("wrist", "bearing", 0.024, np.array([39, 0, 0])))
    out.append(("grip", "servo", 0.014, np.array([65, 0, 0])))
    out.append(("fore", "cables", 0.06, np.array([100, 0, 0])))
    out.append(("upper", "cables", 0.07, np.array([100, 0, 60])))
    return out


def moments(parts, payload, pose):
    F = frames(**pose)
    p = lambda g, c: (F[g] @ np.append(c, 1))[:3]
    items = [(g, m, p(g, c)) for g, _, m, c in parts] + [("grip", payload, p("grip", [TOOL - 12, 0, 0]))]
    after = {"shoulder": ("upper", ["upper", "fore", "wrist", "grip"]), "elbow": ("fore", ["fore", "wrist", "grip"]),
             "wrist": ("wrist", ["wrist", "grip"])}
    return {j: abs(sum(m * G * (x[0] - p(g0, [0, 0, 0])[0]) / 1000 for g, m, x in items if g in gs)) for j, (g0, gs) in after.items()}


def limit(j, torque=USABLE, move=MOVE):
    return torque * RATIO[j] * EFF[j] / move


def payload(parts, pose, reach_only=False):
    best = None
    for w in np.arange(0, 3, 0.01):
        t = moments(parts, w, pose)
        over = [j for j in t if t[j] > limit(j)]
        if over:
            return best, over[0], t
        best = w
    return best, "-", t


if __name__ == "__main__":
    P = load()
    by = {}
    for g, n, m, c in P:
        by[g] = by.get(g, 0) + m
    print("weights (kg):", {k: round(float(v), 2) for k, v in by.items()}, "moving above the base", round(sum(v for k, v in by.items() if k != "base"), 2), "total", round(sum(by.values()), 2))
    print("limits moving (Nm):", {j: round(limit(j), 1) for j in RATIO})
    light = [(g, n, 0.140 * FASTENERS, c + [8.5, 0, 0]) if n == "roll_motor" else (g, n, m, c) for g, n, m, c in P]
    POSES = (("straight out, 550 mm", dict(shoulder=90)), ("elbow bent, 420 mm", dict(shoulder=30, elbow=70, wrist=-10)),
                       ("close in, 300 mm", dict(shoulder=0, elbow=110, wrist=-20)))
    for name, pose in POSES:
        w, why, t = payload(P, pose)
        F = frames(**pose)
        r = (F["grip"] @ [TOOL, 0, 0, 1])[0]
        e = moments(P, 0, pose)
        print(f"{name}: reach {r:.0f} mm, payload", "none" if w is None else f"{w*1000:.0f} g", "limited by", why, "| empty arm needs", {j: round(float(v), 1) for j, v in e.items()})
    print("with a 23 mm, 140 g motor for the wrist roll:", {name: f"{payload(light, pose)[0] * 1000:.0f} g" for name, pose in POSES})
