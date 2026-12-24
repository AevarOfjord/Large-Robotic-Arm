"""Load tests for the 3D Builds stress solver, one JSON file per part and situation.

python load_tests.py PROJECT      writes PROJECT/*.test.txt
Then run the 3D Builds command with --test all.

Pass marks were set before the first run: 3 for loads that come back every move
or stay for hours, 2 for a motor pushing with all it has against something solid.
"""
import json
import math
import sys
from pathlib import Path
import numpy as np
import actuator as act
import arm
from actuator import LARGE, MEDIUM, SMALL
from arm import L1, L2
from sizing import HOLD, G, frames, load
from shapes import FIT, FITS, THIN, polar, ring

H = -arm.TABLE_Y
PAYLOAD = 0.290
LONG, SHORT = "100 h", 0
AGAIN, STALL = 3, 2
# Motor torque with no losses at all, so the parts can never see more from the motors.
MAX = {"base": HOLD * MEDIUM.ratio, "shoulder": HOLD * LARGE.ratio, "elbow": HOLD * MEDIUM.ratio, "tilt": HOLD * SMALL.ratio}


# Torque each output holds with the payload straight out, from sizing.py, rounded up
WORK = {"shoulder": 9.7, "elbow": 3.9, "tilt": 0.8}
UNEVEN = 1.5          # one planet carries this much more than its third


def flank(z, m, shift, thin=THIN):
    """Middle of the small face near the top of a tooth's working side: (radius, degrees), and the tooth pitch."""
    from gears import gear
    rp = z * m / 2
    P = [(math.hypot(*p), math.degrees(math.atan2(p[1], p[0]))) for p in gear(z, m, shift, thin).exterior.coords]
    P = sorted(p for p in P if 0 < p[1] < 180 / z)
    want = rp + 0.35 * m + shift * m / 2
    for a, b in zip(P, P[1:]):
        if a[0] <= want < b[0]:
            u, v = polar(*a), polar(*b)
            return ((u[0] + v[0]) / 2, (u[1] + v[1]) / 2)


def outboard(names):
    """Weight in N and centre, straight out with the payload held, in 3D Builds axes from the shoulder."""
    F = frames(shoulder=90)
    it = [(m, (F[g] @ np.append(c, 1))[:3]) for g, n, m, c in load() if names(g, n)]
    it.append((PAYLOAD, np.array([L1 + L2 + arm.TOOL, 0, 0])))
    M = sum(m for m, _ in it)
    c = sum(m * c for m, c in it) / M
    return M * G, np.array([c[0], -c[2], c[1]])


r1 = lambda v: [round(float(x), 3) for x in v]


def xz(p, y):
    return r1([p[0], y, p[1]])


def head(p, k=4.0):
    """A point on the ring under a screw head."""
    return (p[0] + k * math.cos(1.2), p[1] + k * math.sin(1.2))


def tests():
    T = {}
    down = [0, 0, -1]

    def add(name, title, body, clamps, forces, target, seconds, deps, **k):
        for f in forces:
            f["supports"] = False       # each is a load, none stands in for a support
        T[name] = dict(title=title, format="2.0", body=body, target=target, seconds=seconds, down=down,
                       clamps=clamps, forces=forces, dependsOn=deps, **k)

    s6 = ring(17, 6, act.OUT_START); d2 = ring(17, 2, act.OUT_START + 30)
    hy = -(arm.UZ[2] - 0.01)
    my = -(arm.UZ[1] + arm.UZ[2]) / 2
    at_shoulder = [{"name": "Output screws", "faces": [xz(head(p), hy) for p in s6]},
                   {"name": "Dowels", "faces": [xz(p, my) for p in d2]},
                   # the screws pull the link against the end of the output shaft
                   {"name": "Shaft end", "faces": [xz((8, 5), -arm.UZ[1])], "rests": True, "between": {"x": [-24, 24], "z": [-24, 24]}}]
    at_elbow = [xz(head((p[0] + L1, p[1])), hy) for p in s6]

    # ---- upper arm
    w, c = outboard(lambda g, n: g in ("fore", "wrist", "grip"))
    add("upper_hold", "Upper arm: full reach", "upper_link", at_shoulder,
        [{"name": "Forearm and load", "faces": at_elbow, "newtons": r1([0, 0, -w]), "through": r1(c)}], AGAIN, LONG,
        ["fore_upper", "wrist_body", "roll_hub", "elbow_motor", "tilt_motor", "roll_motor"], maxDeflection_mm=2)
    f = MAX["shoulder"] / (L1 + L2 + arm.TOOL) * 1000
    add("upper_stall", "Upper arm: jammed", "upper_link", at_shoulder,
        [{"name": "Hand is stuck", "faces": at_elbow, "newtons": r1([0, 0, f]), "through": [L1 + L2 + arm.TOOL, 0, 0]}], STALL, SHORT, ["fore_upper", "roll_hub"])
    f = MAX["base"] / (L1 + L2 + arm.TOOL) * 1000
    add("upper_side", "Upper arm: side push", "upper_link", at_shoulder,
        [{"name": "Hand is stuck", "faces": at_elbow, "newtons": r1([0, f, 0]), "through": [L1 + L2 + arm.TOOL, 0, 0]}], STALL, SHORT, ["fore_upper", "roll_hub"])

    def push(st, q_moving_end, r, newton):
        """Unit push on a radial face at that angle, turning towards larger angles."""
        a = math.radians(q_moving_end)
        return np.array([-math.sin(a), math.cos(a)]) * newton

    # ---- end stops of the shoulder and elbow
    for tag, st, inst, x in (("shoulder", arm.SH_STOP, "shoulder_stop", 0), ("elbow", arm.EL_STOP, "elbow_stop", L1)):
        a, b, _ = arm.stops(**st)
        rl = sum(arm.fixed_r(st)) / 2
        F = MAX[tag] / rl * 1000
        p = polar(rl, a); d = push(st, a, rl, F)
        cap = arm.CAPZ
        add(f"{tag}_stop", f"{tag.capitalize()} end stop", inst,
            [{"name": "Screws", "faces": [xz(q, -(cap + 4)) for q in arm.stop_screws(st)]},
             {"name": "On the cap", "faces": [xz(polar(rl, (a + b) / 2 + 5), -cap)], "rests": True}],
            [{"name": "Arm hits the stop", "faces": [xz(p, -(cap + 6.3))], "newtons": xz(d, 0)}], STALL, SHORT, ["upper_link"])
        lo = st["mu"] - st["half_moving"]
        p = polar(rl, lo); d = push(st, lo, rl, F)
        add(f"{tag}_lug", f"{tag.capitalize()} stop lug", "upper_link",
            at_shoulder if tag == "shoulder" else [{"name": "Output screws", "faces": at_elbow}],
            [{"name": "Hits the stop", "faces": [xz((p[0] + x, p[1]), -(cap + 8))], "newtons": xz(d, 0)}], STALL, SHORT, [inst])

    # ---- wrist end stop, on the collar whose floor is thinned for the cables
    import hardware as hw
    st = arm.TI_STOP
    a, b, _ = arm.stops(**st)
    rl = sum(arm.TI_LUG) / 2
    F = MAX["tilt"] / rl * 1000
    C = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)
    m = hw.frame((L2, 0, arm.TILT_FACE))
    at = lambda p, h: r1(C @ (m @ [p[0], p[1], h, 1])[:3])
    d = push(st, a, rl, F)
    add("tilt_stop", "Wrist end stop", "tilt_collar",
        [{"name": f"Screw {i + 1}", "faces": [at(head(q, 2.45), arm.TI_PLATE - 0.875)],   # on the cone under the countersunk head
         
          "between": {"x": sorted(at((q[0] + e, 0), 0)[0] for e in (-3, 3)), "z": sorted(at((0, q[1] + e), 0)[2] for e in (-3, 3))}} for i, q in enumerate(arm.COLLAR_SCREWS)] +
        [{"name": "On the cap", "faces": [at((0, 28), 0)], "rests": True}],
        [{"name": "Wrist hits the stop", "faces": [at(polar(rl, a), 8)], "newtons": r1(C @ m[:3, :3] @ [d[0], d[1], 0])}], STALL, SHORT, ["wrist_body"])

    lo = 180 + arm.T_HALF                  # the end of the moving lug that comes round to the stop
    p, d = polar(rl, lo), push(st, lo, rl, F)
    R = lambda p, h: r1(C @ [p[0], p[1], h])
    add("tilt_lug", "Wrist stop lug", "wrist_body",
        [{"name": f"Output screw {i + 1}", "faces": [R(head(q, 2.45), -22.375)]} for i, q in enumerate(ring(SMALL.bolt_r, 4, act.OUT_START))],
        [{"name": "Hits the stop", "faces": [R(p, -30)], "newtons": r1(C @ [d[0], d[1], 0])}], STALL, SHORT, ["tilt_collar"])

    # ---- outputs, in the gearbox's own axis
    for tag, size, body in (("shoulder", LARGE, "shoulder_output"), ("elbow", MEDIUM, "elbow_output"), ("tilt", SMALL, "tilt_output")):
        zs, b1, b2, fc, e = size.z()
        i = len(size.stages) - 1
        a, b, c0, c1 = zs[i]
        rp = act.dist(size.stages[i])
        n = 6 if size is not SMALL else 4
        cl = [{"name": "Screw inserts", "faces": [r1([*q, e - 5]) for q in ring(size.bolt_r, n, act.OUT_START)]}]
        if size is not SMALL:
            cl.append({"name": "Dowels", "faces": [r1([*q, e - 5]) for q in d2]})
        for kind, tq, target, secs in (("hold", WORK[tag], AGAIN, LONG), ("stall", MAX[tag], STALL, SHORT)):
            F = tq / (3 * rp) * 1000
            forces = []
            for k in range(3):
                an = math.radians(120 * k)
                q = polar(rp, 120 * k)
                forces.append({"name": f"Planet pin {k+1}", "faces": [r1([*q, (c0 + c1) / 2])], "newtons": r1([-F * math.sin(an), F * math.cos(an), 0]),
                               "through": r1([*q, (a + b) / 2])})
            add(f"{tag}_output_{kind}", f"{tag.capitalize()} output: {'working' if kind == 'hold' else 'jammed'}", body, cl, forces, target, secs, [])
            T[f"{tag}_output_{kind}"]["down"] = [0, 0, 0]

    # ---- last-stage teeth: a planet pushed by the sun on one side and the ring on the other, then the sun itself
    for tag, size in (("shoulder", LARGE), ("elbow", MEDIUM)):
        zs = size.z()[0]
        m, sn, pl, rg = size.stages[-1]
        mid = round((zs[1][0] + act.HUB + zs[1][1]) / 2, 3)
        c = act.dist(size.stages[-1])
        for kind, tq, target, secs in (("hold", WORK[tag], AGAIN, LONG), ("stall", MAX[tag], STALL, SHORT)):
            F = round(tq / (3 * c) * 1000 / 2 * UNEVEN, 1)
            word = "working" if kind == "hold" else "jammed"
            x, y = flank(pl, m, -act.S, FITS[FIT])
            add(f"{tag}_planet_{kind}", f"{tag.capitalize()} planet: {word}", f"{tag}_planet_2_0",
                [{"name": "Pin", "faces": [[0, 0, mid]]}],
                [{"name": "Sun tooth", "faces": [r1([x, y, mid])], "newtons": [0, F, 0]},
                 {"name": "Ring tooth", "faces": [r1([-x, y, mid])], "newtons": [0, F, 0]}], target, secs, [])
            T[f"{tag}_planet_{kind}"]["down"] = [0, 0, 0]
            x, y = flank(sn, m, act.S)
            forces = []
            for k in range(3):
                q = np.radians(120 * k); R = np.array([[math.cos(q), -math.sin(q)], [math.sin(q), math.cos(q)]])
                f = F if k == 0 else F / UNEVEN * (3 - UNEVEN) / 2         # the total stays what the motor gives
                forces.append({"name": f"Planet {k+1}", "faces": [r1([*(R @ [x, y]), mid])], "newtons": r1([*(R @ [0, f]), 0])})
            _, _, c0, c1 = zs[0]
            add(f"{tag}_sun_{kind}", f"{tag.capitalize()} inner sun: {word}", f"{tag}_carrier",
                [{"name": "Planet pins", "faces": [r1([*q, (c0 + c1) / 2]) for q in ring(act.dist(size.stages[0]), 3)]}],
                forces, target, secs, [])
            T[f"{tag}_sun_{kind}"]["down"] = [0, 0, 0]

    # ---- turret, turntable, deck: the arm tips them forward
    w, c = outboard(lambda g, n: g in ("upper", "fore", "wrist", "grip") or n.startswith("shoulder_"))
    yb = -arm.T_Z[1]
    add("turret_tip", "Turret: full reach", "turret",
        [{"name": "Turntable bolts", "faces": [r1([x, -z, arm.T_BOT + 4]) for x, z in arm.TURRET_BOLTS]}],
        [{"name": "Arm and load", "faces": [xz(polar(r, g), yb + 7) for r, g in arm.T_CAP], "newtons": r1([0, 0, -w]), "through": r1(c)}], AGAIN, LONG,
        ["upper_link", "fore_upper", "wrist_body", "roll_hub"])
    on_shaft = {"name": "Shaft end", "faces": [r1([8, 5, arm.TT_Y])], "rests": True, "between": {"x": [-24, 24], "y": [-24, 24]}}
    w, c = outboard(lambda g, n: g != "base" and not n.startswith(("base_", "turntable")))
    zt = arm.TT_Y                       # the turntable is drawn from the shoulder axis
    add("turntable_tip", "Turntable: full reach", "turntable",
        [{"name": "Output screws", "faces": [r1([*q, zt + 4]) for q in s6]}, {"name": "Dowels", "faces": [r1([*q, zt + 4]) for q in d2]}, on_shaft],
        [{"name": "Arm and load", "faces": [r1([x + 1.5, -z - 2.9, zt + 3.4]) for x, z in arm.TURRET_BOLTS], "newtons": r1([0, 0, -w]), "through": r1(c)}], AGAIN, LONG,
        ["turret", "upper_link", "fore_upper", "wrist_body", "roll_hub"])
    zd = arm.DECK_Y + H
    zs, b1, b2, fc, e = MEDIUM.z()
    q = polar(MEDIUM.bearing[1] / 2, 100)
    add("deck_tip", "Base deck: full reach", "deck",
        [{"name": "Pillar screws", "faces": [r1([*polar(arm.R_PIL, a), zd - 4.2]) for a in arm.PILLARS]},
         {"name": "On the shell", "faces": [r1([103, 10, zd - 5])], "rests": True, "between": {"x": [100, 110]}}],
        [{"name": "Bearings", "faces": [r1([*q, zd - fc + b1 + 6])], "newtons": r1([0, 0, -w]), "through": r1(c + [0, 0, H])}], AGAIN, LONG,
        ["turret", "upper_link", "fore_upper", "wrist_body", "roll_hub"])

    # ---- base end stop and its lug
    a, b, _ = arm.stops("base", 0, 1, arm.B_HALF)
    rb = sum(arm.STOP_B) / 2
    F = MAX["base"] / rb * 1000
    an = math.radians(a)
    add("base_stop", "Base end stop", "base_stop",
        [{"name": "Held in its pocket", "faces": [r1([*polar(rb, (a + b) / 2 + 5), zd - 2.4])]}],
        [{"name": "Arm hits the stop", "faces": [r1([*polar(rb, a), zd + 6])], "newtons": r1([-F * math.sin(an), F * math.cos(an), 0])}], STALL, SHORT, ["turntable"])
    an = math.radians(-arm.B_HALF)
    add("base_lug", "Base stop lug", "turntable",
        [{"name": "Output screws", "faces": [r1([*q, zt + 4]) for q in s6]}, {"name": "Dowels", "faces": [r1([*q, zt + 4]) for q in d2]}, on_shaft],
        [{"name": "Hits the stop", "faces": [r1([*polar(rb, -arm.B_HALF), zt - 8])], "newtons": r1([-F * math.sin(an), F * math.cos(an), 0])}], STALL, SHORT, ["base_stop"])

    # ---- forearm shells
    far = lambda g, n: g in ("wrist", "grip") or n.startswith("tilt_")
    w, c = outboard(lambda g, n: far(g, n) or n == "fore_lower")
    c = c - [L1, 0, 0]
    roof = -arm.AZ[2]
    deps = ["wrist_body", "roll_hub", "tilt_motor", "roll_motor"]
    add("fore_upper_hold", "Forearm top: full reach", "fore_upper",
        [{"name": "Elbow cap screws", "faces": [xz(polar(r, g), roof + 7) for r, g in arm.A_CAP],
          "between": {"y": [roof, roof + 13.5]}},             # as deep as an M3x16 reaches
         {"name": "Against the cap", "faces": [xz(polar(44, 60), roof)], "rests": True}],
        [{"name": "Wrist and load", "faces": [xz(p, -arm.AZ[1] - 7) for p in arm.A_JOIN], "newtons": r1([0, 0, -w]), "through": r1(c)}], AGAIN, LONG, deps)
    w, c = outboard(far)
    c = c - [L1, 0, 0]
    add("fore_lower_hold", "Forearm base: full reach", "fore_lower",
        [{"name": "Shell screws", "faces": [xz(head(p, 2.7), -(arm.AZ[1] - 6)) for p in arm.A_JOIN]},
         {"name": "Against the top shell", "faces": [xz((60, 44.5), -arm.AZ[1])], "rests": True}],
        [{"name": "Wrist and load", "faces": [xz(p, -arm.AZ[1] + 7) for p in arm.A_LID], "newtons": r1([0, 0, -w]), "through": r1(c)}], AGAIN, LONG, deps)

    # ---- gripper finger; MG90S 0.18 Nm on a 10 mm radius
    F = 0.18 / (arm.GM * arm.GT / 2) * 1000
    add("finger", "Gripper finger", "jaw_a",
        [{"name": "Slide", "faces": [[79, -15.271, 3], [87, -15.4, 15]]}],
        [{"name": "Grip", "faces": [[120.215, 3.667, -0.15], [125.387, 3.667, -1.6], [130.806, 3.667, -2.3]], "newtons": r1([0, 0, -F])}], AGAIN, LONG, ["servo", "grip_pinion"])
    del T["tilt_output_hold"]           # 3D Builds takes 30 tests; this one has the most to spare (6.7 against 3)
    return T


if __name__ == "__main__":
    for n, t in tests().items():
        (Path(sys.argv[1]) / f"{n}.test.txt").write_text(json.dumps(t, indent=1))
    print(len(tests()), "tests")
