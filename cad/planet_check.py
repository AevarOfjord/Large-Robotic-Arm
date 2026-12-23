"""Rolls every planetary stage through a tooth cycle and looks for overlap and play."""
from itertools import product
import numpy as np
from shapely import affinity
from gears import gear, ring_gear, place
from actuator import FITS, S, STAGES, THIN


def solve(m, s, p, r, a):
    """Planet rotation meshing with a ring space at angle 0, for a planet at orbit angle a (deg)."""
    # start at orbit 0 with a planet tooth on +X, then roll round the ring to a
    return 180 / p + a - a * r / p


if __name__ == "__main__":
    bad = 0
    for (name, (m, s, p, r)), fit in product(STAGES.items(), FITS):
        assert (s + r) % 3 == 0 and r == s + 2 * p
        c = m * (s + p) / 2
        ring = ring_gear(r, p, m, -S, THIN)
        pl = gear(p, m, -S, FITS[fit][0])
        sun = gear(s, m, S, THIN)
        worst, play = 0, []
        for f in np.linspace(0, 1, 13):
            carrier = f * 360 / r * 2
            polys = []
            for k in range(3):
                a = 120 * k + carrier
                polys.append(affinity.translate(affinity.rotate(pl, solve(m, s, p, r, a), origin=(0, 0)),
                                                c * np.cos(np.radians(a)), c * np.sin(np.radians(a))))
            sun0 = carrier * (1 + r / s)
            # sun phase: search the tooth pitch once, then follow the ratio
            if f == 0:
                best = min(np.linspace(0, 360 / s, 121), key=lambda d: sum(place(sun, d).intersection(q).area for q in polys))
            S_ = place(sun, best + sun0)
            ov = sum(q.difference(ring).area for q in polys) + sum(S_.intersection(q).area for q in polys)
            worst = max(worst, ov)
            # play: turn planet 0 about its own axis both ways against the ring
            q = polys[0]
            ctr = (c * np.cos(np.radians(carrier)), c * np.sin(np.radians(carrier)))
            tot = 0
            for sg in (1, -1):
                lo, hi = 0, 4.0
                for _ in range(12):
                    mid = (lo + hi) / 2
                    if affinity.rotate(q, sg * mid, origin=ctr).difference(ring).area > 1e-3:
                        hi = mid
                    else:
                        lo = mid
                tot += lo
            play.append(np.radians(tot) * m * p / 2)
        gap = c * np.sqrt(3) - 2 * m * (p / 2 + 1 - S)
        ok = worst < 0.02 and gap > 0.5 and 0.015 < max(play) < 0.6
        bad += not ok
        print("ok  " if ok else "FAIL", f"{name}, fit {fit}: ratio {1 + r / s:g}, overlap {worst:.4f} mm2, ring play {max(play):.2f} mm, planet gap {gap:.1f} mm, sun phase {best:.2f}")
    raise SystemExit(bad)
