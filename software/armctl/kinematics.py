"""Where the gripper is for given joint angles, and the other way round.

x points forward, y left, z up from the table, in mm. `tilt` is the direction the
hand points: 0 is up, 90 is level, 180 is straight down.
"""
from dataclasses import dataclass, replace
from math import acos, atan2, cos, degrees, hypot, radians, sin


class Unreachable(ValueError):
    pass


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    tilt: float
    roll: float

    def moved(self, **delta):
        return replace(self, **{k: getattr(self, k) + v for k, v in delta.items()})


def wrap(a):
    return (a + 180) % 360 - 180


class Kinematics:
    def __init__(self, robot):
        g = robot.geometry
        self.h, self.l1, self.l2, self.l3 = (
            g["shoulder_height"], g["upper_arm"], g["forearm"], g["hand"])
        self.joints = robot.joints

    def points(self, q):
        """Shoulder, elbow, wrist and tip as (x, y, z)."""
        r, z, a = 0.0, float(self.h), 0.0
        c, s = cos(radians(q[0])), sin(radians(q[0]))
        out = [(0.0, 0.0, z)]
        for length, bend in ((self.l1, q[1]), (self.l2, q[2]), (self.l3, q[3])):
            a += radians(bend)
            r += length * sin(a)
            z += length * cos(a)
            out.append((r * c, r * s, z))
        return out

    def pose(self, q):
        x, y, z = self.points(q)[-1]
        return Pose(x, y, z, q[1] + q[2] + q[3], q[4])

    def within_limits(self, q):
        return all(j.lo - 1e-6 <= a <= j.hi + 1e-6 for a, j in zip(q, self.joints))

    def solve(self, pose, near):
        """The joint angles for a pose that are closest to `near`."""
        best, cost, blocked, near = None, None, None, list(near)
        rad = hypot(pose.x, pose.y)
        yaw = degrees(atan2(pose.y, pose.x)) if rad > 0.01 else near[0]
        for base, r in ((yaw, rad), (yaw + 180, -rad)):
            wr = r - self.l3 * sin(radians(pose.tilt))
            wz = pose.z - self.h - self.l3 * cos(radians(pose.tilt))
            d = hypot(wr, wz)
            k = (d * d - self.l1 ** 2 - self.l2 ** 2) / (2 * self.l1 * self.l2)
            if d < 1e-6 or abs(k) > 1 + 1e-9:
                continue
            bend = acos(max(-1, min(1, k)))
            for e in (bend, -bend):
                s = atan2(wr, wz) - atan2(self.l2 * sin(e), self.l1 + self.l2 * cos(e))
                shoulder, elbow = wrap(degrees(s)), degrees(e)
                tilt = pose.tilt - shoulder - elbow
                q = [wrap(base), shoulder, elbow, wrap(tilt), pose.roll]
                over = [j.name for a, j in zip(q, self.joints) if not j.lo - 1e-6 <= a <= j.hi + 1e-6]
                if over:
                    blocked = blocked or over
                    continue
                c = max(abs(a - b) for a, b in zip(q, near))
                if best is None or c < cost:
                    best, cost = q, c
        if best is None:
            if blocked:
                raise Unreachable(f"{blocked[0]} would go past its limit")
            raise Unreachable("That point is out of reach")
        return best
