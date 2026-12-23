"""Turns a requested move into a list of joint targets that stay clear of the table and base."""
from math import ceil, dist, hypot

from .kinematics import Unreachable

STEP = 2.0      # degrees between collision checks


class Planner:
    def __init__(self, robot, kin):
        self.robot, self.kin = robot, kin

    def problem(self, q):
        """Why this pose is not allowed, or None."""
        for a, j in zip(q, self.robot.joints):
            if not j.lo - 1e-6 <= a <= j.hi + 1e-6:
                return f"{j.name} would go past its limit"
        s = self.robot.safety
        shoulder, elbow, wrist, tip = self.kin.points(q)
        if min(elbow[2], wrist[2], tip[2]) < s["floor"]:
            return "The arm would hit the table"
        for a, b in ((elbow, wrist), (wrist, tip)):
            for i in range(9):
                x, y, z = (p + (r - p) * i / 8 for p, r in zip(a, b))
                if (hypot(x, y, max(0, z - shoulder[2])) < s["shoulder_radius"]
                        or z <= s["base_height"] and hypot(x, y) < s["base_radius"]):
                    return "The arm would hit its own base"
        return None

    def sweep(self, a, b):
        """Poses along a joint move from a to b, without a itself."""
        n = max(1, ceil(max(abs(x - y) for x, y in zip(a, b)) / STEP))
        return [[x + (y - x) * i / n for x, y in zip(a, b)] for i in range(1, n + 1)]

    def check(self, a, b):
        # A start pose that is already too close may be left, but not made worse by ending there.
        blocked_start = self.problem(a) is not None
        for q in self.sweep(a, b):
            p = self.problem(q)
            if p is None:
                blocked_start = False
            elif not blocked_start:
                return p
        return self.problem(b)

    def joint_path(self, a, b):
        """Targets for a joint move, taking a detour with the arm folded if straight there is blocked."""
        first = self.check(a, b)
        if first is None:
            return [list(b)]
        if self.problem(b):
            raise Unreachable(self.problem(b))
        up = [[0, 0, 0], [0, 90, 0], [0, self.robot.park[2], self.robot.park[3]]]
        for via in up:
            for start in ([], [[a[0], via[0], a[2], a[3], a[4]]], [[a[0], a[1], *via[1:], a[4]]]):
                way = start + [[a[0], *via, a[4]], [b[0], *via, b[4]]]
                for end in ([], [[b[0], via[0], b[2], b[3], b[4]]], [[b[0], b[1], *via[1:], b[4]]]):
                    path = way + end + [list(b)]
                    if all(self.check(p, q) is None for p, q in zip([a] + path, path)):
                        return self._tidy(a, path)
        raise Unreachable(f"{first}, and no safe way round was found")

    @staticmethod
    def _tidy(a, path):
        out, last = [], a
        for q in path:
            if max(abs(x - y) for x, y in zip(q, last)) > 1e-6:
                out.append(q)
                last = q
        return out

    def line_path(self, a, target, partial=False):
        """Joint targets that take the gripper along a straight line.

        With `partial`, stop at the last good point instead of refusing the move.
        """
        start = self.kin.pose(a)
        n = max(1, ceil(max(dist((start.x, start.y, start.z), (target.x, target.y, target.z))
                            / self.robot.motion["segment"],
                            abs(target.tilt - start.tilt) / STEP, abs(target.roll - start.roll) / STEP)))
        delta = {k: getattr(target, k) - getattr(start, k) for k in ("x", "y", "z", "tilt", "roll")}
        out, last = [], list(a)
        for i in range(1, n + 1):
            try:
                q = self.kin.solve(start.moved(**{k: v * i / n for k, v in delta.items()}), last)
                if max(abs(x - y) for x, y in zip(q, last)) > 20:
                    raise Unreachable("The arm would have to flip over partway")
                p = self.check(last, q)
                if p:
                    raise Unreachable(p)
            except Unreachable:
                if partial:
                    break
                raise
            out.append(q)
            last = q
        return out

    def furthest(self, a, joint, direction):
        """How far one joint can go in a direction before a limit or an obstacle."""
        j = self.robot.joints[joint]
        end = list(a)
        end[joint] = j.hi if direction > 0 else j.lo
        last = None
        blocked = self.problem(a) is not None
        for q in self.sweep(a, end):
            p = self.problem(q)
            if p is None:
                blocked = False
            elif not blocked:
                break
            last = q
        return last
