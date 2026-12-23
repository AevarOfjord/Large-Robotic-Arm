"""The arm as a person thinks of it: home, park, move, grip, stop, play back a program.

    from armctl.arm import connect
    arm = connect("sim")
    arm.home(rested=True)
    arm.move_joints([0, 20, 60, 30, 0])
    arm.move_line(arm.pose().moved(z=-50))
    arm.grip(100)
    arm.park()

Every move waits until the arm has arrived. All of them raise ArmError with a plain
explanation when something is not possible.
"""
import threading
import time
from math import sqrt

from . import config
from .kinematics import Kinematics, Pose, Unreachable
from .link import CommandError, Interrupted, Link, LinkError, find_board, open_port
from .planner import Planner

ARRIVED = 0.1       # degrees
HOLD_TIMEOUT = 0.5  # a held jog button must be renewed this often


class ArmError(Exception):
    pass


class Stopped(ArmError):
    pass


class Arm:
    def __init__(self, robot, link):
        self.robot, self.link = robot, link
        self.kin = Kinematics(robot)
        self.planner = Planner(robot, self.kin)
        self.grip_percent = None        # unknown until first commanded
        self.activity = None            # what the arm is doing, for the display
        self.step = None                # index of the program step being played
        self.last_error = None
        self._busy = threading.Lock()
        self._abort = threading.Event()
        self._held = 0.0
        self._sent = False              # whether the current activity reached the board
        link.next_reports(1)

    # ---- reading ----
    @property
    def status(self):
        """offline, needs_home, homing, stop_button, moving or ready."""
        s = self.link.state
        if self.link.error:
            return "offline"
        # A pressed button only shows as a pin while idle, so look at both.
        if s == "Door" or "D" in self.link.pins:
            return "stop_button"
        return {"Alarm": "needs_home", "Home": "homing", "Idle": "ready", "Jog": "moving"}.get(s, "waiting")

    def joints(self):
        return list(self.link.position)

    def pose(self):
        return self.kin.pose(self.joints())

    # ---- moving; each call returns when the arm is there ----
    def home(self, rested=False):
        """Find the sensors. The arm must be folded back on its rests, because homing
        turns each joint one way without knowing what is in its path."""
        with self._doing("Homing"):
            if self.status == "ready":
                self._joint_move(self.robot.park, 0.5)
            elif self.status != "needs_home":
                self._require_ready()
            elif not rested:
                raise ArmError("Fold the arm back onto its rests first, then home with rested=True")
            self._command("$H")
            self._settle(self.robot.home)
            self._joint_move(self.robot.park, 0.5)

    def park(self):
        """Fold back onto the rests, so power can be switched off without the arm falling."""
        with self._doing("Parking"):
            self._require_ready()
            self._joint_move(self.robot.park, 0.5)

    def move_joints(self, target, speed=1.0):
        with self._doing("Moving"):
            self._require_ready()
            self._joint_move(target, speed)

    def move_line(self, pose, speed=1.0):
        """Move the gripper tip in a straight line."""
        with self._doing("Moving"):
            self._require_ready()
            self._line_move(pose, speed)

    def grip(self, percent):
        """0 is closed, 100 is open."""
        with self._doing("Gripping"):
            self._require_ready()
            self._grip(percent)

    def play(self, steps, loops=1, speed=1.0):
        """Run a program (see check_program). loops=0 repeats until stopped."""
        check_program(steps, len(self.robot.joints))
        with self._doing("Playing"):
            self._require_ready()
            done = 0
            try:
                while loops == 0 or done < loops:
                    for i, s in enumerate(steps):
                        self.step = i
                        self._play_step(s, speed)
                    done += 1
            finally:
                self.step = None

    def jog_joint(self, joint, direction, speed=0.5):
        """Turn one joint for as long as hold() keeps being called."""
        with self._doing("Jogging", held=True):
            self._require_ready()
            q = self.joints()
            end = self.planner.furthest(q, joint, direction)
            if end is None:
                raise ArmError(self._why_blocked(q, joint, direction))
            self._run([end], speed)

    def jog_line(self, axis, direction, speed=0.5):
        """Move the tip along x, y, z, tilt or roll for as long as hold() keeps being called."""
        with self._doing("Jogging", held=True):
            self._require_ready()
            q = self.joints()
            far = self.kin.pose(q).moved(**{axis: direction * (180 if axis in ("tilt", "roll") else 900)})
            path = self.planner.line_path(q, far, partial=True)
            if not path:
                raise ArmError("The arm cannot go any further that way")
            self._run(path, speed, line=True)

    def hold(self):
        if self._held:                  # a late renewal must not undo a release
            self._held = time.monotonic()

    def release(self):
        self._held = 0.0

    def stop(self):
        """Stop now. The motors stay on, so the arm holds where it is."""
        self._abort.set()
        try:
            self._cancel()
        except LinkError as e:
            raise ArmError(f"Lost the arm: {e}. Use the red button") from e

    def resume(self):
        """Clear the stop button once it has been released. Does not restart the old move."""
        self._abort.set()
        self.link.next_reports(1)
        if "D" in self.link.pins:
            raise ArmError("Release the red stop button first")
        with self._translated():
            if self.link.state == "Door":
                self.link.realtime(b"~\x85")
            self._cancel()

    # ---- internals; the caller holds _busy ----
    def _doing(self, what, held=False):
        return _Activity(self, what, held)

    def _translated(self):
        return _Translate()

    def _require_ready(self):
        self.link.next_reports(1)
        s = self.status
        if s == "ready":
            return
        raise ArmError({"offline": f"Lost the arm: {self.link.error}",
                        "needs_home": f"Home the arm first: {self.link.alarm or 'it does not know its position'}",
                        "stop_button": "The red stop button is pressed. Release it, then press Continue"}
                       .get(s, "The arm is still busy"))

    def _why_blocked(self, q, joint, direction):
        nudged = list(q)
        nudged[joint] += direction
        return self.planner.problem(nudged) or "That joint is at its limit"

    def _command(self, line):
        if self._abort.is_set():
            raise Stopped("Stopped")
        self._sent = True
        self.link.command(line)

    def _joint_move(self, target, speed):
        self._run(self.planner.joint_path(self.joints(), [float(a) for a in target]), speed)

    def _line_move(self, pose, speed):
        self._run(self.planner.line_path(self.joints(), pose), speed, line=True)

    def _run(self, path, speed, line=False):
        speed = min(max(float(speed), 0.05), 1.0)
        here = self.joints()
        q, tip = here, self.kin.points(here)[-1]
        for nxt in path:
            # Slowest joint sets the pace; a straight line also limits the tip.
            t = max(abs(b - a) / j.speed for a, b, j in zip(q, nxt, self.robot.joints))
            end = self.kin.points(nxt)[-1]
            if line:
                t = max(t, sqrt(sum((a - b) ** 2 for a, b in zip(tip, end))) / self.robot.motion["line_speed"])
            length = sqrt(sum((b - a) ** 2 for a, b in zip(q, nxt)))
            if length > 1e-4:
                words = " ".join(f"{a}{v:.3f}" for a, v in zip(config.AXES, self._inside(nxt)))
                self._command(f"$J=G53 G90 {words} F{60 * speed * length / t:.1f}")
            q, tip = nxt, end
        self._settle(q)

    def _inside(self, q):
        """Rounding must not push a target past a soft limit."""
        return [min(max(v, j.lo), j.hi) for v, j in zip(q, self.robot.joints)]

    def _settle(self, target):
        """Wait until the arm is standing still at the target."""
        while True:
            self.link.next_reports(1)
            if self._abort.is_set():
                raise Stopped("Stopped")
            s = self.status
            if s in ("moving", "homing", "waiting"):
                continue
            if s != "ready":
                self._require_ready()
            if max(abs(a - b) for a, b in zip(self.joints(), target)) <= ARRIVED:
                return
            # Idle but elsewhere: either the move has not begun yet, or it was cancelled.
            before = self.joints()
            self.link.next_reports(3)
            if self.link.state == "Idle" and self.joints() == before:
                raise Stopped("The move ended early")

    def _grip(self, percent):
        percent = min(max(float(percent), 0), 100)
        signal = 100 - percent if self.robot.gripper["reverse"] else percent
        self._command(f"M3 S{round(signal * 10)}")
        self.grip_percent = percent
        self._pause(self.robot.gripper["settle"])

    def _pause(self, seconds):
        if self._abort.wait(seconds):
            raise Stopped("Stopped")
        self._require_ready()

    def _play_step(self, s, speed):
        if s["kind"] == "grip":
            self._grip(s["value"])
        elif s["kind"] == "wait":
            self._pause(s["value"])
        elif s["kind"] == "line":
            self._line_move(self.kin.pose(s["joints"]), speed * s.get("speed", 1))
        else:
            self._joint_move(s["joints"], speed * s.get("speed", 1))

    def _cancel(self):
        """Cancel until the arm is still and no command is left waiting.

        A move that was waiting for room in the board's queue slips in after the
        first cancel empties it, so one cancel is not enough.
        """
        end = time.monotonic() + 5
        while time.monotonic() < end:
            if self.link.state == "Home":
                self.link.realtime(b"\x18")     # homing only listens to a reset
            else:
                self.link.realtime(b"\x85")
            self.link.next_reports(1)
            if self.link.state in ("Idle", "Alarm", "Door") and not self.link._send.locked():
                return
        raise ArmError("The arm did not confirm the stop. Use the red button")


class _Translate:
    """Turns low-level failures into ArmError."""

    def __enter__(self):
        return self

    def __exit__(self, kind, e, tb):
        if isinstance(e, LinkError):
            raise ArmError(f"Lost the arm: {e}") from e
        if isinstance(e, Interrupted):
            raise Stopped(f"The arm stopped: {e}") from e
        if isinstance(e, CommandError):
            raise ArmError(f"The board refused a command ({e})") from e
        if isinstance(e, Unreachable):
            raise ArmError(str(e)) from e
        return False


class _Activity(_Translate):
    """One thing at a time, with a watchdog for held jog buttons."""

    def __init__(self, arm, what, held):
        self.arm, self.what, self.held = arm, what, held

    def __enter__(self):
        arm = self.arm
        if not arm._busy.acquire(blocking=False):
            raise ArmError("The arm is still busy")
        arm._abort.clear()
        arm._sent = False
        arm.activity = self.what
        self.over = threading.Event()
        if self.held:
            arm._held = time.monotonic()
            threading.Thread(target=self._watch, daemon=True).start()
        return self

    def _watch(self):
        while not self.over.wait(0.03):
            if time.monotonic() - self.arm._held > HOLD_TIMEOUT:
                self.arm._abort.set()
                try:
                    self.arm._cancel()
                except (ArmError, LinkError):
                    pass                # the move itself reports a lost link
                return

    def __exit__(self, kind, e, tb):
        self.over.set()
        arm = self.arm
        try:
            if kind and arm._sent and not arm.link.error:
                arm._abort.set()
                arm._cancel()           # part of the path may still be queued
        except LinkError:
            pass
        finally:
            arm.activity = None
            arm._busy.release()
        return super().__exit__(kind, e, tb)


def check_program(steps, joints=5):
    """Raise ArmError unless steps is a playable program.

    Steps: {"kind": "move" or "line", "joints": [5 angles], "speed": 0 to 1},
    {"kind": "grip", "value": 0 to 100}, {"kind": "wait", "value": seconds}.
    """
    def number(v, lo, hi):
        return isinstance(v, (int, float)) and not isinstance(v, bool) and lo <= v <= hi

    if not isinstance(steps, list) or not steps:
        raise ArmError("The program has no steps")
    for i, s in enumerate(steps, 1):
        kind = s.get("kind") if isinstance(s, dict) else None
        if kind in ("move", "line"):
            q = s.get("joints")
            good = (isinstance(q, list) and len(q) == joints and all(number(a, -360, 360) for a in q)
                    and number(s.get("speed", 1), 0.01, 1))
        else:
            good = kind in ("grip", "wait") and number(s.get("value"), 0, 100 if kind == "grip" else 3600)
        if not good:
            raise ArmError(f"Step {i} of the program is not valid")


def connect(address="auto", robot=None):
    """Connect to "sim", "auto" (USB), a serial device, or a host name for Wi-Fi."""
    robot = robot or config.load()
    try:
        if address == "sim":
            from .sim import Simulator
            sim = Simulator(robot)
            arm = Arm(robot, Link(open_port(sim.address)))
            arm.sim = sim
            return arm
        return Arm(robot, Link(open_port(find_board() if address == "auto" else address)))
    except (OSError, LinkError) as e:
        raise ArmError(f"Could not connect to the arm: {e}") from e
