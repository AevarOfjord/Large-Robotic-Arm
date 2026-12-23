"""Drives the real control code against the simulated board over a real TCP connection."""
import threading
import time
from dataclasses import replace

import pytest

from armctl import config
from armctl.arm import Arm, ArmError, Stopped
from armctl.link import Link, open_port
from armctl.sim import Simulator

R = config.load()
READY = [0, 20, 60, 40, 0]


class Rig:
    def __init__(self, speedup=20, homed=True):
        self.sim = Simulator(R, speedup)
        self.arm = Arm(R, Link(open_port(self.sim.address)))
        if homed:
            self.arm.home(rested=True)

    def background(self, f, *a, **k):
        """Run a move in a thread; .error is what it raised."""
        def run():
            try:
                f(*a, **k)
            except ArmError as e:
                t.error = e
        t = threading.Thread(target=run)
        t.error = None
        t.start()
        return t

    def until(self, cond, timeout=5):
        end = time.time() + timeout
        while not cond():
            assert time.time() < end, "timed out"
            time.sleep(0.01)

    def assert_still(self):
        a = list(self.sim.pos)
        time.sleep(0.4)
        assert self.sim.pos == a and not self.sim.queue


@pytest.fixture
def rig():
    made = []

    def make(**k):
        made.append(Rig(**k))
        return made[-1]
    yield make
    for r in made:
        r.arm.link.close()
        r.sim.close()


def close_to(a, b):
    return a == pytest.approx(b, abs=0.05)


def test_refuses_to_move_before_homing(rig):
    r = rig(homed=False)
    assert r.arm.status == "needs_home"
    with pytest.raises(ArmError, match="Home the arm first"):
        r.arm.move_joints(READY)
    with pytest.raises(ArmError, match="rests"):
        r.arm.home()
    assert r.sim.lines == []


def test_home_move_grip_park(rig):
    r = rig()
    assert r.arm.status == "ready" and close_to(r.sim.pos, R.park)
    r.arm.move_joints(READY)
    assert close_to(r.sim.pos, READY)
    p = r.arm.pose()
    r.arm.move_line(p.moved(z=-60))
    assert r.arm.pose().z == pytest.approx(p.z - 60, abs=0.2)
    r.arm.grip(75)
    assert r.sim.grip == 0.75
    r.arm.park()
    assert close_to(r.sim.pos, R.park)


def test_reversed_gripper():
    sim = Simulator(replace(R, gripper={**R.gripper, "reverse": True}), 20)
    arm = Arm(sim.robot, Link(open_port(sim.address)))
    arm.home(rested=True)
    arm.grip(20)
    assert sim.grip == 0.8 and arm.grip_percent == 20
    arm.link.close()
    sim.close()


def test_unreachable_targets_do_not_move_the_arm(rig):
    r = rig()
    sent = len(r.sim.lines)
    for bad in ([0, 120, 0, 0, 0], [0, 100, 60, 0, 0]):
        with pytest.raises(ArmError):
            r.arm.move_joints(bad)
    with pytest.raises(ArmError):
        r.arm.move_line(r.arm.pose().moved(x=2000))
    assert len(r.sim.lines) == sent and r.arm.status == "ready"


def test_stop_during_a_long_queued_line(rig):
    """The queue is full and a command is waiting for room: the hard case for stopping."""
    r = rig()
    r.arm.move_joints(READY)
    r.sim.speedup = 1
    t = r.background(r.arm.move_line, r.arm.pose().moved(y=200), 0.2)
    r.until(lambda: len(r.sim.queue) >= r.sim.QUEUE)
    time.sleep(0.2)
    began = time.time()
    r.arm.stop()
    assert time.time() - began < 1
    t.join(2)
    assert isinstance(t.error, Stopped)
    r.assert_still()
    r.sim.speedup = 20
    r.arm.park()                        # usable again without homing
    assert close_to(r.sim.pos, R.park)


def test_red_button_stops_and_stays_stopped(rig):
    r = rig()
    r.arm.move_joints(READY)
    r.sim.speedup = 1
    t = r.background(r.arm.play, [{"kind": "move", "joints": [60, 20, 60, 40, 0]},
                                  {"kind": "move", "joints": READY}], 0)
    r.until(lambda: r.sim.state == "Jog" and r.sim.pos[0] > 2)
    r.sim.press()
    t.join(3)
    assert t.error is not None and not t.is_alive()
    r.assert_still()
    r.until(lambda: r.arm.status == "stop_button")
    with pytest.raises(ArmError, match="[Rr]elease"):
        r.arm.resume()
    r.sim.press(False)
    with pytest.raises(ArmError, match="stop button"):
        r.arm.move_joints(READY)
    r.arm.resume()
    r.assert_still()                    # continuing must not restart the old move
    assert r.arm.status == "ready"
    r.sim.speedup = 20
    r.arm.move_joints(READY)


def test_stop_during_homing_needs_homing_again(rig):
    r = rig(homed=False)
    r.sim.pos[0], r.sim.speedup = 100, 1
    t = r.background(r.arm.home, rested=True)
    r.until(lambda: r.arm.status == "homing")
    r.arm.stop()
    t.join(2)
    assert isinstance(t.error, Stopped)
    r.until(lambda: r.arm.status == "needs_home")


def test_missing_sensor_is_explained(rig):
    r = rig(homed=False)
    r.sim.broken_sensor = 2
    with pytest.raises(ArmError, match="sensor was not found"):
        r.arm.home(rested=True)
    assert r.arm.status == "needs_home"


def test_jog_stops_when_the_button_is_let_go(rig):
    r = rig()
    r.arm.move_joints(READY)
    r.sim.speedup = 1
    for jog in ((r.arm.jog_joint, 0, 1), (r.arm.jog_line, "y", 1)):
        t = r.background(*jog)
        for _ in range(6):
            time.sleep(0.1)
            r.arm.hold()
        assert t.is_alive()
        r.arm.release()
        t.join(1.5)
        assert not t.is_alive()
        r.assert_still()


def test_jog_stops_when_the_browser_disappears(rig):
    r = rig()
    r.arm.move_joints(READY)
    r.sim.speedup = 1
    t = r.background(r.arm.jog_joint, 0, 1)     # hold() is never called again
    t.join(2.5)
    assert not t.is_alive()
    r.assert_still()


def test_jog_stops_short_of_the_table(rig):
    r = rig()
    r.arm.move_joints(READY)
    r.arm.robot  # the jog itself plans only as far as the table
    end = r.arm.planner.furthest(READY, 1, 1)
    assert end[1] < 110 and r.arm.planner.problem(end) is None


def test_reset_loses_position(rig):
    r = rig()
    r.arm.move_joints(READY)
    r.sim.speedup = 1
    t = r.background(r.arm.move_joints, [90, 20, 60, 40, 0])
    r.until(lambda: r.sim.state == "Jog")
    r.arm.link.realtime(b"\x18")
    t.join(2)
    assert isinstance(t.error, ArmError)
    r.until(lambda: r.arm.status == "needs_home")


def test_lost_connection(rig):
    r = rig()
    r.sim.speedup = 1
    t = r.background(r.arm.move_joints, READY)
    r.until(lambda: r.sim.state == "Jog")
    r.arm.link._port.s.shutdown(2)
    t.join(4)
    assert "Lost the arm" in str(t.error)
    assert r.arm.status == "offline"


def test_one_thing_at_a_time(rig):
    r = rig()
    r.sim.speedup = 1
    t = r.background(r.arm.move_joints, READY)
    r.until(lambda: r.arm.activity)
    with pytest.raises(ArmError, match="busy"):
        r.arm.park()
    r.arm.stop()
    t.join(2)


def test_program(rig):
    r = rig()
    sent = len(r.sim.lines)
    r.arm.play([{"kind": "move", "joints": READY}, {"kind": "grip", "value": 100},
                {"kind": "line", "joints": [0, 40, 60, 40, 0]}, {"kind": "wait", "value": 0.1},
                {"kind": "grip", "value": 0}], loops=2)
    grips = [l for l in r.sim.lines[sent:] if l.startswith("M3")]
    assert grips == ["M3 S1000", "M3 S0"] * 2
    assert close_to(r.sim.pos, [0, 40, 60, 40, 0])


@pytest.mark.parametrize("steps", [[], [{"kind": "move", "joints": [1, 2]}], [{"kind": "dance"}], ["x"],
                                   [{"kind": "move", "joints": [0, 0, 0, 0, "1"]}],
                                   [{"kind": "wait", "value": -1}], None])
def test_bad_programs_are_refused(rig, steps):
    with pytest.raises(ArmError):
        rig().arm.play(steps)
