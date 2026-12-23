import random
from dataclasses import replace
from math import dist

import pytest

from armctl import config
from armctl.firmware import PULLOFF, config_yaml
from armctl.kinematics import Kinematics, Pose, Unreachable
from armctl.planner import Planner

R = config.load()
K = Kinematics(R)
P = Planner(R, K)
H = R.geometry["shoulder_height"]


def test_known_poses():
    p = K.pose([0, 0, 0, 0, 0])
    assert (p.x, p.y, p.z, p.tilt) == pytest.approx((0, 0, H + 550, 0))
    p = K.pose([0, 90, 0, 0, 10])
    assert (p.x, p.y, p.z, p.tilt, p.roll) == pytest.approx((550, 0, H, 90, 10))
    p = K.pose([90, 0, 90, 90, 0])
    assert (p.x, p.y, p.z, p.tilt) == pytest.approx((0, 205, H + 205 - 140, 180), abs=1e-9)


def test_solve_reverses_pose():
    rnd = random.Random(1)
    for _ in range(3000):
        q = [rnd.uniform(j.lo, j.hi) for j in R.joints]
        near = [a + rnd.uniform(-1, 1) for a in q]
        want = K.pose(q)
        got = K.pose(K.solve(want, near))
        assert dist((got.x, got.y, got.z), (want.x, want.y, want.z)) < 0.02
        assert (got.tilt - want.tilt + 180) % 360 - 180 == pytest.approx(0, abs=1e-3)


def test_out_of_reach():
    with pytest.raises(Unreachable):
        K.solve(Pose(900, 0, 300, 90, 0), [0] * 5)


def test_park_and_rest_poses_are_clear():
    assert P.problem(R.park) is None
    assert P.problem(R.home) is None


def test_table_and_base_are_refused():
    assert "table" in P.problem([0, 100, 60, 0, 0])
    assert "base" in P.problem([0, 0, 135, 100, 0])
    # Found by checking allowed poses against the CAD: the wrist cut into the base shell.
    assert "base" in P.problem([51.6, -65.9, -127.1, 87.8, 100.8])


def test_forearm_keeps_clear_of_the_wide_base():
    rnd, s = random.Random(3), R.safety
    seen = 0
    while seen < 300:
        q = [rnd.uniform(j.lo, j.hi) for j in R.joints]
        if P.problem(q):
            continue
        _, elbow, wrist, tip = K.points(q)
        low = [p for p in (elbow, wrist, tip) if p[2] <= s["base_height"]]
        assert all(dist(p[:2], (0, 0)) >= s["base_radius"] for p in low)
        seen += bool(low)


def test_every_allowed_pose_can_park():
    """The arm must always be able to fold away, whatever pose it was left in."""
    rnd = random.Random(2)
    tried = 0
    while tried < 400:
        q = [rnd.uniform(j.lo, j.hi) for j in R.joints]
        if P.problem(q):
            continue
        tried += 1
        a = q
        for b in P.joint_path(q, R.park):
            assert P.check(a, b) is None
            a = b
        assert a == R.park


def test_line_is_straight():
    a = [20, 20, 70, 40, 0]
    s = K.pose(a)
    path = P.line_path(a, s.moved(y=-120, z=60))
    for i, q in enumerate(path, 1):
        t = K.pose(q)
        want = s.moved(y=-120 * i / len(path), z=60 * i / len(path))
        assert dist((t.x, t.y, t.z), (want.x, want.y, want.z)) < 1e-3
        assert t.tilt == pytest.approx(s.tilt)


@pytest.mark.parametrize("board", config.BOARDS)
def test_firmware_config(board):
    text = config_yaml(R, board)
    lines = [l.strip() for l in text.splitlines()]
    pins = [l.split(": ")[1].split(":")[0].lower() for l in lines
            if "_pin: " in l and "NO_PIN" not in l]
    assert len(pins) == len(set(pins)), "a pin is used twice"
    assert "steps_per_mm: 560.0000" in lines             # 200 * 16 * 63 / 360
    # Each axis homes to a different cycle, the shoulder first.
    assert text.split("  y:")[1].split("cycle: ")[1][0] == "1"
    elbow = text.split("  z:")[1].split("  a:")[0]
    assert "positive_direction: true" in elbow and "limit_pos_pin: gpio.32:low" in elbow
    assert "mpos_mm: 135.000" in elbow and "max_travel_mm: 270.0" in elbow
    flipped = replace(R, joints=tuple(replace(j, reverse=True) for j in R.joints))
    assert config_yaml(flipped, board).count(":low\n        disable_pin") == 5
    assert PULLOFF >= 6                                  # clears the sensor from the hard stop
    # The board accepts at most ~20k steps/s comfortably.
    assert all(j.speed * 200 * 16 * j.ratio / 360 < 20000 for j in R.joints)


def test_bad_config_is_explained(tmp_path):
    f = tmp_path / "r.toml"
    f.write_text(config.DEFAULT.read_text().replace("run_amps = 1.1", "run_amps = 3.0"))
    with pytest.raises(config.ConfigError, match="Shoulder"):
        config.load(f)


def test_calibration_keeps_the_far_limit():
    """A joint that homes outside its range must still be able to reach the other end."""
    r = replace(R, joints=(replace(R.joints[0], home_angle=-167), *R.joints[1:]))
    base = config_yaml(r).split("  y:")[0]
    assert "mpos_mm: -167.000" in base and "max_travel_mm: 332.0" in base
    assert r.joints[0].lo == -165


@pytest.mark.parametrize("board", config.BOARDS)
def test_committed_firmware_config_is_current(board):
    committed = config.DEFAULT.parents[2] / "firmware" / f"{board}.yaml"
    assert committed.read_text() == config_yaml(R, board), f"run: armctl firmware --board {board} -o ../firmware/{board}.yaml"


def test_esp32_pins_suit_their_job():
    for line in config_yaml(R, "esp32").splitlines():
        key, _, pin = line.strip().partition(": gpio.")
        if not pin:
            continue
        n = int(pin.split(":")[0])
        assert n not in (0, 1, 2, 3, 5, 12, 15) and not 6 <= n <= 11, line
        if n in (34, 35, 36, 39):           # these can only read
            assert key.startswith(("limit", "safety")), line
