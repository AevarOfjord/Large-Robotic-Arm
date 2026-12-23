"""Loads robot.toml, the single description of the arm."""
import tomllib
from dataclasses import dataclass
from pathlib import Path

DEFAULT = Path(__file__).with_name("robot.toml")
AXES = "XYZAB"          # firmware axis letter for each joint, base first
BOARDS = ("esp32", "jackpot3")


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Joint:
    name: str
    ratio: float
    reverse: bool
    min: float
    max: float
    home_end: str
    home_angle: float
    home_order: int
    speed: float
    accel: float
    run_amps: float
    hold_amps: float
    home_speed: float

    @property
    def lo(self):
        """Lowest angle the arm may use. Homing ends at the limit, so it can only narrow the range."""
        return max(self.min, self.home_angle) if self.home_end == "min" else self.min

    @property
    def hi(self):
        return min(self.max, self.home_angle) if self.home_end == "max" else self.max


@dataclass(frozen=True)
class Robot:
    joints: tuple
    geometry: dict
    safety: dict
    motion: dict
    gripper: dict
    board: dict

    @property
    def home(self):
        """Joint angles right after homing. This is also the park pose for shoulder, elbow and tilt."""
        return [j.home_angle for j in self.joints]

    @property
    def park(self):
        """Folded back, so gravity presses the joints onto their stops when power goes off."""
        clamp = [min(max(a, j.lo), j.hi) for a, j in zip(self.home, self.joints)]
        return [0.0, clamp[1], clamp[2], clamp[3], 0.0]


def load(path=None):
    try:
        data = tomllib.loads(Path(path or DEFAULT).read_text())
        joints = tuple(Joint(**j) for j in data["joints"])
        robot = Robot(joints, data["geometry"], data["safety"], data["motion"],
                      data["gripper"], data["board"])
    except (KeyError, TypeError, tomllib.TOMLDecodeError) as e:
        raise ConfigError(f"robot.toml: {e}") from e
    if len(joints) != len(AXES):
        raise ConfigError("robot.toml needs exactly five [[joints]]")
    for j in joints:
        if j.home_end not in ("min", "max"):
            raise ConfigError(f'{j.name}: home_end must be "min" or "max"')
        if not j.lo < j.hi:
            raise ConfigError(f"{j.name}: min must be below max")
        if min(j.ratio, j.speed, j.accel, j.home_speed) <= 0:
            raise ConfigError(f"{j.name}: ratio, speed, accel and home_speed must be above 0")
        if not 0 < j.hold_amps <= j.run_amps <= 1.4:
            raise ConfigError(f"{j.name}: currents must satisfy 0 < hold <= run <= 1.4 A")
    if robot.board.get("type") not in BOARDS:
        raise ConfigError(f"board type must be one of: {', '.join(BOARDS)}")
    if sorted(j.home_order for j in joints) != [1, 2, 3, 4, 5]:
        raise ConfigError("home_order must use each of 1 to 5 once")
    if robot.gripper["max_us"] <= robot.gripper["min_us"]:
        raise ConfigError("gripper: max_us must be larger than min_us")
    return robot
