"""Where every part sits, which joint moves it, and how it is laid on the printer."""
import math
import actuator as act
import arm
from actuator import LARGE, MEDIUM, SMALL, end, face
from arm import CAPZ, HUBZ, L1, L2, TILT_FACE, TT_Y, SHELL_Y, TABLE_Y, DECK_Y, up
from shapes import cyl, xcyl

ZL, ZM, ZS = CAPZ - face(LARGE), CAPZ - face(MEDIUM), TILT_FACE - face(SMALL)
BY = TT_Y - end(MEDIUM)            # base motor face height

GROUPS = ["base", "turret", "upper", "fore", "wrist", "grip"]


def lift(s, z, x=0):
    return s.translate((x, 0, z))


GRIP_OPEN = 0.0


def place_names():
    """name -> (group, function returning the solid in that group's own frame)."""
    b = lambda f: (lambda: up(f(), BY))
    P = {
        "floor": ("base", lambda: up(arm.floor(), TABLE_Y)),
        "base_shell": ("base", lambda: up(arm.base_shell(), SHELL_Y[0])),
        "rear_panel": ("base", lambda: up(arm.rear_panel(), SHELL_Y[0])),
        "deck": ("base", b(arm.deck)),
        "base_stop": ("base", lambda: up(arm.base_stop(), DECK_Y)),
        "base_gearbox": ("base", b(lambda: act.body(MEDIUM))),
        "turntable": ("turret", lambda: up(arm.turntable(), TT_Y)),
        "turret": ("turret", arm.turret),
        "turret_back": ("turret", arm.turret_back),
        "shoulder_cap": ("turret", lambda: lift(arm.shoulder_cap(), ZL)),
        "shoulder_stop": ("turret", lambda: lift(arm.shoulder_stop(), CAPZ)),
        "shoulder_gearbox": ("turret", lambda: lift(arm.shoulder_body(), ZL)),
        "upper_link": ("upper", arm.upper_link),
        "upper_cover": ("upper", arm.upper_cover),
        "fore_upper": ("fore", arm.fore_upper),
        "fore_lower": ("fore", arm.fore_lower),
        "elbow_cap": ("fore", lambda: lift(arm.elbow_cap(), ZM)),
        "elbow_stop": ("fore", lambda: lift(arm.elbow_stop(), CAPZ)),
        "elbow_gearbox": ("fore", lambda: lift(arm.elbow_body(), ZM)),
        "tilt_cup": ("fore", arm.tilt_cup),
        "tilt_cap": ("fore", lambda: lift(arm.tilt_cap(), ZS, L2)),
        "tilt_collar": ("fore", lambda: lift(arm.tilt_collar(), TILT_FACE, L2)),
        "tilt_gearbox": ("fore", lambda: lift(act.body(SMALL), ZS, L2)),
        "wrist_body": ("wrist", arm.wrist_body),
        "motor_flange": ("wrist", arm.motor_flange),
        "nose": ("wrist", arm.nose),
        "roll_motor": ("wrist", lambda: act.motor(-ROLL_PLUG).rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (0, 1, 0), 90)
                       .rotate((0, 0, 0), (1, 0, 0), ROLL_PLUG).translate((20, 0, 0))),
        "roll_hub": ("grip", arm.roll_hub),
        "grip_body": ("grip", lambda: arm.grip_body().translate((arm.GX0, 0, 0))),
        "grip_lid_a": ("grip", lambda: arm.grip_lids()[0].translate((arm.GX0, 0, 0))),
        "grip_lid_b": ("grip", lambda: arm.grip_lids()[1].translate((arm.GX0, 0, 0))),
        "grip_pinion": ("grip", lambda: arm.grip_pinion().rotate((0, 0, 0), (0, 1, 0), 90)
                        .rotate((0, 0, 0), (1, 0, 0), PIN_SPIN).translate((74.3 + arm.GX0, 0, 0))),
        "jaw_a": ("grip", lambda: arm.jaw_pair(GRIP_OPEN)[0].translate((arm.GX0, 0, 0))),
        "jaw_b": ("grip", lambda: arm.jaw_pair(GRIP_OPEN)[1].translate((arm.GX0, 0, 0))),
    }
    return P


ROLL_PLUG = 90
PLUG = {"base": 180, "shoulder": 270, "elbow": 0, "tilt": 180}     # each motor is fitted with its connector towards its cable
PIN_SPIN = 90


def actuators():
    """Moving and fixed halves of the four gearboxes, in group frames."""
    out = {}
    for tag, size, own, link, f, g in (
            ("base", MEDIUM, "base", "turret", lambda s: up(s, BY), None),
            ("shoulder", LARGE, "turret", "upper", lambda s: lift(s, ZL), None),
            ("elbow", MEDIUM, "fore", "upper", lambda s: lift(s, ZM), lambda s: lift(s, ZM, L1)),
            ("tilt", SMALL, "fore", "wrist", lambda s: lift(s, ZS, L2), lambda s: lift(s, ZS))):
        last = f"carrier{len(size.stages)}"
        # in the zero pose the upper arm stands a quarter turn from the shoulder gearbox's own zero
        for n, s in act.assembled(size, turn=90 if tag == "shoulder" else 0, plug=PLUG[tag]).items():
            if n == "body":
                continue
            mv = n in (last, "sleeve")
            out[f"{tag}_{n}"] = (link if mv else own, (g or f)(s) if mv else f(s))
    return out


def Rz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def frames(base=0, shoulder=0, elbow=0, wrist=0, roll=0):
    """4x4 matrices for each group. Zero pose is the arm pointing straight up."""
    import numpy as np
    T = lambda x: np.array([[1, 0, 0, x], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], float)
    c, s = math.cos(math.radians(base)), math.sin(math.radians(base))
    t = np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])
    u = t @ np.array(Rz(90 - shoulder))
    f = u @ T(L1) @ np.array(Rz(-elbow))
    w = f @ T(L2) @ np.array(Rz(-wrist))
    c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    g = w @ np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])
    return dict(base=np.eye(4), turret=t, upper=u, fore=f, wrist=w, grip=g)
