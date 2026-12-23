"""The order in which the arm is put together. fit_check.py walks through it and the build guide follows it.

Each step adds parts to a sub-assembly, or brings a finished sub-assembly to another one.
`from` is the side that the parts come from, in the axes of the link named by `frame`.
"""
from actuator import KEY_TURN
from arm import FLOOR_T, L2, STROKE, TABLE_Y

STEPS = []


def step(on, name, add=None, bring=None, frm=(0, 0, 1), frame="base", **k):
    s = dict(on=on, name=name, frame=frame, **{"from": frm}, **k)
    if bring:
        s["bring"] = bring
    else:
        s["add"] = add
    STEPS.append(s)


def gearbox(tag, frame, z, cap, stop):
    n = tuple(-c for c in z)
    g, c = f"{tag} gearbox", f"{tag} cap"
    last = "carrier1" if tag == "tilt" else "carrier2"
    step(g, f"{tag}: housing", [f"{tag}_gearbox"], frm=z, frame=frame)
    if tag == "tilt":       # the screws are already in the motor; it goes through the round holes and turns
        step(g, f"{tag}: motor", ["tilt_motor", "tilt_motor_screw*"], frm=n, frame=frame, carry=True,
             swing=((L2, 0, 0), (0, 0, 1), KEY_TURN))
    else:
        step(g, f"{tag}: motor", [f"{tag}_motor"], frm=n, frame=frame)
        step(g, f"{tag}: motor screws", [f"{tag}_motor_screw*"], frm=z, frame=frame)
    step(g, f"{tag}: sun gear", [f"{tag}_sun"], frm=z, frame=frame)
    step(g, f"{tag}: first planets", [f"{tag}_planet1*"], frm=z, frame=frame)
    if tag != "tilt":
        step(f"{tag} carrier", f"{tag}: carrier", [f"{tag}_carrier1"], frm=z, frame=frame)
        step(f"{tag} carrier", f"{tag}: first pins", [f"{tag}_pin1*"], frm=n, frame=frame)
        step(g, f"{tag}: carrier drops in", bring=f"{tag} carrier", frm=z, frame=frame)
        step(g, f"{tag}: last planets", [f"{tag}_planet2*"], frm=z, frame=frame)
    step(c, f"{tag}: cap", [cap], frm=z, frame=frame)
    if stop:
        stop(c, g)
    step(c, f"{tag}: outer bearing", [f"{tag}_bearing_b"], frm=n, frame=frame)
    step(c, f"{tag}: spacer", [f"{tag}_spacer"], frm=n, frame=frame)
    step(c, f"{tag}: inner bearing", [f"{tag}_bearing_a"], frm=n, frame=frame)
    o = f"{tag} output"
    step(o, f"{tag}: output", [f"{tag}_{last}"], frm=n, frame=frame)
    step(o, f"{tag}: output pins", [f"{tag}_pin{last[-1]}*"], frm=n, frame=frame)
    step(o, f"{tag}: output inserts", [f"{tag}_output_insert*"], frm=z, frame=frame)
    step(c, f"{tag}: output through the bearings", bring=o, frm=n, frame=frame)
    step(g, f"{tag}: cap and output go on", bring=c, frm=z, frame=frame)
    step(g, f"{tag}: cap screws", [f"{tag}_cap_screw*"], frm=z, frame=frame)
    if tag == "elbow":      # it covers one of the cap screws, so it comes after them
        step(g, "elbow: end stop", ["elbow_stop"], frm=Z, frame="fore")
        step(g, "elbow: end stop screws", ["elbow_stop_screw*"], frm=Z, frame="fore")
    step(g, f"{tag}: journal sleeve", [f"{tag}_sleeve"], frm=z, frame=frame)


U, Z = (0, 1, 0), (0, 0, 1)
D, B = (0, -1, 0), (0, 0, -1)
X = (1, 0, 0)


def base_stop(c, g):
    step(c, "base: end stop", ["base_stop"], frm=U)
    step(c, "base: end stop screw", ["base_stop_screw*"], frm=D)
    step(c, "base: sensor", ["base_sensor"], frm=U)


def shoulder_stop(c, g):
    step(c, "shoulder: sensor", ["shoulder_sensor"], frm=Z, frame="turret")
    step(c, "shoulder: end stop", ["shoulder_stop"], frm=Z, frame="turret")
    step(c, "shoulder: end stop screws", ["shoulder_stop_screw*"], frm=Z, frame="turret")


def elbow_stop(c, g):
    step(c, "elbow: sensor", ["elbow_sensor"], frm=Z, frame="fore")


gearbox("base", "base", U, "deck", base_stop)
gearbox("shoulder", "turret", Z, "shoulder_cap", shoulder_stop)
gearbox("elbow", "fore", Z, "elbow_cap", elbow_stop)
gearbox("tilt", "fore", Z, "tilt_cap", None)

# base
step("arm", "base: floor", ["floor"], frm=U)
step("arm", "base: floor inserts", ["floor_insert*"], frm=U, ok=[(f"floor_insert_{k}", "floor") for k in range(1, 7)])
step("arm", "base: bench screws", ["bench_screw*"], frm=U)
step("arm", "base: board", ["controller"], frm=(1, 0.0875, 0), travel=60, swing=((-40, TABLE_Y + FLOOR_T + 5, 0), (0, 0, 1), 5))
step("arm", "base: board screws", ["board_screw_washer*"], frm=U)
step("arm", "base: board screws", ["board_screw_1", "board_screw_2"], frm=U)
step("arm", "base: fan and converter", ["fan", "converter"], frm=U)
step("shell", "base: shell", ["base_shell"], frm=U)
step("shell", "base: stop button", ["stop_button"], frm=X)
step("shell", "base: stop button nut", ["stop_button_nut"], frm=(-1, 0, 0), travel=60)
step("panel", "base: rear panel", ["rear_panel"], frm=X)
step("panel", "base: socket and switch", ["power_socket", "power_switch"], frm=(-1, 0, 0))
step("panel", "base: socket nut", ["power_socket_nut"], frm=X)
step("arm", "base: shell over the floor", bring="shell", frm=U, travel=220)
step("arm", "base: shell screws", ["shell_screw*"], frm=X)
step("arm", "base: gearbox and deck go in", bring="base gearbox", frm=U, travel=220)
step("arm", "base: deck screws", ["deck_screw*"], frm=U)
step("arm", "base: rear panel goes on", bring="panel", frm=(-1, 0, 0))
step("arm", "base: rear panel screws", ["panel_screw*"], frm=(-1, 0, 0))

# turret
step("turret", "turret", ["turret"], frm=U, frame="turret")
step("turret", "turret: inserts", ["turret_insert*"], frm=D, frame="turret")
step("table", "turntable", ["turntable"], frm=D, frame="turret")
step("table", "turntable: magnet", ["base_magnet"], frm=D, frame="turret")
step("turret", "turret: turntable goes on", bring="table", frm=D, frame="turret")
step("turret", "turret: turntable screws", ["turntable_screw*"], frm=D, frame="turret")
step("arm", "turret goes on the base", bring="turret", frm=U, frame="turret")
step("arm", "turret: dowels", ["base_dowel*"], frm=U, frame="turret")
step("arm", "turret: output screws", ["base_output_screw*"], frm=U, frame="turret")
step("arm", "shoulder gearbox slides in", bring="shoulder gearbox", frm=Z, frame="turret", travel=150)
step("arm", "shoulder: front screws", ["shoulder_front_screw*"], frm=Z, frame="turret")

# upper arm
step("link", "upper arm", ["upper_link"], frm=Z, frame="upper")
step("link", "upper arm: magnets", ["shoulder_magnet", "elbow_magnet"], frm=B, frame="upper")
step("arm", "upper arm goes on the shoulder", bring="link", frm=Z, frame="upper")
step("arm", "upper arm: dowels", ["shoulder_dowel*"], frm=Z, frame="upper")
step("arm", "upper arm: washers", ["shoulder_output_screw_washer*"], frm=Z, frame="upper")
step("arm", "upper arm: screws", [f"shoulder_output_screw_{k}" for k in range(1, 7)], frm=Z, frame="upper")

# forearm
step("fore", "forearm: upper half", ["fore_upper"], frm=Z, frame="fore")
step("fore", "forearm: elbow gearbox slides in", bring="elbow gearbox", frm=Z, frame="fore", travel=150)
step("fore", "forearm: elbow screws", ["elbow_front_screw*"], frm=Z, frame="fore")
step("lower", "forearm: lower half", ["fore_lower"], frm=Z, frame="fore")
step("lower", "forearm: wrist gearbox slides in", bring="tilt gearbox", frm=Z, frame="fore")
step("lower", "forearm: wrist gearbox screws", ["tilt_front_screw*"], frm=Z, frame="fore")
step("collar", "forearm: wrist collar", ["tilt_collar"], frm=Z, frame="fore")
step("collar", "forearm: wrist sensor", ["tilt_sensor"], frm=Z, frame="fore")
step("lower", "forearm: collar goes on", bring="collar", frm=Z, frame="fore")
step("lower", "forearm: collar screws", ["collar_screw*"], frm=Z, frame="fore")
step("fore", "forearm: halves join", bring="lower", frm=B, frame="fore")
step("fore", "forearm: washers", ["forearm_screw_washer*"], frm=B, frame="fore")
step("fore", "forearm: screws", [f"forearm_screw_{k}" for k in range(1, 8)], frm=B, frame="fore")
step("fore", "forearm: motor cover", ["tilt_cup"], frm=B, frame="fore")
step("fore", "forearm: motor cover screws", ["cup_screw*"], frm=X, frame="fore")
step("arm", "forearm goes on the upper arm", bring="fore", frm=B, frame="fore")
step("arm", "forearm: dowels", ["elbow_dowel*"], frm=Z, frame="upper")
step("arm", "forearm: washers on the output", ["elbow_output_screw_washer*"], frm=Z, frame="upper")
step("arm", "forearm: output screws", [f"elbow_output_screw_{k}" for k in range(1, 7)], frm=Z, frame="upper")

# wrist and gripper
step("arm", "wrist body goes on", ["wrist_body"], frm=Z, frame="wrist")
step("arm", "wrist body screws", ["wrist_screw*"], frm=Z, frame="wrist")
step("arm", "wrist body plugs", ["wrist_plug*"], frm=Z, frame="wrist")
step("roll", "roll motor", ["roll_motor"], frm=(-1, 0, 0), frame="wrist")
step("roll", "roll motor flange", ["motor_flange"], frm=X, frame="wrist")
step("roll", "roll motor screws", ["roll_motor_screw*"], frm=X, frame="wrist")
step("roll", "roll sensor", ["roll_sensor"], frm=X, frame="wrist")
step("hub", "roll hub", ["roll_hub"], frm=X, frame="grip")
step("hub", "roll hub: magnet", ["roll_magnet"], frm=(-1, 0, 0), frame="grip")
step("hub", "roll hub: inserts", ["hub_insert*"], frm=X, frame="grip")
step("hub", "roll hub: nut", ["hub_nut"], frm=(-1, 0, 0), frame="grip")
step("arm", "roll motor slides in", bring="roll", frm=X, frame="wrist")
step("arm", "roll hub goes on the shaft", bring="hub", frm=X, frame="grip")
step("arm", "roll hub: set screw", ["hub_setscrew"], frm=(0, 1, 0), frame="grip")
step("nose", "nose", ["nose"], frm=X, frame="wrist")
step("nose", "nose: bearing", ["nose_bearing"], frm=(-1, 0, 0), frame="wrist")
step("nose", "nose: magnet", ["tilt_magnet"], frm=B, frame="wrist")
step("arm", "nose goes on", bring="nose", frm=X, frame="wrist")
step("arm", "nose screws", ["nose_screw*"], frm=X, frame="wrist")
step("arm", "gripper body", ["grip_body"], frm=X, frame="grip")
step("arm", "gripper body screws", ["gripper_screw*"], frm=X, frame="grip")
step("arm", "servo", ["servo"], frm=X, frame="grip")
step("arm", "gripper pinion", ["grip_pinion"], frm=X, frame="grip")
step("arm", "jaws", ["jaw_a", "jaw_b"], frm=X, frame="grip")
step("arm", "gripper lid", ["grip_lid_a"], frm=(0, -1, 0), frame="grip")
step("arm", "gripper lid, other half", ["grip_lid_b"], frm=(0, 1, 0), frame="grip")
step("arm", "gripper lid screws, jaws closed", ["lid_screw_1", "lid_screw_2", "lid_screw_7", "lid_screw_8"], frm=X, frame="grip")
step("arm", "gripper lid screws, jaws open", [f"lid_screw_{k}" for k in (3, 4, 5, 6)], frm=X, frame="grip",
     shift={"jaw_a": (0, -STROKE, 0), "jaw_b": (0, STROKE, 0)})

# covers, once the cables are in
step("arm", "upper cover", ["upper_cover"], frm=Z, frame="upper")
step("arm", "upper cover screws", ["cover_screw*"], frm=Z, frame="upper")
step("arm", "turret back", ["turret_back"], frm=B, frame="turret")
step("arm", "turret back screws", ["back_screw*"], frm=B, frame="turret")
step("arm", "plugs", ["cover_plug*"], frm=Z, frame="upper")
step("arm", "plugs", ["back_plug*"], frm=B, frame="turret")
step("arm", "plugs", ["forearm_plug*"], frm=B, frame="fore")
