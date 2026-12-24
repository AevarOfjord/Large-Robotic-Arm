"""Moves the gripper from closed to open and looks for contact, including the servo."""
import arm
from meshes import to_manifold as M
from shapes import box, xcyl
la, lb = (M(s) for s in arm.grip_lids())
body, lid = M(arm.grip_body()), la + lb
print("lid halves overlap:", round((la ^ lb).volume(), 1), "mm3")
servo = M(box((47, 69.5), (-16.8, 6), (-6.1, 6.1)).union(box((63, 65.5), (-21.6, 10.8), (-6.1, 6.1))).union(xcyl(11.8, 69.4, 73.5)))
print("servo in body:", round((servo ^ body).volume(), 1), "mm3")
bad = (servo ^ body).volume() > 1
for i in range(6):
    o = arm.STROKE * i / 5
    a, b = (M(j) for j in arm.jaw_pair(o))
    v = [round((x ^ y).volume(), 1) for x, y in ((a, body), (a, lid), (b, body), (b, lid), (a, b), (a, servo), (b, servo))]
    bad |= max(v) > 0.5
    print(f"open {2*o:.0f} mm:", "free" if max(v) <= 0.5 else v)
raise SystemExit(bad)
