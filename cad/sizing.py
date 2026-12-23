"""How much the arm can lift at full stretch, for a given reach.

Masses are estimates and motor torque at speed is an assumption until the
shoulder test measures it. Change the constants and rerun.
"""
G = 9.81
MOTOR = 0.28            # kg, 17HS4401
USABLE = 0.25           # Nm per motor while turning slowly on 12 V (0.42 is standstill)
EFF2, EFF1 = 0.85, 0.92 # two-stage and one-stage gear efficiency
MOVE = 1.2              # extra for acceleration
RATIO = {"shoulder": 42, "elbow": 25, "wrist": 5}


def torques(reach, payload):
    """Gravity torque at shoulder, elbow, wrist, arm straight out and level."""
    hand = 0.12
    link = (reach - hand) / 2
    elbow, wrist = link, 2 * link
    k = link / 0.22                       # links get heavier as they get longer
    m = [(0.27 * k, link / 2), (MOTOR + 0.22, elbow),        # upper arm, elbow gearbox
         (0.18 * k, elbow + link / 2), (MOTOR + 0.08, wrist - 0.06),  # forearm, wrist motor
         (MOTOR + 0.05, wrist + 0.04), (0.12, wrist + 0.09), # roll motor, gripper + servo
         (payload, reach)]
    return {n: G * sum(w * (x - p) for w, x in m if x > p)
            for n, p in (("shoulder", 0), ("elbow", elbow), ("wrist", wrist))}


def limit(j):
    return USABLE * RATIO[j] * (EFF1 if j == "wrist" else EFF2) / MOVE


if __name__ == "__main__":
    print("limits (Nm):", {j: round(limit(j), 1) for j in RATIO})
    for reach in (0.40, 0.45, 0.50, 0.55, 0.60, 0.65, 0.70):
        best, why = -1, ""
        p = 0
        while p < 2:
            t = torques(reach, p)
            over = [j for j in t if t[j] > limit(j)]
            if over:
                why = over[0]
                break
            best, p = p, p + 0.01
        t = torques(reach, max(best, 0))
        print(f"reach {reach*1000:.0f} mm: payload {best*1000:.0f} g, limited by {why};",
              {j: round(v, 1) for j, v in t.items()})
