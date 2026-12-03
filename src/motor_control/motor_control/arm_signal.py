"""Color selection from the existing Damiao arm owner's cached feedback."""
import math


ARM_LIGHT_TOPIC = "/arm/signal_light"
ARM_LIGHT_COLORS = ("R", "Y", "G")


def arm_light_state(snapshot, goals=()):
    joints = [row for row in snapshot["motors"] if row["configured"]]
    if snapshot["fault"] or not joints or any(row["status"] not in (0, 1) for row in joints):
        return "R"
    moving = False
    for row in joints:
        moving |= row["stopping"]
        if not row["enabled"]:
            continue
        if (not row["feedback_valid"]
                or row["age_ms"] + snapshot["acquisition_duration_ms"] >= 100
                or not all(math.isfinite(row[field]) for field in ("position", "velocity"))):
            return "R"
        moving |= abs(row["velocity"]) >= 0.03
        if goals:
            position, velocity = goals[row["slot"]]
            moving |= abs(velocity) >= 0.01
            moving |= position is not None and abs(position - row["position"]) >= 0.01
    return "Y" if moving else "G"
