"""One bounded, disabled-only observation for the arm reference guide."""
from datetime import datetime, timezone
import math
import time

from .arm_endpoint import settled_endpoint
from .arm_observation import ArmObservation


def read_reference(plan, port, *, supported, cancelled):
    """Own the MC02 only for this read. Never accept a passive or partial pose."""
    if not supported:
        raise ValueError("Confirm mechanical support and disabled motors first.")
    if cancelled():
        raise RuntimeError("Read canceled.")
    source = ArmObservation(plan, port=port, refresh_disabled=True, supported=True)
    try:
        if not source.evidence["identity_verified"]:
            raise RuntimeError("Unverified motor routes.")
        samples, windows = [], []
        for _ in range(2):
            for _ in range(8):
                if samples:
                    time.sleep(.09)
                if cancelled():
                    raise RuntimeError("Read canceled.")
                samples.append(source.sample())
            windows.append(settled_endpoint(samples[-8:], time.monotonic()))
        means = settled_endpoint(samples, time.monotonic())
        if len({s["generation"] for s in samples}) != len(samples):
            raise ValueError("Repeated snapshot. Check the connection.")
        for sample in samples:
            for row, motor in zip(sample["feedback"], plan["motors"]):
                if any(row[k] != motor[k] for k in ("bus", "can_id", "feedback_id")):
                    raise ValueError("Unexpected CAN route.")
                if not math.isclose(math.degrees(row["raw_position_rad"]), row["raw_position_deg"], abs_tol=1e-8):
                    raise ValueError("Encoder units disagree.")
                if abs(row["raw_position_rad"]) > motor["ranges"]["pmax"]:
                    raise ValueError("Reading outside the encoder protocol range.")
        result = dict(created_utc=datetime.now(timezone.utc).isoformat(), port=port,
                      mean_raw_deg=means, window_means_deg=windows, samples=samples,
                      controller=source.evidence, feedback=samples[-1]["feedback"],
                      peak_age_ms=max(row["age_ms"] for s in samples for row in s["feedback"]),
                      span_s=samples[-1]["host_received_monotonic_s"]-samples[0]["host_received_monotonic_s"])
    finally:
        source.close()
    return result
