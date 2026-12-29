"""Passive wall telemetry and offline CSV/torque summaries. Opens no transport."""

import csv
import json
import math
from pathlib import Path


def arm_telemetry(arm):
    if arm is None:
        return []
    try:
        value = arm.display_feedback()
        telemetry = value.telemetry or [{} for _ in range(6)]
        targets = getattr(getattr(arm, "port", None), "hold_targets", {})
        return [dict(row, joint=i + 1, position_deg=float(value.raw_deg[i]),
                     target_position_deg=None if i not in targets else math.degrees(targets[i]),
                     tracking_error_deg=None if i not in targets else math.degrees(targets[i]) - float(value.raw_deg[i]),
                     velocity_deg_s=float(value.velocity_deg_s[i]), age_ms=float(value.age_ms[i]))
                for i, row in enumerate(telemetry)]
    except Exception as exc:
        return [dict(error=str(exc))]


FIELDS = ("time_s", "stage", "state", "authority", "simulated", "motor", "source",
          "position_deg", "target_position_deg", "hold_error_deg", "tracking_error_deg", "velocity_rpm",
          "target_rpm", "current_a", "torque_nm", "torque_limit_nm", "temperature_c",
          "mos_c", "age_ms", "position_age_ms", "velocity_age_ms", "fresh", "enabled",
          "brake_engaged", "fault", "wall_mode", "exchanges", "failed_exchanges",
          "last_wkc", "expected_wkc", "max_cycle_gap_s", "dropped_records")


def _age(now, stamp):
    return None if stamp is None else (now - stamp) * 1000


def sample_rows(record, simulated):
    wall = record.get("wall")
    if not wall or "time_s" not in record:
        return
    now = record["time_s"]
    common = dict(time_s=now, stage=wall["stage"], state=record["state"],
                  authority=wall["authority"], simulated=simulated, fault=record.get("fault"),
                  dropped_records=record.get("dropped_records", 0))
    chassis = record.get("chassis") or {}
    snapshot = chassis.get("snapshot") or {}
    wheel_now = max(now, snapshot.get("captured_monotonic_s", now))
    for row in snapshot.get("motors", []):
        motor = row["motor_id"]
        def lookup(key):
            return (chassis.get(key) or {}).get(str(motor))
        age = _age(wheel_now, row.get("electrical_observed_s"))
        fresh = (age is not None and 0 <= age <= 250 and row.get("error") == 0
                 and not chassis.get("closed") and not snapshot.get("output_shutdown")
                 and not snapshot.get("fault"))
        yield dict(common, motor=f"W{motor}", source="current_curve_estimate",
                   position_deg=row.get("position_deg"), target_position_deg=lookup("hold_target_deg"),
                   hold_error_deg=lookup("hold_error_deg"), velocity_rpm=row.get("velocity_rpm"),
                   target_rpm=lookup("target_rpm"), current_a=row.get("current_a"),
                   torque_nm=lookup("estimated_torque_nm"), torque_limit_nm=lookup("torque_limits_nm"),
                   temperature_c=row.get("temperature_c"), age_ms=age,
                   position_age_ms=_age(wheel_now, row.get("position_observed_s")),
                   velocity_age_ms=_age(wheel_now, row.get("velocity_observed_s")), fresh=fresh,
                   enabled=None, brake_engaged=None, wall_mode=chassis.get("wall_mode"),
                   **{k: snapshot.get(k) for k in ("exchanges", "failed_exchanges", "last_wkc",
                                                  "expected_wkc", "max_cycle_gap_s")})
    for row in record.get("wall_arm", []):
        if "joint" not in row:
            continue
        age = row.get("age_ms")
        yield dict(common, motor=f"A{row['joint']}", source="driver_torque_feedback",
                   position_deg=row.get("position_deg"),
                   target_position_deg=row.get("target_position_deg"), tracking_error_deg=row.get("tracking_error_deg"),
                   velocity_rpm=row.get("velocity_deg_s", 0) / 6,
                   torque_nm=row.get("torque_feedback_nm"), torque_limit_nm=row.get("torque_trip_nm"),
                   temperature_c=row.get("rotor_c"), mos_c=row.get("mos_c"), age_ms=age,
                   fresh=age is not None and 0 <= age < 80 and record["state"] not in ("fault", "estopped", "resetting"),
                   enabled=row.get("enabled"))


def export_session(journal):
    """Run after the journal closes; preserve raw stale samples but exclude stats."""
    journal = Path(journal)
    # Explicit --output paths may share a directory. Namespace exports by the
    # journal so another completed session cannot turn a clean close into a
    # failure (and cancel a pending gun switch). Exclusive writes still protect
    # the same session against overwrite.
    csv_path = journal.with_suffix(".motors.csv")
    summary_path = journal.with_suffix(".torque-summary.json")
    stats, events = {}, []
    simulated, dropped, malformed = True, 0, 0
    first_fault = None
    with journal.open() as source, csv_path.open("x", newline="") as target:
        writer = csv.DictWriter(target, fieldnames=FIELDS)
        writer.writeheader()
        for line in source:
            try:
                record = json.loads(line)
            except ValueError:
                malformed += 1
                continue
            if record.get("kind") == "session":
                simulated = record.get("simulated", True)
            dropped = max(dropped, record.get("dropped_records", 0))
            first_fault = first_fault or record.get("fault") or (record.get("wall") or {}).get("first_fault")
            events.extend(record.get("events", []))
            # Before/after reset and close records remain raw evidence; avoid
            # counting those additional snapshots as regular torque samples.
            if record.get("kind") != "sample":
                continue
            for row in sample_rows(record, simulated):
                writer.writerow(row)
                key = f"{row['stage']}/{row['state']}/{row['motor']}"
                stat = stats.setdefault(key, dict(samples=0, valid_torque_samples=0, excluded=0,
                                                sum_nm=0., sum_squared_nm=0., peak_abs_nm=0.,
                                                source=row["source"], first_s=row["time_s"], last_s=row["time_s"]))
                stat["samples"] += 1
                stat["last_s"] = row["time_s"]
                torque = row.get("torque_nm")
                if simulated or not row["fresh"] or torque is None or not math.isfinite(torque):
                    stat["excluded"] += 1
                    continue
                stat["valid_torque_samples"] += 1
                stat["sum_nm"] += torque
                stat["sum_squared_nm"] += torque * torque
                stat["peak_abs_nm"] = max(stat["peak_abs_nm"], abs(torque))
    for stat in stats.values():
        count = stat["valid_torque_samples"]
        stat["mean_nm"] = stat.pop("sum_nm") / count if count else None
        stat["rms_nm"] = math.sqrt(stat.pop("sum_squared_nm") / count) if count else None
        if not count:
            stat["peak_abs_nm"] = None
        stat["observed_span_s"] = stat.pop("last_s") - stat.pop("first_s")
    summary = dict(schema="forge.wall_torque_summary", version=1, simulated=simulated,
                   orientation="head_up_vertical", calibrated_torque_measurement=False,
                   statistics="sample-weighted; simulated/stale/missing values excluded",
                   wheel_source="EC-A4310-P2-36 24 V stall current curve estimate",
                   arm_source="driver torque feedback", first_fault=first_fault,
                   dropped_records=dropped, malformed_lines=malformed, stages=stats, events=events)
    with summary_path.open("x") as target:
        json.dump(summary, target, indent=2, allow_nan=False)
    return dict(csv=str(csv_path), summary=str(summary_path))
