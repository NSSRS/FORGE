"""Append cached session evidence off the motor-owner thread."""

from datetime import datetime, timezone
from pathlib import Path
import tempfile

from motors.journal import SessionJournal


def new_session_report(root):
    """Keep each run's evidence and atomically point a fixed folder at the latest.

    Writers use the returned archive path, never the moving latest link, so a
    later launch cannot redirect an existing session's journal or final report.
    """
    directory = Path(root) / "build" / "weld"
    sessions = directory / "sessions"
    sessions.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ-")
    session = Path(tempfile.mkdtemp(prefix=stamp, dir=sessions))
    link = directory / f".latest-{session.name}"
    try:
        link.symlink_to(Path("sessions") / session.name, target_is_directory=True)
        link.replace(directory / "latest")
    finally:
        link.unlink(missing_ok=True)
    return session / "session.json"



def cached_arm_evidence(arm):
    """Read owner-maintained Python data only; never query the transport."""
    port = getattr(arm, "port", None)
    if port is None:
        return None
    report = port.report
    return dict(
        holding=port.holding,
        path_active=port.path_active,
        endpoint_hold=getattr(port, "endpoint_hold", False),
        target_raw_rad=dict(port.hold_targets),
        speed_allowance_rad_s=port.path_speeds.tolist(),
        last_samples={
            key: dict(value["last_sample"])
            for key, value in report.get("motion_summary", {}).items()
        },
        error=report.get("error"),
        fault_snapshot=report.get("fault_snapshot"),
        failure_states=report.get("failure_states"),
        dispatch_rejection=report.get("dispatch_rejection"),
        bus_diagnostics_after_stop=report.get("bus_diagnostics_after_stop"),
    )


def cached_chassis_evidence(chassis):
    """A passive snapshot failure must not interrupt stop/close handling."""
    if chassis is None:
        return None
    try:
        return chassis.cached_feedback()
    except Exception as exc:
        return dict(error=str(exc))
