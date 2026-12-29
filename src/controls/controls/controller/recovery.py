"""Bounded startup routes under the shared pose policy; no transport or wrapping."""

import numpy as np


RECOVERY_CLEARANCE_MM = 2.0
# Operator-selected planning, preload and hold-activation tolerance.
START_TOLERANCE_DEG = 0.5


def recovery_path(geometry, start, goal, settings):
    """Try direct, deadline-aware coordinated motion, then stopped-axis routes.

    Nodes mix the measured start and standby coordinates: at most 64 poses and
    192 directed edges. A final three-leg search adds at most 54 edge checks.
    No fixed wrist-first assumption, unbounded search, or
    changes to the selected spatial policy. Every edge and the joined spline are
    checked; failure leaves the operator responsible for supported repositioning.
    """
    from .weld_plan import JointPath, finite_vector, move_path, speed_report

    start, goal = finite_vector(start, "recovery start"), finite_vector(goal, "standby")
    geometry.check(start, clearance_mm=RECOVERY_CLEARANCE_MM)
    geometry.check(goal, clearance_mm=RECOVERY_CLEARANCE_MM)
    direct = move_path(start, goal, settings)
    try:
        geometry.validate_path(direct, clearance_mm=RECOVERY_CLEARANCE_MM)
        return direct, dict(version=1, route="direct checked recovery",
                            waypoint_times_s=[direct.duration], checked_edges=1,
                            clearance_mm=RECOVERY_CLEARANCE_MM, joint_order=None)
    except ValueError as exc:
        direct_error = str(exc)

    checked = 1
    if settings.preparation_deadline_s is not None:
        # Give each joint its own smooth rest-to-rest duration. A shorter joint
        # move may finish while another continues, avoiding the straight-line
        # configuration path without introducing six separate stopped moves.
        # This is one bounded candidate, not an unchecked shortcut. The same
        # full clearance/cable policy and later coupled torque retiming apply.
        from pathlib import Path
        from .limits import motor_constraints
        from .weld_plan import retime
        constraints = motor_constraints(Path(__file__).resolve().parents[4],
            settings.max_speed_deg_s, profile=settings.limit_profile,
            torque_trips_nm=settings.torque_trips_nm)
        speed = np.minimum(settings.max_speed_deg_s,
                           [row['deployment_deg_s'] for row in constraints['joints']])
        distance = abs(goal - start)
        duration = np.maximum(.5, np.maximum(1.95 * distance / speed,
            np.sqrt(6 * distance / (.9 * settings.max_accel_deg_s2))))
        end = float(max(duration))
        times = np.linspace(0, end, max(61, int(np.ceil(end / .02)) + 1))
        phase = np.clip(times[:, None] / duration, 0, 1)
        progress = 10 * phase**3 - 15 * phase**4 + 6 * phase**5
        candidate = JointPath(times, start + (goal - start) * progress)
        candidate, scale = retime(candidate, speed, .9 * settings.max_accel_deg_s2)
        checked += 1
        try:
            geometry.validate_path(candidate, clearance_mm=RECOVERY_CLEARANCE_MM)
        except ValueError:
            pass  # Preserve the bounded stopped-route fallback.
        else:
            return candidate, dict(version=1, route="checked independent-axis recovery",
                waypoint_times_s=[candidate.duration], checked_edges=checked,
                clearance_mm=RECOVERY_CLEARANCE_MM, joint_order=None,
                axis_motion_seconds=(duration * scale).tolist())

    axes = [i for i in range(6) if abs(goal[i] - start[i]) > 1e-9]
    complete = (1 << len(axes)) - 1
    parents = {0: None}

    def pose(mask):
        raw = start.copy()
        for bit, axis in enumerate(axes):
            if mask & (1 << bit):
                raw[axis] = goal[axis]
        return raw

    def search(mask):
        nonlocal checked
        if mask == complete:
            return True
        # Every complete route moves each changed axis once. Breadth-first
        # search checks most of the 64-node lattice before reaching any goal,
        # without improving the number of stops. Follow a checked order to its
        # goal first, then backtrack through the same bounded graph if blocked.
        for bit in range(len(axes)):
            following = mask | (1 << bit)
            if following == mask or following in parents:
                continue
            edge = move_path(pose(mask), pose(following), settings)
            checked += 1
            try:
                geometry.validate_path(edge, clearance_mm=RECOVERY_CLEARANCE_MM)
            except ValueError:
                continue
            parents[following] = (mask, edge)
            if search(following):
                return True
        return False

    search(0)

    split = None
    edges = []
    if complete in parents and complete:
        mask = complete
        while mask:
            mask, edge = parents[mask]
            edges.append(edge)
        edges.reverse()
    elif len(axes) >= 2:
        # A fully lowered and a fully raised pose can both obstruct a crossing.
        # Stop partway, cross with that joint fixed, then finish its travel.
        # Stay inside the start/goal box. Never substitute a projected start.
        for fraction in (.5, .25, .75):
            for axis in axes:
                if abs(goal[axis] - start[axis]) * min(fraction, 1 - fraction) <= 1e-9:
                    continue
                first, second = start.copy(), goal.copy()
                first[axis] = second[axis] = start[axis] + fraction * (goal[axis] - start[axis])
                trial = []
                for a, b in ((start, first), (first, second), (second, goal)):
                    edge = move_path(a, b, settings)
                    checked += 1
                    try:
                        geometry.validate_path(edge, clearance_mm=RECOVERY_CLEARANCE_MM)
                    except ValueError:
                        break
                    trial.append(edge)
                if len(trial) == 3:
                    split = dict(joint=axis + 1, fraction=fraction)
                    edges = trial
                    break
            if edges:
                break

    if not edges:
        raise ValueError(
            "No checked recovery route to standby. Keep supported and reposition/replan; "
            "bounded joint-order and intermediate searches exhausted. Direct route: " + direct_error
        )
    times, positions, stops = [0.0], [start], []
    for index, edge in enumerate(edges):
        offset = times[-1]
        times.extend((offset + edge.times[1:]).tolist())
        positions.extend(edge.positions[1:])
        stops.append(times[-1])
        if index != len(edges) - 1:
            # A flat interval forces zero PCHIP velocity at the waypoint.
            times.append(times[-1] + 0.2)
            positions.append(edge.positions[-1])
    joined = JointPath(times, positions)
    scale = max(1.0, speed_report(joined, settings)["additional_time_scale"] * 1.01)
    joined = JointPath(np.asarray(times) * scale, positions)
    stops = [t * scale for t in stops]
    geometry.validate_path(joined, clearance_mm=RECOVERY_CLEARANCE_MM)
    if not speed_report(joined, settings)["within_limits"]:
        raise ValueError("Joined recovery exceeds motion limits")
    report = dict(version=1, waypoint_times_s=stops, checked_edges=checked,
                  clearance_mm=RECOVERY_CLEARANCE_MM, joint_order=None)
    if split:
        report.update(route="checked intermediate recovery", intermediate=split)
    else:
        report.update(route="checked joint-order recovery",
                      joint_order=[int(np.flatnonzero(abs(e.positions[-1] - e.positions[0]) > 1e-9)[0]) + 1
                                   for e in edges])
    return joined, report
