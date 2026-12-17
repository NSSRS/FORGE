"""Reference governor for one explicitly mapped motor at a time. ENCOS retains the inner Mode 2 velocity servo.

These are provisional bench settings, not ENCOS tuning parameters. Never use
the position window to replace the native driver's instantaneous speed trip.
"""
from collections import deque
import math

from motors import MotorError


# Keep physical slots even when the preceding passages are empty.
SLOTS = {1: 0, 2: 1, 3: 3, 4: 4}


class SingleMotorGovernor:
    BASE_RPM = 2.0
    MAX_STAGE_RPM = 4.30  # Bounds ramp time and leaves a >=1.4 s plateau.
    MAX_SLOPE = 1.5  # RPM/s, matches the peak slope of the two-second cubic.
    PERIOD_S = .010
    WINDOW_S = 0.100
    MAX_AGE_S = 0.075
    SPEED_MARGIN = .30        # Feedback tolerance only. Never multiply a command.
    TRIP_RESERVE_RPM = .25    # Leave room before the independent raw trip.
    SPEED_CONFIRMATIONS = 3    # Distinct velocity observations, not Python ticks.
    PEAK_WINDOW_S = .200      # Also respond to separate excursions near the hard trip.
    RIPPLE_WINDOW_S = .400    # Look for swings on both sides of the previous request.
    RIPPLE_COUNT = 2          # A high inside the trip reserve needs no second high.
    CURRENT_WARNING_A = 1.0
    TRACKING_ERROR_RPM = 0.4
    BACKOFF_RPM = 0.25
    SETTLE_S = 0.25

    def __init__(self, motor_id, rpm=BASE_RPM, *, weld_trip_6=False):
        if (type(motor_id) is not int or motor_id not in SLOTS
                or isinstance(rpm, bool) or not 1 <= rpm <= self.MAX_STAGE_RPM):
            raise ValueError('Invalid single-motor ID or speed')
        self.motor_id = motor_id
        self.slot = SLOTS[motor_id]
        self.rpm = self.cap = rpm
        # Retain the original 2 RPM driver's limits on slower rounds.
        self.ceiling = max(self.BASE_RPM, rpm)
        if weld_trip_6 and (motor_id != 1 or rpm != 2.865):
            raise ValueError('6 RPM trip requires motor 1 at 2.865 RPM')
        self.weld_trip_6 = weld_trip_6
        self.sustained_rpm = self.ceiling + 1.
        self.trip_rpm = 6. if weld_trip_6 else self.sustained_rpm
        self.warning_rpm = min(rpm * (1. + self.SPEED_MARGIN),
                               self.sustained_rpm - self.TRIP_RESERVE_RPM)
        self.ramp_s = max(2., 1.5 * rpm / self.MAX_SLOPE)
        # Each cubic edge integrates to half its duration at the plateau.
        self.travel_limit_deg = 6 * rpm * (10. - self.ramp_s) + 4.

    def start_leg(self, direction, start_deg):
        # Keep any lower cap through reversal. Never restore speed automatically.
        if direction not in (-1, 1) or not math.isfinite(start_deg):
            raise MotorError('Invalid starting position or direction')
        self.direction = direction
        self.start_deg = start_deg
        self.history = deque()
        self.previous = self.elapsed = self.next_change = 0.
        self.position_rpm = None
        self.velocity_stamp = None
        self.pending_peak_s = None
        self.speed_events = 0
        self.near_trip_stamps = deque()
        self.ripple = deque()
        self.rise_pause_s = 0.
        self.high_speed_samples = 0
        self.stalled_since = None

    def _observe_speed(self, stamp, speed):
        """Count new velocity observations. Position ACKs can repeat the cached speed."""
        if self.velocity_stamp is not None:
            if stamp < self.velocity_stamp:
                raise MotorError(f'Motor {self.motor_id} velocity time moved backwards')
            if stamp == self.velocity_stamp:
                return
        self.velocity_stamp = stamp
        if self.weld_trip_6:
            if abs(speed) > self.sustained_rpm:
                if self.pending_peak_s is not None or self.previous < 2. or self.direction * speed <= 0.:
                    raise MotorError('Repeated or unexpected motor 1 overspeed')
                self.pending_peak_s = stamp
            else:
                self.pending_peak_s = None
        while self.near_trip_stamps and stamp - self.near_trip_stamps[0] > self.PEAK_WINDOW_S:
            self.near_trip_stamps.popleft()
        if abs(speed) >= self.warning_rpm:
            if self.high_speed_samples == 0:
                self.speed_events += 1
                # Only count separate excursions within the final reserve below the trip.
                if abs(speed) >= self.trip_rpm - self.TRIP_RESERVE_RPM:
                    self.near_trip_stamps.append(stamp)
            self.high_speed_samples += 1
        else:
            self.high_speed_samples = 0

    def _ripple_limit(self, stamp, speed, reference):
        """Reserve margin for observed swings before the ramp reaches the trip.

        Only called for a new velocity timestamp. Estimate the peak/command
        ratio above 2 RPM during the rise or hold. Never divide by a small
        starting request or use coast-down lag to predict the next leg.
        """
        if self.previous < self.BASE_RPM or abs(reference) < self.previous:
            self.ripple.clear()
            return None
        while self.ripple and stamp - self.ripple[0][0] > self.RIPPLE_WINDOW_S:
            self.ripple.popleft()
        signed = self.direction * speed
        error = signed - self.previous
        reserve = self.trip_rpm - self.TRIP_RESERVE_RPM
        allowance = reserve - self.rpm
        if abs(error) <= allowance:
            return None
        self.ripple.append((stamp, error, signed / self.previous, signed >= reserve))
        highs = [ratio for _, delta, ratio, _ in self.ripple if delta > 0]
        # The next high can already be a hard trip. Require corroborating lows
        # even for a near-trip peak, in either arrival order.
        lows = len(self.ripple) - len(highs)
        near_trip = any(urgent for _, _, _, urgent in self.ripple)
        if lows < self.RIPPLE_COUNT or (len(highs) < self.RIPPLE_COUNT and not near_trip):
            return None
        peak_ratio = max(highs)
        if peak_ratio * self.cap > reserve:
            return reserve / peak_ratio - self.BACKOFF_RPM
        return None

    def step(self, reference, elapsed, snapshot):
        """Use one cached observation before sending each bounded request."""
        dt = elapsed - self.elapsed
        if not 0 <= dt <= .030 or not 0 <= self.direction * reference <= self.rpm:
            raise MotorError(f'Invalid motor {self.motor_id} reference or update time')
        rows = snapshot['motors']
        if (snapshot['fault'] or snapshot['failed_exchanges'] or len(rows) != 1
                or (rows[0]['motor_id'], rows[0]['slot']) != (self.motor_id, self.slot) or rows[0]['error']):
            raise MotorError(f'Expected only healthy motor {self.motor_id} in slot {self.slot}')
        row = rows[0]
        now = snapshot['captured_monotonic_s']
        for field in ('position', 'velocity', 'electrical'):
            stamp = row[field + '_observed_s']
            if stamp is None or not 0 <= now - stamp < self.MAX_AGE_S:
                raise MotorError(f'Motor {self.motor_id} stale {field} observation')
        position, speed, current = row['position_deg'], row['velocity_rpm'], row['current_a']
        if any(x is None or not math.isfinite(x) for x in (position, speed, current)):
            raise MotorError(f'Incomplete motor {self.motor_id} feedback')
        if abs(speed) > self.trip_rpm or abs(current) > 2:
            raise MotorError(f'Motor {self.motor_id} exceeded diagnostic speed or current limit')
        travel = self.direction * (position - self.start_deg)
        if not -.5 <= travel <= self.travel_limit_deg:
            raise MotorError(f'Motor {self.motor_id} unexpected travel {travel:.3f} deg')

        stamp = row['position_observed_s']
        if self.history and stamp < self.history[-1][0]:
            raise MotorError(f'Motor {self.motor_id} position time moved backwards')
        if not self.history or stamp > self.history[-1][0]:
            self.history.append((stamp, position))
            while len(self.history) > 1 and stamp - self.history[1][0] >= self.WINDOW_S:
                self.history.popleft()
            t0, p0 = self.history[0]
            if stamp - t0 >= self.WINDOW_S:
                self.position_rpm = (position - p0) / (6 * (stamp - t0))

        reason = None
        if self.position_rpm is not None:
            measured = self.direction * self.position_rpm
            if measured < -.5:
                raise MotorError(f'Motor {self.motor_id} moving in the wrong direction')
            if self.previous >= .5 and measured < .2:
                if self.stalled_since is None:
                    self.stalled_since = elapsed
                if elapsed - self.stalled_since >= self.SETTLE_S:
                    raise MotorError(f'Motor {self.motor_id} stalled under load')
            else:
                self.stalled_since = None
            if abs(measured - self.previous) > self.TRACKING_ERROR_RPM:
                reason = 'tracking'
        if abs(current) >= self.CURRENT_WARNING_A:
            reason = 'current'
        # Never debounce current, encoder tracking, a hard limit or a fault.
        stamp = row['velocity_observed_s']
        fresh = stamp != self.velocity_stamp
        if self.pending_peak_s is not None and stamp - self.pending_peak_s > .030:
            raise MotorError('Motor 1 speed peak confirmation late')
        self._observe_speed(stamp, speed)
        if self.pending_peak_s is not None and now - self.pending_peak_s > .030:
            raise MotorError('Motor 1 speed peak missing confirmation')
        ripple_limit = self._ripple_limit(stamp, speed, reference) if fresh and not self.weld_trip_6 else None
        if reason is None and self.high_speed_samples:
            if self.high_speed_samples >= self.SPEED_CONFIRMATIONS:
                reason = 'speed'
            elif not self.weld_trip_6 and len(self.near_trip_stamps) >= self.SPEED_CONFIRMATIONS:
                reason = 'repeated_speed_peaks'

        reduced = reason is not None and elapsed >= self.next_change
        if reduced:
            self.cap = min(self.cap, self.previous) - self.BACKOFF_RPM
            self.next_change = elapsed + self.SETTLE_S
        # A predicted limit never delays a current, tracking or speed response.
        if ripple_limit is not None and ripple_limit < self.cap:
            self.cap = ripple_limit
            reduced = True
            reason = reason or 'speed_ripple'
        if self.cap < .5:
            raise MotorError(f'Motor {self.motor_id} cannot maintain minimum speed ({reason})')

        # A late tick cannot spend two ticks' worth of acceleration at once.
        up_step = self.MAX_SLOPE * min(dt, self.PERIOD_S)
        limit = max(self.cap, self.previous - self.MAX_SLOPE * dt)
        if self.high_speed_samples:
            # Pause the rising curve too, so a clear sample doesn't produce catch-up.
            # The falling curve and scheduled stop stay on the original clock.
            if self.elapsed - self.rise_pause_s < self.ramp_s:
                self.rise_pause_s += dt
            limit = min(limit, self.previous)
        request = min(abs(reference), self.previous + up_step, limit)
        self.previous, self.elapsed = request, elapsed
        return self.direction * request, dict(
            reference_rpm=reference, cap_rpm=self.cap, position_rpm=self.position_rpm,
            reported_rpm=speed, current_a=current, observation_s=now,
            velocity_observed_s=self.velocity_stamp, high_speed_samples=self.high_speed_samples,
            near_trip_events=len(self.near_trip_stamps), rise_pause_s=self.rise_pause_s,
            ripple_limit_rpm=ripple_limit, warning=reason, reduced=reduced)
