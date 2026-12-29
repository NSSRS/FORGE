"""Experimental welding sequencer and single-owner simulated Modbus transport.

No physical backend is selected here: the installed receive map and hardware
stop circuit are unknown. The simulator's feedback is explicitly synthetic.
"""

from collections import deque
from dataclasses import dataclass
import threading
import time

from .registers import ControlWord, SendImage, WorkMode


@dataclass(frozen=True)
class Recipe:
    mode: WorkMode = WorkMode.DC_SYNERGIC
    primary_raw: int = 30
    secondary_raw: int = 120
    job: int = 0

    def image(self, **signals):
        control = ControlWord(self.mode, **signals)
        return (SendImage(control, job=self.job) if self.mode == WorkMode.JOB else
                SendImage(control, primary_raw=self.primary_raw, secondary_raw=self.secondary_raw))


class SimulatedWelder:
    """In-memory FC16 sink with synthetic ready/fault/arc feedback, never I/O."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.words = (0,)
        self.started = None
        self.failure = None

    def write_registers(self, address, words):
        if self.failure == "link":
            raise OSError("Injected simulated communication loss")
        if address != 0:
            raise ValueError("Simulator uses its own address 0, not an installed-machine address")
        self.words = tuple(words)
        requested = (self.words[0] & 3) == 3
        if requested and self.started is None:
            self.started = self.clock()
        elif not requested:
            self.started = None

    def feedback(self):
        if self.failure == "link":
            raise OSError("Injected simulated communication loss")
        return dict(ready=self.failure != "welder", fault=self.failure == "welder",
                    arc=(self.started is not None and self.clock() - self.started >= .10
                         and self.failure not in ("arc", "welder")))

    def close(self):
        pass


class WeldingCell:
    """Thread-safe intent interface; one worker alone owns the welder adapter.

    Mutations invalidate command generations. A late acknowledgement cannot
    restore readiness after a stop. Stop requests never wait for transport I/O.
    There are no retries of uncertain active commands or automatic reconnects.
    """

    LEASE_S = .15
    FEEDBACK_S = .15
    ARC_TIMEOUT_S = 2.0
    SERVICE_S = 2.0
    SERVICES = ("gas_test", "wire_forward", "wire_reverse", "touch_sense", "fault_reset")

    def __init__(self, *, factory=SimulatedWelder, clock=time.monotonic):
        self.clock, self.factory = clock, factory
        self.lock = threading.RLock()
        self.wake = threading.Event()
        self.finish = threading.Event()
        self.recipe = Recipe()
        self.state = "disconnected"
        self.connected = False
        self.armed = self.estopped = False
        self.fault = None
        self.reason = "Connect the simulated welder. Physical welder output is unavailable."
        self.heartbeat = 0.0
        self.intent = False
        self.motion = "idle"
        self.feedback_at = None
        self.feedback = dict(ready=False, fault=False, arc=False)
        self.desired = self.recipe.image().words
        self.acknowledged = None
        self.revision = 0
        self.generation = 0
        self.ack_revision = -1
        self.service = None
        self.service_until = None
        self.start_at = None
        self.connect_requested = False
        self.reset_requested = False
        self.injection = None
        self.events = deque(maxlen=200)
        self._event_id = 0
        self._thread = threading.Thread(target=self._run, name="main2-welder-simulator", daemon=True)

    def start(self):
        self._thread.start()

    def _event(self, action, **values):
        self._event_id += 1
        self.events.append(dict(id=self._event_id, time_s=self.clock(), action=action, **values))

    def _command(self, **signals):
        words = self.recipe.image(**signals).words
        if words != self.desired:
            self.desired = words
            self.revision += 1
            self._event("command", words=list(words))
            self.wake.set()

    def _stop(self, reason):
        active = self.armed or self.service is not None or bool(self.desired[0] & 0x1F03)
        self.armed = False
        self.service = self.service_until = self.start_at = None
        self._command()
        self.state = ("estopped" if self.estopped else "fault" if self.fault else
                      "disarmed" if self.connected else "disconnected")
        if active:
            self.reason = reason
            self._event("disarm", reason=reason)

    def stop(self, reason="Operator disarmed welding", *, estop=False):
        with self.lock:
            self.generation += 1
            if estop:
                self.estopped = True
                self.reset_requested = False
                # Even an already-clear word invalidates any pending reset/ack.
                self.revision += 1
                self.reason = "Software E-stop latched; reconnect/reset stays disarmed."
                self._event("estop")
                self.wake.set()
            self._stop(reason)

    def _fault(self, reason):
        self.reset_requested = False
        if self.fault is None:
            self.fault = reason
            self.reason = reason
            self._event("fault", reason=reason)
        self._stop(reason)

    def update_motion(self, state, *, allowed, fault=False):
        """Called by the motion owner, never by telemetry or the GUI heartbeat."""
        with self.lock:
            self.heartbeat, self.intent, self.motion = self.clock(), bool(allowed), state
            if state == "estopped":
                if not self.estopped:
                    self.stop("Motion E-stop", estop=True)
            elif fault:
                self._stop("Motion fault; welding disarmed")
            elif not allowed:
                self._stop("Focus/heartbeat/intent lost; explicitly re-arm")
            elif state not in ("ready", "welding") and self.armed:
                self._stop("Motion left Ready/running; explicitly re-arm")
            if self.service and state in ("verifying_hold", "endpoint_recovery", "initial", "approach", "welding"):
                self._stop("Motion started; service output cleared")

    def command_token(self):
        with self.lock:
            return self.generation

    def _usable(self, expected_generation=None):
        if expected_generation is not None and expected_generation != self.generation:
            raise ValueError("Command cancelled by a newer stop; use fresh input")
        now = self.clock()
        if self.estopped or self.fault:
            raise ValueError("Welder stop/fault is latched; explicitly reconnect/reset first")
        if not self.connected or self.feedback_at is None or now - self.feedback_at >= self.FEEDBACK_S:
            raise ValueError("Fresh simulated welder feedback is required")
        if not self.intent or now - self.heartbeat >= self.LEASE_S:
            raise ValueError("Return focus to MAIN 3 before arming or service commands")
        if self.feedback["fault"] or not self.feedback["ready"]:
            raise ValueError("Simulated welder is not ready")

    def connect(self):
        with self.lock:
            self.generation += 1
            self._stop("Explicit connection requested; outputs disarmed")
            self.reset_requested = True
            self.connect_requested = True
            self.revision += 1
            self.reason = "Connecting simulator and acknowledging an all-off image…"
            self.wake.set()

    def configure(self, recipe):
        recipe.image()  # Validate before changing any session state.
        with self.lock:
            if self.armed or self.service:
                raise ValueError("Disarm welding and release service outputs before editing the recipe")
            self.recipe = recipe
            self._command()
            self._event("recipe", words=list(self.desired))

    def arm(self, expected_generation=None):
        with self.lock:
            self._usable(expected_generation)
            if self.motion != "ready" or self.service:
                raise ValueError("Reach the checked weld start and release service controls before arming")
            if self.feedback["arc"]:
                raise ValueError("Unexpected simulated arc feedback; arming blocked")
            self.armed, self.state = True, "arming"
            self.reason = "Requesting E02 robot ready; waiting for command acknowledgement."
            self._command(robot_ready=True)
            self._event("arm")

    def start_weld(self, expected_generation=None):
        with self.lock:
            self._usable(expected_generation)
            if self.state != "ready" or self.motion != "ready" or not self.armed:
                raise ValueError("Arm welding and wait for acknowledged E02 before Start")
            self.state, self.start_at = "starting", self.clock()
            self.reason = "E01 requested; waiting for simulated arc confirmation before motion."
            self._command(robot_ready=True, weld_start=True)
            self._event("start")

    def service_start(self, name, expected_generation=None):
        with self.lock:
            self._usable(expected_generation)
            if name not in self.SERVICES:
                raise ValueError("Unknown service output")
            if self.armed or self.service or self.motion not in ("idle", "paused", "planned", "ready", "complete"):
                raise ValueError("Service outputs require disarmed, stationary operation; only one at a time")
            self.service = name
            self.service_until = self.clock() + (.25 if name == "fault_reset" else self.SERVICE_S)
            self.state = "service"
            self.reason = f"Simulated {name}; release to clear (maximum {self.service_until - self.clock():.2f} s)."
            self._command(**{name: True})
            self._event("service", signal=name)

    def inject(self, failure):
        if failure not in (None, "link", "welder", "arc"):
            raise ValueError("Unknown simulated failure")
        with self.lock:
            self.injection = failure
            self._event("simulation_injection", failure=failure)
            self.wake.set()

    def snapshot(self):
        with self.lock:
            age = None if self.feedback_at is None else max(0, self.clock() - self.feedback_at)
            fresh = age is not None and age < self.FEEDBACK_S
            permit = (self.state == "welding" and self.armed and not self.estopped and not self.fault
                      and fresh and self.intent and self.clock() - self.heartbeat < self.LEASE_S
                      and self.feedback["arc"] and self.feedback["ready"] and not self.feedback["fault"]
                      and self.ack_revision == self.revision)
            return dict(state=self.state, connected=self.connected, armed=self.armed,
                        estopped=self.estopped, fault=self.fault, reason=self.reason,
                        desired=list(self.desired), acknowledged=(None if self.acknowledged is None else list(self.acknowledged)),
                        command_acknowledged=self.ack_revision == self.revision,
                        feedback=dict(self.feedback), feedback_age_s=age, feedback_fresh=fresh,
                        motion_permitted=bool(permit), motion_allowed=self.intent, service=self.service,
                        simulated=True, physical_estop_configured=False,
                        physical_feedback_configured=False, events=list(self.events))

    def _run(self):
        client = None
        attempted_revision = -1
        try:
            while not self.finish.is_set():
                self.wake.clear()
                with self.lock:
                    reconnect = self.connect_requested
                    self.connect_requested = False
                    if self.clock() - self.heartbeat >= self.LEASE_S:
                        self._stop("Motion-owner heartbeat expired; explicitly re-arm")
                    if self.service_until is not None and self.clock() >= self.service_until:
                        self._stop("Service time limit reached; release and press again")
                    words, revision = self.desired, self.revision
                    injection = self.injection
                if reconnect:
                    if client is not None:
                        client.close()
                    client = self.factory()
                    attempted_revision = -1
                    with self.lock:
                        self.connected = False
                        self.feedback_at = None
                if client is not None:
                    try:
                        client.failure = injection
                        if attempted_revision != revision:
                            attempted_revision = revision  # Never replay an uncertain write.
                            client.write_registers(0, words)
                            with self.lock:
                                self.acknowledged = words
                                if revision == self.revision:
                                    self.ack_revision = revision
                                self._event("acknowledged", words=list(words), revision=revision)
                        feedback = client.feedback()
                        with self.lock:
                            self.connected = True
                            self.feedback, self.feedback_at = feedback, self.clock()
                            if feedback["fault"]:
                                self._fault("Simulated welder fault")
                            elif (self.reset_requested and revision == self.revision
                                  and self.ack_revision == revision and not (words[0] & 0x1F03)
                                  and feedback["ready"] and not feedback["arc"]):
                                self.reset_requested = self.estopped = False
                                self.fault = None
                                self._stop("Reconnect complete; outputs remain disarmed")
                                self.reason = "Simulator connected. Select outputs, prepare motion, then explicitly arm welding."
                                self._event("reconnected", disarmed=True)
                            if self.armed and not feedback["ready"]:
                                self._fault("Simulated welder ready signal lost")
                            if (feedback["arc"] and not (self.desired[0] & 1)
                                    and self.ack_revision == self.revision):
                                self._fault("Unexpected simulated arc while E01 is off")
                            if self.state == "arming" and self.ack_revision == self.revision:
                                self.state = "ready"
                                self.reason = "E02 acknowledged. Start welding requires an explicit command."
                            if self.state == "starting":
                                if self.ack_revision == self.revision and feedback["arc"]:
                                    self.state = "welding"
                                    self.reason = "Simulated arc confirmed; checked motion may start."
                                    self._event("simulated_arc_confirmed")
                                elif self.clock() - self.start_at >= self.ARC_TIMEOUT_S:
                                    self._fault("Simulated arc confirmation timed out")
                            elif self.state == "welding" and not feedback["arc"]:
                                self._fault("Simulated arc feedback lost")
                    except Exception as exc:
                        with self.lock:
                            self.connected = False
                            self.feedback_at = None
                            self.reset_requested = False
                            self._fault(f"Communication failed; device output unknown: {exc}")
                        # A changed all-off revision gets one distinct attempt on
                        # the next iteration. It is not a retry of an active image.
                self.wake.wait(.02)
        finally:
            if client is not None:
                try:
                    with self.lock:
                        words = self.recipe.image().words
                    client.write_registers(0, words)
                    with self.lock:
                        self.acknowledged = words
                        self._event("close_clear_acknowledged", words=list(words))
                except Exception as exc:
                    with self.lock:
                        self._fault(f"Final clear failed; device output unknown: {exc}")
                finally:
                    client.close()
            with self.lock:
                self.connected = False

    def close(self):
        self.stop("Closing MAIN 3")
        self.finish.set()
        self.wake.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._thread.is_alive():
            with self.lock:
                self._fault("Welder worker did not finish; stop acknowledgement unknown")
