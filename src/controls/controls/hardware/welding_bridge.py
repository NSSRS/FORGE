"""Coordinate the simulated welding cell with the existing motion owner.

This module owns no motor or network transport. The Main owner invokes it before
dispatching wall motion; the welding cell retains its own command generations,
acknowledgements, feedback deadlines and explicit re-arming rules.
"""


class WelderMotionBridge:
    def __init__(self, cell):
        self.cell = cell
        self.pending = False
        self.event_id = 0
        self.fault_blocked = False

    @staticmethod
    def cell_allowed(controller, allowed, wall):
        if not allowed:
            return False
        if wall is None or controller.state == "welding":
            return True
        # Crawling can leave the arm state at idle. That must not make gas/wire
        # services or an arc request look like stationary operation.
        return (wall.source not in ("crawl", "wasd")
                and not wall.intent.read()[1]
                and abs(getattr(controller.chassis, "last_feed", 0.0)) < 1e-9)

    def update_motion(self, controller, allowed, wall):
        if self.cell is not None:
            self.cell.update_motion(controller.state,
                allowed=self.cell_allowed(controller, allowed, wall), fault=bool(controller.fault))

    def request_start(self, controller, allowed, wall, *token):
        if self.cell is None:
            raise ValueError("No welding sequencer is selected")
        if not self.cell_allowed(controller, allowed, wall):
            raise ValueError("Stop chassis motion and return focus before starting simulated welding")
        controller.validate_weld_start()
        self.cell.start_weld(*token)
        self.pending = True

    def allows_wall_motion(self):
        if self.cell is None:
            return True
        value = self.cell.snapshot()
        return not (self.pending or value["fault"] or value["estopped"])

    def sync(self, controller, allowed, wall=None, journal=None):
        if self.cell is None:
            return
        self.update_motion(controller, allowed, wall)
        value = self.cell.snapshot()
        blocked = bool(value["fault"] or value["estopped"])
        if blocked and not self.fault_blocked and wall is not None:
            wall.interrupt()  # Invalidate held keys; reset never resumes them.
        self.fault_blocked = blocked
        if self.pending:
            if (value["state"] not in ("starting", "welding")
                    or not self.cell_allowed(controller, allowed, wall)
                    or controller.state != "ready"):
                self.pending = False
                self.cell.stop("Weld start cancelled; explicitly re-arm")
                if wall is not None:
                    wall.interrupt()
            elif value["motion_permitted"]:
                self.pending = False
                try:
                    controller.start_weld()  # Recheck the measured start after arc confirmation.
                    if wall is not None:
                        wall.start_weave()
                except Exception:
                    self.cell.stop("Motion start rejected; welding disarmed")
                    if wall is not None:
                        wall.interrupt()
                    raise
        if controller.state == "welding" and not value["motion_permitted"]:
            self.cell.stop("Welder permission lost; welding motion paused")
            if wall is not None:
                wall.interrupt()
            controller.pause(reason="Welder permission lost: " + value["reason"], cause="welder_interlock")
        if journal is not None:
            for event in value["events"]:
                if event["id"] > self.event_id:
                    journal.record(dict(kind="welder", simulated=True, **event))
                    self.event_id = event["id"]
