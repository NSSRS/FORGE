"""In-panel welding-gun selection with an orderly controller restart."""
from __future__ import annotations

import math
import time

from PyQt5 import QtCore, QtWidgets

from robot_description.tool_profiles import get_profile, list_profiles
from .context import current_tool_id

_pending_tool: str | None = None
_QUIET_STATES = frozenset(("idle", "planned", "paused", "ready", "complete"))


def consume_pending_tool():
    """Return the requested profile after the current owner has shut down."""
    global _pending_tool
    requested, _pending_tool = _pending_tool, None
    return requested


def switch_allowed(status, *, command_revision=0, outputs_selected=False,
                   closing=False, now=None):
    """Use cached owner evidence only; never query a transport from the UI."""
    if closing or outputs_selected or not isinstance(status, dict):
        return False
    if status.get("state") not in _QUIET_STATES:
        return False
    if any(status.get(key) is not False for key in
           ("arm_on", "chassis_on", "holding", "pending")):
        return False
    if status.get("command_revision", -1) < command_revision:
        return False
    captured = status.get("captured_at")
    feed = status.get("feed_m_s")
    if not isinstance(captured, (int, float)) or not math.isfinite(captured):
        return False
    if not isinstance(feed, (int, float)) or not math.isfinite(feed) or abs(feed) > 1e-9:
        return False
    age = (time.monotonic() if now is None else now) - captured
    return 0 <= age <= .5


def profile_summary(profile):
    metadata = profile.metadata()
    fields = [profile.description]
    mass = metadata.get("mass_kg")
    if mass is not None:
        source = metadata.get("mass_source", "model mass")
        fields.append(f"Assembly mass {mass:.6g} kg ({source})")
    tip = metadata.get("wire_tip_d6_m")
    if tip is not None:
        fields.append("TCP in D6: (" + ", ".join(f"{v * 1000:.3f}" for v in tip) + ") mm")
    demo = metadata.get("demo", {})
    seam = demo.get("seam_xy_m")
    if seam is not None:
        fields.append(f"Demo floor seam: X {seam[0] * 1000:g}, Y {seam[1] * 1000:g} mm")
    if metadata.get("initial_pose_file"):
        fields.append("Separate air-cooled standby")
    return " · ".join(fields)


class GunSelector(QtWidgets.QWidget):
    """A selection requests close/restart; it never changes a live model."""
    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.active_id = current_tool_id()
        self.requested_id = None
        self.status = None
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Welding gun"))
        self.combo = QtWidgets.QComboBox()
        self.combo.setObjectName("weldingGunSelector")
        for profile in list_profiles():
            self.combo.addItem(profile.label, profile.id)
        index = self.combo.findData(self.active_id)
        if index < 0:
            raise ValueError(f"Unknown active welding gun: {self.active_id}")
        self.combo.setCurrentIndex(index)
        self.combo.setEnabled(False)
        row.addWidget(self.combo)
        row.addStretch()
        layout.addLayout(row)
        self.details = QtWidgets.QLabel(profile_summary(get_profile(self.active_id)))
        self.details.setObjectName("weldingGunData")
        self.details.setTextFormat(QtCore.Qt.PlainText)
        self.details.setWordWrap(True)
        layout.addWidget(self.details)
        self.hint = QtWidgets.QLabel("Waiting for disabled controller state.")
        self.hint.setProperty("weldTextRole", "caption")
        self.hint.setWordWrap(True)
        layout.addWidget(self.hint)
        # Commit only a user selection, after the popup has chosen an item.
        # Programmatic updates must never close the application.
        self.combo.activated.connect(self.request_change)
        window.worker.status.connect(self.on_status)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def on_status(self, status):
        self.status = dict(status)
        self.refresh()

    def eligible(self):
        window = self.window
        selected = any(getattr(window, name, None) is not None
                       and getattr(window, name).isChecked()
                       for name in ("arm", "chassis"))
        return self.requested_id is None and switch_allowed(
            self.status,
            command_revision=window.worker.command_revision,
            outputs_selected=selected,
            closing=getattr(window, "closing", False),
        )

    def refresh(self):
        allowed = self.eligible()
        self.combo.setEnabled(allowed)
        if self.requested_id is not None:
            text = "Closing this controller before loading the selected gun."
        elif allowed:
            text = "Changing gun closes this session and reopens with outputs off and no accepted path."
        elif getattr(self.window, "wall_panel", None) is not None:
            text = "Choose Standby / deselect outputs in Wall motion, then Disable arm torque if holding; wait for planning to finish."
        else:
            text = "Disable arm torque and turn both outputs off; wait for planning to finish before changing gun."
        self.hint.setText(text)
        self.combo.setToolTip(text)

    def request_change(self, index):
        global _pending_tool
        requested = self.combo.itemData(index)
        if requested == self.active_id:
            return
        if not self.eligible():
            blocker = QtCore.QSignalBlocker(self.combo)
            self.combo.setCurrentIndex(self.combo.findData(self.active_id))
            del blocker
            self.refresh()
            return
        # Validate before closing. The runtime consumes this only after the
        # existing closeEvent, worker wait, and session-report save complete.
        get_profile(requested)
        self.requested_id = requested
        _pending_tool = requested
        self.refresh()
        self.window.close()


def add_gun_selector(window, layout):
    selector = GunSelector(window)
    layout.addWidget(selector)
    return selector
