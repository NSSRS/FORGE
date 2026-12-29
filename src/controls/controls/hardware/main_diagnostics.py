"""Read-only Main diagnostics, sourced exclusively from the window's cached data."""

from pathlib import Path

from PyQt5 import QtCore, QtWidgets

from robot_description.tool_profiles import get_profile
from .main_panel import button, label, role


def copy_button(title, text):
    """Copy the current value only on an explicit click."""
    def copy():
        QtWidgets.QApplication.clipboard().setText(text())
        item.setText("Copied")
        timer.start(1400)

    item = button(title, copy)
    item.setObjectName("copy")
    timer = QtCore.QTimer(item)
    timer.setSingleShot(True)
    timer.timeout.connect(lambda: item.setText(title))
    return item


def section(layout, title):
    heading = label(title)
    heading.setObjectName("subhead")
    layout.addWidget(heading)


class Facts(QtWidgets.QGridLayout):
    """Compact, aligned labels and values. Long values wrap within the column."""

    def __init__(self):
        super().__init__()
        self.setColumnStretch(0, 34)
        self.setColumnStretch(1, 66)
        self.setHorizontalSpacing(10)
        self.setVerticalSpacing(5)

    def add(self, title, value):
        name = label(title, "caption")
        field = label(value) if isinstance(value, str) else value
        field.setWordWrap(True)
        field.setTextFormat(QtCore.Qt.PlainText)
        field.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        row = self.rowCount()
        self.addWidget(name, row, 0, QtCore.Qt.AlignTop)
        self.addWidget(field, row, 1)
        return field


class Diagnostics(QtWidgets.QWidget):
    def __init__(self, window, settings, *, profile, journal, mounted, single_pass):
        super().__init__()
        self.main = window
        self.target = settings.preparation_target_s
        layout = QtWidgets.QVBoxLayout(self)
        layout.setSpacing(7)
        heading = QtWidgets.QHBoxLayout()
        heading.addWidget(label("Diagnostics", "section"), 1)
        self.copy = copy_button("Copy report", self.report)
        self.copy.setToolTip("Copy full controller messages, settings, file paths and retained fault evidence.")
        heading.addWidget(self.copy)
        layout.addLayout(heading)
        self.alert = label()
        self.alert.setObjectName("diagnosticAlert")
        self.alert.hide()
        layout.addWidget(self.alert)
        self.event = label()
        self.event.setObjectName("diagnosticInfo")
        self.event.hide()
        layout.addWidget(self.event)

        section(layout, "Recovery time")
        strip = QtWidgets.QHBoxLayout()
        self.time_fields = []
        for title in ("Elapsed", "Planned", "Limit"):
            card = QtWidgets.QFrame()
            card.setObjectName("measured" if title == "Elapsed" else "metric")
            box = QtWidgets.QVBoxLayout(card)
            box.setSpacing(3)
            caption = label(title, "caption")
            reading = label("—", "reading")
            for item in (caption, reading):
                item.setAlignment(QtCore.Qt.AlignCenter)
                item.setWordWrap(False)
                box.addWidget(item)
            self.time_fields.append(reading)
            strip.addWidget(card, 1)
        layout.addLayout(strip)

        section(layout, "Motion")
        motion = Facts()
        motion.add("Run", f"One pass, {settings.cycles} cycles" if single_pass else "Continuous until pause")
        motion.add("Tracker", window.controller_label)
        if mounted:
            motion.add("Mount", f"Tilt {mounted['tilt_deg']:g}°   Heading {mounted['heading_deg']:g}°")
            motion.add("Standoff", "Prep 32 mm   Weld 2 mm")
            motion.add("Clearance", "Recovery 2 mm   Approach and weave 0.5 mm")
            motion.add("Reference", "Steel normal for distances, chassis frame for preview")
        else:
            motion.add("Route", "Optimized staging" if settings.optimize_preparation else "Saved standby")
            motion.add("Speed request", f"{settings.max_speed_deg_s:g}°/s")
            motion.add("Approach", f"Lift {settings.approach_lift_m*1000:g} mm   Lowering ≥ {settings.lowering_min_s:g} s")
        if window.preview is None:
            motion.add("Plan", window.timing_label)
        layout.addLayout(motion)

        section(layout, "Welding gun")
        gun = get_profile(window.gun_selector.active_id)
        meta = gun.metadata()
        tool = Facts()
        tool.add("Model", gun.label).setToolTip(gun.description)
        mass = meta.get("mass_kg")
        if mass is not None:
            tool.add("Assembly", f"{mass:.6g} kg").setToolTip(meta.get("mass_source") or "Model mass")
        tip = meta.get("wire_tip_d6_m")
        if tip is not None:
            tool.add("TCP in D6", "   ".join(f"{v * 1000:.3f}" for v in tip) + " mm").setToolTip("X, Y, Z")
        seam = meta.get("demo", {}).get("seam_xy_m")
        if seam is not None:
            tool.add("Demo seam", f"X {seam[0] * 1000:g} mm   Y {seam[1] * 1000:g} mm")
        if meta.get("initial_pose_file"):
            tool.add("Standby", "Air-cooled pose")
        layout.addLayout(tool)

        section(layout, "Session files")
        files = QtWidgets.QGridLayout()
        files.setColumnStretch(1, 1)
        files.setHorizontalSpacing(12)
        for row, (path, title) in enumerate(((journal, "Journal"), (profile, "Arm profile"))):
            files.addWidget(label(title, "caption"), row, 0)
            name = label(Path(path).name if path else "Unavailable")
            name.setWordWrap(False)
            name.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
            name.setToolTip(str(path or ""))
            files.addWidget(name, row, 1)
            if path:
                copy = copy_button("Copy path", lambda p=path: str(p))
                copy.setAccessibleName("Copy " + title.lower() + " path")
                files.addWidget(copy, row, 2)
        layout.addLayout(files)
        self.files = files

    def resizeEvent(self, event):
        super().resizeEvent(event)
        for row in range(2):
            name = self.files.itemAtPosition(row, 1).widget()
            if name.toolTip():
                text = Path(name.toolTip()).name
                name.setText(name.fontMetrics().elidedText(text, QtCore.Qt.ElideMiddle, name.width()))

    def update_status(self, value, severity):
        prep = value.get("preparation_timing") or {}
        measured = value.get("preparation_elapsed_s")
        limit = prep.get("target_s", self.target)
        values = (measured, prep.get("nominal_total_s"), limit)
        for field, seconds in zip(self.time_fields, values):
            field.setText("—" if seconds is None else f"{seconds:.2f} s")
        late = measured is not None and measured > limit
        role(self.time_fields[0].parent(), "late" if late else "")
        issues = []
        if late or not prep.get("nominal_meets_target", True):
            issues.append("Recovery exceeds the time limit.")
        if severity in ("fault", "blocked", "warning", "interlock") or value.get("storage_recovery"):
            issues.append(value["message"])
        fault = self.main.first_fault
        if fault and str(fault["message"]) not in issues:
            issues.append("First fault · " + str(fault["message"]))
        if value.get("journal_error") or value.get("journal_dropped"):
            issues.append(self.main.journal_label.text())
        self.alert.setText("\n".join(issues))
        self.alert.setVisible(bool(issues))
        self.alert.setToolTip("Copy report includes the retained first-fault evidence.")
        event = ""
        if not issues:
            if value["state"] == "ready" and value.get("holding"):
                event = "Holding at weld start"
                if "focus" in value["message"].lower():
                    event = "Focus lost · " + event
            elif value["state"] == "paused":
                event = self.main.state_label.text()
            elif value.get("pending"):
                event = "Checking the path"
        self.event.setText(event)
        self.event.setVisible(bool(event))
        self.event.setToolTip(value["message"])

    def report(self):
        w = self.main
        parts = ["FORGE Main 3.0", w.windowTitle(), w.state_label.text(),
                 w.message_detail.text(), w.fault_detail.text(), w.journal_label.text(),
                 "MOTION", w.timing_label.text(), w.preparation_label.text(),
                 w.controller_label.text(), w.weld_run_label.text(), w.preparation_route_label.text(),
                 w.tracking_label.text(), w.chassis_feedback.text(),
                 "TOOL", w.gun_selector.details.text(), "ARM PROFILE", w.profile_text]
        return "\n".join(part for part in parts if part)


def arm_limits(layout, document, branch):
    """Combine only axes with identical profile entries."""
    section(layout, "Arm limits (Nm)")
    limits = QtWidgets.QGridLayout()
    ratings = document.get("torque_policy", {}).get("rated_reference_nm", {})
    groups = {}
    for motor in document.get("motors", []):
        axis = motor["unit"]
        numbers = (motor["torque_trip_nm"], motor["ranges"]["tmax"], ratings.get(axis))
        groups.setdefault(numbers, []).append(axis)
    rows = [("Axis", "Trip", "TMAX", "Rated")]
    for values, axes in groups.items():
        rows.append((" ".join(axes), *("—" if v is None else f"{v:g}" for v in values)))
    for i, row in enumerate(rows):
        for j, text in enumerate(row):
            cell = label(text)
            cell.setObjectName("motorHeading" if not i else "motorEven" if i % 2 == 0 else "motorOdd")
            if j:
                cell.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            limits.addWidget(cell, i, j)
    if groups:
        limits.setSpacing(0)
        layout.addLayout(limits)
    layout.addWidget(label("Trip is a reactive guard. TMAX is the feedback range. Neither is a continuous rating.", "caption"))
    layout.addWidget(label("Motor and MOS temperature trips   80 °C"))
    if branch:
        layout.addWidget(label(f"Initial A1 turn   {branch['turns']:+d}", "caption"))
