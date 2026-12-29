"""Main's Qt presentation. Read snapshots and display the existing owner actions."""

from PyQt5 import QtCore, QtGui, QtWidgets


class PreviewHandle(QtWidgets.QSplitterHandle):
    def __init__(self, splitter):
        super().__init__(splitter.orientation(), splitter)
        self.setToolTip("Drag to resize the preview. Double-click to restore the default split.")

    def paintEvent(self, event):
        super().paintEvent(event)
        horizontal = self.orientation() == QtCore.Qt.Horizontal
        thickness = self.width() if horizontal else self.height()
        length = thickness * 4
        grip = QtCore.QRect(0, 0, thickness // 3, length)
        if not horizontal:
            grip = grip.transposed()
        grip.moveCenter(self.rect().center())
        painter = QtGui.QPainter(self)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor("#155fae" if self.underMouse() else "#91a7bd"))
        painter.drawRoundedRect(grip, 2, 2)

    def mouseDoubleClickEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            self.splitter().reset_split()
            event.accept()
        else:
            super().mouseDoubleClickEvent(event)


class PreviewSplitter(QtWidgets.QSplitter):
    """Keep at least two thirds of the workspace for controls and feedback."""

    def __init__(self):
        super().__init__(QtCore.Qt.Horizontal)
        self.setChildrenCollapsible(False)
        self.shares = {}
        self.splitterMoved.connect(self.remember_split)

    def createHandle(self):
        return PreviewHandle(self)

    def layout_key(self):
        return "stacked" if self.orientation() == QtCore.Qt.Vertical else "wide"

    def remember_split(self, position, index):
        sizes = self.sizes()
        if sum(sizes):
            self.shares[self.layout_key()] = sizes[0] / sum(sizes)

    def reset_split(self):
        self.shares.pop(self.layout_key(), None)
        self.apply_split()

    def apply_split(self):
        key = self.layout_key()
        space = (self.height() if key == "stacked" else self.width()) - self.handleWidth()
        if space <= 0:
            return
        preview = self.widget(0)
        if key == "stacked":
            preview.setMaximumHeight(space // 3)
        else:
            preview.setMaximumWidth(space // 3)
        size = round(space * self.shares.get(key, .31))
        self.setSizes([size, space - size])

    def arrange(self, wide, scale):
        preview = self.widget(0)
        preview.setMaximumSize(QtWidgets.QWIDGETSIZE_MAX, QtWidgets.QWIDGETSIZE_MAX)
        self.setOrientation(QtCore.Qt.Horizontal if wide else QtCore.Qt.Vertical)
        self.setHandleWidth(round(12 * scale))
        tools = preview.widget().minimumSizeHint().width()
        preview.setMinimumWidth(tools + preview.verticalScrollBar().sizeHint().width() if wide else 0)
        self.apply_split()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.count() == 2:
            self.apply_split()


def preview_column(preview, timing):
    """Give each pair of camera controls a full row in the compact preview."""
    layout = preview.layout()
    layout.itemAt(0).layout().removeWidget(preview.reset_view)
    title = QtWidgets.QHBoxLayout()
    title.addWidget(label("Robot preview", "section"), 1)
    title.addWidget(preview.reset_view)
    layout.insertLayout(0, title)
    preview.caption.lines = 2
    preview.geometry_status.lines = 3
    preview.camera_hint.setText("Drag to orbit. Right-drag to pan. Scroll to zoom.")
    preview.camera_hint.setWordWrap(True)
    preview.camera_hint.setProperty("weldTextRole", "caption")
    playback = layout.indexOf(preview.geometry_status) + 1
    layout.removeWidget(preview.camera_hint)
    layout.insertWidget(playback, preview.camera_hint)
    layout.insertWidget(playback + 1, label("Path playback", "section"))
    layout.insertWidget(playback + 2, timing)
    layout.setSpacing(6)
    return page(preview)


def page(widget):
    scroll = QtWidgets.QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
    scroll.setWidget(widget)
    return scroll


def label(text="", role="body"):
    item = QtWidgets.QLabel(text)
    item.setTextFormat(QtCore.Qt.PlainText)
    item.setWordWrap(True)
    item.setProperty("weldTextRole", role)
    return item


def button(text, callback):
    item = QtWidgets.QPushButton(text)
    item.setFocusPolicy(QtCore.Qt.NoFocus)
    item.clicked.connect(callback)
    return item


def role(widget, name):
    if widget.property("tone") != name:
        widget.setProperty("tone", name)
        widget.style().unpolish(widget)
        widget.style().polish(widget)
        widget.update()


class HeaderStatus(QtWidgets.QHBoxLayout):
    """Show the link separately from the light requested by the controller."""

    LIGHTS = {"G": "Green", "Y": "Yellow", "R": "Red"}

    def __init__(self, execute):
        super().__init__()
        self.setSpacing(8)
        self.environment = self.block("Hardware" if execute else "Offline simulation",
                                      "hardware" if execute else "simulation")
        self.link = self.block("Checking safety link")
        self.signal = self.block("Signal unknown")
        self.signal.setObjectName("signalLight")
        self.signal.setToolTip("Signal requested by the controller. Physical light feedback is unavailable.")
        self.signal.hide()

    def block(self, text, tone="unknown"):
        item = QtWidgets.QLabel(text)
        item.setProperty("tone", tone)
        item.setAlignment(QtCore.Qt.AlignCenter)
        self.addWidget(item)
        return item

    def update_status(self, value):
        error = value.get("safety_error")
        connected = bool(value.get("safety_available") and not error)
        self.link.setText("Safety link connected" if connected else "Local stop only. Remote stop unavailable.")
        self.link.setToolTip("" if connected else str(error or "ROS unavailable"))
        role(self.link, "connected" if connected else "red")
        color = self.LIGHTS.get(value.get("signal_light")) if connected else None
        self.signal.setText(f"{color} signal" if color else "Signal unknown")
        role(self.signal, color.lower() if color else "unknown")
        self.signal.setVisible(connected)


def mode_icon(mode):
    """Vector symbols remain legible without relying on the system symbol fonts."""
    pixmap = QtGui.QPixmap(128, 96)
    pixmap.fill(QtCore.Qt.transparent)
    p = QtGui.QPainter(pixmap)
    p.setRenderHint(QtGui.QPainter.Antialiasing)
    p.scale(4, 4)
    p.setPen(QtGui.QPen(QtGui.QColor("#235f8a"), 2, QtCore.Qt.SolidLine,
                        QtCore.Qt.RoundCap, QtCore.Qt.RoundJoin))
    if mode == "standby":
        p.drawArc(7, 3, 18, 18, 125 * 16, 290 * 16)
        p.drawLine(16, 2, 16, 10)
    if mode in ("arm", "combined"):
        p.drawLine(11, 15, 7, 8)
        p.drawLine(7, 8, 16, 3)
        p.drawLine(16, 3, 23, 8)
        p.drawLine(23, 8, 21, 12)
        p.drawLine(23, 8, 27, 7)
        p.setBrush(QtGui.QColor("white"))
        p.drawEllipse(5, 6, 4, 4)
        if mode == "arm":
            p.drawRoundedRect(5, 16, 13, 4, 1, 1)
    if mode in ("crawl", "combined"):
        if mode == "crawl":
            p.drawLine(9, 6, 23, 6)
            p.drawLine(19, 2, 23, 6)
            p.drawLine(19, 10, 23, 6)
        p.drawRoundedRect(3, 14, 26, 6, 3, 3)
        p.drawPoint(7, 17)
        p.drawPoint(25, 17)
    p.end()
    return QtGui.QIcon(pixmap)


def mode_button(name, symbol, tooltip):
    item = QtWidgets.QToolButton()
    item.setText(name)
    item.setToolButtonStyle(QtCore.Qt.ToolButtonTextUnderIcon)
    item.setIcon(mode_icon(symbol))
    item.setObjectName("modeChoice")
    item.setCheckable(True)
    item.setFocusPolicy(QtCore.Qt.NoFocus)
    item.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
    item.setToolTip(tooltip)
    item.setAccessibleDescription(tooltip)
    return item


def guidance(value, fallback, severity, *, simulated, preview):
    """Suggest a step without issuing it. Motion and welder readiness are distinct."""
    state = value["state"]
    wall, cell = value.get("wall") or {}, value.get("welder") or {}
    stage, source = wall.get("stage"), wall.get("authority")
    if value.get("storage_recovery"):
        return None, fallback
    if state == "estopped":
        return None, "Press R to reconnect with outputs off. Motion will not resume."
    if severity == "blocked":
        return None, "Check the cause in Diagnostics before retrying."
    if severity == "fault":
        return None, "Inspect the first fault in Diagnostics before resetting."
    if severity == "warning":
        return None, "Check feedback and hold error in Diagnostics before proceeding."
    if value.get("pending"):
        return None, "Checking the path. Recovery waits for your confirmation."
    if simulated and (cell.get("fault") or cell.get("estopped")):
        return "welder_connect", "Welder stopped. Clear the simulated fault below, then reset the connection."
    if stage == "standby":
        return None, "Choose Crawl for wheels, Arm for weaving, or Combined for both."
    if stage == "crawl":
        if source == "crawl":
            return None, "Crawling. Stop wheels requests a powered hold."
        if source == "wasd":
            return None, "Manual control. Release the keys to stop the wheels."
        return "wall_crawl", "Start crawl for continuous travel or hold W, A, S or D to drive."
    if stage in ("combined", "arm") and not value["arm_on"]:
        return None, "Arm output is off. Select a motion mode again before calculating."
    if state == "welding":
        if source == "wasd" and stage == "combined":
            return "wall_resume", "Manual wheel control. Release WASD, then resume auto feed when ready."
        if stage == "combined":
            return None, "WASD overrides wheel feed. Release stops the wheels. Pause / Hold stops both."
        return None, "Pause / Hold stops the pass."
    if state == "planned":
        if not value["arm_on"]:
            return "initial", "Confirm the wheel pass. Feed starts only at the last step."
        return "initial", ("Review the checked path, then start recovery." if preview else
                           "Path checked. Start recovery moves the arm to the weld pose.")
    if state == "ready":
        if simulated:
            if not cell:
                return None, "Waiting for simulator status."
            if not cell["connected"]:
                return "welder_connect", "Connect the simulated welder. It stays disarmed."
            if cell.get("service"):
                return None, "Release the welder service control before arming."
            if not cell.get("motion_allowed", True):
                return None, ("Stop the wheels and return focus to Main before arming."
                              if source in ("wasd", "crawl") else "Return focus to Main before arming.")
            if not cell["feedback_fresh"]:
                return None, "Waiting for fresh simulator feedback. Check the simulator below if this persists."
            if cell["state"] == "arming":
                return None, "Waiting for the simulator to confirm arming."
            if cell["state"] in ("starting", "welding"):
                return None, "Waiting for simulated arc confirmation and motion checks."
            if cell["state"] != "ready":
                return "welder_arm", "Arm the simulated welder. Motion waits for a separate start."
        if not value["arm_on"]:
            return "weld", "Ready to start wheel feed."
        return "weld", ("Start weave requests a simulated arc before motion." if simulated else
                        "Start weave begins motion with welding output disconnected.")
    if state in ("idle", "paused", "complete"):
        if not (value["arm_on"] or value["chassis_on"]):
            return None, "Choose the arm, wheels or both to plan a pass."
        if state == "paused" and value.get("pause_cause") == "motion_guard":
            return None, value["message"]
        return "calculate", ("Calculate a new path before restarting." if state != "idle" else
                             "Calculate the path from the current position. This does not start motion.")
    return None, fallback


class Console(QtWidgets.QScrollArea):
    """One independently scrollable column. Scrolling never selects a mode or edits a field."""

    resized = QtCore.pyqtSignal(int)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.resized.emit(self.viewport().width())

    def __init__(self):
        super().__init__()
        self.setWidgetResizable(True)
        self.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOn)
        body = QtWidgets.QWidget()
        body.setObjectName("instruments")
        self.sections = QtWidgets.QVBoxLayout(body)
        self.sections.setContentsMargins(0, 0, 0, 0)
        self.sections.setSpacing(6)
        self.sections.setSizeConstraint(QtWidgets.QLayout.SetMinAndMaxSize)
        self.setWidget(body)

    def add(self, section):
        section.setObjectName("section")
        section.setAttribute(QtCore.Qt.WA_StyledBackground)
        self.sections.addWidget(section)
        for field in section.findChildren((QtWidgets.QComboBox, QtWidgets.QAbstractSpinBox)):
            field.installEventFilter(self)

    def jump_to(self, section):
        top = section.mapTo(self.widget(), QtCore.QPoint()).y()
        self.verticalScrollBar().setValue(top)

    def eventFilter(self, watched, event):
        if (event.type() == QtCore.QEvent.Wheel and
                isinstance(watched, (QtWidgets.QComboBox, QtWidgets.QAbstractSpinBox))):
            QtWidgets.QApplication.sendEvent(self.viewport(), event)
            return True
        return super().eventFilter(watched, event)


def disclosure(name, body):
    """Expose secondary readings in place without switching the operating view."""
    toggle = QtWidgets.QPushButton("Details")
    toggle.setObjectName("disclosure")
    toggle.setAccessibleName(name + " details")
    toggle.setFocusPolicy(QtCore.Qt.NoFocus)
    toggle.setCheckable(True)
    body.hide()
    toggle.toggled.connect(body.setVisible)
    toggle.toggled.connect(lambda opened: toggle.setText("Less" if opened else "Details"))

    def reveal():
        if not toggle.isChecked():
            return
        parent = toggle.parentWidget()
        while parent is not None and not isinstance(parent, Console):
            parent = parent.parentWidget()
        if parent is not None:
            top = toggle.mapTo(parent.widget(), QtCore.QPoint()).y()
            parent.verticalScrollBar().setValue(max(0, top - toggle.height() // 3))

    timer = QtCore.QTimer(toggle)
    timer.setSingleShot(True)
    timer.timeout.connect(reveal)
    toggle.toggled.connect(lambda opened: timer.start(0) if opened else timer.stop())
    return toggle


def wheel_observations(chassis):
    """Format one cached observation for both the summary and the full wheel table."""
    snapshot = chassis.get("snapshot") or {}
    now = snapshot.get("captured_monotonic_s", 0)

    def fmt(v, precision=2):
        return "—" if v is None else f"{v:.{precision}f}"

    for row in snapshot.get("motors", [])[:4]:
        motor = row["motor_id"]

        def get(key):
            data = chassis.get(key) or {}
            return data.get(motor, data.get(str(motor)))

        observed = row.get("electrical_observed_s")
        age = None if observed is None else (now - observed) * 1000
        yield (f"W{motor}", fmt(row.get("velocity_rpm")), fmt(get("target_rpm")),
               fmt(row.get("current_a")), fmt(get("estimated_torque_nm")),
               fmt(get("torque_limits_nm"), 1), fmt(row.get("temperature_c"), 1),
               fmt(age, 0), fmt(get("hold_error_deg")), str(row.get("error", "—")))


class MotorReadings(QtWidgets.QWidget):
    """Both motor groups use the same five columns, including when data is missing."""

    def __init__(self, *, arm, chassis, simulated):
        super().__init__()
        self.simulated = simulated
        self.grid = QtWidgets.QGridLayout(self)
        self.grid.setSpacing(0)
        for column, weight in enumerate((13, 22, 22, 22, 21)):
            self.grid.setColumnStretch(column, weight)
        self.wheels, self.arm = [], []
        if chassis:
            self.wheel_detail = QtWidgets.QWidget()
            box = QtWidgets.QVBoxLayout(self.wheel_detail)
            box.setContentsMargins(0, 4, 0, 4)
            self.wheel_toggle = disclosure("Wheel motor", self.wheel_detail)
            self.wheels = self.group("Wheel motors", "RPM", 4, "Est. Nm", self.wheel_toggle)
            self.wheel_mode = label("", "caption")
            self.feed = label("", "caption")
            self.wheel_alert = label("", "warning")
            self.summary(self.wheel_mode, self.feed)
            self.grid.addWidget(self.wheel_alert, self.grid.rowCount(), 0, 1, 5)
            self.grid.addWidget(self.wheel_detail, self.grid.rowCount(), 0, 1, 5)
        if arm:
            self.arm_detail = QtWidgets.QWidget()
            box = QtWidgets.QVBoxLayout(self.arm_detail)
            box.setContentsMargins(0, 4, 0, 4)
            self.arm_toggle = disclosure("Arm motor", self.arm_detail)
            self.arm = self.group("Arm motors", "Angles (°)", 6, "Nm", self.arm_toggle)
            self.note = label("", "caption")
            self.error = label("", "caption")
            self.summary(self.note, self.error)
            self.grid.addWidget(self.arm_detail, self.grid.rowCount(), 0, 1, 5)

    def summary(self, left, right):
        line = QtWidgets.QHBoxLayout()
        line.setContentsMargins(3, 5, 3, 5)
        line.addWidget(left, 1)
        right.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        line.addWidget(right, 1)
        self.grid.addLayout(line, self.grid.rowCount(), 0, 1, 5)

    def group(self, title, source, count, torque, toggle):
        row = self.grid.rowCount()
        headings = ("ID", "Actual", "Target", torque, "Temp °C")
        header = QtWidgets.QHBoxLayout()
        header.addWidget(label(title, "section"))
        origin = label(source, "caption")
        header.addWidget(origin)
        header.addStretch()
        header.addWidget(toggle)
        self.grid.addLayout(header, row, 0, 1, 5)
        if count == 6:
            self.arm_source = origin
        cells = []
        for index in range(count + 1):
            line = []
            for column, heading in enumerate(headings):
                item = label("—" if index else heading)
                item.setWordWrap(False)
                item.setAlignment(QtCore.Qt.AlignVCenter |
                                  (QtCore.Qt.AlignRight if column else QtCore.Qt.AlignLeft))
                item.setObjectName("motorHeading" if not index else
                                   "motorEven" if index % 2 == 0 else "motorOdd")
                if index and not column:
                    item.setProperty("weldTextRole", "motorId")
                self.grid.addWidget(item, row + 1 + index, column)
                line.append(item)
            if index:
                cells.append(line)
        return cells

    def update_wheels(self, observations, chassis):
        if not self.wheels:
            return
        mode = (chassis.get("wall_mode") or "").replace("_", " ")
        stable = chassis.get("position_stable_observed")
        self.wheel_mode.setText(mode.capitalize() if mode else "Last shaft speed")
        feed = chassis.get("commanded_feed_m_s")
        self.feed.setText("Feed unavailable" if feed is None else f"Request  {feed * 1000:.2f} mm/s")
        alerts = []
        if mode == "position hold":
            self.wheel_mode.setText("Hold · stable position" if stable else "Hold · unconfirmed")
        snap = chassis.get("snapshot") or {}
        if chassis.get("error") or snap.get("fault"):
            alerts.append(str(chassis.get("error") or snap["fault"]))
        if chassis.get("closed"):
            alerts.append("Closed · last observations")
        alerts.extend(f"{row[0]} error {row[-1]}" for row in observations
                      if row[-1] not in ("0", "—", "None", "False"))
        self.wheel_alert.setText("   ".join(alerts))
        self.wheel_alert.setVisible(bool(alerts))
        for i, cells in enumerate(self.wheels):
            if i < len(observations):
                motor, rpm, target, _, torque, _, temp, _, _, _ = observations[i]
                values = (motor, rpm, target, torque, temp)
            else:
                values = ("—",) * 5
            for cell, text in zip(cells, values):
                cell.setText(text)

    def update_arm(self, value, readings):
        if not self.arm:
            return
        angles = value.get("raw_deg")
        goal = value.get("joint_goal") or {}
        targets = goal.get("raw_deg")
        simulated_pose = self.simulated and not value.get("telemetry")
        cached = angles is not None and not simulated_pose and not all(row["fresh"] for row in readings)
        self.arm_source.setText("Cached angles (°)" if cached else "Angles (°)")
        self.arm_source.setToolTip("Last raw shaft angles. Cached values are historical.")
        self.note.setText("No target" if targets is None else goal.get("label", "Stage goal"))
        tracking = value.get("tracking") or {}
        if not tracking and value["state"] in ("ready", "complete"):
            tracking = value.get("hold_observation") or {}
        errors = tracking.get("tracking_error_deg")
        if errors is not None:
            axis = max(range(6), key=lambda i: abs(errors[i]))
            tolerance = tracking.get("arrival_tolerance_deg")
            drift = tolerance is not None and abs(errors[axis]) > tolerance
            self.error.setText(f"{'Drift' if drift else 'Max error'}  A{axis+1}  {abs(errors[axis]):.3f}°")
            role(self.error, "alert" if drift else "")
        else:
            self.error.clear()
        self.note.setToolTip("Current arm target")
        for i, (cells, row) in enumerate(zip(self.arm, readings)):
            cells[0].setText(f"A{i + 1}")
            values = (angles[i] if angles is not None else None,
                      targets[i] if targets is not None else None,
                      row["torque_feedback_nm"], row["rotor_c"])
            for cell, number in zip(cells[1:], values):
                cell.setText("—" if number is None else f"{number:.1f}")


class RunPanel(QtWidgets.QWidget):
    """A single set of explicit controls for the selected motion and welder modes."""

    def __init__(self, window, target_seconds, *, single_pass):
        super().__init__()
        self.wall = wall = window.wall_panel
        self.welder = welder = window.welder_panel
        self.target_seconds = target_seconds
        self.has_preview = window.preview is not None
        self.single_pass = single_pass
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 6, 12, 8)
        layout.setSpacing(5)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(label("Motion mode" if wall else "Outputs", "section"))
        top.addStretch()
        hint = label("Mode changes clear the path.", "caption")
        hint.setWordWrap(False)
        top.addWidget(hint)
        layout.addLayout(top)
        if wall:
            layout.addWidget(wall.modes)
        else:
            modes = QtWidgets.QHBoxLayout()
            for item in (window.arm, window.chassis):
                modes.addWidget(item)
            layout.addLayout(modes)
        layout.addWidget(window.availability_label)
        self.sequence = QtWidgets.QWidget()
        column = QtWidgets.QVBoxLayout(self.sequence)
        column.setContentsMargins(0, 2, 0, 0)
        column.setSpacing(5)
        title = QtWidgets.QHBoxLayout()
        self.title = label("Weld sequence", "section")
        title.addWidget(self.title)
        title.addStretch()
        column.addLayout(title)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        grid.setColumnStretch(1, 1)
        self.steps = {"calculate": window.buttons["calculate"], "initial": window.buttons["initial"]}
        if welder:
            for key in ("welder_connect", "welder_arm"):
                self.steps[key] = welder.buttons[key]
        self.steps["weld"] = window.buttons["weld"]
        self.notes = {}
        for i, (key, item) in enumerate(self.steps.items()):
            item.setObjectName("step")
            item.setEnabled(False)
            self.notes[key] = label("", "caption")
            grid.addWidget(item, i, 0)
            grid.addWidget(self.notes[key], i, 1)
        column.addLayout(grid)
        column.addWidget(window.planning_progress)
        column.addWidget(window.motion_progress)
        layout.addWidget(self.sequence)
        if wall:
            layout.addWidget(wall.crawl)
        layout.addStretch()

    def update_status(self, value, action, timing):
        state = value["state"]
        wall, cell = value.get("wall") or {}, value.get("welder") or {}
        crawl = wall.get("stage") == "crawl"
        wheels_only = not self.wall and value["chassis_on"] and not value["arm_on"]
        self.sequence.setVisible(not crawl and (not self.wall or self.wall.available["arm"]))
        self.title.setText("Wheel pass" if wheels_only else "Weld sequence" if self.welder else "Motion sequence")
        checked = value.get("timing") is not None
        active = state in ("verifying_hold", "endpoint_recovery", "initial", "approach")
        ready = state in ("ready", "welding", "complete")
        titles = {
            "calculate": "Recalculate path" if checked else "Calculate path",
            "initial": "Confirm pass" if wheels_only else "Start recovery",
            "weld": "Start feed" if wheels_only else "Start weave",
        }
        descriptions = {
            "calculate": ("Path checked." if self.has_preview else timing) if checked else "Check without moving.",
            "initial": self.recovery_note(value, checked, active, ready, wheels_only),
            "weld": ("One pass, then hold." if self.single_pass else "Runs until paused."),
        }
        if self.welder:
            titles["welder_connect"] = ("Reset welder" if cell.get("fault") or cell.get("estopped") else
                                        "Reconnect" if cell.get("connected") else "Connect welder")
            titles["welder_arm"] = "Arm welder"
            descriptions["welder_connect"] = (
                "Clear the simulated fault, then reset." if cell.get("fault") else
                "Simulator connected." if cell.get("connected") else "Connect simulator.")
            descriptions["welder_arm"] = {
                "arming": "Waiting for acknowledgement.",
                "ready": "Armed. Ready to start.",
                "starting": "Waiting for simulated arc.",
                "welding": "Simulated arc on.",
            }.get(cell.get("state"), "Needs pose and link." if not wheels_only else
                  "Confirm the pass and connect first.")
            if action == "welder_arm":
                descriptions["welder_arm"] = "Ready. Arc stays off."
            if cell.get("state") == "starting":
                descriptions["weld"] = "Waiting for simulated arc."
            elif state != "welding" and cell.get("state") != "ready":
                descriptions["weld"] = "Arm simulator first."
        if state == "welding":
            descriptions["weld"] = "Running one pass." if self.single_pass else "Running until paused."
        if value.get("pending"):
            descriptions["calculate"] = f"Checking path   {value.get('planning_elapsed_s') or 0:.1f} s"
        if self.wall:
            self.wall.crawl.setVisible(crawl or not self.wall.available["arm"])
            role(self.wall.buttons["wall_crawl"], "primary" if action == "wall_crawl" else "")
            role(self.wall.buttons["wall_resume"], "primary" if action == "wall_resume" else "")
        done = {
            "calculate": checked, "initial": ready,
            "welder_connect": cell.get("connected") and not (cell.get("fault") or cell.get("estopped")),
            "welder_arm": cell.get("state") in ("ready", "starting", "welding"),
            "weld": state == "welding",
        }
        self.steps["initial"].setToolTip(
            "Prepare a wheel pass without moving." if wheels_only else
            "Verify hold, follow the checked recovery path and move to the weld start.")
        for n, (key, item) in enumerate(self.steps.items(), 1):
            item.setText(f"{n}    {titles[key]}")
            self.notes[key].setText(descriptions[key])
            role(self.notes[key], "done" if done[key] else "")
            item.setAccessibleDescription(descriptions[key])
            role(item, "primary" if key == action and item.isEnabled() else "")

    def recovery_note(self, value, checked, active, ready, wheels_only):
        if wheels_only:
            return "Pass confirmed." if ready else "Prepare wheel feed without moving."
        if not checked:
            return f"Reach pose within {self.target_seconds:g} s."
        prep = value.get("preparation_timing") or {}
        duration = prep.get("nominal_total_s")
        elapsed = value.get("preparation_elapsed_s")
        if (active or ready) and elapsed is not None:
            return f"{'Done' if ready else 'Elapsed'}  {elapsed:.2f} s / {self.target_seconds:g} s"
        if duration is not None:
            return f"Plan  {duration:.2f} s / {self.target_seconds:g} s"
        return "At the weld pose." if ready else "Move to the weld pose."


def stylesheet(scale):
    pad = round(8 * scale)
    return f"""
        QWidget {{ color: #182d43; font-size: {10 * scale:.2f}pt; }}
        QWidget#mainWindow {{ background: #eff3f7; }}
        QWidget#topBar {{ background: #142d46; border-radius: {pad}px; }}
        QWidget#topBar QLabel {{ color: #e1ebf4; }}
        QWidget#topBar QLabel#mainTitle {{ font-weight: 700; font-size: {14 * scale:.2f}pt; color: white; }}
        QWidget#topBar QLabel[tone] {{
            color: #e1ebf4; background: #344e66; padding: {pad}px; border-radius: 5px; font-weight: 600;
        }}
        QWidget#topBar QLabel[tone="simulation"] {{ color: #a3eee0; background: #1d4959; }}
        QWidget#topBar QLabel[tone="hardware"] {{ color: #fff2c2; background: #90481e; }}
        QWidget#topBar QLabel[tone="connected"] {{ color: #b4f5d4; background: #145442; }}
        QWidget#topBar QLabel#signalLight {{ min-width: {round(126*scale)}px; }}
        QWidget#topBar QLabel[tone="green"] {{ color: #093b29; background: #82e4ad; }}
        QWidget#topBar QLabel[tone="yellow"] {{ color: #493000; background: #ffda73; }}
        QWidget#topBar QLabel[tone="red"] {{ color: #ffffff; background: #b81e31; }}
        QWidget#topBar QComboBox:disabled {{ color: #e3ecf3; background: #28435b; }}
        QScrollArea, QScrollArea > QWidget > QWidget {{ background: white; border: 0; }}
        QPushButton#disclosure, QPushButton#copy {{
            color: #125c9c; background: #eaf2fb; border: 0;
            padding: {round(4*scale)}px {pad}px; border-radius: 4px;
        }}
        QPushButton#disclosure:checked, QPushButton#disclosure:hover, QPushButton#copy:hover {{
            color: white; background: #175c9e;
        }}
        QLabel[tone="alert"] {{ color: #a12535; font-weight: 600; }}
        QLabel#subhead {{ color: #174b72; font-size: {11.25*scale:.2f}pt;
            padding: {pad}px 0 {pad//2}px 0; font-weight: 700; border-top: 1px solid #dce6ee; }}
        QFrame#metric {{ background: #edf4fa; border-radius: {pad//2}px; }}
        QFrame#measured {{ background: #deeee9; border-radius: {pad//2}px; }}
        QFrame#measured[tone="late"] {{ background: #fbe1df; }}
        QLabel#diagnosticAlert {{ color: #942739; background: #fce7eb; padding: {pad}px; }}
        QLabel#diagnosticInfo {{ color: #26577b; background: #edf4fa; padding: {pad}px; }}
        QWidget#instruments {{ background: #eff3f7; }}
        QScrollBar:vertical {{ background: #eff3f7; width: {round(14*scale)}px; border: none; }}
        QScrollBar::handle:vertical {{ background: #a3b7c9; min-height: {4*pad}px;
            margin: 0 {pad//4}px 0 {pad//2}px; border-radius: {pad//2}px; }}
        QScrollBar::handle:vertical:hover {{ background: #47749c; }}
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
        QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{ background: transparent; }}
        QWidget#section, QWidget#motorReadings {{ background: white; border-radius: {pad-2}px; }}
        QWidget#section QSpinBox {{ padding: {pad-5}px; }}
        QWidget#section QPushButton#applyRecipe {{ padding: {pad-2}px; }}
        QLabel#motorHeading, QLabel#motorOdd, QLabel#motorEven {{
            padding: {round(5*scale)}px {round(2*scale)}px;
        }}
        QLabel#motorHeading {{ color: #3b5773; background: #e7eff7; font-weight: 600; }}
        QLabel#motorEven {{ background: #f3f7fb; }}
        QLabel[weldTextRole="motorId"] {{ color: #155781; font-weight: 700; }}
        QWidget#motorReadings QLabel[weldTextRole="section"] {{
            padding: {pad}px 0;
        }}
        QPushButton#jump {{ padding: {pad-2}px {pad}px; color: #145596; }}
        QGroupBox {{ margin-top: {pad*2}px; padding-top: {pad}px; border: 0; font-weight: 600; }}
        QGroupBox#robotPreview {{ margin: 0; padding: 0; }}
        QGroupBox::title {{ subcontrol-origin: margin; left: {pad}px; }}
        QComboBox, QSpinBox, QPlainTextEdit {{ background: #fff; padding: {pad-3}px;
            border: 1px solid #bed0df; border-radius: 4px; }}
        QComboBox:disabled, QSpinBox:disabled {{ color: #607387; background: #edf1f5; }}
        QComboBox QAbstractItemView {{ background: white; selection-background-color: #155ea9; }}
        QPushButton, QToolButton {{ background: white; color: #244460; font-weight: 600;
            padding: {pad}px {pad+3}px; border-radius: 6px; border: 1px solid #adbfcd; }}
        QPushButton:disabled, QToolButton:disabled {{ background: #f0f3f6; color: #708195; border-color: #dfe6ee; }}
        QPushButton:hover:enabled, QToolButton:hover:enabled {{ border-color: #2168b0; background: #eef7ff; }}
        QPushButton:pressed:enabled, QToolButton:pressed:enabled {{ background: #c6dcf2; }}
        QToolButton#modeChoice {{ border: 2px solid #d6e1ea; padding: {pad-4}px; }}
        QToolButton#modeChoice:hover:enabled {{ border-color: #76a8db; }}
        QToolButton#modeChoice:checked {{ border-color: #1b6abd; background: #e5f2ff; color: #1059a1; }}
        QPushButton#step {{ text-align: left; min-width: {round(175*scale)}px; padding: {pad-2}px {pad+3}px; }}
        QPushButton[tone="primary"]:enabled {{ background: #155fae; color: white; border-color: #155fae; }}
        QPushButton[tone="primary"]:hover:enabled {{ background: #104a89; }}
        QPushButton#pause {{ background: #ffe8a6; color: #654210; border-color: #dbb44d; }}
        QPushButton#pause:hover {{ background: #ffdd78; }}
        QPushButton#disable {{ color: #942e39; }}
        QPushButton#estop {{ background: #b81e31; color: white; border-color: #a5162b; font-weight: 700; }}
        QPushButton#estop:hover {{ background: #971027; }}
        QLabel#weldState, QLabel[weldTextRole="section"] {{ font-weight: 700; font-size: {12.5*scale:.2f}pt; }}
        QLabel[weldTextRole="caption"] {{ color: #51667b; }}
        QLabel[tone="done"] {{ color: #13705a; font-weight: 600; }}
        QLabel[weldTextRole="warning"] {{ color: #874619; }}
        QLabel[weldTextRole="reading"] {{ font-size: {13.5*scale:.2f}pt; font-weight: 600; }}
        QWidget#drive QPushButton {{ padding: {pad-2}px {pad-3}px; }}
        QLabel#keycap {{ padding: {pad-4}px; border-radius: 5px; background: #f0f4f8; color: #425974; }}
        QLabel#keycap[tone="pressed"] {{ background: #155fae; color: white; }}
        QTableWidget {{ gridline-color: #e2eaf1; border: 0; alternate-background-color: #f3f6fa; }}
        QHeaderView::section {{ background: #eaf0f5; padding: {pad//2}px; border: 0; color: #3c546a; }}
        QProgressBar {{ background: #e8eef3; border: 0; text-align: center; }}
        QProgressBar::chunk {{ background: #87d6c3; }}
    """
