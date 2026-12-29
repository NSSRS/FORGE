"""Operator-facing wall commissioning controls; hardware stays in OwnerThread."""

from PyQt5 import QtCore, QtWidgets


class WallPanel(QtWidgets.QWidget):
    def __init__(self, worker, parent=None, *, mounting_label=None):
        self.window_filter = None
        super().__init__(parent)
        self.worker = worker
        self.keys = set()
        self.epoch = worker.wall_keys.epoch
        layout = QtWidgets.QVBoxLayout(self)
        title = QtWidgets.QLabel("WALL COMMISSIONING  /  " + (mounting_label or "HEAD UP"))
        title.setStyleSheet("font-size: 19px; font-weight: 700; color: #267d88")
        layout.addWidget(title)
        note = QtWidgets.QLabel("Fall-arrest rope in use · Powered hold is not a mechanical brake\nMotion rehearsal only · Actual welding output remains disconnected")
        note.setWordWrap(True)
        if mounting_label:
            note.setText("Mounted simulation · Preview uses the chassis frame\n"
                         "Static hanging start → weld-aligned prep → original weld pose")
        layout.addWidget(note)
        stages = QtWidgets.QHBoxLayout()
        self.buttons = {}
        for stage, label in (("standby", "Standby / deselect outputs"),
                             ("crawl", "1  Crawl only"), ("arm", "2  Arm recovery + weave"),
                             ("combined", "3  Combined")):
            button = QtWidgets.QPushButton(label)
            button.setFocusPolicy(QtCore.Qt.NoFocus)
            if stage == "standby":
                button.setToolTip("Stop feed and clear output selections and the plan. Retained arm hold stays active; use Disable arm torque before changing guns.")
            button.clicked.connect(lambda checked=False, s=stage: self.worker.send("wall_stage", s))
            self.buttons[stage] = button
            stages.addWidget(button)
        layout.addLayout(stages)
        self.status = QtWidgets.QLabel("Select a test stage. Outputs start disarmed.")
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        help_text = QtWidgets.QLabel("Arm / Combined: Calculate → Start recovery → (arm simulated welder if selected) → Start.\nW/S: forward / reverse · A/D: turn · Arm keeps weaving during takeover.\nRelease keys: stop chassis and retain manual authority. Resume auto feed explicitly.")
        help_text.setWordWrap(True)
        layout.addWidget(help_text)
        actions = QtWidgets.QGridLayout()
        for n, (action, label) in enumerate((("wall_crawl", "Start crawl"), ("wall_resume", "Resume auto feed"),
                                            ("wall_hold", "Stop chassis + hold"), ("wall_reset_hold", "Reset once + capture wheel hold"))):
            button = QtWidgets.QPushButton(label)
            button.setFocusPolicy(QtCore.Qt.NoFocus)
            button.clicked.connect(lambda checked=False, a=action: self.worker.send(a))
            self.buttons[action] = button
            actions.addWidget(button, n // 2, n % 2)
        layout.addLayout(actions)
        self.hold = QtWidgets.QLabel("Wheel hold inactive · Enable state unknown · Brake state unknown")
        self.hold.setWordWrap(True)
        layout.addWidget(self.hold)
        self.table = QtWidgets.QTableWidget(4, 8)
        self.table.setHorizontalHeaderLabels(["Wheel", "RPM / cmd", "Current A", "Est. Nm / cap", "Temp °C", "Age ms", "Hold error °", "Error"])
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.table.setMinimumHeight(175)
        layout.addWidget(self.table)
        self.logs = QtWidgets.QLabel("Continuous cached telemetry → JSONL · CSV + torque summary on close")
        self.logs.setWordWrap(True)
        self.logs.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.logs)
        layout.addStretch()
        self.window_filter = parent
        QtWidgets.QApplication.instance().installEventFilter(self)

    def detach(self):
        """Remove the global filter before parent/worker teardown."""
        app = QtWidgets.QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
        self.window_filter = None
        self.keys.clear()

    def eventFilter(self, watched, event):
        # Consume WASD even when a child button/table has focus. Never intercept
        # another window or a text field (e.g. a log-folder dialog).
        target = getattr(self, "window_filter", None)
        if (target is not None and isinstance(watched, QtWidgets.QWidget)
                and QtWidgets.QWidget.window(watched) is target):
            if isinstance(watched, (QtWidgets.QLineEdit, QtWidgets.QTextEdit, QtWidgets.QPlainTextEdit, QtWidgets.QAbstractSpinBox)):
                return super().eventFilter(watched, event)
            if event.type() in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease):
                key = {QtCore.Qt.Key_W: "W", QtCore.Qt.Key_A: "A", QtCore.Qt.Key_S: "S", QtCore.Qt.Key_D: "D"}.get(event.key())
                if key:
                    if event.isAutoRepeat():
                        return True
                    if self.epoch != self.worker.wall_keys.epoch:
                        self.keys.clear()
                        self.epoch = self.worker.wall_keys.epoch
                    if event.type() == QtCore.QEvent.KeyPress:
                        self.keys.add(key)
                    else:
                        self.keys.discard(key)
                    self.worker.wall_keys.update(self.keys, self.epoch)
                    return True
        return super().eventFilter(watched, event)

    def heartbeat(self):
        if self.epoch != self.worker.wall_keys.epoch or not self.worker.foreground.is_set():
            self.keys.clear()
            self.epoch = self.worker.wall_keys.epoch
        self.worker.wall_keys.update(self.keys, self.epoch)

    def update_status(self, value):
        wall = value.get("wall") or {}
        stage, authority = wall.get("stage", "standby"), wall.get("authority", "stopped")
        self.status.setText(f"Stage: {stage.upper()}  ·  Chassis authority: {authority.upper()}\nWASD speed {wall.get('manual_speed_m_s', .003)*1000:g} mm/s · Yaw {wall.get('manual_yaw_rad_s', .03):g} rad/s · Max 5 RPM")
        blocked = value["state"] in ("fault", "estopped", "resetting")
        for key in ("standby", "crawl", "arm", "combined", "wall_hold"):
            self.buttons[key].setEnabled(not blocked)
        self.buttons["wall_crawl"].setEnabled(not blocked and stage == "crawl")
        self.buttons["wall_resume"].setEnabled(not blocked and stage == "combined" and value["state"] == "welding" and authority != "auto")
        self.buttons["wall_reset_hold"].setEnabled(bool(value.get("reset_available")) and not value.get("storage_recovery"))
        chassis = value.get("chassis_feedback") or {}
        self.hold.setText(f"Wheel mode: {chassis.get('wall_mode', 'unavailable')} · Position stable observed: {chassis.get('position_stable_observed', False)}\nDrive enable / mechanical brake: UNKNOWN · No power-loss locking guarantee")
        snap = chassis.get("snapshot") or {}
        now = snap.get("captured_monotonic_s", 0)
        def fmt(v, precision=2):
            return "—" if v is None else f"{v:.{precision}f}"
        for n, row in enumerate(snap.get("motors", [])[:4]):
            motor = row["motor_id"]
            def get(key):
                data = chassis.get(key) or {}
                return data.get(motor, data.get(str(motor)))
            age = None if row.get("electrical_observed_s") is None else (now - row["electrical_observed_s"]) * 1000
            cells = [f"W{motor}", f"{fmt(row.get('velocity_rpm'))} / {fmt(get('target_rpm'))}", fmt(row.get("current_a")),
                     f"{fmt(get('estimated_torque_nm'))} / {fmt(get('torque_limits_nm'), 1)}", fmt(row.get("temperature_c"), 1),
                     fmt(age, 0), fmt(get("hold_error_deg")), str(row.get("error", "—"))]
            for col, text in enumerate(cells):
                self.table.setItem(n, col, QtWidgets.QTableWidgetItem(text))
        path = value.get("journal_path", "")
        self.logs.setText(f"JSONL: {path}\nOn close: <session>.motors.csv + <session>.torque-summary.json · Dropped: {value.get('journal_dropped', 0)}\nArm driver torque: Load & temperature tab · Wheel torque: current-derived estimate")
