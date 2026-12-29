"""Operator-facing wall commissioning controls; hardware stays in OwnerThread."""

from PyQt5 import QtCore, QtWidgets

from .main_panel import button, label, mode_button, role


class WheelTable(QtWidgets.QTableWidget):
    """Electrical and hold observations, in the same order as the motor summary."""

    def __init__(self):
        fields = ("ID", "Amps", "Cap\nNm", "Age\nms", "Hold\nerror °", "Fault")
        super().__init__(4, len(fields))
        self.setHorizontalHeaderLabels(fields)
        self.verticalHeader().hide()
        self.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        self.setAlternatingRowColors(True)
        for row in range(4):
            for col in range(len(fields)):
                item = QtWidgets.QTableWidgetItem("—")
                item.setTextAlignment(QtCore.Qt.AlignCenter)
                self.setItem(row, col, item)

    def update_rows(self, observations):
        for index in range(4):
            # Missing rows have no known ID, even for a partial snapshot.
            row = observations[index] if index < len(observations) else ("—",) * 10
            for field, text in enumerate((row[0], row[3], row[5], row[7], row[8], row[9])):
                self.item(index, field).setText(text)


class WallPanel(QtWidgets.QWidget):
    def __init__(self, worker, parent=None, *, mounting_label=None, arm=True, chassis=True,
                 simulated_welder=False):
        self.window_filter = None
        super().__init__(parent)
        self.worker = worker
        self.keys = set()
        self.epoch = worker.wall_keys.epoch
        self.buttons = {}
        self.modes = QtWidgets.QWidget()
        self.available = dict(standby=True, crawl=chassis, arm=arm, combined=arm and chassis)
        modes = QtWidgets.QHBoxLayout(self.modes)
        modes.setContentsMargins(0, 0, 0, 0)
        for stage, name, hint in (
            ("standby", "Standby", "Deselect outputs and clear the path. An existing arm hold stays active."),
            ("crawl", "Crawl", "Drive the wheels without a weave. Start crawl or hold WASD."),
            ("arm", "Arm", "Recover and weave without automatic wheel feed."),
            ("combined", "Combined", "Recover the arm, then weave with automatic wheel feed."),
        ):
            if not self.available[stage]:
                hint = "This mode requires " + ("an arm and wheels." if stage == "combined" else
                                                "an arm." if stage == "arm" else "wheels.")
            item = mode_button(name, stage, hint)
            item.setEnabled(False)
            item.clicked.connect(lambda checked=False, s=stage: self.choose(s))
            self.buttons[stage] = item
            modes.addWidget(item)
        self.stage = None

        self.crawl = QtWidgets.QWidget()
        crawl_layout = QtWidgets.QVBoxLayout(self.crawl)
        crawl_layout.setContentsMargins(0, 4, 0, 0)
        crawl_layout.addWidget(label("Wheel travel", "section"))
        self.crawl_speed = label()
        crawl_layout.addWidget(self.crawl_speed)
        self.buttons["wall_crawl"] = button("Start crawl", lambda: worker.send("wall_crawl"))
        crawl_layout.addWidget(self.buttons["wall_crawl"])
        self.crawl.hide()

        self.wheels = QtWidgets.QWidget()
        panel = QtWidgets.QVBoxLayout(self.wheels)
        panel.setContentsMargins(12, 6, 12, 7)
        panel.setSpacing(5)
        panel.addWidget(label("Wheel controls", "section"))
        self.drive = QtWidgets.QWidget()
        self.drive.setObjectName("drive")
        panel.addWidget(self.drive)
        drive = QtWidgets.QVBoxLayout(self.drive)
        drive.setContentsMargins(0, 0, 0, 0)
        drive.setSpacing(5)
        directions = QtWidgets.QHBoxLayout()
        self.key_labels = {}
        for key, direction in (("W", "Forward"), ("S", "Reverse"), ("A", "Left"), ("D", "Right")):
            keycap = label(f"{key}   {direction}")
            keycap.setObjectName("keycap")
            keycap.setAlignment(QtCore.Qt.AlignCenter)
            self.key_labels[key] = keycap
            directions.addWidget(keycap)
        drive.addLayout(directions)
        self.drive_hint = label("", "caption")
        drive.addWidget(self.drive_hint)
        controls = QtWidgets.QHBoxLayout()
        stop_label = "Stop wheels + pause" if simulated_welder else "Stop wheels + hold"
        for action, name in (("wall_hold", stop_label), ("wall_resume", "Resume auto feed")):
            self.buttons[action] = button(name, lambda checked=False, a=action: worker.send(a))
            controls.addWidget(self.buttons[action])
        drive.addLayout(controls)
        self.drive.hide()
        self.buttons["wall_reset_hold"] = button("Reset once and capture wheel hold",
                                                lambda: worker.send("wall_reset_hold"))
        self.buttons["wall_reset_hold"].hide()
        panel.addWidget(self.buttons["wall_reset_hold"])
        panel.addWidget(label("Keep fall restraint attached. Power loss can release hold.", "warning"))
        self.drive.setToolTip("Hold W or S to drive, A or D to turn. Manual input overrides feed while weaving continues. "
                             "Release stops the wheels. Resume auto feed restores combined travel.")

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(label(mounting_label or "Head up on vertical wall", "caption"))
        self.status = label()
        self.hold = label()
        layout.addWidget(self.status)
        layout.addWidget(self.hold)
        self.table = WheelTable()
        layout.addWidget(self.table)
        self.logs = label("Torque estimated from current. Age is the electrical sample age.", "caption")
        self.logs.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.logs)
        layout.addStretch()
        self.window_filter = parent
        QtWidgets.QApplication.instance().installEventFilter(self)

    def choose(self, stage):
        # A click is a request. Highlight only what the owner has reported.
        self.buttons[stage].setChecked(stage == self.stage)
        self.worker.send("wall_stage", stage)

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
        for key, keycap in self.key_labels.items():
            role(keycap, "pressed" if key in self.keys else "")

    def update_status(self, value):
        wall = value.get("wall") or {}
        stage, authority = wall.get("stage", "standby"), wall.get("authority", "stopped")
        speed = wall.get("manual_speed_m_s", .003) * 1000
        yaw = wall.get("manual_yaw_rad_s", .03)
        self.crawl_speed.setText(f"Start continuous forward travel at {speed:g} mm/s or hold a direction key.")
        self.status.setText(f"Manual  {speed:g} mm/s     Turn  {yaw:g} rad/s     Limit  5 RPM")
        blocked = value["state"] in ("fault", "estopped", "resetting") or value.get("storage_recovery", False)
        # Disable arm torque can leave the wall stage selected with arm output off.
        self.stage = None if stage in ("arm", "combined") and not value["arm_on"] else stage
        for key, available in self.available.items():
            self.buttons[key].setChecked(key == self.stage)
            self.buttons[key].setEnabled(available and not blocked)
        self.drive.setVisible(self.available["crawl"])
        for keycap in self.key_labels.values():
            keycap.setVisible(stage != "standby")
        self.drive_hint.setVisible(stage == "crawl")
        self.drive_hint.setText("Hold a key to drive. Release to request powered hold.")
        self.buttons["wall_hold"].setEnabled(not blocked and self.available["crawl"])
        self.buttons["wall_resume"].setVisible(stage == "combined")
        self.buttons["wall_crawl"].setEnabled(not blocked and stage == "crawl" and authority != "crawl")
        self.buttons["wall_resume"].setEnabled(not blocked and stage == "combined" and value["state"] == "welding" and authority != "auto")
        self.buttons["wall_reset_hold"].setEnabled(self.available["crawl"] and bool(value.get("reset_available")) and not value.get("storage_recovery"))
        self.buttons["wall_reset_hold"].setVisible(bool(value.get("reset_available")) and not value.get("storage_recovery"))
        chassis = value.get("chassis_feedback") or {}
        stable = "observed" if chassis.get("position_stable_observed") else "unconfirmed"
        self.hold.setText("Drive enable and brake state unknown.")
        self.hold.setToolTip(f"Stable position {stable}.")
