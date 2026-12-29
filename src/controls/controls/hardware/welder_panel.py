"""Shared simulated-welder panel. Only cached data and queued owner commands reach Qt."""

from PyQt5 import QtCore, QtWidgets
from welding_machine.cell import Recipe
from welding_machine.registers import MODES


class WeldingPanel(QtWidgets.QGroupBox):
    def __init__(self, send, parent=None):
        super().__init__("MAIN 3 / WELDING CONTROLLER · EXPERIMENTAL SIMULATOR", parent)
        self.send = send
        self.last_event = 0
        layout = QtWidgets.QVBoxLayout(self)
        notice = QtWidgets.QLabel(
            "Welder output and ready/fault/arc inputs are SIMULATED. Physical E-stop and welder feedback: unconfigured. "
            "X is a software stop; no physical arc-off is verified.")
        notice.setWordWrap(True)
        notice.setStyleSheet("color: #975a16; font-weight: 600")
        layout.addWidget(notice)
        self.summary = QtWidgets.QLabel("Welder disconnected · E01 OFF · E02 OFF")
        self.summary.setWordWrap(True)
        self.summary.setTextFormat(QtCore.Qt.PlainText)
        layout.addWidget(self.summary)
        self.reason = QtWidgets.QLabel("Connect the simulated welder to begin.")
        self.reason.setTextFormat(QtCore.Qt.PlainText)
        self.reason.setWordWrap(True)
        layout.addWidget(self.reason)
        controls = QtWidgets.QHBoxLayout()
        self.buttons = {}
        for label, action in (("Connect / Reset simulator", "welder_connect"),
                              ("Arm welding / E02", "welder_arm"),
                              ("Disarm / Clear E01 + E02", "welder_disarm")):
            button = QtWidgets.QPushButton(label)
            button.setFocusPolicy(QtCore.Qt.NoFocus)
            button.clicked.connect(lambda checked=False, a=action: send(a))
            controls.addWidget(button)
            self.buttons[action] = button
        layout.addLayout(controls)
        recipe_row = QtWidgets.QHBoxLayout()
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(list(MODES))
        self.primary = QtWidgets.QSpinBox()
        self.secondary = QtWidgets.QSpinBox()
        for field, default in ((self.primary, 30), (self.secondary, 120)):
            field.setRange(0, 65535)
            field.setValue(default)
        self.job = QtWidgets.QSpinBox()
        self.job.setRange(0, 30)
        for title, widget in (("Mode", self.mode), ("Reg 2 raw", self.primary),
                              ("Reg 3 raw", self.secondary), ("JOB", self.job)):
            recipe_row.addWidget(QtWidgets.QLabel(title))
            recipe_row.addWidget(widget)
        self.apply = QtWidgets.QPushButton("Apply recipe (disarmed)")
        self.apply.clicked.connect(self.apply_recipe)
        recipe_row.addWidget(self.apply)
        layout.addLayout(recipe_row)
        self.mode.currentTextChanged.connect(self.mode_changed)
        self.mode_changed()
        self.registers = QtWidgets.QLabel()
        self.registers.setWordWrap(True)
        self.registers.setTextFormat(QtCore.Qt.PlainText)
        self.registers.setToolTip("E01=bit0 and E02=bit1 in the supplied outgoing map. Reg 1 is reserved except JOB 0–30. No physical scaling is assumed.")
        layout.addWidget(self.registers)
        services = QtWidgets.QHBoxLayout()
        self.service_buttons = []
        for label, signal in (("Hold gas / E09", "gas_test"), ("Hold wire + / E10", "wire_forward"),
                              ("Hold wire − / E11", "wire_reverse"), ("Hold touch / E13", "touch_sense"),
                              ("Reset pulse / E12", "fault_reset")):
            button = QtWidgets.QPushButton(label)
            button.setFocusPolicy(QtCore.Qt.NoFocus)
            button.pressed.connect(lambda s=signal: send("welder_service", s))
            button.released.connect(lambda: send("welder_release"))
            button.setToolTip("Simulation only. Release, focus loss or 2-second timeout clears the command; reset pulse is limited to 0.25 seconds.")
            services.addWidget(button)
            self.service_buttons.append(button)
        layout.addLayout(services)
        diagnostics = QtWidgets.QHBoxLayout()
        diagnostics.addWidget(QtWidgets.QLabel("Simulated fault:"))
        self.failure = QtWidgets.QComboBox()
        for title, value in (("None", None), ("Communication loss", "link"),
                             ("Welder fault", "welder"), ("Missing arc feedback", "arc")):
            self.failure.addItem(title, value)
        self.failure.currentIndexChanged.connect(lambda: send("welder_inject", self.failure.currentData()))
        diagnostics.addWidget(self.failure)
        diagnostics.addWidget(QtWidgets.QLabel("Clear the injected failure, then explicitly reset. No automatic restart."), 1)
        layout.addLayout(diagnostics)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(100)
        self.log.setMaximumHeight(85)
        self.log.setPlaceholderText("Welding events and Modbus command acknowledgements")
        layout.addWidget(self.log)

    def mode_changed(self):
        job = self.mode.currentText() == "job"
        self.primary.setEnabled(not job)
        self.secondary.setEnabled(not job)
        self.job.setEnabled(job)

    def apply_recipe(self):
        self.send("welder_recipe", Recipe(MODES[self.mode.currentText()],
                  self.primary.value(), self.secondary.value(), self.job.value()))

    def update_status(self, value, motion_state):
        if not value:
            return
        word = value["desired"][0]
        feedback = value["feedback"]
        fresh = value["feedback_fresh"]
        feedback_text = (f"ready={int(feedback['ready'])}, fault={int(feedback['fault'])}, arc={int(feedback['arc'])}"
                         if fresh else "STALE / unavailable")
        self.summary.setText(
            f"{value['state'].upper()} · E01 command {'ON' if word & 1 else 'OFF'} · "
            f"E02 command {'ON' if word & 2 else 'OFF'} · "
            f"Simulated feedback: {feedback_text}")
        self.reason.setText(value["reason"])
        desired = "  ".join(f"R{i}=0x{w:04X}" for i, w in enumerate(value["desired"]))
        ack = value["acknowledged"]
        acknowledged = "none" if ack is None else " ".join(f"0x{w:04X}" for w in ack)
        self.registers.setText(f"FC16 desired: {desired} | Last acknowledged: {acknowledged}\n"
                               "Reg 2 / Reg 3 use raw words; engineering scaling is unconfirmed. JOB writes only R0–R1.")
        healthy = value["connected"] and fresh and not value["fault"] and not value["estopped"] and value.get("motion_allowed", True)
        idle = not value["armed"] and not value["service"]
        self.buttons["welder_arm"].setEnabled(healthy and idle and motion_state == "ready")
        self.buttons["welder_connect"].setEnabled(not value["armed"] and motion_state not in
            ("welding", "verifying_hold", "endpoint_recovery", "initial", "approach", "estopped", "resetting"))
        self.apply.setEnabled(idle)
        self.mode.setEnabled(idle)
        self.primary.setEnabled(idle and self.mode.currentText() != "job")
        self.secondary.setEnabled(idle and self.mode.currentText() != "job")
        self.job.setEnabled(idle and self.mode.currentText() == "job")
        for button in self.service_buttons:
            button.setEnabled(healthy and not value["armed"] and motion_state in ("idle", "paused", "planned", "ready", "complete"))
        for event in value["events"]:
            if event["id"] > self.last_event:
                details = event.get("reason", event.get("words", event.get("signal", "")))
                self.log.appendPlainText(f"{event['id']:03d} {event['action']}: {details}")
                self.last_event = event["id"]
