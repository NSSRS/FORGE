"""Shared simulated-welder panel. Only cached data and queued owner commands reach Qt."""

from PyQt5 import QtCore, QtWidgets
from welding_machine.cell import Recipe
from welding_machine.registers import MODES

from .main_panel import button, disclosure, label


class WeldingPanel(QtWidgets.QWidget):
    def __init__(self, send, parent=None):
        super().__init__(parent)
        self.send = send
        self.last_event = 0
        layout = QtWidgets.QVBoxLayout(self)
        self.feedback = QtWidgets.QWidget()
        feedback = QtWidgets.QVBoxLayout(self.feedback)
        heading = QtWidgets.QHBoxLayout()
        heading.addWidget(label("Welder", "section"))
        heading.addStretch()
        self.arc_status = label("Awaiting simulator", "caption")
        heading.addWidget(self.arc_status)
        feedback.addLayout(heading)
        self.reason = label("Connect the simulated welder to begin.")
        feedback.addWidget(self.reason)
        self.records = QtWidgets.QWidget()
        records = QtWidgets.QVBoxLayout(self.records)
        records.setContentsMargins(0, 4, 0, 0)
        self.records_toggle = disclosure("Welder", self.records)
        heading.addWidget(self.records_toggle)
        feedback.addWidget(self.records)
        layout.addWidget(label("Welder simulator", "section"))
        layout.addWidget(label("Experimental. Physical E-stop and welder feedback are unconfigured. "
                               "X is a software stop only.", "warning"))
        from .main_diagnostics import Facts, section
        section(records, "Simulator signals")
        signals = Facts()
        self.start_signal = signals.add("Start (E01)", "—")
        self.ready_signal = signals.add("Ready (E02)", "—")
        self.fault_signal = signals.add("Fault", "—")
        records.addLayout(signals)
        # Main places these in the sequence and the persistent stop bar.
        self.buttons = {
            "welder_connect": button("Connect welder", lambda: send("welder_connect")),
            "welder_arm": button("Arm welder", lambda: send("welder_arm")),
            "welder_disarm": button("Disarm welder", lambda: send("welder_disarm")),
        }
        self.buttons["welder_connect"].setToolTip("Connect or reset the simulator. Outputs stay disarmed.")
        self.buttons["welder_arm"].setToolTip("Request robot ready (E02) without requesting the arc.")
        self.buttons["welder_disarm"].setToolTip("Clear simulated start and ready commands (E01 and E02).")
        self.connect_here = button("Connect / reset", self.buttons["welder_connect"].click)
        self.connect_here.setEnabled(False)
        self.failure = QtWidgets.QComboBox()
        for title, value in (("None", None), ("Communication loss", "link"),
                             ("Welder fault", "welder"), ("Missing arc feedback", "arc")):
            self.failure.addItem(title, value)
        self.failure.currentIndexChanged.connect(lambda: send("welder_inject", self.failure.currentData()))
        diagnostics = QtWidgets.QHBoxLayout()
        layout.addWidget(label("Simulated fault", "caption"))
        diagnostics.addWidget(self.failure)
        diagnostics.addStretch()
        diagnostics.addWidget(self.connect_here)
        layout.addLayout(diagnostics)
        self.recipe = QtWidgets.QWidget()
        setup = QtWidgets.QVBoxLayout(self.recipe)
        setup.setContentsMargins(12, 6, 12, 8)
        setup.setSpacing(4)
        heading = QtWidgets.QHBoxLayout()
        heading.addWidget(label("Welder recipe", "section"))
        heading.addStretch()
        setup.addLayout(heading)
        recipe_row = QtWidgets.QGridLayout()
        recipe_row.setHorizontalSpacing(5)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(list(MODES))
        self.primary = QtWidgets.QSpinBox()
        self.secondary = QtWidgets.QSpinBox()
        for field, default in ((self.primary, 30), (self.secondary, 120)):
            field.setRange(0, 65535)
            field.setValue(default)
        self.job = QtWidgets.QSpinBox()
        self.job.setRange(0, 30)
        for i, (title, widget) in enumerate((("Mode", self.mode), ("Raw 2", self.primary),
                                             ("Raw 3", self.secondary), ("JOB", self.job))):
            recipe_row.addWidget(QtWidgets.QLabel(title), 0, i)
            recipe_row.addWidget(widget, 1, i)
        self.apply = QtWidgets.QPushButton("Apply recipe")
        self.primary.setToolTip("Register 2, raw word. Engineering scale unconfirmed.")
        self.secondary.setToolTip("Register 3, raw word. Engineering scale unconfirmed.")
        self.apply.setObjectName("applyRecipe")
        self.apply.clicked.connect(self.apply_recipe)
        heading.addWidget(self.apply)
        setup.addLayout(recipe_row)
        self.mode.currentTextChanged.connect(self.mode_changed)
        self.mode_changed()
        section(records, "Register words")
        words = QtWidgets.QGridLayout()
        self.words = []
        for row, name in enumerate(("FC16", "Desired", "Last ack")):
            words.addWidget(label(name, "caption"), row, 0)
            fields = []
            for col in range(4):
                field = label(f"R{col}" if row == 0 else "—")
                field.setAlignment(QtCore.Qt.AlignCenter)
                field.setObjectName("motorHeading" if row == 0 else "motorEven")
                words.addWidget(field, row, col + 1)
                fields.append(field)
            if row:
                self.words.append(fields)
        records.addLayout(words)
        records.addWidget(label("Hex words. R2 and R3 are unscaled. Job mode writes R0 and R1 only.", "caption"))
        section(records, "Event log")
        layout.addWidget(label("Service tests", "section"))
        services = QtWidgets.QGridLayout()
        self.service_buttons = []
        for title, signal in (("Hold gas / E09", "gas_test"), ("Hold wire + / E10", "wire_forward"),
                              ("Hold wire − / E11", "wire_reverse"), ("Hold touch / E13", "touch_sense"),
                              ("Reset pulse / E12", "fault_reset")):
            service = QtWidgets.QPushButton(title)
            service.setFocusPolicy(QtCore.Qt.NoFocus)
            service.pressed.connect(lambda s=signal: send("welder_service", s))
            service.released.connect(lambda: send("welder_release"))
            service.setToolTip("Simulation only. Release, focus loss or 2-second timeout clears the command; reset pulse is limited to 0.25 seconds.")
            index = len(self.service_buttons)
            services.addWidget(service, index // 2, index % 2)
            self.service_buttons.append(service)
        layout.addLayout(services)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(100)
        self.log.setMaximumHeight(85)
        self.log.setPlaceholderText("Welding events and Modbus command acknowledgements")
        records.addWidget(self.log)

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
            self.arc_status.setText("Feedback unavailable")
            self.reason.setText("Waiting for the simulator.")
            for field in (self.start_signal, self.ready_signal, self.fault_signal, *self.words[0], *self.words[1]):
                field.setText("—")
            self.recipe.setEnabled(False)
            self.connect_here.setEnabled(False)
            for item in self.buttons.values():
                item.setEnabled(False)
            return
        self.recipe.setEnabled(True)
        word = value["desired"][0]
        feedback = value["feedback"]
        fresh = value["feedback_fresh"]
        self.arc_status.setText(
            ("Ready " + ("on" if feedback["ready"] else "off") +
             "    Arc " + ("on" if feedback["arc"] else "off")) if fresh else
            "Feedback stale" if value["connected"] else "No arc feedback")
        self.start_signal.setText("Requested" if word & 1 else "Off")
        self.ready_signal.setText("Requested" if word & 2 else "Off")
        self.fault_signal.setText(("Active" if feedback["fault"] else "Clear") if fresh else "Unavailable")
        self.reason.setText(value["reason"])
        for fields, data in zip(self.words, (value["desired"], value["acknowledged"])):
            for index, field in enumerate(fields):
                field.setText(f"{data[index]:04X}" if data is not None and index < len(data) else "—")
        healthy = value["connected"] and fresh and not value["fault"] and not value["estopped"] and value.get("motion_allowed", True)
        idle = not value["armed"] and not value["service"]
        self.buttons["welder_arm"].setEnabled(healthy and idle and motion_state == "ready")
        self.buttons["welder_connect"].setEnabled(not value["armed"] and motion_state not in
            ("welding", "verifying_hold", "endpoint_recovery", "initial", "approach", "estopped", "resetting"))
        self.connect_here.setEnabled(self.buttons["welder_connect"].isEnabled())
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
